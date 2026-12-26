//! Nav2-style navigation loop without ROS: layered costmap, cost-aware A*
//! and Regulated Pure Pursuit.
//!
//! The robot knows a prior map (static layer) but the corridor is blocked by
//! a box that is not on it. A simulated 2-D lidar feeds the obstacle layer;
//! when the box shows up in the costmap the plan becomes blocked and the
//! robot replans through the other door.
//!
//! ```bash
//! cargo run -p rust_robotics --example headless_costmap_navigation --features "planning,control"
//! ```

use std::time::Instant;

use rust_robotics::control::regulated_pure_pursuit::{
    densify_path, first_collision_along_arc, unicycle_step,
};
use rust_robotics::control::{RegulatedPurePursuit, RegulatedPurePursuitConfig, RppMode};
use rust_robotics::core::{Path2D, Point2D, Pose2D};
use rust_robotics::planning::a_star::AStarPlanner;
use rust_robotics::planning::costmap::{
    Costmap2D, CostmapPlanner, CostmapPlannerConfig, InflationLayer, InflationLayerConfig,
    LayeredCostmap, ObstacleLayer, ObstacleLayerConfig, StaticLayer, INSCRIBED_INFLATED_OBSTACLE,
    NO_INFORMATION,
};

const RESOLUTION: f64 = 0.05;
const WIDTH: usize = 240; // 12 m
const HEIGHT: usize = 140; // 7 m
const ROBOT_RADIUS: f64 = 0.22;
const DT: f64 = 0.05;
const LIDAR_RANGE: f64 = 4.0;
const LIDAR_BEAMS: usize = 360;

/// Occupancy of the true world and of the prior map, row-major.
struct World {
    truth: Vec<bool>,
    prior: Vec<i8>,
}

impl World {
    fn build() -> Self {
        let mut truth = vec![false; WIDTH * HEIGHT];
        let set = |x0: f64, y0: f64, x1: f64, y1: f64, grid: &mut Vec<bool>| {
            let (cx0, cy0) = ((x0 / RESOLUTION) as usize, (y0 / RESOLUTION) as usize);
            let (cx1, cy1) = ((x1 / RESOLUTION) as usize, (y1 / RESOLUTION) as usize);
            for y in cy0..cy1.min(HEIGHT) {
                for x in cx0..cx1.min(WIDTH) {
                    grid[y * WIDTH + x] = true;
                }
            }
        };
        // Outer walls.
        set(0.0, 0.0, 12.0, 0.1, &mut truth);
        set(0.0, 6.9, 12.0, 7.0, &mut truth);
        set(0.0, 0.0, 0.1, 7.0, &mut truth);
        set(11.9, 0.0, 12.0, 7.0, &mut truth);
        // Dividing wall at x = 6 with two doors: y in [1.0, 2.2] and [4.8, 6.0].
        set(5.9, 0.0, 6.1, 1.0, &mut truth);
        set(5.9, 2.2, 6.1, 4.8, &mut truth);
        set(5.9, 6.0, 6.1, 7.0, &mut truth);
        // Furniture on the prior map.
        set(2.5, 3.0, 3.5, 4.0, &mut truth);
        set(8.5, 2.0, 9.0, 5.0, &mut truth);

        let prior = truth.iter().map(|&o| if o { 100 } else { 0 }).collect();

        // A box that is not on the prior map. It leaves a 0.25 m gap to the
        // wall, too narrow for the robot, so the lower door is unusable.
        set(4.6, 0.9, 5.65, 2.3, &mut truth);
        Self { truth, prior }
    }

    fn occupied(&self, wx: f64, wy: f64) -> bool {
        if wx < 0.0 || wy < 0.0 {
            return true;
        }
        let (x, y) = ((wx / RESOLUTION) as usize, (wy / RESOLUTION) as usize);
        x >= WIDTH || y >= HEIGHT || self.truth[y * WIDTH + x]
    }

    /// Ray-cast lidar ranges (`INFINITY` for no return).
    fn scan(&self, pose: Pose2D) -> Vec<f64> {
        (0..LIDAR_BEAMS)
            .map(|i| {
                let angle = pose.yaw + i as f64 * std::f64::consts::TAU / LIDAR_BEAMS as f64;
                let (s, c) = angle.sin_cos();
                let step = RESOLUTION * 0.5;
                let mut r = step;
                while r < LIDAR_RANGE {
                    if self.occupied(pose.x + r * c, pose.y + r * s) {
                        return r;
                    }
                    r += step;
                }
                f64::INFINITY
            })
            .collect()
    }

    fn obstacle_points(&self) -> Vec<Point2D> {
        (0..WIDTH * HEIGHT)
            .filter(|&i| self.truth[i])
            .map(|i| {
                Point2D::new(
                    ((i % WIDTH) as f64 + 0.5) * RESOLUTION,
                    ((i / WIDTH) as f64 + 0.5) * RESOLUTION,
                )
            })
            .collect()
    }
}

fn clearance(obstacles: &[Point2D], p: Point2D) -> f64 {
    obstacles
        .iter()
        .map(|o| (o.x - p.x).hypot(o.y - p.y))
        .fold(f64::INFINITY, f64::min)
        - RESOLUTION * 0.5
}

fn path_min_clearance(obstacles: &[Point2D], path: &Path2D) -> f64 {
    path.points
        .iter()
        .map(|&p| clearance(obstacles, p))
        .fold(f64::INFINITY, f64::min)
}

fn path_blocked(costmap: &Costmap2D, path: &[Point2D], from: usize) -> bool {
    path[from..].iter().any(|p| {
        costmap.cost_at_world(p.x, p.y).map_or(true, |c| {
            c >= INSCRIBED_INFLATED_OBSTACLE && c != NO_INFORMATION
        })
    })
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let world = World::build();
    let start = Pose2D::new(1.0, 1.5, 0.0);
    let goal = Point2D::new(10.5, 1.5);

    let inflation = InflationLayerConfig {
        inflation_radius: 0.7,
        cost_scaling_factor: 4.0,
        inscribed_radius: ROBOT_RADIUS,
        inflate_unknown: false,
    };
    let master = Costmap2D::new(WIDTH, HEIGHT, RESOLUTION, 0.0, 0.0, NO_INFORMATION)?;
    let mut costmap = LayeredCostmap::new(master);
    costmap.add_layer(StaticLayer::from_occupancy(WIDTH, HEIGHT, &world.prior)?)?;
    costmap.add_layer(ObstacleLayer::new(ObstacleLayerConfig {
        obstacle_max_range: LIDAR_RANGE - 0.5,
        raytrace_max_range: LIDAR_RANGE,
        ..ObstacleLayerConfig::default()
    }))?;
    costmap.add_layer(InflationLayer::new(inflation.clone())?)?;

    let t = Instant::now();
    costmap.update_map(start);
    let full_update = t.elapsed();

    let mut planner = CostmapPlanner::new(CostmapPlannerConfig {
        cost_penalty: 3.0,
        ..CostmapPlannerConfig::default()
    })?;
    let mut rpp = RegulatedPurePursuit::new(RegulatedPurePursuitConfig {
        desired_linear_vel: 0.6,
        use_velocity_scaled_lookahead_dist: true,
        ..RegulatedPurePursuitConfig::default()
    })?;

    // Baseline: binary-occupancy A* on the prior map, as in a plain grid planner.
    let prior_obstacles: Vec<Point2D> = (0..WIDTH * HEIGHT)
        .filter(|&i| world.prior[i] >= 100)
        .map(|i| {
            Point2D::new(
                ((i % WIDTH) as f64 + 0.5) * RESOLUTION,
                ((i / WIDTH) as f64 + 0.5) * RESOLUTION,
            )
        })
        .collect();
    let (ox, oy): (Vec<f64>, Vec<f64>) = prior_obstacles.iter().map(|p| (p.x, p.y)).unzip();
    let t = Instant::now();
    let binary = AStarPlanner::from_obstacles(&ox, &oy, RESOLUTION, ROBOT_RADIUS)
        .plan_xy(start.x, start.y, goal.x, goal.y)?;
    let binary_time = t.elapsed();
    let t = Instant::now();
    let (prior_plan, stats) =
        planner.plan_with_stats(costmap.costmap(), Point2D::new(start.x, start.y), goal)?;
    let costmap_time = t.elapsed();

    println!("== Planning on the prior map ==");
    println!(
        "binary A*   : length {:.2} m, min clearance {:.3} m, {:.2} ms (incl. grid build)",
        binary.total_length(),
        path_min_clearance(&prior_obstacles, &binary),
        binary_time.as_secs_f64() * 1e3
    );
    println!(
        "costmap A*  : length {:.2} m, min clearance {:.3} m, {:.2} ms, {} expansions",
        prior_plan.total_length(),
        path_min_clearance(&prior_obstacles, &prior_plan),
        costmap_time.as_secs_f64() * 1e3,
        stats.expanded
    );
    println!(
        "full costmap update ({}x{} cells): {:.2} ms",
        WIDTH,
        HEIGHT,
        full_update.as_secs_f64() * 1e3
    );

    // Closed loop.
    let truth_obstacles = world.obstacle_points();
    let mut pose = start;
    let mut speed = 0.0;
    let mut path: Vec<Point2D> = Vec::new();
    let mut replans = 0;
    let mut plan_times = Vec::new();
    let mut update_times = Vec::new();
    let mut min_clearance = f64::INFINITY;
    let mut travelled = 0.0;
    let mut reached = false;
    let mut steps = 0;
    let mut rotating_steps = 0;

    for step in 0..6000 {
        steps = step + 1;
        let ranges = world.scan(pose);
        costmap
            .layer_mut::<ObstacleLayer>()
            .unwrap()
            .add_laser_scan(
                pose,
                0.0,
                std::f64::consts::TAU / LIDAR_BEAMS as f64,
                &ranges,
                LIDAR_RANGE,
            );
        let t = Instant::now();
        costmap.update_map(pose);
        update_times.push(t.elapsed().as_secs_f64());
        let map = costmap.costmap();

        let closest = path
            .iter()
            .enumerate()
            .min_by(|a, b| {
                let da = (a.1.x - pose.x).hypot(a.1.y - pose.y);
                let db = (b.1.x - pose.x).hypot(b.1.y - pose.y);
                da.total_cmp(&db)
            })
            .map_or(0, |(i, _)| i);
        if path.is_empty() || path_blocked(map, &path, closest) {
            let t = Instant::now();
            let plan = planner.plan(map, Point2D::new(pose.x, pose.y), goal)?;
            plan_times.push(t.elapsed().as_secs_f64());
            if !path.is_empty() {
                replans += 1;
                println!(
                    "t={:5.2}s replanned at ({:.2}, {:.2}): new plan {:.2} m",
                    step as f64 * DT,
                    pose.x,
                    pose.y,
                    plan.total_length()
                );
            }
            path = densify_path(&plan.points, 0.05);
            rpp.reset();
        }

        let obstacle_distance = map
            .cost_at_world(pose.x, pose.y)
            .map(|c| inflation.distance_at_cost(c));
        let cmd = rpp.compute_velocity_commands(pose, speed, &path, DT, obstacle_distance)?;
        if cmd.mode == RppMode::GoalReached {
            reached = true;
            break;
        }
        if cmd.mode == RppMode::RotatingToHeading {
            rotating_steps += 1;
        }
        let imminent = first_collision_along_arc(pose, cmd.linear, cmd.angular, 0.6, DT, |p| {
            map.cost_at_world(p.x, p.y).map_or(true, |c| {
                c >= INSCRIBED_INFLATED_OBSTACLE && c != NO_INFORMATION
            })
        });
        let (linear, angular) = if imminent.is_some() {
            (0.0, cmd.angular)
        } else {
            (cmd.linear, cmd.angular)
        };

        let next = unicycle_step(pose, linear, angular, DT);
        travelled += (next.x - pose.x).hypot(next.y - pose.y);
        pose = next;
        speed = linear;
        min_clearance =
            min_clearance.min(clearance(&truth_obstacles, Point2D::new(pose.x, pose.y)));
        if world.occupied(pose.x, pose.y) {
            return Err("robot drove into an obstacle".into());
        }
    }

    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len().max(1) as f64;
    let max = |v: &[f64]| v.iter().cloned().fold(0.0, f64::max);
    println!("\n== Closed loop ==");
    println!("reached goal      : {reached}");
    println!(
        "sim time          : {:.2} s ({} cycles)",
        steps as f64 * DT,
        steps
    );
    println!("distance driven   : {travelled:.2} m");
    println!("replans           : {replans}");
    println!("rotate-in-place   : {rotating_steps} cycles");
    println!(
        "min clearance     : {:.3} m (robot radius {ROBOT_RADIUS} m)",
        min_clearance
    );
    println!(
        "costmap update    : mean {:.3} ms, max {:.3} ms",
        mean(&update_times) * 1e3,
        max(&update_times) * 1e3
    );
    println!(
        "plan              : mean {:.3} ms, max {:.3} ms ({} plans)",
        mean(&plan_times) * 1e3,
        max(&plan_times) * 1e3,
        plan_times.len()
    );

    if !reached {
        return Err("goal not reached".into());
    }
    if replans == 0 {
        return Err("the unmapped box should have forced a replan".into());
    }
    if min_clearance < ROBOT_RADIUS {
        return Err(
            format!("footprint touched an obstacle (clearance {min_clearance:.3} m)").into(),
        );
    }
    Ok(())
}
