//! Whole navigation stacks against each other: costmaps built from a
//! simulated laser, replanning once a second, a controller, a collision
//! monitor and recovery actions.
//!
//! Only the map is known. Both stacks get the same scans, pose error, delay
//! and base; both run under the same supervisor, which follows Nav2's
//! default behavior tree. Ours checks its commands with `EvasiveMonitor`, the
//! Nav2 side with a counterpart of Nav2's collision monitor. That side
//! (`run_navigation` in
//! scripts/parity/nav2_harness/main.cpp) uses Nav2's costmap layers, NavFn
//! and MPPI with nav2_bringup's parameters.

use std::collections::VecDeque;
use std::fs;
use std::path::Path;
use std::time::Instant;

use rand::rngs::StdRng;
use rand::SeedableRng;
use rust_robotics::control::collision_monitor::CollisionMonitorConfig;
use rust_robotics::control::diff_drive_mppi::{CostGrid, DiffDriveMppi, DiffDriveMppiConfig};
use rust_robotics::control::evasive_monitor::{
    fixed_points, EvasiveMonitor, EvasiveMonitorConfig, MotionState,
};
use rust_robotics::control::moving_obstacle_tracker::{
    MovingObstacleTracker, MovingObstacleTrackerConfig,
};
use rust_robotics::control::regulated_pure_pursuit::unicycle_step;
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::planning::costmap::{
    Costmap2D, CostmapPlanner, CostmapPlannerConfig, InflationLayer, InflationLayerConfig,
    LayeredCostmap, ObstacleLayer, ObstacleLayerConfig, RouteKeeper, RouteKeeperConfig,
    StaticLayer, StaticLayerConfig, INSCRIBED_INFLATED_OBSTACLE,
};
use serde_json::{json, Value};

use super::control::{
    boxes, clearance, disturbances, local_costmap, movers, path_length, place_boxes, points, rms,
    with_boxes, CellBox, Mover, COSTMAP_PERIOD, DT, GOAL_TOLERANCE, MAX_ANGULAR_ACCEL,
    MAX_LINEAR_ACCEL,
};
use super::{mean, median, read_pgm, write, Result, RES, ROBOT_RADIUS, SIZE};

/// Laser: 360 beams, 3.5 m, 1 cm range noise, once per costmap update.
const BEAMS: usize = 360;
const RANGE: f64 = 3.5;
const RANGE_NOISE: f64 = 0.01;
/// Global costmap update and replanning period, in steps (1 Hz).
const PLAN_PERIOD: usize = 20;
/// Side of the local costmap in cells (3 m).
const WINDOW: usize = 60;
/// nav2_bringup's inflation, for both costmaps.
const INFLATION: InflationLayerConfig = InflationLayerConfig {
    inflation_radius: 0.7,
    cost_scaling_factor: 3.0,
    inscribed_radius: ROBOT_RADIUS,
    inflate_unknown: false,
};
/// controller_server's `failure_tolerance` and progress checker.
const FAILURE_TOLERANCE: f64 = 0.3;
const PROGRESS_RADIUS: f64 = 0.5;
const PROGRESS_TIME: f64 = 10.0;
const MAX_RECOVERIES: usize = 6;

/// Standard normal noise of beam `i` in scan `k`; the harness computes the
/// same.
fn beam_noise(k: usize, i: usize) -> f64 {
    let uniform = |n: u64| {
        // SplitMix64.
        let mut z = n.wrapping_add(1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    };
    let n = 2 * (k * BEAMS + i) as u64;
    (-2.0 * (1.0 - uniform(n)).ln()).sqrt() * (std::f64::consts::TAU * uniform(n + 1)).cos()
}

/// Hit points and far ends of empty beams, in the robot frame.
fn scan(
    occ: &[bool],
    movers: &[Mover],
    pose: Pose2D,
    k: usize,
    time: f64,
) -> (Vec<Point2D>, Vec<Point2D>) {
    let near: Vec<Point2D> = movers.iter().map(|m| m.position(time)).collect();
    let (mut hits, mut misses) = (Vec::new(), Vec::new());
    for i in 0..BEAMS {
        let angle = std::f64::consts::TAU * i as f64 / BEAMS as f64;
        let (s, c) = (pose.yaw + angle).sin_cos();
        let blocked = |r: f64| {
            let (x, y) = (pose.x + r * c, pose.y + r * s);
            let (mx, my) = ((x / RES).floor(), (y / RES).floor());
            let size = SIZE as f64;
            if !(0.0..size).contains(&mx) || !(0.0..size).contains(&my) {
                return true;
            }
            occ[my as usize * SIZE + mx as usize]
                || near.iter().any(|m| {
                    (x - m.x).abs() <= Mover::HALF_SIDE && (y - m.y).abs() <= Mover::HALF_SIDE
                })
        };
        let steps = (RANGE / 0.01) as usize;
        let hit = (1..steps).map(|n| 0.01 * n as f64).find(|&r| blocked(r));
        let (s, c) = angle.sin_cos();
        match hit {
            Some(r) => {
                let r = r + RANGE_NOISE * beam_noise(k, i);
                hits.push(Point2D::new(r * c, r * s));
            }
            None => misses.push(Point2D::new(RANGE * c, RANGE * s)),
        }
    }
    (hits, misses)
}

fn to_world(pose: Pose2D, points: &[Point2D]) -> Vec<Point2D> {
    let (s, c) = pose.yaw.sin_cos();
    points
        .iter()
        .map(|p| Point2D::new(pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y))
        .collect()
}

/// Write `scenarios.json` and our stack's results.
pub fn export(dir: &Path, count: usize, seed: u64) -> Result<()> {
    let occ = read_pgm(&dir.join("nav2/map.pgm"))?;
    let plans: Value = serde_json::from_str(&fs::read_to_string(
        dir.join("nav2/results_rust_costmap_astar.json"),
    )?)?;
    let mut planner = CostmapPlanner::new(CostmapPlannerConfig::default())?;
    let mut rng = StdRng::seed_from_u64(701 + seed);
    let mut scenarios: Vec<Value> = Vec::new();
    for plan in plans["results"].as_array().into_iter().flatten() {
        let path = points(&plan["path"]);
        if path.len() < 2 || scenarios.len() >= 3 * count {
            continue;
        }
        let Some(boxes) = place_boxes(&occ, &path, &mut planner, &mut rng)? else {
            continue;
        };
        let limit = 30.0 + 4.0 * path_length(&path) / 0.5;
        let ahead = path[path.len().min(6) - 1];
        let yaw = (ahead.y - path[0].y).atan2(ahead.x - path[0].x);
        let noise = disturbances((limit / DT) as usize, &mut rng);
        let crossing = movers(&path, &mut rng);
        for (kind, boxes, movers) in [
            ("mapped", Vec::<CellBox>::new(), Vec::new()),
            ("boxes", boxes.clone(), Vec::new()),
            ("busy", boxes, crossing),
        ] {
            let goal = path[path.len() - 1];
            scenarios.push(json!({
                "id": scenarios.len(), "kind": kind, "boxes": boxes, "movers": movers,
                "start": [path[0].x, path[0].y, yaw], "goal": [goal.x, goal.y],
                "time_limit": limit, "disturbances": noise,
            }));
        }
    }
    let spec = json!({
        "dt": DT, "goal_tolerance": GOAL_TOLERANCE,
        "max_linear_accel": MAX_LINEAR_ACCEL, "max_angular_accel": MAX_ANGULAR_ACCEL,
        "costmap_period": COSTMAP_PERIOD, "plan_period": PLAN_PERIOD,
        "scenarios": scenarios,
    });
    let out = dir.join("nav2_navigation");
    write(&out.join("scenarios.json"), serde_json::to_string(&spec)?)?;
    let results = scenarios
        .iter()
        .map(|s| run(s, &occ))
        .collect::<Result<Vec<_>>>()?;
    write(
        &out.join("results_rust.json"),
        serde_json::to_string(&json!({
            "kind": "nav2_navigation", "stack": "RustRobotics", "results": results,
        }))?,
    )?;
    println!("navigation: {} runs -> {}", scenarios.len(), out.display());
    Ok(())
}

/// Our costmaps, planner and controller.
struct Stack {
    global: LayeredCostmap,
    local: LayeredCostmap,
    planner: RouteKeeper,
    controller: DiffDriveMppi,
    tracker: MovingObstacleTracker,
}

impl Stack {
    fn new(occ: &[bool]) -> Result<Self> {
        let occupancy: Vec<i8> = occ.iter().map(|&o| if o { 100 } else { 0 }).collect();
        let mut global = LayeredCostmap::new(Costmap2D::new(SIZE, SIZE, RES, 0.0, 0.0, 0)?);
        global.add_layer(StaticLayer::from_occupancy_with_config(
            SIZE,
            SIZE,
            &occupancy,
            StaticLayerConfig::default(),
        )?)?;
        global.add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))?;
        global.add_layer(InflationLayer::new(INFLATION)?)?;
        let mut local = LayeredCostmap::new(Costmap2D::new(WINDOW, WINDOW, RES, 0.0, 0.0, 0)?)
            .with_rolling_window(true);
        local.add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))?;
        local.add_layer(InflationLayer::new(INFLATION)?)?;
        let known = local_costmap(occ)?;
        let tracker = MovingObstacleTracker::new(
            MovingObstacleTrackerConfig {
                map_margin: 0.15,
                ..Default::default()
            },
            &grid(&known)?,
        )?;
        Ok(Self {
            global,
            local,
            planner: RouteKeeper::new(
                CostmapPlanner::new(CostmapPlannerConfig::default())?,
                RouteKeeperConfig::default(),
            )?,
            controller: DiffDriveMppi::new(DiffDriveMppiConfig::default())?,
            tracker,
        })
    }

    fn clear(&mut self) {
        for map in [&mut self.global, &mut self.local] {
            if let Some(layer) = map.layer_mut::<ObstacleLayer>() {
                layer.reset();
            }
        }
    }
}

fn observe(map: &mut LayeredCostmap, seen: Pose2D, hits: &[Point2D], misses: &[Point2D]) {
    if let Some(layer) = map.layer_mut::<ObstacleLayer>() {
        layer.add_scan_with_misses(Point2D::new(seen.x, seen.y), hits, misses);
    }
    map.update_map(seen);
}

fn grid(map: &Costmap2D) -> Result<CostGrid<'_>> {
    Ok(CostGrid::new(
        map.data(),
        map.width(),
        map.height(),
        map.resolution(),
        Point2D::new(map.origin_x(), map.origin_y()),
    )?)
}

#[derive(Clone, Copy)]
enum Mode {
    Follow,
    /// Seconds left.
    Wait(f64),
    /// Yaw left and yaw at the last step.
    Spin(f64, f64),
    /// Distance left and position at the last step.
    BackUp(f64, Point2D),
}

/// One run; `run_navigation` in the harness must stay identical outside the
/// stack itself.
fn run(scenario: &Value, occ: &[bool]) -> Result<Value> {
    let number = |v: &Value| v.as_f64().unwrap_or(0.0);
    let s = &scenario["start"];
    let mut pose = Pose2D::new(number(&s[0]), number(&s[1]), number(&s[2]));
    let goal = Point2D::new(number(&scenario["goal"][0]), number(&scenario["goal"][1]));
    let world = with_boxes(occ, &boxes(scenario));
    let crossing: Vec<Mover> = serde_json::from_value(scenario["movers"].clone())?;
    let noise = &scenario["disturbances"];
    let measurement: Vec<[f64; 5]> = serde_json::from_value(noise["measurement"].clone())?;
    let gain: [f64; 2] = serde_json::from_value(noise["gain"].clone())?;
    let delay = noise["delay"].as_u64().unwrap_or(0) as usize;
    let mut pending = VecDeque::from(vec![(0.0, 0.0); delay]);

    let mut stack = Stack::new(occ)?;
    let monitor = EvasiveMonitor::new(EvasiveMonitorConfig {
        fixed: CollisionMonitorConfig {
            robot_radius: ROBOT_RADIUS,
            ..Default::default()
        },
        ..Default::default()
    })?;
    let mut fixed = Vec::new();
    let (mut hits, mut misses) = (Vec::new(), Vec::new());
    let (mut v, mut w) = (0.0, 0.0);
    let mut states = vec![[pose.x, pose.y, pose.yaw, v, w]];
    let (mut control_ms, mut plan_ms) = (Vec::new(), Vec::new());
    let mut status = "timeout";
    let mut mode = Mode::Follow;
    let (mut has_path, mut replan) = (false, true);
    let (mut failing, mut recoveries, mut cleared) = (0.0, 0, false);
    let (mut anchor, mut anchor_time) = (Point2D::new(pose.x, pose.y), 0.0);

    for k in 0..(number(&scenario["time_limit"]) / DT) as usize {
        let time = k as f64 * DT;
        let m = measurement.get(k).copied().unwrap_or([0.0; 5]);
        let seen = Pose2D::new(pose.x + m[0], pose.y + m[1], pose.yaw + m[2]);
        let here = Point2D::new(seen.x, seen.y);
        if (seen.x - goal.x).hypot(seen.y - goal.y) <= GOAL_TOLERANCE {
            status = "reached";
            break;
        }
        if k % COSTMAP_PERIOD == 0 {
            let (h, m) = scan(&world, &crossing, pose, k, time);
            (hits, misses) = (to_world(seen, &h), to_world(seen, &m));
            observe(&mut stack.local, seen, &hits, &misses);
            stack.tracker.update_scan(&hits, time);
            fixed = fixed_points(&hits, &stack.tracker.obstacles(time), 0.1);
        }
        let mut failed = false;
        if k % PLAN_PERIOD == 0 {
            observe(&mut stack.global, seen, &hits, &misses);
            replan = true;
        }
        if replan && matches!(mode, Mode::Follow) {
            replan = false;
            let t = Instant::now();
            let plan = stack.planner.plan(stack.global.costmap(), here, goal, time);
            plan_ms.push(t.elapsed().as_secs_f64() * 1e3);
            match plan {
                Ok(path) if path.points.len() >= 2 => {
                    stack.controller.set_path(&path.points)?;
                    has_path = true;
                }
                _ => failed = true,
            }
        }

        let t = Instant::now();
        let local = grid(stack.local.costmap())?;
        let mut command = (0.0, 0.0);
        match &mut mode {
            Mode::Follow => {
                let output = if has_path {
                    stack
                        .controller
                        .set_moving_obstacles(&stack.tracker.obstacles(time));
                    stack
                        .controller
                        .set_pending_commands(pending.iter().copied());
                    stack
                        .controller
                        .compute_velocity_commands(seen, v + m[3], w + m[4], &local)
                        .ok()
                } else {
                    None
                };
                if let Some(c) = output {
                    control_ms.push(t.elapsed().as_secs_f64() * 1e3);
                    command = (c.linear, c.angular);
                    failing = 0.0;
                } else {
                    failing += DT;
                    failed |= failing > FAILURE_TOLERANCE;
                }
                if (here.x - anchor.x).hypot(here.y - anchor.y) >= PROGRESS_RADIUS {
                    (anchor, anchor_time) = (here, time);
                    cleared = false;
                }
                failed |= time - anchor_time > PROGRESS_TIME;
            }
            Mode::Wait(left) => {
                *left -= DT;
                if *left <= 0.0 {
                    mode = Mode::Follow;
                }
            }
            Mode::Spin(left, last) => {
                let turned = seen.yaw - *last;
                *left -= turned;
                *last = seen.yaw;
                if *left <= 0.0 {
                    mode = Mode::Follow;
                } else {
                    command = (0.0, 1.0);
                }
            }
            Mode::BackUp(left, last) => {
                *left -= (here.x - last.x).hypot(here.y - last.y);
                *last = here;
                let (sin, cos) = seen.yaw.sin_cos();
                let blocked = (1..=6).map(|i| 0.05 * i as f64).any(|d| {
                    d <= left.max(0.05)
                        && stack
                            .local
                            .costmap()
                            .cost_at_world(seen.x - d * cos, seen.y - d * sin)
                            .map_or(true, |c| c >= INSCRIBED_INFLATED_OBSTACLE)
                });
                if *left <= 0.0 || blocked {
                    mode = Mode::Follow;
                } else {
                    command = (-0.15, 0.0);
                }
            }
        }

        if failed {
            // First clear the costmaps; if that did not help, go round the
            // recovery actions of Nav2's default tree.
            command = (0.0, 0.0);
            (anchor, anchor_time, failing) = (here, time, 0.0);
            replan = true;
            if !cleared {
                cleared = true;
                stack.clear();
            } else {
                if recoveries == MAX_RECOVERIES {
                    status = "gave up";
                    break;
                }
                match recoveries % 4 {
                    0 => stack.clear(),
                    1 => mode = Mode::Spin(1.57, seen.yaw),
                    2 => mode = Mode::Wait(5.0),
                    _ => mode = Mode::BackUp(0.3, here),
                }
                recoveries += 1;
                has_path = false;
                stack.controller.reset();
                stack.planner.reset();
            }
            observe(&mut stack.local, seen, &hits, &misses);
            observe(&mut stack.global, seen, &hits, &misses);
        } else if !matches!(mode, Mode::Follow) {
            (anchor, anchor_time, replan) = (here, time, true);
        }

        let state = MotionState {
            pose: seen,
            linear: v + m[3],
            angular: w + m[4],
            pending: pending.make_contiguous(),
        };
        let command = monitor.limit(&state, command, &fixed, &stack.tracker.obstacles(time));
        pending.push_back(command);
        let (cv, cw) = pending.pop_front().unwrap_or((0.0, 0.0));
        let (dv, dw) = (MAX_LINEAR_ACCEL * DT, MAX_ANGULAR_ACCEL * DT);
        v += (gain[0] * cv - v).clamp(-dv, dv);
        w += (gain[1] * cw - w).clamp(-dw, dw);
        pose = unicycle_step(pose, v, w, DT);
        states.push([pose.x, pose.y, pose.yaw, v, w]);
    }
    Ok(json!({
        "id": scenario["id"], "status": status, "states": states, "recoveries": recoveries,
        "compute_ms": control_ms, "plan_ms": plan_ms,
    }))
}

/// Metrics of one run.
#[derive(Clone)]
struct Run {
    reached: bool,
    /// Separate contacts with anything.
    contacts: usize,
    /// Contacts that began while the robot was driving towards the obstacle.
    own_contacts: usize,
    time: f64,
    length: f64,
    clearance: f64,
    yaw_accel: f64,
    accel: f64,
    recoveries: f64,
}

fn score(result: &Value, occ: &[bool], movers: &[Mover]) -> Result<Run> {
    let states: Vec<[f64; 5]> = serde_json::from_value(result["states"].clone())?;
    let (mut contacts, mut own_contacts, mut closest) = (0, 0, f64::INFINITY);
    let mut touching = false;
    for (k, s) in states.iter().enumerate() {
        let gap = |p: Point2D, k: usize| {
            movers
                .iter()
                .map(|m| m.distance(k as f64 * DT, p))
                .fold(clearance(occ, p), f64::min)
        };
        let here = gap(Point2D::new(s[0], s[1]), k);
        closest = closest.min(here);
        // The robot's body is a disc of 0.2 m; the stacks plan with 0.22 m.
        let touch = here < BODY_RADIUS;
        if touch && !touching {
            contacts += 1;
            // Would a small step along the current motion come closer?
            let step = 0.02 * s[3].signum();
            let next = gap(
                Point2D::new(s[0] + step * s[2].cos(), s[1] + step * s[2].sin()),
                k,
            );
            own_contacts += usize::from(s[3].abs() > 0.05 && next < here);
        }
        touching = touch;
    }
    Ok(Run {
        reached: result["status"] == "reached",
        contacts,
        own_contacts,
        time: (states.len() - 1) as f64 * DT,
        length: states
            .windows(2)
            .map(|s| (s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1]))
            .sum(),
        clearance: closest,
        yaw_accel: rms(states.windows(2).map(|s| (s[1][4] - s[0][4]) / DT)),
        accel: rms(states.windows(2).map(|s| (s[1][3] - s[0][3]) / DT)),
        recoveries: result["recoveries"].as_f64().unwrap_or(0.0),
    })
}

const BODY_RADIUS: f64 = 0.2;

/// Score every `results_*.json`; returns the report section.
pub fn compare(dir: &Path) -> Result<String> {
    let base = dir.join("nav2_navigation");
    let Ok(spec) = fs::read_to_string(base.join("scenarios.json")) else {
        return Ok(String::new());
    };
    let spec: Value = serde_json::from_str(&spec)?;
    let scenarios = spec["scenarios"].as_array().cloned().unwrap_or_default();
    let occ = read_pgm(&dir.join("nav2/map.pgm"))?;
    let mut stacks = Vec::new();
    for file in super::results_files(&base)? {
        let data: Value = serde_json::from_str(&fs::read_to_string(&file)?)?;
        let mut runs: Vec<Option<Run>> = vec![None; scenarios.len()];
        let (mut control_ms, mut plan_ms) = (Vec::new(), Vec::new());
        for result in data["results"].as_array().into_iter().flatten() {
            let id = result["id"].as_u64().unwrap_or(u64::MAX) as usize;
            let Some(s) = scenarios.get(id) else {
                continue;
            };
            let movers: Vec<Mover> = serde_json::from_value(s["movers"].clone())?;
            runs[id] = Some(score(result, &with_boxes(&occ, &boxes(s)), &movers)?);
            for (key, all) in [("compute_ms", &mut control_ms), ("plan_ms", &mut plan_ms)] {
                all.extend(
                    result[key]
                        .as_array()
                        .into_iter()
                        .flatten()
                        .filter_map(Value::as_f64),
                );
            }
        }
        let name = data["stack"].as_str().unwrap_or("?").to_string();
        stacks.push((name, runs, control_ms, plan_ms));
    }

    let mut report = String::from("## Whole stack: laser, costmaps, replanning, control, recovery\n\nTime, length, clearance and smoothness are averaged over the runs every stack finished without contact.\n\n");
    let mut per_run = Vec::new();
    for (kind, title) in [
        ("mapped", "nothing off the map"),
        ("boxes", "two boxes the map does not show"),
        ("busy", "the same boxes and three moving ones"),
    ] {
        report.push_str(&format!("### {title}\n\n| Stack | Reached, no contact | Reached | Runs with contact | Contacts (own fault) | Recoveries | Time [s] | Length [m] | Mean min clearance [m] | RMS yaw accel [rad/s²] | RMS accel [m/s²] | Control / plan, median [ms] |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n"));
        let ids: Vec<usize> = (0..scenarios.len())
            .filter(|&i| scenarios[i]["kind"] == kind)
            .collect();
        let good = |i: usize| {
            stacks.iter().all(|(_, runs, _, _)| {
                runs[i]
                    .as_ref()
                    .is_some_and(|r| r.reached && r.contacts == 0)
            })
        };
        for (name, runs, control_ms, plan_ms) in &stacks {
            let all: Vec<&Run> = ids.iter().filter_map(|&i| runs[i].as_ref()).collect();
            let shared: Vec<&Run> = ids
                .iter()
                .filter(|&&i| good(i))
                .filter_map(|&i| runs[i].as_ref())
                .collect();
            let average =
                |f: fn(&Run) -> f64| mean(&shared.iter().map(|r| f(r)).collect::<Vec<_>>());
            let count = |f: fn(&Run) -> bool| all.iter().filter(|r| f(r)).count();
            report.push_str(&format!(
                "| {name} | {}/{} | {} | {} | {} ({}) | {} | {:.1} | {:.2} | {:.3} | {:.2} | {:.2} | {:.2} / {:.2} |\n",
                count(|r| r.reached && r.contacts == 0),
                all.len(),
                count(|r| r.reached),
                count(|r| r.contacts > 0),
                all.iter().map(|r| r.contacts).sum::<usize>(),
                all.iter().map(|r| r.own_contacts).sum::<usize>(),
                all.iter().map(|r| r.recoveries).sum::<f64>(),
                average(|r| r.time),
                average(|r| r.length),
                average(|r| r.clearance),
                average(|r| r.yaw_accel),
                average(|r| r.accel),
                median(control_ms),
                median(plan_ms),
            ));
            for &i in &ids {
                if let Some(r) = &runs[i] {
                    per_run.push(json!({
                        "stack": name, "kind": kind, "id": i, "reached": r.reached,
                        "contacts": r.contacts, "own_contacts": r.own_contacts,
                        "time": r.time, "length": r.length, "clearance": r.clearance,
                        "yaw_accel": r.yaw_accel, "accel": r.accel, "recoveries": r.recoveries,
                    }));
                }
            }
        }
        report.push('\n');
    }
    write(&base.join("scores.json"), serde_json::to_string(&per_run)?)?;
    Ok(report)
}
