//! Closed-loop path tracking, against Nav2's RPP and MPPI plugins.
//!
//! Every controller drives the same simulated robot along the same paths,
//! one control step at a time. Some scenarios add boxes that the
//! costmap knows but the path does not, or only after replanning; others add
//! measurement noise and delay, or boxes that keep crossing the path.

use std::fs;
use std::path::Path;
use std::time::Instant;

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::control::diff_drive_mppi::{CostGrid, DiffDriveMppi, DiffDriveMppiConfig};
use rust_robotics::control::moving_obstacle_tracker::{
    MovingObstacleTracker, MovingObstacleTrackerConfig,
};
use rust_robotics::control::regulated_pure_pursuit::{
    first_collision_along_arc, unicycle_step, RegulatedPurePursuit, RegulatedPurePursuitConfig,
};
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::planning::costmap::{
    Costmap2D, CostmapPlanner, CostmapPlannerConfig, InflationLayerConfig,
    INSCRIBED_INFLATED_OBSTACLE,
};
use serde_json::{json, Value};

use super::{mean, median, nav2_costmap_with, read_pgm, write, Result, RES, ROBOT_RADIUS, SIZE};

pub(super) const DT: f64 = 0.05;
pub(super) const GOAL_TOLERANCE: f64 = 0.25;
/// Acceleration limits of the simulated base (nav2_bringup's
/// velocity_smoother values).
pub(super) const MAX_LINEAR_ACCEL: f64 = 2.5;
pub(super) const MAX_ANGULAR_ACCEL: f64 = 3.2;
/// Consecutive seconds without a command before a run is given up
/// (nav2_bringup's `failure_tolerance`).
const BLOCKED_PATIENCE: f64 = 0.3;
/// Period of costmap updates, in steps (nav2_bringup's local costmap: 5 Hz).
pub(super) const COSTMAP_PERIOD: usize = 4;
/// Inflation of nav2_bringup's local costmap.
const INFLATION: InflationLayerConfig = InflationLayerConfig {
    inflation_radius: 0.7,
    cost_scaling_factor: 3.0,
    inscribed_radius: ROBOT_RADIUS,
    inflate_unknown: false,
};

/// Occupied cells `[x0, x1) x [y0, y1)`.
pub(super) type CellBox = [usize; 4];

/// A 0.3 m square that shuttles across the path, like a person who does not
/// give way.
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
pub(super) struct Mover {
    centre: [f64; 2],
    /// Unit direction of travel.
    along: [f64; 2],
    speed: f64,
    /// Offset into the shuttle, in metres travelled.
    phase: f64,
}

impl Mover {
    pub(super) const HALF_SIDE: f64 = 0.15;
    const REACH: f64 = 1.2;

    pub(super) fn position(&self, time: f64) -> Point2D {
        let s = (self.phase + self.speed * time).rem_euclid(4.0 * Self::REACH);
        let offset = (s - 2.0 * Self::REACH).abs() - Self::REACH;
        Point2D::new(
            self.centre[0] + offset * self.along[0],
            self.centre[1] + offset * self.along[1],
        )
    }

    fn cells(&self, time: f64) -> CellBox {
        let p = self.position(time);
        let low = |v: f64| ((v - Self::HALF_SIDE) / RES).round().max(0.0) as usize;
        let side = (2.0 * Self::HALF_SIDE / RES).round() as usize;
        let (x, y) = (low(p.x).min(SIZE - side), low(p.y).min(SIZE - side));
        [x, y, x + side, y + side]
    }

    /// Distance from `p` to the square at `time`.
    pub(super) fn distance(&self, time: f64, p: Point2D) -> f64 {
        let c = self.position(time);
        let gap = |a: f64, b: f64| ((a - b).abs() - Self::HALF_SIDE).max(0.0);
        gap(p.x, c.x).hypot(gap(p.y, c.y))
    }
}

fn normal(rng: &mut StdRng) -> f64 {
    (-2.0 * (1.0 - rng.random::<f64>()).ln()).sqrt()
        * (std::f64::consts::TAU * rng.random::<f64>()).cos()
}

/// Localization error (3 cm and 0.02 rad, drifting over about a second),
/// speed measurement noise, 0.1 s of command delay and a base that drives up
/// to 10 % too fast or slow.
pub(super) fn disturbances(steps: usize, rng: &mut StdRng) -> Value {
    let mut drift = [0.0; 3];
    let sigma = [0.03, 0.03, 0.02];
    let rows: Vec<[f64; 5]> = (0..steps)
        .map(|_| {
            for (d, s) in drift.iter_mut().zip(sigma) {
                *d = 0.95 * *d + (1.0f64 - 0.95 * 0.95).sqrt() * s * normal(rng);
            }
            [
                drift[0],
                drift[1],
                drift[2],
                0.02 * normal(rng),
                0.03 * normal(rng),
            ]
        })
        .collect();
    json!({
        "measurement": rows, "delay": 2,
        "gain": [rng.random_range(0.9..1.1), rng.random_range(0.9..1.1)],
    })
}

pub(super) fn movers(path: &[Point2D], rng: &mut StdRng) -> Vec<Mover> {
    [0.25, 0.5, 0.75]
        .iter()
        .map(|share| {
            let i = (share * path.len() as f64) as usize;
            let (a, b) = (path[i.saturating_sub(5)], path[(i + 5).min(path.len() - 1)]);
            let d = (b.x - a.x).hypot(b.y - a.y).max(1e-9);
            Mover {
                centre: [path[i].x, path[i].y],
                along: [-(b.y - a.y) / d, (b.x - a.x) / d],
                speed: rng.random_range(0.2..0.5),
                phase: rng.random_range(0.0..4.0 * Mover::REACH),
            }
        })
        .collect()
}

pub(super) fn with_boxes(occ: &[bool], boxes: &[CellBox]) -> Vec<bool> {
    let mut occ = occ.to_vec();
    for &[x0, y0, x1, y1] in boxes {
        for y in y0..y1 {
            occ[y * SIZE + x0..y * SIZE + x1].fill(true);
        }
    }
    occ
}

pub(super) fn local_costmap(occ: &[bool]) -> Result<Costmap2D> {
    Ok(nav2_costmap_with(occ, INFLATION)?.costmap().clone())
}

/// Two 0.2-0.3 m boxes on the path, off centre by up to 0.1 m, that leave a
/// way round near the path. `None` if this path offers no such place.
pub(super) fn place_boxes(
    occ: &[bool],
    path: &[Point2D],
    planner: &mut CostmapPlanner,
    rng: &mut StdRng,
) -> Result<Option<Vec<CellBox>>> {
    let goal = path[path.len() - 1];
    let mut boxes: Vec<CellBox> = Vec::new();
    for share in [0.33, 0.67] {
        for _ in 0..30 {
            let at = (share + rng.random_range(-0.12..0.12)) * path.len() as f64;
            let p = path[at as usize];
            let far = |q: Point2D| (q.x - p.x).hypot(q.y - p.y) > 1.5;
            if !(far(path[0]) && far(goal)) {
                continue;
            }
            let mut side = || rng.random_range(4..=6);
            let (w, h): (usize, usize) = (side(), side());
            let x0 = ((p.x + rng.random_range(-0.1..0.1)) / RES) as usize - w / 2;
            let y0 = ((p.y + rng.random_range(-0.1..0.1)) / RES) as usize - h / 2;
            let mut candidate = boxes.clone();
            candidate.push([x0, y0, x0 + w, y0 + h]);
            let map = local_costmap(&with_boxes(occ, &candidate))?;
            let Ok(detour) = planner.plan(&map, path[0], goal) else {
                continue;
            };
            // The way round must stay close, or only a new plan could help.
            let near = detour
                .points
                .iter()
                .all(|q| path.iter().any(|r| (q.x - r.x).hypot(q.y - r.y) < 0.9));
            if near {
                boxes = candidate;
                break;
            }
        }
    }
    Ok((boxes.len() == 2).then_some(boxes))
}

/// Append a scenario and return its index.
fn add(scenarios: &mut Vec<Value>, kind: &str, path: &[Point2D], boxes: Vec<CellBox>) -> usize {
    // Start along the path, as after a turn towards it.
    let ahead = path[path.len().min(6) - 1];
    let yaw = (ahead.y - path[0].y).atan2(ahead.x - path[0].x);
    scenarios.push(json!({
        "id": scenarios.len(), "kind": kind, "boxes": boxes,
        "start": [path[0].x, path[0].y, yaw],
        "path": path.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>(),
        "time_limit": 10.0 + 3.0 * path_length(path) / 0.5,
    }));
    scenarios.len() - 1
}

/// Write `scenarios.json` and our own controllers' results.
pub fn export(dir: &Path, count: usize, seed: u64) -> Result<()> {
    let occ = read_pgm(&dir.join("nav2/map.pgm"))?;
    let plans: Value = serde_json::from_str(&fs::read_to_string(
        dir.join("nav2/results_rust_costmap_astar.json"),
    )?)?;
    let mut planner = CostmapPlanner::new(CostmapPlannerConfig::default())?;
    let mut rng = StdRng::seed_from_u64(101 + seed);
    let mut scenarios = Vec::new();
    let (mut clear, mut boxed) = (0, 0);
    for plan in plans["results"].as_array().into_iter().flatten() {
        let path = points(&plan["path"]);
        if path.len() < 2 {
            continue;
        }
        if clear < count {
            add(&mut scenarios, "clear", &path, Vec::new());
            let (noisy, moving) = (
                add(&mut scenarios, "noisy", &path, Vec::new()),
                add(&mut scenarios, "moving", &path, Vec::new()),
            );
            let steps = |s: &Value| (s["time_limit"].as_f64().unwrap_or(0.0) / DT) as usize;
            let mut extra = StdRng::seed_from_u64(1000 * seed + clear as u64);
            let n = steps(&scenarios[noisy]);
            scenarios[noisy]["disturbances"] = disturbances(n, &mut extra);
            let crossing = movers(&path, &mut extra);
            let frames: Vec<Vec<CellBox>> = (0..=n / COSTMAP_PERIOD)
                .map(|k| {
                    let time = (k * COSTMAP_PERIOD) as f64 * DT;
                    crossing.iter().map(|m| m.cells(time)).collect()
                })
                .collect();
            scenarios[moving]["frames"] = json!(frames);
            scenarios[moving]["movers"] = json!(crossing);
            // Waiting for someone to pass is not a failure.
            scenarios[moving]["blocked_patience"] = json!(5.0);
            clear += 1;
        }
        if boxed < count {
            if let Some(boxes) = place_boxes(&occ, &path, &mut planner, &mut rng)? {
                // The same boxes after replanning, as Nav2 does every second.
                let map = local_costmap(&with_boxes(&occ, &boxes))?;
                let detour = planner.plan(&map, path[0], path[path.len() - 1])?;
                add(&mut scenarios, "boxes", &path, boxes.clone());
                add(&mut scenarios, "replanned", &detour.points, boxes);
                boxed += 1;
            }
        }
    }
    let spec = json!({
        "dt": DT, "goal_tolerance": GOAL_TOLERANCE,
        "max_linear_accel": MAX_LINEAR_ACCEL, "max_angular_accel": MAX_ANGULAR_ACCEL,
        "blocked_patience": BLOCKED_PATIENCE, "costmap_period": COSTMAP_PERIOD,
        "scenarios": scenarios,
    });
    let out = dir.join("nav2_control");
    write(&out.join("scenarios.json"), serde_json::to_string(&spec)?)?;

    for name in ["RPP", "MPPI"] {
        let mut results = Vec::new();
        for s in &scenarios {
            results.push(run(name, s, &occ)?);
        }
        write(
            &out.join(format!("results_rust_{name}.json")),
            serde_json::to_string(&json!({
                "kind": "nav2_control", "controller": format!("RustRobotics {name}"),
                "results": results,
            }))?,
        )?;
    }
    println!(
        "control: {clear} clear and {boxed} boxed scenarios -> {}",
        out.display()
    );
    Ok(())
}

pub(super) fn points(value: &Value) -> Vec<Point2D> {
    value
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|p| Some(Point2D::new(p[0].as_f64()?, p[1].as_f64()?)))
        .collect()
}

pub(super) fn path_length(path: &[Point2D]) -> f64 {
    path.windows(2)
        .map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y))
        .sum()
}

pub(super) fn boxes(scenario: &Value) -> Vec<CellBox> {
    serde_json::from_value(scenario["boxes"].clone()).unwrap_or_default()
}

/// A controller step: command from costmap, pose and speeds; `None` when
/// blocked.
type Step<'a> = Box<dyn FnMut(&Costmap2D, Pose2D, f64, f64) -> Option<(f64, f64)> + 'a>;

fn run(name: &str, scenario: &Value, occ: &[bool]) -> Result<Value> {
    let path = points(&scenario["path"]);
    let step: Step = if name == "RPP" {
        let mut rpp = RegulatedPurePursuit::new(RegulatedPurePursuitConfig::default())?;
        let path = &path;
        Box::new(move |map, pose, v, _| {
            let distance = map
                .cost_at_world(pose.x, pose.y)
                .map(|c| INFLATION.distance_at_cost(c));
            let command = rpp
                .compute_velocity_commands(pose, v, path, DT, distance)
                .ok()?;
            // Nav2 looks ahead one second, but not past the carrot.
            let carrot = (command.carrot.x - pose.x).hypot(command.carrot.y - pose.y);
            let horizon = if command.linear > 0.0 {
                (carrot / command.linear).min(1.0)
            } else {
                1.0
            };
            let hit = first_collision_along_arc(
                pose,
                command.linear,
                command.angular,
                horizon,
                DT,
                |p| {
                    map.cost_at_world(p.x, p.y)
                        .map_or(true, |c| c >= INSCRIBED_INFLATED_OBSTACLE)
                },
            );
            hit.is_none().then_some((command.linear, command.angular))
        })
    } else {
        let mut mppi = DiffDriveMppi::new(DiffDriveMppiConfig::default())?;
        mppi.set_path(&path)?;
        // The tracker sees the known map and the costmaps, no more than Nav2.
        let known = local_costmap(occ)?;
        let known = CostGrid::new(known.data(), SIZE, SIZE, RES, Point2D::new(0.0, 0.0))?;
        let mut tracker =
            MovingObstacleTracker::new(MovingObstacleTrackerConfig::default(), &known)?;
        let mut k = 0;
        Box::new(move |map, pose, v, w| {
            let grid = CostGrid::new(map.data(), SIZE, SIZE, RES, Point2D::new(0.0, 0.0)).ok()?;
            let time = k as f64 * DT;
            if k % COSTMAP_PERIOD == 0 {
                tracker.update(&grid, time).ok()?;
            }
            k += 1;
            mppi.set_moving_obstacles(&tracker.obstacles(time));
            let command = mppi.compute_velocity_commands(pose, v, w, &grid).ok()?;
            Some((command.linear, command.angular))
        })
    };
    let mut result = simulate(scenario, &path, occ, step)?;
    result["id"] = scenario["id"].clone();
    Ok(result)
}

/// The simulator; `run_controller` in scripts/parity/nav2_harness/main.cpp
/// must stay identical.
fn simulate(scenario: &Value, path: &[Point2D], occ: &[bool], mut step: Step) -> Result<Value> {
    let number = |v: &Value| v.as_f64().unwrap_or(0.0);
    let s = &scenario["start"];
    let mut pose = Pose2D::new(number(&s[0]), number(&s[1]), number(&s[2]));
    let goal = path[path.len() - 1];
    let (mut v, mut w, mut blocked) = (0.0, 0.0, 0.0);
    let mut states = vec![[pose.x, pose.y, pose.yaw, v, w]];
    let mut times = Vec::new();
    let mut status = "timeout";
    let patience = scenario["blocked_patience"]
        .as_f64()
        .unwrap_or(BLOCKED_PATIENCE);
    let frames: Vec<Vec<CellBox>> =
        serde_json::from_value(scenario["frames"].clone()).unwrap_or_default();
    let noise = &scenario["disturbances"];
    let measurement: Vec<[f64; 5]> =
        serde_json::from_value(noise["measurement"].clone()).unwrap_or_default();
    let delay = noise["delay"].as_u64().unwrap_or(0) as usize;
    let gain: [f64; 2] = serde_json::from_value(noise["gain"].clone()).unwrap_or([1.0, 1.0]);
    let mut pending = std::collections::VecDeque::from(vec![(0.0, 0.0); delay]);
    let fixed = with_boxes(occ, &boxes(scenario));
    let mut map = local_costmap(&fixed)?;
    for k in 0..(number(&scenario["time_limit"]) / DT) as usize {
        if (pose.x - goal.x).hypot(pose.y - goal.y) <= GOAL_TOLERANCE {
            status = "reached";
            break;
        }
        if k % COSTMAP_PERIOD == 0 {
            if let Some(frame) = frames.get(k / COSTMAP_PERIOD) {
                map = local_costmap(&with_boxes(&fixed, frame))?;
            }
        }
        let m = measurement.get(k).copied().unwrap_or([0.0; 5]);
        let seen = Pose2D::new(pose.x + m[0], pose.y + m[1], pose.yaw + m[2]);
        let t = Instant::now();
        let command = step(&map, seen, v + m[3], w + m[4]);
        let elapsed = t.elapsed().as_secs_f64() * 1e3;
        if command.is_some() {
            times.push(elapsed);
            blocked = 0.0;
        } else {
            blocked += DT;
            if blocked > patience {
                status = "blocked";
                break;
            }
        }
        pending.push_back(command.unwrap_or((0.0, 0.0)));
        let (cv, cw) = pending.pop_front().unwrap_or((0.0, 0.0));
        let (cv, cw) = (gain[0] * cv, gain[1] * cw);
        let (dv, dw) = (MAX_LINEAR_ACCEL * DT, MAX_ANGULAR_ACCEL * DT);
        v += (cv - v).clamp(-dv, dv);
        w += (cw - w).clamp(-dw, dw);
        pose = unicycle_step(pose, v, w, DT);
        states.push([pose.x, pose.y, pose.yaw, v, w]);
    }
    Ok(json!({"status": status, "states": states, "compute_ms": times}))
}

/// Metrics of one run.
#[derive(Clone)]
struct Run {
    reached: bool,
    collided: bool,
    time: f64,
    /// RMS distance from the path.
    tracking: f64,
    worst_tracking: f64,
    clearance: f64,
    /// RMS yaw acceleration.
    yaw_accel: f64,
    /// RMS forward acceleration.
    accel: f64,
}

/// Distance from `p` to the nearest occupied cell's square, up to 1 m.
pub(super) fn clearance(occ: &[bool], p: Point2D) -> f64 {
    let (cx, cy) = ((p.x / RES) as i64, (p.y / RES) as i64);
    let mut best: f64 = 1.0;
    for y in (cy - 20).max(0)..(cy + 21).min(SIZE as i64) {
        for x in (cx - 20).max(0)..(cx + 21).min(SIZE as i64) {
            if occ[y as usize * SIZE + x as usize] {
                let gap =
                    |v: f64, c: i64| (c as f64 * RES - v).max(v - (c + 1) as f64 * RES).max(0.0);
                best = best.min(gap(p.x, x).hypot(gap(p.y, y)));
            }
        }
    }
    best
}

fn distance_to_path(path: &[Point2D], p: Point2D) -> f64 {
    path.windows(2)
        .map(|w| {
            let (dx, dy) = (w[1].x - w[0].x, w[1].y - w[0].y);
            let t = ((p.x - w[0].x) * dx + (p.y - w[0].y) * dy) / (dx * dx + dy * dy).max(1e-12);
            let t = t.clamp(0.0, 1.0);
            (w[0].x + t * dx - p.x).hypot(w[0].y + t * dy - p.y)
        })
        .fold(f64::INFINITY, f64::min)
}

pub(super) fn rms(values: impl Iterator<Item = f64>) -> f64 {
    let (sum, n) = values.fold((0.0, 0), |(s, n), v| (s + v * v, n + 1));
    (sum / f64::from(n.max(1))).sqrt()
}

fn score(result: &Value, path: &[Point2D], occ: &[bool], map: &Costmap2D, movers: &[Mover]) -> Run {
    let states: Vec<[f64; 5]> =
        serde_json::from_value(result["states"].clone()).unwrap_or_default();
    let positions = || states.iter().map(|s| Point2D::new(s[0], s[1]));
    let crossing = states.iter().enumerate().flat_map(|(k, s)| {
        let p = Point2D::new(s[0], s[1]);
        movers.iter().map(move |m| m.distance(k as f64 * DT, p))
    });
    let crossing = crossing.fold(f64::INFINITY, f64::min);
    let errors: Vec<f64> = positions().map(|p| distance_to_path(path, p)).collect();
    Run {
        reached: result["status"] == "reached",
        // Nav2's own criterion: the centre is in an inscribed or lethal cell.
        // Moving boxes are checked at their true position.
        collided: crossing < ROBOT_RADIUS
            || positions().any(|p| {
                map.cost_at_world(p.x, p.y)
                    .map_or(true, |c| c >= INSCRIBED_INFLATED_OBSTACLE)
            }),
        time: states.len().saturating_sub(1) as f64 * DT,
        tracking: rms(errors.iter().copied()),
        worst_tracking: errors.iter().copied().fold(0.0, f64::max),
        clearance: positions()
            .map(|p| clearance(occ, p))
            .fold(crossing, f64::min),
        yaw_accel: rms(states.windows(2).map(|s| (s[1][4] - s[0][4]) / DT)),
        accel: rms(states.windows(2).map(|s| (s[1][3] - s[0][3]) / DT)),
    }
}

/// Score every `results_*.json`; returns the report section.
pub fn compare(dir: &Path) -> Result<String> {
    let base = dir.join("nav2_control");
    let Ok(spec) = fs::read_to_string(base.join("scenarios.json")) else {
        return Ok(String::new());
    };
    let spec: Value = serde_json::from_str(&spec)?;
    let scenarios = spec["scenarios"].as_array().cloned().unwrap_or_default();
    let base_occ = read_pgm(&dir.join("nav2/map.pgm"))?;
    let worlds: Vec<(Vec<bool>, Costmap2D, Vec<Point2D>)> = scenarios
        .iter()
        .map(|s| {
            let occ = with_boxes(&base_occ, &boxes(s));
            let map = local_costmap(&occ)?;
            Ok((occ, map, points(&s["path"])))
        })
        .collect::<Result<_>>()?;

    let mut controllers = Vec::new();
    for file in super::results_files(&base)? {
        let data: Value = serde_json::from_str(&fs::read_to_string(&file)?)?;
        let mut times = Vec::new();
        let mut runs: Vec<Option<Run>> = vec![None; scenarios.len()];
        for result in data["results"].as_array().into_iter().flatten() {
            let id = result["id"].as_u64().unwrap_or(u64::MAX) as usize;
            let Some((occ, map, path)) = worlds.get(id) else {
                continue;
            };
            times.extend(
                result["compute_ms"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .filter_map(Value::as_f64),
            );
            let movers: Vec<Mover> =
                serde_json::from_value(scenarios[id]["movers"].clone()).unwrap_or_default();
            runs[id] = Some(score(result, path, occ, map, &movers));
        }
        let name = data["controller"].as_str().unwrap_or("?").to_string();
        controllers.push((name, runs, times));
    }

    let mut report = String::from("## Closed-loop path tracking\n\nTracking, time, clearance and smoothness are averaged over the scenarios every controller of the same family (RPP or MPPI) finished without a collision.\n\n");
    let mut per_run = Vec::new();
    for (kind, title) in [
        ("clear", "path free"),
        ("boxes", "two boxes on the path, no replanning"),
        ("replanned", "the same boxes, path replanned around them"),
        (
            "noisy",
            "path free, with measurement noise, delay and drive error",
        ),
        ("moving", "three moving boxes crossing the path"),
    ] {
        report.push_str(&format!("### {title}\n\n| Controller | Reached | Collided | Time [s] | RMS off path [m] | Worst off path [m] | Mean min clearance [m] | Worst clearance [m] | RMS yaw accel [rad/s²] | RMS accel [m/s²] | Compute median / p99 [ms] |\n|---|---|---|---|---|---|---|---|---|---|---|\n"));
        let ids: Vec<usize> = (0..scenarios.len())
            .filter(|&i| scenarios[i]["kind"] == kind)
            .collect();
        for (name, runs, times) in &controllers {
            let family = name.rsplit(' ').next().unwrap_or(name);
            let good = |i: usize| {
                controllers
                    .iter()
                    .filter(|(n, _, _)| n.ends_with(family))
                    .all(|(_, r, _)| r[i].as_ref().is_some_and(|r| r.reached && !r.collided))
            };
            let all: Vec<&Run> = ids.iter().filter_map(|&i| runs[i].as_ref()).collect();
            let shared: Vec<&Run> = ids
                .iter()
                .filter(|&&i| good(i))
                .filter_map(|&i| runs[i].as_ref())
                .collect();
            let average =
                |f: fn(&Run) -> f64| mean(&shared.iter().map(|r| f(r)).collect::<Vec<_>>());
            let mut sorted = times.clone();
            sorted.sort_by(f64::total_cmp);
            let p99 = sorted
                .get(sorted.len() * 99 / 100)
                .copied()
                .unwrap_or(f64::NAN);
            report.push_str(&format!(
                "| {name} | {}/{} | {} | {:.1} | {:.3} | {:.3} | {:.3} | {:.3} | {:.2} | {:.2} | {:.2} / {:.2} |\n",
                all.iter().filter(|r| r.reached && !r.collided).count(),
                all.len(),
                all.iter().filter(|r| r.collided).count(),
                average(|r| r.time),
                average(|r| r.tracking),
                average(|r| r.worst_tracking),
                average(|r| r.clearance),
                shared.iter().map(|r| r.clearance).fold(f64::INFINITY, f64::min),
                average(|r| r.yaw_accel),
                average(|r| r.accel),
                median(times),
                p99,
            ));
            for &i in &ids {
                if let Some(r) = &runs[i] {
                    per_run.push(json!({
                        "controller": name, "kind": kind, "id": i, "reached": r.reached,
                        "collided": r.collided, "time": r.time, "tracking": r.tracking,
                        "worst_tracking": r.worst_tracking, "clearance": r.clearance,
                        "yaw_accel": r.yaw_accel, "accel": r.accel,
                    }));
                }
            }
        }
        report.push('\n');
    }
    // For paired statistics across several problem sets.
    write(&base.join("scores.json"), serde_json::to_string(&per_run)?)?;
    Ok(report)
}
