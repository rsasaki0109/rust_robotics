//! Drives of robots that are not round through places where their heading
//! matters, for [`Navigator`](rust_robotics::navigation::Navigator) and Nav2
//! (`scripts/parity/nav2_stranded.py --long`).

use std::fmt::Write as _;
use std::path::Path;

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::core::{normalize_angle, Point2D, Pose2D};
use rust_robotics::navigation::{Footprint, NavigationStatus};
use rust_robotics::planning::costmap::{
    Costmap2D, HeadingMask, InflationLayer, InflationLayerConfig, LayeredCostmap, OrientedPlanner,
    OrientedPlannerConfig, StaticLayer,
};
use serde_json::{json, Value};

use super::stranded::{self, fits, Block, Case, HEIGHT, RES, WIDTH};
use super::{write, Result};

const KINDS: [(&str, &str); 5] = [
    ("door", "Door narrower than the robot is long"),
    ("bend", "Alley with two right angles"),
    ("alley", "Starts nose first in a dead end"),
    ("park", "Goal in a bay, nose or tail first"),
    ("clutter", "Furniture, some not on the map"),
];
/// Room beside the robot that every way has \[m\].
const SPARE: f64 = 0.03;

pub(super) const RESULTS: [&str; 3] = [
    "results_rust.json",
    "results_nav2.json",
    "results_nav2_careful.json",
];

/// Whether there is a way, on the map as it really is.
pub(super) fn has_way(case: &Case, shape: &Footprint) -> bool {
    let cells: Vec<i8> = case
        .cells(true)
        .iter()
        .map(|&c| 100 * i8::from(c))
        .collect();
    let blank = Costmap2D::new(WIDTH, HEIGHT, RES, 0.0, 0.0, 0).expect("valid size");
    let mut map = LayeredCostmap::new(blank);
    let wider = shape.padded(SPARE);
    let inflation = InflationLayerConfig {
        inscribed_radius: wider.inscribed_radius(),
        ..Default::default()
    };
    map.add_layer(StaticLayer::from_occupancy(WIDTH, HEIGHT, &cells).expect("valid size"))
        .expect("fits");
    map.add_layer(InflationLayer::new(inflation).expect("valid"))
        .expect("fits");
    map.update_map(Pose2D::origin());
    let mut mask = HeadingMask::new(&wider, 0.0, RES).expect("valid");
    mask.update(map.costmap(), false, |_| false);
    let planner = OrientedPlanner::new(OrientedPlannerConfig::default()).expect("valid");
    let plan = planner.plan(map.costmap(), &mask, case.start, case.goal, case.goal_yaw);
    plan.is_ok()
}

/// To the cells.
pub(super) fn snap(v: f64) -> f64 {
    (v / RES).round() * RES
}

/// Its outline, corners, length, width, and how far it reaches forwards.
pub(super) fn robot(rng: &mut StdRng) -> (Footprint, Vec<Point2D>, f64, f64, f64) {
    let (length, width) = (rng.random_range(0.7..1.1), rng.random_range(0.4..0.6));
    // Some turn about a point behind the middle.
    let front = length * [0.5, 0.65][rng.random_range(0..2)];
    let half = width / 2.0;
    let corners = [
        (front, half),
        (front, -half),
        (front - length, -half),
        (front - length, half),
    ];
    let corners =
        corners.map(|(x, y)| Point2D::new((x * 1e3f64).round() / 1e3, (y * 1e3f64).round() / 1e3));
    let shape = Footprint::polygon(corners.to_vec()).expect("four corners");
    (shape, corners.to_vec(), length, width, front)
}

fn case(kind: &'static str, rng: &mut StdRng) -> (Case, Vec<Point2D>) {
    let side = |rng: &mut StdRng| if rng.random_bool(0.5) { 1.0 } else { -1.0 };
    loop {
        let mut case = stranded::case_of(&["nothing"], rng);
        case.kind = kind;
        case.known.clear();
        let (shape, corners, length, width, front) = robot(rng);
        case.start.x = rng.random_range(0.8..3.5);
        case.goal.x = rng.random_range(6.5..9.2);
        let wide = snap(width + rng.random_range(0.15..0.4));
        let mut boxes = 5;
        match kind {
            "door" => {
                let low = snap(rng.random_range(0.6..4.6));
                case.known = vec![[4.9, 0.0, 5.1, low], [4.9, low + wide, 5.1, 6.0]];
            }
            "bend" => {
                // In at one height, out at another.
                let (a, b) = (
                    snap(rng.random_range(0.5..2.0)),
                    snap(rng.random_range(3.5..4.8)),
                );
                let (a, b) = if rng.random_bool(0.5) { (a, b) } else { (b, a) };
                let left = snap(rng.random_range(4.5..5.0));
                let right = left + wide;
                let (low, high) = (a.min(b), a.max(b) + wide);
                case.known = vec![
                    [3.8, 0.0, left, a],
                    [3.8, a + wide, left, 6.0],
                    [right, 0.0, 6.2, b],
                    [right, b + wide, 6.2, 6.0],
                    [left, 0.0, right, low],
                    [left, high, right, 6.0],
                ];
                boxes = 3;
            }
            "alley" => {
                let low = snap(rng.random_range(1.0..4.0));
                let deep = snap(rng.random_range(1.6..2.6));
                case.known = vec![[0.0, 0.0, deep, low], [0.0, low + wide, deep, 6.0]];
                case.start = Pose2D::new(
                    0.1 + front + rng.random_range(0.1..0.3),
                    low + wide / 2.0 + rng.random_range(-0.03..0.03),
                    std::f64::consts::PI,
                );
            }
            "park" => {
                let low = snap(rng.random_range(0.6..4.4));
                let edge = snap(9.9 - length - rng.random_range(0.3..0.6));
                case.known = vec![
                    [edge, low - 0.2, 9.9, low],
                    [edge, low + wide, 9.9, low + wide + 0.2],
                ];
                let tail_first = rng.random_bool(0.5);
                let ahead = if tail_first { length - front } else { front };
                case.goal = Point2D::new(9.9 - ahead - 0.15, low + wide / 2.0);
                case.goal_yaw = Some(if tail_first {
                    std::f64::consts::PI
                } else {
                    0.0
                });
            }
            _ => {
                boxes = 9;
                case.goal_yaw = Some(rng.random_range(-3.1..3.1));
            }
        }
        let near = |b: &Block, x: f64, y: f64| {
            x > b[0] - 0.2 && x < b[2] + 0.2 && y > b[1] - 0.2 && y < b[3] + 0.2
        };
        for k in 0..boxes {
            let (x, y) = (rng.random_range(0.3..9.0), rng.random_range(0.3..5.0));
            let (w, h) = (rng.random_range(0.3..0.8), rng.random_range(0.3..0.8));
            let block = [x, y, x + w, y + h];
            // Not where the walls already make it tight.
            let clash = kind != "clutter"
                && case.known.iter().any(|b| {
                    block[0] < b[2] + 1.2
                        && b[0] < block[2] + 1.2
                        && block[1] < b[3] + 1.2
                        && b[1] < block[3] + 1.2
                });
            if clash || near(&block, case.goal.x, case.goal.y) {
                continue;
            }
            if kind == "clutter" && k >= 6 {
                case.hidden.push(block);
            } else {
                case.known.push(block);
            }
        }
        let cells = case.cells(true);
        let goal = Pose2D::new(case.goal.x, case.goal.y, case.goal_yaw.unwrap_or(0.0));
        if fits(&cells, &shape, case.start, 0.05)
            && (case.goal_yaw.is_none() || fits(&cells, &shape, goal, 0.05))
            && has_way(&case, &shape)
        {
            case.radius = shape.inscribed_radius();
            case.footprint = Some(shape);
            return (case, corners);
        }
        case.goal.y += side(rng);
    }
}

pub fn export(dir: &Path, count: usize, seed: u64) -> Result<()> {
    let each = count.div_ceil(KINDS.len());
    let mut cases = Vec::new();
    for (k, (kind, _)) in KINDS.iter().enumerate() {
        let mut rng = StdRng::seed_from_u64(9700 + 100 * seed + k as u64);
        cases.extend((0..each).map(|_| case(kind, &mut rng)));
    }
    drive(&dir.join("long"), &cases)
}

/// Writes these problems and drives them.
pub(super) fn drive(dir: &Path, cases: &[(Case, Vec<Point2D>)]) -> Result<()> {
    std::fs::create_dir_all(dir)?;
    let mut problems = Vec::new();
    for (id, (case, corners)) in cases.iter().enumerate() {
        let mut problem = case.json(id);
        let corners: Vec<[f64; 2]> = corners.iter().map(|p| [p.x, p.y]).collect();
        problem["footprint"] = json!(corners);
        problem["goal_yaw"] = json!(case.goal_yaw);
        problems.push(problem);
    }
    let one = |id: usize, case: &Case| -> std::result::Result<Value, String> {
        let file = dir.join(format!("drive_{id}.rrnav"));
        let started = std::time::Instant::now();
        let run = stranded::run(case, Some(&file)).map_err(|e| e.to_string())?;
        let steps = run.track.len() * 4;
        Ok(
            json!({"id": id, "solved": run.status == NavigationStatus::Reached,
            "text": run.navigator.explain().to_string(), "track": run.track, "bumps": run.bumps, "hits": run.hits,
            "recoveries": run.navigator.recoveries(),
            "ms_per_step": started.elapsed().as_secs_f64() * 1e3 / steps as f64}),
        )
    };
    let results = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..4)
            .map(|k| {
                let one = &one;
                scope.spawn(move || {
                    let mine = cases.iter().enumerate().skip(k).step_by(4);
                    mine.map(|(id, c)| one(id, &c.0)).collect::<Vec<_>>()
                })
            })
            .collect();
        let all = threads
            .into_iter()
            .flat_map(|t| t.join().expect("no panic"));
        all.collect::<std::result::Result<Vec<Value>, String>>()
    })?;
    stranded::write_problems(dir, problems)?;
    write(
        &dir.join("results_rust.json"),
        json!({"planner": "RustRobotics", "results": results}).to_string(),
    )?;
    println!("{} cases -> {}", cases.len(), dir.display());
    Ok(())
}

pub fn compare(dir: &Path) -> Result<String> {
    let dir = dir.join("long");
    let read = |name: &str| -> Result<Value> {
        Ok(serde_json::from_str(&std::fs::read_to_string(
            dir.join(name),
        )?)?)
    };
    let problems = read("problems.json")?;
    let problems = problems["problems"].as_array().cloned().unwrap_or_default();
    let mut text = "### Robots that are not round\n\n| | | Arrived | Without running into anything | Median time | Heading at the goal off by, most |\n|---|---|---|---|---|---|\n".to_string();
    let all = RESULTS.map(read);
    for (kind, title) in KINDS {
        for results in all.iter().flatten() {
            let (mut drives, mut arrived, mut clean) = (0, 0, 0);
            let (mut times, mut off) = (Vec::new(), 0.0f64);
            for problem in problems.iter().filter(|p| p["kind"] == kind) {
                let list = results["results"].as_array().into_iter().flatten();
                let Some(r) = list.into_iter().find(|r| r["id"] == problem["id"]) else {
                    continue;
                };
                drives += 1;
                let (Some(last), true) = (
                    r["track"].as_array().and_then(|t| t.last()),
                    r["solved"] == true,
                ) else {
                    continue;
                };
                arrived += 1;
                clean += usize::from(r["bumps"] == 0);
                times.push(last[0].as_f64().unwrap_or(f64::NAN));
                if let (Some(yaw), Some(is)) = (problem["goal_yaw"].as_f64(), last[4].as_f64()) {
                    off = off.max(normalize_angle(yaw - is).abs());
                }
            }
            times.sort_by(f64::total_cmp);
            writeln!(
                text,
                "| {title} | {} | {arrived}/{drives} | {clean}/{drives} | {:.1} s | {} |",
                results["planner"].as_str().unwrap_or("?"),
                times.get(times.len() / 2).copied().unwrap_or(f64::NAN),
                match off > 0.0 {
                    true => format!("{:.0} deg", off.to_degrees()),
                    false => String::new(),
                }
            )?;
        }
    }
    Ok(text)
}
