//! Tasks for a hand with fingers, for [`Task`] and the MoveIt Task Constructor
//! (`scripts/parity/moveit_tasks.py`): a box is carried across the divider, or
//! two boxes on one side of it change places, which takes three moves.

use std::f64::consts::{FRAC_PI_2, PI};
use std::fs;
use std::path::Path;
use std::time::Instant;

use nalgebra::{Isometry3, Point3, Quaternion, Translation3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::manipulation::collision::{PlanningScene, Shape, WorldObject};
use rust_robotics::manipulation::pick_place::box_grasps;
use rust_robotics::manipulation::robot_model::RobotModel;
use rust_robotics::manipulation::task::{
    pick, put, Action, Gripper, Step, Task, TaskConfig, TaskPlan,
};
use serde_json::{json, Value};

use super::{common, mean, median, pick as chosen, results_files, write, Result, Robot};

/// The only arm with fingers here is the Panda.
pub(super) const FINGER: &str = "panda_finger_joint1";
pub(super) const HAND: [&str; 3] = ["panda_hand", "panda_leftfinger", "panda_rightfinger"];
pub(super) const HOME: [f64; 7] = [-1.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785];
pub(super) const OPEN: f64 = 0.04;
/// Between the finger tips, from the hand \[m\].
pub(super) const REACH: f64 = 0.1034;
pub(super) const APPROACH: (f64, f64) = (0.03, 0.1);
pub(super) const LIFT: (f64, f64) = (0.02, 0.05);

#[derive(Clone)]
pub(super) struct Part {
    pub(super) name: String,
    pub(super) half_extents: Vector3<f64>,
    pub(super) pose: Isometry3<f64>,
}

#[derive(Clone)]
pub(super) struct Problem {
    pub(super) parts: Vec<Part>,
    /// Which part goes where, one after the other.
    pub(super) moves: Vec<(usize, Isometry3<f64>)>,
}

impl Problem {
    pub(super) fn scene(&self, scene: &PlanningScene) -> PlanningScene {
        let mut scene = scene.clone();
        for part in &self.parts {
            let half_extents = part.half_extents;
            let shape = Shape::Box { half_extents };
            scene.add_object(WorldObject::new(part.name.clone(), shape, part.pose));
        }
        scene
    }
}

/// The poses in which a box fills the same space standing up or upside down.
pub(super) fn turned(pose: &Isometry3<f64>) -> Vec<Isometry3<f64>> {
    let turn = |axis: Vector3<f64>| UnitQuaternion::new(axis * PI);
    let (x, z) = (turn(Vector3::x()), turn(Vector3::z()));
    let all = [UnitQuaternion::identity(), z, x, z * x];
    all.map(|r| pose * r).to_vec()
}

/// Grasps as poses of the hand.
pub(super) fn grasps(half_extents: &Vector3<f64>) -> Vec<Isometry3<f64>> {
    // The fingers close along the y axis of the hand.
    let tool = Isometry3::new(Vector3::z() * REACH, Vector3::z() * FRAC_PI_2);
    let all = box_grasps(half_extents, 2.0 * OPEN - 0.005, 0.02);
    all.into_iter().map(|g| g * tool.inverse()).collect()
}

pub(super) fn problems(scene: &PlanningScene, count: usize, seed: u64) -> Vec<Problem> {
    let mut rng = StdRng::seed_from_u64(seed);
    let mut problems = Vec::new();
    while problems.len() < count {
        let swap = problems.len() % 2 == 1;
        let mut size = || {
            Vector3::new(
                rng.random_range(0.01..0.035),
                rng.random_range(0.01..0.05),
                rng.random_range(0.03..0.08),
            )
        };
        let sizes = [size(), size()];
        let mut spot = |side: f64| {
            let y = side * rng.random_range(0.12..0.5);
            let turn = Vector3::z() * rng.random_range(-3.1..3.1);
            Isometry3::new(Vector3::new(rng.random_range(0.4..0.68), y, 0.2), turn)
        };
        let up =
            |spot: &Isometry3<f64>, part: usize| Translation3::new(0.0, 0.0, sizes[part].z) * spot;
        let part = |k: usize, spot: &Isometry3<f64>| Part {
            name: format!("part{k}"),
            half_extents: sizes[k],
            pose: up(spot, k),
        };
        let problem = if swap {
            let spots = [spot(1.0), spot(1.0), spot(1.0)];
            let apart = |a: usize, b: usize| {
                (spots[a].translation.vector - spots[b].translation.vector).norm() > 0.15
            };
            if !(apart(0, 1) && apart(0, 2) && apart(1, 2)) {
                continue;
            }
            Problem {
                parts: vec![part(0, &spots[0]), part(1, &spots[1])],
                moves: vec![
                    (0, up(&spots[2], 0)),
                    (1, up(&spots[0], 1)),
                    (0, up(&spots[1], 0)),
                ],
            }
        } else {
            Problem {
                parts: vec![part(0, &spot(-1.0))],
                moves: vec![(0, up(&spot(1.0), 0))],
            }
        };
        if problem.scene(scene).is_state_valid(&HOME) {
            problems.push(problem);
        }
    }
    problems
}

pub(super) fn pose_json(pose: &Isometry3<f64>) -> Value {
    let (t, r) = (pose.translation.vector, pose.rotation.coords);
    json!([t.x, t.y, t.z, r.x, r.y, r.z, r.w])
}

fn pose_from(value: &Value) -> Isometry3<f64> {
    let v = |k: usize| value[k].as_f64().unwrap_or(0.0);
    let turn = Quaternion::new(v(6), v(3), v(4), v(5));
    let turn = UnitQuaternion::from_quaternion(turn);
    Isometry3::from_parts(Translation3::new(v(0), v(1), v(2)), turn)
}

/// The motions of the arm and the fingers in order.
fn motions(plan: &TaskPlan) -> Vec<Value> {
    let each = plan.actions.iter().filter_map(|(_, action)| match action {
        Action::Free(way) | Action::Straight(way) => {
            Some(json!({"arm": way.positions, "duration": way.duration()}))
        }
        Action::Fingers { from, to, duration } => {
            Some(json!({"fingers": [from[0].1, to[0].1], "duration": duration}))
        }
        _ => None,
    });
    each.collect()
}

pub fn export(dir: &Path, robot: &Robot, count: usize, repeats: usize, seed: u64) -> Result<()> {
    let Some(file) = &robot.urdf else {
        return Ok(());
    };
    let model = RobotModel::from_urdf_file(file, &[&robot.packages])?;
    if model.joint(FINGER).is_none() {
        return Ok(());
    }
    let dir = dir.join("tasks");
    let scene = robot.scene()?;
    if !scene.is_state_valid(&HOME) {
        return Err("the arm starts in contact".into());
    }
    let gripper = Gripper::new(&model, &HAND, &[(FINGER, OPEN)], &[(FINGER, 0.0)])?;
    let limits = model.joint(FINGER).and_then(|j| j.limits);
    let finger_speed = limits.ok_or("the fingers have no limits")?.velocity;
    let mut listed = Vec::new();
    let mut results = Vec::new();
    for (id, problem) in problems(&scene, count, 31 + seed).iter().enumerate() {
        let scene = problem.scene(&scene);
        let mut steps = vec![Step::Fingers(vec![(FINGER.to_string(), OPEN)])];
        for (k, to) in &problem.moves {
            let part = &problem.parts[*k];
            let grasps = grasps(&part.half_extents);
            steps.extend(pick(&part.name, grasps, APPROACH, LIFT));
            steps.extend(put(turned(to), None, LIFT, APPROACH));
        }
        let mut times = Vec::new();
        let mut outcome = None;
        for repeat in 0..repeats {
            let mut config = TaskConfig::default();
            config.rrt.seed = repeat as u64;
            config.ik.seed = repeat as u64;
            let t = Instant::now();
            let plan = Task::new(&scene, gripper.clone(), steps.clone(), config)?.plan(&HOME);
            times.push(t.elapsed().as_secs_f64() * 1e3);
            outcome.get_or_insert(plan);
        }
        listed.push(json!({
            "id": id,
            "parts": problem.parts.iter().map(|p| json!({
                "name": p.name, "size": (2.0 * p.half_extents).as_slice(),
                "pose": pose_json(&p.pose),
                "grasps": grasps(&p.half_extents).iter().map(pose_json).collect::<Vec<_>>(),
            })).collect::<Vec<_>>(),
            "moves": problem.moves.iter()
                .map(|(k, to)| json!({"part": k, "to": pose_json(to)})).collect::<Vec<_>>(),
        }));
        results.push(match outcome.expect("at least one repeat") {
            Ok(plan) => json!({"id": id, "success": true, "planning_time_ms": times,
                "motions": motions(&plan)}),
            Err(e) => json!({"id": id, "success": false, "planning_time_ms": times,
                "error": e.to_string()}),
        });
    }
    write(
        &dir.join("problems.json"),
        serde_json::to_string(&json!({
            "robot": robot.to_json(), "start": HOME, "hand": HAND, "hand_link": robot.tip,
            "finger": FINGER, "finger_speed": finger_speed, "open": OPEN, "repeats": repeats,
            "approach": APPROACH, "lift": LIFT, "problems": listed,
        }))?,
    )?;
    write(
        &dir.join("results_rust.json"),
        serde_json::to_string(&json!({"planner": "RustRobotics Task", "results": results}))?,
    )?;
    println!("tasks: {count} -> {}", dir.display());
    Ok(())
}

/// Plays the motions back. Whether something touched that should not, and how
/// far a part ends up from its place at most \[m\].
fn replay(
    scene: &PlanningScene,
    model: &RobotModel,
    problem: &Problem,
    motions: &[Value],
) -> Result<(bool, f64)> {
    let numbers = |v: &Value| -> Vec<f64> {
        let v = v.as_array().into_iter().flatten();
        v.filter_map(Value::as_f64).collect()
    };
    let mut at: Vec<Isometry3<f64>> = problem.parts.iter().map(|p| p.pose).collect();
    let mut now = problem.scene(scene);
    let mut q = HOME.to_vec();
    let mut touched = false;
    let hand = now.chain().link_names().last().ok_or("no links")?.clone();
    for (k, motion) in motions.iter().enumerate() {
        // The first opens the fingers, then there are eight for each move.
        let (step, part) = match k.checked_sub(1) {
            Some(k) => (k % 8, problem.moves[k / 8].0),
            None => (8, 0),
        };
        let name = &problem.parts[part].name;
        match step {
            1 => {
                for link in HAND {
                    now.allow_object_collision(link, name)?;
                }
            }
            3 => now.attach_object(name, &hand, &q)?,
            6 => now.detach_object(name, &q)?,
            _ => {}
        }
        let on_table = matches!(step, 3 | 5);
        let hits = |now: &PlanningScene, q: &[f64]| {
            // Quick where there is nothing at all.
            if now.is_state_valid(q) {
                return false;
            }
            let hits = now.contacts(q);
            hits.iter()
                .any(|c| !(on_table && c.first == *name && c.second == "table"))
        };
        if let Some(way) = motion["fingers"].as_array() {
            let ends = numbers(&Value::Array(way.clone()));
            for k in 0..=20 {
                let share = f64::from(k) / 20.0;
                let there = ends[0] + (ends[1] - ends[0]) * share;
                now.move_others(model, &[(FINGER, there)])?;
                touched |= hits(&now, &q);
            }
        } else {
            let states: Vec<Vec<f64>> = motion["arm"]
                .as_array()
                .ok_or("neither arm nor fingers move")?
                .iter()
                .map(numbers)
                .collect();
            let first = states.first().ok_or("an empty motion")?;
            let jump = q.iter().zip(first).map(|(a, b)| (a - b).abs());
            if jump.fold(0.0, f64::max) > 1e-3 {
                return Err(format!("motion {k} does not start where the arm is").into());
            }
            for w in states.windows(2) {
                let span = w[0].iter().zip(&w[1]).map(|(a, b)| (a - b).abs());
                let steps = (span.fold(0.0, f64::max) / 0.01).ceil().max(1.0) as usize;
                for k in 1..=steps {
                    let t = k as f64 / steps as f64;
                    let between = w[0].iter().zip(&w[1]);
                    let q: Vec<f64> = between.map(|(a, b)| a + t * (b - a)).collect();
                    touched |= hits(&now, &q);
                }
            }
            q.clone_from(&states[states.len() - 1]);
        }
        if step == 7 {
            // Later the hand may not touch it.
            let fingers = now.chain().other_joint(FINGER).unwrap_or(OPEN);
            let there = now.objects().iter().find(|o| o.name == *name);
            at[part] = there.ok_or("the part was not put down")?.pose;
            now = problem.scene(scene);
            for (part, pose) in problem.parts.iter().zip(&at) {
                let half_extents = part.half_extents;
                let shape = Shape::Box { half_extents };
                now.add_object(WorldObject::new(part.name.clone(), shape, *pose));
            }
            now.move_others(model, &[(FINGER, fingers)])?;
        }
    }
    let mut worst = 0.0f64;
    for (k, part) in problem.parts.iter().enumerate() {
        let Some((_, goal)) = problem.moves.iter().rev().find(|(j, _)| *j == k) else {
            continue;
        };
        // The distance of the corners, so that turns count as well.
        let off = |goal: &Isometry3<f64>| {
            let signs = [[1.0, 1.0, 1.0], [-1.0, 1.0, 1.0], [1.0, -1.0, 1.0]];
            let corners = signs.map(|s| {
                let corner = Point3::from(part.half_extents.component_mul(&Vector3::from(s)));
                (goal * corner - at[k] * corner).norm()
            });
            corners.into_iter().fold(0.0, f64::max)
        };
        let off = turned(goal).iter().map(off).fold(f64::INFINITY, f64::min);
        worst = worst.max(off);
    }
    Ok((touched, worst))
}

pub fn compare(dir: &Path) -> Result<String> {
    let dir = dir.join("tasks");
    if !dir.join("problems.json").exists() {
        return Ok(String::new());
    }
    let spec: Value = serde_json::from_str(&fs::read_to_string(dir.join("problems.json"))?)?;
    let robot = Robot::from_json(&spec["robot"]);
    let file = robot.urdf.as_ref().ok_or("no robot")?;
    let model = RobotModel::from_urdf_file(file, &[&robot.packages])?;
    let scene = robot.scene()?;
    let mut problems = Vec::new();
    for p in spec["problems"].as_array().into_iter().flatten() {
        let size = |p: &Value| Vector3::from_fn(|k, _| p["size"][k].as_f64().unwrap_or(0.0));
        let parts = p["parts"].as_array().into_iter().flatten().map(|p| Part {
            name: p["name"].as_str().unwrap_or_default().to_string(),
            half_extents: size(p) / 2.0,
            pose: pose_from(&p["pose"]),
        });
        let moves = p["moves"].as_array().into_iter().flatten();
        let moves = moves.map(|m| {
            (
                m["part"].as_u64().unwrap_or(0) as usize,
                pose_from(&m["to"]),
            )
        });
        problems.push(Problem {
            parts: parts.collect(),
            moves: moves.collect(),
        });
    }
    struct Score {
        planner: String,
        solved: Vec<bool>,
        times: Vec<f64>,
        durations: Vec<f64>,
        touched: Vec<bool>,
        error: f64,
    }
    let mut scores = Vec::new();
    let n = problems.len();
    for file in results_files(&dir)? {
        let data: Value = serde_json::from_str(&fs::read_to_string(&file)?)?;
        let mut score = Score {
            planner: data["planner"].as_str().unwrap_or("?").to_string(),
            solved: vec![false; n],
            times: vec![f64::NAN; n],
            durations: vec![f64::NAN; n],
            touched: vec![false; n],
            error: 0.0,
        };
        for r in data["results"].as_array().into_iter().flatten() {
            let id = r["id"].as_u64().ok_or("a result without id")? as usize;
            let problem = problems.get(id).ok_or("a result for no problem")?;
            let times = r["planning_time_ms"].as_array().into_iter().flatten();
            score.times[id] = median(&times.filter_map(Value::as_f64).collect::<Vec<_>>());
            if r["success"] != true {
                continue;
            }
            let motions = r["motions"].as_array().ok_or("no motions")?;
            if motions.len() != 1 + 8 * problem.moves.len() {
                return Err(format!("task {id} of {} has other motions", score.planner).into());
            }
            let (touched, error) = replay(&scene, &model, problem, motions)?;
            score.solved[id] = true;
            score.touched[id] = touched;
            score.error = score.error.max(error);
            let arm = motions.iter().filter(|m| m["arm"].is_array());
            score.durations[id] = arm.filter_map(|m| m["duration"].as_f64()).sum();
        }
        scores.push(score);
    }
    let mut report = String::new();
    for (title, moves) in [("Across the divider", 1), ("Two parts change places", 3)] {
        let these: Vec<bool> = problems.iter().map(|p| p.moves.len() == moves).collect();
        let shared = common(scores.iter().map(|s| &s.solved).chain([&these]), n);
        let count = |v: &[bool]| v.iter().zip(&these).filter(|(a, b)| **a && **b).count();
        report.push_str(&format!(
            "## Task with fingers: {title} ({} tasks, {} solved by all)\n\n| Planner | Solved | Median time, solved by all [ms] | Longest of all [ms] | Mean arm motion [s] | Touching | Max place error [mm] |\n|---|---|---|---|---|---|---|\n",
            count(&these), count(&shared)
        ));
        for s in &scores {
            report.push_str(&format!(
                "| {} | {} | {:.1} | {:.0} | {:.2} | {} | {:.2} |\n",
                s.planner,
                count(&s.solved),
                median(&chosen(&s.times, &shared)),
                chosen(&s.times, &these).into_iter().fold(0.0, f64::max),
                mean(&chosen(&s.durations, &shared)),
                count(&s.touched),
                1e3 * s.error,
            ));
        }
        report.push('\n');
    }
    Ok(report)
}
