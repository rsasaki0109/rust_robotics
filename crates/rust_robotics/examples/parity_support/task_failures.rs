//! Tasks for a hand with fingers that are spoiled in one known way, for
//! [`Task::explain`] and the MoveIt Task Constructor
//! (`scripts/parity/moveit_tasks.py --failed`): is the reason told, and do the
//! suggestions help when they are tried?

use std::fs;
use std::path::Path;
use std::time::Instant;

use nalgebra::{Isometry3, Translation3, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::manipulation::collision::{PlanningScene, Shape, WorldObject};
use rust_robotics::manipulation::robot_model::RobotModel;
use rust_robotics::manipulation::task::{pick, put, Gripper, Step, Task, TaskConfig};
use rust_robotics::manipulation::{TaskExplanation, TaskRecord};
use serde_json::json;

use super::failures::report;
use super::tasks::{
    grasps, pose_json, problems, turned, Part, Problem, APPROACH, FINGER, HAND, HOME, LIFT, OPEN,
};
use super::{write, Result, Robot};

const KINDS: [(&str, &str); 11] = [
    ("closed", "Fingers not opened first"),
    ("far_part", "Part out of reach"),
    ("hemmed", "Part between others"),
    ("beside", "Grasps beside the part"),
    ("shelf", "Shelf just above the part"),
    ("long", "Longer lift than possible"),
    ("far_place", "Place out of reach"),
    ("taken", "Place taken"),
    ("inside", "Place inside the table"),
    ("start", "Start in contact"),
    ("nothing", "Nothing wrong"),
];

struct Case {
    kind: &'static str,
    problem: Problem,
    /// Boxes in the way.
    boxes: Vec<Part>,
    open_first: bool,
    lift: (f64, f64),
    grasps: Vec<Isometry3<f64>>,
    start: Vec<f64>,
    words: Vec<Vec<String>>,
}

impl Case {
    fn scene(&self, scene: &PlanningScene) -> PlanningScene {
        let mut scene = self.problem.scene(scene);
        for part in &self.boxes {
            let half_extents = part.half_extents;
            let shape = Shape::Box { half_extents };
            scene.add_object(WorldObject::new(part.name.clone(), shape, part.pose));
        }
        scene
    }

    fn steps(&self) -> Vec<Step> {
        let mut steps = Vec::new();
        if self.open_first {
            steps.push(Step::Fingers(vec![(FINGER.to_string(), OPEN)]));
        }
        let (part, to) = &self.problem.moves[0];
        let name = &self.problem.parts[*part].name;
        steps.extend(pick(name, self.grasps.clone(), APPROACH, self.lift));
        steps.extend(put(turned(to), None, LIFT, APPROACH));
        steps
    }

    fn record(&self, scene: &PlanningScene, gripper: &Gripper) -> Result<TaskRecord> {
        let scene = self.scene(scene);
        let task = Task::new(&scene, gripper.clone(), self.steps(), TaskConfig::default())?;
        Ok(TaskRecord::new(&task, &self.start))
    }
}

/// Whether there is a plan, with other random numbers than the explanation had.
fn plans(record: &TaskRecord) -> bool {
    let mut record = record.clone();
    for seed in [
        &mut record.config.rrt.seed,
        &mut record.config.constrained.seed,
        &mut record.config.ik.seed,
    ] {
        *seed = 77;
    }
    record.plan().is_ok()
}

fn cases(scene: &PlanningScene, gripper: &Gripper, each: usize, seed: u64) -> Result<Vec<Case>> {
    let mut rng = StdRng::seed_from_u64(1700 + seed);
    // Those with one move; more than are needed.
    let pool = problems(scene, 2 * (KINDS.len() * each * 3 + 20), 500 + seed);
    let mut pool = pool.into_iter().filter(|p| p.moves.len() == 1);
    let words = |all: &[&str]| all.iter().map(|w| vec![w.to_string()]).collect::<Vec<_>>();
    let reach = ["out of reach", "unreachable", "too far", "no ik"];
    let mut cases = Vec::new();
    for (kind, _) in KINDS {
        let mut count = 0;
        while count < each {
            let problem = pool.next().ok_or("too few problems")?;
            let half = problem.parts[0].half_extents;
            let at = problem.parts[0].pose;
            let mut case = Case {
                kind,
                boxes: Vec::new(),
                open_first: true,
                lift: LIFT,
                grasps: grasps(&half),
                start: HOME.to_vec(),
                words: Vec::new(),
                problem,
            };
            // It works until it is spoiled.
            if !plans(&case.record(scene, gripper)?) {
                continue;
            }
            let out = |pose: &Isometry3<f64>, to: f64| {
                let flat = Vector3::new(pose.translation.x, pose.translation.y, 0.0);
                Translation3::from(flat.normalize() * to - flat) * pose
            };
            let part = |name: &str, half_extents: Vector3<f64>, pose: Isometry3<f64>| Part {
                name: name.to_string(),
                half_extents,
                pose,
            };
            match kind {
                "closed" => {
                    case.open_first = false;
                    case.words = words(&["finger"]);
                }
                "far_part" => {
                    let far = rng.random_range(1.2..1.5);
                    case.problem.parts[0].pose = out(&at, far);
                    case.words = words(&reach);
                }
                "far_place" => {
                    let far = rng.random_range(1.2..1.5);
                    case.problem.moves[0].1 = out(&case.problem.moves[0].1, far);
                    case.words = words(&reach);
                }
                "hemmed" => {
                    let gap = 0.01;
                    let tall = half.z + 0.04;
                    for (k, axis) in [(0, 0), (1, 0), (2, 1), (3, 1)] {
                        let sign = if k % 2 == 0 { 1.0 } else { -1.0 };
                        let thick = 0.01;
                        let mut size = Vector3::new(half.x + gap, half.y + gap, tall);
                        size[axis] = thick;
                        let mut by = Vector3::zeros();
                        by[axis] = sign * (half[axis] + gap + thick);
                        by.z = tall - half.z;
                        let pose = at * Isometry3::translation(by.x, by.y, by.z);
                        case.boxes.push(part(&format!("block{k}"), size, pose));
                    }
                    case.words = words(&["block0", "block1", "block2", "block3"]);
                }
                "beside" => {
                    let off = rng.random_range(0.06..0.1);
                    case.grasps
                        .iter_mut()
                        .for_each(|g| *g *= Translation3::new(0.0, 0.0, -off));
                    case.words = words(&["finger"]);
                }
                "shelf" => {
                    let above = half.z + 0.01 + rng.random_range(0.005..0.012);
                    let pose = at * Isometry3::translation(0.0, 0.0, above);
                    let size = Vector3::new(0.12, 0.12, 0.01);
                    case.boxes.push(part("shelf", size, pose));
                    case.words = words(&["shelf"]);
                }
                "long" => {
                    let least = rng.random_range(1.2..1.6);
                    case.lift = (least, least + 0.1);
                    case.words = words(&[
                        "straight motion of at least",
                        "min_distance",
                        "min distance",
                    ]);
                }
                "taken" => {
                    let near = |rng: &mut StdRng| rng.random_range(-0.02..0.02);
                    let to = case.problem.moves[0].1;
                    let pose = Translation3::new(near(&mut rng), near(&mut rng), 0.0) * to;
                    case.boxes.push(part("other", half, pose));
                    // Or that the hand is in the other one there.
                    case.words = vec![
                        vec!["other".into(), case.problem.parts[0].name.clone()],
                        vec!["eef in collision: other".into()],
                    ];
                }
                "inside" => {
                    let deep = rng.random_range(0.005..0.04);
                    let to = &mut case.problem.moves[0].1;
                    *to = Translation3::new(0.0, 0.0, -deep) * *to;
                    case.words = vec![vec!["table".into(), case.problem.parts[0].name.clone()]];
                }
                "start" => {
                    let now = case.scene(scene);
                    let q = now.chain().random_state(&mut rng);
                    let contacts = now.contacts(&q).into_iter();
                    case.words = contacts.map(|c| vec![c.first, c.second]).collect();
                    if case.words.is_empty() {
                        continue;
                    }
                    case.start = q;
                }
                _ => {}
            }
            count += 1;
            cases.push(case);
        }
    }
    Ok(cases)
}

/// How many suggestions there are and how many of them help. If there are
/// several problems, the first ones for all of them count as one.
fn suggestions(record: &TaskRecord, why: &TaskExplanation) -> Result<(usize, usize)> {
    let mut count = (0, 0);
    let mut add = |helps: bool| {
        count.0 += 1;
        count.1 += usize::from(helps);
    };
    match &why.problems[..] {
        [] if !why.start.is_empty() => add(plans(&record.started(why))),
        [problem] if why.start.is_empty() => {
            for k in 0..problem.fixes.len() {
                add(plans(&record.fixed(why, 0, k)?));
            }
        }
        [problem, ..] if !problem.fixes.is_empty() => add(plans(&record.fixed(why, 0, 0)?)),
        _ => {}
    }
    Ok(count)
}

pub fn export(dir: &Path, robot: &Robot, count: usize, seed: u64) -> Result<()> {
    let file = robot
        .urdf
        .as_ref()
        .ok_or("this needs an arm with fingers")?;
    let model = RobotModel::from_urdf_file(file, &[&robot.packages])?;
    let limits = model.joint(FINGER).and_then(|j| j.limits);
    let finger_speed = limits.ok_or("this needs an arm with fingers")?.velocity;
    let gripper = Gripper::new(&model, &HAND, &[(FINGER, OPEN)], &[(FINGER, 0.0)])?;
    let dir = dir.join("task_failures");
    fs::create_dir_all(&dir)?;
    let scene = robot.scene()?;
    let cases = cases(&scene, &gripper, count.div_ceil(KINDS.len()), seed)?;
    let mut problems = Vec::new();
    let mut results = Vec::new();
    for (id, case) in cases.iter().enumerate() {
        let parts = case.problem.parts.iter().map(|p| {
            json!({"name": p.name, "size": (2.0 * p.half_extents).as_slice(),
                   "pose": pose_json(&p.pose),
                   "grasps": case.grasps.iter().map(pose_json).collect::<Vec<_>>()})
        });
        let boxes = case.boxes.iter().map(|p| {
            json!({"name": p.name, "size": (2.0 * p.half_extents).as_slice(),
                   "pose": pose_json(&p.pose)})
        });
        let moves = case.problem.moves.iter();
        let moves = moves.map(|(k, to)| json!({"part": k, "to": pose_json(to)}));
        problems.push(json!({
            "id": id, "kind": case.kind, "words": case.words, "start": case.start,
            "open_first": case.open_first, "lift": case.lift,
            "parts": parts.collect::<Vec<_>>(), "boxes": boxes.collect::<Vec<_>>(),
            "moves": moves.collect::<Vec<_>>(),
        }));
        let record = case.record(&scene, &gripper)?;
        record.write(fs::File::create(dir.join(format!("task_{id}.rrtask")))?)?;
        let t = Instant::now();
        let record = record.explained()?;
        let time = t.elapsed().as_secs_f64() * 1e3;
        let why = record.why.as_ref().ok_or("no reasons")?;
        let solved = why.enough && why.problems.is_empty() && why.start.is_empty();
        let (suggested, good) = suggestions(&record, why)?;
        results.push(json!({"id": id, "solved": solved, "text": why.to_string(),
                            "time_ms": time, "suggested": suggested, "good": good}));
    }
    write(
        &dir.join("problems.json"),
        serde_json::to_string(&json!({
            "robot": robot.to_json(), "start": HOME, "hand": HAND, "hand_link": robot.tip,
            "finger": FINGER, "finger_speed": finger_speed, "open": OPEN,
            "approach": APPROACH, "lift": LIFT, "problems": problems,
        }))?,
    )?;
    write(
        &dir.join("results_rust.json"),
        serde_json::to_string_pretty(
            &json!({"planner": "RustRobotics Task::explain", "results": results}),
        )?,
    )?;
    println!("failed tasks: {} -> {}", cases.len(), dir.display());
    Ok(())
}

pub fn compare(dir: &Path) -> Result<String> {
    let dir = dir.join("task_failures");
    if !dir.join("problems.json").exists() {
        return Ok(String::new());
    }
    report(&dir, "Why a task cannot be planned", &KINDS)
}
