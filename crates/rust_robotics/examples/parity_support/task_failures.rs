//! Tasks for a hand with fingers that are spoiled in one known way, for
//! [`Task::explain`] and the MoveIt Task Constructor
//! (`scripts/parity/moveit_tasks.py --failed`): is the reason told, and do the
//! suggestions help when they are tried?

use std::fs;
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

use nalgebra::{Isometry3, Translation3, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::manipulation::collision::{PlanningScene, Shape, WorldObject};
use rust_robotics::manipulation::robot_model::RobotModel;
use rust_robotics::manipulation::task::{pick, put, Gripper, Step, Task, TaskConfig};
use rust_robotics::manipulation::{TaskExplanation, TaskRecord};
use serde_json::{json, Value};

use super::double_stranded::{numbered, write_answers};
use super::failures::report;
use super::tasks::{
    grasps, pose_json, problems, turned, Part, Problem, APPROACH, FINGER, HAND, HOME, LIFT, OPEN,
};
use super::{write, Result, Robot};

pub const KINDS: [(&str, &str); 11] = [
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

#[derive(Clone)]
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
    fn new(kind: &'static str, problem: Problem) -> Self {
        Self {
            kind,
            boxes: Vec::new(),
            open_first: true,
            lift: LIFT,
            grasps: grasps(&problem.parts[0].half_extents),
            start: HOME.to_vec(),
            words: Vec::new(),
            problem,
        }
    }

    fn json(&self, id: usize) -> Value {
        let parts = self.problem.parts.iter().map(|p| {
            json!({"name": p.name, "size": (2.0 * p.half_extents).as_slice(),
                   "pose": pose_json(&p.pose),
                   "grasps": self.grasps.iter().map(pose_json).collect::<Vec<_>>()})
        });
        let boxes = self.boxes.iter().map(|p| {
            json!({"name": p.name, "size": (2.0 * p.half_extents).as_slice(),
                   "pose": pose_json(&p.pose)})
        });
        let moves = self.problem.moves.iter();
        let moves = moves.map(|(k, to)| json!({"part": k, "to": pose_json(to)}));
        json!({
            "id": id, "kind": self.kind, "words": self.words, "start": self.start,
            "open_first": self.open_first, "lift": self.lift,
            "parts": parts.collect::<Vec<_>>(), "boxes": boxes.collect::<Vec<_>>(),
            "moves": moves.collect::<Vec<_>>(),
        })
    }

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

/// Makes this wrong with a task that works. False if it did not get wrong.
fn spoil(kind: &str, case: &mut Case, scene: &PlanningScene, rng: &mut StdRng) -> bool {
    let words = |all: &[&str]| all.iter().map(|w| vec![w.to_string()]).collect::<Vec<_>>();
    let reach = ["out of reach", "unreachable", "too far", "no ik"];
    let half = case.problem.parts[0].half_extents;
    let at = case.problem.parts[0].pose;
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
            let pose = Translation3::new(near(rng), near(rng), 0.0) * to;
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
            let q = now.chain().random_state(rng);
            let contacts = now.contacts(&q).into_iter();
            case.words = contacts.map(|c| vec![c.first, c.second]).collect();
            if case.words.is_empty() {
                return false;
            }
            case.start = q;
        }
        _ => {}
    }
    true
}

fn cases(scene: &PlanningScene, gripper: &Gripper, each: usize, seed: u64) -> Result<Vec<Case>> {
    let mut rng = StdRng::seed_from_u64(1700 + seed);
    // Those with one move; more than are needed.
    let pool = problems(scene, 2 * (KINDS.len() * each * 3 + 20), 500 + seed);
    let mut pool = pool.into_iter().filter(|p| p.moves.len() == 1);
    let mut cases = Vec::new();
    for (kind, _) in KINDS {
        let mut count = 0;
        while count < each {
            let problem = pool.next().ok_or("too few problems")?;
            let mut case = Case::new(kind, problem);
            // It works until it is spoiled.
            if !plans(&case.record(scene, gripper)?) {
                continue;
            }
            if !spoil(kind, &mut case, scene, &mut rng) {
                continue;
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

/// For `scripts/parity/moveit_tasks.py`.
fn write_problems(
    dir: &Path,
    robot: &Robot,
    finger_speed: f64,
    problems: Vec<Value>,
) -> Result<()> {
    write(
        &dir.join("problems.json"),
        serde_json::to_string(&json!({
            "robot": robot.to_json(), "start": HOME, "hand": HAND, "hand_link": robot.tip,
            "finger": FINGER, "finger_speed": finger_speed, "open": OPEN,
            "approach": APPROACH, "lift": LIFT, "problems": problems,
        }))?,
    )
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
        problems.push(case.json(id));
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
    write_problems(&dir, robot, finger_speed, problems)?;
    write(
        &dir.join("results_rust.json"),
        serde_json::to_string_pretty(
            &json!({"planner": "RustRobotics Task::explain", "results": results}),
        )?,
    )?;
    println!("failed tasks: {} -> {}", cases.len(), dir.display());
    Ok(())
}

/// What puts one of these right also does so with the other.
const SAME: [[&str; 2]; 4] = [
    ["far_part", "hemmed"],
    ["far_part", "shelf"],
    ["far_place", "taken"],
    ["far_place", "inside"],
];

#[derive(Default)]
struct Row {
    cases: usize,
    told: usize,
    /// There is a plan with the first suggestion for each problem.
    first: usize,
    /// There is one with others too.
    any: usize,
    suggested: usize,
    good: usize,
    times: Vec<f64>,
    /// Each problem with what was said, to be compared with others.
    said: Vec<(Value, Value)>,
}

impl Row {
    fn print(&self, name: &str) {
        let longest = self.times.iter().copied().fold(0.0, f64::max);
        println!(
            "| {name} | {} | {} | {} | {} | {} of {} | {:.1} | {longest:.1} |",
            self.cases,
            self.told,
            self.first,
            self.any,
            self.good,
            self.suggested,
            super::median(&self.times),
        );
    }
}

fn double(
    pair: [&'static str; 2],
    scene: &PlanningScene,
    gripper: &Gripper,
    count: usize,
    seed: u64,
) -> Result<Row> {
    let mut row = Row::default();
    let mut rng = StdRng::seed_from_u64(seed);
    let pool = problems(scene, 100 * count, seed);
    for problem in pool.into_iter().filter(|p| p.moves.len() == 1) {
        if row.cases == count {
            break;
        }
        let whole = Case::new(pair[0], problem);
        if !plans(&whole.record(scene, gripper)?) {
            continue;
        }
        let mut both = whole.clone();
        let mut words = Vec::new();
        let mut alone = true;
        for kind in pair {
            alone &= spoil(kind, &mut both, scene, &mut rng);
            words.push(std::mem::take(&mut both.words));
            let mut one = whole.clone();
            alone &= spoil(kind, &mut one, scene, &mut rng);
            // Each is enough to spoil it.
            alone = alone && !plans(&one.record(scene, gripper)?);
        }
        let record = both.record(scene, gripper)?;
        if !alone || plans(&record) {
            continue;
        }
        let clock = Instant::now();
        let record = record.explained()?;
        row.times.push(clock.elapsed().as_secs_f64());
        let why = record.why.as_ref().ok_or("no reasons")?;
        let text = why.to_string().to_lowercase();
        let is_told = |sets: &Vec<Vec<String>>| {
            let all = |set: &Vec<String>| set.iter().all(|w| text.contains(&w.to_lowercase()));
            sets.iter().any(all)
        };
        let told = words.iter().all(is_told);
        let faults = pair.iter().zip(&words);
        let faults = faults.map(|(kind, words)| json!({"kind": kind, "words": words}));
        let mut problem = both.json(0);
        problem["both"] = faults.collect();
        let answer = json!({"solved": false, "text": why.to_string(),
                            "time_ms": 1e3 * row.times[row.times.len() - 1]});
        row.said.push((problem, answer));
        let (suggested, good) = suggestions(&record, why)?;
        let first = match &why.problems[..] {
            [] => !why.start.is_empty() && plans(&record.started(why)),
            [problem, ..] => !problem.fixes.is_empty() && plans(&record.fixed(why, 0, 0)?),
        };
        row.cases += 1;
        row.told += usize::from(told);
        row.first += usize::from(first);
        row.any += usize::from(good > 0);
        row.suggested += suggested;
        row.good += good;
        if std::env::var_os("SHOW").is_some() && !(told && first) {
            println!("{pair:?} told {told} works {first}\n{why}\n");
        }
    }
    Ok(row)
}

/// Tasks with two things wrong at once.
pub fn run_double(dir: &Path, robot: &Robot, count: usize, seed: u64) -> Result<()> {
    let file = robot.urdf.as_ref();
    let file = file.ok_or("this needs an arm with fingers")?;
    let model = RobotModel::from_urdf_file(file, &[&robot.packages])?;
    let limits = model.joint(FINGER).and_then(|j| j.limits);
    let finger_speed = limits.ok_or("this needs an arm with fingers")?.velocity;
    let gripper = Gripper::new(&model, &HAND, &[(FINGER, OPEN)], &[(FINGER, 0.0)])?;
    let scene = robot.scene()?;
    let kinds: Vec<&str> = KINDS
        .iter()
        .map(|k| k.0)
        .filter(|k| *k != "nothing")
        .collect();
    let pairs = (0..kinds.len()).flat_map(|b| (0..b).map(move |a| (a, b)));
    let pairs: Vec<[&str; 2]> = pairs
        .map(|(a, b)| [kinds[a], kinds[b]])
        .filter(|pair| !SAME.contains(pair))
        .collect();
    let each = count.div_ceil(pairs.len());
    let next = AtomicUsize::new(0);
    let mut rows = std::thread::scope(|scope| {
        let work = || {
            let mut done = Vec::new();
            loop {
                let k = next.fetch_add(1, Ordering::Relaxed);
                let Some(pair) = pairs.get(k) else { break };
                let seed = 1000 * (seed + 1) + k as u64;
                let row = double(*pair, &scene, &gripper, each, seed);
                done.push((k, row.map_err(|e| e.to_string())?));
            }
            Ok::<_, String>(done)
        };
        let threads: Vec<_> = (0..4).map(|_| scope.spawn(work)).collect();
        let all = threads.into_iter().map(|t| t.join().expect("no panic"));
        all.collect::<std::result::Result<Vec<_>, _>>()
    })?
    .into_iter()
    .flatten()
    .collect::<Vec<_>>();
    rows.sort_by_key(|(k, _)| *k);
    println!("| What is wrong | Tasks | Both told | Works with the first suggestions | with any | Suggestions that work | Median time [s] | Longest [s] |\n|---|---|---|---|---|---|---|---|");
    let mut sum = Row::default();
    for (k, row) in rows.iter().filter(|(_, row)| row.cases > 0) {
        row.print(&pairs[*k].join(", "));
        sum.cases += row.cases;
        sum.told += row.told;
        sum.first += row.first;
        sum.any += row.any;
        sum.suggested += row.suggested;
        sum.good += row.good;
        sum.times.extend(&row.times);
    }
    sum.print("Together");
    let (problems, results) = numbered(rows.into_iter().flat_map(|(_, r)| r.said));
    let dir = dir.join("double_task_failures");
    fs::create_dir_all(&dir)?;
    write_problems(&dir, robot, finger_speed, problems)?;
    write_answers(&dir, "RustRobotics Task::explain", results)
}

pub fn compare(dir: &Path) -> Result<String> {
    let dir = dir.join("task_failures");
    if !dir.join("problems.json").exists() {
        return Ok(String::new());
    }
    report(&dir, "Why a task cannot be planned", &KINDS)
}
