//! Motions that cannot be planned, each for one known reason, for [`explain`]
//! and MoveIt (`scripts/parity/moveit_failures.py`): is the reason told, and do
//! the suggestions help when they are tried?

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;
use std::time::Instant;

use nalgebra::{Isometry3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::manipulation::collision::{PlanningScene, Shape, WorldObject};
use rust_robotics::manipulation::explain::{explain, Explanation, Fix, Goal};
use rust_robotics::manipulation::ik::{solve_ik, IkConfig};
use rust_robotics::manipulation::planner::{RrtConnect, RrtConnectConfig};
use rust_robotics::manipulation::PlanRecord;
use serde_json::{json, Value};

use super::{arm_queries, bolted, median, results_files, write, Result, Robot};

const KINDS: [(&str, &str); 10] = [
    ("start_limit", "Start beyond a joint limit"),
    ("start_touch", "Start in contact"),
    ("goal_touch", "Goal inside the table"),
    ("too_far", "Goal out of reach"),
    ("millimetres", "Goal in millimetres"),
    ("turned", "Orientation that cannot be had"),
    ("degrees", "Goal joints in degrees"),
    ("matrix", "Base and floor not allowed to touch"),
    ("wall", "Wall and ceiling in the way"),
    ("nothing", "Nothing wrong"),
];

enum Target {
    Tool(Isometry3<f64>),
    Joints(Vec<f64>),
}

struct Case {
    kind: &'static str,
    start: Vec<f64>,
    target: Target,
    /// Boxes that shut the way: name, half extents and pose.
    walls: Vec<(&'static str, [f64; 3], Isometry3<f64>)>,
    /// One of these sets of words has to be in a text that tells the reason.
    words: Vec<Vec<String>>,
}

impl Case {
    fn scene(&self, scene: &PlanningScene, strict: &PlanningScene) -> PlanningScene {
        let mut scene = if self.kind == "matrix" { strict } else { scene }.clone();
        for (name, half_extents, pose) in &self.walls {
            let half_extents = Vector3::from(*half_extents);
            scene.add_object(WorldObject::new(*name, Shape::Box { half_extents }, *pose));
        }
        scene
    }

    fn goal(&self) -> Goal<'_> {
        match &self.target {
            Target::Tool(pose) => Goal::Tool(pose),
            Target::Joints(q) => Goal::Joints(q),
        }
    }
}

fn plans(scene: &PlanningScene, start: &[f64], goal: Goal<'_>, seed: u64) -> bool {
    let config = RrtConnectConfig {
        seed,
        ..Default::default()
    };
    let ik = IkConfig {
        seed,
        ..Default::default()
    };
    let Ok(planner) = RrtConnect::new(scene, config) else {
        return false;
    };
    let path = match goal {
        Goal::Tool(pose) => planner.plan_to_pose(start, pose, &ik, 8),
        Goal::Joints(q) => planner.plan(start, q),
    };
    path.is_ok_and(|(path, _)| scene.is_path_valid(&path))
}

/// Every pair in contact, as words.
fn pairs(scene: &PlanningScene, q: &[f64]) -> Vec<Vec<String>> {
    let contacts = scene.contacts(q).into_iter();
    contacts.map(|c| vec![c.first, c.second]).collect()
}

fn cases(scene: &PlanningScene, robot: &Robot, each: usize, seed: u64) -> Result<Vec<Case>> {
    // Some take a long search, so there is a thread for every few kinds.
    let made: Vec<_> = std::thread::scope(|scope| {
        let threads: Vec<_> = (0..4)
            .map(|k| {
                scope.spawn(move || {
                    let kinds = (0..KINDS.len()).filter(|kind| kind % 4 == k);
                    let made = kinds.map(|kind| {
                        let cases = cases_of(kind, scene, robot, each, seed);
                        (kind, cases.map_err(|e| e.to_string()))
                    });
                    made.collect::<Vec<_>>()
                })
            })
            .collect();
        let done = threads.into_iter().map(|t| t.join().expect("no panic"));
        done.flatten().collect()
    });
    let made: BTreeMap<_, _> = made.into_iter().collect();
    let mut all = Vec::new();
    for cases in made.into_values() {
        all.extend(cases?);
    }
    Ok(all)
}

fn cases_of(
    kind: usize,
    scene: &PlanningScene,
    robot: &Robot,
    each: usize,
    seed: u64,
) -> Result<Vec<Case>> {
    let chain = scene.chain();
    let joints = chain.joints();
    let mut rng = StdRng::seed_from_u64(900 + 100 * seed + kind as u64);
    let mut cases = Vec::new();
    let words = |all: &[&str]| all.iter().map(|w| vec![w.to_string()]).collect::<Vec<_>>();
    let thorough = IkConfig {
        max_restarts: 200,
        ..Default::default()
    };
    let anywhere = IkConfig {
        position_only: true,
        ..thorough.clone()
    };
    let (kind, _) = KINDS[kind];
    for round in 0.. {
        if cases.len() == each {
            break;
        }
        // Each of them can be planned until it is spoiled.
        let query = arm_queries(scene, robot, 2, 7000 + 1000 * seed + round, false)?
            .pop()
            .ok_or("no query")?;
        let mut case = Case {
            kind,
            start: query.start.clone(),
            target: Target::Tool(query.goal),
            walls: Vec::new(),
            words: Vec::new(),
        };
        if !plans(scene, &case.start, case.goal(), 0) {
            continue;
        }
        let reaches = |pose: &Isometry3<f64>, ik: &IkConfig| {
            solve_ik(chain, pose, &query.reference, ik).is_ok()
        };
        match kind {
            "start_limit" => {
                let k = rng.random_range(0..joints.len());
                let over = rng.random_range(0.01..0.3);
                case.start[k] = match rng.random_bool(0.5) {
                    true => joints[k].upper + over,
                    false => joints[k].lower - over,
                };
                if !scene.contacts(&case.start).is_empty() {
                    continue;
                }
                case.words = ["limit", "bound"]
                    .map(|w| vec![joints[k].name.clone(), w.into()])
                    .to_vec();
            }
            "start_touch" => {
                let q = chain.random_state(&mut rng);
                case.words = pairs(scene, &q);
                case.start = q;
                if case.words.is_empty() {
                    continue;
                }
            }
            "goal_touch" => {
                // Straight down until it is in the table.
                let mut pose = query.goal;
                let mut q = query.reference.clone();
                let mut into = false;
                while pose.translation.z > 0.0 && !into {
                    pose.translation.z -= 0.01;
                    let few = IkConfig {
                        max_restarts: 0,
                        ..Default::default()
                    };
                    match solve_ik(chain, &pose, &q, &few) {
                        Ok(there) => q = there.q,
                        Err(_) => break,
                    }
                    into = pairs(scene, &q).iter().any(|p| p[1] == "table");
                }
                let valid = |k: u64| {
                    let ik = IkConfig {
                        seed: k,
                        max_restarts: 60,
                        ..Default::default()
                    };
                    let valid = |q: &[f64]| scene.is_state_valid(q);
                    rust_robotics::manipulation::ik::solve_ik_filtered(chain, &pose, &q, &ik, valid)
                        .is_ok()
                };
                if !into || valid(1) {
                    continue;
                }
                case.words = pairs(scene, &q);
                case.words.retain(|p| p[1] == "table");
                case.target = Target::Tool(pose);
            }
            "too_far" => {
                let mut pose = query.goal;
                let out = pose.translation.vector.normalize();
                while reaches(&pose, &anywhere) {
                    pose.translation.vector += 0.05 * out;
                }
                pose.translation.vector += rng.random_range(0.0..0.3) * out;
                case.words = words(&["out of reach", "unreachable", "too far"]);
                case.target = Target::Tool(pose);
            }
            "millimetres" => {
                let mut pose = query.goal;
                pose.translation.vector *= 1e3;
                case.words = words(&["millimet", "in metres", "in meters"]);
                case.target = Target::Tool(pose);
            }
            "turned" => {
                let turn = Vector3::from_fn(|_, _| rng.random_range(-2.0..2.0));
                let mut pose = query.goal;
                pose.rotation = UnitQuaternion::new(turn) * pose.rotation;
                if reaches(&pose, &thorough) {
                    continue;
                }
                case.words = words(&["be turned", "orientation"]);
                case.target = Target::Tool(pose);
            }
            "degrees" => {
                let q: Vec<f64> = query.reference.iter().map(|v| v.to_degrees()).collect();
                let over = q
                    .iter()
                    .zip(joints)
                    .filter(|(v, j)| **v > j.upper || **v < j.lower);
                case.words = over
                    .flat_map(|(_, j)| {
                        ["limit", "bound"].map(|w| vec![j.name.clone(), w.to_string()])
                    })
                    .collect();
                case.words.extend(words(&["degree"]));
                if case.words.len() < 3 {
                    continue;
                }
                case.target = Target::Joints(q);
            }
            "matrix" => {
                let bolted = bolted(scene).into_iter();
                case.words = bolted.map(|link| vec![link, "floor".into()]).collect();
            }
            "wall" => {
                let side = |q: &[f64]| {
                    let at = chain.forward_kinematics(q).translation;
                    at.y.atan2(at.x)
                };
                let (a, b) = (side(&query.start), side(&query.reference));
                if (a - b).abs() < 0.5 {
                    continue;
                }
                // A wall between the two, and a ceiling so low that the arm
                // does not get over it.
                let half = [1.0, 0.01, 1.2];
                let turn = Isometry3::rotation(Vector3::z() * ((a + b) / 2.0));
                let inner = rng.random_range(0.1..0.2);
                let wall = turn * Isometry3::translation(inner + half[0], 0.0, half[2] + 0.01);
                let height = [&query.start, &query.reference]
                    .into_iter()
                    .flat_map(|q| chain.link_poses(q))
                    .map(|pose| pose.translation.z)
                    .fold(0.0, f64::max);
                let ceiling = Isometry3::translation(0.0, 0.0, height + 0.15);
                case.walls = vec![("wall", half, wall), ("ceiling", [1.5, 1.5, 0.01], ceiling)];
                case.words = words(&["wall", "ceiling"]);
                case.target = Target::Joints(query.reference.clone());
                let with = case.scene(scene, scene);
                let fine = |q: &[f64]| with.is_state_valid(q) && with.min_distance(q) > 5e-3;
                if !fine(&case.start)
                    || !fine(&query.reference)
                    || !plans(scene, &case.start, case.goal(), 0)
                    || (0..3).any(|k| plans(&with, &case.start, case.goal(), k))
                {
                    continue;
                }
            }
            _ => {}
        }
        cases.push(case);
    }
    Ok(cases)
}

/// Whether a path is found, by a planner of its own, with these fixes.
fn helps(scene: &PlanningScene, case: &Case, fixes: &[&Fix]) -> bool {
    let mut scene = scene.clone();
    let mut start = case.start.clone();
    let mut pose = None;
    let mut joints = None;
    match &case.target {
        Target::Tool(p) => pose = Some(*p),
        Target::Joints(q) => joints = Some(q.clone()),
    }
    let each = fixes.iter().flat_map(|fix| match fix {
        Fix::Together(all) => all.iter().collect(),
        _ => vec![*fix],
    });
    for fix in each {
        let allow = |scene: &mut PlanningScene, a: &str, b: &str| {
            let _ = scene
                .allow_link_collision(a, b)
                .or_else(|_| scene.allow_object_collision(a, b));
        };
        match fix {
            Fix::Degrees => {
                let radians = |q: &mut Vec<f64>| q.iter_mut().for_each(|v| *v = v.to_radians());
                joints.iter_mut().for_each(radians);
            }
            Fix::Millimetres => {
                if let Some(pose) = &mut pose {
                    pose.translation.vector *= 1e-3;
                }
            }
            Fix::Start(q) => start.clone_from(q),
            Fix::GoalState(q) => joints = Some(q.clone()),
            Fix::GoalPose { pose: p, .. } => pose = Some(*p),
            Fix::AllowPairs(pairs) => pairs.iter().for_each(|(a, b)| allow(&mut scene, a, b)),
            Fix::AllowContact(a, b) => allow(&mut scene, a, b),
            Fix::Remove(objects) => {
                for name in objects {
                    scene.remove_object(name);
                }
            }
            // Only with constraints, of which there are none here.
            Fix::MoreIterations(_)
            | Fix::MorePostures(_)
            | Fix::Constraint { .. }
            | Fix::Together(_) => {}
        }
    }
    let goal = match (&joints, &pose) {
        (Some(q), _) => Goal::Joints(q),
        (None, Some(pose)) => Goal::Tool(pose),
        _ => return false,
    };
    plans(&scene, &start, goal, 77)
}

/// How many suggestions there are and how many of them help. If there are
/// several problems, the first ones for all of them count as one.
fn suggestions(scene: &PlanningScene, case: &Case, why: &Explanation) -> (usize, usize) {
    if let [problem] = &why.problems[..] {
        let good = problem
            .fixes
            .iter()
            .filter(|fix| helps(scene, case, &[fix]));
        return (problem.fixes.len(), good.count());
    }
    let first: Vec<&Fix> = why
        .problems
        .iter()
        .filter_map(|p| p.fixes.first())
        .collect();
    match first.is_empty() {
        true => (0, 0),
        false => (1, usize::from(helps(scene, case, &first))),
    }
}

pub fn export(dir: &Path, robot: &Robot, count: usize, seed: u64) -> Result<()> {
    let dir = dir.join("failures");
    let scene = robot.scene()?;
    // As if nobody had thought of what the arm stands on.
    let mut strict = robot.bare_scene()?;
    strict.generate_collision_matrix(10_000, 0.95, 1);
    let cases = cases(&scene, robot, count.div_ceil(KINDS.len()), seed)?;
    let mut problems = Vec::new();
    let mut results = Vec::new();
    for (id, case) in cases.iter().enumerate() {
        let xyzw = |p: &Isometry3<f64>| {
            let r = p.rotation.coords;
            [r.x, r.y, r.z, r.w]
        };
        let xyz = |p: &Isometry3<f64>| [p.translation.x, p.translation.y, p.translation.z];
        let target = match &case.target {
            Target::Tool(p) => json!({"position": xyz(p), "orientation_xyzw": xyzw(p)}),
            Target::Joints(q) => json!({"joints": q}),
        };
        let walls = case.walls.iter().map(|(name, half, pose)| {
            json!({"name": name, "size": half.map(|h| 2.0 * h), "position": xyz(pose),
                   "orientation_xyzw": xyzw(pose)})
        });
        let walls: Vec<Value> = walls.collect();
        problems.push(
            json!({"id": id, "kind": case.kind, "start": case.start, "goal": target,
                             "walls": walls, "words": case.words}),
        );
        let now = case.scene(&scene, &strict);
        // To look at in the playground, without the reasons.
        let record = PlanRecord::new(&now, &case.start, case.goal(), Default::default());
        std::fs::create_dir_all(&dir)?;
        record.write(std::fs::File::create(dir.join(format!("plan_{id}.rrarm")))?)?;
        let t = Instant::now();
        let why = explain(&now, &case.start, case.goal(), &Default::default())?;
        let time = t.elapsed().as_secs_f64() * 1e3;
        let (suggested, good) = suggestions(&now, case, &why);
        results.push(json!({"id": id, "solved": why.problems.is_empty(), "text": why.to_string(), "time_ms": time,
                            "suggested": suggested, "good": good}));
    }
    let bolted = bolted(&scene);
    write(
        &dir.join("problems.json"),
        serde_json::to_string_pretty(&json!({"bolted": bolted, "goal_link": robot.tip,
                                             "problems": problems}))?,
    )?;
    write(
        &dir.join("results_rust.json"),
        serde_json::to_string_pretty(
            &json!({"planner": "RustRobotics explain", "results": results}),
        )?,
    )?;
    println!("failures: {} cases -> {}", cases.len(), dir.display());
    Ok(())
}

pub fn compare(dir: &Path) -> Result<String> {
    let dir = dir.join("failures");
    if !dir.join("problems.json").exists() {
        return Ok(String::new());
    }
    report(&dir, "Why a motion cannot be planned", &KINDS)
}

/// How often the reason is told in each file of results, by the words that the
/// problems ask for.
pub fn report(dir: &Path, title: &str, kinds: &[(&str, &str)]) -> Result<String> {
    let spec: Value = serde_json::from_str(&fs::read_to_string(dir.join("problems.json"))?)?;
    let problems = spec["problems"].as_array().ok_or("no problems")?;
    let mut report = format!("## {title}\n");
    for file in results_files(dir)? {
        let data: Value = serde_json::from_str(&fs::read_to_string(&file)?)?;
        #[derive(Default)]
        struct Score {
            cases: usize,
            planned: usize,
            told: usize,
            suggested: usize,
            good: usize,
            helped: usize,
            times: Vec<f64>,
        }
        let mut scores: BTreeMap<&str, Score> = BTreeMap::new();
        for r in data["results"].as_array().into_iter().flatten() {
            let id = r["id"].as_u64().ok_or("a result without id")? as usize;
            let problem = problems.get(id).ok_or("a result for no problem")?;
            let score = scores
                .entry(problem["kind"].as_str().unwrap_or("?"))
                .or_default();
            let text = r["text"].as_str().unwrap_or_default().to_lowercase();
            let has = |word: &Value| {
                word.as_str()
                    .is_some_and(|w| text.contains(&w.to_lowercase()))
            };
            let mut sets = problem["words"].as_array().into_iter().flatten();
            let told = sets.any(|set| set.as_array().is_some_and(|s| s.iter().all(has)));
            let good = r["good"].as_u64().unwrap_or(0) as usize;
            score.cases += 1;
            let planned = r["solved"] == true;
            score.planned += usize::from(planned);
            score.told += usize::from(told && !planned);
            score.suggested += r["suggested"].as_u64().unwrap_or(0) as usize;
            score.good += good;
            score.helped += usize::from(good > 0);
            score.times.extend(r["time_ms"].as_f64());
        }
        report.push_str(&format!(
            "\n{}\n\n| What is wrong | Cases | Succeeded all the same | Reason told | With a suggestion that works | Suggestions that work | Median time [ms] | Longest [ms] |\n|---|---|---|---|---|---|---|---|\n",
            data["planner"].as_str().unwrap_or("?")
        ));
        for &(kind, title) in kinds {
            let Some(s) = scores.get(kind) else { continue };
            let longest = s.times.iter().copied().fold(0.0, f64::max);
            report.push_str(&format!(
                "| {title} | {} | {} | {} | {} | {} of {} | {:.0} | {longest:.0} |\n",
                s.cases,
                s.planned,
                s.told,
                s.helped,
                s.good,
                s.suggested,
                median(&s.times)
            ));
        }
    }
    Ok(report)
}
