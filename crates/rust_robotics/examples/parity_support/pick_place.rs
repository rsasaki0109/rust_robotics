//! Pick and place tasks for [`PickPlace`] and the MoveIt Task Constructor
//! (`scripts/parity/moveit_pick_place.py`): boxes on the table of the arm
//! queries, to be put down on the other side of the divider.

use std::fs;
use std::path::Path;
use std::time::Instant;

use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::manipulation::collision::{PlanningScene, Shape, WorldObject};
use rust_robotics::manipulation::pick_place::{box_grasps, PickPlace, PickPlaceConfig, StageKind};
use rust_robotics::manipulation::planner::RrtConnectConfig;
use serde_json::{json, Value};

use super::{arm_scene, common, mean, median, pick, results_files, write, Result, HOME};

const HAND: [&str; 2] = ["gripper", "link6"];
/// Opening of the gripper and how far it reaches over the part \[m\].
const OPENING: f64 = 0.08;
const DEPTH: f64 = 0.02;

struct Problem {
    half_extents: Vector3<f64>,
    from: Isometry3<f64>,
    to: Isometry3<f64>,
}

impl Problem {
    fn scene(&self, scene: &PlanningScene) -> PlanningScene {
        let half_extents = self.half_extents;
        let mut scene = scene.clone();
        scene.add_object(WorldObject::new(
            "part",
            Shape::Box { half_extents },
            self.from,
        ));
        scene
    }

    /// The poses in which the box fills the same space standing up or upside
    /// down, which are those the Task Constructor tries for a box.
    fn places(&self) -> Vec<Isometry3<f64>> {
        let turn = |axis: Vector3<f64>| UnitQuaternion::new(axis * std::f64::consts::PI);
        let (x, z) = (turn(Vector3::x()), turn(Vector3::z()));
        [UnitQuaternion::identity(), z, x, z * x]
            .map(|r| self.to * r)
            .to_vec()
    }
}

fn problems(scene: &PlanningScene, count: usize, seed: u64) -> Vec<Problem> {
    let mut rng = StdRng::seed_from_u64(seed);
    let mut problems = Vec::new();
    while problems.len() < count {
        let half_extents = Vector3::new(
            rng.random_range(0.01..0.035),
            rng.random_range(0.01..0.06),
            rng.random_range(0.02..0.08),
        );
        let mut standing = |side: f64| {
            let x = rng.random_range(0.4..0.68);
            let y = side * rng.random_range(0.1..0.5);
            let turn = Vector3::z() * rng.random_range(-3.1..3.1);
            Isometry3::new(Vector3::new(x, y, 0.2 + half_extents.z), turn)
        };
        let (from, to) = (standing(-1.0), standing(1.0));
        let problem = Problem {
            half_extents,
            from,
            to,
        };
        if problem.scene(scene).is_state_valid(&HOME) {
            problems.push(problem);
        }
    }
    problems
}

fn pose_json(pose: &Isometry3<f64>) -> Value {
    let (t, r) = (pose.translation.vector, pose.rotation.coords);
    json!([t.x, t.y, t.z, r.x, r.y, r.z, r.w])
}

fn pose_from(value: &Value) -> Isometry3<f64> {
    let v = |k: usize| value[k].as_f64().unwrap_or(0.0);
    let turn = Quaternion::new(v(6), v(3), v(4), v(5));
    Isometry3::from_parts(
        Translation3::new(v(0), v(1), v(2)),
        UnitQuaternion::from_quaternion(turn),
    )
}

pub fn export(dir: &Path, count: usize, repeats: usize, seed: u64) -> Result<()> {
    let dir = dir.join("pick_place");
    let scene = arm_scene()?;
    let problems = problems(&scene, count, 21 + seed);
    let config = PickPlaceConfig::default();
    let mut listed = Vec::new();
    let mut results = Vec::new();
    for (id, problem) in problems.iter().enumerate() {
        let grasps = box_grasps(&problem.half_extents, OPENING, DEPTH);
        listed.push(json!({
            "id": id, "size": (2.0 * problem.half_extents).as_slice(),
            "from": pose_json(&problem.from), "to": pose_json(&problem.to),
            "grasps": grasps.iter().map(pose_json).collect::<Vec<_>>(),
        }));
        let scene = problem.scene(&scene);
        let mut times = Vec::new();
        let mut outcome = None;
        for repeat in 0..repeats {
            let mut config = PickPlaceConfig {
                touch_links: HAND.map(String::from).to_vec(),
                rrt: RrtConnectConfig {
                    seed: repeat as u64,
                    ..Default::default()
                },
                ..config.clone()
            };
            config.ik.seed = repeat as u64;
            let t = Instant::now();
            let plan =
                PickPlace::new(&scene, config)?.plan(&HOME, "part", &grasps, &problem.places());
            times.push(t.elapsed().as_secs_f64() * 1e3);
            outcome.get_or_insert(plan);
        }
        results.push(match outcome.expect("at least one repeat") {
            Ok(plan) => json!({
                "id": id, "success": true, "planning_time_ms": times,
                "stages": plan.stages.iter().map(|s| json!({
                    "duration": s.trajectory.duration(), "positions": s.trajectory.positions,
                })).collect::<Vec<_>>(),
            }),
            Err(e) => json!({"id": id, "success": false, "planning_time_ms": times,
                "error": e.to_string()}),
        });
    }
    write(
        &dir.join("problems.json"),
        serde_json::to_string_pretty(&json!({
            "start": HOME, "hand": HAND, "repeats": repeats,
            "approach": config.approach, "lift": config.lift, "problems": listed,
        }))?,
    )?;
    write(
        &dir.join("results_rust.json"),
        serde_json::to_string_pretty(&json!({
            "planner": "RustRobotics PickPlace", "results": results,
        }))?,
    )?;
    println!("pick_place: {count} tasks -> {}", dir.display());
    Ok(())
}

struct Score {
    planner: String,
    solved: Vec<bool>,
    times: Vec<f64>,
    durations: Vec<f64>,
    touching: usize,
    place_error: f64,
}

/// Plays the stages back in the scene. Whether something touched that should
/// not, and how far from its place the part ends up \[m\].
fn replay(
    scene: &PlanningScene,
    problem: &Problem,
    stages: &[Vec<Vec<f64>>],
) -> Result<(bool, f64)> {
    use StageKind::{Approach, Lift, Lower, Reach, Retreat, Transfer};
    let mut now = problem.scene(scene);
    let mut touched = false;
    for (kind, states) in [Reach, Approach, Lift, Transfer, Lower, Retreat]
        .iter()
        .zip(stages)
    {
        match kind {
            Approach => {
                for link in HAND {
                    now.allow_object_collision(link, "part")?;
                }
            }
            Lift => now.attach_object("part", "tool0", &states[0])?,
            Retreat => now.detach_object("part", &states[0])?,
            _ => {}
        }
        let on_table = matches!(kind, Lift | Lower);
        for w in states.windows(2) {
            let span = w[0].iter().zip(&w[1]).map(|(a, b)| (a - b).abs());
            let steps = (span.fold(0.0, f64::max) / 0.01).ceil().max(1.0);
            for k in 0..=steps as usize {
                let t = k as f64 / steps;
                let q: Vec<f64> = w[0]
                    .iter()
                    .zip(&w[1])
                    .map(|(a, b)| a + t * (b - a))
                    .collect();
                touched |= now
                    .contacts(&q)
                    .iter()
                    .any(|c| !(on_table && c.first == "part" && c.second == "table"));
            }
        }
    }
    let part = now.objects().iter().find(|o| o.name == "part");
    let part = part.ok_or("the part was not put down")?;
    // The distance of the corners, so that turns count as well.
    let corner = |pose: &Isometry3<f64>, signs: [f64; 3]| {
        let at = problem.half_extents.component_mul(&Vector3::from(signs));
        (pose * nalgebra::Point3::from(at)).coords
    };
    let off = |place: &Isometry3<f64>| {
        [[1.0, 1.0, 1.0], [-1.0, 1.0, 1.0], [1.0, -1.0, 1.0]]
            .map(|s| (corner(place, s) - corner(&part.pose, s)).norm())
            .into_iter()
            .fold(0.0, f64::max)
    };
    let error = problem
        .places()
        .iter()
        .map(off)
        .fold(f64::INFINITY, f64::min);
    Ok((touched, error))
}

fn score(dir: &Path) -> Result<Vec<Score>> {
    let scene = arm_scene()?;
    let spec: Value = serde_json::from_str(&fs::read_to_string(dir.join("problems.json"))?)?;
    let vector = |v: &Value| -> Vec<f64> {
        let values = v.as_array().into_iter().flatten();
        values.filter_map(Value::as_f64).collect()
    };
    let problems: Vec<Problem> = spec["problems"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|p| Problem {
            half_extents: Vector3::from_iterator(vector(&p["size"])) / 2.0,
            from: pose_from(&p["from"]),
            to: pose_from(&p["to"]),
        })
        .collect();
    let mut scores = Vec::new();
    for file in results_files(dir)? {
        let data: Value = serde_json::from_str(&fs::read_to_string(&file)?)?;
        let mut score = Score {
            planner: data["planner"].as_str().unwrap_or("?").to_string(),
            solved: vec![false; problems.len()],
            times: vec![f64::NAN; problems.len()],
            durations: vec![f64::NAN; problems.len()],
            touching: 0,
            place_error: 0.0,
        };
        for r in data["results"].as_array().into_iter().flatten() {
            let id = r["id"].as_u64().ok_or("a result without id")? as usize;
            let problem = problems.get(id).ok_or("a result for no problem")?;
            score.times[id] = median(&vector(&r["planning_time_ms"]));
            if r["success"] != true {
                continue;
            }
            let stages = r["stages"].as_array().ok_or("no stages")?;
            let paths: Vec<Vec<Vec<f64>>> = stages
                .iter()
                .map(|s| {
                    let states = s["positions"].as_array().into_iter().flatten();
                    states.map(vector).collect()
                })
                .collect();
            if paths.len() != 6 || paths.iter().any(Vec::is_empty) {
                return Err(format!("task {id} of {} has not six stages", score.planner).into());
            }
            let (touched, error) = replay(&scene, problem, &paths)?;
            score.solved[id] = true;
            score.durations[id] = stages.iter().filter_map(|s| s["duration"].as_f64()).sum();
            score.touching += usize::from(touched);
            score.place_error = score.place_error.max(error);
        }
        scores.push(score);
    }
    Ok(scores)
}

pub fn compare(dir: &Path) -> Result<String> {
    let dir = dir.join("pick_place");
    if !dir.join("problems.json").exists() {
        return Ok(String::new());
    }
    let scores = score(&dir)?;
    let Some(n) = scores.first().map(|s| s.solved.len()) else {
        return Ok(String::new());
    };
    let shared = common(scores.iter().map(|s| &s.solved), n);
    let mut report = format!(
        "## Pick and place ({n} tasks, {} solved by all)\n\n| Planner | Solved | Median time, solved by all [ms] | Longest [ms] | Mean duration [s] | Touching | Max place error [mm] |\n|---|---|---|---|---|---|---|\n",
        shared.iter().filter(|&&s| s).count()
    );
    for s in &scores {
        report.push_str(&format!(
            "| {} | {}/{n} | {:.1} | {:.0} | {:.2} | {} | {:.2} |\n",
            s.planner,
            s.solved.iter().filter(|&&s| s).count(),
            median(&pick(&s.times, &shared)),
            s.times.iter().copied().fold(0.0, f64::max),
            mean(&pick(&s.durations, &shared)),
            s.touching,
            1e3 * s.place_error,
        ));
    }
    report.push('\n');
    Ok(report)
}
