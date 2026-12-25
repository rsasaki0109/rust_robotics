//! Constant velocities of the tool for [`Servo`] and MoveIt Servo
//! (`scripts/parity/moveit_servo.py`), from random states in the scene of the
//! arm queries. Many of them lead into an obstacle, a joint limit or a
//! singularity. And targets to move to, half of them with an object in the
//! straight way.

use std::fs;
use std::path::Path;
use std::time::{Duration, Instant};

use nalgebra::{Isometry3, Point3, Quaternion, Translation3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::manipulation::cartesian::{compute_cartesian_path, CartesianConfig};
use rust_robotics::manipulation::collision::PlanningScene;
use rust_robotics::manipulation::constrained::ToolConstraint;
use rust_robotics::manipulation::detour::{DetourConfig, PoseServo};
use rust_robotics::manipulation::ik::{solve_ik, IkConfig};
use rust_robotics::manipulation::load::Load;
use rust_robotics::manipulation::robot_model::KinematicChain;
use rust_robotics::manipulation::servo::{Servo, ServoCommand, ServoConfig};
use serde_json::{json, Value};

use super::{mean, median, results_files, write, Result, Robot};

const PERIOD: f64 = 0.01;
/// Steps with the command, and then without one.
const STEPS: usize = 200;
const STOP: usize = 60;

/// Steps to get to a target.
const GOAL_STEPS: usize = 600;
/// An arm has arrived if it is this close \[m\] and turned by no more than that
/// \[rad\].
const ARRIVED: (f64, f64) = (0.005, 0.02);

/// What the tool carries upright stands this high above it \[m\], and stays there
/// as long as what it feels leans over by no more than that \[rad\].
const HEIGHT: f64 = 0.1;
const LEAN: f64 = 15.0 * std::f64::consts::PI / 180.0;

struct Task {
    start: Vec<f64>,
    twist: [f64; 6],
}

fn tasks(scene: &PlanningScene, count: usize, seed: u64) -> Vec<Task> {
    let mut rng = StdRng::seed_from_u64(seed);
    let chain = scene.chain();
    // Not where MoveIt Servo would refuse to start: next to an obstacle, a
    // limit or a singularity.
    let mut free = scene.clone();
    free.set_padding(0.025);
    let is_free = |q: &Vec<f64>| {
        let mut joints = q.iter().zip(chain.joints());
        let sizes = chain.jacobian(q).singular_values();
        joints.all(|(q, j)| j.continuous || (*q > j.lower + 0.2 && *q < j.upper - 0.2))
            && sizes.max() / sizes.min() < 9.0
            && chain.forward_kinematics(q).translation.z > 0.25
            && free.is_state_valid(q)
    };
    let mut tasks = Vec::new();
    while tasks.len() < count {
        let start = chain.random_state(&mut rng);
        if !is_free(&start) {
            continue;
        }
        let mut way = || loop {
            let v = Vector3::from_fn(|_, _| rng.random_range(-1.0..1.0));
            if v.norm() > 0.1 && v.norm() < 1.0 {
                return v.normalize();
            }
        };
        let (linear, angular) = (way(), way());
        let linear = linear * rng.random_range(0.1..0.5);
        let angular = angular
            * if tasks.len() % 2 == 0 {
                0.0
            } else {
                rng.random_range(0.2..1.0)
            };
        tasks.push(Task {
            start,
            twist: [
                linear.x, linear.y, linear.z, angular.x, angular.y, angular.z,
            ],
        });
    }
    tasks
}

/// States without contact to start from and targets a hand's breadth or more
/// away. The straight way there is within the limits of the arm, and for every
/// other one an object is in the way. If `upright`, the tool only has to turn
/// about the vertical.
fn goals(
    scene: &PlanningScene,
    count: usize,
    seed: u64,
    upright: bool,
) -> Result<Vec<(Vec<f64>, Isometry3<f64>)>> {
    let mut rng = StdRng::seed_from_u64(seed);
    let chain = scene.chain();
    let starts = tasks(scene, count, seed);
    let mut free = scene.clone();
    free.set_padding(0.025);
    let mut empty = scene.clone();
    for object in scene.objects() {
        empty.remove_object(&object.name);
    }
    let mut goals: Vec<(Vec<f64>, Isometry3<f64>)> = Vec::new();
    let mut starts = starts.iter().cycle();
    while goals.len() < count {
        let start = starts.next().expect("there is one at least").start.clone();
        let from = chain.forward_kinematics(&start);
        for _ in 0..2000 {
            let mut q = chain.random_state(&mut rng);
            let mut goal = chain.forward_kinematics(&q);
            if upright {
                let turn = Vector3::z() * rng.random_range(-1.0..1.0);
                goal.rotation = UnitQuaternion::new(turn) * from.rotation;
                let ik = IkConfig {
                    max_restarts: 0,
                    ..Default::default()
                };
                let Ok(there) = solve_ik(chain, &goal, &q, &ik) else {
                    continue;
                };
                q = there.q;
            }
            let far = (goal.translation.vector - from.translation.vector).norm();
            let near = (0.15..0.5).contains(&far) && goal.rotation.angle_to(&from.rotation) < 1.0;
            if !near || goal.translation.z < 0.25 || !free.is_state_valid(&q) {
                continue;
            }
            let gets_there = |scene: &PlanningScene| {
                compute_cartesian_path(scene, &start, &[goal], &CartesianConfig::default())
                    .map(|path| path.fraction >= 1.0)
            };
            let blocked = goals.len() % 2 == 1;
            if gets_there(&empty)? && gets_there(scene)? != blocked {
                goals.push((start, goal));
                break;
            }
        }
    }
    Ok(goals)
}

/// The tool may tilt by no more than `tilt` from how it is at the start.
fn config(scene: &PlanningScene, start: &[f64], tilt: Option<f64>) -> ServoConfig {
    let from = scene.chain().forward_kinematics(start);
    let constraints = tilt.map(|tilt| ToolConstraint::keep_upright(&from, tilt));
    ServoConfig {
        period: PERIOD,
        time_limit: PERIOD / 2.0,
        constraints: constraints.into_iter().collect(),
        ..Default::default()
    }
}

/// Follows a command for some steps, and then none.
fn follow(
    scene: &PlanningScene,
    id: usize,
    start: &[f64],
    command: &ServoCommand,
    (steps, stop): (usize, usize),
    (slide, tilt): (bool, Option<f64>),
) -> Result<Value> {
    let config = ServoConfig {
        slide,
        ..config(scene, start, tilt)
    };
    let mut servo = Servo::new(scene.chain(), start, config)?;
    let (mut positions, mut times, mut status) = (vec![start.to_vec()], vec![], vec![]);
    for k in 0..steps + stop {
        let command = if k < steps {
            command
        } else {
            &ServoCommand::Stop
        };
        let t = Instant::now();
        let step = servo.step(scene, command)?;
        times.push(t.elapsed().as_secs_f64() * 1e6);
        status.push(step.status as usize);
        positions.push(step.positions);
    }
    Ok(json!({"id": id, "positions": positions, "times_us": times, "status": status}))
}

/// Where something is on this tool that stands on it, in its frame.
fn above(tool: &Isometry3<f64>) -> Vector3<f64> {
    tool.rotation.inverse() * Vector3::z() * HEIGHT
}

/// Gets to a target, with detours.
fn follow_around(
    scene: &PlanningScene,
    id: usize,
    start: &[f64],
    goal: &Isometry3<f64>,
    steps: usize,
    (tilt, lean): (Option<f64>, Option<f64>),
) -> Result<Value> {
    let config = config(scene, start, tilt);
    let mut scene = scene.clone();
    if let Some(lean) = lean {
        let at = above(&scene.chain().forward_kinematics(start));
        scene.set_load(Some(Load::resting(at, lean, tilt.unwrap_or(0.0))?))?;
    }
    let scene = &scene;
    let servo = Servo::new(scene.chain(), start, config)?;
    let mut servo = PoseServo::new(servo, DetourConfig::default())?;
    let (mut positions, mut times, mut status) = (vec![start.to_vec()], vec![], vec![]);
    let begin = Instant::now();
    for k in 0..steps {
        // In real time, as plans take some of it.
        let due = begin + Duration::from_secs_f64(k as f64 * PERIOD);
        std::thread::sleep(due.saturating_duration_since(Instant::now()));
        let t = Instant::now();
        let step = servo.step(scene, goal)?;
        times.push(t.elapsed().as_secs_f64() * 1e6);
        status.push(servo.progress() as usize);
        positions.push(step.positions);
    }
    let plans = servo.plans();
    Ok(json!({
        "id": id, "positions": positions, "times_us": times, "progress": status, "plans": plans,
    }))
}

/// Writes tasks and what becomes of them, with and without sliding.
fn write_all(
    dir: &Path,
    robot: &Robot,
    scene: &PlanningScene,
    tasks: Vec<(Value, Vec<f64>, ServoCommand)>,
    steps: (usize, usize),
    tilt: Option<f64>,
) -> Result<()> {
    for (slide, file, name) in [
        (true, "results_rust.json", "RustRobotics Servo"),
        (
            false,
            "results_rust_stopping.json",
            "RustRobotics Servo, not sliding",
        ),
    ] {
        let results = tasks
            .iter()
            .enumerate()
            .map(|(id, (_, start, command))| {
                follow(scene, id, start, command, steps, (slide, tilt))
            })
            .collect::<Result<Vec<_>>>()?;
        write(
            &dir.join(file),
            serde_json::to_string(&json!({
                "kind": "servo", "planner": name, "results": results,
            }))?,
        )?;
    }
    let around = tasks.iter().enumerate().filter_map(|(id, task)| {
        let ServoCommand::Pose(goal) = &task.2 else {
            return None;
        };
        Some((id, &task.1, goal))
    });
    let around: Vec<_> = around.collect();
    let kept = [
        (
            (tilt, None),
            "results_rust_detours.json",
            "RustRobotics Servo with detours",
        ),
        (
            (tilt, Some(LEAN)),
            "results_rust_detours_load.json",
            "RustRobotics Servo with detours, for a load",
        ),
        (
            (None, None),
            "results_rust_detours_free.json",
            "RustRobotics Servo with detours, free to tilt",
        ),
    ];
    let kept = kept.iter().take(1 + 2 * usize::from(tilt.is_some()));
    for (kept, file, name) in kept.filter(|_| !around.is_empty()) {
        // Some at a time, as they mostly wait.
        let mut results = Vec::new();
        for some in around.chunks(4) {
            let some = std::thread::scope(|threads| {
                let running: Vec<_> = some
                    .iter()
                    .map(|&(id, start, goal)| {
                        let run = move || {
                            follow_around(scene, id, start, goal, steps.0, *kept)
                                .map_err(|e| e.to_string())
                        };
                        threads.spawn(run)
                    })
                    .collect();
                let ends = running.into_iter().map(|run| run.join().expect("no panic"));
                ends.collect::<std::result::Result<Vec<_>, _>>()
            })?;
            results.extend(some);
        }
        write(
            &dir.join(file),
            serde_json::to_string(&json!({
                "kind": "servo", "planner": name, "results": results,
            }))?,
        )?;
    }
    let joints = scene.chain().joints().iter();
    let names: Vec<_> = joints.map(|j| j.name.clone()).collect();
    let listed: Vec<_> = tasks.into_iter().map(|(task, _, _)| task).collect();
    println!("servo: {} tasks -> {}", listed.len(), dir.display());
    write(
        &dir.join("tasks.json"),
        serde_json::to_string(&json!({
            "period": PERIOD, "joint_names": names, "robot": robot.to_json(), "tasks": listed, "tilt": tilt,
            "lean": tilt.map(|_| LEAN),
        }))?,
    )
}

pub fn export(dir: &Path, robot: &Robot, count: usize, seed: u64) -> Result<()> {
    let scene = robot.scene()?;
    let ways = tasks(&scene, count, seed).into_iter().enumerate();
    let ways = ways.map(|(id, task)| {
        let [x, y, z, a, b, c] = task.twist;
        let command = ServoCommand::Twist {
            linear: Vector3::new(x, y, z),
            angular: Vector3::new(a, b, c),
        };
        let listed = json!({
            "id": id, "start": task.start, "twist": task.twist, "steps": STEPS, "stop": STOP,
        });
        (listed, task.start, command)
    });
    write_all(
        &dir.join("servo"),
        robot,
        &scene,
        ways.collect(),
        (STEPS, STOP),
        None,
    )?;
    export_goals(&dir.join("servo_goals"), robot, count, seed, None)
}

/// Targets, and with `tilt` as many without tilting the tool by more than that
/// \[rad\].
pub fn export_goals(
    dir: &Path,
    robot: &Robot,
    count: usize,
    seed: u64,
    tilt: Option<f64>,
) -> Result<()> {
    let scene = robot.scene()?;
    let goals = goals(&scene, count, seed, tilt.is_some())?;
    let goals = goals.into_iter().enumerate();
    let goals = goals.map(|(id, (start, goal))| {
        let (at, turn) = (goal.translation, goal.rotation);
        let listed = json!({
            "id": id, "start": start, "steps": GOAL_STEPS, "stop": 0, "straight": id % 2 == 0,
            "goal": [at.x, at.y, at.z, turn.w, turn.i, turn.j, turn.k],
        });
        (listed, start, ServoCommand::Pose(goal))
    });
    write_all(dir, robot, &scene, goals.collect(), (GOAL_STEPS, 0), tilt)
}

/// Whether anything touches on the way, looked at four times per step.
fn touches(scene: &PlanningScene, path: &[Vec<f64>]) -> bool {
    path.windows(2).any(|w| {
        (0..4).any(|k| {
            let t = f64::from(k) / 4.0;
            let both = w[0].iter().zip(&w[1]);
            let q: Vec<f64> = both.map(|(a, b)| a + (b - a) * t).collect();
            !scene.is_state_valid(&q) && !scene.contacts(&q).is_empty()
        })
    })
}

/// The highest acceleration over the limit on it.
fn peak(chain: &KinematicChain, path: &[Vec<f64>]) -> f64 {
    let mut worst = 0.0f64;
    let mut before = vec![0.0; chain.dof()];
    for w in path.windows(2) {
        for (j, joint) in chain.joints().iter().enumerate() {
            let v = (w[1][j] - w[0][j]) / PERIOD;
            worst = worst.max((v - before[j]).abs() / PERIOD / joint.max_acceleration);
            before[j] = v;
        }
    }
    worst
}

/// The most that something on the tool feels itself lean over \[rad\], from
/// where it is at each step.
fn lean(chain: &KinematicChain, path: &[Vec<f64>]) -> f64 {
    let at = above(&chain.forward_kinematics(&path[0]));
    let tools: Vec<_> = path.iter().map(|q| chain.forward_kinematics(q)).collect();
    let three = tools.windows(3).map(|w| {
        let place = |k: usize| (w[k] * Point3::from(at)).coords;
        let acceleration = (place(2) - place(1) * 2.0 + place(0)) / (PERIOD * PERIOD);
        Load::lean(&(w[1].rotation * at), &acceleration)
    });
    three.fold(0.0, f64::max)
}

fn numbers(v: &Value) -> Vec<f64> {
    let v = v.as_array().into_iter().flatten();
    v.filter_map(Value::as_f64).collect()
}

fn compare_goals(dir: &Path) -> Result<String> {
    if !dir.join("tasks.json").exists() {
        return Ok(String::new());
    }
    let spec: Value = serde_json::from_str(&fs::read_to_string(dir.join("tasks.json"))?)?;
    let scene = Robot::from_json(&spec["robot"]).scene()?;
    let chain = scene.chain();
    let tasks = spec["tasks"].as_array().cloned().unwrap_or_default();
    let mut report = format!(
        "## Servo to a target ({} tasks)\n\n| Servo | Arrived, straight way free | Arrived, blocked | Distance left if blocked, median / mean [mm] | Time to arrive, median [s] | Touching | Beyond a joint limit | Peak a/a_max | Worst tilt [deg] | Tilted too far | Worst lean of a load [deg] | Load leaning too far |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n",
        tasks.len()
    );
    for file in results_files(dir)? {
        let data: Value = serde_json::from_str(&fs::read_to_string(&file)?)?;
        let (mut arrived, mut all) = ([0; 2], [0; 2]);
        let (mut left, mut times) = (vec![], vec![]);
        let (mut touching, mut beyond, mut worst) = (0, 0, 0.0f64);
        let (mut tilted, mut spilled) = (0.0f64, 0);
        let (mut leant, mut moved) = (0.0f64, 0);
        for r in data["results"].as_array().into_iter().flatten() {
            let task = &tasks[r["id"].as_u64().unwrap_or(0) as usize];
            let path = r["positions"].as_array().into_iter().flatten();
            let path: Vec<Vec<f64>> = path.map(numbers).collect();
            let goal = numbers(&task["goal"]);
            let turn = Quaternion::new(goal[3], goal[4], goal[5], goal[6]);
            let goal = Isometry3::from_parts(
                Translation3::new(goal[0], goal[1], goal[2]),
                UnitQuaternion::from_quaternion(turn),
            );
            let away = |q: &Vec<f64>| {
                let at = chain.forward_kinematics(q);
                let far = (at.translation.vector - goal.translation.vector).norm();
                (far, at.rotation.angle_to(&goal.rotation))
            };
            let there = |q: &Vec<f64>| {
                let (far, turn) = away(q);
                far < ARRIVED.0 && turn < ARRIVED.1
            };
            let blocked = usize::from(task["straight"] == json!(false));
            all[blocked] += 1;
            let last = &path[path.len() - 1];
            if there(last) {
                arrived[blocked] += 1;
                let before = path.iter().rposition(|q| !there(q));
                times.push(before.map_or(0.0, |k| (k + 1) as f64 * PERIOD));
            }
            if blocked == 1 {
                left.push(away(last).0 * 1e3);
            }
            touching += usize::from(touches(&scene, &path));
            beyond += usize::from(path.iter().any(|q| !chain.within_limits(q)));
            worst = worst.max(peak(chain, &path));
            if let Some(most) = spec["tilt"].as_f64() {
                let cup = ToolConstraint::keep_upright(&chain.forward_kinematics(&path[0]), 1.0);
                let tilts = path.iter().map(|q| cup.usage(&chain.forward_kinematics(q)));
                let tilt = tilts.fold(0.0, f64::max);
                tilted = tilted.max(tilt);
                spilled += usize::from(tilt > 1.001 * most);
            }
            if let Some(most) = spec["lean"].as_f64() {
                let lean = lean(chain, &path);
                leant = leant.max(lean);
                moved += usize::from(lean > 1.001 * most);
            }
        }
        report.push_str(&format!(
            "| {} | {}/{} | {}/{} | {:.0} / {:.0} | {:.2} | {touching} | {beyond} | {worst:.2} | {:.1} | {spilled} | {:.1} | {moved} |\n",
            data["planner"].as_str().unwrap_or("?"),
            arrived[0],
            all[0],
            arrived[1],
            all[1],
            median(&left),
            mean(&left),
            median(&times),
            tilted.to_degrees(),
            leant.to_degrees(),
        ));
    }
    report.push('\n');
    Ok(report)
}

pub fn compare(dir: &Path) -> Result<String> {
    let goals = compare_goals(&dir.join("servo_goals"))?;
    let goals = goals + &compare_goals(&dir.join("servo_upright"))?;
    let dir = dir.join("servo");
    if !dir.join("tasks.json").exists() {
        return Ok(goals);
    }
    let spec: Value = serde_json::from_str(&fs::read_to_string(dir.join("tasks.json"))?)?;
    let scene = Robot::from_json(&spec["robot"]).scene()?;
    let chain = scene.chain();
    let tasks = spec["tasks"].as_array().cloned().unwrap_or_default();
    let mut report = format!(
        "## Servo ({} tasks)\n\n| Servo | Touching | Beyond a joint limit | Mean way along the command [m] | Mean / worst distance from its line [mm] | Mean / worst turn not asked for [deg] | Peak v/v_max | Peak a/a_max | Tasks with a/a_max > 1.05 | Time per step, median / 99 % / longest [us] |\n|---|---|---|---|---|---|---|---|---|---|\n",
        tasks.len()
    );
    for file in results_files(&dir)? {
        let data: Value = serde_json::from_str(&fs::read_to_string(&file)?)?;
        let (mut touching, mut beyond, mut rough) = (0, 0, 0);
        let (mut along, mut off, mut turned, mut times) = (vec![], vec![], vec![], vec![]);
        let (mut v_peak, mut a_peak) = (0.0f64, 0.0f64);
        for r in data["results"].as_array().into_iter().flatten() {
            let task = &tasks[r["id"].as_u64().unwrap_or(0) as usize];
            let path: Vec<Vec<f64>> = r["positions"]
                .as_array()
                .into_iter()
                .flatten()
                .map(numbers)
                .collect();
            times.extend(numbers(&r["times_us"]));
            touching += usize::from(touches(&scene, &path));
            beyond += usize::from(path.iter().any(|q| !chain.within_limits(q)));
            for w in path.windows(2) {
                for (j, joint) in chain.joints().iter().enumerate() {
                    v_peak = v_peak.max((w[1][j] - w[0][j]).abs() / PERIOD / joint.max_velocity);
                }
            }
            let worst = peak(chain, &path);
            a_peak = a_peak.max(worst);
            rough += usize::from(worst > 1.05);
            let twist = numbers(&task["twist"]);
            let linear = Vector3::new(twist[0], twist[1], twist[2]).normalize();
            let angular = Vector3::new(twist[3], twist[4], twist[5]);
            let axis = angular.try_normalize(1e-9).unwrap_or_default();
            let from = chain.forward_kinematics(&path[0]);
            let (mut far, mut turn) = (0.0f64, 0.0f64);
            for q in &path {
                let at = chain.forward_kinematics(q);
                let moved = at.translation.vector - from.translation.vector;
                far = far.max((moved - linear * moved.dot(&linear)).norm());
                let turned: Vector3<f64> = (at.rotation * from.rotation.inverse()).scaled_axis();
                let asked = UnitQuaternion::new(axis * turned.dot(&axis));
                turn = turn.max((asked * from.rotation).angle_to(&at.rotation));
            }
            off.push(far * 1e3);
            turned.push(turn.to_degrees());
            let end = chain.forward_kinematics(&path[path.len() - 1]);
            along.push((end.translation.vector - from.translation.vector).dot(&linear));
        }
        let most = |v: &[f64]| v.iter().copied().fold(0.0, f64::max);
        times.sort_by(f64::total_cmp);
        report.push_str(&format!(
            "| {} | {touching} | {beyond} | {:.3} | {:.2} / {:.1} | {:.2} / {:.1} | {v_peak:.2} | {a_peak:.2} | {rough} | {:.0} / {:.0} / {:.0} |\n",
            data["planner"].as_str().unwrap_or("?"),
            mean(&along),
            mean(&off),
            most(&off),
            mean(&turned),
            most(&turned),
            median(&times),
            times.get(times.len() * 99 / 100).copied().unwrap_or(f64::NAN),
            most(&times),
        ));
    }
    report.push('\n');
    report.push_str(&goals);
    Ok(report)
}
