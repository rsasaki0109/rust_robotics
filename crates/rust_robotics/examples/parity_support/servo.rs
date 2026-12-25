//! Constant velocities of the tool for [`Servo`] and MoveIt Servo
//! (`scripts/parity/moveit_servo.py`), from random states in the scene of the
//! arm queries. Many of them lead into an obstacle, a joint limit or a
//! singularity.

use std::fs;
use std::path::Path;
use std::time::Instant;

use nalgebra::{UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::manipulation::collision::PlanningScene;
use rust_robotics::manipulation::servo::{Servo, ServoCommand, ServoConfig};
use serde_json::{json, Value};

use super::{mean, median, results_files, write, Result, Robot};

const PERIOD: f64 = 0.01;
/// Steps with the command, and then without one.
const STEPS: usize = 200;
const STOP: usize = 60;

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

pub fn export(dir: &Path, robot: &Robot, count: usize, seed: u64) -> Result<()> {
    let dir = dir.join("servo");
    let scene = robot.scene()?;
    let chain = scene.chain();
    let tasks = tasks(&scene, count, seed);
    let mut listed = Vec::new();
    let mut results = Vec::new();
    for (id, task) in tasks.iter().enumerate() {
        listed.push(json!({
            "id": id, "start": task.start, "twist": task.twist, "steps": STEPS, "stop": STOP,
        }));
        let [x, y, z, a, b, c] = task.twist;
        let command = ServoCommand::Twist {
            linear: Vector3::new(x, y, z),
            angular: Vector3::new(a, b, c),
        };
        let config = ServoConfig {
            period: PERIOD,
            time_limit: PERIOD / 2.0,
            ..Default::default()
        };
        let mut servo = Servo::new(chain, &task.start, config)?;
        let (mut positions, mut times, mut status) = (vec![task.start.clone()], vec![], vec![]);
        for k in 0..STEPS + STOP {
            let command = if k < STEPS {
                &command
            } else {
                &ServoCommand::Stop
            };
            let t = Instant::now();
            let step = servo.step(&scene, command)?;
            times.push(t.elapsed().as_secs_f64() * 1e6);
            status.push(step.status as usize);
            positions.push(step.positions);
        }
        results.push(json!({
            "id": id, "positions": positions, "times_us": times, "status": status,
        }));
    }
    let names = chain.joints().iter().map(|j| j.name.clone());
    write(
        &dir.join("tasks.json"),
        serde_json::to_string(&json!({
            "period": PERIOD, "joint_names": names.collect::<Vec<_>>(),
            "robot": robot.to_json(), "tasks": listed,
        }))?,
    )?;
    write(
        &dir.join("results_rust.json"),
        serde_json::to_string(&json!({
            "kind": "servo", "planner": "RustRobotics Servo", "results": results,
        }))?,
    )?;
    println!("servo: {} tasks -> {}", listed.len(), dir.display());
    Ok(())
}

pub fn compare(dir: &Path) -> Result<String> {
    let dir = dir.join("servo");
    if !dir.join("tasks.json").exists() {
        return Ok(String::new());
    }
    let spec: Value = serde_json::from_str(&fs::read_to_string(dir.join("tasks.json"))?)?;
    let scene = Robot::from_json(&spec["robot"]).scene()?;
    let chain = scene.chain();
    let numbers = |v: &Value| -> Vec<f64> {
        let v = v.as_array().into_iter().flatten();
        v.filter_map(Value::as_f64).collect()
    };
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
            let between = |a: &[f64], b: &[f64], t: f64| -> Vec<f64> {
                a.iter().zip(b).map(|(a, b)| a + (b - a) * t).collect()
            };
            let touches = path.windows(2).any(|w| {
                (0..4).any(|k| {
                    let q = between(&w[0], &w[1], f64::from(k) / 4.0);
                    !scene.is_state_valid(&q) && !scene.contacts(&q).is_empty()
                })
            });
            touching += usize::from(touches);
            beyond += usize::from(path.iter().any(|q| !chain.within_limits(q)));
            let mut worst = 0.0f64;
            let mut before = vec![0.0; chain.dof()];
            for w in path.windows(2) {
                for (j, joint) in chain.joints().iter().enumerate() {
                    let v = (w[1][j] - w[0][j]) / PERIOD;
                    v_peak = v_peak.max(v.abs() / joint.max_velocity);
                    worst = worst.max((v - before[j]).abs() / PERIOD / joint.max_acceleration);
                    before[j] = v;
                }
            }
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
    Ok(report)
}
