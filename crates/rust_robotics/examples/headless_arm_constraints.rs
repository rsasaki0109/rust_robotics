//! Carry a cup over a wall without spilling it: the same task planned with
//! and without a constraint that keeps the tool upright, from many start and
//! goal positions.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_arm_constraints --features manipulation
//! ```

use std::f64::consts::PI;
use std::time::Instant;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rust_robotics::manipulation::constrained::{
    ConstrainedRrtConnect, ConstrainedRrtConnectConfig, ToolConstraint,
};
use rust_robotics::manipulation::ik::{solve_ik_filtered, IkConfig};
use rust_robotics::manipulation::planner::{RrtConnect, RrtConnectConfig};
use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::time_parameterization::{
    parameterize_collision_free, JointTrajectory, TimeParameterizationConfig,
};
use rust_robotics::manipulation::{PlanningScene, RobotModel, Shape, WorldObject};

/// Largest tilt allowed \[rad\].
const TILT: f64 = 0.05;

#[derive(Default)]
struct Tally {
    solved: usize,
    plan_ms: Vec<f64>,
    timing_ms: Vec<f64>,
    seconds: Vec<f64>,
    worst_tilt: f64,
    touching: usize,
}

impl Tally {
    fn add(
        &mut self,
        plan_ms: f64,
        timing_ms: f64,
        trajectory: &JointTrajectory,
        scene: &PlanningScene,
        cup: &ToolConstraint,
    ) {
        self.solved += 1;
        self.plan_ms.push(plan_ms);
        self.timing_ms.push(timing_ms);
        self.seconds.push(trajectory.duration());
        for q in &trajectory.positions {
            let tilt = cup.usage(&scene.chain().forward_kinematics(q)) * TILT;
            self.worst_tilt = self.worst_tilt.max(tilt);
            self.touching += usize::from(scene.min_distance(q) <= 0.0);
        }
    }

    fn print(mut self, name: &str, of: usize) {
        let mut at = |values: fn(&mut Self) -> &mut Vec<f64>, part: f64| {
            let values = values(&mut self);
            values.sort_by(f64::total_cmp);
            values
                .get((part * values.len() as f64) as usize)
                .copied()
                .unwrap_or(f64::NAN)
        };
        let (plan, slow) = (at(|t| &mut t.plan_ms, 0.5), at(|t| &mut t.plan_ms, 0.95));
        let (timing, seconds) = (at(|t| &mut t.timing_ms, 0.5), at(|t| &mut t.seconds, 0.5));
        println!(
            "{name:<24} solved {}/{of}, plan {plan:.1} ms (95 %: {slow:.1}), timing {timing:.1} ms, \
             motion {seconds:.2} s, worst tilt {:.1} deg, samples touching {}",
            self.solved,
            self.worst_tilt.to_degrees(),
            self.touching
        );
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut chain = RobotModel::from_urdf_str(ARM6_URDF)?.chain("base_link", "tool0")?;
    chain.set_acceleration_limits(&[3.0, 3.0, 4.0, 6.0, 6.0, 6.0])?;
    let mut scene = PlanningScene::new(chain);
    let boxed = |name: &str, half: [f64; 3], at: [f64; 3]| {
        let half_extents = Vector3::from(half);
        let pose = Isometry3::translation(at[0], at[1], at[2]);
        WorldObject::new(name, Shape::Box { half_extents }, pose)
    };
    scene.add_object(boxed("table", [0.3, 0.6, 0.1], [0.55, 0.0, 0.1]));
    scene.add_object(boxed("wall", [0.3, 0.02, 0.15], [0.55, 0.0, 0.35]));
    scene.set_padding(0.01);
    scene.generate_collision_matrix(10_000, 0.95, 1);

    // The tool points down; places on either side of the wall.
    let down = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), PI);
    let pose = |x: f64, y: f64| Isometry3::from_parts(Translation3::new(x, y, 0.36), down);
    let cup = ToolConstraint::keep_upright(&pose(0.0, 0.0), TILT);
    let home = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];
    let ik = IkConfig::default();
    let timing = TimeParameterizationConfig::default();
    let (mut free, mut kept) = (Tally::default(), Tally::default());
    let mut tasks = 0;
    for k in 0..50u64 {
        let place = |i: u64| 0.35 + 0.05 * (i % 5) as f64;
        let (from, to) = (pose(place(k), -0.25), pose(place(k / 5), 0.25));
        let valid = |q: &[f64]| scene.is_state_valid(q);
        let Ok(start) = solve_ik_filtered(scene.chain(), &from, &home, &ik, valid) else {
            continue;
        };
        tasks += 1;
        let config = RrtConnectConfig {
            seed: k,
            ..Default::default()
        };
        let planner = RrtConnect::new(&scene, config)?;
        let t = Instant::now();
        if let Ok((path, _)) = planner.plan_to_pose(&start.q, &to, &ik, 8) {
            let plan_ms = t.elapsed().as_secs_f64() * 1e3;
            let t = Instant::now();
            let (trajectory, _) = parameterize_collision_free(&scene, &path, &timing)?;
            let timing_ms = t.elapsed().as_secs_f64() * 1e3;
            free.add(plan_ms, timing_ms, &trajectory, &scene, &cup);
        }
        let config = ConstrainedRrtConnectConfig {
            seed: k,
            ..Default::default()
        };
        let planner = ConstrainedRrtConnect::new(&scene, vec![cup.clone()], config)?;
        let t = Instant::now();
        match planner.plan_to_pose(&start.q, &to, &ik, 8) {
            Ok((path, _)) => {
                let plan_ms = t.elapsed().as_secs_f64() * 1e3;
                let t = Instant::now();
                let (trajectory, _) = planner.parameterize(&path, &timing)?;
                let timing_ms = t.elapsed().as_secs_f64() * 1e3;
                kept.add(plan_ms, timing_ms, &trajectory, &scene, &cup);
            }
            Err(error) => println!("task {k}: {error}"),
        }
    }
    let ok = tasks > 0 && kept.solved == tasks && kept.touching == 0;
    let ok = ok && kept.worst_tilt <= 1.02 * TILT;
    free.print("no constraint", tasks);
    kept.print("cup kept upright", tasks);
    if ok {
        Ok(())
    } else {
        Err("some task failed or spilled".into())
    }
}
