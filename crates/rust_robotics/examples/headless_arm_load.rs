//! Carry a tray over a wall so that nothing on it slips: the same motions
//! timed as fast as the joints allow, slowed down as a whole until that is gentle
//! enough, by a factor for each or by one for all, and timed with a [`Load`], which goes slower only where it has to.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_arm_load --features manipulation
//! ```

use std::f64::consts::PI;

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use rust_robotics::manipulation::constrained::{ConstrainedRrtConnect, ToolConstraint};
use rust_robotics::manipulation::ik::{solve_ik_filtered, IkConfig};
use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::time_parameterization::TimeParameterizationConfig;
use rust_robotics::manipulation::{
    KinematicChain, Load, PlanningScene, RobotModel, Shape, WorldObject,
};

/// Largest tilt of the tray \[rad\].
const TILT: f64 = 0.05;
/// Between the tray and what lies on it.
const FRICTION: f64 = 0.25;
/// Time between two samples \[s\].
const PERIOD: f64 = 0.01;

/// The most that the force on the load leans over from the upright of the tray
/// \[rad\], by where it is at each sample. It slips beyond the friction angle.
fn lean(chain: &KinematicChain, load: &Load, positions: &[Vec<f64>], period: f64) -> f64 {
    let tools = positions.iter().map(|q| chain.forward_kinematics(q));
    let tools: Vec<_> = tools.collect();
    let three = tools.windows(3).map(|w| {
        let place = |k: usize| (w[k] * Point3::from(load.at)).coords;
        let acceleration = (place(2) - place(1) * 2.0 + place(0)) / (period * period);
        // The tool points down.
        Load::lean(&(w[1].rotation * -Vector3::z()), &acceleration)
    });
    three.fold(0.0, f64::max)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut chain = RobotModel::from_urdf_str(ARM6_URDF)?.chain("base_link", "tool0")?;
    chain.set_acceleration_limits(&[10.0, 10.0, 10.0, 15.0, 15.0, 15.0])?;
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

    // The part lies 5 cm off the middle.
    let friction = FRICTION.atan();
    let load = Load::resting(Vector3::new(0.05, 0.0, 0.0), friction, TILT)?;
    println!(
        "Friction {FRICTION}: slips when leaning by {:.1} deg, so no more than {:.2} m/s^2",
        friction.to_degrees(),
        load.acceleration
    );

    let down = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), PI);
    let pose = |x: f64, y: f64| Isometry3::from_parts(Translation3::new(x, y, 0.36), down);
    let tray = ToolConstraint::keep_upright(&pose(0.0, 0.0), TILT);
    let ik = IkConfig::default();
    let timing = TimeParameterizationConfig {
        sample_period: PERIOD,
        ..Default::default()
    };
    // Time and lean of the fastest, the slowed down and the gentle motions.
    let mut all: [Vec<(f64, f64)>; 3] = Default::default();
    let mut factor = 1.0_f64;
    let mut carrying = scene.clone();
    carrying.set_load(Some(load))?;
    for k in 0..25 {
        let place = |i: i32| 0.35 + 0.05 * f64::from(i % 5);
        let (from, to) = (pose(place(k), -0.25), pose(place(k / 5), 0.25));
        let valid = |q: &[f64]| scene.is_state_valid(q);
        let home = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];
        let start = solve_ik_filtered(scene.chain(), &from, &home, &ik, valid)?.q;
        let planner = ConstrainedRrtConnect::new(&scene, vec![tray.clone()], Default::default())?;
        let (path, _) = planner.plan_to_pose(&start, &to, &ik, 8)?;

        let (fast, _) = planner.parameterize(&path, &timing)?;
        let leans = |period| lean(scene.chain(), &load, &fast.positions, period);
        all[0].push((fast.duration(), leans(PERIOD)));
        // The least that is enough for this one.
        let (mut low, mut high) = (1.0, 10.0);
        for _ in 0..30 {
            let slower = (low + high) / 2.0;
            match leans(PERIOD * slower) <= friction {
                true => high = slower,
                false => low = slower,
            }
        }
        factor = factor.max(high);
        all[1].push((fast.duration() * high, leans(PERIOD * high)));

        let planner =
            ConstrainedRrtConnect::new(&carrying, vec![tray.clone()], Default::default())?;
        let (gentle, _) = planner.parameterize(&path, &timing)?;
        let leans = lean(scene.chain(), &load, &gentle.positions, PERIOD);
        all[2].push((gentle.duration(), leans));
    }
    let names = [
        "as fast as it goes",
        "slowed down one by one",
        "with a load",
    ];
    let mut means = [0.0; 3];
    for ((name, each), mean) in names.iter().zip(&all).zip(&mut means) {
        let count = each.len();
        *mean = each.iter().map(|e| e.0).sum::<f64>() / count as f64;
        let worst = each.iter().map(|e| e.1).fold(0.0, f64::max);
        let slipping = each.iter().filter(|e| e.1 > 1.001 * friction).count();
        println!(
            "{name:<23} {mean:.2} s on average, leaning by up to {:4.1} deg, slips in {slipping}/{count}",
            worst.to_degrees()
        );
    }
    println!(
        "With one factor for all, {factor:.2}, it would be {:.2} s",
        factor * means[0]
    );
    let slips = all[2].iter().any(|e| e.1 > 1.001 * friction);
    if slips || means[2] >= means[1] {
        return Err("a load should be carried safely, and faster than by slowing down".into());
    }
    Ok(())
}
