//! MoveIt-style pick approach without ROS: URDF -> planning scene ->
//! collision matrix by sampling -> IK pose goal -> RRT-Connect ->
//! TOPP-RA time parameterization -> Cartesian approach.
//!
//! A 6-DOF arm starts on one side of a divider standing on a table and has
//! to reach above a part on the other side, then move straight down to it.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_arm_motion_planning --features manipulation
//! ```

use std::f64::consts::PI;
use std::time::Instant;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rust_robotics::manipulation::cartesian::{compute_cartesian_path, CartesianConfig};
use rust_robotics::manipulation::collision::{DisableReason, PlanningScene, Shape, WorldObject};
use rust_robotics::manipulation::ik::IkConfig;
use rust_robotics::manipulation::planner::{path_length, RrtConnect, RrtConnectConfig};
use rust_robotics::manipulation::robot_model::RobotModel;
use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::time_parameterization::{
    jerk_ratio, limit_ratios, parameterize_collision_free, TimeParameterizationConfig,
};

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // Robot model and planning group.
    let t = Instant::now();
    let model = RobotModel::from_urdf_str(ARM6_URDF)?;
    let mut chain = model.chain("base_link", "tool0")?;
    chain.set_acceleration_limits(&[3.0, 3.0, 4.0, 6.0, 6.0, 6.0])?;
    let parse_ms = ms(t);

    // Planning scene: floor, table, a divider on the table and a part.
    let mut scene = PlanningScene::new(chain.clone());
    let boxed = |name: &str, half: [f64; 3], at: [f64; 3]| {
        WorldObject::new(
            name,
            Shape::Box {
                half_extents: Vector3::new(half[0], half[1], half[2]),
            },
            Isometry3::translation(at[0], at[1], at[2]),
        )
    };
    scene.add_object(boxed("floor", [2.0, 2.0, 0.01], [0.0, 0.0, -0.01]));
    scene.add_object(boxed("table", [0.2, 0.6, 0.1], [0.55, 0.0, 0.1]));
    scene.add_object(boxed("divider", [0.2, 0.02, 0.2], [0.55, 0.0, 0.4]));
    scene.add_object(boxed("part", [0.02, 0.02, 0.02], [0.5, 0.3, 0.22]));
    scene.allow_object_collision("base_link", "floor")?;
    // Keep 1 cm between the robot and everything else.
    scene.set_padding(0.01);

    // Allowed collision matrix by sampling, as the MoveIt Setup Assistant does.
    let t = Instant::now();
    scene.generate_collision_matrix(10_000, 0.95, 1);
    let acm_ms = ms(t);
    let pairs = scene.disabled_pairs();
    let count = |r: DisableReason| pairs.iter().filter(|p| p.2 == r).count();
    println!("== Setup ==");
    println!(
        "URDF -> chain: {} joints, {} links ({parse_ms:.2} ms)",
        chain.dof(),
        chain.link_names().len()
    );
    println!(
        "collision matrix: {} adjacent, {} default, {} never-colliding pairs disabled ({acm_ms:.1} ms, 10k samples)",
        count(DisableReason::Adjacent),
        count(DisableReason::Default),
        count(DisableReason::Never)
    );

    let home = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];
    if !scene.is_state_valid(&home) {
        return Err(format!("home is invalid: {:?}", scene.contacts(&home)).into());
    }

    // Pose goal: 12 cm above the part, gripper pointing down.
    let down = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), PI);
    let pre_grasp = Isometry3::from_parts(Translation3::new(0.5, 0.3, 0.36), down);
    let planner = RrtConnect::new(
        &scene,
        RrtConnectConfig {
            seed: 3,
            ..RrtConnectConfig::default()
        },
    )?;
    let t = Instant::now();
    let (path, stats) = planner.plan_to_pose(&home, &pre_grasp, &IkConfig::default(), 8)?;
    let plan_ms = ms(t);
    println!("\n== Plan to pre-grasp (IK goal + RRT-Connect) ==");
    println!(
        "{} iterations, {} tree nodes, {} -> {} waypoints, joint-space length {:.2} -> {:.2} rad ({plan_ms:.1} ms)",
        stats.iterations,
        stats.tree_nodes,
        stats.raw_waypoints,
        path.len(),
        stats.raw_length,
        path_length(&path)
    );

    // Time parameterization.
    let t = Instant::now();
    let config = TimeParameterizationConfig::default();
    let (trajectory, deviation) = parameterize_collision_free(&scene, &path, &config)?;
    let topp_ms = ms(t);
    let v_max: Vec<f64> = chain.joints().iter().map(|j| j.max_velocity).collect();
    let a_max: Vec<f64> = chain.joints().iter().map(|j| j.max_acceleration).collect();
    let (v_ratio, a_ratio) = limit_ratios(&trajectory, &v_max, &a_max);
    // Real contacts (distance zero), ignoring the padding margin.
    let invalid = trajectory
        .positions
        .iter()
        .filter(|q| !scene.chain().within_limits(q) || scene.min_distance(q) <= 0.0)
        .count();
    let clearance = trajectory
        .positions
        .iter()
        .map(|q| scene.min_distance(q))
        .fold(f64::INFINITY, f64::min);
    println!("\n== TOPP-RA ==");
    println!(
        "duration {:.3} s, {} samples at {:.0} ms, blend deviation {deviation:.4} rad ({topp_ms:.2} ms incl. collision checks)",
        trajectory.duration(),
        trajectory.len(),
        config.sample_period * 1e3
    );
    println!(
        "peak |v|/v_max {v_ratio:.3}, peak |a|/a_max {a_ratio:.3}, min clearance {clearance:.3} m, samples in contact {invalid}"
    );
    let reached = chain.forward_kinematics(trajectory.positions.last().unwrap());
    let reach_error = (reached.translation.vector - pre_grasp.translation.vector).norm();

    // The same with limits on the jerk, for motors and gears that need them.
    let jerk: Vec<f64> = a_max.iter().map(|a| 10.0 * a).collect();
    scene.set_jerk_limits(&jerk)?;
    let t = Instant::now();
    let (smooth, _) = parameterize_collision_free(&scene, &path, &config)?;
    let smooth_ms = ms(t);
    let jerk_peak = jerk_ratio(&smooth, &jerk);
    println!(
        "with limited jerk: duration {:.3} s, peak |j|/j_max {jerk_peak:.3} ({smooth_ms:.2} ms)",
        smooth.duration()
    );
    let touching = smooth
        .positions
        .iter()
        .any(|q| scene.min_distance(q) <= 0.0);
    if jerk_peak > 1.0 + 1e-6 || touching {
        return Err("the smooth trajectory breaks a limit".into());
    }

    // Cartesian approach: straight down 10 cm; the gripper may touch the part.
    scene.allow_object_collision("gripper", "part")?;
    let grasp = Translation3::new(0.0, 0.0, -0.1) * pre_grasp;
    let t = Instant::now();
    let approach = compute_cartesian_path(
        &scene,
        trajectory.positions.last().unwrap(),
        &[grasp],
        &CartesianConfig::default(),
    )?;
    let cart_ms = ms(t);
    let end = chain.forward_kinematics(approach.states.last().unwrap());
    println!("\n== Cartesian approach ==");
    println!(
        "fraction {:.2}, {} states, final error {:.2} mm ({cart_ms:.1} ms)",
        approach.fraction,
        approach.states.len(),
        (end.translation.vector - grasp.translation.vector).norm() * 1e3
    );

    if invalid > 0 || clearance < scene.padding() / 2.0 {
        return Err("trajectory touches an obstacle".into());
    }
    if v_ratio > 1.0 + 1e-6 || a_ratio > 1.01 {
        return Err("trajectory violates joint limits".into());
    }
    if reach_error > 1e-4 {
        return Err(format!("pre-grasp missed by {reach_error:.2e} m").into());
    }
    if approach.fraction < 1.0 {
        return Err(format!("approach stopped: {:?}", approach.stopped_because).into());
    }
    Ok(())
}
