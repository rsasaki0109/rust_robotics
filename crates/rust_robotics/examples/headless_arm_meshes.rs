//! Arms and objects made of triangles: a bin given as an OBJ mesh stands on a
//! table, and the arm has to reach into it. Its convex hull, or a box around
//! it, would be closed at the top.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_arm_meshes --features manipulation
//! ```
//!
//! With the arguments `URDF PACKAGES BASE TIP`, it loads another arm along
//! with its meshes, and times collision checks and plans between random
//! states. For the Panda arm of MoveIt's resources:
//!
//! ```bash
//! S=/opt/ros/jazzy/share
//! cargo run --release -p rust_robotics --example headless_arm_meshes --features manipulation -- \
//!   $S/moveit_resources_panda_description/urdf/panda.urdf $S panda_link0 panda_hand
//! ```

use std::f64::consts::PI;
use std::fmt::Write;
use std::sync::Arc;
use std::time::Instant;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::SeedableRng;
use rust_robotics::manipulation::collision::{PlanningScene, Shape, WorldObject};
use rust_robotics::manipulation::ik::IkConfig;
use rust_robotics::manipulation::mesh::Mesh;
use rust_robotics::manipulation::planner::{RrtConnect, RrtConnectConfig};
use rust_robotics::manipulation::robot_model::RobotModel;
use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::time_parameterization::parameterize_collision_free;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

/// A bin without a lid: 0.36 x 0.36 m, 0.2 m high, with walls of 1 cm.
fn bin_obj() -> String {
    let mut obj = String::from("# bin\n");
    let (outer, inner, floor, top) = (0.18, 0.17, 0.01, 0.2);
    // Four corners each: outside below, outside above, inside above, inside below.
    for (half, z) in [(outer, 0.0), (outer, top), (inner, top), (inner, floor)] {
        for (x, y) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let _ = writeln!(obj, "v {} {} {z}", x * half, y * half);
        }
    }
    obj.push_str("f 4 3 2 1\nf 13 14 15 16\n");
    for ring in [1, 5, 9] {
        for k in 0..4 {
            let next = (k + 1) % 4;
            let (a, b) = (ring + k, ring + next);
            let _ = writeln!(obj, "f {a} {b} {} {}", b + 4, a + 4);
        }
    }
    obj
}

fn reach_into_bin() -> Result<()> {
    let chain = RobotModel::from_urdf_str(ARM6_URDF)?.chain("base_link", "tool0")?;
    let bin = Arc::new(Mesh::from_obj(&bin_obj())?);
    println!(
        "bin: {} triangles, convex: {}",
        bin.triangles().len(),
        bin.is_convex()
    );
    let scene_with = |bin: Shape, middle: f64| -> Result<PlanningScene> {
        let mut scene = PlanningScene::new(chain.clone());
        for (name, half, at) in [
            ("floor", [2.0, 2.0, 0.01], [0.0, 0.0, -0.01]),
            ("table", [0.25, 0.6, 0.1], [0.55, 0.0, 0.1]),
        ] {
            let half_extents = Vector3::from(half);
            let at = Isometry3::translation(at[0], at[1], at[2]);
            scene.add_object(WorldObject::new(name, Shape::Box { half_extents }, at));
        }
        let at = Isometry3::translation(0.5, 0.25, 0.205 + middle);
        scene.add_object(WorldObject::new("bin", bin, at));
        scene.allow_object_collision("base_link", "floor")?;
        scene.generate_collision_matrix(10_000, 0.95, 1);
        Ok(scene)
    };

    // 8 cm above the floor of the bin, 12 cm below its rim, tool down.
    let down = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), PI);
    let goal = Isometry3::from_parts(Translation3::new(0.5, 0.25, 0.295), down);
    let home = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];
    let plan = |scene: &PlanningScene| -> Result<_> {
        let planner = RrtConnect::new(scene, RrtConnectConfig::default())?;
        let (path, _) = planner.plan_to_pose(&home, &goal, &IkConfig::default(), 8)?;
        Ok(parameterize_collision_free(scene, &path, &Default::default())?.0)
    };

    let scene = scene_with(Shape::Mesh(bin), 0.0)?;
    let t = Instant::now();
    let trajectory = plan(&scene)?;
    let took = ms(t);
    let states = &trajectory.positions;
    let clearance = states.iter().map(|q| scene.min_distance(q));
    let clearance = clearance.fold(f64::INFINITY, f64::min);
    println!(
        "into the bin: {:.2} s of motion planned in {took:.1} ms, {:.1} mm from the nearest obstacle",
        trajectory.duration(),
        clearance * 1e3
    );
    if !scene.is_path_valid(states) || clearance <= 0.0 {
        return Err("the arm touches something".into());
    }

    let around = Shape::Box {
        half_extents: Vector3::new(0.18, 0.18, 0.1),
    };
    match plan(&scene_with(around, 0.1)?) {
        Ok(_) => Err("found a way into a solid box".into()),
        Err(e) => {
            println!("with a box around the bin instead: {e}");
            Ok(())
        }
    }
}

fn try_arm(urdf: &str, packages: &str, base: &str, tip: &str) -> Result<()> {
    let t = Instant::now();
    let model = RobotModel::from_urdf_file(urdf, &[packages])?;
    let chain = model.chain(base, tip)?;
    println!(
        "{}: {} joints, read in {:.1} ms",
        model.name,
        chain.dof(),
        ms(t)
    );
    let mut scene = PlanningScene::new(chain.clone());
    let t = Instant::now();
    scene.generate_collision_matrix(10_000, 0.95, 1);
    println!(
        "{} link pairs need no check ({:.0} ms)",
        scene.disabled_pairs().len(),
        ms(t)
    );

    let mut rng = StdRng::seed_from_u64(1);
    let states: Vec<_> = (0..5000).map(|_| chain.random_state(&mut rng)).collect();
    let t = Instant::now();
    let valid: Vec<_> = states.iter().filter(|q| scene.is_state_valid(q)).collect();
    println!(
        "{} of {} random states are free, {:.1} us each",
        valid.len(),
        states.len(),
        ms(t) / states.len() as f64 * 1e3
    );
    let planner = RrtConnect::new(&scene, RrtConnectConfig::default())?;
    let mut times = Vec::new();
    let mut solved = 0;
    for pair in valid.chunks_exact(2).take(20) {
        let goal = chain.forward_kinematics(pair[1]);
        let t = Instant::now();
        let plan = planner.plan_to_pose(pair[0], &goal, &IkConfig::default(), 4);
        times.push(ms(t));
        solved += usize::from(plan.is_ok());
    }
    times.sort_by(f64::total_cmp);
    println!(
        "{solved} of {} plans between them found, median {:.2} ms, longest {:.0} ms",
        times.len(),
        times.get(times.len() / 2).unwrap_or(&f64::NAN),
        times.last().unwrap_or(&f64::NAN)
    );
    Ok(())
}

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match &args[..] {
        [] => reach_into_bin(),
        [urdf, packages, base, tip] => try_arm(urdf, packages, base, tip),
        _ => Err("usage: headless_arm_meshes [URDF PACKAGES BASE TIP]".into()),
    }
}
