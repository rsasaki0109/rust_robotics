//! Five plans that fail, each for another reason. The planner's error is
//! followed by what `explain` says, and by a plan with its first suggestion.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_arm_explain --features manipulation
//! ```
//!
//! With `-- FOLDER` it also writes them to files, to look at in the playground:
//! <https://rsasaki0109.github.io/rust_robotics/playground/?tab=plan>

use std::error::Error;
use std::f64::consts::PI;
use std::time::Instant;

use nalgebra::{Isometry3, UnitQuaternion, Vector3};
use rust_robotics::manipulation::explain::{explain, Fix, Goal};
use rust_robotics::manipulation::ik::IkConfig;
use rust_robotics::manipulation::planner::{RrtConnect, RrtConnectConfig};
use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::{PlanRecord, PlanningScene, RobotModel, Shape, WorldObject};

const HOME: [f64; 6] = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];

fn down(x: f64, y: f64, z: f64) -> Isometry3<f64> {
    let turn = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI);
    Isometry3::from_parts([x, y, z].into(), turn)
}

fn main() -> Result<(), Box<dyn Error>> {
    let model = RobotModel::from_urdf_str(ARM6_URDF)?;
    let mut scene = PlanningScene::new(model.chain("base_link", "tool0")?);
    let half_extents = Vector3::new(0.2, 0.6, 0.1);
    let at = Isometry3::translation(0.55, 0.0, 0.1);
    scene.add_object(WorldObject::new("table", Shape::Box { half_extents }, at));
    scene.generate_collision_matrix(10_000, 0.95, 1);

    let mut bent = HOME;
    bent[2] = 2.7;
    let cases = [
        ("a goal inside the table", HOME, down(0.45, 0.25, 0.17)),
        ("a goal too far away", HOME, down(1.4, 0.2, 0.5)),
        ("a goal in millimetres", HOME, down(450.0, 250.0, 300.0)),
        (
            "a tool that cannot turn that way",
            HOME,
            down(0.5, 0.0, 0.3),
        ),
        ("a joint beyond its limit", bent, down(0.45, 0.25, 0.3)),
    ];
    let planner = RrtConnect::new(&scene, RrtConnectConfig::default())?;
    for (name, start, goal) in cases {
        let plan = |start: &[f64], goal| planner.plan_to_pose(start, goal, &IkConfig::default(), 8);
        let error = plan(&start, &goal).err().ok_or("this should fail")?;
        println!("== {name}\n{error}\n");
        let clock = Instant::now();
        let why = explain(&scene, &start, Goal::Tool(&goal), &Default::default())?;
        let took = clock.elapsed().as_secs_f64() * 1e3;
        println!("{why}\n");
        if let Some(folder) = std::env::args().nth(1) {
            let path = format!("{folder}/{}.rrarm", name.replace(' ', "_"));
            let mut record = PlanRecord::new(&scene, &start, Goal::Tool(&goal), Default::default());
            record.why = Some(why.clone());
            std::fs::create_dir_all(folder)?;
            record.write(std::fs::File::create(&path)?)?;
            println!("Written to {path}.\n");
        }

        let (mut start, mut goal) = (start.to_vec(), goal);
        for problem in &why.problems {
            match problem.fixes.first() {
                Some(Fix::Start(q)) => start.clone_from(q),
                Some(Fix::GoalPose { pose, .. }) => goal = *pose,
                Some(Fix::Millimetres) => goal.translation.vector *= 1e-3,
                other => return Err(format!("not expected here: {other:?}").into()),
            }
        }
        let (path, _) = plan(&start, &goal)?;
        assert!(scene.is_path_valid(&path));
        println!(
            "Explained in {took:.0} ms. With the first suggestion there is a path of {} waypoints.\n",
            path.len()
        );
    }
    Ok(())
}
