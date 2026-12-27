//! Seven plans that fail, each for another reason, two of them with a cup that must
//! not tilt. The planner's error is followed by what `explain` says, and by a plan
//! with its first suggestion.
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
use rust_robotics::manipulation::explain::{ExplainConfig, Goal};
use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::{
    PlanRecord, PlanningScene, RobotModel, Shape, ToolConstraint, WorldObject,
};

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
    // The tool holds a cup that must not tilt by more than 3 degrees.
    let cup = ExplainConfig {
        constraints: vec![ToolConstraint::keep_upright(
            &down(0.0, 0.0, 0.0),
            3f64.to_radians(),
        )],
        ..ExplainConfig::default()
    };
    let upright = [-0.7, 0.55, 1.35, 0.0, PI - 1.9, 0.0];
    let mut tilted = upright;
    tilted[4] += 0.2;
    let leaning = down(0.45, 0.25, 0.36) * UnitQuaternion::new(Vector3::x() * 0.4);
    let free = ExplainConfig::default();
    let cases = [
        (
            "a goal inside the table",
            HOME,
            down(0.45, 0.25, 0.17),
            &free,
        ),
        ("a goal too far away", HOME, down(1.4, 0.2, 0.5), &free),
        (
            "a goal in millimetres",
            HOME,
            down(450.0, 250.0, 300.0),
            &free,
        ),
        (
            "a tool that cannot turn that way",
            HOME,
            down(0.5, 0.0, 0.3),
            &free,
        ),
        (
            "a joint beyond its limit",
            bent,
            down(0.45, 0.25, 0.3),
            &free,
        ),
        (
            "a cup tilted at the start",
            tilted,
            down(0.45, 0.25, 0.36),
            &cup,
        ),
        ("a cup tilted at the goal", upright, leaning, &cup),
    ];
    for (name, start, goal, config) in cases {
        let record = PlanRecord::new(&scene, &start, Goal::Tool(&goal), config.clone());
        let error = record.plan().err().ok_or("this should fail")?;
        println!("== {name}\n{error}\n");
        let clock = Instant::now();
        let record = record.explained()?;
        let took = clock.elapsed().as_secs_f64() * 1e3;
        let why = record.why.as_ref().ok_or("it says why")?;
        println!("{why}\n");
        if let Some(folder) = std::env::args().nth(1) {
            let path = format!("{folder}/{}.rrarm", name.replace(' ', "_"));
            std::fs::create_dir_all(folder)?;
            record.write(std::fs::File::create(&path)?)?;
            println!("Written to {path}.\n");
        }

        let fixed = record.fixed(why, 0, 0)?;
        let (path, _) = fixed.plan()?;
        assert!(scene.is_path_valid(&path));
        assert!(path.iter().all(|q| fixed.broken_at(q).is_empty()));
        println!(
            "Explained in {took:.0} ms. With the first suggestion there is a path of {} waypoints.\n",
            path.len()
        );
    }
    Ok(())
}
