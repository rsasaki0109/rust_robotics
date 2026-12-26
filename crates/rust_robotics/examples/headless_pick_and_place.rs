//! Pick a part up, carry it over a divider and put it down on its other side,
//! once as it comes and once kept upright, like a pick and place task of the
//! MoveIt Task Constructor.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_pick_and_place --features manipulation
//! ```

use std::time::Instant;

use nalgebra::{Isometry3, Vector3};
use rust_robotics::manipulation::pick_place::{box_grasps, PickPlace, PickPlaceConfig, StageKind};
use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::{PlanningScene, RobotModel, Shape, WorldObject};

const HAND: [&str; 2] = ["gripper", "link6"];

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let chain = RobotModel::from_urdf_str(ARM6_URDF)?.chain("base_link", "tool0")?;
    let mut scene = PlanningScene::new(chain);
    let boxed = |name: &str, half: [f64; 3], at: [f64; 3]| {
        let half_extents = Vector3::from(half);
        let pose = Isometry3::translation(at[0], at[1], at[2]);
        WorldObject::new(name, Shape::Box { half_extents }, pose)
    };
    let part = [0.02, 0.03, 0.05];
    scene.add_object(boxed("table", [0.2, 0.6, 0.1], [0.55, 0.0, 0.1]));
    scene.add_object(boxed("divider", [0.2, 0.02, 0.1], [0.55, 0.0, 0.3]));
    scene.add_object(boxed("part", part, [0.5, -0.3, 0.25]));
    scene.generate_collision_matrix(10_000, 0.95, 1);

    let home = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];
    let place = Isometry3::new(Vector3::new(0.5, 0.3, 0.25), Vector3::z() * 0.5);
    // The gripper opens 8 cm and reaches 2 cm over the part.
    let grasps = box_grasps(&Vector3::from(part), 0.08, 0.02);
    for keep_upright in [None, Some(0.1)] {
        let config = PickPlaceConfig {
            touch_links: HAND.map(String::from).to_vec(),
            keep_upright,
            ..Default::default()
        };
        let t = Instant::now();
        let plan = PickPlace::new(&scene, config)?.plan(&home, "part", &grasps, &[place])?;
        println!(
            "{}: planned in {:.1} ms, moves for {:.2} s, grasp {} of {}",
            keep_upright.map_or("any way", |_| "kept upright"),
            t.elapsed().as_secs_f64() * 1e3,
            plan.duration(),
            plan.grasp + 1,
            grasps.len()
        );

        // Play it back.
        let mut now = scene.clone();
        for stage in &plan.stages {
            let states = &stage.trajectory.positions;
            match stage.kind {
                StageKind::Approach => {
                    for link in HAND {
                        now.allow_object_collision(link, "part")?;
                    }
                }
                StageKind::Lift => {
                    println!("  close the gripper");
                    now.attach_object("part", "tool0", &states[0])?;
                }
                StageKind::Retreat => {
                    println!("  open the gripper");
                    now.detach_object("part", &states[0])?;
                }
                _ => {}
            }
            // The part leaves the table in one stage and meets it in the other.
            let at_table = matches!(stage.kind, StageKind::Lift | StageKind::Lower);
            let touching = states.iter().flat_map(|q| now.contacts(q));
            let touching = touching
                .filter(|c| !(at_table && c.first == "part" && c.second == "table"))
                .count();
            println!(
                "  {:<9} {:.2} s, {touching} contacts",
                format!("{:?}", stage.kind),
                stage.trajectory.duration()
            );
            if touching > 0 {
                return Err("something touched".into());
            }
        }
        let part = now.objects().iter().find(|o| o.name == "part");
        let part = part.ok_or("the part was not put down")?;
        let off = (part.pose.translation.vector - place.translation.vector).norm();
        println!("  the part is {:.2} mm from its place", 1e3 * off);
        if off > 1e-3 {
            return Err("the part is not in its place".into());
        }
    }
    Ok(())
}
