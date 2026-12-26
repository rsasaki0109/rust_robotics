//! Two parts on a table change places and are then stacked, on whichever of
//! two spots works, by a hand whose fingers open and close: one task of many
//! steps, like those of the MoveIt Task Constructor.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_arm_task --features manipulation
//! ```

use std::time::Instant;

use nalgebra::{Isometry3, Vector3};
use rust_robotics::manipulation::sample_robots::arm6_with_fingers;
use rust_robotics::manipulation::{
    box_grasps, pick, put, Action, Gripper, PlanningScene, RobotModel, Shape, Step, Target, Task,
    TaskConfig, WorldObject,
};

const HAND: [&str; 3] = ["gripper", "left_finger", "right_finger"];
const OPEN: [(&str, f64); 1] = [("finger", 0.045)];
const CLOSED: [(&str, f64); 1] = [("finger", 0.0)];

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let model = RobotModel::from_urdf_str(&arm6_with_fingers())?;
    let mut scene = PlanningScene::new(model.chain("base_link", "tool0")?);
    let at = |x: f64, y: f64, z: f64| Isometry3::translation(x, y, z);
    let part = Vector3::new(0.02, 0.03, 0.05);
    let mut add = |name: &str, half_extents, pose| {
        scene.add_object(WorldObject::new(name, Shape::Box { half_extents }, pose));
    };
    let (left, middle, right) = (
        at(0.5, 0.25, 0.25),
        at(0.5, 0.0, 0.25),
        at(0.5, -0.25, 0.25),
    );
    add("table", Vector3::new(0.2, 0.6, 0.1), at(0.55, 0.0, 0.1));
    add("a", part, right);
    add("b", part, left);
    scene.generate_collision_matrix(10_000, 0.95, 1);

    // The hand opens 9 cm and reaches 2 cm over a part.
    let grasps = box_grasps(&part, 0.08, 0.02);
    let (near, far) = ((0.02, 0.05), (0.03, 0.08));
    let take = |name: &str| pick(name, grasps.clone(), far, near);
    let give = |pose, on: Option<&str>| put(vec![pose], on, near, far);
    let home = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];

    let mut steps = vec![Step::Fingers(
        OPEN.map(|(name, at)| (name.to_string(), at)).to_vec(),
    )];
    for (name, to) in [("a", middle), ("b", right), ("a", left)] {
        steps.extend(take(name));
        steps.extend(give(to, None));
    }
    steps.extend(take("b"));
    // Out of reach, or on top of the other part.
    steps.push(Step::AnyOf(vec![
        give(at(1.5, 0.0, 0.25), None),
        give(at(0.0, 0.0, 0.1), Some("a")),
    ]));
    steps.push(Step::go(Target::Joints(vec![home.to_vec()])));
    let count = steps.len();

    let gripper = Gripper::new(&model, &HAND, &OPEN, &CLOSED)?;
    let task = Task::new(&scene, gripper, steps, TaskConfig::default())?;
    let t = Instant::now();
    let plan = task.plan(&home)?;
    println!(
        "{count} steps planned in {:.1} ms, takes {:.1} s",
        t.elapsed().as_secs_f64() * 1e3,
        plan.duration()
    );

    // Follow the parts.
    let mut now = scene.clone();
    let mut q = home.to_vec();
    for (step, action) in &plan.actions {
        let what = match action {
            Action::Free(way) | Action::Straight(way) => {
                q.clone_from(&way.positions[way.positions.len() - 1]);
                let free = matches!(action, Action::Free(_));
                if free { "move" } else { "move straight" }.to_string()
            }
            Action::Fingers { to, .. } => format!("fingers to {:.1} mm", 1e3 * to[0].1),
            Action::Attach(name) => {
                now.attach_object(name, "tool0", &q)?;
                format!("hold '{name}'")
            }
            Action::Detach(name) => {
                now.detach_object(name, &q)?;
                format!("let go of '{name}'")
            }
        };
        println!("  step {:>2}: {what}, {:.2} s", step + 1, action.duration());
    }
    for (name, goal) in [("a", left), ("b", left * at(0.0, 0.0, 0.1))] {
        let part = now.objects().iter().find(|o| o.name == name);
        let pose = part.ok_or("a part is missing")?.pose;
        let off = (pose.translation.vector - goal.translation.vector).norm();
        println!("'{name}' is {:.2} mm from its place", 1e3 * off);
        if off > 1e-3 {
            return Err("a part is not in its place".into());
        }
    }
    Ok(())
}
