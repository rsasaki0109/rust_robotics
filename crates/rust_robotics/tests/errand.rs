//! The errand of `headless_dog_errand`, checked again without the planner's own scenes.

#![cfg(all(feature = "planning", feature = "control", feature = "manipulation"))]

#[path = "../examples/support/building.rs"]
mod building;
#[path = "../examples/support/errand.rs"]
mod errand;

use errand::{Errand, Moment, BAR, BENCH, DOOR, DT, HINGE, THING, WALL};
use nalgebra::{Isometry3, UnitQuaternion, Vector3};
use rust_robotics::manipulation::sample_robots::DOG_WITH_ARM_URDF;
use rust_robotics::manipulation::{PlanningScene, RobotModel, Shape, WorldObject};
use rust_robotics::planning::storeys::Stage;

/// The shapes around as the robot sees them, from its body. Both are as they are, without
/// any distance to spare.
fn touches(model: &RobotModel, m: &Moment, holds: bool) -> Vec<String> {
    let chain = model.chain_with("body", "tool0", &[("finger", m.finger)]);
    let mut scene = PlanningScene::new(chain.unwrap());
    let to_body = m.body().inverse();
    let mut add = |name: &str, half_extents: Vector3<f64>, pose: Isometry3<f64>| {
        let shape = Shape::Box { half_extents };
        scene.add_object(WorldObject::new(name, shape, to_body * pose));
    };
    let middle = |low: [f64; 3], high: [f64; 3]| {
        let (low, high) = (Vector3::from(low), Vector3::from(high));
        (0.5 * (high - low), Isometry3::from(0.5 * (high + low)))
    };
    let stairs = 1..building::STEPS;
    for (name, low, high) in errand::walls() {
        // Feet are for those that they stand on.
        if !stairs.contains(&name.parse().unwrap_or(0)) && name != "floor" && name != "storey" {
            let (half, pose) = middle(low, high);
            add(name, half, pose);
        }
    }
    let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), m.door);
    let hinge = Isometry3::translation(HINGE[0], HINGE[1], 0.0);
    for (name, low, high) in [DOOR, BAR] {
        let (half, pose) = middle(low, high);
        let swing = Isometry3::from_parts(Default::default(), turn);
        add(name, half, hinge * swing * hinge.inverse() * pose);
    }
    if !holds {
        add("thing", 0.5 * Vector3::from(THING), m.thing);
    }
    scene.set_padding(0.0);
    scene.generate_collision_matrix(500, 0.95, 1);
    let mut all = scene.contacts(&m.arm);
    // What the hand is there to touch, and links that are joined.
    all.retain(|c| {
        let of = |names: &[&str]| {
            [&c.first, &c.second]
                .iter()
                .any(|n| names.contains(&n.as_str()))
        };
        !(of(&["hand", "left_finger", "right_finger"]) && of(&["bar", "thing", "button"]))
    });
    all.iter()
        .map(|c| format!("{} {}", c.first, c.second))
        .collect()
}

/// With the box and the button elsewhere: along the table and turned, along the wall and up.
fn placed(thing: (f64, f64), button: [f64; 2]) -> Errand {
    let settings = errand::Settings {
        thing,
        button,
        ..errand::settings()
    };
    Errand::new(settings).unwrap()
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimization")]
fn fetches_the_box_and_touches_nothing_else() {
    fetches((0.0, 0.0), [0.0, 0.0]);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimization")]
fn finds_the_box_at_one_end_of_the_table_and_the_button_low() {
    fetches((0.55, 1.2), [0.14, -0.2]);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimization")]
fn finds_the_box_at_the_other_end_and_the_button_high() {
    fetches((-0.6, -2.5), [-0.1, 0.2]);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimization")]
fn says_so_if_there_is_no_box() {
    let mut errand = placed((3.0, 0.0), [0.0, 0.0]);
    let said = errand.run().unwrap_err().to_string();
    assert!(said.contains("saw no box"), "{said}");
}

fn fetches(thing: (f64, f64), button: [f64; 2]) {
    let mut errand = placed(thing, button);
    errand.run().unwrap();

    // Up by lift, and down by the stairs once the lift would not be sooner.
    let rides = |k: usize| {
        let stages = errand.routes[k].stages.iter();
        stages.filter(|s| matches!(s, Stage::Ride { .. })).count()
    };
    assert_eq!((errand.routes.len(), rides(0), rides(1)), (2, 1, 0));

    let moments = &errand.moments;
    let end = &moments[moments.len() - 1];
    let p = end.thing.translation.vector;
    assert!((p.z - BENCH.2[2] - 0.5 * THING[2]).abs() < 0.01, "{p}");
    assert!(p.x > BENCH.1[0] && p.x < BENCH.2[0] && p.y > BENCH.1[1] && p.y < BENCH.2[1]);
    assert!(end.door > 1.4);

    let model = RobotModel::from_urdf_str(DOG_WITH_ARM_URDF).unwrap();
    let start = moments[0].thing;
    let mut most: f64 = 0.0;
    for (k, m) in moments.iter().enumerate() {
        if let Some(before) = k.checked_sub(1).map(|k| &moments[k]) {
            // Nothing jumps: neither the body, nor the arm, nor the door, nor the box.
            let (a, b) = (before.body(), m.body());
            let went = (a.translation.vector - b.translation.vector).norm();
            assert!(went < 1.0 * DT, "{} s: the body went {went} m", m.time);
            for (a, b) in before.arm.iter().zip(&m.arm) {
                assert!((a - b).abs() < 3.1 * DT, "{} s: the arm", m.time);
            }
            assert!(
                (before.door - m.door).abs() < 1.5 * DT,
                "{} s: the door",
                m.time
            );
            let moved = before.thing.translation.vector - m.thing.translation.vector;
            most = most.max(moved.norm());
        }
        if k % 2 == 0 {
            let holds = m.thing != start && m.thing != end.thing;
            let all = touches(&model, m, holds);
            assert!(all.is_empty(), "{:.2} s, {}: {all:?}", m.time, m.what);
        }
    }
    assert!(most < 2.5 * DT, "the box went {most} m at once");

    // While the door turns, the tool stays on its bar, as far as the camera told where that is.
    let chain = model.chain("body", "tool0").unwrap();
    let turning = moments.windows(2).filter(|w| w[0].door != w[1].door);
    let mut count = 0;
    for m in turning.map(|w| &w[1]) {
        let tool = m.body() * chain.forward_kinematics(&m.arm);
        let bar = 0.5 * (Vector3::from(BAR.1) + Vector3::from(BAR.2))
            - Vector3::new(HINGE[0], HINGE[1], 0.0);
        let bar = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), m.door) * bar;
        let off = tool.translation.vector - bar - Vector3::new(HINGE[0], HINGE[1], 0.0);
        assert!(off.norm() < 0.015, "{} s: {off}", m.time);
        count += 1;
    }
    assert!(count > 20 && WALL[0] < DOOR.1[0]);

    // The box was where it was seen, about two pixels of the camera off at most.
    let seen = moments
        .iter()
        .filter(|m| m.what.contains("box") && !m.found.is_empty());
    let mut count = 0;
    for m in seen.filter(|m| m.thing == start) {
        for (pose, _) in m.found.iter() {
            let off = pose.translation.vector - start.translation.vector;
            assert!(off.norm() < 0.015, "{} s: {off}", m.time);
            count += 1;
        }
    }
    assert!(count > 0);
    let held = moments.iter().find(|m| m.thing != start).unwrap();
    let tool = held.body() * chain.forward_kinematics(&held.arm);
    let off = tool.rotation.inverse() * (held.thing.translation.vector - tool.translation.vector);
    // Higher up than that, as the fingers are short.
    assert!(off.xy().norm() < 0.015 && off.z < 0.06, "{off}");

    // The button is pushed by a finger.
    let pushed = moments.iter().any(|m| {
        let tool = m.body() * chain.forward_kinematics(&m.arm);
        let tip = tool * nalgebra::Point3::new(0.0, 0.0, 0.015);
        (0..3).all(|k| tip[k] > m.button.1[k] - 0.001 && tip[k] < m.button.2[k])
    });
    assert!(pushed);
}
