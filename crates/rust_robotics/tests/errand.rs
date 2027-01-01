//! The errand of `headless_dog_errand`, checked again without the planner's own scenes.

#![cfg(all(feature = "planning", feature = "control", feature = "manipulation"))]

#[path = "../examples/support/building.rs"]
mod building;
#[path = "../examples/support/errand.rs"]
mod errand;

use errand::{Errand, Moment, Trouble, BAR, BENCH, DOOR, DT, HINGE, THING, WALL};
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
    assert!(said.contains("sees no box"), "{said}");
}

fn troubled(wait: f64, troubles: &[(f64, Trouble)]) -> Errand {
    let mut errand = Errand::new(errand::Settings {
        wait,
        troubles: troubles.to_vec(),
        ..errand::settings()
    })
    .unwrap();
    errand.run().unwrap();
    check(&errand);
    errand
}

/// How often it has done that.
fn times(errand: &Errand, what: &str) -> usize {
    let begins = |w: &[Moment]| w[0].what != what && w[1].what == what;
    errand.moments.windows(2).filter(|w| begins(w)).count()
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimization")]
fn looks_again_if_the_box_is_moved_under_its_eyes() {
    // As it reaches for the box, whenever that is.
    let mut calm = Errand::new(errand::Settings {
        wait: 12.0,
        ..errand::settings()
    })
    .unwrap();
    let reaches = loop {
        assert!(calm.go_on().unwrap());
        let first = calm.moments.iter().find(|m| m.what == "takes the box");
        if let Some(m) = first {
            break m.time;
        }
    };
    let errand = troubled(12.0, &[(reaches + 0.5, Trouble::Moves)]);
    assert_eq!(times(&errand, "sees that the box is gone"), 1);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimization")]
fn picks_up_what_it_drops() {
    // In the room with a lift that comes at once, and on the stairs.
    let room = troubled(1.0, &[(100.0, Trouble::Drops)]);
    assert_eq!(times(&room, "feels that the box is gone"), 1);
    let stairs = troubled(12.0, &[(125.0, Trouble::Drops)]);
    assert_eq!(times(&stairs, "feels that the box is gone"), 1);
    let least = stairs.moments.iter().filter(|m| m.holds);
    assert!(least.count() as f64 * DT > 40.0);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimization")]
fn takes_the_stairs_if_the_lift_does_not_come_and_frees_a_door() {
    let errand = troubled(12.0, &[(0.0, Trouble::NoLift), (0.0, Trouble::Sticks)]);
    assert_eq!(times(&errand, "gives up on the lift"), 1);
    assert_eq!(times(&errand, "takes the lift"), 0);
    assert_eq!(times(&errand, "frees the door"), 1);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimization")]
fn gives_up_at_last_and_says_why() {
    let mut errand = Errand::new(errand::Settings {
        troubles: vec![(0.0, Trouble::Sticks); 9],
        ..errand::settings()
    })
    .unwrap();
    let said = errand.run().unwrap_err().to_string();
    assert!(said.contains("the door is stuck"), "{said}");
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without optimization")]
fn is_disturbed_while_it_goes_on() {
    let mut errand = Errand::new(errand::settings()).unwrap();
    while errand.moments.len() as f64 * DT < 125.0 {
        assert!(errand.go_on().unwrap());
    }
    let before: Vec<Moment> = errand.moments[..(105.0 / DT) as usize].to_vec();
    errand.disturb(106.5, Trouble::Drops).unwrap();
    // What was before that stays, and it had worked ahead.
    assert!(errand.moments.len() as f64 * DT < 106.6 && errand.moments.len() >= before.len());
    let same = |(a, b): (&Moment, &Moment)| a.stance == b.stance && a.arm == b.arm;
    assert!(before.iter().zip(&errand.moments).all(same));
    errand.run().unwrap();
    check(&errand);
    let lost = errand
        .moments
        .windows(2)
        .find(|w| w[0].holds && !w[1].holds);
    let lost = lost.unwrap()[1].time;
    assert!((lost - 106.5).abs() < 0.11, "{lost}");
}

fn fetches(thing: (f64, f64), button: [f64; 2]) {
    let mut errand = placed(thing, button);
    errand.run().unwrap();
    check(&errand);

    // Up by lift, and down by the stairs once the lift would not be sooner.
    let rides = |k: usize| {
        let stages = errand.routes[k].stages.iter();
        stages.filter(|s| matches!(s, Stage::Ride { .. })).count()
    };
    assert_eq!((errand.routes.len(), rides(0), rides(1)), (2, 1, 0));
    let mut whats: Vec<_> = errand.moments.iter().map(|m| m.what).collect();
    whats.dedup();
    let anew = |what: &&str| what.contains("gone") || what.contains("frees");
    assert!(!whats.iter().any(anew), "{whats:?}");
}

/// It brought the box, and nothing on the way was as it cannot be.
fn check(errand: &Errand) {
    let moments = &errand.moments;
    let end = &moments[moments.len() - 1];
    let p = end.thing.translation.vector;
    // Upright or on its end.
    let lies = |high: f64| (p.z - BENCH.2[2] - 0.5 * high).abs() < 0.01;
    assert!(!end.holds && (lies(THING[2]) || lies(THING[1])), "{p}");
    assert!(p.x > BENCH.1[0] && p.x < BENCH.2[0] && p.y > BENCH.1[1] && p.y < BENCH.2[1]);
    assert!(end.door > 1.4);

    let model = RobotModel::from_urdf_str(DOG_WITH_ARM_URDF).unwrap();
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
            let all = touches(&model, m, m.holds);
            assert!(all.is_empty(), "{:.2} s, {}: {all:?}", m.time, m.what);
        }
    }
    // It falls faster than it is carried.
    assert!(most < 4.0 * DT, "the box went {most} m at once");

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
        assert!(off.norm() < 0.02, "{} s: {off}", m.time);
        count += 1;
    }
    assert!(count > 20 && WALL[0] < DOOR.1[0]);

    // Where it saw the box it was, about two pixels of the camera off at most.
    let mut count = 0;
    for w in moments.windows(3) {
        let still = !w[2].holds && w[0].thing == w[2].thing && w[1].what.contains("box");
        if still && w[0].found.is_empty() {
            for (pose, _) in w[1].found.iter() {
                let off = pose.translation.vector - w[1].thing.translation.vector;
                // On the floor it looks at that from further away.
                let most = if count == 0 { 0.015 } else { 0.03 };
                assert!(off.norm() < most, "{} s: {off}", w[1].time);
                count += 1;
            }
        }
    }
    assert!(count > 0);
    let held = moments.iter().find(|m| m.holds).unwrap();
    let tool = held.body() * chain.forward_kinematics(&held.arm);
    let off = tool.rotation.inverse() * (held.thing.translation.vector - tool.translation.vector);
    // Higher up than that, as the fingers are short, and as far off as it saw the box at most.
    assert!(off.xy().norm() < 0.025 && off.z < 0.06 + 0.015, "{off}");

    // The button is pushed by a finger.
    let pushed = moments.iter().any(|m| {
        let tool = m.body() * chain.forward_kinematics(&m.arm);
        let tip = tool * nalgebra::Point3::new(0.0, 0.0, 0.015);
        (0..3).all(|k| tip[k] > m.button.1[k] - 0.001 && tip[k] < m.button.2[k])
    });
    assert!(pushed);
}
