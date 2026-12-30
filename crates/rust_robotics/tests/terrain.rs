//! Drives in a building of two storeys with a 3D lidar.
#![cfg(all(feature = "planning", feature = "control"))]

#[path = "../examples/support/building.rs"]
mod building;

use std::sync::OnceLock;

use building::{building, drive, survey, Solid, Step, EDGE, RAMPS, STOREY};
use rust_robotics::core::Point3D;
use rust_robotics::navigation::terrain::{
    Limit, MapFault, NoWay, TerrainConfig, TerrainGoal, TerrainNavigator, TerrainState,
};
use rust_robotics::navigation::NavigationStatus;

static POINTS: OnceLock<Vec<Point3D>> = OnceLock::new();

fn navigator(robot_height: f64) -> TerrainNavigator {
    let mut config = TerrainConfig::default();
    config.ground.robot_height = robot_height;
    let points = POINTS.get_or_init(|| survey(&building(), 120));
    TerrainNavigator::new(config, points.iter().copied()).unwrap()
}

/// From one storey to the place straight above, with these ramps shut.
fn upstairs(shut: &[usize]) -> (TerrainNavigator, Vec<Step>) {
    let mut navigator = navigator(0.5);
    navigator
        .set_goal(TerrainGoal::position(6.5, 10.0, STOREY))
        .unwrap();
    let boards: Vec<Solid> = shut
        .iter()
        .map(|k| {
            let [y0, y1] = RAMPS[*k];
            Solid::block([EDGE + 11.5, y0, 0.0], [EDGE + 11.9, y1, 1.8])
        })
        .collect();
    let from = Point3D::new(22.8, 8.0, 0.0);
    let steps = drive(&mut navigator, from, |_| boards.clone(), 300.0).unwrap();
    (navigator, steps)
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without --release")]
fn takes_the_other_ramp_when_one_is_shut() {
    let (navigator, steps) = upstairs(&[1]);
    assert_eq!(navigator.status(), NavigationStatus::Reached);
    assert_eq!(navigator.detours(), 1);
    let last = steps[steps.len() - 1].position;
    assert!(
        last.distance(&Point3D::new(6.5, 10.0, STOREY)) < 0.3,
        "{last}"
    );
    let highest = |y: [f64; 2]| {
        let on = steps
            .iter()
            .filter(|s| s.position.x > EDGE && s.position.y > y[0] && s.position.y < y[1]);
        on.map(|s| s.position.z).fold(0.0, f64::max)
    };
    assert!(highest(RAMPS[0]) > 2.0 && highest(RAMPS[1]) > 0.1 && highest(RAMPS[1]) < 1.0);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without --release")]
fn gives_up_when_both_ramps_are_shut() {
    let (navigator, steps) = upstairs(&[0, 1]);
    assert_eq!(navigator.status(), NavigationStatus::Failed);
    assert!(steps[steps.len() - 1].position.z < 1.0);
    let why = navigator.explain();
    println!("{why}");
    match why.ground[..] {
        // In front of one of the boards.
        [NoWay::Taken { at }] => assert!((at.x - EDGE - 11.7).abs() < 1.0, "{at}"),
        ref other => panic!("{other:?}"),
    }
}

#[test]
fn only_a_low_robot_goes_below_a_pipe() {
    // The pipe is 0.8 m up and goes from y = 3 to 9.
    let (from, to) = (
        Point3D::new(10.5, 5.5, 0.0),
        TerrainGoal::position(13.5, 5.5, 0.0),
    );
    for (height, below) in [(0.6, true), (1.0, false)] {
        let mut navigator = navigator(height);
        navigator.set_goal(to).unwrap();
        let steps = drive(&mut navigator, from, |_| Vec::new(), 60.0).unwrap();
        assert_eq!(navigator.status(), NavigationStatus::Reached);
        let far = steps
            .iter()
            .map(|s| (s.position.y - 5.5).abs())
            .fold(0.0, f64::max);
        assert_eq!(far < 1.0, below, "{far}");
    }
}

#[test]
fn does_not_take_a_goal_without_ground() {
    let mut navigator = navigator(0.5);
    // Between the storeys, on the shelf's edge, and in a wall.
    for (x, y, z) in [(2.0, 6.0, 1.2), (15.05, 5.05, 1.6), (5.07, 2.0, 0.0)] {
        assert!(
            navigator.set_goal(TerrainGoal::position(x, y, z)).is_err(),
            "{x} {y} {z}"
        );
    }
    assert_eq!(navigator.status(), NavigationStatus::Idle);
}

/// The ramps have 10 degrees. Take the limit that it names, and it gets there.
#[test]
fn says_which_limit_keeps_it_down_and_that_one_is_enough() {
    let mut navigator = navigator(0.5);
    let mut ground = *navigator.map().config();
    ground.max_slope = 8f64.to_radians();
    navigator.set_ground(ground).unwrap();
    let goal = TerrainGoal::position(6.5, 2.0, STOREY);
    navigator.set_goal(goal).unwrap();
    let from = Point3D::new(EDGE + 11.0, 2.0, building::ground(EDGE + 11.0, 2.0, 1.0));
    drive(&mut navigator, from, |_| Vec::new(), 100.0).unwrap();
    assert_eq!(navigator.status(), NavigationStatus::Failed);
    let why = navigator.explain();
    println!("{why}");
    let [NoWay::Limits { short, config }] = &why.ground[..] else {
        panic!("{why:?}");
    };
    assert_eq!(short.len(), 1);
    assert_eq!(short[0].limit, Limit::Slope);
    assert!((short[0].found.to_degrees() - 10.0).abs() < 1.0, "{why}");
    assert!(short[0].enough.to_degrees() < 12.0, "{why}");
    navigator.set_ground(*config).unwrap();
    navigator.set_goal(goal).unwrap();
    drive(&mut navigator, from, |_| Vec::new(), 100.0).unwrap();
    assert_eq!(navigator.status(), NavigationStatus::Reached);
}

/// A floor that was mapped twice in one part, at two heights. Take what it says
/// about the map, and it sets off.
#[test]
fn says_that_the_map_is_rough_and_what_helps() {
    let cells = (0..160).flat_map(|i| (0..40).map(move |j| (i, j)));
    let points = cells.map(|(i, j)| {
        let (x, y) = (0.05 * f64::from(i) + 0.02, 0.05 * f64::from(j) + 0.02);
        let twice = (3.0..5.0).contains(&x) && ((x + y) / 0.1) as i64 % 2 == 0;
        Point3D::new(x, y, if twice { 0.09 } else { 0.0 })
    });
    let mut navigator = TerrainNavigator::new(TerrainConfig::default(), points).unwrap();
    let state = TerrainState {
        position: Point3D::new(1.0, 1.0, 0.0),
        yaw: 0.0,
        linear: 0.0,
        angular: 0.0,
        time: 0.0,
    };
    let goal = TerrainGoal::position(7.0, 1.0, 0.0);
    navigator.set_goal(goal).unwrap();
    navigator.update(&state);
    let why = navigator.explain();
    assert!(!why.ground.is_empty(), "{why}");
    let [fault @ MapFault::Rough { .. }, ..] = &why.map[..] else {
        panic!("{why:?}");
    };
    assert!(why.to_string().contains("or the map is rough"), "{why}");
    navigator.set_ground(*fault.config()).unwrap();
    navigator.set_goal(goal).unwrap();
    navigator.update(&state);
    assert!(!navigator.way().is_empty());
    assert!(navigator.explain().map.is_empty());
}
