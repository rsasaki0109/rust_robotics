//! Drives in a building of two storeys with a 3D lidar.
#![cfg(all(feature = "planning", feature = "control"))]

#[path = "../examples/support/building.rs"]
mod building;

use std::sync::OnceLock;

use building::{
    building, building_with_stairs, drive, survey, Solid, Step, Trip, EDGE, RAMP, RAMPS, STOREY,
};
use rust_robotics::core::Point3D;
use rust_robotics::navigation::record::Replay;
use rust_robotics::navigation::terrain::record::{is_terrain, TerrainRecorder, TerrainReplay};
use rust_robotics::navigation::terrain::{
    Limit, MapFault, NoWay, TerrainConfig, TerrainGoal, TerrainNavigator, TerrainState,
};
use rust_robotics::navigation::NavigationStatus;
use rust_robotics::planning::walker::LegsConfig;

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

/// It cannot see all of the wall at once, but does not forget what it saw.
#[test]
#[cfg_attr(debug_assertions, ignore = "slow without --release")]
fn gives_up_where_a_wall_shuts_the_whole_hall() {
    let wall = |y: [f64; 2]| Solid::block([9.5, y[0], 0.0], [9.7, y[1], 2.0]);
    for (walls, there) in [
        (vec![wall([0.0, 12.0])], false),
        (vec![wall([0.0, 9.8]), wall([10.9, 12.0])], true),
    ] {
        let mut navigator = navigator(0.5);
        navigator
            .set_goal(TerrainGoal::position(11.0, 6.0, 0.0))
            .unwrap();
        let from = Point3D::new(8.5, 6.0, 0.0);
        drive(&mut navigator, from, |_| walls.clone(), 500.0).unwrap();
        if there {
            assert_eq!(navigator.status(), NavigationStatus::Reached);
        } else {
            assert_eq!(navigator.status(), NavigationStatus::Failed);
            let why = navigator.explain().to_string();
            assert!(why.contains("not on the map shuts the way at (9."), "{why}");
        }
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

/// Everything from a file again: how many updates there are, and whether all were the same.
fn again(file: &[u8]) -> (TerrainReplay<&[u8]>, usize) {
    let mut replay = TerrainReplay::new(file).unwrap();
    let mut n = 0;
    while let Some(step) = replay.step().unwrap() {
        assert!(step.same, "{n}: {step:?}");
        n += 1;
    }
    (replay, n)
}

/// Over more than one sheet, with another way when the ramp is shut, and then nowhere.
#[test]
#[cfg_attr(debug_assertions, ignore = "slow without --release")]
fn a_recorded_drive_is_the_same_again() {
    let boards = |shut: &[usize]| -> Vec<Solid> {
        let board = |k: &usize| {
            let [y0, y1] = RAMPS[*k];
            Solid::block([EDGE + 11.5, y0, 0.0], [EDGE + 11.9, y1, 1.8])
        };
        shut.iter().map(board).collect()
    };
    let from = Point3D::new(22.8, 8.0, 0.0);
    let goal = TerrainGoal::position(6.5, 10.0, STOREY);
    let mut file = Vec::new();
    let mut live = TerrainRecorder::new(navigator(0.5), &mut file).unwrap();
    let mut plain = navigator(0.5);
    let mut ends = Vec::new();
    for shut in [&[1][..], &[0, 1]] {
        live.set_goal(goal).unwrap();
        plain.set_goal(goal).unwrap();
        let steps = drive(&mut live, from, |_| boards(shut), 300.0).unwrap();
        // Recording changes nothing.
        let same = drive(&mut plain, from, |_| boards(shut), 300.0).unwrap();
        assert_eq!(steps.len(), same.len());
        let place = |all: &[Step]| all[all.len() - 1].position;
        assert_eq!(place(&steps), place(&same));
        ends.push((steps.len(), live.status(), live.detours()));
    }
    assert_eq!(ends[0].1, NavigationStatus::Reached);
    assert_eq!(ends[0].2, 1);
    assert_eq!(ends[1].1, NavigationStatus::Failed);
    let (why, seen) = (live.explain(), live.obstacles());
    assert!(live.error().is_none() && !seen.is_empty());
    drop(live);

    let map = {
        let mut map = Vec::new();
        navigator(0.5).map().save(&mut map).unwrap();
        map.len()
    };
    let updates = ends[0].0 + ends[1].0;
    let each = (file.len() - map) as f64 / updates as f64;
    println!("{map} bytes for the map, {each:.0} for each of {updates} updates");
    assert!(each < 1000.0, "{each}");
    let (replay, n) = again(&file);
    assert_eq!(n, updates);
    assert_eq!(replay.navigator().explain(), why);
    assert_eq!(replay.navigator().obstacles(), seen);
}

#[test]
fn says_what_is_wrong_with_a_recording() {
    let mut file = Vec::new();
    let mut live = TerrainRecorder::new(navigator(0.5), &mut file).unwrap();
    live.set_goal(TerrainGoal::position(6.5, 10.0, 0.0))
        .unwrap();
    // Not when it is on its way.
    let mut busy = navigator(0.5);
    busy.set_goal(TerrainGoal::position(6.5, 10.0, 0.0))
        .unwrap();
    assert!(TerrainRecorder::new(busy, Vec::new()).is_err());
    let from = Point3D::new(4.0, 10.0, 0.0);
    drive(&mut live, from, |_| vec![], 1.0).unwrap();
    // Other limits, and then on.
    let mut ground = *live.map().config();
    ground.max_slope = 8f64.to_radians();
    live.set_ground(ground).unwrap();
    live.cancel();
    live.set_goal(TerrainGoal::position(6.5, 10.0, 0.0))
        .unwrap();
    let steps = drive(&mut live, from, |_| vec![], 1.0).unwrap().len();
    drop(live);

    assert!(is_terrain(&file));
    let (replay, n) = again(&file);
    assert_eq!(n, 2 * steps);
    assert_eq!(replay.navigator().map().config(), &ground);
    // Broken off, as when the power went.
    let (_, n) = again(&file[..file.len() - 40]);
    assert_eq!(n, 2 * steps - 1);
    // Broken in the parameters and in the map, and for the other replay.
    for at in [20, file.len() / 4] {
        let mut other = file.clone();
        other[at] ^= 1;
        assert!(TerrainReplay::new(&other[..]).is_err(), "{at}");
    }
    let error = Replay::new(&file[..]).unwrap_err().to_string();
    assert!(error.contains("TerrainReplay"), "{error}");
}

/// The disk is full: the robot drives on.
#[test]
fn drives_on_when_nothing_can_be_written() {
    struct Full(usize);
    impl std::io::Write for Full {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            if self.0 < bytes.len() {
                return Err(std::io::Error::other("full"));
            }
            self.0 -= bytes.len();
            Ok(bytes.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    assert!(TerrainRecorder::new(navigator(0.5), Full(1000)).is_err());
    let mut map = Vec::new();
    navigator(0.5).map().save(&mut map).unwrap();
    let mut live = TerrainRecorder::new(navigator(0.5), Full(map.len() + 3000)).unwrap();
    live.set_goal(TerrainGoal::position(6.5, 10.0, 0.0))
        .unwrap();
    let from = Point3D::new(4.0, 10.0, 0.0);
    let steps = drive(&mut live, from, |_| vec![], 5.0).unwrap();
    assert!(live.error().is_some());
    assert!(steps[steps.len() - 1].position.distance(&from) > 0.3);
}

/// The ramp is shut by a low sign. Of all legs, the trunk keeps clear and the feet find
/// ground, or `step` fails.
#[test]
#[cfg_attr(debug_assertions, ignore = "slow without --release")]
fn walks_up_the_stairs_where_wheels_give_up() {
    let known = building_with_stairs();
    let points = survey(&known, 720);
    let x = EDGE + 6.5;
    let low = STOREY * (1.0 - (x - EDGE) / RAMP) + 0.42;
    let [y0, y1] = RAMPS[0];
    let sign = Solid::block([x, y0, low], [x + 0.05, y1, low + 0.42]);
    let mut config = TerrainConfig::default();
    config.navigator.robot_radius = 0.3;
    config.ground.resolution = 0.05;
    let (from, to) = (
        Point3D::new(23.3, 2.7, 0.0),
        TerrainGoal::position(6.9, 6.6, STOREY),
    );

    let mut navigator = TerrainNavigator::new(config.clone(), points.iter().copied()).unwrap();
    navigator.set_goal(to).unwrap();
    let mut trip = Trip::from(from);
    while trip
        .step(&known, &mut navigator, |_| vec![sign.clone()])
        .unwrap()
        .is_some()
    {}
    assert_eq!(navigator.status(), NavigationStatus::Failed);
    for legs in [
        LegsConfig::quadruped(),
        LegsConfig::biped(),
        LegsConfig::hexapod(),
    ] {
        config.ground.max_step = 0.18;
        let mut navigator = TerrainNavigator::new(config.clone(), points.iter().copied()).unwrap();
        navigator.set_goal(to).unwrap();
        let mut trip = Trip::on_legs(from, legs, navigator.map()).unwrap();
        let mut on_stairs = 0;
        while let Some(s) = trip
            .step(&known, &mut navigator, |_| vec![sign.clone()])
            .unwrap()
        {
            let p = s.position;
            if p.y > RAMPS[1][0] && p.x > EDGE && p.z > 0.1 {
                on_stairs += 1;
                assert!(s.speed < 0.5, "{} m/s on the stairs", s.speed);
            }
        }
        assert_eq!(navigator.status(), NavigationStatus::Reached);
        assert!(on_stairs > 100);
    }
}
