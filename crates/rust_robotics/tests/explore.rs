//! Starts without a map, and makes one that others can drive by.
#![cfg(all(feature = "planning", feature = "control", feature = "slam"))]

#[path = "../examples/support/floor.rs"]
mod floor;

use floor::{Base, Block, Floor};
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::navigation::explore::{Explorer, ExplorerConfig, ExplorerStatus, LeftOut};
use rust_robotics::navigation::{MapFile, NavigationStatus, NavigationUpdate, RobotState, Scan};

const START: Pose2D = Pose2D {
    x: 1.5,
    y: 1.5,
    yaw: 0.0,
};
/// A room with another behind a door of this width.
fn two_rooms(door: f64) -> Floor {
    let walls: Vec<Block> = vec![[4.0, 0.0, 4.15, 2.0], [4.0, 2.0 + door, 4.15, 5.0]];
    Floor::new([8.0, 5.0], walls)
}

/// Explore until it is done, with people that go to and fro between two points. Returns
/// the explorer and the robot, which must not have touched anything.
fn explore(
    floor: &Floor,
    start: Pose2D,
    config: ExplorerConfig,
    people: &[[Point2D; 2]],
    most: f64,
) -> (Explorer, Base) {
    let range = config.range;
    explore_seeing((range, 3), floor, start, config, people, most)
}

/// With a scanner that sees this far, whatever the parameters say, and this seed.
fn explore_seeing(
    (range, seed): (f64, u64),
    floor: &Floor,
    start: Pose2D,
    config: ExplorerConfig,
    people: &[[Point2D; 2]],
    most: f64,
) -> (Explorer, Base) {
    let mut explorer = Explorer::new(config).unwrap();
    let mut base = Base::new(start, seed);
    let period = explorer.period();
    let mut steps = 0;
    while explorer.status() != ExplorerStatus::Finished {
        assert!(base.time < most, "not done: {}", explorer.report());
        let others: Vec<(Point2D, f64)> = people
            .iter()
            .map(|[a, b]| {
                let long = (a.x - b.x).hypot(a.y - b.y);
                let t = (0.6 * base.time / long) % 2.0;
                let t = if t > 1.0 { 2.0 - t } else { t };
                let at = Point2D::new(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
                (at, 0.2)
            })
            .collect();
        if steps % 4 == 0 {
            explorer.observe_scan(&base.scan(floor, &others, range));
        }
        steps += 1;
        let update = explorer.update(&base.state());
        base.step(&update, period);
        let at = Point2D::new(base.truth.x, base.truth.y);
        assert!(floor.is_free(at, 0.18), "touched something at {at:?}");
    }
    (explorer, base)
}

/// Shares of the floor that the map has as free and as occupied, away from walls.
fn compare(map: &MapFile, floor: &Floor, start: Pose2D) -> (f64, f64) {
    let (mut all, mut free, mut wrong) = (0.0, 0.0, 0.0);
    let steps = |long: f64| (0..(long / 0.05) as usize).map(|k| (k as f64 + 0.5) * 0.05);
    for (x, y) in steps(floor.size[0]).flat_map(|x| steps(floor.size[1]).map(move |y| (x, y))) {
        if !floor.is_free(Point2D::new(x, y), 0.15) {
            continue;
        }
        all += 1.0;
        let at = |v: f64, start: f64, origin: f64| ((v - start - origin) / map.resolution) as usize;
        let (i, j) = (at(x, start.x, map.origin.x), at(y, start.y, map.origin.y));
        match map.cells.get(j * map.width + i).filter(|_| i < map.width) {
            Some(0) => free += 1.0,
            Some(100) => wrong += 1.0,
            _ => {}
        }
    }
    (free / all, wrong / all)
}

#[test]
fn sees_both_rooms_and_comes_back() {
    let floor = two_rooms(1.0);
    let (explorer, base) = explore(&floor, START, ExplorerConfig::default(), &[], 200.0);
    let report = explorer.report();
    assert_eq!(report.back, Some(true), "{report}");
    assert!(report.left_out.is_empty(), "{report}");
    let away = (base.truth.x - START.x).hypot(base.truth.y - START.y);
    assert!(away < 0.4, "{away}");
    let (seen, wrong) = compare(&explorer.map(), &floor, START);
    assert!(seen > 0.98 && wrong < 0.002, "{seen} {wrong}");

    // The same from the files.
    let folder = std::env::temp_dir().join(format!("rr-explore-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let path = folder.join("map.yaml");
    explorer.map().write(&path).unwrap();
    let read = MapFile::read(&path);
    std::fs::remove_dir_all(&folder).unwrap();
    assert_eq!(read.unwrap(), explorer.map());
}

#[test]
fn a_scanner_that_sees_less_far_than_expected() {
    let floor = two_rooms(1.0);
    let config = ExplorerConfig::default();
    let (explorer, _) = explore_seeing((3.5, 3), &floor, START, config, &[], 300.0);
    let map = explorer.map();
    let (seen, wrong) = compare(&map, &floor, START);
    assert!(seen > 0.97 && wrong < 0.002, "{seen} {wrong}");
    // Nothing is free behind the outer walls.
    let outside = |(k, _): &(usize, &i8)| {
        let at = |i: usize, origin: f64, start: f64| origin + start + (i as f64 + 0.5) * 0.05;
        let x = at(k % map.width, map.origin.x, START.x);
        let y = at(k / map.width, map.origin.y, START.y);
        !(-0.1..8.1).contains(&x) || !(-0.1..5.1).contains(&y)
    };
    let cells = map.cells.iter().enumerate();
    let free = cells.filter(|c| *c.1 == 0).filter(outside).count();
    assert_eq!(free, 0);
}

#[test]
fn comes_back_whatever_it_finds_on_the_way() {
    // With 4 and 38, of the first 40, the map showed something more to see once it was back.
    let drives: Vec<_> = [1, 2, 4, 5, 9, 12, 31, 38]
        .into_iter()
        .map(|seed| {
            std::thread::spawn(move || {
                let config = ExplorerConfig::default();
                let range = if seed % 2 == 0 { 3.5 } else { 6.0 };
                let seeing = (range, seed);
                let (explorer, base) =
                    explore_seeing(seeing, &two_rooms(1.0), START, config, &[], 300.0);
                let away = (base.truth.x - START.x).hypot(base.truth.y - START.y);
                (seed, explorer.report().back, away)
            })
        })
        .collect();
    let drives = drives.into_iter().map(|d| d.join().unwrap());
    let wrong: Vec<_> = drives
        .filter(|(_, back, away)| *back != Some(true) || *away > 0.4)
        .collect();
    assert!(wrong.is_empty(), "{wrong:?}");
}

#[test]
fn says_what_it_does_not_fit_through_to() {
    let floor = two_rooms(0.35);
    let (explorer, _) = explore(&floor, START, ExplorerConfig::default(), &[], 200.0);
    let report = explorer.report();
    let door = |at: Point2D| (at.x + START.x - 4.1).hypot(at.y + START.y - 2.2) < 3.0;
    let found =
        |o: &rust_robotics::navigation::explore::Opening| o.why == LeftOut::NoWay && door(o.at);
    assert!(report.left_out.iter().any(found), "{report}");
    assert!(report.to_string().contains("does not fit"), "{report}");
}

#[test]
fn stays_in_its_area() {
    let floor = two_rooms(1.0);
    let config = ExplorerConfig {
        area: Some([Point2D::new(-2.0, -2.0), Point2D::new(2.4, 4.0)]),
        ..Default::default()
    };
    let range = config.range;
    let mut explorer = Explorer::new(config).unwrap();
    let mut base = Base::new(START, 5);
    for step in 0..4000 {
        if explorer.status() == ExplorerStatus::Finished {
            break;
        }
        if step % 4 == 0 {
            explorer.observe_scan(&base.scan(&floor, &[], range));
        }
        let update = explorer.update(&base.state());
        base.step(&update, 0.05);
        assert!(base.truth.x < 4.2, "it is in the other room");
    }
    assert_eq!(explorer.status(), ExplorerStatus::Finished);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without --release")]
fn people_do_not_get_into_the_map() {
    let floor = two_rooms(1.0);
    let at = Point2D::new;
    let people = [[at(3.3, 0.6), at(3.3, 4.4)], [at(5.0, 4.0), at(7.4, 1.0)]];
    let (explorer, _) = explore(&floor, START, ExplorerConfig::default(), &people, 400.0);
    let (seen, wrong) = compare(&explorer.map(), &floor, START);
    assert!(seen > 0.95 && wrong < 0.01, "{seen} {wrong}");
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without --release")]
fn maps_an_office() {
    // Not in every office is there a place that it has to go back to.
    let (floor, start) = Floor::office(2, 1);
    let config = ExplorerConfig {
        revisit_after: 12.0,
        ..Default::default()
    };
    let (explorer, _) = explore(&floor, start, config, &[], 900.0);
    let report = explorer.report();
    assert_eq!(report.back, Some(true), "{report}");
    assert!(report.revisits > 0 && report.recognized > 0, "{report}");
    let (seen, wrong) = compare(&explorer.map(), &floor, start);
    assert!(seen > 0.95 && wrong < 0.01, "{seen} {wrong}");
}

#[test]
fn waits_for_a_scan_and_refuses_nonsense() {
    let mut explorer = Explorer::new(ExplorerConfig::default()).unwrap();
    let base = Base::new(START, 1);
    let update = explorer.update(&base.state());
    assert_eq!((update.linear, update.angular), (0.0, 0.0));
    assert_eq!(explorer.status(), ExplorerStatus::WaitingForSensors);
    assert_eq!(explorer.pose(), None);
    // Where the laser is may be told until the first scan.
    let ahead = Pose2D::new(0.2, 0.0, 1.0);
    assert!(explorer
        .set_sensor(Pose2D::new(f64::NAN, 0.0, 0.0))
        .is_err());
    explorer.set_sensor(ahead).unwrap();
    explorer.observe_scan(&Scan::from_ranges(
        ahead,
        0.0,
        0.0,
        0.1,
        &[1.0; 60],
        (0.1, 6.0),
    ));
    assert!(explorer.set_sensor(ahead).is_err());
    let bad = [
        ExplorerConfig {
            resolution: 0.0,
            ..Default::default()
        },
        ExplorerConfig {
            revisit_after: f64::NAN,
            ..Default::default()
        },
        ExplorerConfig {
            range: f64::INFINITY,
            ..Default::default()
        },
    ];
    for config in bad {
        assert!(Explorer::new(config).is_err());
    }
}

#[test]
fn makes_a_map_while_someone_else_drives() {
    let floor = two_rooms(1.0);
    let mut explorer = Explorer::new(ExplorerConfig::default()).unwrap();
    let mut base = Base::new(START, 5);
    assert!(!explorer.look_on(&base.state()), "there is no scan yet");
    let period = explorer.period();
    let ways = [(2.4, 2.5), (6.0, 2.5), (6.0, 1.0), (6.0, 4.0), (3.0, 2.5)];
    for (x, y) in ways {
        let mut steps = 0;
        while (x - base.truth.x).hypot(y - base.truth.y) > 0.1 {
            assert!(steps < 2000, "did not get to {x}, {y}");
            let ahead = (y - base.truth.y).atan2(x - base.truth.x) - base.truth.yaw;
            let ahead = ahead.sin().atan2(ahead.cos());
            let by_hand = NavigationUpdate {
                linear: if ahead.abs() < 0.3 { 0.3 } else { 0.0 },
                angular: (2.0 * ahead).clamp(-1.0, 1.0),
                status: NavigationStatus::Driving,
                planned: false,
            };
            if steps % 4 == 0 {
                explorer.observe_scan(&base.scan(&floor, &[], 8.0));
            }
            assert!(explorer.look_on(&base.state()));
            base.step(&by_hand, period);
            steps += 1;
        }
    }
    let broken = RobotState {
        time: f64::NAN,
        ..base.state()
    };
    assert!(!explorer.look_on(&broken));
    let (free, wrong) = compare(&explorer.map(), &floor, START);
    assert!(free > 0.95 && wrong < 0.01, "{free} {wrong}");
}
