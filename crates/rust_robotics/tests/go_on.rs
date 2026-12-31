//! Goes on with a map that was made earlier, and mends what has changed.
#![cfg(all(feature = "planning", feature = "control", feature = "slam"))]

#[path = "../examples/support/floor.rs"]
mod floor;

use floor::{Base, Block, Floor};
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::navigation::explore::{Explorer, ExplorerConfig, ExplorerStatus};
use rust_robotics::navigation::{MapFile, NavigationStatus, NavigationUpdate, OccupancyMap};

const RANGE: f64 = 8.0;

/// Two rooms with a door between them, and what stands in them.
fn rooms(things: &[Block]) -> Floor {
    let mut blocks = vec![[6.0, 0.0, 6.15, 2.0], [6.0, 3.0, 6.15, 6.0]];
    // So that no two places look the same.
    blocks.extend([[0.0, 4.6, 1.2, 6.0], [10.6, 0.0, 12.0, 0.9]]);
    blocks.extend(things);
    Floor::new([12.0, 6.0], blocks)
}

/// The part of its map up to `x`.
fn map_until(floor: &Floor, x: f64) -> MapFile {
    let (cells, width, height) = floor.map();
    let until = (x / 0.05).round() as usize;
    let cells = cells.iter().enumerate();
    MapFile {
        width,
        height,
        resolution: 0.05,
        // As if somebody else had made it, in coordinates of their own.
        origin: Point2D::new(-3.02, 1.01),
        cells: cells
            .map(|(k, c)| if k % width < until { *c } else { -1 })
            .collect(),
    }
}

/// Drive to these places in a straight line each, past people that walk to and fro.
fn drive(
    explorer: &mut Explorer,
    floor: &Floor,
    base: &mut Base,
    places: &[(f64, f64)],
    people: &[[Point2D; 2]],
) {
    let mut steps = 0;
    for (x, y) in places {
        loop {
            let t = base.truth;
            let (dx, dy) = (x - t.x, y - t.y);
            if dx.hypot(dy) < 0.2 {
                break;
            }
            let turn = dy.atan2(dx) - t.yaw;
            let turn = turn.sin().atan2(turn.cos());
            let others: Vec<(Point2D, f64)> = people
                .iter()
                .map(|[a, b]| {
                    let long = (a.x - b.x).hypot(a.y - b.y);
                    let s = (0.8 * base.time / long) % 2.0;
                    let s = if s > 1.0 { 2.0 - s } else { s };
                    let at = Point2D::new(a.x + s * (b.x - a.x), a.y + s * (b.y - a.y));
                    (at, 0.2)
                })
                .collect();
            if steps % 4 == 0 {
                explorer.observe_scan(&base.scan(floor, &others, RANGE));
            }
            steps += 1;
            explorer.look_on(&base.state());
            let told = NavigationUpdate {
                linear: if turn.abs() < 0.4 { 0.5 } else { 0.0 },
                angular: (2.0 * turn).clamp(-1.0, 1.0),
                status: NavigationStatus::Driving,
                planned: false,
            };
            base.step(&told, 0.05);
        }
    }
    for _ in 0..200 {
        explorer.look_on(&base.state());
    }
}

/// Free and occupied cells of a map in this part of the floor, as shares.
fn within(map: &MapFile, [x0, y0, x1, y1]: Block) -> (f64, f64) {
    let (mut free, mut full, mut all) = (0.0, 0.0, 0.0);
    let steps =
        |a: f64, b: f64| (0..((b - a) / 0.05) as usize).map(move |k| a + 0.025 + k as f64 * 0.05);
    for (x, y) in steps(x0, x1).flat_map(|x| steps(y0, y1).map(move |y| (x, y))) {
        let i = ((x - 3.02 - map.origin.x) / map.resolution) as usize;
        let j = ((y + 1.01 - map.origin.y) / map.resolution) as usize;
        all += 1.0;
        match map.cells[j * map.width + i] {
            0 => free += 1.0,
            100 => full += 1.0,
            _ => {}
        }
    }
    (free / all, full / all)
}

fn going_on(map: &MapFile) -> Explorer {
    let map: OccupancyMap = map.map();
    Explorer::going_on(ExplorerConfig::default(), &map).unwrap()
}

const SHELF: Block = [3.0, 0.15, 4.2, 0.75];
const TABLE: Block = [8.4, 3.6, 9.4, 4.4];
const ROUND: [(f64, f64); 10] = [
    (2.0, 2.5),
    (4.8, 1.2),
    (4.8, 2.5),
    (7.5, 2.5),
    (7.8, 1.5),
    (10.6, 2.0),
    (10.6, 5.2),
    (7.4, 5.2),
    (7.2, 2.5),
    (3.0, 2.5),
];

#[test]
fn adds_what_was_not_seen_and_mends_what_has_changed() {
    let before = map_until(&rooms(&[SHELF]), 6.1);
    // The shelf has been moved, and there is a second room.
    let moved = [2.2, 4.9, 3.4, 5.5];
    let floor = rooms(&[moved, TABLE]);
    let people = [[Point2D::new(3.4, 1.2), Point2D::new(3.4, 4.2)]];
    let mut explorer = going_on(&before);
    let mut base = Base::new(Pose2D::new(1.2, 1.2, 0.8), 4);
    assert!(!explorer.is_on_map() && explorer.pose().is_none());
    drive(&mut explorer, &floor, &mut base, &ROUND, &people);
    assert!(explorer.is_on_map());
    let (p, t) = (explorer.pose().unwrap(), base.truth);
    let off = (p.x - t.x + 3.02).hypot(p.y - t.y - 1.01);
    assert!(off < 0.05, "off by {off}");

    let map = explorer.map();
    assert_eq!(map.resolution, before.resolution);
    let (free, full) = within(&map, [3.05, 0.25, 4.15, 0.7]);
    assert!(
        free > 0.97 && full == 0.0,
        "the shelf is still there: {free} {full}"
    );
    let (_, front) = within(&map, [2.3, 4.85, 3.3, 5.0]);
    assert!(front > 0.3, "where it is now: {front}");
    let (free, full) = within(&map, [6.3, 1.0, 11.8, 3.4]);
    assert!(free > 0.99 && full == 0.0, "the other room: {free} {full}");
    let (_, near) = within(&map, [8.35, 3.55, 9.45, 3.7]);
    assert!(near > 0.3, "the table: {near}");
    // Nobody is on it, and the walls that stayed are where they were.
    let (free, full) = within(&map, [2.6, 1.0, 4.2, 4.4]);
    assert!(free > 0.99 && full < 0.002, "people: {free} {full}");
    let (_, wall) = within(&map, [0.0, 1.0, 0.15, 4.5]);
    assert!(wall > 0.99, "{wall}");
}

#[test]
#[cfg_attr(debug_assertions, ignore = "slow without --release")]
fn half_an_hour_costs_no_more_than_a_few_minutes() {
    let floor = rooms(&[TABLE]);
    let mut explorer = going_on(&map_until(&rooms(&[SHELF]), 6.1));
    let mut base = Base::new(Pose2D::new(1.2, 1.2, 0.8), 4);
    let mut most = 0;
    for _ in 0..22 {
        drive(&mut explorer, &floor, &mut base, &ROUND, &[]);
        most = most.max(explorer.trail().len());
    }
    // It has begun anew, without anybody noticing.
    assert!(explorer.trail().len() < most, "{most} poses are kept");
    let (p, t) = (explorer.pose().unwrap(), base.truth);
    let off = (p.x - t.x + 3.02).hypot(p.y - t.y - 1.01);
    assert!(off < 0.06, "off by {off}");
    let (free, full) = within(&explorer.map(), [6.3, 1.0, 11.8, 3.4]);
    assert!(free > 0.99 && full == 0.0, "{free} {full}");
    let (free, _) = within(&explorer.map(), [3.05, 0.25, 4.15, 0.7]);
    assert!(free > 0.97, "{free}");
}

#[test]
fn drives_to_what_is_not_on_the_map_yet() {
    let before = map_until(&rooms(&[SHELF]), 6.1);
    let floor = rooms(&[SHELF, TABLE]);
    let mut explorer = going_on(&before);
    let mut base = Base::new(Pose2D::new(4.8, 3.5, 0.0), 2);
    let start = base.truth;
    let mut steps = 0;
    while explorer.status() != ExplorerStatus::Finished {
        assert!(base.time < 200.0, "not done: {}", explorer.report());
        if steps % 4 == 0 {
            explorer.observe_scan(&base.scan(&floor, &[], RANGE));
        }
        steps += 1;
        let update = explorer.update(&base.state());
        base.step(&update, explorer.period());
        let at = Point2D::new(base.truth.x, base.truth.y);
        assert!(floor.is_free(at, 0.18), "touched something at {at:?}");
    }
    assert!(explorer.is_on_map());
    let (free, _) = within(&explorer.map(), [6.3, 1.0, 11.8, 3.4]);
    assert!(free > 0.98, "{free}");
    let t = base.truth;
    assert!((t.x - start.x).hypot(t.y - start.y) < 0.5, "it is at {t:?}");
}

#[test]
fn a_place_that_somebody_tells() {
    let floor = rooms(&[SHELF]);
    let before = map_until(&floor, 6.1);
    let mut explorer = going_on(&before);
    let mut base = Base::new(Pose2D::new(3.0, 2.5, 0.0), 1);
    // Before the first scan there is nothing to lay on the map.
    explorer.place(Pose2D::new(0.2, 3.3, 0.0), base.odometry);
    assert!(!explorer.is_on_map());
    explorer.observe_scan(&base.scan(&floor, &[], RANGE));
    explorer.look_on(&base.state());
    explorer.place(Pose2D::new(0.2, 3.3, 0.1), base.odometry);
    base.time += 0.1;
    for _ in 0..50 {
        explorer.look_on(&base.state());
    }
    let p = explorer.pose().expect("it was told");
    assert!((p.x + 0.02).hypot(p.y - 3.51) < 0.05, "{p:?}");
}

#[test]
fn of_a_map_of_somewhere_else_nothing_becomes() {
    let elsewhere = Floor::new([9.0, 4.0], vec![[3.0, 0.0, 3.4, 2.4], [6.0, 1.8, 6.2, 4.0]]);
    let before = map_until(&elsewhere, 9.0);
    let mut explorer = going_on(&before);
    let mut base = Base::new(Pose2D::new(1.2, 1.2, 0.8), 4);
    drive(
        &mut explorer,
        &rooms(&[SHELF, TABLE]),
        &mut base,
        &ROUND,
        &[],
    );
    assert!(!explorer.is_on_map() && explorer.pose().is_none());
    assert_eq!(count(&explorer.map()), count(&before));
    let empty = OccupancyMap {
        cells: &[],
        ..before.map()
    };
    assert!(Explorer::going_on(ExplorerConfig::default(), &empty).is_err());
}

/// Cells that are free, and that are occupied.
fn count(map: &MapFile) -> [usize; 2] {
    [0, 100].map(|v| map.cells.iter().filter(|c| **c == v).count())
}
