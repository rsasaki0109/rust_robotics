//! Finds where a robot is on a map, and follows it, whoever drives.
#![cfg(all(feature = "planning", feature = "control"))]

#[path = "../examples/support/floor.rs"]
mod floor;

use floor::{Base, Block, Floor};
use rust_robotics::core::{normalize_angle, Point2D, Pose2D};
use rust_robotics::navigation::locate::{Locator, LocatorStatus};
use rust_robotics::navigation::{NavigationStatus, NavigationUpdate, OccupancyMap, Scan};

const RANGE: f64 = 6.0;

/// Two rooms alike, but for a cupboard in the second, behind doors on one corridor.
fn alike(cupboard: bool) -> Floor {
    let mut walls: Vec<Block> = vec![
        [0.0, 2.0, 1.5, 2.15],
        [2.5, 2.0, 5.5, 2.15],
        [6.5, 2.0, 8.0, 2.15],
        [3.93, 2.0, 4.07, 6.0],
        [2.0, 5.0, 2.6, 5.4],
        [6.0, 5.0, 6.6, 5.4],
    ];
    if cupboard {
        walls.push([7.4, 0.0, 8.0, 0.7]);
    }
    Floor::new([8.0, 6.0], walls)
}

fn locator(floor: &Floor) -> Locator {
    let (cells, width, height) = floor.map();
    Locator::new(&OccupancyMap {
        width,
        height,
        resolution: 0.05,
        origin: Point2D::new(0.0, 0.0),
        cells: &cells,
    })
    .unwrap()
}

/// Drives to these places in turn while it listens, and tells after each scan how far
/// off it is, if it knows.
fn drive(
    floor: &Floor,
    base: &mut Base,
    locator: &mut Locator,
    ways: &[(f64, f64)],
    others: &[(Point2D, f64)],
    mut each: impl FnMut(&Locator, Option<f64>),
) {
    for (x, y) in ways {
        let mut steps = 0;
        while (x - base.truth.x).hypot(y - base.truth.y) > 0.1 {
            assert!(steps < 2000, "did not get to {x}, {y}");
            let way = (y - base.truth.y).atan2(x - base.truth.x);
            let ahead = normalize_angle(way - base.truth.yaw);
            let told = NavigationUpdate {
                linear: if ahead.abs() < 0.3 { 0.3 } else { 0.0 },
                angular: (2.0 * ahead).clamp(-1.0, 1.0),
                status: NavigationStatus::Driving,
                planned: false,
            };
            if steps % 4 == 0 {
                locator.observe(&base.scan(floor, others, RANGE), base.odometry);
                let off = locator.pose(base.odometry);
                let off = off.map(|p| (p.x - base.truth.x).hypot(p.y - base.truth.y));
                each(locator, off);
            }
            base.step(&told, 0.05);
            steps += 1;
        }
    }
}

#[test]
fn finds_itself_where_nothing_looks_alike() {
    let floor = alike(true);
    let mut locator = locator(&floor);
    let mut base = Base::new(Pose2D::new(7.0, 1.2, 2.0), 3);
    assert_eq!(locator.status(), LocatorStatus::Searching { places: 0 });
    let mut found = 0;
    let ways = [(4.5, 1.0), (2.0, 1.0), (2.0, 3.5)];
    drive(&floor, &mut base, &mut locator, &ways, &[], |l, off| {
        if let Some(off) = off {
            assert!(off < 0.12, "off by {off}");
            assert_eq!(l.status(), LocatorStatus::Found);
            found += 1;
        }
    });
    assert!(found > 50, "{found}");
}

#[test]
fn does_not_guess_between_rooms_that_look_alike() {
    let floor = alike(true);
    let mut locator = locator(&floor);
    // In the first of the two rooms, and out into the corridor.
    let mut base = Base::new(Pose2D::new(1.2, 3.2, 1.0), 4);
    let inside = [(1.0, 4.2), (2.8, 4.0), (2.8, 3.0)];
    drive(&floor, &mut base, &mut locator, &inside, &[], |l, off| {
        assert_eq!(off, None, "it cannot know: {}", l.status());
    });
    let LocatorStatus::Searching { places } = locator.status() else {
        panic!("{}", locator.status());
    };
    assert_eq!(places, 2);
    let near = |p: &Pose2D| (p.x - base.truth.x).hypot(p.y - base.truth.y) < 0.2;
    assert!(locator.places(base.odometry).iter().any(near));
    let out = [(2.0, 2.8), (2.0, 1.0), (5.5, 1.0)];
    drive(&floor, &mut base, &mut locator, &out, &[], |_, off| {
        assert!(off.unwrap_or(0.0) < 0.12, "{off:?}");
    });
    assert_eq!(locator.status(), LocatorStatus::Found);
}

#[test]
fn notices_that_it_was_carried_away() {
    let floor = alike(true);
    let mut locator = locator(&floor);
    let mut base = Base::new(Pose2D::new(7.0, 1.2, 2.0), 5);
    // Told by hand, so not quite right.
    locator.place(Pose2D::new(7.2, 1.0, 2.15), base.odometry);
    let ways = [(6.0, 1.0)];
    drive(&floor, &mut base, &mut locator, &ways, &[], |_, off| {
        assert!(off.unwrap() < 0.12, "{off:?}");
    });
    base.truth = Pose2D::new(2.0, 3.4, 0.5);
    let mut unsure = false;
    let ways = [(2.0, 1.0), (5.0, 1.0), (6.0, 1.0), (4.0, 1.0)];
    drive(&floor, &mut base, &mut locator, &ways, &[], |l, _| {
        unsure |= l.status() == LocatorStatus::Unsure;
    });
    assert!(unsure);
    assert_eq!(locator.status(), LocatorStatus::Found);
    let p = locator.pose(base.odometry).unwrap();
    let off = (p.x - base.truth.x).hypot(p.y - base.truth.y);
    assert!(off < 0.12, "{off}");
}

/// Half a turn round, the room on the left looks a little like the one that the robot is in:
/// about half of the scans fit there too.
#[test]
fn notices_it_also_where_some_scans_fit() {
    let floor = Floor::new(
        [8.0, 5.0],
        vec![
            [3.9, 0.0, 4.05, 0.75],
            [3.9, 1.8, 4.05, 5.0],
            [4.05, 2.45, 6.25, 2.6],
            [7.25, 2.45, 8.0, 2.6],
            [1.0, 3.0, 1.75, 3.75],
        ],
    );
    for seed in 0..24 {
        let mut locator = locator(&floor);
        let turn = 0.02 * (seed % 12) as f64;
        let mut base = Base::new(Pose2D::new(3.0, 1.3, 3.0 + turn), seed);
        locator.place(base.truth, base.odometry);
        drive(
            &floor,
            &mut base,
            &mut locator,
            &[(2.6, 1.3)],
            &[],
            |_, _| {},
        );
        base.truth = Pose2D::new(6.6, 3.6, 0.3);
        let ways = [(6.75, 3.3), (6.75, 1.3), (5.0, 1.3), (6.5, 1.3), (5.0, 1.3)];
        let mut last = None;
        drive(&floor, &mut base, &mut locator, &ways, &[], |_, off| {
            last = off;
        });
        assert!(last.unwrap() < 0.12, "{seed}: off by {last:?}");
        assert_eq!(locator.status(), LocatorStatus::Found, "{seed}");
    }
}

#[test]
fn people_in_the_way_do_not_mislead_it() {
    let floor = alike(true);
    let mut locator = locator(&floor);
    let mut base = Base::new(Pose2D::new(7.0, 1.2, 2.0), 6);
    locator.place(base.truth, base.odometry);
    let people = [(3.0, 0.4), (4.4, 1.7), (1.0, 0.8)];
    let people = people.map(|(x, y)| (Point2D::new(x, y), 0.2));
    let ways = [(5.5, 1.0), (2.0, 1.0), (2.0, 3.0)];
    drive(&floor, &mut base, &mut locator, &ways, &people, |_, off| {
        assert!(off.unwrap() < 0.15, "{off:?}");
    });
}

#[test]
fn refuses_nonsense() {
    let map = OccupancyMap {
        width: 10,
        height: 10,
        resolution: 0.05,
        origin: Point2D::new(0.0, 0.0),
        cells: &[0; 99],
    };
    assert!(Locator::new(&map).is_err());
    let floor = alike(false);
    let mut locator = locator(&floor);
    let nan = Pose2D::new(f64::NAN, 0.0, 0.0);
    locator.place(nan, Pose2D::origin());
    let scan = Scan::from_ranges(nan, 0.0, 0.0, 0.1, &[1.0; 60], (0.1, 6.0));
    locator.observe(&scan, Pose2D::origin());
    let few = Scan::from_ranges(Pose2D::origin(), 0.0, 0.0, 0.1, &[1.0; 5], (0.1, 6.0));
    locator.observe(&few, Pose2D::origin());
    assert_eq!(locator.status(), LocatorStatus::Searching { places: 0 });
}
