//! An office of which one half is mapped, and that is driven through again after its
//! furniture was moved. `scripts/parity/go_on_bench.py` drives this; see
//! `scripts/parity/README.md`.
//!
//! ```bash
//! go_on_bench tour before|after ROOMS SEED LOG   # a log as for recorded_drive, and LOG.truth
//! go_on_bench score ROOMS SEED MAP.yaml [X Y YAW]  # against the office as it is afterwards
//! ```
//!
//! People walk in the corridors. All poses and maps are in the frame of the first start,
//! or in one that is at X Y YAW in that.

#[path = "support/floor.rs"]
mod floor;

use floor::{Base, Floor};
use rust_robotics::core::{Point2D, Pose2D, RoboticsResult};
use rust_robotics::navigation::{
    Goal, MapFile, NavigationStatus, Navigator, NavigatorConfig, OccupancyMap, RobotState, Scan,
};
use rust_robotics::slam::scan_to_map::relative_pose;
use std::fmt::Write;

const RANGE: f64 = 8.0;

type Done = Result<(), Box<dyn std::error::Error>>;

fn main() -> Done {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    match args[..] {
        ["tour", when, rooms, seed, log] => {
            tour(when == "after", rooms.parse()?, seed.parse()?, log)
        }
        ["score", rooms, seed, map] => score(rooms.parse()?, seed.parse()?, map, Pose2D::origin()),
        ["score", rooms, seed, map, x, y, yaw] => {
            let frame = Pose2D::new(x.parse()?, y.parse()?, yaw.parse()?);
            score(rooms.parse()?, seed.parse()?, map, frame)
        }
        _ => Err("see the comment at the top of go_on_bench.rs".into()),
    }
}

/// In front of each desk, and whether it is in the part that is mapped first.
fn places(floor: &Floor) -> Vec<(Point2D, bool)> {
    let half = 0.5 * floor.size[1];
    let place = |d: &Point2D| {
        let at = |dy: f64| Point2D::new(d.x, d.y + dy);
        let all = [at(0.9), at(-0.9)];
        let free = all.into_iter().find(|p| floor.is_free(*p, 0.35));
        free.map(|p| (p, d.y < half))
    };
    floor.desks.iter().filter_map(place).collect()
}

/// Where somebody is that walks to and fro in a corridor.
fn walker(floor: &Floor, k: usize, time: f64) -> Point2D {
    let [w, h] = floor.size;
    let (a, b) = match k {
        0 => ([1.0, 5.1], [w - 1.0, 5.1]),
        1 => ([w - 1.2, h - 5.6], [1.0, h - 5.6]),
        _ => ([w - 0.6, 5.0], [w - 0.6, h - 5.0]),
    };
    let long = (a[0] - b[0]).hypot(a[1] - b[1]);
    let t = (0.9 * time / long) % 2.0;
    let t = if t > 1.0 { 2.0 - t } else { t };
    Point2D::new(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
}

fn tour(after: bool, rooms: usize, seed: u64, log: &str) -> Done {
    let (floor, start) = Floor::office_later(seed, rooms, after.then_some(1));
    let mut goals: Vec<Point2D> = places(&floor)
        .into_iter()
        .filter(|(_, first)| after || *first)
        .map(|p| p.0)
        .collect();
    let mut from = start;
    if after {
        // It begins in a room that is on the map, with the odometry at zero.
        let p = goals.remove(1);
        from = Pose2D::new(p.x, p.y, 1.0);
    } else {
        goals.push(Point2D::new(start.x, start.y));
    }
    let mut base = Base::new(from, seed + 100 * u64::from(after));
    // Whoever drives it knows the building.
    let (cells, width, height) = floor.map();
    let map = OccupancyMap {
        width,
        height,
        resolution: 0.05,
        origin: Point2D::new(0.0, 0.0),
        cells: &cells,
    };
    let mut navigator = Navigator::new(NavigatorConfig::default(), &map)?;
    let (mut text, mut truth) = ("0.0 0.0 0.0\n".to_string(), String::new());
    let (mut steps, mut way, mut missed) = (0, 0.0, 0);
    for goal in &goals {
        navigator.set_goal(Goal {
            position: *goal,
            yaw: None,
        })?;
        for _ in 0..4000 {
            if steps % 4 == 0 {
                let others: Vec<_> = (0..3)
                    .map(|k| (walker(&floor, k, base.time), 0.2))
                    .collect();
                let ranges = base.ranges(&floor, &others, RANGE);
                let step = 1f64.to_radians();
                let o = base.odometry;
                write!(
                    text,
                    "{:.4} {:.5} {:.5} {:.6} {:.7} {step:.9} 0.020 8.000",
                    base.time + 100.0,
                    o.x,
                    o.y,
                    o.yaw,
                    -std::f64::consts::PI
                )?;
                for r in &ranges {
                    write!(text, " {r:.3}")?;
                }
                text += "\n";
                let t = relative_pose(start, base.truth);
                writeln!(truth, "{:.4} {:.4} {:.5}", t.x, t.y, t.yaw)?;
                let from = -std::f64::consts::PI;
                let limits = (0.02, RANGE);
                let scan = Scan::from_ranges(base.truth, base.time, from, step, &ranges, limits);
                navigator.observe_scan(&scan);
            }
            steps += 1;
            let update = navigator.update(&RobotState {
                pose: base.truth,
                ..base.state()
            });
            way += base.step(&update, 0.05);
            if update.status == NavigationStatus::Reached {
                break;
            }
            if update.status == NavigationStatus::Failed {
                missed += 1;
                break;
            }
        }
    }
    std::fs::write(log, text)?;
    std::fs::write(format!("{log}.truth"), truth)?;
    println!(
        "{{\"way\": {way:.1}, \"time\": {:.1}, \"missed\": {missed}}}",
        base.time
    );
    Ok(())
}

/// Shares: of the free ground that is free on the map, and that is taken by something that
/// is not there; of the fronts of walls and furniture that are drawn; and the same for the
/// furniture alone, where it was and where it is.
fn score(rooms: usize, seed: u64, map: &str, frame: Pose2D) -> Done {
    let (old, start) = Floor::office(seed, rooms);
    let (now, _) = Floor::office_later(seed, rooms, Some(1));
    let map: RoboticsResult<MapFile> = MapFile::read(map);
    let map = map?;
    let cell = |x: f64, y: f64| -> i8 {
        let at = Pose2D::new(x - start.x, y - start.y, 0.0);
        let at = relative_pose(frame, at);
        let i = (at.x - map.origin.x) / map.resolution;
        let j = (at.y - map.origin.y) / map.resolution;
        if i < 0.0 || j < 0.0 || i >= map.width as f64 || j >= map.height as f64 {
            return -1;
        }
        map.cells[j as usize * map.width + i as usize]
    };
    let near = |x: f64, y: f64| {
        let steps = || (-2..=2).map(|k| 0.05 * f64::from(k));
        steps().any(|dx| steps().any(|dy| cell(x + dx, y + dy) >= 65))
    };
    let (mut free, mut open, mut ghosts, mut walls, mut drawn) = (0, 0, 0, 0, 0);
    let (mut gone, mut still, mut new, mut there) = (0, 0, 0, 0);
    let count = |long: f64| (long / 0.05).round() as usize;
    for j in 1..count(now.size[1]) - 1 {
        for i in 1..count(now.size[0]) - 1 {
            let (x, y) = (0.05 * (i as f64 + 0.5), 0.05 * (j as f64 + 0.5));
            let at = Point2D::new(x, y);
            if now.is_free(at, 0.15) {
                free += 1;
                open += i32::from(cell(x, y) == 0);
                ghosts += i32::from(cell(x, y) >= 65);
                if old.is_wall(x, y) {
                    gone += 1;
                    still += i32::from(cell(x, y) != 0);
                }
            }
            if !now.is_wall(x, y) {
                continue;
            }
            // Only what can be seen from somewhere with room for the robot.
            let around = [(0.25, 0.0), (-0.25, 0.0), (0.0, 0.25), (0.0, -0.25)];
            let front = around.iter().any(|(dx, dy)| {
                !now.is_wall(x + 0.2 * dx, y + 0.2 * dy)
                    && now.is_free(Point2D::new(x + 1.2 * dx, y + 1.2 * dy), 0.2)
            });
            if front {
                walls += 1;
                drawn += i32::from(near(x, y));
                if old.is_free(at, 0.15) {
                    new += 1;
                    there += i32::from(near(x, y));
                }
            }
        }
    }
    let share = |a: i32, b: i32| f64::from(a) / f64::from(b.max(1));
    println!(
        "{{\"free\": {:.4}, \"ghosts\": {ghosts}, \"walls\": {:.4}, \"gone_still_there\": {:.4}, \"new_drawn\": {:.4}}}",
        share(open, free),
        share(drawn, walls),
        share(still, gone),
        share(there, new)
    );
    Ok(())
}
