//! Remembers from day to day which way is usually shut, and where things are.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_spatial_memory \
//!     --features "planning,control"
//! ```
//!
//! Every day the robot drives from one room to the next and back. The door on the
//! shorter way is often blocked by a trolley that is not on the map, which it sees only
//! once it is there. It drives the same days with and without a memory. Then it is
//! asked for the cup.

#[path = "support/floor.rs"]
mod floor;

use floor::{Base, Dice, Floor};
use rust_robotics::core::{Point2D, Pose2D, RoboticsResult};
use rust_robotics::navigation::memory::{MemoryConfig, Sighting, SpatialMemory, View};
use rust_robotics::navigation::{Goal, NavigationStatus, Navigator, NavigatorConfig, OccupancyMap};

const DAY: f64 = 86_400.0;
/// Of the laser scanner \[m\].
const RANGE: f64 = 8.0;
const HOME: Point2D = Point2D { x: 12.0, y: 1.5 };
const LAB: Point2D = Point2D { x: 12.0, y: 8.5 };

fn main() -> RoboticsResult<()> {
    let arg = |k: usize, or: u64| {
        let given = std::env::args().nth(k).and_then(|a| a.parse().ok());
        given.unwrap_or(or)
    };
    let (days, seed) = (arg(1, 10), arg(2, 1));
    shut_doors(days, seed)?;
    lost_things(seed)
}

/// Two rooms with a door at each end. Screens hide whether they are open.
fn rooms(shut: bool) -> Floor {
    let mut blocks = vec![
        [0.0, 4.9, 0.6, 5.1],
        [1.6, 4.9, 24.4, 5.1],
        [25.4, 4.9, 26.0, 5.1],
        [2.2, 3.0, 2.4, 7.0],
        [23.6, 3.0, 23.8, 7.0],
    ];
    if shut {
        blocks.push([0.7, 4.7, 1.55, 5.3]);
    }
    Floor::new([26.0, 10.0], blocks)
}

fn shut_doors(days: u64, seed: u64) -> RoboticsResult<()> {
    let mut dice = Dice::new(seed);
    // Mostly shut during the first two thirds, never after that.
    let shut: Vec<bool> = (0..days)
        .map(|day| dice.even() < 0.8 && 3 * day < 2 * days)
        .collect();
    let all = |mut memory: Option<SpatialMemory>| -> RoboticsResult<Vec<(f64, f64, f64)>> {
        let mut results = Vec::new();
        for (day, shut) in shut.iter().enumerate() {
            let begin = day as f64 * DAY;
            let near = |p: Point2D| (p.x - 1.1).hypot(p.y - 5.0) < 0.6;
            let doubts = memory.as_ref().map_or(vec![], |m| m.doubts(begin));
            let chance = doubts.iter().filter(|d| near(d.at));
            let chance = chance.map(|d| d.chance).fold(0.0, f64::max);
            let (time, way) = drive(&rooms(*shut), memory.as_mut(), begin, seed + day as u64)?;
            results.push((time, way, chance));
        }
        Ok(results)
    };
    let memory = SpatialMemory::new(MemoryConfig::default())?;
    let (without, with) = std::thread::scope(|s| {
        let without = s.spawn(|| all(None));
        let with = all(Some(memory));
        (without.join(), with)
    });
    let (without, with) = (without.expect("no panic")?, with?);
    println!("day  short way   without memory      with memory   it thought it was shut");
    for (day, (a, b)) in without.iter().zip(&with).enumerate() {
        let door = if shut[day] { "shut" } else { "open" };
        println!(
            "{day:3}  {door:9}   {:4.0} s  {:3.0} m      {:4.0} s  {:3.0} m   {:3.0} %",
            a.0,
            a.1,
            b.0,
            b.1,
            100.0 * b.2
        );
    }
    let sum = |all: &[(f64, f64, f64)]| {
        let (time, way) = all.iter().fold((0.0, 0.0), |s, r| (s.0 + r.0, s.1 + r.1));
        format!("{time:4.0} s {way:4.0} m")
    };
    println!("all              {}      {}\n", sum(&without), sum(&with));
    Ok(())
}

/// To the lab and home again. How long it takes and how far it is.
fn drive(
    floor: &Floor,
    mut memory: Option<&mut SpatialMemory>,
    begin: f64,
    seed: u64,
) -> RoboticsResult<(f64, f64)> {
    let (cells, width, height) = rooms(false).map();
    let map = OccupancyMap {
        width,
        height,
        resolution: 0.05,
        origin: Point2D::new(0.0, 0.0),
        cells: &cells,
    };
    let mut navigator = Navigator::new(NavigatorConfig::default(), &map)?;
    let mut base = Base::new(Pose2D::new(HOME.x, HOME.y, 1.0), seed).localized();
    let (period, mut way) = (navigator.period(), 0.0);
    for goal in [LAB, HOME] {
        if let Some(memory) = &memory {
            navigator.set_doubts(memory.doubts(begin + base.time));
        }
        navigator.set_goal(Goal {
            position: goal,
            yaw: None,
        })?;
        let mut steps = 0;
        loop {
            if steps % 4 == 0 {
                let scan = base.scan(floor, &[], RANGE);
                navigator.observe_scan(&scan);
                if let Some(memory) = &mut memory {
                    memory.observe(&navigator, begin + base.time);
                }
            }
            steps += 1;
            let update = navigator.update(&base.state());
            way += base.step(&update, period);
            match update.status {
                NavigationStatus::Reached => break,
                NavigationStatus::Failed => {
                    println!("{}", navigator.explain());
                    break;
                }
                _ if base.time > 1200.0 => break,
                _ => {}
            }
        }
    }
    Ok((base.time, way))
}

/// Somebody carries the cup about, mostly between the same places.
fn lost_things(seed: u64) -> RoboticsResult<()> {
    let mut dice = Dice::new(seed);
    let places = [
        ("kitchen", Point2D::new(1.0, 1.0), 0.5),
        ("desk", Point2D::new(12.5, 1.0), 0.3),
        ("lab", Point2D::new(12.0, 8.5), 0.15),
        ("window", Point2D::new(6.0, 1.0), 0.05),
    ];
    // Where the cup is, and where it is seen on rounds from day to day.
    let mut pick = || {
        let mut left = dice.even();
        let mut there = places.iter().filter(|(_, _, share)| {
            left -= share;
            left < 0.0
        });
        there.next().map_or(places[0].1, |p| p.1)
    };
    let far = |a: Point2D, b: Point2D| (a.x - b.x).hypot(a.y - b.y);
    let mut memory = SpatialMemory::new(MemoryConfig::default())?;
    let look_from = |p: Point2D| View::new(Pose2D::new(p.x - 1.0, p.y, 0.0), 1.2, 2.0);
    let mut day = 0.0;
    for _ in 0..30 {
        let cup = pick();
        for (_, place, _) in &places {
            let seen: Vec<Sighting> = match far(cup, *place) < 0.1 {
                true => vec![Sighting::new("cup", cup)],
                false => vec![],
            };
            memory.look(&look_from(*place), &seen, day * DAY);
        }
        day += 1.0;
    }
    let name = |p: Point2D| {
        let place = places.iter().find(|(_, at, _)| far(*at, p) < 0.8);
        place.map_or("?", |p| p.0)
    };
    // Two days later.
    let now = (day + 1.0) * DAY;
    let (from, found) = (Point2D::new(7.0, 3.0), memory.find("cup", now));
    println!("Where is the cup, two days after it was last seen?");
    for p in &found {
        println!("  {:8} {:3.0} %", name(p.at), 100.0 * p.chance);
    }
    let order = memory.search(&found, from, far);
    let names: Vec<&str> = order.iter().map(|p| name(p.at)).collect();
    println!(
        "From the middle of the room it looks at: {}",
        names.join(", ")
    );

    // How far it goes until it has it, over many days.
    let mut nearest = found.clone();
    nearest.sort_by(|a, b| far(from, a.at).total_cmp(&far(from, b.at)));
    let mut sums = [0.0; 2];
    let times = 2000;
    for _ in 0..times {
        let cup = pick();
        for (sum, order) in sums.iter_mut().zip([&nearest, &order]) {
            let mut here = from;
            for p in order {
                *sum += far(here, p.at) / f64::from(times);
                here = p.at;
                if far(p.at, cup) < 0.8 {
                    break;
                }
            }
        }
    }
    println!(
        "On average it goes {:.1} m until it has it, and {:.1} m if it looks at the nearest first.",
        sums[1], sums[0]
    );
    Ok(())
}
