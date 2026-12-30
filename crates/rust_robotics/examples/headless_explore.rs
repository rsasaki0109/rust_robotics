//! Drives through a building that there is no map of, makes one, and drives by it.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_explore \
//!     --features "planning,control,slam" -- [MAP.yaml] [ROOMS] [SEED]
//! ```
//!
//! The robot has a laser scanner that sees 8 m and wheels that slip. It decides itself
//! where to look next, and comes back when it has seen everything. The map is written
//! as two files that Nav2's `map_server` reads as well.

#[path = "support/floor.rs"]
mod floor;

use floor::{Base, Floor};
use rust_robotics::core::{Point2D, Pose2D, RoboticsResult};
use rust_robotics::navigation::explore::{Explorer, ExplorerConfig, ExplorerStatus};
use rust_robotics::navigation::{Goal, MapFile, NavigationStatus, Navigator, NavigatorConfig};

fn main() -> RoboticsResult<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let number = |k: usize, or: u64| args.get(k).and_then(|a| a.parse().ok()).unwrap_or(or);
    let (rooms, seed) = (number(1, 1).clamp(1, 8), number(2, 1));
    let (floor, start) = Floor::office(seed, rooms as usize);
    let config = ExplorerConfig::default();
    let range = config.range;
    let mut explorer = Explorer::new(config)?;
    let mut base = Base::new(start, seed);

    let (period, mut steps, mut told) = (explorer.period(), 0, ExplorerStatus::Finished);
    // How far off the map is where each scan was taken.
    let mut truth: Vec<Pose2D> = Vec::new();
    while explorer.status() != ExplorerStatus::Finished && base.time < 3600.0 {
        if steps % 4 == 0 {
            explorer.observe_scan(&base.scan(&floor, &[], range));
        }
        let update = explorer.update(&base.state());
        if explorer.trail().len() > truth.len() {
            truth.push(base.truth);
        }
        if explorer.status() != told || steps % 600 == 0 {
            told = explorer.status();
            let to = explorer.target();
            let to = to.map_or(String::new(), |p| format!(" to ({:.1}, {:.1})", p.x, p.y));
            println!("{:4.0} s  {told:?}{to}", base.time);
        }
        steps += 1;
        base.step(&update, period);
    }
    println!("{}", explorer.report());

    let off = explorer.trail().into_iter().zip(&truth).map(|(p, t)| {
        let (x, y) = (t.x - start.x, t.y - start.y);
        (p.x - x).hypot(p.y - y)
    });
    let off: Vec<f64> = off.collect();
    let most = off.iter().copied().fold(0.0, f64::max);
    let wheels =
        (base.odometry.x + start.x - base.truth.x).hypot(base.odometry.y + start.y - base.truth.y);
    println!(
        "The map is off by {:.2} m on average and {most:.2} m at most. The wheels alone would be off by {wheels:.1} m by now.",
        off.iter().sum::<f64>() / off.len().max(1) as f64
    );

    // Now with the map, as any other day.
    let map = match args.first() {
        Some(path) => {
            explorer.map().write(path)?;
            println!("Written to {path}.");
            MapFile::read(path)?
        }
        None => explorer.map(),
    };
    let mut navigator = Navigator::new(NavigatorConfig::default(), &map.map())?;
    let mut base = Base::new(start, seed).localized();
    // The map begins where the robot was.
    let on_map = |p: Pose2D| Pose2D::new(p.x - start.x, p.y - start.y, p.yaw);
    let goal = floor.size[1] - 2.0 - start.y;
    let goal = Point2D::new(2.0 - start.x, goal);
    navigator.set_goal(Goal {
        position: goal,
        yaw: None,
    })?;
    for step in 0..6000 {
        if step % 4 == 0 {
            let mut scan = base.scan(&floor, &[], range);
            scan.sensor = on_map(scan.sensor);
            navigator.observe_scan(&scan);
        }
        let mut state = base.state();
        state.pose = on_map(state.pose);
        let update = navigator.update(&state);
        base.step(&update, period);
        if matches!(
            update.status,
            NavigationStatus::Reached | NavigationStatus::Failed
        ) {
            break;
        }
    }
    let at = on_map(base.truth);
    println!(
        "By the new map, to the room in the far corner: {:?} after {:.0} s, {:.2} m from the goal.",
        navigator.status(),
        base.time,
        (at.x - goal.x).hypot(at.y - goal.y)
    );
    Ok(())
}
