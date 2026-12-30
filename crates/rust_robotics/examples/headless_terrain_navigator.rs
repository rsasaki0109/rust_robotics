//! From one storey to another: the map is a cloud of points, the robot has a 3D
//! lidar, and its goal is straight above it. One ramp turns out to be shut.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_terrain_navigator --features "planning,control"
//! ```
//!
//! With `-- FILE` the drive is recorded there, for `replay_drive` or the playground.

#[path = "support/building.rs"]
mod building;

use std::fs::File;
use std::io::{BufWriter, Write};
use std::time::Instant;

use building::{drive, person, survey, Solid, EDGE, STOREY};
use rust_robotics::core::Point3D;
use rust_robotics::navigation::terrain::record::TerrainRecorder;
use rust_robotics::navigation::terrain::{TerrainConfig, TerrainGoal, TerrainNavigator};
use rust_robotics::navigation::NavigationStatus;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let points = survey(&building::building(), 480);
    let count = points.len();
    let begin = Instant::now();
    let navigator = TerrainNavigator::new(TerrainConfig::default(), points)?;
    let map = navigator.map();
    println!(
        "{count} points, {} cells of ground, {:.0} ms",
        map.surfaces().len(),
        begin.elapsed().as_secs_f64() * 1e3
    );

    let start = Point3D::new(2.0, 6.0, 0.0);
    let begin = Instant::now();
    let way = map.plan(start, Point3D::new(2.0, 6.0, STOREY))?;
    println!(
        "way of {} cells, {:.1} ms",
        way.len(),
        begin.elapsed().as_secs_f64() * 1e3
    );

    // Not on the map: a box in the hall, somebody walking, and one ramp shut.
    let near = way
        .iter()
        .any(|p| p.x > EDGE + 3.0 && p.z > 0.5 && p.y < 6.0);
    let ramp = building::RAMPS[usize::from(!near)];
    let (low, high) = (0.5, 2.0);
    let things = move |time: f64| {
        vec![
            Solid::block([10.5, 5.0, 0.0], [11.1, 5.8, 0.5]),
            Solid::block([EDGE + 6.0, ramp[0], low], [EDGE + 6.4, ramp[1], high]),
            person([19.5, 6.0 + 2.0 * (0.4 * time).sin(), 0.0]),
        ]
    };
    let mut navigator = match std::env::args_os().nth(1) {
        Some(path) => {
            let file: Box<dyn Write> = Box::new(BufWriter::new(File::create(path)?));
            TerrainRecorder::new(navigator, file)?
        }
        None => TerrainRecorder::off(navigator),
    };
    navigator.set_goal(TerrainGoal::position(2.0, 6.0, STOREY))?;
    let begin = Instant::now();
    let steps = drive(&mut navigator, start, things, 300.0)?;
    let spent = begin.elapsed().as_secs_f64();
    for (k, s) in steps.iter().enumerate() {
        if k % 100 == 0 || k + 1 == steps.len() {
            let p = s.position;
            println!(
                "{:6.1} s  ({:5.2}, {:5.2}, {:4.2})  {:.2} m/s  {:?}",
                s.time, p.x, p.y, p.z, s.speed, s.status
            );
        }
    }
    println!(
        "{} other way(s) taken, {:.1} ms for each step, the lidar included",
        navigator.detours(),
        1e3 * spent / steps.len() as f64
    );
    assert_eq!(navigator.status(), NavigationStatus::Reached);
    navigator.flush();
    if let Some(e) = navigator.error() {
        return Err(format!("the recording broke off: {e}").into());
    }
    Ok(())
}
