//! A building of two storeys with a ramp and stairs, and a sign that is not on the map
//! hangs too low over the ramp. A robot on wheels finds no way up. One on four legs takes
//! the stairs.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_stairs --features "planning,control"
//! ```

#[path = "support/building.rs"]
mod building;

use building::{building_with_stairs, survey, Solid, Trip, EDGE, RAMP, RAMPS, STOREY};
use rust_robotics::core::Point3D;
use rust_robotics::navigation::terrain::{TerrainConfig, TerrainGoal, TerrainNavigator};
use rust_robotics::navigation::NavigationStatus;
use rust_robotics::planning::walker::LegsConfig;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let known = building_with_stairs();
    let points = survey(&known, 720);
    let mut config = TerrainConfig::default();
    config.navigator.robot_radius = 0.3;
    config.ground.resolution = 0.05;
    let (from, to) = (Point3D::new(23.3, 2.7, 0.0), Point3D::new(6.9, 6.6, STOREY));

    // The sign leaves 0.42 m above the ramp.
    let x = EDGE + 6.5;
    let low = STOREY * (1.0 - (x - EDGE) / RAMP) + 0.42;
    let [y0, y1] = RAMPS[0];
    let sign = Solid::block([x, y0, low], [x + 0.05, y1, low + 0.42]);

    for (name, step) in [("wheels", 0.04), ("legs", 0.18)] {
        config.ground.max_step = step;
        let mut navigator = TerrainNavigator::new(config.clone(), points.iter().copied())?;
        navigator.set_goal(TerrainGoal::position(to.x, to.y, to.z))?;
        let mut trip = if name == "legs" {
            Trip::on_legs(from, LegsConfig::quadruped(), navigator.map())?
        } else {
            Trip::from(from)
        };
        println!("On {name}:");
        let mut k = 0;
        let mut last = None;
        while let Some(s) = trip.step(&known, &mut navigator, |_| vec![sign.clone()])? {
            if k % 100 == 0 {
                let p = s.position;
                println!(
                    "{:6.1} s  ({:5.2}, {:5.2}, {:4.2})  {:.2} m/s  {:?}",
                    s.time, p.x, p.y, p.z, s.speed, s.status
                );
            }
            k += 1;
            last = Some(s);
        }
        let time = last.map_or(0.0, |s| s.time);
        println!(
            "{:?} after {time:.0} s, {} other way(s) taken",
            navigator.status(),
            navigator.detours()
        );
        let good = if name == "legs" {
            NavigationStatus::Reached
        } else {
            NavigationStatus::Failed
        };
        if navigator.status() == NavigationStatus::Failed {
            println!("{}\n", navigator.explain());
        }
        assert_eq!(navigator.status(), good);
    }
    Ok(())
}
