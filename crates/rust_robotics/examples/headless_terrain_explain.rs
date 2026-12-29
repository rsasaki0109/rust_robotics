//! Why there is no way in a 3D map: four robots in the same building of two
//! storeys, each asked to go upstairs, and what each would need.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_terrain_explain --features "planning,control"
//! ```

#[path = "support/building.rs"]
#[allow(dead_code)]
mod building;

use std::time::Instant;

use building::{survey, Solid, EDGE, STOREY};
use rust_robotics::core::Point3D;
use rust_robotics::navigation::terrain::{
    NoWay, TerrainConfig, TerrainGoal, TerrainNavigator, TerrainState,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // The ramps have 10 degrees. Over both hangs a sign, 0.9 m up.
    let mut solids = building::building();
    let sign = building::ground(EDGE + 7.0, 2.0, 9.0) + 0.9;
    solids.push(Solid::block(
        [EDGE + 7.0, 0.0, sign],
        [EDGE + 7.1, 12.0, sign + 0.4],
    ));
    let points = survey(&solids, 240);
    let degrees = f64::to_radians;
    for (robot, max_slope, robot_height) in [
        ("a small robot with strong motors", degrees(15.0), 0.5),
        ("one with weak motors", degrees(7.0), 0.5),
        ("a tall one", degrees(15.0), 1.2),
        ("a tall one with weak motors", degrees(7.0), 1.2),
    ] {
        let mut config = TerrainConfig::default();
        config.ground.max_slope = max_slope;
        config.ground.robot_height = robot_height;
        let mut navigator = TerrainNavigator::new(config, points.iter().copied())?;
        let goal = TerrainGoal::position(2.0, 6.0, STOREY);
        navigator.set_goal(goal)?;
        let state = TerrainState {
            position: Point3D::new(2.0, 4.0, 0.0),
            yaw: 0.0,
            linear: 0.0,
            angular: 0.0,
            time: 0.0,
        };
        navigator.update(&state);
        let begin = Instant::now();
        let why = navigator.explain();
        println!("{robot}:");
        if why.ground.is_empty() {
            println!("  {} cells to the goal", navigator.way().len());
        }
        for no_way in &why.ground {
            println!("  {no_way}  [{:.1} s]", begin.elapsed().as_secs_f64());
            // What it says is true: with these limits it sets off.
            if let NoWay::Limits { config, .. } = no_way {
                navigator.set_ground(*config)?;
                navigator.set_goal(goal)?;
                navigator.update(&state);
                assert!(!navigator.way().is_empty());
            }
        }
        assert_eq!(why.ground.is_empty(), robot.contains("small"));
    }
    Ok(())
}
