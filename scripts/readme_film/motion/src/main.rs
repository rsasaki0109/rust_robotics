//! Works out the drive in the film at the top of README.md with this library: in a
//! warehouse of two storeys a robot is on its way up a ramp, a sign hangs too low
//! over it that is not on the map, and it goes round by the other ramp. Writes it as
//! JSON; `scene.py` draws the same warehouse.
//!
//! ```bash
//! cargo run --release --manifest-path scripts/readme_film/motion/Cargo.toml
//! ```

#[path = "../../../../crates/rust_robotics/examples/support/building.rs"]
#[allow(dead_code)]
mod building;

use building::{building, drive_in, ground, survey, Solid, EDGE, RAMP, RAMPS, STOREY};
use rust_robotics::core::Point3D;
use rust_robotics::navigation::terrain::{
    SurfaceConfig, TerrainConfig, TerrainGoal, TerrainNavigator,
};
use rust_robotics::navigation::NavigationStatus;

/// Where the sign hangs, and how high above the ramp \[m\]: as in `scene.py`.
const SIGN: (f64, f64) = (14.5, 0.42);
/// Of the circle around the robot \[m\].
const RADIUS: f64 = 0.3;
/// Middles of the pallets with goods, as in `scene.py`: 1.2 m x 0.8 m, and whether
/// they stand across.
const PALLETS: [([f64; 3], bool); 6] = [
    ([19.6, 7.4, 0.0], false),
    ([18.2, 7.5, 0.0], false),
    ([24.3, 6.4, 0.0], true),
    ([2.0, 2.2, STOREY], false),
    ([3.3, 10.4, STOREY], false),
    ([6.6, 5.0, STOREY], true),
];

fn warehouse() -> Vec<Solid> {
    let mut all = building();
    // Not the pipe and the shelf.
    all.drain(9..11);
    for x in [10.8, 14.2] {
        all.push(Solid::block([x - 0.05, 4.95, 0.0], [x + 2.85, 6.05, 4.3]));
    }
    for ([x, y, z], across) in PALLETS {
        let [w, d] = if across { [0.45, 0.65] } else { [0.65, 0.45] };
        all.push(Solid::block([x - w, y - d, z], [x + w, y + d, z + 0.75]));
    }
    // Posts of the railings.
    let mut post = |x: f64, y: f64, z: f64| {
        let r = 0.02;
        all.push(Solid::block([x - r, y - r, z], [x + r, y + r, z + 1.05]));
    };
    for [low, high] in RAMPS {
        for k in 0..11 {
            let x = EDGE + 1.18 * f64::from(k);
            for y in [low - 0.03, high + 0.03] {
                post(x, y, STOREY * (1.0 - (x - EDGE) / RAMP));
            }
        }
    }
    for y in [0.0, 1.0, 3.0, 4.2, 5.4, 6.6, 7.8, 9.0, 11.0, 12.0] {
        post(EDGE - 0.06, y, STOREY);
    }
    all
}

fn list(points: &[Point3D]) -> String {
    let each = points.iter();
    let each: Vec<String> = each
        .map(|p| format!("[{:.3},{:.3},{:.3}]", p.x, p.y, p.z))
        .collect();
    format!("[{}]", each.join(","))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let known = warehouse();
    let mut config = TerrainConfig {
        ground: SurfaceConfig {
            robot_height: 0.5,
            ..Default::default()
        },
        ..Default::default()
    };
    // A walking robot, 0.6 m long.
    config.navigator.robot_radius = RADIUS;
    config.ground.robot_radius = RADIUS;
    let needs = config.ground.robot_height;
    let mut navigator = TerrainNavigator::new(config, survey(&known, 360))?;
    let start = Point3D::new(23.3, 2.7, 0.0);
    navigator.set_goal(TerrainGoal::position(6.9, 6.6, STOREY))?;

    let (x, room) = SIGN;
    let low = STOREY * (1.0 - (x - EDGE) / RAMP) + room;
    let [near, far] = RAMPS[0];
    let sign = Solid::block([x, near - 0.05, low], [x + 0.05, far + 0.05, low + 0.42]);
    let (mut ways, mut detours) = (Vec::new(), 0);
    let mut lowest = f64::INFINITY;
    let mut step = 0usize;
    let steps = drive_in(
        &known,
        &mut navigator,
        start,
        |_| vec![sign.clone()],
        300.0,
        |navigator, seen| {
            if step == 0 || navigator.detours() != detours {
                detours = navigator.detours();
                ways.push((step, navigator.way()));
            }
            step += 1;
            // What the lidar saw above the ramp near the sign.
            for p in seen {
                let above = p.z - ground(p.x, p.y, p.z);
                let on_ramp = p.y > near + 0.1 && p.y < far - 0.1;
                if on_ramp && (p.x - x).abs() < 0.3 && above > 0.2 {
                    lowest = lowest.min(above);
                }
            }
        },
    )?;
    eprintln!(
        "{:?} after {:.0} s, ways {:?}, room {lowest:.3} m",
        navigator.status(),
        steps[steps.len() - 1].time,
        ways.iter().map(|w| (w.0, w.1.len())).collect::<Vec<_>>()
    );
    assert_eq!(navigator.status(), NavigationStatus::Reached);
    assert_eq!(ways.len(), 2, "it was to turn back once");

    let each = steps.iter().map(|s| {
        let p = s.position;
        format!(
            "[{:.3},{:.4},{:.4},{:.4},{:.4},{:.3}]",
            s.time, p.x, p.y, p.z, s.yaw, s.speed
        )
    });
    let each: Vec<String> = each.collect();
    let ways = ways.iter();
    let ways: Vec<String> = ways
        .map(|(at, way)| format!("{{\"step\":{at},\"points\":{}}}", list(way)))
        .collect();
    println!(
        "{{\"steps\":[{}],\n\"ways\":[{}],\n\"room\":{lowest:.3},\"needs\":{needs}}}",
        each.join(","),
        ways.join(",")
    );
    Ok(())
}
