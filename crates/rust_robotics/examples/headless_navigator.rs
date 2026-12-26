//! Map, laser scans and goals in, velocity commands out: `Navigator` drives
//! through two rooms past a box that is not on the map and a person walking
//! across.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_navigator --features "planning,control"
//! ```

use rust_robotics::control::regulated_pure_pursuit::unicycle_step;
use rust_robotics::core::{Point2D, Pose2D, RoboticsResult};
use rust_robotics::navigation::{
    Goal, NavigationStatus, Navigator, NavigatorConfig, OccupancyMap, RobotState, Scan,
};

const RES: f64 = 0.05;
const WIDTH: usize = 200; // 10 m
const HEIGHT: usize = 120; // 6 m
const RANGE: f64 = 3.5;
const PERSON_RADIUS: f64 = 0.2;

/// Rectangles `[x0, y0, x1, y1]` in metres: outer walls and a dividing wall
/// with a door at each end.
const WALLS: [[f64; 4]; 7] = [
    [0.0, 0.0, 10.0, 0.1],
    [0.0, 5.9, 10.0, 6.0],
    [0.0, 0.0, 0.1, 6.0],
    [9.9, 0.0, 10.0, 6.0],
    [4.9, 0.0, 5.1, 0.6],
    [4.9, 1.8, 5.1, 4.2],
    [4.9, 5.4, 5.1, 6.0],
];
/// Stands in front of the lower door; the map does not show it.
const BOX: [f64; 4] = [3.9, 0.5, 4.6, 1.9];

fn inside(r: &[f64; 4], x: f64, y: f64) -> bool {
    x >= r[0] && y >= r[1] && x < r[2] && y < r[3]
}

/// Walks up and down through the second room.
fn person(time: f64) -> Point2D {
    Point2D::new(7.0, 3.0 + 2.0 * (0.25 * time).sin())
}

fn scan(pose: Pose2D, time: f64) -> Scan {
    let person = person(time);
    let step = std::f64::consts::TAU / 360.0;
    let ranges: Vec<f64> = (0..360)
        .map(|i| {
            let (sin, cos) = (pose.yaw + f64::from(i) * step).sin_cos();
            let blocked = |r: &f64| {
                let (x, y) = (pose.x + r * cos, pose.y + r * sin);
                WALLS.iter().chain([&BOX]).any(|b| inside(b, x, y))
                    || (x - person.x).hypot(y - person.y) < PERSON_RADIUS
            };
            let hit = (1..(RANGE / 0.01) as usize).map(|n| 0.01 * n as f64);
            hit.into_iter().find(blocked).unwrap_or(f64::INFINITY)
        })
        .collect();
    Scan::from_ranges(pose, time, 0.0, step, &ranges, (0.02, RANGE))
}

/// Distance from the robot's centre to the nearest thing.
fn clearance(p: Pose2D, time: f64) -> f64 {
    let to_box = |r: &[f64; 4]| {
        let (dx, dy) = (p.x - p.x.clamp(r[0], r[2]), p.y - p.y.clamp(r[1], r[3]));
        dx.hypot(dy)
    };
    let person = person(time);
    WALLS
        .iter()
        .chain([&BOX])
        .map(to_box)
        .fold(f64::INFINITY, f64::min)
        .min((p.x - person.x).hypot(p.y - person.y) - PERSON_RADIUS)
}

fn main() -> RoboticsResult<()> {
    let cells: Vec<i8> = (0..WIDTH * HEIGHT)
        .map(|i| {
            let x = ((i % WIDTH) as f64 + 0.5) * RES;
            let y = ((i / WIDTH) as f64 + 0.5) * RES;
            100 * i8::from(WALLS.iter().any(|w| inside(w, x, y)))
        })
        .collect();
    let map = OccupancyMap {
        width: WIDTH,
        height: HEIGHT,
        resolution: RES,
        origin: Point2D::new(0.0, 0.0),
        cells: &cells,
    };
    let mut navigator = Navigator::new(NavigatorConfig::default(), &map)?;
    navigator.set_goals([
        Goal::position(8.5, 1.2),
        Goal::pose(Pose2D::new(1.0, 5.0, 0.0)),
    ])?;

    let dt = navigator.period();
    let limits = (
        navigator.config().controller.ax_max * dt,
        navigator.config().controller.az_max * dt,
    );
    let (mut pose, mut v, mut w) = (Pose2D::new(1.0, 1.2, 0.0), 0.0f64, 0.0f64);
    let (mut closest, mut goals_left, mut last) = (f64::INFINITY, 2, NavigationStatus::Idle);
    for k in 0..(180.0 / dt) as usize {
        let time = k as f64 * dt;
        if k % 4 == 0 {
            navigator.observe_scan(&scan(pose, time));
        }
        let update = navigator.update(&RobotState {
            pose,
            linear: v,
            angular: w,
            time,
        });
        if update.status != last || navigator.goals().count() != goals_left {
            (last, goals_left) = (update.status, navigator.goals().count());
            println!(
                "{time:6.2} s  ({:.2}, {:.2})  {last:?}, {goals_left} goal(s) left",
                pose.x, pose.y
            );
        }
        if matches!(last, NavigationStatus::Reached | NavigationStatus::Failed) {
            break;
        }
        v += (update.linear - v).clamp(-limits.0, limits.0);
        w += (update.angular - w).clamp(-limits.1, limits.1);
        pose = unicycle_step(pose, v, w, dt);
        closest = closest.min(clearance(pose, time + dt));
    }
    println!(
        "closest to anything: {closest:.2} m from the centre of a robot of radius {:.2} m",
        navigator.config().robot_radius
    );
    assert_eq!(navigator.status(), NavigationStatus::Reached);
    assert!(closest > 0.2, "collision");
    Ok(())
}
