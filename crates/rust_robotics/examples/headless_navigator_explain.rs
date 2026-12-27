//! Drives that fail, each for another reason: `Navigator::explain` says why,
//! and the robot arrives with its first suggestion. Each drive is recorded, and
//! the recording gives the same drive again.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_navigator_explain --features "planning,control"
//! ```
//!
//! Name a folder after `--` to keep the recordings, for the playground's Drive
//! Replay or the example `replay_drive`.

use rust_robotics::control::regulated_pure_pursuit::unicycle_step;
use rust_robotics::core::{normalize_angle, Point2D, Pose2D, RoboticsResult};
use rust_robotics::navigation::explain::Fix;
use rust_robotics::navigation::record::{Recorder, Replay};
use rust_robotics::navigation::zones::Zones;
use rust_robotics::navigation::{
    Goal, NavigationStatus, NavigatorConfig, OccupancyMap, RobotState, Scan,
};

const RES: f64 = 0.05;
const WIDTH: usize = 160; // 8 m
const HEIGHT: usize = 80; // 4 m
const RANGE: f64 = 6.0;

/// Two rooms with one door, a shelf and a cupboard: `[x0, y0, x1, y1]`.
const WALLS: [[f64; 4]; 8] = [
    [0.0, 0.0, 8.0, 0.1],
    [0.0, 3.9, 8.0, 4.0],
    [0.0, 0.0, 0.1, 4.0],
    [7.9, 0.0, 8.0, 4.0],
    [4.0, 0.0, 4.2, 1.5],
    [4.0, 2.4, 4.2, 4.0],
    [5.6, 1.4, 6.6, 2.4],
    [0.1, 3.3, 1.4, 3.9],
];

#[derive(Clone)]
struct Case {
    goal: Point2D,
    /// Not on the map.
    boxes: Vec<[f64; 4]>,
    /// To keep out of, with nothing there to see.
    zones: Zones,
    /// The laser is mounted turned by this, and nobody knows.
    laser_yaw: f64,
    /// Added to the time of the scans.
    scan_shift: f64,
}

fn hit(boxes: &[[f64; 4]], x: f64, y: f64) -> bool {
    let inside = |r: &[f64; 4]| x >= r[0] && y >= r[1] && x < r[2] && y < r[3];
    WALLS.iter().chain(boxes).any(inside)
}

/// Drives until it arrives, gives up or a minute is over.
fn drive(case: &Case, file: &mut Vec<u8>) -> RoboticsResult<(NavigationStatus, Option<Fix>)> {
    let cells: Vec<i8> = (0..WIDTH * HEIGHT)
        .map(|i| {
            let (x, y) = ((i % WIDTH) as f64 + 0.5, (i / WIDTH) as f64 + 0.5);
            100 * i8::from(hit(&[], x * RES, y * RES))
        })
        .collect();
    let map = OccupancyMap {
        width: WIDTH,
        height: HEIGHT,
        resolution: RES,
        origin: Point2D::new(0.0, 0.0),
        cells: &cells,
    };
    let mut navigator = Recorder::new(NavigatorConfig::default(), &map, file)?;
    navigator.set_zones(case.zones.clone())?;
    navigator.set_goal(Goal {
        position: case.goal,
        yaw: None,
    })?;
    let (mut pose, mut speed) = (Pose2D::new(1.0, 1.0, 0.3), (0.0, 0.0));
    let (dt, step) = (navigator.period(), std::f64::consts::TAU / 180.0);
    for k in 0..(60.0 / dt) as usize {
        let time = k as f64 * dt;
        if k % 4 == 0 {
            let ranges: Vec<f64> = (0..180)
                .map(|i| {
                    let yaw = pose.yaw + case.laser_yaw + f64::from(i) * step;
                    let (sin, cos) = yaw.sin_cos();
                    let mut along = (1..(RANGE / 0.02) as usize).map(|n| 0.02 * n as f64);
                    let blocked = |r: &f64| hit(&case.boxes, pose.x + r * cos, pose.y + r * sin);
                    along.find(blocked).unwrap_or(f64::INFINITY)
                })
                .collect();
            let limits = (0.05, RANGE);
            let time = time + case.scan_shift;
            navigator.observe_scan(&Scan::from_ranges(pose, time, 0.0, step, &ranges, limits));
        }
        let update = navigator.update(&RobotState {
            pose,
            linear: speed.0,
            angular: speed.1,
            time,
        });
        if matches!(
            update.status,
            NavigationStatus::Reached | NavigationStatus::Failed
        ) {
            break;
        }
        speed = (update.linear, update.angular);
        pose = unicycle_step(pose, speed.0, speed.1, dt);
    }
    let why = navigator.explain();
    if !why.problems.is_empty() {
        println!("{why}");
    }
    let fix = why.problems.iter().flat_map(|p| &p.fixes).next().cloned();
    Ok((navigator.status(), fix))
}

fn main() -> RoboticsResult<()> {
    let good = Case {
        goal: Point2D::new(7.0, 3.2),
        boxes: vec![],
        zones: Zones::new(),
        laser_yaw: 0.0,
        scan_shift: 0.0,
    };
    let mut across = Zones::new();
    let corners = [(2.6, 0.0), (3.4, 0.0), (3.4, 4.0), (2.6, 4.0)];
    across.add_keep_out_area(&corners.map(|(x, y)| Point2D::new(x, y)))?;
    let cases = [
        (
            "a goal in a cupboard",
            Case {
                goal: Point2D::new(5.9, 2.1),
                ..good.clone()
            },
        ),
        (
            "a box in the only door",
            Case {
                boxes: vec![[3.9, 1.6, 4.3, 2.3]],
                ..good.clone()
            },
        ),
        (
            "a zone to keep out of across the room",
            Case {
                zones: across,
                ..good.clone()
            },
        ),
        (
            "a laser mounted the other way round",
            Case {
                laser_yaw: std::f64::consts::PI,
                ..good.clone()
            },
        ),
        (
            "a laser with another clock",
            Case {
                scan_shift: -4.2,
                ..good
            },
        ),
    ];
    for (name, mut case) in cases {
        println!("== {name}");
        let mut file = Vec::new();
        let (status, fix) = drive(&case, &mut file)?;
        println!("{status:?}");
        assert_ne!(status, NavigationStatus::Reached);

        if let Some(folder) = std::env::args().nth(1) {
            let path =
                std::path::Path::new(&folder).join(format!("{}.rrnav", name.replace(' ', "_")));
            std::fs::write(&path, &file)?;
            println!("-> {}", path.display());
        }
        // The same again from the recording, without world or robot.
        let mut replay = Replay::new(&file[..])?;
        let mut updates = 0;
        while let Some(step) = replay.step()? {
            assert!(step.same, "another command at {} s", step.state.time);
            updates += 1;
        }
        let size = file.len() / 1024;
        println!("recorded in {size} KiB; replayed, all {updates} commands are the same");

        match fix {
            Some(Fix::MoveGoal(p)) => case.goal = p,
            Some(Fix::Clear(_)) => case.boxes.clear(),
            Some(Fix::OpenZones(places)) => {
                for p in places {
                    case.zones.open_nearest(p);
                }
            }
            Some(Fix::TurnSensor { by, .. }) => {
                case.laser_yaw = normalize_angle(case.laser_yaw - by);
            }
            Some(Fix::ShiftScanTimes(by)) => case.scan_shift += by,
            other => println!("not tried here: {other:?}"),
        }
        let (status, _) = drive(&case, &mut Vec::new())?;
        println!("with the first suggestion: {status:?}\n");
        assert_eq!(status, NavigationStatus::Reached);
    }
    Ok(())
}
