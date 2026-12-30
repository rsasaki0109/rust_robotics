//! Makes a map from a recorded drive, or finds the robot's place on one, by odometry
//! and scans alone. For `scripts/recorded_robots/slam.py`, which writes the logs.
//!
//! ```text
//! recorded_drive map LOG OUT.yaml RANGE             # poses go to standard output
//! recorded_drive localize LOG MAP.yaml X Y YAW      # the pose at the first scan
//! ```
//!
//! The first line of a log is where the laser is on the robot: x, y, yaw. Then a line for
//! each scan: time, odometry (x, y, yaw), first angle, step, shortest and longest range,
//! ranges.

use rust_robotics::core::{Pose2D, RoboticsResult};
use rust_robotics::navigation::explore::{Explorer, ExplorerConfig};
use rust_robotics::navigation::{MapFile, Navigator, NavigatorConfig, RobotState, Scan};
use rust_robotics::slam::scan_to_map::{compose_pose, relative_pose};
use std::fs::File;
use std::io::{BufRead, BufReader};
use std::time::Instant;

type Done<T = ()> = Result<T, Box<dyn std::error::Error>>;

struct Log {
    laser: Pose2D,
    /// Time, odometry, the scan with its sensor by the odometry.
    scans: Vec<(f64, Pose2D, Scan)>,
}

fn read(path: &str) -> Done<Log> {
    let mut lines = BufReader::new(File::open(path)?).lines();
    let numbers = |line: String| -> Done<Vec<f64>> {
        let all: Result<Vec<f64>, _> = line.split(' ').map(str::parse).collect();
        Ok(all?)
    };
    let first = numbers(lines.next().ok_or("an empty log")??)?;
    let [x, y, yaw] = first[..] else {
        return Err("the first line is to be the pose of the laser".into());
    };
    let laser = Pose2D::new(x, y, yaw);
    let mut scans = Vec::new();
    for line in lines {
        let line = numbers(line?)?;
        let [time, x, y, yaw, first, step, short, long, ranges @ ..] = &line[..] else {
            return Err("a line is too short".into());
        };
        let odometry = Pose2D::new(*x, *y, *yaw);
        let sensor = compose_pose(odometry, laser);
        let scan = Scan::from_ranges(sensor, *time, *first, *step, ranges, (*short, *long));
        scans.push((*time, odometry, scan));
    }
    Ok(Log { laser, scans })
}

fn main() -> Done {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    match args[..] {
        ["map", log, out, range] => map(&read(log)?, out, range.parse()?),
        ["localize", log, map, x, y, yaw] => {
            let start = Pose2D::new(x.parse()?, y.parse()?, yaw.parse()?);
            localize(&read(log)?, map, start)
        }
        _ => Err("see the comment at the top of recorded_drive.rs".into()),
    }
}

fn print(time: f64, p: Pose2D) {
    println!("{time:.4} {:.4} {:.4} {:.5}", p.x, p.y, p.yaw);
}

fn map(log: &Log, out: &str, range: f64) -> Done {
    let mut explorer = Explorer::new(ExplorerConfig {
        sensor: log.laser,
        range,
        ..Default::default()
    })?;
    let mut busy = 0.0;
    let mut before = None;
    let state = |time, pose| RobotState {
        pose,
        linear: 0.0,
        angular: 0.0,
        time,
    };
    for (time, odometry, scan) in &log.scans {
        let began = Instant::now();
        // The work on the map in between, 20 times a second as on a robot.
        let steps = before.map_or(0, |b: f64| ((time - b) / explorer.period()) as usize);
        for _ in 0..steps {
            explorer.look_on(&state(*time, *odometry));
        }
        before = Some(*time);
        explorer.observe_scan(scan);
        explorer.look_on(&state(*time, *odometry));
        busy += began.elapsed().as_secs_f64();
        print(*time, explorer.pose().unwrap_or(Pose2D::origin()));
    }
    if let Some((time, odometry, _)) = log.scans.last() {
        for _ in 0..2000 {
            explorer.look_on(&state(*time, *odometry));
        }
    }
    explorer.map().write(out)?;
    eprintln!("busy for {busy:.2} s");
    Ok(())
}

fn localize(log: &Log, map: &str, start: Pose2D) -> Done {
    let map: RoboticsResult<MapFile> = MapFile::read(map);
    let mut navigator = Navigator::new(NavigatorConfig::default(), &map?.map())?;
    let first = log.scans.first().ok_or("no scans")?.1;
    let mut on_map = compose_pose(start, relative_pose(first, Pose2D::origin()));
    let mut busy = 0.0;
    for (time, odometry, scan) in &log.scans {
        let began = Instant::now();
        let sensor = compose_pose(on_map, scan.sensor);
        navigator.observe_scan(&Scan {
            sensor,
            ..scan.clone()
        });
        if let Some(c) = navigator.take_correction() {
            on_map = compose_pose(c, on_map);
        }
        busy += began.elapsed().as_secs_f64();
        print(*time, compose_pose(on_map, *odometry));
    }
    eprintln!("busy for {busy:.2} s");
    Ok(())
}
