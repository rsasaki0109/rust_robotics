//! The buildings of `headless_explore` for others to explore, and for us, scored alike.
//! `scripts/parity/explore_bench.py` drives this; see `scripts/parity/README.md`.
//!
//! ```bash
//! explore_bench serve ROOMS SEED LOG   # a robot: "v w" on stdin, where it is on stdout
//! explore_bench ours ROOMS SEED OUT    # our Explorer; writes OUT.yaml and OUT.log
//! explore_bench replay LOG             # our SLAM on what another robot saw
//! explore_bench localize LOG MAP.yaml  # its drive on a map, by odometry and scans
//! explore_bench score ROOMS SEED MAP.yaml
//! explore_bench floor ROOMS SEED OUT.yaml  # the map as it really is, from the start
//! ```

#[path = "support/floor.rs"]
mod floor;

use floor::{Base, Floor};
use nalgebra::Vector2;
use rust_robotics::core::{Point2D, Pose2D, RoboticsResult};
use rust_robotics::navigation::explore::{Explorer, ExplorerConfig, ExplorerStatus};
use rust_robotics::navigation::{
    Goal, MapFile, NavigationStatus, NavigationUpdate, Navigator, NavigatorConfig, RobotState, Scan,
};
use rust_robotics::slam::lidar_graph_slam::LidarGraphSlam;
use rust_robotics::slam::scan_to_map::{compose_pose, relative_pose};
use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::time::Instant;

const RANGE: f64 = 8.0;
/// It touches something if there is less room than this around its centre \[m\].
const BODY: f64 = 0.2;
const SECONDS: f64 = 3600.0;
/// Where it is sent afterwards: as far along the way that it has driven.
const VISITS: [f64; 6] = [0.25, 0.6, 0.45, 0.8, 0.1, 0.7];

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    match args[..] {
        ["serve", rooms, seed, log] => serve(rooms.parse()?, seed.parse()?, log),
        ["ours", rooms, seed, out] => ours(rooms.parse()?, seed.parse()?, out),
        ["replay", log] => replay(log),
        ["floor", rooms, seed, out] => true_map(rooms.parse()?, seed.parse()?, out),
        ["localize", log, map] => localize(log, map),
        ["score", rooms, seed, map] => score(rooms.parse()?, seed.parse()?, map),
        _ => Err("see the comment at the top of explore_bench.rs".into()),
    }
}

type Done = Result<(), Box<dyn std::error::Error>>;

/// Time, odometry, truth on a map that begins at the start, then the ranges.
fn line(base: &Base, start: Pose2D, ranges: &[f64]) -> String {
    let (o, t) = (base.odometry, base.truth);
    let mut line = format!(
        "{:.3} {:.5} {:.5} {:.6} {:.5} {:.5} {:.6}",
        base.time,
        o.x,
        o.y,
        o.yaw,
        t.x - start.x,
        t.y - start.y,
        t.yaw
    );
    for r in ranges {
        line += &format!(" {r:.3}");
    }
    line
}

/// Each line with a speed moves the robot on by 20 ms.
fn serve(rooms: usize, seed: u64, log: &str) -> Done {
    let (floor, start) = Floor::office(seed, rooms);
    let mut base = Base::new(start, seed);
    let mut log = BufWriter::new(File::create(log)?);
    let mut told = NavigationUpdate {
        linear: 0.0,
        angular: 0.0,
        status: NavigationStatus::Driving,
        planned: false,
    };
    let (mut steps, mut way, mut touched) = (0, 0.0, 0);
    let mut out = std::io::stdout().lock();
    for command in std::io::stdin().lock().lines() {
        let command = command?;
        let mut numbers = command.split(' ').map(str::parse::<f64>);
        let (Some(v), Some(w)) = (numbers.next(), numbers.next()) else {
            return Err("expected \"v w\"".into());
        };
        (told.linear, told.angular) = (v?, w?);
        way += base.step(&told, 0.02);
        steps += 1;
        let at = Point2D::new(base.truth.x, base.truth.y);
        touched += i32::from(!floor.is_free(at, BODY));
        let ranges = match steps % 10 {
            0 => base.ranges(&floor, &[], RANGE),
            _ => Vec::new(),
        };
        let text = line(&base, start, &ranges);
        if !ranges.is_empty() {
            writeln!(log, "{text}")?;
        }
        let (v, w) = base.speed;
        writeln!(out, "{v:.4} {w:.4} {way:.3} {touched} {text}")?;
        out.flush()?;
    }
    Ok(())
}

fn to_scan(sensor: Pose2D, time: f64, ranges: &[f64]) -> Scan {
    let (from, step) = (-std::f64::consts::PI, 1f64.to_radians());
    Scan::from_ranges(sensor, time, from, step, ranges, (0.02, RANGE))
}

fn true_map(rooms: usize, seed: u64, out: &str) -> Done {
    let (floor, start) = Floor::office(seed, rooms);
    let (cells, width, height) = floor.map();
    let map = MapFile {
        width,
        height,
        resolution: 0.05,
        origin: Point2D::new(-start.x, -start.y),
        cells,
    };
    map.write(out)?;
    Ok(())
}

struct Off {
    squares: f64,
    most: f64,
    count: usize,
}

impl Off {
    fn new() -> Self {
        Self {
            squares: 0.0,
            most: 0.0,
            count: 0,
        }
    }

    fn add(&mut self, d: f64) {
        self.squares += d * d;
        self.most = self.most.max(d);
        self.count += 1;
    }

    fn json(&self) -> String {
        assert!(self.count > 0, "no pose was compared");
        let rms = (self.squares / self.count.max(1) as f64).sqrt();
        format!("\"pose_rms\": {rms:.4}, \"pose_max\": {:.4}", self.most)
    }
}

fn ours(rooms: usize, seed: u64, out: &str) -> Done {
    let (floor, start) = Floor::office(seed, rooms);
    let mut base = Base::new(start, seed);
    let mut explorer = Explorer::new(ExplorerConfig {
        range: RANGE,
        ..ExplorerConfig::default()
    })?;
    let mut log = BufWriter::new(File::create(format!("{out}.log"))?);
    let (mut off, mut busy, mut slowest) = (Off::new(), 0.0, 0.0f64);
    let mut explored = 0.0;
    let (mut steps, mut way, mut touched) = (0, 0.0, 0);
    while explorer.status() != ExplorerStatus::Finished && base.time < SECONDS {
        let scan = (steps % 4 == 0).then(|| {
            let ranges = base.ranges(&floor, &[], RANGE);
            (to_scan(base.odometry, base.time, &ranges), ranges)
        });
        let began = Instant::now();
        if let Some((scan, _)) = &scan {
            explorer.observe_scan(scan);
        }
        let update = explorer.update(&base.state());
        let took = began.elapsed().as_secs_f64();
        busy += took;
        slowest = slowest.max(took);
        if let Some((_, ranges)) = &scan {
            writeln!(log, "{}", line(&base, start, ranges))?;
            if let Some(p) = explorer.pose() {
                let t = base.truth;
                off.add((p.x - t.x + start.x).hypot(p.y - t.y + start.y));
            }
        }
        way += base.step(&update, explorer.period());
        let at = Point2D::new(base.truth.x, base.truth.y);
        touched += i32::from(!floor.is_free(at, BODY));
        steps += 1;
        if !matches!(
            explorer.status(),
            ExplorerStatus::Returning | ExplorerStatus::Finished
        ) {
            explored = base.time;
        }
    }
    let ended = base.time;
    explorer.map().write(format!("{out}.yaml"))?;
    let report = explorer.report();
    let visits = visit(&floor, start, &mut base, &explorer)?;
    println!(
        "{{\"finished\": {}, \"back\": {}, \"left_out\": {}, \"explored_after\": {explored:.1}, \"time\": {:.1}, \"way\": {way:.1}, \"touched\": {touched}, \"cpu\": {busy:.2}, \"slowest\": {slowest:.3}, {}, {visits}}}",
        explorer.status() == ExplorerStatus::Finished,
        report.back == Some(true),
        report.left_out.len(),
        ended,
        off.json()
    );
    Ok(())
}

/// Sends the robot to some places that it has been to, by nothing but its own map.
fn visit(
    floor: &Floor,
    start: Pose2D,
    base: &mut Base,
    explorer: &Explorer,
) -> Result<String, Box<dyn std::error::Error>> {
    let map = explorer.map();
    let mut navigator = Navigator::new(NavigatorConfig::default(), &map.map())?;
    let trail = explorer.trail();
    let mut on_map = match explorer.pose() {
        Some(p) => compose_pose(p, relative_pose(base.odometry, Pose2D::origin())),
        None => return Err("no pose".into()),
    };
    let (mut off, mut reached, mut touched, mut steps) = (Off::new(), 0, 0, 0);
    for share in VISITS {
        let at = trail[(share * trail.len() as f64) as usize];
        navigator.set_goal(Goal {
            position: Point2D::new(at.x, at.y),
            yaw: None,
        })?;
        for _ in 0..3600 {
            let pose = |on_map: Pose2D, base: &Base| compose_pose(on_map, base.odometry);
            if steps % 4 == 0 {
                let ranges = base.ranges(floor, &[], RANGE);
                navigator.observe_scan(&to_scan(pose(on_map, base), base.time, &ranges));
                if let Some(c) = navigator.take_correction() {
                    on_map = compose_pose(c, on_map);
                }
                let (p, t) = (pose(on_map, base), base.truth);
                off.add((p.x - t.x + start.x).hypot(p.y - t.y + start.y));
            }
            steps += 1;
            let update = navigator.update(&RobotState {
                pose: pose(on_map, base),
                ..base.state()
            });
            base.step(&update, 0.05);
            let at = Point2D::new(base.truth.x, base.truth.y);
            touched += i32::from(!floor.is_free(at, BODY));
            if update.status == NavigationStatus::Reached {
                reached += 1;
                break;
            }
            if update.status == NavigationStatus::Failed {
                break;
            }
        }
    }
    Ok(format!(
        "\"visits\": \"{reached} of {}\", \"visits_touched\": {touched}, {}",
        VISITS.len(),
        off.json().replace("\"pose", "\"visits_pose")
    ))
}

/// Off while driving, and once all is corrected.
fn replay(log: &str) -> Done {
    let config = ExplorerConfig::default().slam;
    let mut slam = LidarGraphSlam::new(config, Pose2D::origin());
    let (mut off, mut busy) = (Off::new(), 0.0);
    let (mut before, mut truth) = (None::<Pose2D>, Vec::new());
    for line in BufReader::new(File::open(log)?).lines() {
        let numbers: Result<Vec<f64>, _> = line?.split(' ').map(str::parse).collect();
        let numbers = numbers?;
        let [_, ox, oy, oyaw, x, y, _, ranges @ ..] = &numbers[..] else {
            return Err("a line is too short".into());
        };
        let odometry = Pose2D::new(*ox, *oy, *oyaw);
        let moved = before.map_or(Pose2D::origin(), |b| relative_pose(b, odometry));
        let began = Instant::now();
        slam.background_step(3);
        // As the explorer: not while it stands.
        if before.is_none() || moved.x.hypot(moved.y) > 0.01 || moved.yaw.abs() > 0.01 {
            before = Some(odometry);
            let hits = ranges.iter().enumerate().filter(|(_, r)| r.is_finite());
            let hits: Vec<Vector2<f64>> = hits
                .map(|(k, r)| {
                    let (sin, cos) = (k as f64 - 180.0).to_radians().sin_cos();
                    Vector2::new(r * cos, r * sin)
                })
                .collect();
            if slam.update(moved, &hits).new_node.is_some() {
                truth.push(Point2D::new(*x, *y));
            }
            let p = slam.pose();
            off.add((p.x - x).hypot(p.y - y));
        }
        busy += began.elapsed().as_secs_f64();
    }
    while slam.background_step(3) {}
    let mut corrected = Off::new();
    for (p, t) in slam.node_poses().iter().zip(&truth) {
        corrected.add((p.x - t.x).hypot(p.y - t.y));
    }
    println!(
        "{{\"cpu\": {busy:.2}, {}, \"corrected\": {{{}}}}}",
        off.json(),
        corrected.json()
    );
    Ok(())
}

/// Off while following the odometry of a log on a map, by nothing but its scans.
fn localize(log: &str, map: &str) -> Done {
    let map: RoboticsResult<MapFile> = MapFile::read(map);
    let mut navigator = Navigator::new(NavigatorConfig::default(), &map?.map())?;
    let (mut off, mut lost) = (Off::new(), 0);
    let mut on_map = Pose2D::origin();
    for line in BufReader::new(File::open(log)?).lines() {
        let numbers: Result<Vec<f64>, _> = line?.split(' ').map(str::parse).collect();
        let numbers = numbers?;
        let [time, ox, oy, oyaw, x, y, _, ranges @ ..] = &numbers[..] else {
            return Err("a line is too short".into());
        };
        let odometry = Pose2D::new(*ox, *oy, *oyaw);
        navigator.observe_scan(&to_scan(compose_pose(on_map, odometry), *time, ranges));
        if let Some(c) = navigator.take_correction() {
            on_map = compose_pose(c, on_map);
        }
        let p = compose_pose(on_map, odometry);
        let away = (p.x - x).hypot(p.y - y);
        off.add(away);
        lost += i32::from(away > 0.5);
    }
    println!("{{{}, \"scans_lost\": {lost}}}", off.json());
    Ok(())
}

/// How much of the floor is on a map, and how far its walls are from the real ones, as
/// it is and laid over them as well as possible.
fn score(rooms: usize, seed: u64, map: &str) -> Done {
    let (floor, start) = Floor::office(seed, rooms);
    let map: RoboticsResult<MapFile> = MapFile::read(map);
    let map = map?;
    let (cells, width, height) = floor.map();
    let at = |k: usize| 0.05 * (k as f64 + 0.5);
    let (mut seen, mut all) = (0, 0);
    for (k, _) in cells.iter().enumerate().filter(|(_, c)| **c == 0) {
        let x = at(k % width) - start.x - map.origin.x;
        let y = at(k / width) - start.y - map.origin.y;
        let (i, j) = (x / map.resolution, y / map.resolution);
        all += 1;
        let inside = i >= 0.0 && j >= 0.0 && i < map.width as f64 && j < map.height as f64;
        let k = j.max(0.0) as usize * map.width + i.max(0.0) as usize;
        seen += i32::from(inside && map.cells[k] == 0);
    }
    // Only faces of walls can be seen, and only they are measured.
    let is_wall = |i: usize, j: usize| cells[j * width + i] > 0;
    let mut faces = Vec::new();
    for j in 1..height - 1 {
        for i in 1..width - 1 {
            let is_open = !(is_wall(i - 1, j) && is_wall(i + 1, j))
                || !(is_wall(i, j - 1) && is_wall(i, j + 1));
            if is_wall(i, j) && is_open {
                faces.push([at(i) - start.x, at(j) - start.y]);
            }
        }
    }
    let walls = map.cells.iter().enumerate().filter(|(_, c)| **c >= 65);
    let walls: Vec<[f64; 2]> = walls
        .map(|(k, _)| {
            let x = (k % map.width) as f64 + 0.5;
            let y = (k / map.width) as f64 + 0.5;
            [
                map.origin.x + x * map.resolution,
                map.origin.y + y * map.resolution,
            ]
        })
        .collect();
    // By cells of half a metre.
    let key = |p: [f64; 2]| ((p[0] * 2.0).floor() as i64, (p[1] * 2.0).floor() as i64);
    let mut near = std::collections::HashMap::<(i64, i64), Vec<[f64; 2]>>::new();
    for f in &faces {
        near.entry(key(*f)).or_default().push(*f);
    }
    let nearest = |p: [f64; 2]| {
        let (i, j) = key(p);
        let boxes = (-2..=2).flat_map(|a| (-2..=2).map(move |b| (i + a, j + b)));
        boxes
            .filter_map(|k| near.get(&k))
            .flatten()
            .map(|f| ((f[0] - p[0]).hypot(f[1] - p[1]), *f))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap_or((1.0, p))
    };
    let summary = |walls: &[[f64; 2]]| {
        let mut d: Vec<f64> = walls.iter().map(|p| nearest(*p).0.min(1.0)).collect();
        d.sort_by(f64::total_cmp);
        let mean = d.iter().sum::<f64>() / d.len().max(1) as f64;
        let share = |q: f64| d.get((q * d.len() as f64) as usize).copied().unwrap_or(1.0);
        [mean, share(0.95), share(0.99)]
    };
    let as_it_is = summary(&walls);
    let mut laid = walls.clone();
    for _ in 0..40 {
        let pairs = laid.iter().map(|p| (*p, nearest(*p)));
        let pairs: Vec<_> = pairs.filter(|(_, n)| n.0 < 0.8).collect();
        let n = pairs.len().max(1) as f64;
        let mut c = [0.0; 4];
        for (p, (_, q)) in &pairs {
            c = [c[0] + p[0], c[1] + p[1], c[2] + q[0], c[3] + q[1]];
        }
        let c = c.map(|v| v / n);
        let (mut dot, mut cross) = (0.0, 0.0);
        for (p, (_, q)) in &pairs {
            let (p, q) = ([p[0] - c[0], p[1] - c[1]], [q[0] - c[2], q[1] - c[3]]);
            dot += p[0] * q[0] + p[1] * q[1];
            cross += p[0] * q[1] - p[1] * q[0];
        }
        let (sin, cos) = f64::atan2(cross, dot).sin_cos();
        for p in &mut laid {
            let (x, y) = (p[0] - c[0], p[1] - c[1]);
            *p = [c[2] + cos * x - sin * y, c[3] + sin * x + cos * y];
        }
    }
    let laid = summary(&laid);
    println!(
        "{{\"seen\": {:.4}, \"walls\": {}, \"wall_off\": {as_it_is:.4?}, \"wall_off_laid\": {laid:.4?}}}",
        f64::from(seen) / f64::from(all),
        walls.len()
    );
    Ok(())
}
