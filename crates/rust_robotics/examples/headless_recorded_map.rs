//! Drives in a 3D map that was recorded in the real world, and shows the navigator
//! what a real lidar recorded there. How to get the maps: `scripts/recorded_maps`.
//!
//! ```bash
//! cargo run --release -p rust_robotics --example headless_recorded_map --features "planning,control" -- \
//!     MAP.pcd drive 0,0,-0.1 0,0,-4.1
//! cargo run --release -p rust_robotics --example headless_recorded_map --features "planning,control" -- \
//!     MAP.pcd replay SCANS.bin
//! ```
//!
//! `MAP ground OUT.txt` writes the ground that is free for the robot. `CELL=0.2` before
//! the command sets the size of the cells, which else suits the map, and `SCATTER=0.04`
//! has all of the ground smoothed, for maps of places without kerbs. With `TRY=1` a drive
//! without a way is made again with what is said to help against a rough or patchy map.
//! `RECORD=FILE` records the drive, for `replay_drive` or the playground.

use std::collections::HashMap;
use std::error::Error;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::time::Instant;

use rust_robotics::control::regulated_pure_pursuit::unicycle_step;
use rust_robotics::core::{point_cloud_file, Point3D, Pose2D};
use rust_robotics::navigation::terrain::record::TerrainRecorder;
use rust_robotics::navigation::terrain::{
    PointScan, SurfaceConfig, SurfaceMap, TerrainConfig, TerrainGoal, TerrainNavigator,
    TerrainState,
};
use rust_robotics::navigation::{NavigationStatus, NavigatorConfig};
use rust_robotics::planning::costmap::LETHAL_OBSTACLE;

/// About a Summit XL, which made the map of the two storeys: 0.72 m x 0.61 m.
const RADIUS: f64 = 0.33;
const HEIGHT: f64 = 0.6;
/// The lidar of the simulation: height, range, and side of the cells it sees \[m\].
const SENSOR: f64 = 0.55;
const RANGE: f64 = 12.0;
const CELL: f64 = 0.1;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

/// Cells of the room that hold a point, and the middle of those in each.
struct Room {
    low: [f64; 3],
    size: [usize; 3],
    taken: Vec<u64>,
    middle: HashMap<usize, ([f64; 3], f64)>,
}

impl Room {
    fn new(points: &[Point3D]) -> Self {
        let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in points {
            for (k, v) in [p.x, p.y, p.z].into_iter().enumerate() {
                low[k] = low[k].min(v);
                high[k] = high[k].max(v);
            }
        }
        let size = [0, 1, 2].map(|k| ((high[k] - low[k]) / CELL) as usize + 1);
        let mut room = Self {
            low,
            size,
            taken: vec![0; size.iter().product::<usize>() / 64 + 1],
            middle: HashMap::new(),
        };
        for p in points {
            if let Some(i) = room.index([p.x, p.y, p.z]) {
                room.taken[i / 64] |= 1 << (i % 64);
                let (sum, n) = room.middle.entry(i).or_default();
                for (sum, v) in sum.iter_mut().zip([p.x, p.y, p.z]) {
                    *sum += v;
                }
                *n += 1.0;
            }
        }
        room
    }

    fn index(&self, p: [f64; 3]) -> Option<usize> {
        let mut index = 0;
        for (k, v) in p.into_iter().enumerate() {
            let i = ((v - self.low[k]) / CELL).floor();
            if !(i >= 0.0 && i < self.size[k] as f64) {
                return None;
            }
            index = index * self.size[k] + i as usize;
        }
        Some(index)
    }

    fn is_taken(&self, p: [f64; 3]) -> bool {
        self.index(p)
            .is_some_and(|i| self.taken[i / 64] >> (i % 64) & 1 == 1)
    }

    /// What a lidar of 16 rings sees from here, on ground of this pitch.
    fn seen_from(&self, s: Point3D, yaw: f64, pitch: f64) -> Vec<Point3D> {
        let mut points = Vec::new();
        for ring in 0..16 {
            let up = (-30.0 + 2.5 * f64::from(ring)).to_radians();
            for k in 0..240 {
                let around = f64::from(k) * std::f64::consts::TAU / 240.0;
                let (x, y) = (up.cos() * around.cos(), up.cos() * around.sin());
                let (x, z) = (
                    x * pitch.cos() - up.sin() * pitch.sin(),
                    x * pitch.sin() + up.sin() * pitch.cos(),
                );
                let (x, y) = (x * yaw.cos() - y * yaw.sin(), x * yaw.sin() + y * yaw.cos());
                let mut far = 0.4;
                while far < RANGE {
                    let p = [s.x + far * x, s.y + far * y, s.z + far * z];
                    if self.is_taken(p) {
                        let (sum, n) = self.middle[&self.index(p).unwrap_or(0)];
                        points.push(Point3D::new(sum[0] / n, sum[1] / n, sum[2] / n));
                        break;
                    }
                    far += 0.5 * CELL;
                }
            }
        }
        points
    }
}

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [map, what, rest @ ..] = &args[..] else {
        return Err("MAP drive X,Y,Z X,Y,Z, MAP replay SCANS or MAP ground OUT".into());
    };
    let begin = Instant::now();
    let points = point_cloud_file::read(&std::fs::read(map)?)?;
    let read = begin.elapsed().as_secs_f64();
    let begin = Instant::now();
    let sizes = [0.1, 0.15, 0.2, 0.25, 0.3, 0.4];
    let suits = SurfaceMap::resolution_for(&points, &sizes).unwrap_or(0.1);
    let resolution = match std::env::var("CELL") {
        Ok(size) => size.parse()?,
        Err(_) => suits,
    };
    let scatter = std::env::var("SCATTER").ok();
    let config = TerrainConfig {
        ground: SurfaceConfig {
            resolution,
            robot_height: HEIGHT,
            max_step: 0.06,
            scatter: scatter.map(|s| s.parse()).transpose()?,
            fill_gaps: 0.3f64.max(2.0 * resolution),
            ..Default::default()
        },
        navigator: NavigatorConfig {
            robot_radius: RADIUS,
            ..Default::default()
        },
    };
    let navigator = TerrainNavigator::new(config, points.iter().copied())?;
    println!(
        "{} points read in {read:.1} s, {} cells of {resolution} m with ground in {:.1} s, points scatter by {:.2} m",
        points.len(),
        navigator.map().surfaces().len(),
        begin.elapsed().as_secs_f64(),
        navigator.map().scatter(),
    );
    match (what.as_str(), rest) {
        ("drive", [from, to]) => {
            let (from, to) = (place(from)?, place(to)?);
            let help = std::env::var_os("TRY").is_some();
            let mut navigator = match std::env::var_os("RECORD") {
                Some(path) => {
                    let file: Box<dyn Write> = Box::new(BufWriter::new(File::create(path)?));
                    TerrainRecorder::new(navigator, file)?
                }
                None => TerrainRecorder::off(navigator),
            };
            drive(&mut navigator, &Room::new(&points), from, to, help)?;
            navigator.flush();
            match navigator.error() {
                Some(e) => Err(format!("the recording broke off: {e}").into()),
                None => Ok(()),
            }
        }
        ("ground", [out]) => {
            let map = navigator.map();
            let all = map.surfaces().iter().enumerate();
            let lines = all.map(|(id, s)| {
                let p = s.position;
                let free = u8::from(map.is_free(id));
                format!("{:.3} {:.3} {:.3} {free}\n", p.x, p.y, p.z)
            });
            Ok(std::fs::write(out, lines.collect::<String>())?)
        }
        ("replay", [scans]) => replay(navigator, &std::fs::read(scans)?),
        _ => Err("drive X,Y,Z X,Y,Z, replay SCANS or ground OUT".into()),
    }
}

fn place(text: &str) -> Result<Point3D> {
    let v: Vec<f64> = text
        .split(',')
        .map(str::parse)
        .collect::<std::result::Result<_, _>>()?;
    let [x, y, z] = v[..] else {
        return Err(format!("{text} is not X,Y,Z").into());
    };
    Ok(Point3D::new(x, y, z))
}

/// In a simulation whose lidar sees the points of the map. If there is no way, it may
/// `help` to take the map otherwise.
fn drive(
    navigator: &mut TerrainRecorder<Box<dyn Write>>,
    room: &Room,
    from: Point3D,
    to: Point3D,
    help: bool,
) -> Result<()> {
    if let Err(e) = navigator.set_goal(TerrainGoal::position(to.x, to.y, to.z)) {
        for why in navigator.map().why_not(from, to, &Default::default()) {
            println!("{why}");
        }
        return Err(e.into());
    }
    let dt = navigator.period();
    let limits = (3.0 * dt, 3.5 * dt);
    let (mut pose, mut z) = (Pose2D::new(from.x, from.y, 0.0), from.z);
    let (mut v, mut w, mut far, mut touched) = (0.0f64, 0.0f64, 0.0, 0);
    let (mut spent, mut longest) = (0.0, 0.0f64);
    let mut points = Vec::new();
    let mut waits = 0;
    for k in 0..(1500.0 / dt) as usize {
        let time = k as f64 * dt;
        let on = navigator
            .map()
            .surface_at(Point3D::new(pose.x, pose.y, z), 0.3);
        if let Some(id) = on {
            z = navigator.map().surfaces()[id].position.z;
        }
        let pitch = navigator.pitch();
        if k % 4 == 0 {
            let sensor = Point3D::new(pose.x, pose.y, z + SENSOR);
            points = room.seen_from(sensor, pose.yaw, pitch);
            navigator.observe_points(&PointScan {
                sensor,
                time,
                points: points.clone(),
            });
        }
        let begin = Instant::now();
        let position = Point3D::new(pose.x, pose.y, z);
        let update = navigator.update(&TerrainState {
            position,
            yaw: pose.yaw,
            linear: v,
            angular: w,
            time,
        });
        let took = begin.elapsed().as_secs_f64();
        spent += took;
        longest = longest.max(took);
        let over = matches!(
            update.status,
            NavigationStatus::Reached | NavigationStatus::Failed
        );
        waits += usize::from(update.status == NavigationStatus::WaitingForSensors);
        if waits > 100 {
            return Err("there is no ground at the start".into());
        }
        if k % 400 == 0 || over {
            println!(
                "{time:6.1} s  ({:6.2}, {:6.2}, {:5.2})  {v:.2} m/s  {far:5.1} m  {:?}, {} points",
                pose.x,
                pose.y,
                z,
                update.status,
                points.len()
            );
        }
        if over {
            println!(
                "{far:.0} m in {time:.0} s, {} other ways, {touched} steps in contact, {:.1} ms for each step and {:.0} ms for the longest",
                navigator.detours(),
                1e3 * spent / (k + 1) as f64,
                1e3 * longest
            );
            if update.status == NavigationStatus::Failed {
                let why = navigator.explain();
                println!("{why}");
                for fault in why.map.iter().filter(|_| help) {
                    println!("with that:");
                    navigator.set_ground(*fault.config())?;
                    drive(navigator, room, from, to, false)?;
                }
            }
            break;
        }
        v += (update.linear - v).clamp(-limits.0, limits.0);
        w += (update.angular - w).clamp(-limits.1, limits.1);
        pose = unicycle_step(pose, v * pitch.cos(), w, dt);
        far += v.abs() * dt;
        touched += usize::from(touches(room, &pose, z) && v.abs() > 0.05);
    }
    Ok(())
}

/// Whether there are points where the robot is, higher than its wheels get over.
fn touches(room: &Room, pose: &Pose2D, z: f64) -> bool {
    let steps = 3;
    (0..8).any(|k| {
        let a = f64::from(k) * std::f64::consts::FRAC_PI_4;
        (0..=steps).any(|h| {
            let up = 0.25 + (HEIGHT - 0.3) * f64::from(h) / f64::from(steps);
            let reach = RADIUS - 0.05;
            room.is_taken([pose.x + reach * a.cos(), pose.y + reach * a.sin(), z + up])
        })
    })
}

/// Along the way that the real robot drove: at each of its places the navigator is
/// shown what its lidar saw there, and has to go on to a place further along.
fn replay(mut navigator: TerrainNavigator, bytes: &[u8]) -> Result<()> {
    const AHEAD: f64 = 6.0;
    let mut scans = Vec::new();
    let mut at = 0;
    let mut take = |n: usize| {
        at += n;
        &bytes[at - n..at]
    };
    let total = u64::from_le_bytes(take(8).try_into()?);
    for _ in 0..total {
        let mut head = [0.0; 5];
        for v in &mut head {
            *v = f64::from_le_bytes(take(8).try_into()?);
        }
        let n = u64::from_le_bytes(take(8).try_into()?) as usize;
        let f = |b: &[u8]| f64::from(f32::from_le_bytes([b[0], b[1], b[2], b[3]]));
        let points: Vec<Point3D> = take(12 * n)
            .chunks_exact(12)
            .map(|b| Point3D::new(f(b), f(&b[4..]), f(&b[8..])))
            .collect();
        scans.push((head, points));
    }
    let (mut goal, mut goals, mut detours, mut before) = (0, 0, 0, 0);
    let mut counts = std::collections::BTreeMap::new();
    let (mut stands, mut moves) = (0, 0);
    let (mut places, mut wrong, mut on_map) = (0, 0, 0);
    let mut spent = 0.0;
    for (k, ([time, x, y, z, yaw], points)) in scans.iter().enumerate() {
        let here = Point3D::new(*x, *y, *z);
        let away = |n: usize| {
            let [_, a, b, c, _] = scans[n].0;
            ((a - x).powi(2) + (b - y).powi(2) + (c - z).powi(2)).sqrt()
        };
        if k == 0 || away(goal) < 3.0 && goal + 1 < scans.len() {
            detours += navigator.detours();
            before = 0;
            let mut n = goal;
            while n + 1 < scans.len() && (away(n) < AHEAD || !free(&navigator, scans[n].0)) {
                n += 1;
            }
            goal = n;
            let [_, a, b, c, _] = scans[n].0;
            if navigator.set_goal(TerrainGoal::position(a, b, c)).is_err() {
                println!("no place at ({a:.2}, {b:.2}, {c:.2})");
                break;
            }
            goals += 1;
        }
        let begin = Instant::now();
        // The lidar sits above the middle of the robot.
        navigator.observe_points(&PointScan {
            sensor: Point3D::new(*x, *y, z + 0.56),
            time: *time,
            points: points.clone(),
        });
        let (ahead, dt) = scans
            .get(k + 1)
            .map_or((0.0, 0.2), |n| (away(k + 1), n.0[0] - time));
        let update = navigator.update(&TerrainState {
            position: here,
            yaw: *yaw,
            linear: (ahead / dt).min(1.0),
            angular: 0.0,
            time: *time,
        });
        spent += begin.elapsed().as_secs_f64();
        // Where the robot itself was from 1 to 3 s later there was nothing.
        if let Some(seen) = navigator.navigator().map(|n| n.local_costmap()) {
            for later in scans.iter().skip(k + 5).take(11) {
                let [_, a, b, c, _] = later.0;
                let Some((cx, cy)) = seen.world_to_map(a, b) else {
                    continue;
                };
                let reach = (0.25 / seen.resolution()) as usize;
                let near = (cy.saturating_sub(reach)..=cy + reach)
                    .flat_map(|y| (cx.saturating_sub(reach)..=cx + reach).map(move |x| (x, y)));
                let map = navigator.map();
                let (mut shut, mut taken) = (false, false);
                for (x, y) in near.filter(|(x, y)| *x < seen.width() && *y < seen.height()) {
                    if seen.cost(x, y) != LETHAL_OBSTACLE {
                        continue;
                    }
                    let (a, b) = seen.map_to_world(x, y);
                    let ground = map.surface_at(Point3D::new(a, b, c), 0.3);
                    if ground.is_some_and(|id| map.surfaces()[id].to_edge > 0.1) {
                        taken = true;
                    } else {
                        shut = true;
                    }
                }
                on_map += usize::from(shut);
                places += 1;
                if taken {
                    wrong += 1;
                }
            }
        }
        *counts.entry(format!("{:?}", update.status)).or_insert(0) += 1;
        if update.linear.abs() + update.angular.abs() < 1e-3 {
            stands += 1;
        } else {
            moves += 1;
        }
        if navigator.detours() > before {
            before = navigator.detours();
            println!("{k}: another way at ({x:.2}, {y:.2}, {z:.2})");
        }
        if update.status == NavigationStatus::Failed {
            println!(
                "{k}: gave up at ({x:.2}, {y:.2}, {z:.2}): {}",
                navigator.explain()
            );
            goal = k;
        }
    }
    detours += navigator.detours();
    println!("ground that the robot then drove over was taken in {wrong} of {places} looks ahead, and shut on the map in {on_map}");
    println!(
        "{} scans, {goals} goals: commands in {moves}, none in {stands}; {counts:?}, {detours} other ways, {:.1} ms each",
        scans.len(),
        1e3 * spent / scans.len() as f64
    );
    Ok(())
}

fn free(navigator: &TerrainNavigator, [_, x, y, z, _]: [f64; 5]) -> bool {
    let map = navigator.map();
    map.surface_at(Point3D::new(x, y, z), 0.3)
        .is_some_and(|id| map.is_free(id))
}
