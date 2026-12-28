//! Same-problem benchmark against Nav2 and MoveIt.
//!
//! `export` writes a problem set and the matching ROS configuration, and
//! runs the RustRobotics planners on it. The ROS side (`scripts/parity/`)
//! runs Nav2 and MoveIt on the same files and writes its own results.
//! `compare` then scores every results file with the same metrics.
//!
//! ```bash
//! # 1. problems, ROS configs and our results
//! cargo run --release -p rust_robotics --example parity_benchmark -- export target/parity
//! # 2. on a ROS 2 Jazzy machine: see scripts/parity/README.md
//! # 3. score everything found in the directory
//! cargo run --release -p rust_robotics --example parity_benchmark -- compare target/parity
//! ```
//!
//! Options (after the directory): `--problems N` (Nav2 problems, default
//! 50), `--queries N` (MoveIt queries and pick and place tasks, default 30), `--repeats N` (timing
//! repeats, default 5), `--seed S` (another map and query set, default 0),
//! `--robot URDF`, `--packages FOLDER`, `--chain BASE,TIP` (another arm for the
//! MoveIt queries, with its meshes), `--scale S` (size of the table scene) and
//! `--voxels SIZE` (the table as two depth cameras see it, not as boxes),
//! `--jerk K` (limits on the jerk, K times those on the acceleration),
//! `--runs N` (closed-loop runs per kind, default 12), `--map FILE` (use a
//! 20 m piece of this PGM map, chosen by the seed, instead of a generated
//! office), `--servo` (only the servo tasks, as many as
//! `--queries`; for `compare` as well), `--tasks` (likewise those for a hand
//! with fingers, which need the Panda as `--robot`), `--task-failures` (such
//! tasks spoiled in one known way), `--failures` (likewise
//! motions that cannot be planned, and whether the reason is told),
//! `--constraint-failures` (likewise motions that have to keep a constraint, printed at
//! once and only for us), `--double-failures` (likewise, but each spoiled in two ways at
//! once), `--stranded`
//! (likewise drives that do not arrive), `--double-stranded` (drives with two things wrong at
//! once), `--double-task-failures` (likewise tasks), `--zones` (drives with places to keep
//! out of or to go slowly in), `--long` (robots that are not round),
//! `--long-people` (such robots among people). `replay DIR` compares costmaps on recorded scans. With no subcommand it runs `export` then `compare`.

use std::error::Error;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use nalgebra::{Isometry3, Point3, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::manipulation::collision::{PlanningScene, Shape, WorldObject};
use rust_robotics::manipulation::constrained::{
    ConstrainedRrtConnect, ConstrainedRrtConnectConfig, ToolConstraint,
};
use rust_robotics::manipulation::ik::IkConfig;
use rust_robotics::manipulation::planner::{path_length, RrtConnect, RrtConnectConfig};
use rust_robotics::manipulation::robot_model::RobotModel;
use rust_robotics::manipulation::sample_robots::ARM6_URDF;
use rust_robotics::manipulation::time_parameterization::{
    parameterize_collision_free, TimeParameterizationConfig,
};
use rust_robotics::manipulation::voxels::{VoxelMap, VoxelMapConfig, Voxels};
use rust_robotics::planning::costmap::{
    Costmap2D, CostmapPlanner, CostmapPlannerConfig, InflationLayer, InflationLayerConfig,
    LayeredCostmap, StaticLayer, StaticLayerConfig, INSCRIBED_INFLATED_OBSTACLE,
};
use serde_json::{json, Value};

#[path = "parity_support/constraint_failures.rs"]
mod constraint_failures;
#[path = "parity_support/control.rs"]
mod control;
#[path = "parity_support/double_failures.rs"]
mod double_failures;
#[path = "parity_support/double_stranded.rs"]
mod double_stranded;
#[path = "parity_support/failures.rs"]
mod failures;
#[path = "parity_support/long.rs"]
mod long;
#[path = "parity_support/long_people.rs"]
mod long_people;
#[path = "parity_support/navigation.rs"]
mod navigation;
#[path = "parity_support/pick_place.rs"]
mod pick_place;
#[path = "parity_support/replay.rs"]
mod replay;
#[path = "parity_support/servo.rs"]
mod servo;
#[path = "parity_support/stranded.rs"]
mod stranded;
#[path = "parity_support/task_failures.rs"]
mod task_failures;
#[path = "parity_support/tasks.rs"]
mod tasks;
#[path = "parity_support/zones.rs"]
mod zones;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

// ---------------------------------------------------------------- options

struct Options {
    dir: PathBuf,
    problems: usize,
    queries: usize,
    repeats: usize,
    seed: u64,
    only_servo: bool,
    only_tasks: bool,
    only_failures: bool,
    only_constraint_failures: bool,
    only_double_failures: bool,
    only_double_stranded: bool,
    only_task_failures: bool,
    only_double_task_failures: bool,
    only_stranded: bool,
    only_zones: bool,
    only_long: bool,
    only_long_people: bool,
    runs: usize,
    map: Option<PathBuf>,
    /// Arm to plan for.
    robot: Robot,
    /// Keep the tool pointing down on the whole way, give or take \[rad\].
    upright: Option<f64>,
}

fn parse_options(args: &[String]) -> Result<Options> {
    let mut options = Options {
        dir: PathBuf::from("target/parity"),
        problems: 50,
        queries: 30,
        repeats: 5,
        seed: 0,
        only_servo: false,
        only_tasks: false,
        only_failures: false,
        only_constraint_failures: false,
        only_double_failures: false,
        only_double_stranded: false,
        only_task_failures: false,
        only_double_task_failures: false,
        only_stranded: false,
        only_zones: false,
        only_long: false,
        only_long_people: false,
        runs: 12,
        map: None,
        upright: None,
        robot: Robot::default(),
    };
    let mut i = 0;
    while i < args.len() {
        let value = |i: usize| -> Result<usize> {
            Ok(args
                .get(i + 1)
                .ok_or_else(|| format!("{} needs a value", args[i]))?
                .parse()?)
        };
        match args[i].as_str() {
            "--problems" => {
                options.problems = value(i)?;
                i += 1;
            }
            "--queries" => {
                options.queries = value(i)?;
                i += 1;
            }
            "--repeats" => {
                options.repeats = value(i)?.max(1);
                i += 1;
            }
            "--runs" => {
                options.runs = value(i)?;
                i += 1;
            }
            "--upright" => {
                let degrees = args.get(i + 1).ok_or("--upright needs degrees")?;
                options.upright = Some(degrees.parse::<f64>()?.to_radians());
                i += 1;
            }
            "--robot" => {
                let file = args.get(i + 1).ok_or("--robot needs a URDF file")?;
                options.robot.urdf = Some(fs::canonicalize(file)?);
                i += 1;
            }
            "--packages" => {
                let folder = args.get(i + 1).ok_or("--packages needs a folder")?;
                options.robot.packages.clone_from(folder);
                i += 1;
            }
            "--chain" => {
                let ends = args.get(i + 1).and_then(|ends| ends.split_once(','));
                let (base, tip) = ends.ok_or("--chain needs BASE,TIP")?;
                (options.robot.base, options.robot.tip) = (base.into(), tip.into());
                i += 1;
            }
            "--scale" => {
                let scale = args.get(i + 1).ok_or("--scale needs a number")?;
                options.robot.scale = scale.parse()?;
                i += 1;
            }
            "--voxels" => {
                let size = args.get(i + 1).ok_or("--voxels needs a size")?;
                options.robot.voxels = Some(size.parse()?);
                i += 1;
            }
            "--servo" => options.only_servo = true,
            "--tasks" => options.only_tasks = true,
            "--failures" => options.only_failures = true,
            "--double-stranded" => options.only_double_stranded = true,
            "--double-failures" => options.only_double_failures = true,
            "--constraint-failures" => options.only_constraint_failures = true,
            "--double-task-failures" => options.only_double_task_failures = true,
            "--task-failures" => options.only_task_failures = true,
            "--stranded" => options.only_stranded = true,
            "--zones" => options.only_zones = true,
            "--long" => options.only_long = true,
            "--long-people" => options.only_long_people = true,
            "--jerk" => {
                let jerk = args.get(i + 1).ok_or("--jerk needs a number")?;
                options.robot.jerk = Some(jerk.parse()?);
                i += 1;
            }
            "--map" => {
                options.map = Some(args.get(i + 1).ok_or("--map needs a file")?.into());
                i += 1;
            }
            "--seed" => {
                options.seed = value(i)? as u64;
                i += 1;
            }
            other => options.dir = PathBuf::from(other),
        }
        i += 1;
    }
    Ok(options)
}

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("export") => export(&parse_options(&args[1..])?),
        Some("replay") => replay::replay(&parse_options(&args[1..])?.dir),
        Some("compare") => compare(&parse_options(&args[1..])?),
        _ => {
            let options = parse_options(&args)?;
            export(&options)?;
            compare(&options)
        }
    }
}

fn write(path: &Path, contents: impl AsRef<[u8]>) -> Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    fs::write(path, contents)?;
    Ok(())
}

/// The `results_*.json` files of a directory, sorted.
fn results_files(dir: &Path) -> Result<Vec<PathBuf>> {
    let mut files: Vec<_> = fs::read_dir(dir)?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| {
            p.file_name()
                .and_then(|f| f.to_str())
                .is_some_and(|f| f.starts_with("results_") && f.ends_with(".json"))
        })
        .collect();
    files.sort();
    Ok(files)
}

fn median(values: &[f64]) -> f64 {
    let mut v: Vec<f64> = values.iter().copied().filter(|x| x.is_finite()).collect();
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    let n = v.len();
    if n % 2 == 1 {
        v[n / 2]
    } else {
        0.5 * (v[n / 2 - 1] + v[n / 2])
    }
}

fn mean(values: &[f64]) -> f64 {
    if values.is_empty() {
        f64::NAN
    } else {
        values.iter().sum::<f64>() / values.len() as f64
    }
}

// ------------------------------------------------------------- Nav2 side

const RES: f64 = 0.05;
const SIZE: usize = 400; // 20 m x 20 m
const ROBOT_RADIUS: f64 = 0.22;

/// Office-like map: 4 x 4 rooms joined by 1 m doors, plus furniture.
/// Row-major, row 0 at y = 0.
fn office_map(seed: u64) -> Vec<bool> {
    let mut rng = StdRng::seed_from_u64(seed);
    let mut occ = vec![false; SIZE * SIZE];
    let fill = |occ: &mut Vec<bool>, x0: usize, y0: usize, x1: usize, y1: usize| {
        for y in y0.min(SIZE)..y1.min(SIZE) {
            for x in x0.min(SIZE)..x1.min(SIZE) {
                occ[y * SIZE + x] = true;
            }
        }
    };
    let cells = |m: f64| (m / RES).round() as usize;
    fill(&mut occ, 0, 0, SIZE, 2);
    fill(&mut occ, 0, SIZE - 2, SIZE, SIZE);
    fill(&mut occ, 0, 0, 2, SIZE);
    fill(&mut occ, SIZE - 2, 0, SIZE, SIZE);
    for k in 1..4 {
        let wall = cells(5.0 * k as f64);
        for room in 0..4 {
            let lo = cells(5.0 * room as f64);
            let hi = cells(5.0 * (room + 1) as f64);
            // Door of 1 m somewhere along this wall segment.
            let door: usize = rng.random_range(lo + 10..hi - 30);
            fill(&mut occ, wall - 1, lo, wall + 1, door);
            fill(&mut occ, wall - 1, door + 20, wall + 1, hi);
            let door: usize = rng.random_range(lo + 10..hi - 30);
            fill(&mut occ, lo, wall - 1, door, wall + 1);
            fill(&mut occ, door + 20, wall - 1, hi, wall + 1);
        }
    }
    for _ in 0..45 {
        let w = rng.random_range(6..20);
        let h = rng.random_range(6..20);
        let x = rng.random_range(4..SIZE - 4 - w);
        let y = rng.random_range(4..SIZE - 4 - h);
        fill(&mut occ, x, y, x + w, y + h);
    }
    occ
}

fn nav2_costmap(occ: &[bool]) -> Result<LayeredCostmap> {
    nav2_costmap_with(
        occ,
        InflationLayerConfig {
            inflation_radius: 0.55,
            cost_scaling_factor: 3.0,
            inscribed_radius: ROBOT_RADIUS,
            inflate_unknown: false,
        },
    )
}

fn nav2_costmap_with(occ: &[bool], inflation: InflationLayerConfig) -> Result<LayeredCostmap> {
    let occupancy: Vec<i8> = occ.iter().map(|&o| if o { 100 } else { 0 }).collect();
    let master = Costmap2D::new(SIZE, SIZE, RES, 0.0, 0.0, 0)?;
    let mut costmap = LayeredCostmap::new(master);
    costmap.add_layer(StaticLayer::from_occupancy_with_config(
        SIZE,
        SIZE,
        &occupancy,
        StaticLayerConfig {
            track_unknown_space: false,
            ..StaticLayerConfig::default()
        },
    )?)?;
    costmap.add_layer(InflationLayer::new(inflation)?)?;
    costmap.update_map(Pose2D::origin());
    Ok(costmap)
}

/// Traversable cells of the largest connected component.
fn largest_component(map: &Costmap2D) -> Vec<usize> {
    let free = |i: usize| map.data()[i] < INSCRIBED_INFLATED_OBSTACLE;
    // Largest 4-connected component.
    let mut label = vec![usize::MAX; SIZE * SIZE];
    let mut sizes = Vec::new();
    for seed_cell in 0..SIZE * SIZE {
        if !free(seed_cell) || label[seed_cell] != usize::MAX {
            continue;
        }
        let id = sizes.len();
        let mut stack = vec![seed_cell];
        label[seed_cell] = id;
        let mut size = 0;
        while let Some(c) = stack.pop() {
            size += 1;
            let (x, y) = (c % SIZE, c / SIZE);
            let mut push = |n: usize| {
                if free(n) && label[n] == usize::MAX {
                    label[n] = id;
                    stack.push(n);
                }
            };
            if x > 0 {
                push(c - 1);
            }
            if x + 1 < SIZE {
                push(c + 1);
            }
            if y > 0 {
                push(c - SIZE);
            }
            if y + 1 < SIZE {
                push(c + SIZE);
            }
        }
        sizes.push(size);
    }
    let main = (0..sizes.len()).max_by_key(|&i| sizes[i]).unwrap_or(0);
    (0..SIZE * SIZE).filter(|&c| label[c] == main).collect()
}

/// Random start/goal pairs on traversable cells of one connected
/// component, at least 5 m apart.
fn nav2_problems(map: &Costmap2D, count: usize, seed: u64) -> Vec<(Point2D, Point2D)> {
    let candidates = largest_component(map);
    let mut rng = StdRng::seed_from_u64(seed);
    let mut problems = Vec::new();
    while problems.len() < count {
        let a = candidates[rng.random_range(0..candidates.len())];
        let b = candidates[rng.random_range(0..candidates.len())];
        let (ax, ay) = map.map_to_world(a % SIZE, a / SIZE);
        let (bx, by) = map.map_to_world(b % SIZE, b / SIZE);
        if (ax - bx).hypot(ay - by) >= 5.0 {
            problems.push((Point2D::new(ax, ay), Point2D::new(bx, by)));
        }
    }
    problems
}

fn write_pgm(path: &Path, occ: &[bool]) -> Result<()> {
    let mut bytes = format!("P5\n{SIZE} {SIZE}\n255\n").into_bytes();
    for y in (0..SIZE).rev() {
        for x in 0..SIZE {
            bytes.push(if occ[y * SIZE + x] { 0 } else { 254 });
        }
    }
    write(path, bytes)
}

/// Width, height and pixels of a binary PGM, bottom row first.
fn read_any_pgm(path: &Path) -> Result<(usize, usize, Vec<u8>)> {
    let bytes = fs::read(path)?;
    // Header: P5, width, height, maxval, each separated by whitespace.
    let mut fields = Vec::new();
    let mut pos = 0;
    while fields.len() < 4 {
        while bytes[pos].is_ascii_whitespace() {
            pos += 1;
        }
        let start = pos;
        while !bytes[pos].is_ascii_whitespace() {
            pos += 1;
        }
        fields.push(String::from_utf8_lossy(&bytes[start..pos]).to_string());
    }
    pos += 1;
    let (w, h): (usize, usize) = (fields[1].parse()?, fields[2].parse()?);
    let pixels = bytes
        .get(pos..pos + w * h)
        .ok_or("the PGM file is too short")?;
    Ok((w, h, pixels.chunks(w).rev().flatten().copied().collect()))
}

fn read_pgm(path: &Path) -> Result<Vec<bool>> {
    let (w, h, pixels) = read_any_pgm(path)?;
    if w != SIZE || h != SIZE {
        return Err(format!("map is {w}x{h}, expected {SIZE}x{SIZE}").into());
    }
    Ok(pixels.iter().map(|&p| p < 128).collect())
}

/// A random 20 m x 20 m piece of a larger map with at least 60 m^2 of
/// connected room for the robot. Cells that are not known to be free count
/// as occupied.
fn map_piece(path: &Path, seed: u64) -> Result<Vec<bool>> {
    let (w, h, pixels) = read_any_pgm(path)?;
    let mut rng = StdRng::seed_from_u64(seed);
    for _ in 0..500 {
        let mut corner = |n: usize| {
            // May stick out where the map is smaller than the piece.
            let (a, b) = (0, n as i64 - SIZE as i64);
            rng.random_range(a.min(b)..=a.max(b))
        };
        let (x0, y0) = (corner(w), corner(h));
        let mut occ = vec![true; SIZE * SIZE];
        for (i, o) in occ.iter_mut().enumerate() {
            let (x, y) = (x0 + (i % SIZE) as i64, y0 + (i / SIZE) as i64);
            // The simulated laser sees a wall at the edge, so the map needs one.
            let edge = [0, SIZE - 1].contains(&(i % SIZE)) || [0, SIZE - 1].contains(&(i / SIZE));
            if !edge && (0..w as i64).contains(&x) && (0..h as i64).contains(&y) {
                *o = pixels[y as usize * w + x as usize] < 250;
            }
        }
        let room = largest_component(nav2_costmap(&occ)?.costmap()).len();
        if room as f64 * RES * RES >= 60.0 {
            return Ok(occ);
        }
    }
    Err("no piece of this map has enough connected free space".into())
}

const NAV2_PARAMS: &str = r#"# Nav2 parameters matching the RustRobotics side of the benchmark.
# Generated by `parity_benchmark export`; Jazzy parameter names.
map_server:
  ros__parameters:
    use_sim_time: false
planner_server:
  ros__parameters:
    expected_planner_frequency: 20.0
    planner_plugins: ["Smac2D", "NavFn"]
    Smac2D:
      plugin: "nav2_smac_planner::SmacPlanner2D"
      tolerance: 0.125
      downsample_costmap: false
      downsampling_factor: 1
      allow_unknown: true
      max_iterations: 1000000
      max_on_approach_iterations: 1000
      max_planning_time: 5.0
      cost_travel_multiplier: 2.0
      use_final_approach_orientation: false
    NavFn:
      plugin: "nav2_navfn_planner::NavfnPlanner"
      tolerance: 0.125
      use_astar: true
      allow_unknown: true
global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 1.0
      publish_frequency: 1.0
      global_frame: map
      robot_base_frame: base_link
      robot_radius: 0.22
      resolution: 0.05
      track_unknown_space: false
      always_send_full_costmap: true
      plugins: ["static_layer", "inflation_layer"]
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_subscribe_transient_local: true
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        inflation_radius: 0.55
        cost_scaling_factor: 3.0
"#;

fn export_nav2(dir: &Path, options: &Options) -> Result<()> {
    let dir = dir.join("nav2");
    let occ = match &options.map {
        Some(path) => map_piece(path, options.seed)?,
        None => office_map(42 + options.seed),
    };
    write_pgm(&dir.join("map.pgm"), &occ)?;
    write(
        &dir.join("map.yaml"),
        "image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
    )?;
    write(&dir.join("nav2_params.yaml"), NAV2_PARAMS)?;

    let costmap = nav2_costmap(&occ)?;
    let map = costmap.costmap();
    let problems = nav2_problems(map, options.problems, 7 + options.seed);
    let problem_json: Vec<Value> = problems
        .iter()
        .enumerate()
        .map(|(id, (s, g))| json!({"id": id, "start": [s.x, s.y], "goal": [g.x, g.y]}))
        .collect();
    write(
        &dir.join("problems.json"),
        serde_json::to_string_pretty(
            &json!({"frame": "map", "repeats": options.repeats, "problems": problem_json}),
        )?,
    )?;

    let mut planner = CostmapPlanner::new(CostmapPlannerConfig {
        cost_penalty: 2.0,
        allow_unknown: true,
        tolerance: 0.125,
        ..CostmapPlannerConfig::default()
    })?;
    let mut results = Vec::new();
    for (id, (start, goal)) in problems.iter().enumerate() {
        let mut times = Vec::new();
        let mut path = None;
        for _ in 0..options.repeats {
            let t = Instant::now();
            let plan = planner.plan(map, *start, *goal);
            times.push(t.elapsed().as_secs_f64() * 1e3);
            path = Some(plan);
        }
        let path = path.expect("at least one repeat");
        results.push(match path {
            Ok(path) => json!({
                "id": id,
                "success": true,
                "planning_time_ms": times,
                "path": path.points.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>(),
            }),
            Err(e) => json!({"id": id, "success": false, "planning_time_ms": times, "error": e.to_string()}),
        });
    }
    write(
        &dir.join("results_rust_costmap_astar.json"),
        serde_json::to_string_pretty(&json!({
            "kind": "nav2",
            "planner": "RustRobotics CostmapPlanner (cost_penalty 2.0)",
            "results": results,
        }))?,
    )?;
    println!(
        "nav2: {} problems on a {SIZE}x{SIZE} map -> {}",
        problems.len(),
        dir.display()
    );
    Ok(())
}

/// Exact squared Euclidean distance transform (in cells) to occupied cells.
fn distance_transform(occ: &[bool], w: usize, h: usize) -> Vec<f64> {
    let inf = 1e12;
    let mut grid: Vec<f64> = occ.iter().map(|&o| if o { 0.0 } else { inf }).collect();
    let mut f = vec![0.0; w.max(h)];
    let mut d = vec![0.0; w.max(h)];
    let mut v = vec![0usize; w.max(h)];
    let mut z = vec![0.0; w.max(h) + 1];
    let mut pass = |f: &[f64], d: &mut [f64], n: usize| {
        let mut k = 0;
        v[0] = 0;
        z[0] = f64::NEG_INFINITY;
        z[1] = f64::INFINITY;
        for q in 1..n {
            loop {
                let p = v[k];
                let s =
                    ((f[q] + (q * q) as f64) - (f[p] + (p * p) as f64)) / (2.0 * (q - p) as f64);
                if s <= z[k] && k > 0 {
                    k -= 1;
                    continue;
                }
                if s <= z[k] {
                    // k == 0: replace the only parabola.
                    v[0] = q;
                    z[1] = f64::INFINITY;
                    break;
                }
                k += 1;
                v[k] = q;
                z[k] = s;
                z[k + 1] = f64::INFINITY;
                break;
            }
        }
        k = 0;
        for (q, out) in d.iter_mut().enumerate().take(n) {
            while z[k + 1] < q as f64 {
                k += 1;
            }
            let p = v[k];
            *out = (q as f64 - p as f64).powi(2) + f[p];
        }
    };
    for x in 0..w {
        for y in 0..h {
            f[y] = grid[y * w + x];
        }
        pass(&f, &mut d, h);
        for y in 0..h {
            grid[y * w + x] = d[y];
        }
    }
    for y in 0..h {
        f[..w].copy_from_slice(&grid[y * w..(y + 1) * w]);
        pass(&f, &mut d, w);
        grid[y * w..(y + 1) * w].copy_from_slice(&d[..w]);
    }
    grid
}

struct Nav2Score {
    planner: String,
    solved: Vec<bool>,
    times: Vec<f64>,
    lengths: Vec<f64>,
    clearances: Vec<f64>,
}

fn score_nav2(dir: &Path) -> Result<Vec<Nav2Score>> {
    let dir = dir.join("nav2");
    let occ = read_pgm(&dir.join("map.pgm"))?;
    let edt = distance_transform(&occ, SIZE, SIZE);
    let problems: Value = serde_json::from_str(&fs::read_to_string(dir.join("problems.json"))?)?;
    let n = problems["problems"].as_array().map_or(0, Vec::len);
    let clearance = |x: f64, y: f64| -> f64 {
        let (cx, cy) = ((x / RES).floor(), (y / RES).floor());
        if cx < 0.0 || cy < 0.0 || cx >= SIZE as f64 || cy >= SIZE as f64 {
            return 0.0;
        }
        (edt[cy as usize * SIZE + cx as usize].sqrt() * RES - RES / 2.0).max(0.0)
    };
    let mut scores = Vec::new();
    let files = results_files(&dir)?;
    for file in files {
        let data: Value = serde_json::from_str(&fs::read_to_string(&file)?)?;
        let mut score = Nav2Score {
            planner: data["planner"].as_str().unwrap_or("?").to_string(),
            solved: vec![false; n],
            times: vec![f64::NAN; n],
            lengths: vec![f64::NAN; n],
            clearances: vec![f64::NAN; n],
        };
        for r in data["results"].as_array().into_iter().flatten() {
            let id = r["id"].as_u64().unwrap_or(u64::MAX) as usize;
            if id >= n {
                continue;
            }
            let times: Vec<f64> = r["planning_time_ms"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(Value::as_f64)
                .collect();
            score.times[id] = median(&times);
            let path: Vec<(f64, f64)> = r["path"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(|p| Some((p[0].as_f64()?, p[1].as_f64()?)))
                .collect();
            if !r["success"].as_bool().unwrap_or(false) || path.len() < 2 {
                continue;
            }
            score.solved[id] = true;
            let mut length = 0.0;
            let mut worst = f64::INFINITY;
            for w in path.windows(2) {
                let seg = (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1);
                length += seg;
                let steps = (seg / 0.01).ceil().max(1.0) as usize;
                for k in 0..=steps {
                    let t = k as f64 / steps as f64;
                    worst = worst.min(clearance(
                        w[0].0 + t * (w[1].0 - w[0].0),
                        w[0].1 + t * (w[1].1 - w[0].1),
                    ));
                }
            }
            score.lengths[id] = length;
            score.clearances[id] = worst;
        }
        scores.push(score);
    }
    Ok(scores)
}

// ----------------------------------------------------------- MoveIt side

const HOME: [f64; 6] = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];

fn table_objects() -> Vec<(&'static str, [f64; 3], [f64; 3])> {
    // (name, half extents, centre)
    vec![
        ("floor", [2.0, 2.0, 0.01], [0.0, 0.0, -0.01]),
        ("table", [0.2, 0.6, 0.1], [0.55, 0.0, 0.1]),
        ("divider", [0.2, 0.02, 0.2], [0.55, 0.0, 0.4]),
    ]
}

/// An arm to plan for: the sample arm, or one from a file.
#[derive(Clone)]
struct Robot {
    urdf: Option<PathBuf>,
    /// Folder of the ROS packages that its meshes are in.
    packages: String,
    base: String,
    tip: String,
    /// Size of the scene.
    scale: f64,
    /// Size of the voxels if the table is only known from cameras \[m\].
    voxels: Option<f64>,
    /// Limit on the jerk of each joint over that on its acceleration \[1/s\].
    jerk: Option<f64>,
}

impl Default for Robot {
    fn default() -> Self {
        Self {
            urdf: None,
            packages: "/opt/ros/jazzy/share".into(),
            base: "base_link".into(),
            tip: "tool0".into(),
            scale: 1.0,
            voxels: None,
            jerk: None,
        }
    }
}

impl Robot {
    fn to_json(&self) -> Value {
        json!({"urdf": self.urdf, "packages": self.packages, "base": self.base,
               "tip": self.tip, "scale": self.scale, "voxels": self.voxels, "jerk": self.jerk})
    }

    fn from_json(value: &Value) -> Self {
        let text = |key: &str| value[key].as_str().unwrap_or_default().to_string();
        Self {
            urdf: value["urdf"].as_str().map(PathBuf::from),
            packages: text("packages"),
            base: text("base"),
            tip: text("tip"),
            scale: value["scale"].as_f64().unwrap_or(1.0),
            voxels: value["voxels"].as_f64(),
            jerk: value["jerk"].as_f64(),
        }
    }

    fn objects(&self) -> Vec<(&'static str, [f64; 3], [f64; 3])> {
        let sized = |v: [f64; 3]| v.map(|v| v * self.scale);
        let objects = table_objects().into_iter();
        // The floor stays, as the base stands on it.
        objects
            .filter(|(name, ..)| self.voxels.is_none() || *name == "floor")
            .map(|(name, half, at)| (name, sized(half), sized(at)))
            .collect()
    }

    /// The table scene from two depth cameras of 160 x 120 pixels, one on
    /// either side of it.
    fn seen(&self, size: f64) -> Result<Voxels> {
        let sized = |v: [f64; 3]| Vector3::from(v) * self.scale;
        let boxes: Vec<_> = table_objects()
            .into_iter()
            .map(|(_, half, at)| (sized(half), sized(at)))
            .collect();
        let mut map = VoxelMap::new(VoxelMapConfig {
            size,
            max_range: 10.0,
            ..VoxelMapConfig::default()
        })?;
        for side in [-1.0, 1.0] {
            let eye = sized([0.2, 1.2 * side, 1.2]);
            let ahead = (sized([0.55, 0.0, 0.2]) - eye).normalize();
            let right = ahead.cross(&Vector3::z()).normalize();
            let up = right.cross(&ahead);
            let mut points = Vec::new();
            for row in -60..60 {
                for column in -80..80 {
                    let (u, v) = (f64::from(column) / 80.0, f64::from(row) / 80.0);
                    let way = ahead + right * u + up * v;
                    let far = boxes.iter().filter_map(|(half, at)| {
                        let (a, b) = ((at - half - eye), (at + half - eye));
                        let (a, b) = (a.component_div(&way), b.component_div(&way));
                        let (enter, leave) = (a.inf(&b).max(), a.sup(&b).min());
                        (enter > 0.0 && enter <= leave).then_some(enter)
                    });
                    let far = far.fold(f64::INFINITY, f64::min);
                    if far.is_finite() {
                        points.push(Point3::from(eye + way * far));
                    }
                }
            }
            // What is on the floor is known.
            points.retain(|p| p.z > size / 2.0);
            map.add_scan(&eye.into(), &points, &[]);
        }
        Ok(map.voxels())
    }

    /// The arm scene shared with MoveIt: no padding, base bolted to the floor,
    /// collision matrix sampled with a fixed seed (exported as the SRDF).
    fn scene(&self) -> Result<PlanningScene> {
        let mut scene = self.bare_scene()?;
        for link in bolted(&scene) {
            scene.allow_object_collision(&link, "floor")?;
        }
        scene.generate_collision_matrix(10_000, 0.95, 1);
        Ok(scene)
    }

    /// The same with nothing allowed to touch.
    fn bare_scene(&self) -> Result<PlanningScene> {
        let model = match &self.urdf {
            Some(file) => RobotModel::from_urdf_file(file, &[&self.packages])?,
            None => RobotModel::from_urdf_str(ARM6_URDF)?,
        };
        let mut chain = model.chain(&self.base, &self.tip)?;
        if let Some(jerk) = self.jerk {
            let joints = chain.joints().iter();
            let limits: Vec<f64> = joints.map(|j| j.max_acceleration * jerk).collect();
            chain.set_jerk_limits(&limits)?;
        }
        let mut scene = PlanningScene::new(chain);
        for (name, half, at) in self.objects() {
            scene.add_object(WorldObject::new(
                name,
                Shape::Box {
                    half_extents: Vector3::from(half),
                },
                Isometry3::translation(at[0], at[1], at[2]),
            ));
        }
        if let Some(size) = self.voxels {
            let seen = Shape::Voxels(self.seen(size)?.into());
            scene.add_object(WorldObject::new("seen", seen, Isometry3::identity()));
        }
        Ok(scene)
    }
}

/// The links that no joint moves.
fn bolted(scene: &PlanningScene) -> Vec<String> {
    let chain = scene.chain();
    let at = |q: f64| chain.link_poses(&vec![q; chain.dof()]);
    let poses = at(0.0).into_iter().zip(at(0.1));
    let still = poses.zip(chain.link_names()).filter(|((a, b), _)| a == b);
    still.map(|(_, name)| name.clone()).collect()
}

fn arm_scene() -> Result<PlanningScene> {
    Robot::default().scene()
}

/// States to compare the collision checks on.
fn random_states(scene: &PlanningScene, count: usize) -> Vec<Vec<f64>> {
    let mut rng = StdRng::seed_from_u64(5);
    let joints = scene.chain().joints();
    let mut draw = || {
        let one = joints.iter();
        one.map(|j| rng.random_range(j.lower..=j.upper)).collect()
    };
    (0..count).map(|_| draw()).collect()
}

struct Query {
    start: Vec<f64>,
    goal: Isometry3<f64>,
    reference: Vec<f64>,
}

/// Pose goals reachable by construction: tool poses of random valid
/// configurations with the tool above the table, each starting where the
/// previous one ended.
///
/// With `upright` the tool points down in all of them.
fn arm_queries(
    scene: &PlanningScene,
    robot: &Robot,
    count: usize,
    seed: u64,
    upright: bool,
) -> Result<Vec<Query>> {
    let config = ConstrainedRrtConnectConfig::default();
    let down = ConstrainedRrtConnect::new(scene, vec![tool_down(1e-3)], config)?;
    let chain = scene.chain();
    let mut rng = StdRng::seed_from_u64(seed);
    // Neighbouring links of some arms are never 3 cm apart.
    let clear = if robot.urdf.is_some() { 0.01 } else { 0.03 };
    let mut queries = Vec::new();
    let mut start = HOME.to_vec();
    if chain.dof() != HOME.len() || !scene.is_state_valid(&start) {
        start = random_states(scene, 1000)
            .into_iter()
            .find(|q| scene.is_state_valid(q))
            .ok_or("no valid state")?;
    }
    if upright {
        start = down.project(&start).ok_or("no upright home")?;
    }
    while queries.len() < count {
        let q: Vec<f64> = chain
            .joints()
            .iter()
            .map(|j| rng.random_range(j.lower * 0.9..j.upper * 0.9))
            .collect();
        let q = match upright {
            true => match down.project(&q) {
                Some(q) => q,
                None => continue,
            },
            false => q,
        };
        let pose = chain.forward_kinematics(&q);
        if !scene.is_state_valid(&q)
            || pose.translation.z < 0.3 * robot.scale
            || scene.min_distance(&q) < clear
        {
            continue;
        }
        queries.push(Query {
            start: start.clone(),
            goal: pose,
            reference: q.clone(),
        });
        start = q;
    }
    Ok(queries)
}

/// IK solutions tried when the tool has to stay upright.
const GOALS: usize = 16;

fn tool_down(tolerance: f64) -> ToolConstraint {
    ToolConstraint::Axis {
        axis: Vector3::z(),
        direction: -Vector3::z(),
        tolerance,
    }
}

fn srdf(scene: &PlanningScene, robot: &Robot, name: &str) -> String {
    let mut out = String::from(
        "<?xml version=\"1.0\"?>\n<robot name=\"NAME\">\n  <group name=\"arm\">\n    <chain base_link=\"BASE\" tip_link=\"TIP\"/>\n  </group>\n",
    )
    .replace("NAME", name)
    .replace("BASE", &robot.base)
    .replace("TIP", &robot.tip);
    // Links that move together are one here; MoveIt sees each of them.
    let chain = scene.chain();
    let together = |name: &str| {
        let index = chain.link_index(name).unwrap_or(0);
        chain.shaped_links(index).to_vec()
    };
    let mut disable = |a: &str, b: &str, reason: &str| {
        out.push_str(&format!(
            "  <disable_collisions link1=\"{a}\" link2=\"{b}\" reason=\"{reason}\"/>\n"
        ));
    };
    for (a, b, reason) in scene.disabled_pairs() {
        for a in together(&a) {
            for b in together(&b) {
                disable(&a, &b, &format!("{reason:?}"));
            }
        }
    }
    for name in chain.link_names() {
        let links = together(name);
        for (k, a) in links.iter().enumerate() {
            for b in &links[k + 1..] {
                disable(a, b, "Adjacent");
            }
        }
    }
    out.push_str("</robot>\n");
    out
}

fn export_moveit(dir: &Path, options: &Options) -> Result<()> {
    let dir = dir.join("moveit");
    let robot = &options.robot;
    let scene = robot.scene()?;
    let chain = scene.chain();
    let urdf = match &robot.urdf {
        Some(file) => fs::read_to_string(file)?,
        None => ARM6_URDF.to_string(),
    };
    let name = RobotModel::from_urdf_str(&urdf)?.name;
    write(&dir.join("arm6.srdf"), srdf(&scene, robot, &name))?;
    write(&dir.join("arm6.urdf"), urdf)?;
    write(
        &dir.join("kinematics.yaml"),
        "arm:\n  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin\n  kinematics_solver_search_resolution: 0.005\n  kinematics_solver_timeout: 0.05\n",
    )?;
    let mut limits = String::from("default_velocity_scaling_factor: 1.0\ndefault_acceleration_scaling_factor: 1.0\njoint_limits:\n");
    for j in chain.joints() {
        limits.push_str(&format!(
            "  {}:\n    has_velocity_limits: true\n    max_velocity: {:?}\n    has_acceleration_limits: true\n    max_acceleration: {:?}\n",
            j.name, j.max_velocity, j.max_acceleration
        ));
        if j.max_jerk.is_finite() {
            limits.push_str(&format!(
                "    has_jerk_limits: true\n    max_jerk: {:?}\n",
                j.max_jerk
            ));
        }
    }
    write(&dir.join("joint_limits.yaml"), limits)?;

    let bolted = bolted(&scene);
    let bolted = bolted.iter().filter_map(|name| chain.link_index(name));
    let bolted = bolted.flat_map(|index| chain.shaped_links(index));
    let allowed: Vec<_> = bolted.map(|link| [link, "floor"]).collect();
    let objects: Vec<Value> = robot.objects()
        .iter()
        .map(|(name, half, at)| {
            json!({"name": name, "type": "box", "size": [2.0 * half[0], 2.0 * half[1], 2.0 * half[2]],
                   "position": at, "orientation_xyzw": [0.0, 0.0, 0.0, 1.0]})
        })
        .collect();
    let voxels = match robot.voxels {
        Some(size) => {
            let centres = robot.seen(size)?;
            let centres: Vec<_> = centres.centres().map(|p| [p.x, p.y, p.z]).collect();
            json!({"size": size, "centres": centres})
        }
        None => Value::Null,
    };
    write(
        &dir.join("scene.json"),
        serde_json::to_string_pretty(&json!({
            "frame": robot.base,
            "voxels": voxels,
            "robot": robot.to_json(),
            "objects": objects,
            "allowed_collisions": allowed,
            "padding": 0.0,
        }))?,
    )?;

    let states = random_states(&scene, 5000);
    let t = Instant::now();
    let valid: Vec<bool> = states.iter().map(|q| scene.is_state_valid(q)).collect();
    let each_us = t.elapsed().as_secs_f64() * 1e6 / states.len() as f64;
    write(
        &dir.join("states.json"),
        serde_json::to_string(&json!({"states": states, "valid": valid, "each_us": each_us}))?,
    )?;

    let queries = arm_queries(
        &scene,
        robot,
        options.queries,
        11 + options.seed,
        options.upright.is_some(),
    )?;
    let query_json: Vec<Value> = queries
        .iter()
        .enumerate()
        .map(|(id, q)| {
            let t = q.goal.translation.vector;
            let r = q.goal.rotation.coords; // (i, j, k, w)
            json!({"id": id, "start": q.start, "goal_link": robot.tip,
                   "goal_position": [t.x, t.y, t.z], "goal_orientation_xyzw": [r.x, r.y, r.z, r.w],
                   "reference_goal_joints": q.reference})
        })
        .collect();
    let joint_names: Vec<&str> = chain.joints().iter().map(|j| j.name.as_str()).collect();
    write(
        &dir.join("queries.json"),
        serde_json::to_string_pretty(&json!({
            "group": "arm",
            "joint_names": joint_names,
            "repeats": options.repeats,
            "position_tolerance": 1e-3,
            "orientation_tolerance": 1e-2,
            "upright_tolerance": options.upright,
            "queries": query_json,
        }))?,
    )?;

    let mut results = Vec::new();
    for (id, query) in queries.iter().enumerate() {
        let mut times = Vec::new();
        let mut outcome = None;
        for repeat in 0..options.repeats {
            if let Some(tolerance) = options.upright {
                let t = Instant::now();
                let seed = repeat as u64;
                let config = ConstrainedRrtConnectConfig {
                    seed,
                    ..Default::default()
                };
                let ik = IkConfig {
                    seed,
                    ..Default::default()
                };
                let planned =
                    ConstrainedRrtConnect::new(&scene, vec![tool_down(tolerance)], config)
                        .and_then(|planner| {
                            let (path, _) =
                                planner.plan_to_pose(&query.start, &query.goal, &ik, GOALS)?;
                            Ok(planner.parameterize(&path, &Default::default())?.0)
                        });
                times.push(t.elapsed().as_secs_f64() * 1e3);
                if repeat == 0 {
                    outcome = Some(planned);
                }
                continue;
            }
            let t = Instant::now();
            let planned = RrtConnect::new(
                &scene,
                RrtConnectConfig {
                    seed: repeat as u64,
                    ..RrtConnectConfig::default()
                },
            )
            .and_then(|planner| {
                let (path, _) = planner.plan_to_pose(
                    &query.start,
                    &query.goal,
                    &IkConfig {
                        seed: repeat as u64,
                        ..IkConfig::default()
                    },
                    4,
                )?;
                let (trajectory, _) = parameterize_collision_free(
                    &scene,
                    &path,
                    &TimeParameterizationConfig::default(),
                )?;
                Ok(trajectory)
            });
            times.push(t.elapsed().as_secs_f64() * 1e3);
            if repeat == 0 {
                outcome = Some(planned);
            }
        }
        results.push(match outcome.expect("at least one repeat") {
            Ok(trajectory) => json!({
                "id": id, "success": true, "planning_time_ms": times,
                "times": trajectory.times, "positions": trajectory.positions,
                "velocities": trajectory.velocities, "accelerations": trajectory.accelerations,
            }),
            Err(e) => json!({"id": id, "success": false, "planning_time_ms": times, "error": e.to_string()}),
        });
    }
    write(
        &dir.join("results_rust_rrtconnect_toppra.json"),
        serde_json::to_string_pretty(&json!({
            "kind": "moveit",
            "planner": "RustRobotics IK + RRT-Connect + TOPP-RA",
            "results": results,
        }))?,
    )?;
    println!("moveit: {} queries -> {}", queries.len(), dir.display());
    Ok(())
}

/// Do both find the same states free?
fn compare_states(dir: &Path) -> Result<String> {
    let Ok(theirs) = fs::read_to_string(dir.join("states_moveit.json")) else {
        return Ok(String::new());
    };
    let theirs: Value = serde_json::from_str(&theirs)?;
    let ours: Value = serde_json::from_str(&fs::read_to_string(dir.join("states.json"))?)?;
    let flags = |v: &Value| -> Vec<bool> {
        let flags = v["valid"].as_array().into_iter().flatten();
        flags.filter_map(Value::as_bool).collect()
    };
    let (a, b) = (flags(&ours), flags(&theirs));
    let count = |x: bool, y: bool| {
        a.iter()
            .zip(&b)
            .filter(|&(&a, &b)| (a, b) == (x, y))
            .count()
    };
    Ok(format!(
        "\nCollision checks of {} random states: {} free and {} touching for both, {} only free here, {} only free for MoveIt; {:.1} us each here, {:.1} us for MoveIt\n",
        a.len(),
        count(true, true),
        count(false, false),
        count(true, false),
        count(false, true),
        ours["each_us"].as_f64().unwrap_or(f64::NAN),
        theirs["each_us"].as_f64().unwrap_or(f64::NAN),
    ))
}

struct ArmScore {
    planner: String,
    solved: Vec<bool>,
    times: Vec<f64>,
    durations: Vec<f64>,
    lengths: Vec<f64>,
    clearances: Vec<f64>,
    goal_errors: Vec<f64>,
    tilts: Vec<f64>,
    worst_v_ratio: f64,
    worst_a_ratio: f64,
    /// Largest jerk between two samples over its limit.
    jerks: Vec<f64>,
    /// Largest acceleration in the first or last sample over its limit.
    jolts: Vec<f64>,
}

fn score_moveit(dir: &Path) -> Result<Vec<ArmScore>> {
    let dir = dir.join("moveit");
    let spec: Value = serde_json::from_str(&fs::read_to_string(dir.join("scene.json"))?)?;
    let scene = Robot::from_json(&spec["robot"]).scene()?;
    let chain = scene.chain();
    let queries: Value = serde_json::from_str(&fs::read_to_string(dir.join("queries.json"))?)?;
    let query_list = queries["queries"].as_array().cloned().unwrap_or_default();
    let n = query_list.len();
    let v_max: Vec<f64> = chain.joints().iter().map(|j| j.max_velocity).collect();
    let a_max: Vec<f64> = chain.joints().iter().map(|j| j.max_acceleration).collect();
    let j_max: Vec<f64> = chain.joints().iter().map(|j| j.max_jerk).collect();
    let rows = |v: &Value| -> Vec<Vec<f64>> {
        v.as_array()
            .into_iter()
            .flatten()
            .map(|row| {
                row.as_array()
                    .into_iter()
                    .flatten()
                    .filter_map(Value::as_f64)
                    .collect()
            })
            .collect()
    };
    let files = results_files(&dir)?;
    let mut scores = Vec::new();
    for file in files {
        let data: Value = serde_json::from_str(&fs::read_to_string(&file)?)?;
        let mut score = ArmScore {
            planner: data["planner"].as_str().unwrap_or("?").to_string(),
            solved: vec![false; n],
            times: vec![f64::NAN; n],
            durations: vec![f64::NAN; n],
            lengths: vec![f64::NAN; n],
            clearances: vec![f64::NAN; n],
            goal_errors: vec![f64::NAN; n],
            tilts: vec![f64::NAN; n],
            worst_v_ratio: 0.0,
            worst_a_ratio: 0.0,
            jerks: vec![f64::NAN; n],
            jolts: vec![f64::NAN; n],
        };
        for r in data["results"].as_array().into_iter().flatten() {
            let id = r["id"].as_u64().unwrap_or(u64::MAX) as usize;
            if id >= n {
                continue;
            }
            let times: Vec<f64> = r["planning_time_ms"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(Value::as_f64)
                .collect();
            score.times[id] = median(&times);
            let positions = rows(&r["positions"]);
            if !r["success"].as_bool().unwrap_or(false)
                || positions.is_empty()
                || positions.iter().any(|q| q.len() != chain.dof())
            {
                continue;
            }
            score.solved[id] = true;
            score.durations[id] = r["times"]
                .as_array()
                .and_then(|t| t.last())
                .and_then(Value::as_f64)
                .unwrap_or(f64::NAN);
            score.lengths[id] = path_length(&positions);
            let times: Vec<f64> = r["times"]
                .as_array()
                .map(|t| t.iter().filter_map(Value::as_f64).collect())
                .unwrap_or_default();
            let accelerations = rows(&r["accelerations"]);
            if times.len() == accelerations.len()
                && accelerations.iter().all(|a| a.len() == chain.dof())
            {
                let mut worst = 0.0f64;
                for k in 1..times.len() {
                    let change = accelerations[k].iter().zip(&accelerations[k - 1]);
                    for ((new, old), most) in change.zip(&j_max) {
                        let jerk = (new - old).abs() / (times[k] - times[k - 1]);
                        worst = worst.max(jerk / most);
                    }
                }
                score.jerks[id] = worst;
                let ends = accelerations.iter().take(1).chain(accelerations.last());
                let ends = ends.flat_map(|a| a.iter().zip(&a_max));
                score.jolts[id] = ends.map(|(a, most)| a.abs() / most).fold(0.0, f64::max);
            }
            // Clearance along the trajectory, with straight joint motions
            // between samples checked every 0.01 rad.
            let mut worst = f64::INFINITY;
            let mut tilt = 0.0f64;
            for w in positions.windows(2) {
                let span = w[0]
                    .iter()
                    .zip(&w[1])
                    .map(|(a, b)| (a - b).abs())
                    .fold(0.0, f64::max);
                let steps = (span / 0.01).ceil().max(1.0) as usize;
                for k in 0..=steps {
                    let t = k as f64 / steps as f64;
                    let q: Vec<f64> = w[0]
                        .iter()
                        .zip(&w[1])
                        .map(|(a, b)| a + t * (b - a))
                        .collect();
                    worst = worst.min(scene.min_distance(&q));
                    tilt = tilt.max(tool_down(1.0).usage(&chain.forward_kinematics(&q)));
                }
            }
            score.clearances[id] = worst;
            score.tilts[id] = tilt;
            let q = &query_list[id];
            let target = nalgebra::Translation3::new(
                q["goal_position"][0].as_f64().unwrap_or(0.0),
                q["goal_position"][1].as_f64().unwrap_or(0.0),
                q["goal_position"][2].as_f64().unwrap_or(0.0),
            );
            let reached = chain.forward_kinematics(positions.last().expect("non-empty"));
            score.goal_errors[id] = (reached.translation.vector - target.vector).norm();
            for (v, a) in rows(&r["velocities"])
                .iter()
                .zip(rows(&r["accelerations"]).iter())
            {
                for j in 0..v.len().min(a.len()).min(chain.dof()) {
                    score.worst_v_ratio = score.worst_v_ratio.max(v[j].abs() / v_max[j]);
                    score.worst_a_ratio = score.worst_a_ratio.max(a[j].abs() / a_max[j]);
                }
            }
        }
        scores.push(score);
    }
    Ok(scores)
}

// ----------------------------------------------------------------- report

fn export(options: &Options) -> Result<()> {
    if options.only_tasks {
        export_moveit(&options.dir, options)?;
        return tasks::export(
            &options.dir,
            &options.robot,
            options.queries,
            options.repeats,
            options.seed,
        );
    }
    if options.only_long_people {
        return long_people::export(&options.dir, options.queries, options.seed);
    }
    if options.only_long {
        return long::export(&options.dir, options.queries, options.seed);
    }
    if options.only_zones {
        return zones::export(&options.dir, options.queries, options.seed);
    }
    if options.only_stranded {
        return stranded::export(&options.dir, options.queries, options.seed);
    }
    if options.only_double_stranded {
        return double_stranded::run_all(&options.dir, options.queries, options.seed);
    }
    if options.only_double_task_failures {
        export_moveit(&options.dir, options)?;
        return task_failures::run_double(
            &options.dir,
            &options.robot,
            options.queries,
            options.seed,
        );
    }
    if options.only_double_failures {
        return double_failures::run(&options.robot, options.queries, options.seed);
    }
    if options.only_constraint_failures {
        return constraint_failures::run(&options.robot, options.queries, options.seed);
    }
    if options.only_failures {
        export_moveit(&options.dir, options)?;
        return failures::export(&options.dir, &options.robot, options.queries, options.seed);
    }
    if options.only_task_failures {
        export_moveit(&options.dir, options)?;
        return task_failures::export(&options.dir, &options.robot, options.queries, options.seed);
    }
    if let (true, Some(tilt)) = (options.only_servo, options.upright) {
        let dir = options.dir.join("servo_upright");
        let (count, seed) = (options.queries, options.seed);
        return servo::export_goals(&dir, &options.robot, count, seed, Some(tilt));
    }
    if options.only_servo {
        return servo::export(&options.dir, &options.robot, options.queries, options.seed);
    }
    export_nav2(&options.dir, options)?;
    control::export(&options.dir, options.runs, options.seed)?;
    navigation::export(&options.dir, options.runs, options.seed)?;
    export_moveit(&options.dir, options)?;
    let (count, repeats) = (options.queries, options.repeats);
    pick_place::export(&options.dir, count, repeats, options.seed)?;
    servo::export(&options.dir, &options.robot, count, options.seed)?;
    tasks::export(&options.dir, &options.robot, count, repeats, options.seed)?;
    write(
        &options.dir.join("README.txt"),
        "Generated by `cargo run -p rust_robotics --example parity_benchmark -- export`.\nSee scripts/parity/README.md for running Nav2 and MoveIt on these files.\n",
    )?;
    Ok(())
}

fn common<'a>(solved: impl Iterator<Item = &'a Vec<bool>>, n: usize) -> Vec<bool> {
    let mut all = vec![true; n];
    for s in solved {
        for (a, &b) in all.iter_mut().zip(s) {
            *a &= b;
        }
    }
    all
}

fn pick(values: &[f64], mask: &[bool]) -> Vec<f64> {
    values
        .iter()
        .zip(mask)
        .filter(|(v, &m)| m && v.is_finite())
        .map(|(v, _)| *v)
        .collect()
}

fn compare(options: &Options) -> Result<()> {
    let dir = &options.dir;
    if options.only_tasks {
        println!("{}", tasks::compare(dir)?);
        return Ok(());
    }
    if options.only_long_people {
        println!("{}", long_people::compare(dir)?);
        return Ok(());
    }
    if options.only_long {
        println!("{}", long::compare(dir)?);
        return Ok(());
    }
    if options.only_zones {
        println!("{}", zones::compare(dir)?);
        return Ok(());
    }
    if options.only_stranded {
        println!("{}", stranded::compare(dir)?);
        return Ok(());
    }
    if options.only_failures {
        println!("{}", failures::compare(dir)?);
        return Ok(());
    }
    for (only, folder, title, kinds) in [
        (
            options.only_double_stranded,
            "double_stranded",
            "Why a robot does not arrive, with two things wrong",
            &stranded::KINDS[..],
        ),
        (
            options.only_double_task_failures,
            "double_task_failures",
            "Why a task cannot be planned, with two things wrong",
            &task_failures::KINDS[..],
        ),
    ] {
        if only {
            println!(
                "{}",
                double_stranded::compare(&dir.join(folder), title, kinds)?
            );
            return Ok(());
        }
    }
    if options.only_task_failures {
        println!("{}", task_failures::compare(dir)?);
        return Ok(());
    }
    if options.only_servo {
        println!("{}", servo::compare(dir)?);
        return Ok(());
    }
    let mut report = String::from("# Parity benchmark\n\n");
    report.push_str("Metrics are computed by `parity_benchmark compare` for every results file alike. Lengths, durations and clearances are averaged over the problems that *every* listed planner solved.\n\n");

    let nav2 = score_nav2(dir)?;
    if let Some(first) = nav2.first() {
        let n = first.solved.len();
        let mask = common(nav2.iter().map(|s| &s.solved), n);
        let shared = mask.iter().filter(|&&m| m).count();
        report.push_str(&format!(
            "## Nav2 global planning ({n} problems, {shared} solved by all)\n\n| Planner | Solved | Median plan time [ms] | Mean length [m] | Mean min clearance [m] | Worst min clearance [m] |\n|---|---|---|---|---|---|\n"
        ));
        for s in &nav2 {
            let all = vec![true; n];
            let clear = pick(&s.clearances, &mask);
            report.push_str(&format!(
                "| {} | {}/{n} | {:.2} | {:.2} | {:.3} | {:.3} |\n",
                s.planner,
                s.solved.iter().filter(|&&b| b).count(),
                median(&pick(&s.times, &all)),
                mean(&pick(&s.lengths, &mask)),
                mean(&clear),
                clear.iter().copied().fold(f64::INFINITY, f64::min),
            ));
        }
        report.push('\n');
    }

    report.push_str(&control::compare(dir)?);
    report.push_str(&navigation::compare(dir)?);

    let arm = score_moveit(dir)?;
    if let Some(first) = arm.first() {
        let n = first.solved.len();
        let mask = common(arm.iter().map(|s| &s.solved), n);
        let shared = mask.iter().filter(|&&m| m).count();
        report.push_str(&format!(
            "## Arm motion planning ({n} pose queries, {shared} solved by all)\n\n| Planner | Solved | Median plan time [ms] | Mean duration [s] | Mean joint path [rad] | Worst clearance [m] | Touching | Max goal error [mm] | Peak v/v_max | Peak a/a_max |\n|---|---|---|---|---|---|---|---|---|---|\n"
        ));
        for s in &arm {
            let all = vec![true; n];
            report.push_str(&format!(
                "| {} | {}/{n} | {:.1} | {:.3} | {:.2} | {:.4} | {} | {:.2} | {:.3} | {:.3} |\n",
                s.planner,
                s.solved.iter().filter(|&&b| b).count(),
                median(&pick(&s.times, &all)),
                mean(&pick(&s.durations, &mask)),
                mean(&pick(&s.lengths, &mask)),
                pick(&s.clearances, &mask)
                    .iter()
                    .copied()
                    .fold(f64::INFINITY, f64::min),
                s.clearances.iter().filter(|c| **c <= 0.0).count(),
                pick(&s.goal_errors, &all)
                    .iter()
                    .copied()
                    .fold(0.0, f64::max)
                    * 1e3,
                s.worst_v_ratio,
                s.worst_a_ratio,
            ));
        }
        report.push_str(&compare_states(&dir.join("moveit"))?);
        if arm.iter().any(|s| s.jerks.iter().any(|&j| j > 0.0)) {
            report.push_str("\n| Planner | Peak jerk between samples over its limit | Trajectories more than 1 % beyond | Peak a/a_max in the first or last sample |\n|---|---|---|---|\n");
            for s in &arm {
                let worst = s.jerks.iter().copied().fold(0.0, f64::max);
                let jolt = s.jolts.iter().copied().fold(0.0, f64::max);
                let beyond = s.jerks.iter().filter(|j| **j > 1.01).count();
                report.push_str(&format!(
                    "| {} | {worst:.2} | {beyond} | {jolt:.2} |\n",
                    s.planner
                ));
            }
        }
        let queries = fs::read_to_string(dir.join("moveit/queries.json"))?;
        let queries: Value = serde_json::from_str(&queries)?;
        if let Some(tolerance) = queries["upright_tolerance"].as_f64() {
            let tolerance = tolerance.to_degrees();
            report.push_str(&format!("\nThe tool had to point down within {tolerance:.1} degrees:\n\n| Planner | Worst tilt [deg] | Trajectories beyond |\n|---|---|---|\n"));
            for s in &arm {
                let worst = s.tilts.iter().copied().fold(0.0, f64::max).to_degrees();
                let beyond = |t: &&f64| t.to_degrees() > 1.03 * tolerance;
                let beyond = s.tilts.iter().filter(beyond).count();
                report.push_str(&format!("| {} | {worst:.1} | {beyond} |\n", s.planner));
            }
        }
    }

    report.push('\n');
    report.push_str(&pick_place::compare(dir)?);
    report.push_str(&servo::compare(dir)?);
    report.push_str(&tasks::compare(dir)?);

    write(&dir.join("report.md"), &report)?;
    println!("\n{report}");
    if nav2.len() == 1 && arm.len() == 1 {
        println!("(only RustRobotics results so far; see scripts/parity/README.md to add Nav2 and MoveIt)");
    }
    Ok(())
}
