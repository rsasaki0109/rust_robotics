//! Reads the parameter file of a robot that drives with Nav2 and tries it out,
//! see `rr-nav --help`.

mod check;

use std::error::Error;
use std::fs::File;
use std::io::BufWriter;
use std::path::PathBuf;
use std::process::ExitCode;

use rust_robotics::control::regulated_pure_pursuit::unicycle_step;
use rust_robotics::core::Pose2D;
use rust_robotics::navigation::nav2::Nav2Params;
use rust_robotics::navigation::record::Recorder;
use rust_robotics::navigation::{Goal, MapFile, NavigationStatus, Navigator, RobotState, Scan};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

const HELP: &str = "\
Reads the parameters that a robot has for Nav2 and tries them out.

Usage: rr-nav FILE [OPTIONS]

FILE is the nav2_params.yaml that Nav2 is started with. That needs no ROS. It says
what is taken from it, what to mind, such as names that are misspelt, and what is
not used.

FILE can also be a behavior tree of Nav2 (.xml), for --check and the options after it.

Options:
  --version          which one this is
  --map MAP.yaml     a map as map_server reads it, PGM or PNG
  --from X,Y[,YAW]   with it: drive a made-up robot from here [m, rad]
  --to X,Y[,YAW]     to there; without YAW any heading will do
  --save FILE        record the drive, to look at in the playground (Drive Replay)
  --check            only say what is wrong with the file for Nav2 itself: settings
                     that keep it from starting, those that it ignores without a
                     word, and those without effect, and those with which it
                     was measured to have trouble on the way; in a tree, nodes and ports that
                     it does not have, values that it refuses and variables that
                     nothing writes; more files may follow
  --strict           the same, and end with 1 if there are ignored ones as well
  --fix OUT.yaml     the same, and write the file there with what is beyond doubt
                     corrected, such as misspelt names and 1 instead of 1.0;
                     comments stay. Ends with 1 if something else stops Nav2
  --tune OUT.yaml    the same as --fix, and with what makes trouble on the way set
                     otherwise; the robot drives in another way then, so look at
                     what was changed
  --nav2 VERSION     the same for Nav2 of another ROS 2 than jazzy: humble, kilted
                     or lyrical
  --upgrade-from VERSION
                     with --nav2: only what is different there than with this one,
                     and defaults that have changed. Look before you change over.
                     With --fix a tree also gets what it needs to do as before
  --with PARAMS.yaml the same, for a tree: whether the planners, controllers, behaviors
                     and so on that it asks for are in there. That is also looked at
                     if --check gets both kinds of files; there may be several
  --parameters FILE  compare with these, which scripts/parity/nav2_parameters.py
                     finds, and not with those of ROS 2 Jazzy

Ends with 1 if the robot does not arrive, or if Nav2 would not start with the file,
or with 2 if something could not be read.
";

/// Longest drive \[s\].
const LONGEST: f64 = 1800.0;
/// Beams of the made-up laser, and how far it sees \[m\].
const BEAMS: usize = 360;
const RANGE: f64 = 12.0;

#[derive(Default)]
struct Options {
    file: PathBuf,
    map: Option<PathBuf>,
    from: Option<Vec<f64>>,
    to: Option<Vec<f64>>,
    save: Option<PathBuf>,
    check: bool,
    strict: bool,
    fix: Option<PathBuf>,
    /// What is advised goes into that file, too.
    tune: bool,
    known: check::Versions,
    /// To check as well.
    more: Vec<PathBuf>,
}

fn place(text: &str) -> Result<Vec<f64>> {
    let numbers: std::result::Result<Vec<f64>, _> =
        text.split(',').map(|v| v.trim().parse()).collect();
    match numbers {
        Ok(p) if (2..=3).contains(&p.len()) && p.iter().all(|v| v.is_finite()) => Ok(p),
        _ => Err(format!("'{text}' is not a place like 1.5,2 or 1.5,2,3.14").into()),
    }
}

fn options() -> Result<Option<Options>> {
    let mut options = Options::default();
    let mut words = std::env::args().skip(1);
    while let Some(word) = words.next() {
        let mut value = || {
            let value = words.next();
            value.ok_or_else(|| format!("{word} needs something after it"))
        };
        match &word[..] {
            "--help" | "-h" => return Ok(None),
            "--version" => {
                let commit = option_env!("RUST_ROBOTICS_COMMIT").unwrap_or("built from source");
                println!("rr-nav {} ({commit})", env!("CARGO_PKG_VERSION"));
                std::process::exit(0);
            }
            "--map" => options.map = Some(value()?.into()),
            "--from" => options.from = Some(place(&value()?)?),
            "--to" => options.to = Some(place(&value()?)?),
            "--save" => options.save = Some(value()?.into()),
            "--check" => options.check = true,
            "--strict" => (options.check, options.strict) = (true, true),
            "--fix" => (options.check, options.fix) = (true, Some(value()?.into())),
            "--tune" => {
                (options.check, options.tune) = (true, true);
                options.fix = Some(value()?.into());
            }
            "--nav2" => (options.check, options.known.nav2) = (true, Some(value()?)),
            "--upgrade-from" => (options.check, options.known.from) = (true, Some(value()?)),
            "--with" => {
                options.check = true;
                options.known.with.push(value()?.into());
            }
            "--parameters" => options.known.parameters = Some(value()?.into()),
            _ if word.starts_with("--") => return Err(format!("there is no option {word}").into()),
            _ if options.file.as_os_str().is_empty() => options.file = word.into(),
            _ => options.more.push(word.into()),
        }
    }
    if options.file.as_os_str().is_empty() {
        return Ok(None);
    }
    // A tree has nothing to drive with.
    options.check |= options.file.extension().is_some_and(|e| e == "xml");
    if !options.check {
        if let Some(more) = options.more.first() {
            let more = more.display();
            return Err(format!("one file is enough, what is {more}?").into());
        }
        if options.known.parameters.is_some() {
            return Err("--parameters is for --check".into());
        }
    }
    let drive = [
        options.map.is_some(),
        options.from.is_some(),
        options.to.is_some(),
    ];
    if options.fix.is_some() && !options.more.is_empty() {
        return Err("--fix and --tune are for one file".into());
    }
    if options.tune && options.known.from.is_some() {
        return Err(
            "--tune is not for --upgrade-from, which only looks at what is different".into(),
        );
    }
    if options.check && drive.contains(&true) {
        return Err("--check does not drive".into());
    }
    if drive.contains(&true) && drive.contains(&false) {
        return Err("a drive needs all of --map, --from and --to".into());
    }
    if options.save.is_some() && options.map.is_none() {
        return Err("--save is for a drive, which needs --map, --from and --to".into());
    }
    Ok(Some(options))
}

/// What a laser in the middle of the robot sees of the map.
fn scan(map: &MapFile, pose: Pose2D, time: f64) -> Scan {
    let step = std::f64::consts::TAU / BEAMS as f64;
    let occupied = |x: f64, y: f64| {
        let cell = |v: f64, origin: f64| ((v - origin) / map.resolution).floor();
        let (cx, cy) = (cell(x, map.origin.x), cell(y, map.origin.y));
        cx >= 0.0
            && cy >= 0.0
            && (cx as usize) < map.width
            && (cy as usize) < map.height
            && map.cells[cy as usize * map.width + cx as usize] == 100
    };
    let near = 0.2 * map.resolution;
    let ranges: Vec<f64> = (0..BEAMS)
        .map(|i| {
            let (sin, cos) = (pose.yaw + i as f64 * step).sin_cos();
            let mut along = (1..(RANGE / near) as usize).map(|n| near * n as f64);
            let hit = along.find(|r| occupied(pose.x + r * cos, pose.y + r * sin));
            hit.unwrap_or(f64::INFINITY)
        })
        .collect();
    Scan::from_ranges(pose, time, 0.0, step, &ranges, (0.02, RANGE))
}

/// Whether it arrives.
fn drive(options: &Options, params: Nav2Params) -> Result<bool> {
    let (Some(map), Some(from), Some(to)) = (&options.map, &options.from, &options.to) else {
        return Ok(true);
    };
    let map = MapFile::read(map)?;
    let mut navigator = match &options.save {
        Some(file) => Recorder::new(
            params.config,
            &map.map(),
            BufWriter::new(File::create(file)?),
        )?,
        None => Recorder::off(Navigator::new(params.config, &map.map())?),
    };
    navigator.set_zones(params.zones)?;
    let mut goal = Goal::position(to[0], to[1]);
    goal.yaw = to.get(2).copied();
    navigator.set_goal(goal)?;

    let dt = navigator.period();
    let c = &navigator.config().controller;
    let limits = (c.ax_max * dt, c.az_max * dt);
    let mut pose = Pose2D::new(from[0], from[1], from.get(2).copied().unwrap_or(0.0));
    let (mut v, mut w, mut way, mut time) = (0.0f64, 0.0f64, 0.0, 0.0);
    for k in 0..(LONGEST / dt) as usize {
        time = k as f64 * dt;
        // Five to ten scans a second.
        if k % 4 == 0 {
            navigator.observe_scan(&scan(&map, pose, time));
        }
        let update = navigator.update(&RobotState {
            pose,
            linear: v,
            angular: w,
            time,
        });
        if matches!(
            update.status,
            NavigationStatus::Reached | NavigationStatus::Failed
        ) {
            break;
        }
        v += (update.linear - v).clamp(-limits.0, limits.0);
        w += (update.angular - w).clamp(-limits.1, limits.1);
        way += v.abs() * dt;
        pose = unicycle_step(pose, v, w, dt);
    }
    navigator.flush();
    let arrived = navigator.status() == NavigationStatus::Reached;
    println!(
        "{} at ({:.2}, {:.2}) after {time:.1} s and {way:.1} m, {} recoveries",
        if arrived {
            "Arrived"
        } else {
            "Did not arrive: it is"
        },
        pose.x,
        pose.y,
        navigator.recoveries()
    );
    if !arrived {
        println!("{}", navigator.explain());
    }
    if let Some(file) = &options.save {
        if let Some(e) = navigator.error() {
            return Err(format!("{}: {e}", file.display()).into());
        }
        println!("Recorded to {}", file.display());
    }
    Ok(arrived)
}

fn run() -> Result<bool> {
    let Some(options) = options()? else {
        print!("{HELP}");
        return Ok(true);
    };
    if options.check {
        let mut files = vec![options.file.clone()];
        files.extend(options.more.iter().cloned());
        return check::check(
            &files,
            &options.known,
            options.strict,
            options.fix.as_deref(),
            options.tune,
        );
    }
    let params = Nav2Params::read(&options.file)?;
    println!("{params}");
    drive(&options, params)
}

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(e) => {
            eprintln!("rr-nav: {e}");
            ExitCode::from(2)
        }
    }
}
