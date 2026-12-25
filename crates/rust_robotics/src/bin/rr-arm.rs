//! Sets up an arm from its URDF file and tries it out, see `rr-arm --help`.

use std::error::Error;
use std::fmt::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::{Duration, Instant};

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rust_robotics::manipulation::explain::{explain, ExplainConfig, Goal};
use rust_robotics::manipulation::ik::IkConfig;
use rust_robotics::manipulation::planner::{RrtConnect, RrtConnectConfig};
use rust_robotics::manipulation::setup::{ArmSetup, SetupConfig, Severity};
use rust_robotics::manipulation::time_parameterization::parameterize_collision_free;
use rust_robotics::manipulation::xacro::{self, Argument};
use rust_robotics::manipulation::{PlanRecord, Shape, WorldObject};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

const HELP: &str = "\
Sets up an arm from its URDF file and tries it out.

Usage: rr-arm FILE [NAME:=VALUE ...] [OPTIONS]

FILE is a URDF, or a xacro file with its arguments. That needs neither ROS nor
the program xacro.

Options:
  --packages FOLDER    where the packages with the meshes are, if they are not
                       found around the file or in $AMENT_PREFIX_PATH
  --base LINK          first link of the arm
  --tip LINK           link to move
  --box X,Y,Z,SX,SY,SZ an obstacle: its middle and its size [m]
  --to X,Y,Z[,R,P,Y]   plan from the home state to this place of the tool
                       [m, rad], as seen from the base; without angles, the
                       tool keeps its orientation
  --urdf OUT           only write the URDF that a xacro file makes, - for here
  --save FOLDER        write a program to start from (main.rs), an SRDF and the
                       plan (plan.rrarm, to look at in the playground)
  --tries N            random goals to try for at most 10 s, 50 by default

Ends with 1 if something is wrong that makes plans useless, or if there is no way
to the place asked for.
";

#[derive(Default)]
struct Options {
    file: PathBuf,
    urdf: Option<PathBuf>,
    setup: SetupConfig,
    boxes: Vec<[f64; 6]>,
    to: Option<(Vector3<f64>, Option<Vector3<f64>>)>,
    save: Option<PathBuf>,
    tries: usize,
}

fn numbers(text: &str) -> Result<Vec<f64>> {
    let each = text.split(',').map(|v| v.trim().parse::<f64>());
    let all = each.collect::<std::result::Result<Vec<_>, _>>();
    match all {
        Ok(all) if all.iter().all(|v| v.is_finite()) => Ok(all),
        _ => Err(format!("'{text}' is not a list of numbers like 0.4,0,0.3").into()),
    }
}

fn options() -> Result<Option<Options>> {
    let mut options = Options {
        tries: 50,
        ..Default::default()
    };
    let mut file = None;
    let mut words = std::env::args().skip(1);
    while let Some(word) = words.next() {
        let mut value = || {
            let value = words.next();
            value.ok_or_else(|| format!("{word} needs something after it"))
        };
        match &word[..] {
            "--help" | "-h" => return Ok(None),
            "--packages" => options.setup.package_dirs.push(value()?.into()),
            "--base" => options.setup.base = Some(value()?),
            "--tip" => options.setup.tip = Some(value()?),
            "--urdf" => options.urdf = Some(value()?.into()),
            "--save" => options.save = Some(value()?.into()),
            "--tries" => options.tries = value()?.parse()?,
            "--box" => {
                let numbers: std::result::Result<[f64; 6], _> = numbers(&value()?)?.try_into();
                let numbers = numbers.map_err(|_| "--box needs six numbers")?;
                if numbers[3..].iter().any(|&size| size <= 0.0) {
                    return Err("the size of a box has to be positive".into());
                }
                options.boxes.push(numbers);
            }
            "--to" => {
                options.to = Some(match numbers(&value()?)?[..] {
                    [x, y, z] => (Vector3::new(x, y, z), None),
                    [x, y, z, a, b, c] => (Vector3::new(x, y, z), Some(Vector3::new(a, b, c))),
                    _ => return Err("--to needs three or six numbers".into()),
                });
            }
            _ if word.starts_with('-') && !word.contains(":=") => {
                return Err(format!("unknown option {word}").into())
            }
            _ if word.contains(":=") => {
                let (name, value) = word.split_once(":=").unwrap_or_default();
                let argument = (name.to_string(), value.to_string());
                options.setup.xacro_arguments.push(argument);
            }
            _ if file.is_none() => file = Some(word),
            _ => return Err(format!("what is '{word}' for? There is a file already").into()),
        }
    }
    let Some(file) = file else {
        return Ok(None);
    };
    options.file = file.into();
    Ok(Some(options))
}

/// What a xacro file can be asked for, one line each.
fn asked(arguments: &[Argument]) -> String {
    let mut lines = String::new();
    for argument in arguments {
        let _ = write!(lines, "\n  {}:={}", argument.name, argument.value);
        if argument.choices.len() > 1 {
            let _ = write!(lines, "   (one of {})", argument.choices.join(", "));
        }
    }
    lines
}

/// The URDF, made from a xacro file if need be.
fn read(options: &Options) -> Result<(String, bool)> {
    let file = &options.file;
    let urdf = std::fs::read_to_string(file)
        .map_err(|e| format!("cannot read '{}': {e}", file.display()))?;
    if file.extension().map_or(true, |e| e != "xacro") && !xacro::is_xacro(&urdf) {
        return Ok((urdf, false));
    }
    let setup = &options.setup;
    let made = xacro::from_file(file, &setup.xacro_arguments, &setup.package_dirs);
    let made = made.map_err(|e| match e.arguments.is_empty() {
        true => e.to_string(),
        false => format!("{e}\nThe file can be given:{}", asked(&e.arguments)),
    })?;
    for warning in &made.warnings {
        eprintln!("WARNING: {warning}");
    }
    if !made.missing_packages.is_empty() {
        let missing = made.missing_packages.join(", ");
        eprintln!("WARNING: not found, but named: the packages {missing}");
    }
    if options.urdf.is_none() && !made.arguments.is_empty() {
        let given = |a: &Argument| setup.xacro_arguments.iter().any(|(n, _)| *n == a.name);
        let mut all = made.arguments;
        let (shown, more): (Vec<_>, Vec<_>) =
            all.drain(..).partition(|a| given(a) || a.choices.len() > 1);
        println!("Made from xacro with{}", asked(&shown));
        if !more.is_empty() {
            let names: Vec<_> = more.iter().map(|a| &a.name[..]).collect();
            println!("  and as it comes: {}", names.join(", "));
        }
    }
    Ok((made.urdf, true))
}

fn list(values: &[f64]) -> String {
    let each = values.iter().map(|v| format!("{v:.3}"));
    each.collect::<Vec<_>>().join(", ")
}

/// A program that does the same.
fn program(options: &Options, urdf: &Path, setup: &ArmSetup, goal: &Isometry3<f64>) -> String {
    let (roll, pitch, yaw) = goal.rotation.euler_angles();
    let at = goal.translation.vector;
    let mut config = String::new();
    if !options.setup.xacro_arguments.is_empty() {
        config.push_str("\n        xacro_arguments: vec![");
        for (name, value) in &options.setup.xacro_arguments {
            let _ = write!(config, "\n            ({name:?}.into(), {value:?}.into()),");
        }
        config.push_str("\n        ],");
    }
    for dir in &options.setup.package_dirs {
        let dir = dir.canonicalize().unwrap_or(dir.clone());
        let _ = write!(config, "\n        package_dirs: vec![{dir:?}.into()],");
    }
    let mut boxes = String::new();
    for (k, b) in options.boxes.iter().enumerate() {
        let _ = write!(
            boxes,
            "    setup.scene.add_object(WorldObject::new(\n        \"box{k}\",\n        Shape::Box {{\n            half_extents: Vector3::new({:?}, {:?}, {:?}),\n        }},\n        Isometry3::translation({:?}, {:?}, {:?}),\n    ));\n",
            b[3] / 2.0, b[4] / 2.0, b[5] / 2.0, b[0], b[1], b[2]
        );
    }
    let joints = setup.scene.chain().joints().iter();
    let accelerations: Vec<_> = joints
        .map(|j| format!("{:.3}", j.max_acceleration))
        .collect();
    format!(
        r#"// Made by rr-arm. In Cargo.toml:
//   rust_robotics = {{ git = "https://github.com/rsasaki0109/rust_robotics" }}
//   nalgebra = "0.33"
use nalgebra::{{Isometry3, Translation3, UnitQuaternion{vector}}};
use rust_robotics::manipulation::setup::{{ArmSetup, SetupConfig}};
use rust_robotics::manipulation::time_parameterization::parameterize_collision_free;
use rust_robotics::manipulation::{{IkConfig, RrtConnect, RrtConnectConfig{objects}}};

fn main() -> Result<(), Box<dyn std::error::Error>> {{
    let config = SetupConfig {{{config}
        base: Some({base:?}.into()),
        tip: Some({tip:?}.into()),
        ..Default::default()
    }};
    let mut setup = ArmSetup::from_urdf_file({urdf:?}, &config)?;
    // Assumed, as a URDF does not say: put in those of your arm.
    setup
        .scene
        .set_acceleration_limits(&[{accelerations}])?;
{boxes}
    // Joints: {joints}
    let start = setup.home.clone();
    let goal = Isometry3::from_parts(
        Translation3::new({x:.4}, {y:.4}, {z:.4}),
        UnitQuaternion::from_euler_angles({roll:.4}, {pitch:.4}, {yaw:.4}),
    );
    let ik = IkConfig {{
        position_only: {position_only},
        ..Default::default()
    }};
    let planner = RrtConnect::new(&setup.scene, RrtConnectConfig::default())?;
    let (path, _) = planner.plan_to_pose(&start, &goal, &ik, 8)?;
    let (trajectory, _) = parameterize_collision_free(&setup.scene, &path, &Default::default())?;
    for (time, q) in trajectory.times.iter().zip(&trajectory.positions) {{
        println!("{{time:.3}} {{q:?}}");
    }}
    Ok(())
}}
"#,
        vector = if options.boxes.is_empty() {
            ""
        } else {
            ", Vector3"
        },
        objects = if options.boxes.is_empty() {
            ""
        } else {
            ", Shape, WorldObject"
        },
        base = setup.arm.base,
        tip = setup.arm.tip,
        accelerations = accelerations.join(", "),
        joints = setup.arm.joints.join(", "),
        x = at.x,
        y = at.y,
        z = at.z,
        position_only = setup.scene.chain().dof() < 6,
    )
}

fn run(options: &Options) -> Result<bool> {
    let (urdf, made) = read(options)?;
    if let Some(out) = &options.urdf {
        match out.to_str() {
            Some("-") => print!("{urdf}"),
            _ => std::fs::write(out, &urdf)
                .map_err(|e| format!("cannot write '{}': {e}", out.display()))?,
        }
        return Ok(true);
    }
    let begin = Instant::now();
    let mut setup = ArmSetup::from_urdf_str(&urdf, &options.file, &options.setup)?;
    let took = begin.elapsed().as_secs_f64();
    let chain = setup.scene.chain().clone();
    println!("{}, set up in {took:.1} s", setup.model.name);
    println!(
        "  arm    {} -> {}, {} joints: {}",
        setup.arm.base,
        setup.arm.tip,
        chain.dof(),
        setup.arm.joints.join(", ")
    );
    if !setup.arm.hand.is_empty() {
        println!("  hand   {}", setup.arm.hand.join(", "));
    }
    for other in setup.arms.iter().filter(|a| **a != setup.arm) {
        println!("  other  --base {} --tip {}", other.base, other.tip);
    }
    let checked = |k: &usize| !chain.shaped_links(*k).is_empty();
    let shaped = (0..chain.link_names().len()).filter(checked).count();
    let pairs = shaped * shaped.saturating_sub(1) / 2;
    println!(
        "  links  {shaped} with a shape, {} of their {pairs} pairs need no collision check",
        setup.scene.disabled_pairs().len()
    );
    println!("  home   {}", list(&setup.home));

    let mut fine = true;
    for finding in &setup.findings {
        let sign = match finding.severity() {
            Severity::Error => "ERROR",
            Severity::Warning => "WARNING",
            Severity::Note => "note",
        };
        fine &= finding.severity() < Severity::Error;
        println!("{sign}: {finding}");
    }
    let trial = setup.try_out(options.tries, Duration::from_secs(10), 1)?;
    println!("Tried out: {trial}");

    for (k, b) in options.boxes.iter().enumerate() {
        let half_extents = Vector3::new(b[3], b[4], b[5]) / 2.0;
        let at = Isometry3::translation(b[0], b[1], b[2]);
        let shape = Shape::Box { half_extents };
        let object = WorldObject::new(format!("box{k}"), shape, at);
        setup.scene.add_object(object);
    }
    let from = chain.forward_kinematics(&setup.home);
    let goal = match options.to {
        Some((at, angles)) => {
            let turned = angles.map(|a| UnitQuaternion::from_euler_angles(a.x, a.y, a.z));
            Isometry3::from_parts(Translation3::from(at), turned.unwrap_or(from.rotation))
        }
        None => from,
    };
    let ik = IkConfig {
        position_only: chain.dof() < 6,
        ..Default::default()
    };
    if options.to.is_some() {
        let begin = Instant::now();
        let planner = RrtConnect::new(&setup.scene, RrtConnectConfig::default())?;
        let path = planner.plan_to_pose(&setup.home, &goal, &ik, 8);
        let timed = path
            .and_then(|(path, _)| {
                parameterize_collision_free(&setup.scene, &path, &Default::default())
            })
            .map(|(trajectory, _)| trajectory);
        let took = begin.elapsed().as_secs_f64() * 1e3;
        match timed {
            Ok(trajectory) => println!(
                "Planned in {took:.0} ms: a motion of {:.2} s to {}",
                trajectory.duration(),
                list(trajectory.positions.last().map_or(&[][..], |q| q))
            ),
            Err(e) => {
                fine = false;
                println!("No plan: {e}");
                let config = ExplainConfig {
                    ik: ik.clone(),
                    ..Default::default()
                };
                let why = explain(&setup.scene, &setup.home, Goal::Tool(&goal), &config)?;
                println!("{why}");
            }
        }
    }

    if let Some(folder) = &options.save {
        std::fs::create_dir_all(folder)?;
        let file = options.file.canonicalize()?;
        if made {
            // For other programs; the one written here starts from the xacro file.
            std::fs::write(folder.join("robot.urdf"), &urdf)?;
        }
        let program = program(options, &file, &setup, &goal);
        std::fs::write(folder.join("main.rs"), program)?;
        std::fs::write(folder.join("robot.srdf"), setup.to_srdf())?;
        let config = ExplainConfig {
            ik,
            ..Default::default()
        };
        let record = PlanRecord::new(&setup.scene, &setup.home, Goal::Tool(&goal), config);
        record.write(std::fs::File::create(folder.join("plan.rrarm"))?)?;
        println!(
            "Wrote main.rs, robot.srdf and plan.rrarm to {}. To look at the arm, open plan.rrarm under Plan Replay at <https://rsasaki0109.github.io/rust_robotics/>",
            folder.display()
        );
    }
    Ok(fine)
}

fn main() -> ExitCode {
    let options = match options() {
        Ok(Some(options)) => options,
        Ok(None) => {
            print!("{HELP}");
            return ExitCode::SUCCESS;
        }
        Err(e) => {
            eprintln!("{e}\nSee rr-arm --help");
            return ExitCode::from(2);
        }
    };
    match run(&options) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(e) => {
            eprintln!("{e}");
            ExitCode::from(2)
        }
    }
}
