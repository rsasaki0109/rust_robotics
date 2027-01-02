//! Sets up an arm from its URDF file and tries it out, see `rr-arm --help`.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::error::Error;
use std::fmt::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::rc::Rc;
use std::time::{Duration, Instant};

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rust_robotics::manipulation::constrained::{ConstrainedRrtConnect, ToolConstraint};
use rust_robotics::manipulation::explain::{explain, ExplainConfig, Goal};
use rust_robotics::manipulation::ik::IkConfig;
use rust_robotics::manipulation::moveit;
use rust_robotics::manipulation::moveit_check::{Config, Distro};
use rust_robotics::manipulation::planner::{RrtConnect, RrtConnectConfig};
use rust_robotics::manipulation::setup::{ArmSetup, Finding, SetupConfig, Severity};
use rust_robotics::manipulation::time_parameterization::parameterize_collision_free;
use rust_robotics::manipulation::xacro::{self, Argument};
use rust_robotics::manipulation::{real_path, PlanRecord, Shape, WorldObject};

mod check;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

const HELP: &str = "\
Sets up an arm from its URDF file and tries it out.

Usage: rr-arm FILE [NAME:=VALUE ...] [OPTIONS]

FILE is a URDF, or a xacro file with its arguments. That needs neither ROS nor
the program xacro. It can also be the folder of a *_moveit_config, or an SRDF file
in one: then the groups, poses, limits and pairs of links in it are used.

Options:
  --version            which one this is
  --packages FOLDER    where the packages with the meshes are, if they are not
                       found around the file or in $AMENT_PREFIX_PATH
  --moveit FOLDER      settings made for MoveIt, where FILE is the robot
  --group NAME         group of the SRDF to use as the arm
  --base LINK          first link of the arm
  --tip LINK           link to move
  --box X,Y,Z,SX,SY,SZ an obstacle: its middle and its size [m]
  --to X,Y,Z[,R,P,Y]   plan from the home state to this place of the tool
                       [m, rad], as seen from the base; without angles, the
                       tool keeps its orientation
  --to NAME            plan to this pose of the SRDF
  --upright DEG        keep the tool as upright on the way as it is at the start:
                       it may tilt by this much, as with a cup in the hand. The
                       robot is taken to stand on level ground
  --from X,Y,Z[,R,P,Y] or --from NAME
                       start there, and not at home
  --urdf OUT           only write the URDF that a xacro file makes, - for here
  --check              only say what is wrong with the robot and its settings for
                       MoveIt, of all robots that the folder is for, and end with
                       1 if there are errors, or with 2 if one could not be read
  --strict             the same, and end with 1 if there are warnings as well
  --fix-srdf FOLDER    look at all links that the SRDF calls Never, and write its
                       files there again without the lines for those that do
                       touch, so that MoveIt checks them
  --fix FOLDER         write the YAML files for MoveIt there again (kinematics,
                       joint limits, OMPL and controllers), with everything put
                       right that leaves no doubt. Comments stay
  --tune FOLDER        the same, and also set otherwise what --check says makes
                       trouble once the arm moves, where it knows better values.
                       The arm moves in another way then, so look at the changes
  --ros VERSION        the version of ROS 2 that --check and --fix are for: humble,
                       jazzy (without this), kilted or lyrical
  --upgrade-from VERSION
                       only say what is wrong with --ros and was not with this
                       version, and let --fix only change that
  --save FOLDER        write a program to start from (main.rs), an SRDF and the
                       plan (plan.rrarm, to look at in the playground)
  --tries N            random goals to try for at most 10 s, 50 by default

Ends with 1 if something is wrong that makes plans useless, or if there is no way
to the place asked for.
";

/// Where to go.
#[derive(Clone)]
enum To {
    Place(Vector3<f64>, Option<Vector3<f64>>),
    Pose(String),
}

#[derive(Clone, Default)]
struct Options {
    file: PathBuf,
    urdf: Option<PathBuf>,
    setup: SetupConfig,
    boxes: Vec<[f64; 6]>,
    moveit: Option<PathBuf>,
    /// What was found there.
    found: Option<moveit::MoveItFiles>,
    fix: Option<PathBuf>,
    /// For the YAML files.
    fix_all: Option<PathBuf>,
    /// And take the advice, too.
    tune: bool,
    /// What was written so far, by the file that it was: robots share them.
    written: Rc<RefCell<BTreeMap<PathBuf, String>>>,
    check: bool,
    strict: bool,
    ros: Distro,
    upgrade_from: Option<Distro>,
    /// Largest tilt on the way \[rad\].
    upright: Option<f64>,
    from: Option<To>,
    to: Option<To>,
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

/// The name of a pose, or numbers.
fn place(value: &str, option: &str) -> Result<To> {
    if value.starts_with(|c: char| c.is_alphabetic() || c == '_') {
        return Ok(To::Pose(value.to_owned()));
    }
    match numbers(value)?[..] {
        [x, y, z] => Ok(To::Place(Vector3::new(x, y, z), None)),
        [x, y, z, a, b, c] => Ok(To::Place(
            Vector3::new(x, y, z),
            Some(Vector3::new(a, b, c)),
        )),
        _ => Err(format!("{option} needs three or six numbers, or a name").into()),
    }
}

/// Without angles, turned as it is.
fn pose_at(
    at: &Vector3<f64>,
    angles: &Option<Vector3<f64>>,
    now: &Isometry3<f64>,
) -> Isometry3<f64> {
    let turned = angles.map(|a| UnitQuaternion::from_euler_angles(a.x, a.y, a.z));
    Isometry3::from_parts(Translation3::from(*at), turned.unwrap_or(now.rotation))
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
            "--version" => {
                let commit = option_env!("RUST_ROBOTICS_COMMIT").unwrap_or("built from source");
                println!("rr-arm {} ({commit})", env!("CARGO_PKG_VERSION"));
                std::process::exit(0);
            }
            "--packages" => options.setup.package_dirs.push(value()?.into()),
            "--base" => options.setup.base = Some(value()?),
            "--tip" => options.setup.tip = Some(value()?),
            "--moveit" => options.moveit = Some(value()?.into()),
            "--group" => options.setup.group = Some(value()?),
            "--upright" => {
                let degrees: f64 = value()?.parse()?;
                if !(degrees > 0.0 && degrees < 180.0) {
                    return Err("--upright needs an angle in degrees, such as 5".into());
                }
                options.upright = Some(degrees.to_radians());
            }
            "--from" => options.from = Some(place(&value()?, "--from")?),
            "--urdf" => options.urdf = Some(value()?.into()),
            "--check" => options.check = true,
            "--strict" => (options.check, options.strict) = (true, true),
            "--fix-srdf" => options.fix = Some(value()?.into()),
            "--fix" | "--tune" if options.fix_all.is_some() => {
                return Err("--fix and --tune: one of them is enough, and once".into())
            }
            "--fix" => options.fix_all = Some(value()?.into()),
            "--tune" => (options.fix_all, options.tune) = (Some(value()?.into()), true),
            "--ros" => options.ros = value()?.parse()?,
            "--upgrade-from" => {
                (options.check, options.upgrade_from) = (true, Some(value()?.parse()?));
            }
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
            "--to" => options.to = Some(place(&value()?, "--to")?),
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
    if options.upgrade_from == Some(options.ros) {
        return Err("--upgrade-from needs --ros with another version".into());
    }
    if options.tune && options.upgrade_from.is_some() {
        return Err("--tune is not for --upgrade-from: use --fix".into());
    }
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

/// Finds the files of a package that was made for MoveIt, and uses them.
fn use_moveit(options: &mut Options) -> Result<()> {
    let file = &options.file;
    let is_one = file.is_dir() || moveit::is_srdf(file);
    let (path, urdf) = match &options.moveit {
        Some(path) => (path, Some(file.as_path())),
        None if is_one => (file, None),
        None if options.fix_all.is_some() => {
            let option = if options.tune { "--tune" } else { "--fix" };
            return Err(
                format!("{option} needs a *_moveit_config: name it, or add --moveit").into(),
            );
        }
        None if options.fix.is_some() => {
            return Err("--fix-srdf needs a *_moveit_config: name it, or add --moveit".into())
        }
        None => return Ok(()),
    };
    if options.moveit.is_some() && is_one {
        return Err("with --moveit, FILE has to be the URDF or the xacro file".into());
    }
    let setup = &options.setup;
    let found = moveit::find(path, urdf, &setup.xacro_arguments, &setup.package_dirs);
    let found = found.map_err(|e| match e.missing_packages.is_empty() {
        true => e.to_string(),
        false => format!("{e}. Give the folder that it is in with --packages"),
    })?;
    println!("Uses the settings made for MoveIt:");
    println!("  robot   {}", found.urdf.display());
    println!("  SRDF    {}", found.srdf.display());
    match &found.joint_limits {
        Some(limits) => println!("  limits  {}", limits.display()),
        None => println!("  limits  only those of the robot, as there is no joint_limits.yaml"),
    }
    options.setup = found.config(setup);
    options.file.clone_from(&found.urdf);
    options.found = Some(found);
    Ok(())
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
        match shown.is_empty() {
            true => println!("Made from xacro"),
            false => println!("Made from xacro with{}", asked(&shown)),
        }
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
fn program(
    options: &Options,
    urdf: &Path,
    setup: &ArmSetup,
    start: &[f64],
    goal: &Isometry3<f64>,
) -> String {
    let (roll, pitch, yaw) = goal.rotation.euler_angles();
    let at = goal.translation.vector;
    let mut config = String::new();
    for (name, path) in [
        ("srdf", &options.setup.srdf),
        ("joint_limits", &options.setup.joint_limits),
    ] {
        if let Some(path) = path {
            let path = real_path(path);
            let _ = write!(config, "\n        {name}: Some({path:?}.into()),");
        }
    }
    if !options.setup.xacro_arguments.is_empty() {
        config.push_str("\n        xacro_arguments: vec![");
        for (name, value) in &options.setup.xacro_arguments {
            let _ = write!(config, "\n            ({name:?}.into(), {value:?}.into()),");
        }
        config.push_str("\n        ],");
    }
    for dir in &options.setup.package_dirs {
        let dir = real_path(dir);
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
    let group = setup.moveit.as_ref().and_then(|m| m.group.as_ref());
    let (base, tip) = (&setup.arm.base, &setup.arm.tip);
    let _ = match group {
        Some(group) => write!(config, "\n        group: Some({group:?}.into()),"),
        None => write!(
            config,
            "\n        base: Some({base:?}.into()),\n        tip: Some({tip:?}.into()),"
        ),
    };
    let assumed = |f: &Finding| matches!(f, Finding::Accelerations(_));
    let mut limits = String::new();
    if setup.findings.iter().any(assumed) {
        let joints = setup.scene.chain().joints().iter();
        let all: Vec<_> = joints
            .map(|j| format!("{:.3}", j.max_acceleration))
            .collect();
        limits = format!(
            "    // Assumed, as a URDF does not say: put in those of your arm.\n    setup\n        .scene\n        .set_acceleration_limits(&[{}])?;\n",
            all.join(", ")
        );
    }
    let (planners, planner, timed) = match options.upright {
        Some(tilt) => (
            "ConstrainedRrtConnect, ConstrainedRrtConnectConfig, IkConfig",
            format!(
                "// Whatever points up at the start stays up, but for {:.1} degrees.\n    \
                 let from = setup.scene.chain().forward_kinematics(&start);\n    \
                 let upright = ToolConstraint::keep_upright(&from, {tilt:?});\n    \
                 let config = ConstrainedRrtConnectConfig::default();\n    \
                 let planner = ConstrainedRrtConnect::new(&setup.scene, vec![upright], config)?;",
                tilt.to_degrees()
            ),
            "planner.parameterize(&path, &setup.timing())?",
        ),
        None => (
            "IkConfig, RrtConnect, RrtConnectConfig",
            "let planner = RrtConnect::new(&setup.scene, RrtConnectConfig::default())?;".to_owned(),
            "parameterize_collision_free(&setup.scene, &path, &setup.timing())?",
        ),
    };
    let mut objects = String::new();
    if !options.boxes.is_empty() {
        objects.push_str(", Shape");
    }
    if options.upright.is_some() {
        objects.push_str(", ToolConstraint");
    }
    if !options.boxes.is_empty() {
        objects.push_str(", WorldObject");
    }
    let timing = match options.upright {
        Some(_) => "",
        None => {
            "use rust_robotics::manipulation::time_parameterization::parameterize_collision_free;\n"
        }
    };
    let changed = !limits.is_empty() || !boxes.is_empty();
    format!(
        r#"// Made by rr-arm. In Cargo.toml:
//   rust_robotics = {{ git = "https://github.com/rsasaki0109/rust_robotics" }}
//   nalgebra = "0.33"
use nalgebra::{{Isometry3, Translation3, UnitQuaternion{vector}}};
use rust_robotics::manipulation::setup::{{ArmSetup, SetupConfig}};
{timing}use rust_robotics::manipulation::{{{planners}{objects}}};

fn main() -> Result<(), Box<dyn std::error::Error>> {{
    let config = SetupConfig {{{config}
        ..Default::default()
    }};
    let {mutable}setup = ArmSetup::from_urdf_file({urdf:?}, &config)?;
{limits}{boxes}
    // Joints: {joints}
    let start = {start};
    let goal = Isometry3::from_parts(
        Translation3::new({x:.4}, {y:.4}, {z:.4}),
        UnitQuaternion::from_euler_angles({roll:.4}, {pitch:.4}, {yaw:.4}),
    );
    let ik = IkConfig {{
        position_only: {position_only},
        ..Default::default()
    }};
    {planner}
    let (path, _) = planner.plan_to_pose(&start, &goal, &ik, 8)?;
    let (trajectory, _) = {timed};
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
        mutable = if changed { "mut " } else { "" },
        start = match &options.from {
            Some(To::Place(..)) => format!("vec!{start:?}"),
            Some(To::Pose(name)) =>
                format!("setup.state({name:?}).ok_or(\"no such pose\")?.to_vec()"),
            None => "setup.home.clone()".to_string(),
        },
        joints = setup.arm.joints.join(", "),
        x = at.x,
        y = at.y,
        z = at.z,
        position_only = setup.scene.chain().dof() < 6,
    )
}

/// Writes the YAML files with what leaves no doubt put right.
fn fix_config(folder: &Path, config: &Config, options: &Options) -> Result<()> {
    let mut written = options.written.borrow_mut();
    let mut config = config.clone();
    for file in &mut config.files.files {
        if let Some(text) = written.get(&file.path) {
            file.text.clone_from(text);
        }
    }
    let fixed = match options.upgrade_from {
        Some(from) => config.correct_from(from),
        None if options.tune => config.take_advice(),
        None => config.correct(),
    };
    for change in &fixed.changes {
        println!("{}:{}: {change}", change.part.name(), change.line);
    }
    let changed = config.changed(&fixed);
    if changed.is_empty() {
        println!("Nothing in the YAML files to put right without a doubt");
    }
    for file in changed {
        let to = folder.join(&file.in_package);
        if to.canonicalize().ok() == file.path.canonicalize().ok() {
            return Err(format!(
                "'{}' would be written over: give another folder",
                to.display()
            )
            .into());
        }
        if let Some(dir) = to.parent() {
            std::fs::create_dir_all(dir)?;
        }
        std::fs::write(&to, &file.text)?;
        println!("Wrote {}", to.display());
        written.insert(file.path.clone(), file.text.clone());
    }
    Ok(())
}

/// Writes the files of the SRDF without the lines that are wrong.
fn fix_srdf(folder: &Path, options: &Options, setup: &ArmSetup) -> Result<()> {
    let Some(found) = &options.found else {
        return Ok(());
    };
    let begin = Instant::now();
    let mut overlooked = setup.overlooked(&options.setup);
    let settings = setup.moveit.iter();
    let disabled = settings.flat_map(|m| &m.srdf.disabled);
    let never = disabled.filter(|(.., reason)| reason == "Never").count();
    println!(
        "Looked at the {never} pairs of links that the SRDF calls Never, in {:.1} s: {} touch",
        begin.elapsed().as_secs_f64(),
        overlooked.len()
    );
    for pair in &overlooked {
        println!("  {pair}");
        if pair.mostly() {
            println!("    Left as it is, as hardly any motion would be left: look at their shapes");
        }
    }
    overlooked.retain(|pair| !pair.mostly());
    if overlooked.is_empty() {
        println!("Nothing to write");
        return Ok(());
    }
    let fixed = found.without(&overlooked, &options.setup.package_dirs)?;
    if !fixed.also.is_empty() {
        let also: Vec<_> = (fixed.also.iter())
            .map(|(a, b)| format!("{a} and {b}"))
            .collect();
        println!(
            "The same lines are for {}, which are checked from now on as well",
            also.join(", ")
        );
    }
    for file in &fixed.files {
        let to = folder.join(&file.path);
        if to.canonicalize().ok() == file.original.canonicalize().ok() {
            return Err(format!(
                "'{}' would be written over: give another folder to --fix-srdf",
                to.display()
            )
            .into());
        }
        if let Some(dir) = to.parent() {
            std::fs::create_dir_all(dir)?;
        }
        std::fs::write(&to, &file.text)?;
        println!("Wrote {}", to.display());
        let lines: Vec<_> = file.lines.iter().map(usize::to_string).collect();
        let (line, are) = match lines.len() {
            1 => ("line", "is"),
            _ => ("lines", "are"),
        };
        let lines = lines.join(", ");
        match fixed.expanded {
            true => println!(
                "  This is what xacro makes of {}, without {line} {lines}, as that is not written out in it: have MoveIt read this one",
                file.original.display()
            ),
            false => println!(
                "  to replace {}: {line} {lines} {are} a comment now, all else is as it was",
                file.original.display()
            ),
        }
    }
    Ok(())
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
    // Those of an SRDF have names.
    let others = setup.arms.iter().filter(|_| options.setup.srdf.is_none());
    for other in others.filter(|a| **a != setup.arm) {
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
    if let Some(moveit) = &setup.moveit {
        if let Some(group) = &moveit.group {
            println!("  group  {group}");
        }
        let names = moveit.arms.iter().map(|(name, _)| &name[..]);
        let more: Vec<_> = names
            .filter(|n| Some(*n) != moveit.group.as_deref())
            .collect();
        if !more.is_empty() {
            println!("  other  --group {}", more.join(" or --group "));
        }
        let poses: Vec<_> = moveit.states.iter().map(|(name, _)| &name[..]).collect();
        if !poses.is_empty() {
            println!("  poses  {}", poses.join(", "));
        }
    }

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
    if let (Some(folder), Some(found)) = (&options.fix_all, &options.found) {
        let mut config = Config::read(found, &options.setup.package_dirs)?;
        config.distro = options.ros;
        fix_config(folder, &config, options)?;
    }
    if let Some(folder) = &options.fix {
        fix_srdf(folder, options, &setup)?;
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
    let state = |name: &str| {
        let known = setup.state(name).map(<[f64]>::to_vec);
        known.ok_or_else(|| {
            let all = setup.moveit.iter().flat_map(|m| &m.states);
            let all: Vec<_> = all.map(|(name, _)| &name[..]).collect();
            match all.is_empty() {
                true => format!("there is no pose '{name}': no SRDF file has any for this arm"),
                false => format!("there is no pose '{name}', only {}", all.join(", ")),
            }
        })
    };
    let ik = IkConfig {
        position_only: chain.dof() < 6,
        ..Default::default()
    };
    let start = match &options.from {
        Some(To::Pose(name)) => state(name)?,
        Some(To::Place(at, angles)) => {
            let home = chain.forward_kinematics(&setup.home);
            let there = pose_at(at, angles, &home);
            let planner = RrtConnect::new(&setup.scene, RrtConnectConfig::default())?;
            match planner.plan_to_pose(&setup.home, &there, &ik, 8) {
                Ok((path, _)) => path.last().unwrap_or(&setup.home).clone(),
                Err(e) => {
                    println!("The arm cannot get from home to where it should start: {e}");
                    let config = ExplainConfig {
                        ik,
                        ..Default::default()
                    };
                    let why = explain(&setup.scene, &setup.home, Goal::Tool(&there), &config)?;
                    println!("{why}");
                    return Ok(false);
                }
            }
        }
        None => setup.home.clone(),
    };
    let from = chain.forward_kinematics(&start);
    let mut pose = None;
    let goal = match &options.to {
        Some(To::Pose(name)) => {
            let q = state(name)?;
            let goal = chain.forward_kinematics(&q);
            pose = Some(q);
            goal
        }
        Some(To::Place(at, angles)) => pose_at(at, angles, &from),
        None => from,
    };
    let upright = options
        .upright
        .map(|tilt| ToolConstraint::keep_upright(&from, tilt));
    let config = ExplainConfig {
        ik: ik.clone(),
        constraints: upright.into_iter().collect(),
        ..Default::default()
    };
    if options.to.is_some() {
        let begin = Instant::now();
        let (scene, timing) = (&setup.scene, setup.timing());
        let timed = if config.constraints.is_empty() {
            let planner = RrtConnect::new(scene, RrtConnectConfig::default())?;
            let path = match &pose {
                Some(q) => planner.plan(&start, q),
                None => planner.plan_to_pose(&start, &goal, &ik, 8),
            };
            path.and_then(|(path, _)| parameterize_collision_free(scene, &path, &timing))
        } else {
            let keep = config.constraints.clone();
            let planner = ConstrainedRrtConnect::new(scene, keep, Default::default())?;
            let path = match &pose {
                Some(q) => planner.plan(&start, q),
                None => planner.plan_to_pose(&start, &goal, &ik, 8),
            };
            path.and_then(|(path, _)| planner.parameterize(&path, &timing))
        };
        let timed = timed.map(|(trajectory, _)| trajectory);
        let took = begin.elapsed().as_secs_f64() * 1e3;
        match timed {
            Ok(trajectory) => {
                println!(
                    "Planned in {took:.0} ms: a motion of {:.2} s to {}",
                    trajectory.duration(),
                    list(trajectory.positions.last().map_or(&[][..], |q| q))
                );
                if options.upright.is_some() {
                    let up = from.rotation.inverse() * Vector3::z();
                    let tilt = |q: &Vec<f64>| {
                        let now = chain.forward_kinematics(q).rotation * up;
                        now.angle(&Vector3::z()).to_degrees()
                    };
                    let most = trajectory.positions.iter().map(tilt).fold(0.0, f64::max);
                    println!("  the tool tilts by {most:.1} deg at most");
                }
            }
            Err(e) => {
                fine = false;
                println!("No plan: {e}");
                let goal = pose.as_deref().map_or(Goal::Tool(&goal), Goal::Joints);
                let why = explain(&setup.scene, &start, goal, &config)?;
                println!("{why}");
            }
        }
    }

    if let Some(folder) = &options.save {
        std::fs::create_dir_all(folder)?;
        let file = real_path(&options.file);
        if made {
            // For other programs; the one written here starts from the xacro file.
            std::fs::write(folder.join("robot.urdf"), &urdf)?;
        }
        let program = program(options, &file, &setup, &start, &goal);
        std::fs::write(folder.join("main.rs"), program)?;
        std::fs::write(folder.join("robot.srdf"), setup.to_srdf())?;
        let record = PlanRecord::new(&setup.scene, &start, Goal::Tool(&goal), config);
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
    let mut options = options;
    let done = match options.check {
        true => check::check(&options, options.strict),
        false => use_moveit(&mut options).and_then(|()| run(&options)),
    };
    match done {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(e) => {
            eprintln!("{e}");
            ExitCode::from(2)
        }
    }
}
