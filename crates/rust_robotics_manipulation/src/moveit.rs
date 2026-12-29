//! Settings made for MoveIt, so that nobody has to set up an arm twice.
//!
//! A MoveIt configuration package (`*_moveit_config`) says which joints make up a
//! group, names poses, lists the links whose collisions are ignored, and has the
//! limits on velocities and accelerations. [`find`] gets those files together with
//! the URDF that they are for, and [`ArmSetup::from_moveit`](crate::ArmSetup::from_moveit)
//! makes an arm of them. The [`Srdf`] and the [`Limits`] can be read on their own.
//!
//! The settings of planners, solvers and controllers are left alone, as they are
//! for the plugins of MoveIt.

use std::collections::{BTreeSet, HashSet};
use std::path::{Path, PathBuf};

use rust_robotics_core::{RoboticsError, RoboticsResult};

pub use crate::collision::Overlooked;
use crate::files::{Files, Packages, Source};
use crate::robot_model::{Joint, JointLimits, JointType, RobotModel};
use crate::setup::{Arm, SetupConfig};
use crate::srdf_fix;
pub use crate::srdf_fix::{FixedFile, FixedSrdf};
use crate::xacro::{self, Setting};

fn invalid(what: impl Into<String>) -> RoboticsError {
    RoboticsError::InvalidParameter(what.into())
}

/// What a robot is meant for, in the words of MoveIt.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Srdf {
    pub name: String,
    pub groups: Vec<Group>,
    pub states: Vec<GroupState>,
    /// Joints between the robot and the world that only MoveIt knows of. Here the
    /// robot stands where it stands.
    pub virtual_joints: Vec<String>,
    /// Joints without a motor.
    pub passive_joints: Vec<String>,
    /// Links that are not checked against each other, and the reason given.
    pub disabled: Vec<(String, String, String)>,
}

/// Joints that are planned for together, as they are written in the file.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Group {
    pub name: String,
    /// First and last links.
    pub chains: Vec<(String, String)>,
    pub joints: Vec<String>,
    pub links: Vec<String>,
    /// Other groups that are part of it.
    pub groups: Vec<String>,
}

/// A pose with a name.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct GroupState {
    pub name: String,
    pub group: String,
    pub joints: Vec<(String, f64)>,
}

impl Srdf {
    pub fn parse(text: &str) -> RoboticsResult<Self> {
        let xml = roxmltree::Document::parse(text)
            .map_err(|e| invalid(format!("invalid SRDF XML: {e}")))?;
        let root = xml.root_element();
        if !root.has_tag_name("robot") {
            return Err(invalid("invalid SRDF: it is no <robot>"));
        }
        let text = |node: roxmltree::Node, name: &str| {
            node.attribute(name).unwrap_or_default().trim().to_string()
        };
        let mut srdf = Self {
            name: text(root, "name"),
            ..Default::default()
        };
        for node in root.children().filter(|n| n.is_element()) {
            let parts = node.children().filter(|n| n.is_element());
            match node.tag_name().name() {
                "group" => {
                    let mut group = Group {
                        name: text(node, "name"),
                        ..Default::default()
                    };
                    for part in parts {
                        match part.tag_name().name() {
                            "chain" => group
                                .chains
                                .push((text(part, "base_link"), text(part, "tip_link"))),
                            "joint" => group.joints.push(text(part, "name")),
                            "link" => group.links.push(text(part, "name")),
                            "group" => group.groups.push(text(part, "name")),
                            _ => {}
                        }
                    }
                    srdf.groups.push(group);
                }
                "group_state" => {
                    let joints = parts.filter(|n| n.has_tag_name("joint")).filter_map(|n| {
                        // Joints with several values, such as a floating base, are
                        // none of an arm.
                        let value = text(n, "value").parse::<f64>().ok()?;
                        value.is_finite().then(|| (text(n, "name"), value))
                    });
                    srdf.states.push(GroupState {
                        name: text(node, "name"),
                        group: text(node, "group"),
                        joints: joints.collect(),
                    });
                }
                "virtual_joint" => srdf.virtual_joints.push(text(node, "name")),
                "passive_joint" => srdf.passive_joints.push(text(node, "name")),
                "disable_collisions" => {
                    let pair = (text(node, "link1"), text(node, "link2"));
                    srdf.disabled.push((pair.0, pair.1, text(node, "reason")));
                }
                _ => {}
            }
        }
        Ok(srdf)
    }

    /// All joints of a group, those that do not move as well.
    pub(crate) fn joints_of<'a>(
        &self,
        group: &Group,
        model: &'a RobotModel,
        seen: &mut HashSet<String>,
    ) -> Result<Vec<&'a Joint>, String> {
        let joint = |name: &str| {
            let found = model.joint(name);
            found.ok_or_else(|| format!("the robot has no joint {name}"))
        };
        let mut all = Vec::new();
        if !seen.insert(group.name.clone()) {
            return Ok(all);
        }
        for name in &group.joints {
            if self.virtual_joints.contains(name) {
                continue;
            }
            all.push(joint(name)?);
        }
        for name in &group.links {
            if model.link(name).is_none() {
                return Err(format!("the robot has no link {name}"));
            }
            all.extend(above(model, name).next());
        }
        for (base, tip) in &group.chains {
            for link in [base, tip] {
                if model.link(link).is_none() {
                    return Err(format!("the robot has no link {link}"));
                }
            }
            let path: Vec<_> = above(model, tip).collect();
            let up_to = path.iter().position(|j| j.parent == *base);
            match up_to {
                Some(last) => all.extend(&path[..=last]),
                None if base == tip => {}
                None => return Err(format!("{tip} is not above {base}")),
            }
        }
        for name in &group.groups {
            let part = self.groups.iter().find(|g| g.name == *name);
            let part = part.ok_or_else(|| format!("there is no group {name}"))?;
            all.extend(self.joints_of(part, model, seen)?);
        }
        Ok(all)
    }

    /// The arm that a group is, or why it is none: here an arm is a row of joints
    /// with nothing beside it, so that one with its fingers is not, unless its
    /// chain says where the arm ends.
    pub fn arm(&self, group: &Group, model: &RobotModel) -> Result<Arm, String> {
        let mut all = self.joints_of(group, model, &mut HashSet::new())?;
        let mut group = group;
        let chain;
        if let [(_, tip)] = &group.chains[..] {
            chain = Group {
                chains: group.chains.clone(),
                ..Default::default()
            };
            let own = self.joints_of(&chain, model, &mut HashSet::new())?;
            let is_own = |joint: &Joint| own.iter().any(|j| j.name == joint.name);
            let last = above(model, tip).next().map(|j| &j.name[..]);
            let beyond = |joint: &Joint| {
                let mut up = above(model, &joint.parent).map(|j| &j.name[..]);
                up.any(|name| Some(name) == last)
            };
            if own.iter().any(|j| leads(j)) && all.iter().all(|j| is_own(j) || beyond(j)) {
                (all, group) = (own, &chain);
            }
        }
        let wanted: BTreeSet<&str> = (all.iter().filter(|j| leads(j)))
            .map(|j| &j.name[..])
            .collect();
        if wanted.is_empty() {
            return Err("nothing moves in it".into());
        }
        let only_chain = group.joints.is_empty() && group.links.is_empty();
        let (base, tip) = match &group.chains[..] {
            [ends] if only_chain && group.groups.is_empty() => ends.clone(),
            _ => {
                // The way to the last joint has to go by all others.
                let last = all.iter().max_by_key(|j| above(model, &j.child).count());
                let last = last.ok_or("nothing moves in it")?;
                let mut left = wanted.clone();
                let mut base = last.parent.clone();
                for joint in above(model, &last.child) {
                    if left.is_empty() {
                        break;
                    }
                    left.remove(&joint.name[..]);
                    base.clone_from(&joint.parent);
                }
                if !left.is_empty() {
                    return Err("its joints are not in one row".into());
                }
                (base, last.child.clone())
            }
        };
        let mut joints = Vec::new();
        for joint in above(model, &tip) {
            joints.extend(leads(joint).then(|| joint.name.clone()));
            if joint.parent == base {
                break;
            }
        }
        joints.reverse();
        if let Some(other) = joints.iter().find(|j| !wanted.contains(&j[..])) {
            return Err(format!(
                "it leaves out {other}, which is between its joints"
            ));
        }
        // All that moves beyond its last joint.
        let last = joints.last().and_then(|name| model.joint(name));
        let beyond = model.joints.iter().filter(|joint| {
            let mut up = above(model, &joint.child).skip(1);
            moves(joint) && up.any(|j| Some(&j.name) == last.map(|l| &l.name))
        });
        Ok(Arm {
            hand: beyond.map(|j| j.name.clone()).collect(),
            base,
            tip,
            joints,
        })
    }

    /// The links and joints that it names and the robot does not have.
    pub(crate) fn not_in(&self, model: &RobotModel) -> Vec<String> {
        self.named_in(model).1
    }

    /// Which share of the links and joints that it names the robot has.
    pub(crate) fn fits(&self, model: &RobotModel) -> f64 {
        let (all, missing) = self.named_in(model);
        (all - missing.len()) as f64 / all.max(1) as f64
    }

    /// How many links and joints it names, and those that the robot does not have.
    fn named_in(&self, model: &RobotModel) -> (usize, Vec<String>) {
        let links: HashSet<&str> = model.links.iter().map(|l| &l.name[..]).collect();
        let joints: HashSet<&str> = model.joints.iter().map(|j| &j.name[..]).collect();
        let mut named = BTreeSet::new();
        for group in &self.groups {
            let ends = group.chains.iter().flat_map(|(a, b)| [a, b]);
            named.extend(ends.chain(&group.links).map(|l| (true, &l[..])));
            let joints = group.joints.iter();
            let joints = joints.filter(|j| !self.virtual_joints.contains(j));
            named.extend(joints.map(|j| (false, &j[..])));
        }
        for (a, b, _) in &self.disabled {
            named.extend([(true, &a[..]), (true, &b[..])]);
        }
        let missing = named.iter().filter(|(link, name)| match link {
            true => !links.contains(name),
            false => !joints.contains(name),
        });
        let missing = missing.map(|(_, name)| name.to_string()).collect();
        (named.len(), missing)
    }
}

fn moves(joint: &Joint) -> bool {
    let kinds = [
        JointType::Revolute,
        JointType::Continuous,
        JointType::Prismatic,
    ];
    kinds.contains(&joint.joint_type)
}

/// Moves, and does not just follow another joint.
pub(crate) fn leads(joint: &Joint) -> bool {
    moves(joint) && joint.mimic.is_none()
}

/// The joints from a link up to the root.
fn above<'a>(model: &'a RobotModel, link: &str) -> impl Iterator<Item = &'a Joint> {
    let parent = |link: &str| model.joints.iter().find(|j| j.child == link);
    // No more than there are, should they go in a circle.
    std::iter::successors(parent(link), move |j| parent(&j.parent)).take(model.joints.len())
}

/// What a `joint_limits.yaml` says of one joint.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Limit {
    /// \[rad\] or \[m\]
    pub min_position: Option<f64>,
    pub max_position: Option<f64>,
    pub max_velocity: Option<f64>,
    pub max_acceleration: Option<f64>,
    pub max_jerk: Option<f64>,
}

/// A `joint_limits.yaml`, which goes before what the URDF says.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Limits {
    pub joints: Vec<(String, Limit)>,
    /// How fast MoveIt moves unless it is told otherwise, 1 for the limits.
    pub velocity_scaling: Option<f64>,
    pub acceleration_scaling: Option<f64>,
}

impl Limits {
    pub fn parse(text: &str) -> RoboticsResult<Self> {
        let all = xacro::settings(text)
            .map_err(|e| invalid(format!("invalid YAML of joint limits: {e}")))?;
        let share = |name: &str| {
            let share = all.get(name).and_then(Setting::number);
            share.filter(|&share| share > 0.0 && share <= 1.0)
        };
        let mut limits = Self {
            joints: Vec::new(),
            velocity_scaling: share("default_velocity_scaling_factor"),
            acceleration_scaling: share("default_acceleration_scaling_factor"),
        };
        let Some(Setting::Map(joints)) = all.get("joint_limits") else {
            return Ok(limits);
        };
        for (name, joint) in joints {
            // Without `has_...` it counts, as long as that does not say no.
            let of = |name: &str, has: &str| {
                let off = matches!(joint.get(has), Some(Setting::Bool(false)));
                let value = joint.get(name).and_then(Setting::number);
                value.filter(|v| !off && v.is_finite())
            };
            let positive = |name: &str, has: &str| of(name, has).filter(|&v| v > 0.0);
            let limit = Limit {
                min_position: of("min_position", "has_position_limits"),
                max_position: of("max_position", "has_position_limits"),
                max_velocity: positive("max_velocity", "has_velocity_limits"),
                max_acceleration: positive("max_acceleration", "has_acceleration_limits"),
                max_jerk: positive("max_jerk", "has_jerk_limits"),
            };
            limits.joints.push((name.clone(), limit));
        }
        Ok(limits)
    }

    pub fn of(&self, joint: &str) -> Limit {
        let mut all = self.joints.iter();
        let found = all.find(|(name, _)| name == joint);
        found.map(|(_, limit)| *limit).unwrap_or_default()
    }

    /// Puts positions and velocities into the robot. Returns the joints that may
    /// go further now than the URDF lets them.
    pub(crate) fn apply(&self, model: &mut RobotModel) -> Vec<String> {
        let mut wider = Vec::new();
        for joint in model.joints.iter_mut().filter(|j| moves(j)) {
            let limit = self.of(&joint.name);
            let turns = joint.joint_type == JointType::Continuous;
            let places = limit.min_position.or(limit.max_position);
            if joint.limits.is_none() && places.or(limit.max_velocity).is_none() {
                continue;
            }
            let old = joint.limits;
            let new = joint.limits.get_or_insert(JointLimits {
                lower: 0.0,
                upper: 0.0,
                velocity: 0.0,
                effort: 0.0,
            });
            new.velocity = limit.max_velocity.unwrap_or(new.velocity);
            if turns {
                continue;
            }
            new.lower = limit.min_position.unwrap_or(new.lower);
            new.upper = limit.max_position.unwrap_or(new.upper);
            // Digits that were cut off do not count.
            const SAME: f64 = 1e-2;
            if old.is_some_and(|old| new.lower < old.lower - SAME || new.upper > old.upper + SAME) {
                wider.push(joint.name.clone());
            }
        }
        wider
    }
}

/// The files that say how MoveIt is to use a robot.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MoveItFiles {
    /// The robot, a URDF or a [`xacro`] file.
    pub urdf: PathBuf,
    /// A xacro file as well, if it ends in that.
    pub srdf: PathBuf,
    pub joint_limits: Option<PathBuf>,
    /// For both, with those of the package first.
    pub xacro_arguments: Vec<(String, String)>,
    /// Which share of the links and joints that the SRDF names the robot has.
    pub fits: f64,
}

impl MoveItFiles {
    /// Sets an arm up with them, and with the other settings of `config`.
    pub fn config(&self, config: &SetupConfig) -> SetupConfig {
        SetupConfig {
            srdf: Some(self.srdf.clone()),
            joint_limits: self.joint_limits.clone(),
            xacro_arguments: self.xacro_arguments.clone(),
            ..config.clone()
        }
    }

    /// The files of the package without the lines that let these links go through
    /// each other, see [`ArmSetup::overlooked`](crate::ArmSetup::overlooked). For
    /// those who go on with MoveIt. Nothing is written.
    pub fn without(
        &self,
        overlooked: &[Overlooked],
        package_dirs: &[PathBuf],
    ) -> RoboticsResult<FixedSrdf> {
        let arguments = &self.xacro_arguments;
        srdf_fix::fix_from(
            &self.srdf,
            package_dirs,
            Source::Disk,
            arguments,
            overlooked,
        )
    }

    /// The same with files in memory.
    pub fn without_in_files(
        &self,
        overlooked: &[Overlooked],
        files: &Files,
    ) -> RoboticsResult<FixedSrdf> {
        let arguments = &self.xacro_arguments;
        srdf_fix::fix_from(&self.srdf, &[], Source::Files(files), arguments, overlooked)
    }
}

/// What an arm has from its SRDF and its joint limits.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MoveItSettings {
    /// All that the file says.
    pub srdf: Srdf,
    /// The group that is the arm, unless its links were chosen otherwise.
    pub group: Option<String>,
    /// All groups that are an arm.
    pub arms: Vec<(String, Arm)>,
    /// The others, and why they are none.
    pub others: Vec<(String, String)>,
    /// Poses with a name, for the joints of the arm.
    pub states: Vec<(String, Vec<f64>)>,
    /// How fast MoveIt moves it, 1 for the limits.
    pub velocity_scaling: f64,
    pub acceleration_scaling: f64,
}

/// Why no files were found that go together.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MoveItError {
    pub what: String,
    /// Packages that are needed and were not found.
    pub missing_packages: Vec<String>,
    /// SRDF files of different robots, one of which is to be chosen.
    pub choices: Vec<PathBuf>,
}

impl std::fmt::Display for MoveItError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.what)
    }
}

impl std::error::Error for MoveItError {}

impl From<MoveItError> for RoboticsError {
    fn from(error: MoveItError) -> Self {
        invalid(error.what)
    }
}

/// Finds the files of a MoveIt configuration package, given its folder or one SRDF
/// file in it, and the robot that it is for, if that is not given as `urdf`.
/// Packages are looked for in `package_dirs`, next to the folder, and where a ROS
/// that is set up has them.
pub fn find(
    path: impl AsRef<Path>,
    urdf: Option<&Path>,
    arguments: &[(String, String)],
    package_dirs: &[PathBuf],
) -> Result<MoveItFiles, MoveItError> {
    let path = path.as_ref();
    let full = path.canonicalize().unwrap_or(path.to_path_buf());
    // Those around the folder itself are looked at as well.
    let packages = Packages::new(&full.join("package.xml"), package_dirs, Source::Disk);
    find_in(&packages, &full, urdf, arguments)
}

/// The same with files in memory, of which those that end in `.urdf`, `.srdf`,
/// `.xacro`, `.yaml`, `package.xml` and `.setup_assistant` need their contents.
pub fn find_in_files(
    files: &Files,
    path: impl AsRef<Path>,
    urdf: Option<&Path>,
    arguments: &[(String, String)],
) -> Result<MoveItFiles, MoveItError> {
    let path = path.as_ref();
    let packages = Packages::new(&path.join("package.xml"), &[], Source::Files(files));
    find_in(&packages, path, urdf, arguments)
}

/// Whether this is the name of an SRDF file, made with xacro or not.
pub fn is_srdf(path: &Path) -> bool {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    name.ends_with(".srdf") || name.ends_with(".srdf.xacro")
}

fn is_urdf(path: &Path) -> bool {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    name.ends_with(".urdf") || name.ends_with(".xacro") && !name.ends_with(".srdf.xacro")
}

/// The name up to the first dot.
fn stem(path: &Path) -> String {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    name.split('.').next().unwrap_or_default().to_string()
}

/// All files in a folder and those in it, sorted.
fn walk(source: Source, dir: &Path, deep: usize, found: &mut Vec<PathBuf>) {
    for name in source.names(dir) {
        let path = dir.join(name);
        if source.is_file(&path) {
            found.push(path);
        } else if deep > 0 {
            walk(source, &path, deep - 1, found);
        }
    }
}

fn text(source: Source, path: &Path) -> Option<String> {
    String::from_utf8(source.read(path).ok()?).ok()
}

/// How deep down files are looked for.
const DEEP: usize = 5;

/// Reads an SRDF, made from xacro if need be.
pub(crate) fn read_srdf(
    path: &Path,
    packages: &Packages,
    arguments: &[(String, String)],
) -> RoboticsResult<Srdf> {
    Srdf::parse(&read_srdf_text(path, packages, arguments)?.0)
}

/// The text that it comes to, and the files that it is made of.
pub(crate) fn read_srdf_text(
    path: &Path,
    packages: &Packages,
    arguments: &[(String, String)],
) -> RoboticsResult<(String, Vec<PathBuf>)> {
    if path.extension().is_some_and(|e| e == "xacro") {
        let made = xacro::expand(None, path, packages, arguments)?;
        return Ok((made.urdf, made.files));
    }
    let text = String::from_utf8(packages.read(path)?)
        .map_err(|_| invalid(format!("'{}' is no text", path.display())))?;
    Ok((text, vec![path.to_path_buf()]))
}

fn find_in(
    packages: &Packages,
    path: &Path,
    urdf: Option<&Path>,
    given: &[(String, String)],
) -> Result<MoveItFiles, MoveItError> {
    let source = packages.source;
    let error = |what: String| MoveItError {
        what,
        ..Default::default()
    };
    // The folder, and the SRDF files to choose from.
    let mut srdfs = Vec::new();
    let mut all = Vec::new();
    let root = if source.is_file(path) {
        srdfs.push(path.to_path_buf());
        let mut up = path.ancestors().skip(1);
        let package = up.find(|dir| source.is_file(&dir.join("package.xml")));
        let root = package.or(path.parent()).unwrap_or(path);
        walk(source, root, DEEP, &mut all);
        root
    } else {
        walk(source, path, DEEP, &mut all);
        srdfs.extend(all.iter().filter(|p| is_srdf(p)).cloned());
        path
    };
    let mut arguments = Vec::new();

    // What the Setup Assistant noted down.
    let noted = text(source, &root.join(".setup_assistant"));
    let noted = noted.and_then(|text| xacro::settings(&text).ok());
    let noted = noted.as_ref();
    let noted = noted.and_then(|all| all.get("moveit_setup_assistant_config"));
    let of = |part: &str, name: &str| {
        let part = noted?.get(part).or(noted?.get(&part.to_lowercase()))?;
        match part.get(name)? {
            Setting::Text(text) if !text.trim().is_empty() => Some(text.trim().to_string()),
            _ => None,
        }
    };
    let mut candidates = Vec::new();
    let mut missing = Vec::new();
    let of_noted = (of("URDF", "package"), of("URDF", "relative_path"));
    // With the arguments that it was used with, if it is that one.
    let mut is_noted = urdf.is_none();
    if let Some(urdf) = urdf {
        candidates.push(urdf.to_path_buf());
        let noted = of_noted
            .1
            .as_ref()
            .and_then(|file| Path::new(file).file_name());
        is_noted = noted.is_some() && noted == urdf.file_name();
    } else if let (Some(package), Some(file)) = of_noted {
        match packages.package(&package) {
            Some(dir) if source.is_file(&dir.join(&file)) => candidates.push(dir.join(&file)),
            // The MoveIt package may have one that includes it.
            _ => missing.push(package),
        }
    }
    if is_noted {
        let words = of("URDF", "xacro_args").unwrap_or_default();
        let words = words.split_whitespace();
        let pairs = words.filter_map(|word| word.split_once(":="));
        arguments.extend(pairs.map(|(name, value)| (name.to_string(), value.to_string())));
    }
    arguments.retain(|(name, _)| given.iter().all(|(n, _)| n != name));
    arguments.extend_from_slice(given);
    if srdfs.len() > 1 {
        let noted = of("SRDF", "relative_path").map(|file| root.join(file));
        if let Some(noted) = noted.filter(|n| srdfs.contains(n)) {
            srdfs = vec![noted];
        }
    }

    // Those that are only a part of others have no groups. If there is one only,
    // it is meant all the same.
    let alone = srdfs.len() == 1;
    let mut why = None;
    let mut read: Vec<(PathBuf, Srdf)> = Vec::new();
    for path in srdfs {
        match read_srdf(&path, packages, &arguments) {
            Ok(srdf) if alone || !srdf.groups.is_empty() => read.push((path, srdf)),
            Ok(_) => {}
            Err(e) => why = Some(format!("{}: {e}", path.display())),
        }
    }
    if read.is_empty() {
        return Err(error(why.unwrap_or_else(|| {
            format!("found no SRDF file with a group in '{}'", root.display())
        })));
    }

    if candidates.is_empty() {
        candidates.extend(all.iter().filter(|p| is_urdf(p)).cloned());
    }
    let model = |path: &Path| {
        let text = text(source, path)?;
        let urdf = match xacro::is_xacro(&text) || path.extension()? == "xacro" {
            true => {
                let made = xacro::expand_closest(path, packages, &arguments);
                made.ok()?.urdf
            }
            false => text,
        };
        let model = RobotModel::from_urdf_str(&urdf).ok()?;
        model.joints.iter().any(moves).then_some(model)
    };
    // How well they go together: the share of what the SRDF names, and whether
    // the files are called the same.
    let pair = |candidates: &[PathBuf]| {
        let mut pairs = Vec::new();
        for urdf in candidates {
            let Some(model) = model(urdf) else { continue };
            for (k, (path, srdf)) in read.iter().enumerate() {
                let same = stem(path) == stem(urdf);
                let named = same || srdf.name == stem(urdf) || srdf.name == model.name;
                pairs.push((srdf.fits(&model), same, named, k, urdf.clone()));
            }
        }
        /// Some links are often left from an older version.
        const ENOUGH: f64 = 0.6;
        pairs.retain(|p| p.0 >= ENOUGH || urdf.is_some());
        let rank = |p: &(f64, bool, bool, usize, PathBuf)| {
            let ending = p.4.extension().unwrap_or_default() == "xacro";
            let whole = p.4.to_string_lossy().ends_with(".urdf.xacro");
            (p.1, p.2, !ending || whole)
        };
        pairs.sort_by(|a, b| {
            let by_name = rank(b).cmp(&rank(a));
            b.0.total_cmp(&a.0).then(by_name).then(a.3.cmp(&b.3))
        });
        pairs
    };
    let mut pairs = pair(&candidates);
    if pairs.is_empty() && urdf.is_none() {
        // In the packages that it needs, and those that have a file of that name.
        let manifest = text(source, &root.join("package.xml")).unwrap_or_default();
        let manifest = roxmltree::Document::parse(&manifest);
        let mut needed = BTreeSet::new();
        for node in manifest.iter().flat_map(|xml| xml.descendants()) {
            if node.tag_name().name().ends_with("depend") {
                needed.extend(node.text().map(|name| name.trim().to_string()));
            }
        }
        const OF_ROBOTS: [&str; 5] = ["description", "support", "urdf", "resources", "robot"];
        needed.retain(|name| {
            let own = root.file_name().is_some_and(|n| n == &name[..]);
            !own && !name.contains("moveit_config") && OF_ROBOTS.iter().any(|w| name.contains(w))
        });
        let mut dirs = Vec::new();
        for name in &needed {
            match packages.package(name) {
                Some(dir) => dirs.push(dir),
                None => missing.push(name.clone()),
            }
        }
        let in_all = |dirs: &[PathBuf]| {
            let mut files = Vec::new();
            for dir in dirs {
                walk(source, dir, DEEP, &mut files);
            }
            files.retain(|p| is_urdf(p));
            files
        };
        pairs = pair(&in_all(&dirs));
        let names: Vec<String> = read.iter().map(|(path, _)| stem(path)).collect();
        let fine = |pairs: &[(f64, bool, bool, usize, PathBuf)]| pairs.iter().any(|p| p.2);
        if !fine(&pairs) {
            let beside = root.parent().map_or(Vec::new(), |dir| {
                let all = source.names(dir).into_iter().filter(|name| {
                    OF_ROBOTS.iter().any(|w| name.contains(w)) && !needed.contains(name)
                });
                all.map(|name| dir.join(name)).collect()
            });
            let mut same = in_all(&beside);
            same.retain(|p| names.contains(&stem(p)));
            let more = pair(&same);
            if fine(&more) {
                pairs = more;
            }
        }
    }
    let Some(best) = pairs.first().cloned() else {
        let what = match missing.is_empty() {
            true => format!(
                "found no URDF that '{}' is for; name it as well",
                read[0].0.display()
            ),
            false => format!(
                "the robot is in the package {}, which was not found",
                missing.join(" or ")
            ),
        };
        return Err(MoveItError {
            missing_packages: missing,
            ..error(what)
        });
    };
    // As good as the best, but for another robot.
    let as_good = |p: &&(f64, bool, bool, usize, PathBuf)| {
        p.3 != best.3 && p.0 >= best.0 && (p.1, p.2) == (best.1, best.2)
    };
    let mut others: BTreeSet<usize> = pairs.iter().filter(as_good).map(|p| p.3).collect();
    // The same file twice, before and after xacro, is one.
    let name = |k: usize| stem(&read[k].0);
    others.retain(|&k| name(k) != name(best.3));
    if !others.is_empty() {
        others.insert(best.3);
        let choices: Vec<PathBuf> = others.iter().map(|&k| read[k].0.clone()).collect();
        let names = choices.iter().map(|c| {
            let name = c.strip_prefix(root).unwrap_or(c);
            name.display().to_string()
        });
        let names: Vec<String> = names.collect();
        return Err(MoveItError {
            what: format!(
                "'{}' is for several robots: give the SRDF file of yours, one of {}",
                root.display(),
                names.join(", ")
            ),
            choices,
            ..Default::default()
        });
    }
    let srdf = read[best.3].0.clone();

    // The limits closest to the SRDF, or those beside the robot.
    let near = |file: &Path| {
        let dir = file.parent().map(Path::to_path_buf);
        let config = dir
            .iter()
            .filter_map(|dir| Some(dir.parent()?.join("config")));
        let config = config.collect::<Vec<_>>();
        dir.into_iter().chain(config)
    };
    let named = [
        "joint_limits.yaml".to_string(),
        format!("{}_joint_limits.yaml", stem(&srdf)),
    ];
    let own = near(&srdf).chain([root.join("config")]);
    let own = own.flat_map(|dir| named.each_ref().map(|name| dir.join(name)));
    let of_robot = near(&best.4).map(|dir| dir.join(&named[1]));
    let joint_limits = own.chain(of_robot).find(|file| source.is_file(file));
    Ok(MoveItFiles {
        urdf: best.4,
        srdf,
        joint_limits,
        xacro_arguments: arguments,
        fits: best.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sample_robots::{arm6_with_fingers, ARM6_URDF};
    use crate::setup::{ArmSetup, Finding};

    /// The sample with names that are easy to count.
    fn numbered(urdf: &str) -> String {
        let names = [
            "shoulder_pan",
            "shoulder_lift",
            "elbow",
            "wrist_1",
            "wrist_2",
            "wrist_3",
        ];
        let mut urdf = urdf.to_string();
        for (k, name) in names.iter().enumerate() {
            urdf = urdf.replace(&format!("\"{name}\""), &format!("\"joint{}\"", k + 1));
        }
        urdf
    }

    fn arms(groups: &str) -> Vec<Result<Arm, String>> {
        let model = RobotModel::from_urdf_str(&numbered(&arm6_with_fingers())).unwrap();
        let srdf = format!("<robot name='a'><virtual_joint name='to_world' type='fixed' parent_frame='world' child_link='base_link'/>{groups}</robot>");
        let srdf = Srdf::parse(&srdf).unwrap();
        srdf.groups.iter().map(|g| srdf.arm(g, &model)).collect()
    }

    #[test]
    fn a_group_is_an_arm_however_it_is_written() {
        let joints: String = (1..=6)
            .map(|k| format!("<joint name='joint{k}'/>"))
            .collect();
        let all = arms(&format!(
            "<group name='chain'><chain base_link='base_link' tip_link='tool0'/></group>
            <group name='joints'><joint name='to_world'/>{joints}</group>
            <group name='same'><group name='joints'/></group>
            <group name='half'><joint name='joint1'/><joint name='joint2'/></group>
            <group name='gap'><joint name='joint1'/><joint name='joint3'/></group>
            <group name='circle'><group name='circle'/></group>
            <group name='wrong'><joint name='nothing'/></group>
            <group name='none'><group name='nothing'/></group>"
        ));
        let six: Vec<String> = (1..=6).map(|k| format!("joint{k}")).collect();
        for arm in &all[..3] {
            assert_eq!(arm.as_ref().unwrap().joints, six);
        }
        let chain = all[0].as_ref().unwrap();
        assert_eq!((&chain.base[..], &chain.tip[..]), ("base_link", "tool0"));
        assert!(!chain.hand.is_empty());
        assert_eq!(all[3].as_ref().unwrap().joints, six[..2]);
        let why = |k: usize| all[k].clone().unwrap_err();
        assert!(why(4).contains("leaves out joint2"), "{}", why(4));
        assert!(why(5).contains("nothing moves"));
        assert!(why(6).contains("no joint nothing"));
        assert!(why(7).contains("no group nothing"));
        assert!(Srdf::parse("<robot").is_err() && Srdf::parse("<sdf/>").is_err());
    }

    #[test]
    fn limits_go_before_those_of_the_urdf() {
        let limits = Limits::parse(
            "default_velocity_scaling_factor: 0.1
joint_limits:
  joint1:
    has_velocity_limits: true
    max_velocity: 1
    has_acceleration_limits: false
    max_acceleration: 9.0
    has_jerk_limits: yes
    max_jerk: 50.0
  joint2: {min_position: -9.0, max_position: 0.5, max_acceleration: 3}",
        )
        .unwrap();
        assert_eq!(limits.velocity_scaling, Some(0.1));
        assert_eq!(limits.acceleration_scaling, None);
        let first = limits.of("joint1");
        assert_eq!(
            (first.max_velocity, first.max_acceleration),
            (Some(1.0), None)
        );
        assert_eq!(first.max_jerk, Some(50.0));
        assert_eq!(limits.of("other"), Limit::default());
        let mut model = RobotModel::from_urdf_str(&numbered(ARM6_URDF)).unwrap();
        assert_eq!(limits.apply(&mut model), ["joint2"]);
        let of = |name: &str| model.joint(name).unwrap().limits.unwrap();
        assert_eq!(of("joint1").velocity, 1.0);
        assert_eq!((of("joint2").lower, of("joint2").upper), (-9.0, 0.5));
        assert!(Limits::parse("a: [").is_err());
        assert_eq!(Limits::parse("").unwrap(), Limits::default());
    }

    const XML: fn(&str, &str) -> String = |name, needs| {
        format!("<package><name>{name}</name><exec_depend>{needs}</exec_depend></package>")
    };

    /// Two robots, and settings for MoveIt.
    fn folders() -> Files {
        let mut files = Files::default();
        let mut add = |path: &str, text: &str| files.add(path, Some(text.as_bytes().to_vec()));
        add("arm_description/package.xml", &XML("arm_description", ""));
        add("arm_description/urdf/small.urdf", &numbered(ARM6_URDF));
        add("arm_description/urdf/large.urdf", &numbered(ARM6_URDF));
        let group = "<group name='arm'><chain base_link='base_link' tip_link='tool0'/></group>";
        let config = "arm_moveit_config/config";
        for name in ["small", "large"] {
            let srdf = format!("<robot name='{name}'>{group}</robot>");
            add(&format!("{config}/{name}.srdf"), &srdf);
        }
        add(&format!("{config}/joint_limits.yaml"), "joint_limits: {}");
        add(
            "arm_moveit_config/package.xml",
            &XML("arm_moveit_config", "arm_description"),
        );
        files
    }

    #[test]
    fn finds_what_goes_together() {
        let mut files = folders();
        let find = |files: &Files, path: &str, urdf: Option<&str>| {
            find_in_files(files, path, urdf.map(Path::new), &[])
        };
        let several = find(&files, "arm_moveit_config", None).unwrap_err();
        assert_eq!(several.choices.len(), 2);
        assert!(several.what.contains("config/large.srdf"), "{several}");
        let large = Path::new("arm_moveit_config/config/large.srdf");
        let by_robot = find(
            &files,
            "arm_moveit_config",
            Some("arm_description/urdf/large.urdf"),
        );
        assert_eq!(by_robot.unwrap().srdf, large);
        let by_srdf = find(&files, "arm_moveit_config/config/large.srdf", None).unwrap();
        assert_eq!(by_srdf.urdf, Path::new("arm_description/urdf/large.urdf"));
        let limits = Path::new("arm_moveit_config/config/joint_limits.yaml");
        assert_eq!(by_srdf.joint_limits.as_deref(), Some(limits));

        // The Setup Assistant wrote down which.
        let noted = "moveit_setup_assistant_config:
  URDF: {package: arm_description, relative_path: urdf/small.urdf, xacro_args: 'a:=1 b:=2'}
  SRDF: {relative_path: config/small.srdf}";
        let noted_at = "arm_moveit_config/.setup_assistant";
        files.add(noted_at, Some(noted.as_bytes().to_vec()));
        let found = find_in_files(
            &files,
            "arm_moveit_config",
            None,
            &[("b".into(), "3".into())],
        );
        let found = found.unwrap();
        assert_eq!(found.urdf, Path::new("arm_description/urdf/small.urdf"));
        let given = [("a", "1"), ("b", "3")].map(|(a, b)| (a.to_string(), b.to_string()));
        assert_eq!(found.xacro_arguments, given);
        let small = Some("arm_description/urdf/small.urdf");
        let same = find(&files, "arm_moveit_config", small).unwrap();
        assert_eq!(same.xacro_arguments[0], given[0]);

        let elsewhere = noted.replace("arm_description", "other_description");
        let mut alone = Files::default();
        alone.add(noted_at, Some(elsewhere.into_bytes()));
        let group = "<robot name='a'><group name='arm'><joint name='j'/></group></robot>";
        alone.add(
            "arm_moveit_config/config/small.srdf",
            Some(group.as_bytes().to_vec()),
        );
        let error = find(&alone, "arm_moveit_config", None).unwrap_err();
        assert_eq!(error.missing_packages, ["other_description"]);
        assert!(find(&files, "arm_description", None).is_err());
    }

    #[test]
    fn sets_up_an_arm_as_in_moveit() {
        let mut files = folders();
        let pose = |name: &str, second: f64| {
            let joints: String = (1..=6)
                .map(|k| {
                    let q = if k == 2 { second } else { 0.1 };
                    format!("<joint name='joint{k}' value='{q}'/>")
                })
                .collect();
            format!("<group_state name='{name}' group='arm'>{joints}</group_state>")
        };
        let model = RobotModel::from_urdf_str(&numbered(ARM6_URDF)).unwrap();
        let mut pairs = String::new();
        for a in &model.links {
            for b in &model.links {
                let (a, b) = (&a.name, &b.name);
                pairs += &format!("<disable_collisions link1='{a}' link2='{b}' reason='Never'/>");
            }
        }
        let srdf = format!(
            "<robot name='small'><group name='arm'><chain base_link='base_link' tip_link='tool0'/></group>
            {}{}<group_state name='part' group='arm'><joint name='joint1' value='0'/></group_state>{pairs}
            <disable_collisions link1='smart_panel' link2='link1' reason='Never'/></robot>",
            pose("home", 0.2),
            pose("beyond", 50.0)
        );
        let path = "arm_moveit_config/config/small.srdf";
        files.add(path, Some(srdf.into_bytes()));
        let limits = "{default_velocity_scaling_factor: 0.5, joint_limits: {joint1: {max_acceleration: 4.0}}}";
        let at = "arm_moveit_config/config/joint_limits.yaml";
        files.add(at, Some(limits.as_bytes().to_vec()));
        let found = find_in_files(&files, path, None, &[]).unwrap();
        let config = SetupConfig {
            samples: 2_000,
            ..Default::default()
        };
        let set_up = |config: &SetupConfig| ArmSetup::from_files(&files, &found.urdf, config);
        let arm = set_up(&found.config(&config)).unwrap();
        let known = arm.moveit.as_ref().unwrap();
        assert_eq!(known.group.as_deref(), Some("arm"));
        assert_eq!(arm.home, [0.1, 0.2, 0.1, 0.1, 0.1, 0.1]);
        assert_eq!(arm.state("home"), Some(&arm.home[..]));
        assert_eq!(arm.state("beyond"), None);
        assert_eq!(arm.timing().velocity_scaling, 0.5);
        assert_eq!(arm.scene.chain().joints()[0].max_acceleration, 4.0);
        // It says never of all pairs, some of which do touch: they are checked.
        let mut wrong = 0;
        for finding in &arm.findings {
            match finding {
                Finding::NotNever {
                    first,
                    second,
                    state,
                    ..
                } => {
                    wrong += 1;
                    let touches = arm.scene.contacts(state);
                    let is_it =
                        |a: &str, b: &str| (a, b) == (first, second) || (b, a) == (first, second);
                    assert!(touches.iter().any(|t| is_it(&t.first, &t.second)));
                }
                Finding::BadPose { name, why } => match &name[..] {
                    "beyond" => assert!(why.contains("joint2 is at 50"), "{why}"),
                    _ => assert!(name == "part" && why.contains("joint2"), "{why}"),
                },
                Finding::NotThere(names) => assert_eq!(names[..], ["smart_panel"]),
                Finding::Accelerations(all) => assert_eq!(all.len(), 5),
                Finding::Slowed { velocity, .. } => assert_eq!(*velocity, 0.5),
                _ => {}
            }
        }
        assert!(wrong > 0);
        assert!(
            arm.findings
                .iter()
                .filter(|f| matches!(f, Finding::BadPose { .. }))
                .count()
                == 2
        );

        let other = SetupConfig {
            group: Some("legs".into()),
            ..found.config(&config)
        };
        let error = set_up(&other).unwrap_err().to_string();
        assert!(error.contains("'legs'; there is arm"), "{error}");
    }

    /// Two arms with a line each for links that fold onto each other, and one for
    /// links that stay apart, made with a macro from another file.
    fn wrong_settings(files: &mut Files) -> Vec<(String, String)> {
        let link = |name: &str, at: f64| {
            format!("<link name='{name}'><collision><origin xyz='{at} 0 0'/><geometry><box size='0.3 0.05 0.05'/></geometry></collision></link>")
        };
        let joint = |name: &str, parent: &str, child: &str, xyz: &str| {
            format!("<joint name='{name}' type='revolute'><parent link='{parent}'/><child link='{child}'/><origin xyz='{xyz}'/><axis xyz='0 0 1'/><limit lower='-3' upper='3' velocity='1' effort='1'/></joint>")
        };
        let mut urdf = "<robot name='two'><link name='world'/>".to_string();
        for (k, side) in ["l_", "r_"].iter().enumerate() {
            let of = |name: &str| format!("{side}{name}");
            for (n, at) in [("a", 0.2), ("b", 0.2), ("c", 0.2)] {
                urdf += &link(&of(n), at);
            }
            let far = format!("0 {} 0", 5 * k);
            urdf += &joint(&of("j1"), "world", &of("a"), &far);
            urdf += &joint(&of("j2"), &of("a"), &of("b"), "0.4 0 0");
            urdf += &joint(&of("j3"), &of("b"), &of("c"), "0.4 0 0");
        }
        urdf += "</robot>";
        files.add("two_description/two.urdf", Some(urdf.into_bytes()));
        let xacro = "xmlns:xacro='http://www.ros.org/wiki/xacro'";
        let half = format!(
            "<robot {xacro}>\r\n<xacro:macro name='half' params='side'>
  <group name='${{side}}arm'><chain base_link='world' tip_link='${{side}}c'/></group>
  <disable_collisions link1='${{side}}a' link2='${{side}}b' reason='Adjacent'/>
  <disable_collisions link1='${{side}}c' link2='${{side}}a'
      reason='Never'/>  <!-- kept -->
</xacro:macro></robot>"
        );
        files.add(
            "two_moveit_config/config/half.xacro",
            Some(half.into_bytes()),
        );
        let whole = format!(
            "<robot name='two' {xacro}><xacro:include filename='half.xacro'/>
<xacro:half side='l_'/><xacro:half side='r_'/>
<disable_collisions link1='l_c' link2='r_c' reason='Never'/></robot>"
        );
        let at = "two_moveit_config/config/two.srdf.xacro";
        files.add(at, Some(whole.into_bytes()));
        let xml = XML("two_moveit_config", "two_description");
        files.add("two_moveit_config/package.xml", Some(xml.into_bytes()));
        [("l_c", "l_a"), ("r_c", "r_a")]
            .map(|(a, b)| (a.to_string(), b.to_string()))
            .to_vec()
    }

    #[test]
    fn takes_out_the_lines_that_are_wrong() {
        let mut files = Files::default();
        let wrong = wrong_settings(&mut files);
        let found = find_in_files(&files, "two_moveit_config", None, &[]).unwrap();
        let config = found.config(&SetupConfig {
            samples: 500,
            ..Default::default()
        });
        // The other arm is looked at as well.
        let arm = ArmSetup::from_files(&files, &found.urdf, &config).unwrap();
        let overlooked = arm.overlooked(&config);
        let sorted = |a: &str, b: &str| (a.min(b).to_string(), a.max(b).to_string());
        let mut pairs: Vec<_> = (overlooked.iter())
            .map(|o| sorted(&o.first, &o.second))
            .collect();
        pairs.sort();
        let expected: Vec<_> = wrong.iter().map(|(a, b)| sorted(a, b)).collect();
        assert_eq!(pairs, expected);
        for pair in &overlooked {
            assert!(pair.unseen && !pair.mostly() && pair.share > 0.0, "{pair}");
            let state: Vec<_> = pair.state.iter().map(|(name, _)| &name[2..]).collect();
            assert_eq!(state, ["j2", "j3"]);
        }

        // One line in the macro is for both, and all else stays.
        let fixed = found.without_in_files(&overlooked, &files).unwrap();
        assert!(!fixed.expanded && fixed.also.is_empty());
        let [file] = &fixed.files[..] else {
            panic!("{fixed:?}")
        };
        let half = Path::new("two_moveit_config/config/half.xacro");
        assert_eq!((file.path.as_path(), file.original.as_path()), (half, half));
        assert_eq!(file.lines, [5]);
        let line = "<disable_collisions link1='${side}c' link2='${side}a'\n      reason='Never'/>";
        let before = files.text(half).unwrap();
        let after = before.replace(line, &format!("<!-- They do touch: {line} -->"));
        assert_eq!(file.text, after);
        files.add(half, Some(file.text.clone().into_bytes()));
        let again = ArmSetup::from_files(&files, &found.urdf, &config).unwrap();
        assert_eq!(again.overlooked(&config), []);

        // With one of them only, the other comes along.
        let mut files = Files::default();
        wrong_settings(&mut files);
        let fixed = found.without_in_files(&overlooked[..1], &files).unwrap();
        assert_eq!(fixed.also.len(), 1);

        // Lines that nobody can find in the file: what xacro makes is taken.
        let hidden = files.text(half).unwrap().replace(
            line,
            "<xacro:property name='tag' value='disable_collisions'/><xacro:element xacro:name='${tag}' link1='${side}c' link2='${side}a' reason='Never'/>",
        );
        files.add(half, Some(hidden.into_bytes()));
        let fixed = found.without_in_files(&overlooked, &files).unwrap();
        assert!(fixed.expanded);
        let file = &fixed.files[0];
        assert_eq!(file.path, Path::new("two_moveit_config/config/two.srdf"));
        let srdf = Srdf::parse(&file.text).unwrap();
        assert_eq!((srdf.groups.len(), srdf.disabled.len()), (2, 3));
        assert_eq!(
            found.without_in_files(&[], &files).unwrap(),
            FixedSrdf::default()
        );
    }

    #[test]
    fn a_pose_that_somebody_named_is_believed() {
        let mut files = Files::default();
        wrong_settings(&mut files);
        let at = "two_moveit_config/config/two.srdf.xacro";
        let pose = "<group_state name='folded' group='l_arm'><joint name='l_j1' value='0'/><joint name='l_j2' value='2.335'/><joint name='l_j3' value='2.173'/></group_state></robot>";
        let text = files.text(at).unwrap().replace("</robot>", pose);
        files.add(at, Some(text.into_bytes()));
        let found = find_in_files(&files, "two_moveit_config", None, &[]).unwrap();
        let config = found.config(&SetupConfig {
            samples: 500,
            ..Default::default()
        });
        let arm = ArmSetup::from_files(&files, &found.urdf, &config).unwrap();
        let overlooked = arm.overlooked(&config);
        assert_eq!(overlooked.len(), 1, "{overlooked:?}");
        assert!(overlooked[0].first.starts_with("r_"));
    }
}
