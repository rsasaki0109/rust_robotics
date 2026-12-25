//! From a URDF file to an arm that plans, without anything else to fill in.
//!
//! What the MoveIt Setup Assistant asks for is worked out from the robot itself:
//! which joints make up an arm and where its tool is ([`find_arms`]), where the
//! meshes are, which links need no collision check, and a posture to start from.
//! What is wrong with the file, or was taken for something, is listed as
//! [`Finding`]s, as most of it shows only later as a plan that fails, or worse,
//! as one that goes through something. [`ArmSetup::try_out`] then solves random
//! goals and says how well that went.
//!
//! ```no_run
//! use rust_robotics_manipulation::{ArmSetup, RrtConnect, SetupConfig};
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let arm = ArmSetup::from_urdf_file("robot.urdf", &SetupConfig::default())?;
//! for finding in &arm.findings {
//!     println!("{finding}");
//! }
//! let planner = RrtConnect::new(&arm.scene, Default::default())?;
//! # Ok(())
//! # }
//! ```

use std::collections::BTreeMap;
use std::fmt;
use std::fmt::Write;
use std::path::{Component, Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;
use web_time::Instant;

use nalgebra::Vector3;
use rand::rngs::StdRng;
use rand::SeedableRng;
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::collision::{DisableReason, PlanningScene};
use crate::ik::{solve_ik, IkConfig};
use crate::planner::{RrtConnect, RrtConnectConfig};
use crate::robot_model::{Geometry, Joint, JointType, RobotModel};
use crate::time_parameterization::parameterize_collision_free;

/// Parameters of [`ArmSetup`].
#[derive(Debug, Clone, PartialEq)]
pub struct SetupConfig {
    /// Folders with the packages that meshes are in, looked at first. Those
    /// around the file and those of a ROS that is set up are found without.
    pub package_dirs: Vec<PathBuf>,
    /// First and last link of the arm; those of the first of [`find_arms`]
    /// where there is none.
    pub base: Option<String>,
    pub tip: Option<String>,
    /// Random states to work out which links can touch.
    pub samples: usize,
    pub seed: u64,
    /// Use what a link looks like for collisions if it has no shape for them.
    pub visuals: bool,
}

impl Default for SetupConfig {
    fn default() -> Self {
        Self {
            package_dirs: Vec::new(),
            base: None,
            tip: None,
            samples: 5_000,
            seed: 1,
            visuals: true,
        }
    }
}

/// An arm on a robot.
#[derive(Debug, Clone, PartialEq)]
pub struct Arm {
    pub base: String,
    pub tip: String,
    /// Its joints that move, from the base on.
    pub joints: Vec<String>,
    /// Joints beyond them, such as those of the fingers.
    pub hand: Vec<String>,
}

/// How bad a [`Finding`] is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    /// Good to know.
    Note,
    /// Look at it before the arm moves.
    Warning,
    /// Plans will be wrong.
    Error,
}

/// What the file lacks, what looks wrong in it, and what was made of it.
#[derive(Debug, Clone, PartialEq)]
pub enum Finding {
    /// These meshes were not read, for that reason, so that the arm goes
    /// through things there.
    MeshesMissing {
        files: Vec<String>,
        links: Vec<String>,
        why: String,
    },
    /// This mesh is so much larger than the robot \[m\] that it was taken for one
    /// in millimetres.
    Millimetres { file: String, size: f64 },
    /// These links have no shape for collisions; what they look like is used.
    VisualsUsed(Vec<String>),
    /// These links have a shape to look at only, and nothing for collisions.
    OnlyVisible(Vec<String>),
    /// No link of the arm has any shape.
    NoShapes,
    /// The joint cannot move, as its limits are the same or missing.
    Stuck(String),
    /// These limits \[rad\] make sense in degrees only.
    Degrees {
        joint: String,
        lower: f64,
        upper: f64,
    },
    /// The joint may not move at any speed.
    NoVelocity(String),
    /// A URDF has no limits on accelerations; these were assumed.
    Accelerations(Vec<f64>),
    /// The arm has fewer than six joints, so that not every tool pose is
    /// within reach.
    FewJoints(usize),
    /// These touch in this share of all states although they are not next to
    /// each other: their shapes overlap by design, so it is not checked.
    AlwaysTouch {
        first: String,
        second: String,
        share: f64,
    },
    /// These touch where all joints are at zero, but only in this share of all
    /// states. It is checked, while the MoveIt Setup Assistant would ignore it.
    TouchAtZero {
        first: String,
        second: String,
        share: f64,
    },
    /// In so few of all states nothing touches, mostly because of these.
    RarelyFree {
        share: f64,
        pairs: Vec<(String, String, f64)>,
    },
    /// No state was found in which nothing touches.
    NeverFree,
}

impl Finding {
    pub fn severity(&self) -> Severity {
        match self {
            Self::MeshesMissing { .. }
            | Self::NoShapes
            | Self::NoVelocity(_)
            | Self::Degrees { .. }
            | Self::NeverFree => Severity::Error,
            Self::Millimetres { .. }
            | Self::OnlyVisible(_)
            | Self::Stuck(_)
            | Self::TouchAtZero { .. }
            | Self::RarelyFree { .. } => Severity::Warning,
            Self::VisualsUsed(_)
            | Self::Accelerations(_)
            | Self::FewJoints(_)
            | Self::AlwaysTouch { .. } => Severity::Note,
        }
    }
}

fn listed(names: &[String]) -> String {
    const MOST: usize = 6;
    let some = names.iter().take(MOST).cloned().collect::<Vec<_>>();
    match names.len() > MOST {
        true => format!("{} and {} more", some.join(", "), names.len() - MOST),
        false => some.join(", "),
    }
}

impl fmt::Display for Finding {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let go = |links: &[String]| if links.len() == 1 { "goes" } else { "go" };
        let percent = |share: f64| match 100.0 * share {
            p if p > 0.0 && p < 1.0 => "less than 1 %".to_string(),
            p => format!("{p:.0} %"),
        };
        match self {
            Self::MeshesMissing { files, links, why } => write!(
                f,
                "{} not read, so {} {} through things: {why}",
                match files.len() {
                    1 => "1 mesh was".to_string(),
                    n => format!("{n} meshes were"),
                },
                listed(links),
                go(links)
            ),
            Self::Millimetres { file, size } => write!(
                f,
                "{file} is {size:.0} m large; taken for millimetres. Write scale=\"0.001 0.001 0.001\" into its <mesh>"
            ),
            Self::VisualsUsed(links) => write!(
                f,
                "{} without a <collision>: the <visual> shape is used",
                listed(links)
            ),
            Self::OnlyVisible(links) => write!(
                f,
                "{} without a <collision>: {} through things",
                listed(links),
                go(links)
            ),
            Self::NoShapes => write!(f, "no link of the arm has a shape: nothing is checked for collisions"),
            Self::Stuck(joint) => write!(
                f,
                "{joint} cannot move: its lower and upper limit are the same or missing"
            ),
            Self::Degrees { joint, lower, upper } => write!(
                f,
                "{joint} goes from {lower} to {upper} rad: that must be degrees, a URDF has radians"
            ),
            Self::NoVelocity(joint) => write!(
                f,
                "{joint} has a velocity limit of 0: set it, or plans take for ever"
            ),
            Self::Accelerations(limits) => {
                let limits: Vec<_> = limits.iter().map(|a| format!("{a:.1}")).collect();
                write!(
                    f,
                    "a URDF has no acceleration limits; assumed {} rad/s^2, twice the velocity limits. Put in those of the arm with set_acceleration_limits",
                    limits.join(", ")
                )
            }
            Self::FewJoints(dof) => write!(
                f,
                "{dof} joints: the tool gets to places, but not in every orientation (IkConfig::position_only)"
            ),
            Self::AlwaysTouch { first, second, share } => write!(
                f,
                "{first} and {second} touch in {} of all states: overlap by design, not checked",
                percent(*share)
            ),
            Self::TouchAtZero { first, second, share } => write!(
                f,
                "{first} and {second} touch with all joints at 0, but only in {} of all states: checked. If they do not touch on the real arm, call allow_link_collision",
                percent(*share)
            ),
            Self::RarelyFree { share, pairs } => {
                write!(f, "nothing touches in only {} of all states, mostly because of ", percent(*share))?;
                let pairs = pairs.iter().map(|(a, b, share)| format!("{a} and {b} ({})", percent(*share)));
                let pairs = pairs.collect::<Vec<_>>().join(", ");
                write!(f, "{pairs}. Call allow_link_collision for those that do not touch on the real arm")
            }
            Self::NeverFree => write!(f, "found no state in which nothing touches"),
        }
    }
}

/// How random goals went, see [`ArmSetup::try_out`].
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Trial {
    /// Tool poses that were asked for, and those for which joints were found,
    /// whether or not something touches there.
    pub poses: usize,
    pub reached: usize,
    /// In the median.
    pub ik_time: Duration,
    /// Motions from the home state to those poses, and those that were found.
    pub plans: usize,
    pub planned: usize,
    /// In the median, with timing.
    pub plan_time: Duration,
    /// The longest one.
    pub longest_plan: Duration,
}

impl fmt::Display for Trial {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ms = |t: Duration| t.as_secs_f64() * 1e3;
        write!(
            f,
            "{}/{} random tool poses reached ({:.2} ms each), {}/{} motions planned ({:.1} ms each, the longest {:.0} ms)",
            self.reached,
            self.poses,
            ms(self.ik_time),
            self.planned,
            self.plans,
            ms(self.plan_time),
            ms(self.longest_plan)
        )
    }
}

/// An arm that is ready to plan, see the [module](self).
#[derive(Debug, Clone)]
pub struct ArmSetup {
    pub model: RobotModel,
    pub arm: Arm,
    /// All arms of the robot that were found.
    pub arms: Vec<Arm>,
    /// The arm alone, with the collision matrix.
    pub scene: PlanningScene,
    /// A state in which nothing touches and from which the tool moves well
    /// in all directions.
    pub home: Vec<f64>,
    /// The worst first.
    pub findings: Vec<Finding>,
}

/// Whether this is still to be made into a URDF. Traces of xacro in comments and
/// in the settings of simulators do no harm.
fn is_xacro(text: &str) -> bool {
    let Ok(xml) = roxmltree::Document::parse(text) else {
        return false;
    };
    let mut parts = xml.root_element().children().filter(|n| n.is_element());
    parts.any(|part| {
        let of_robot = part.has_tag_name("link") || part.has_tag_name("joint");
        let namespace = part.tag_name().namespace().unwrap_or_default();
        namespace.contains("xacro")
            || of_robot
                && part.descendants().any(|n| {
                    let unknown = |v: &str| v.contains("${") || v.contains("$(");
                    n.attributes().any(|a| unknown(a.value()))
                })
    })
}

fn invalid(what: impl Into<String>) -> RoboticsError {
    RoboticsError::InvalidParameter(what.into())
}

/// Whether a name has one of these words in it, set apart by other characters
/// than letters.
fn has_word(name: &str, words: &[&str]) -> bool {
    let name = name.to_ascii_lowercase();
    let mut parts = name.split(|c: char| !c.is_ascii_alphabetic());
    parts.any(|part| words.contains(&part))
}

/// Whether a name has one of these anywhere in it.
fn has_part(name: &str, parts: &[&str]) -> bool {
    let name = name.to_ascii_lowercase();
    parts.iter().any(|part| name.contains(part))
}

fn moves(joint: &Joint) -> bool {
    let kinds = [
        JointType::Revolute,
        JointType::Continuous,
        JointType::Prismatic,
    ];
    kinds.contains(&joint.joint_type)
}

/// Whether a joint may be one of an arm, not a finger that follows another one.
fn counts(joint: &Joint) -> bool {
    moves(joint) && joint.mimic.is_none()
}

fn below<'a>(model: &'a RobotModel, link: &'a str) -> impl Iterator<Item = &'a Joint> {
    model.joints.iter().filter(move |j| j.parent == link)
}

/// The most joints that count on a way down from `link`.
fn depth(model: &RobotModel, link: &str) -> usize {
    let each = below(model, link).map(|j| usize::from(counts(j)) + depth(model, &j.child));
    each.max().unwrap_or(0)
}

/// Links that move with `link`, and the joints that move beyond them.
fn rigid<'a>(model: &'a RobotModel, link: &'a str) -> (Vec<&'a str>, Vec<&'a Joint>) {
    let (mut links, mut next) = (vec![link], Vec::new());
    let mut k = 0;
    while k < links.len() {
        for joint in below(model, links[k]) {
            match joint.joint_type {
                JointType::Fixed => links.push(&joint.child),
                _ => next.push(joint),
            }
        }
        k += 1;
    }
    (links, next)
}

const FINGER: [&str; 6] = ["grip", "finger", "jaw", "knuckle", "claw", "thumb"];

/// The link to move, of those that move with the last joint.
fn tool(model: &RobotModel, last: &str) -> String {
    const WORDS: [&[&str]; 4] = [
        &["tcp", "tool", "grasp", "grasping", "eef", "ee"],
        &["effector", "tip"],
        &["flange"],
        &["hand", "gripper", "palm"],
    ];
    let (links, next) = rigid(model, last);
    for (k, words) in WORDS.iter().enumerate() {
        // The last one is the furthest out.
        let fits = |l: &&&str| has_word(l, words) && (k == 3 || !has_part(l, &FINGER[1..]));
        if let Some(link) = links.iter().rev().find(fits) {
            return link.to_string();
        }
    }
    match next.first() {
        Some(finger) => finger.parent.clone(),
        None => last.to_string(),
    }
}

/// The arms of a robot: the chains of joints up to where they part into
/// fingers. Joints that several arms share, such as those of a torso, are part
/// of none. Legs, wheels and heads are left out, unless there is nothing else.
pub fn find_arms(model: &RobotModel) -> Vec<Arm> {
    /// A part with fewer joints is a finger, a head or a leg.
    const FEWEST: usize = 4;
    /// After so many, all that follows belongs to a hand.
    const ENOUGH: usize = 5;
    fn walk<'a>(
        model: &'a RobotModel,
        base: &'a str,
        link: &'a str,
        joints: &mut Vec<&'a Joint>,
        arms: &mut Vec<Arm>,
    ) {
        let (_, next) = rigid(model, link);
        let below = |j: &Joint| usize::from(counts(j)) + depth(model, &j.child);
        // A base that drives or floats: arms start on it.
        let free = |j: &&&Joint| !moves(j) && below(j) > 0;
        for joint in next.iter().filter(free) {
            walk(model, &joint.child, &joint.child, &mut Vec::new(), arms);
        }
        let deep = |j: &&&Joint| moves(j) && below(j) > 0;
        let on: Vec<&Joint> = next.iter().filter(deep).copied().collect();
        let long = || on.iter().filter(|j| below(j) >= FEWEST);
        // Other fingers follow the first one.
        let leads = |j: &Joint| {
            let mut all = model.joints.iter().filter_map(|j| j.mimic.as_ref());
            all.any(|mimic| mimic.joint == j.name)
        };
        let finger = |j: &Joint| {
            has_part(&j.name, &FINGER)
                || has_part(&j.child, &FINGER)
                || has_word(&j.name, &["hand"])
                || leads(j)
        };
        let step = match on[..] {
            [] => None,
            [only] if joints.len() >= 3 && below(only) == 1 && finger(only) => None,
            [only] => Some(only),
            _ if joints.len() >= ENOUGH => None,
            _ => match long().count() {
                1 => long().next().copied(),
                0 if joints.is_empty() => {
                    // Such as a small arm on wheels.
                    let some = on.iter().filter(|j| below(j) == FEWEST - 1);
                    let some: Vec<&Joint> = some.copied().collect();
                    match some[..] {
                        [one] => Some(one),
                        _ => return,
                    }
                }
                0 => None,
                _ => {
                    for joint in long() {
                        walk(model, link, &joint.child, &mut vec![*joint], arms);
                    }
                    return;
                }
            },
        };
        if let Some(joint) = step {
            joints.push(joint);
            return walk(model, base, &joint.child, joints, arms);
        }
        if let Some(last) = joints.last() {
            let mut hand = Vec::new();
            let mut rest = next;
            while let Some(joint) = rest.pop() {
                hand.push(joint.name.clone());
                rest.extend(rigid(model, &joint.child).1);
            }
            arms.push(Arm {
                base: base.to_string(),
                tip: tool(model, &last.child),
                joints: joints
                    .iter()
                    .filter(|j| counts(j))
                    .map(|j| j.name.clone())
                    .collect(),
                hand,
            });
        }
    }
    let mut arms = Vec::new();
    let root = model.root_link();
    walk(model, root, root, &mut Vec::new(), &mut arms);
    const NOT: [&str; 9] = [
        "leg", "hip", "knee", "ankle", "foot", "wheel", "thigh", "neck", "head",
    ];
    let other = |arm: &Arm| arm.joints.iter().any(|j| has_part(j, &NOT));
    if arms.iter().any(|arm| !other(arm)) {
        arms.retain(|arm| !other(arm));
    }
    arms
}

/// A robot description that is not on a disk, such as a folder that was dropped
/// on a web page: files by their paths, with `/` between the folders. The
/// contents can come later, as a description often has more meshes than one robot
/// needs: add all with `None`, ask [`Files::meshes_of`] a URDF, and add those
/// again.
#[derive(Debug, Clone, Default)]
pub struct Files {
    all: BTreeMap<PathBuf, Option<Vec<u8>>>,
}

/// The path without `.` and `..`.
fn plain(path: &Path) -> PathBuf {
    let mut plain = PathBuf::new();
    for part in path.components() {
        match part {
            Component::Normal(part) => plain.push(part),
            Component::ParentDir => {
                plain.pop();
            }
            _ => {}
        }
    }
    plain
}

impl Files {
    pub fn add(&mut self, path: impl AsRef<Path>, contents: Option<Vec<u8>>) {
        self.all.insert(plain(path.as_ref()), contents);
    }

    /// The meshes that a URDF among the files needs and that are there, whether
    /// or not their contents are.
    pub fn meshes_of(&self, urdf: impl AsRef<Path>) -> RoboticsResult<Vec<PathBuf>> {
        let urdf = urdf.as_ref();
        let (model, _) = RobotModel::parse(&self.text(urdf)?, true)?;
        let packages = Packages::new(urdf, &[], Source::Files(self));
        let names = model.unread_meshes().into_iter();
        let mut found: Vec<_> = names.filter_map(|name| packages.find(name).ok()).collect();
        found.sort_unstable();
        found.dedup();
        Ok(found)
    }

    /// The text of a file whose contents are there.
    pub fn text(&self, path: impl AsRef<Path>) -> RoboticsResult<String> {
        // Whatever is not UTF-8 is in a comment or a name nobody asks for.
        Source::Files(self)
            .read(path.as_ref())
            .map(|bytes| String::from_utf8_lossy(&bytes).into_owned())
    }

    /// The file whose path ends most like this one. For meshes without the
    /// folders that they belong into.
    fn like(&self, path: &Path) -> Option<&PathBuf> {
        let common = |file: &Path| {
            let pairs = file.components().rev().zip(path.components().rev());
            pairs.take_while(|(a, b)| a == b).count()
        };
        let most = self.all.keys().map(|file| common(file)).max()?;
        let mut best = self.all.keys().filter(|file| common(file) == most);
        let first = best.next().filter(|_| most > 0);
        // One of several could be the wrong one.
        first.filter(|_| best.next().is_none())
    }
}

/// Where files are read from.
#[derive(Clone, Copy)]
enum Source<'a> {
    Disk,
    Files(&'a Files),
}

impl Source<'_> {
    fn is_file(self, path: &Path) -> bool {
        match self {
            Self::Disk => path.is_file(),
            Self::Files(files) => files.all.contains_key(&plain(path)),
        }
    }

    fn is_dir(self, path: &Path) -> bool {
        match self {
            Self::Disk => path.is_dir(),
            Self::Files(files) => {
                let path = plain(path);
                files.all.keys().any(|file| file.starts_with(&path))
            }
        }
    }

    fn read(self, path: &Path) -> RoboticsResult<Vec<u8>> {
        let read = match self {
            Self::Disk => std::fs::read(path).map_err(|e| e.to_string()),
            Self::Files(files) => match files.all.get(&plain(path)) {
                Some(Some(bytes)) => Ok(bytes.clone()),
                Some(None) => Err("it has no contents yet".to_string()),
                None => Err("there is no such file".to_string()),
            },
        };
        read.map_err(|e| invalid(format!("cannot read '{}': {e}", path.display())))
    }
}

/// Folders that a mesh `package://NAME/...` may be in, given where the URDF
/// file is: for each, the name of the package that it is, if it is one.
struct Packages<'a> {
    source: Source<'a>,
    /// Folders with packages in them.
    dirs: Vec<PathBuf>,
    /// Folders that are a package, by their name and that in `package.xml`.
    roots: Vec<(String, PathBuf)>,
    /// All around the file.
    around: Vec<PathBuf>,
}

impl<'a> Packages<'a> {
    fn new(urdf: &Path, given: &[PathBuf], source: Source<'a>) -> Self {
        let full = match source {
            Source::Disk => urdf.canonicalize().unwrap_or(urdf.to_path_buf()),
            Source::Files(_) => plain(urdf),
        };
        let around: Vec<PathBuf> = full.ancestors().skip(1).map(Path::to_path_buf).collect();
        let mut dirs = given.to_vec();
        dirs.extend(around.iter().cloned());
        let mut known: Vec<PathBuf> = given.iter().chain(&around).cloned().collect();
        match source {
            Source::Disk => {
                let listed = |name: &str| std::env::var_os(name).unwrap_or_default();
                for dir in std::env::split_paths(&listed("AMENT_PREFIX_PATH")) {
                    dirs.push(dir.join("share"));
                }
                dirs.extend(std::env::split_paths(&listed("ROS_PACKAGE_PATH")));
                if let Ok(all) = std::fs::read_dir("/opt/ros") {
                    dirs.extend(all.flatten().map(|ros| ros.path().join("share")));
                }
            }
            // All of them can be looked at.
            Source::Files(files) => {
                let lists = files.all.keys().filter(|f| f.ends_with("package.xml"));
                for package in lists.filter_map(|f| f.parent()) {
                    known.push(package.to_path_buf());
                    dirs.extend(package.parent().map(Path::to_path_buf));
                }
            }
        }
        let named = |dir: PathBuf| {
            let text = source.read(&dir.join("package.xml")).ok()?;
            let text = String::from_utf8(text).ok()?;
            let xml = roxmltree::Document::parse(&text).ok()?;
            let name = xml.root_element();
            let name = name.children().find(|n| n.has_tag_name("name"))?;
            Some((name.text()?.trim().to_string(), dir))
        };
        let roots = known.into_iter().filter_map(named).collect();
        Self {
            source,
            dirs,
            roots,
            around,
        }
    }

    fn find(&self, name: &str) -> RoboticsResult<PathBuf> {
        self.find_exactly(name).or_else(|error| {
            let Source::Files(files) = self.source else {
                return Err(error);
            };
            let path = name.split_once("://").map_or(name, |(_, path)| path);
            files.like(&plain(Path::new(path))).cloned().ok_or(error)
        })
    }

    fn find_exactly(&self, name: &str) -> RoboticsResult<PathBuf> {
        let is_file = |file: &PathBuf| self.source.is_file(file);
        let inner = ["package://", "model://"]
            .iter()
            .find_map(|p| name.strip_prefix(p));
        let Some(inner) = inner else {
            let name = name.strip_prefix("file://").unwrap_or(name);
            let next = self.around.first().map(|dir| dir.join(name));
            // Paths of the computer that the file was made on do not hold here.
            let parts: Vec<&str> = name.split('/').filter(|p| !p.is_empty()).collect();
            let known = (0..parts.len()).map(|k| parts[k..].join("/"));
            let moved = known
                .filter(|inner| inner.contains('/'))
                .flat_map(|inner| self.dirs.iter().map(move |dir| dir.join(&inner)));
            let found = next.into_iter().chain(moved).find(is_file);
            // Said once for all files that are missing in a folder.
            return found.ok_or_else(|| {
                invalid(match name.rsplit_once('/') {
                    Some((folder, _)) => format!("they are not in '{folder}'"),
                    None => format!("there is no '{name}'"),
                })
            });
        };
        let (package, rest) = inner.split_once('/').unwrap_or((inner, ""));
        let in_dirs = self.dirs.iter().map(|dir| dir.join(inner));
        let roots = self.roots.iter().filter(|(name, _)| name == package);
        let in_roots = roots.map(|(_, dir)| dir.join(rest));
        // A folder that was renamed, and says nothing of what it is.
        let renamed = self.around.iter().map(|dir| dir.join(rest));
        let mut all = in_dirs.chain(in_roots).chain(renamed);
        all.find(is_file).ok_or_else(|| {
            let known = self.dirs.iter().any(|dir| self.source.is_dir(&dir.join(package)));
            invalid(match (known, self.source) {
                (true, _) => format!("package '{package}' has no '{rest}'"),
                (_, Source::Disk) => format!(
                    "package '{package}' was not found around the file or in $AMENT_PREFIX_PATH; give the folder that it is in"
                ),
                (_, Source::Files(_)) => format!(
                    "package '{package}' is not among the files; add the folder that it is in"
                ),
            })
        })
    }
}

/// How far the joints of the robot are apart at most, one after the other, and no
/// less than 0.5 m.
fn reach(model: &RobotModel) -> f64 {
    fn far(model: &RobotModel, link: &str) -> f64 {
        let each = below(model, link);
        let each = each.map(|j| j.origin.translation.vector.norm() + far(model, &j.child));
        each.fold(0.0, f64::max)
    }
    far(model, model.root_link()).max(0.5)
}

/// Makes meshes that are in millimetres smaller.
fn shrink(model: &mut RobotModel, findings: &mut Vec<Finding>) -> RoboticsResult<()> {
    let most = 20.0 * reach(model);
    for link in &mut model.links {
        for shape in &mut link.collisions {
            let Geometry::Mesh {
                filename,
                scale,
                mesh: Some(mesh),
            } = &mut shape.geometry
            else {
                continue;
            };
            let points = || mesh.triangles().iter().flatten();
            let (low, high) = points().fold(
                (
                    Vector3::repeat(f64::INFINITY),
                    Vector3::repeat(f64::NEG_INFINITY),
                ),
                |(low, high): (Vector3<f64>, Vector3<f64>), p| (low.inf(p), high.sup(p)),
            );
            let size = (high - low).max();
            if size > most {
                let by = Vector3::repeat(1e-3);
                *mesh = Arc::new(mesh.scaled(&by)?);
                *scale *= 1e-3;
                let file = filename.clone();
                let known =
                    |f: &Finding| matches!(f, Finding::Millimetres { file: g, .. } if *g == file);
                if !findings.iter().any(known) {
                    findings.push(Finding::Millimetres { file, size });
                }
            }
        }
    }
    Ok(())
}

impl ArmSetup {
    /// Reads a robot and the meshes it refers to, and sets up one arm.
    pub fn from_urdf_file(path: impl AsRef<Path>, config: &SetupConfig) -> RoboticsResult<Self> {
        let path = path.as_ref();
        let urdf = std::fs::read_to_string(path)
            .map_err(|e| invalid(format!("cannot read '{}': {e}", path.display())))?;
        Self::from_urdf_str(&urdf, path, config)
    }

    /// The same for a text that would be in the file `path`, for example one
    /// that `xacro` wrote. Meshes are looked for from there.
    pub fn from_urdf_str(
        urdf: &str,
        path: impl AsRef<Path>,
        config: &SetupConfig,
    ) -> RoboticsResult<Self> {
        let packages = Packages::new(path.as_ref(), &config.package_dirs, Source::Disk);
        Self::new(urdf, &packages, config)
    }

    /// The same for a URDF in memory, with the meshes that are there as well.
    /// Nothing is read from the disk.
    pub fn from_files(
        files: &Files,
        urdf: impl AsRef<Path>,
        config: &SetupConfig,
    ) -> RoboticsResult<Self> {
        let source = Source::Files(files);
        let packages = Packages::new(urdf.as_ref(), &config.package_dirs, source);
        Self::new(&files.text(&urdf)?, &packages, config)
    }

    fn new(urdf: &str, packages: &Packages, config: &SetupConfig) -> RoboticsResult<Self> {
        if is_xacro(urdf) {
            return Err(invalid(
                "this is a xacro file, which makes a URDF: run `xacro FILE > robot.urdf` first",
            ));
        }
        let mut findings = Vec::new();
        let (mut model, looks) = RobotModel::parse(urdf, config.visuals)?;
        let missing = model.load_some_meshes(|name| packages.source.read(&packages.find(name)?));
        shrink(&mut model, &mut findings)?;

        let arms = find_arms(&model);
        let first = arms.first();
        let named = |name: &Option<String>, found: Option<&String>| {
            name.as_ref().or(found).cloned().ok_or_else(|| {
                let links: Vec<_> = model.links.iter().map(|l| l.name.clone()).collect();
                invalid(format!(
                    "found no arm; name its first and last link, of {}",
                    links.join(", ")
                ))
            })
        };
        let tip = named(&config.tip, first.map(|a| &a.tip))?;
        let of_tip = arms.iter().find(|a| a.tip == tip).or(first);
        let base = match (&config.base, &config.tip, of_tip) {
            (None, Some(_), None) => model.root_link().to_string(),
            (base, _, found) => named(base, found.map(|a| &a.base))?,
        };
        let chain = model.chain(&base, &tip)?;
        let arm = arms.iter().find(|a| a.base == base && a.tip == tip);
        let arm = arm.cloned().unwrap_or_else(|| Arm {
            base: base.clone(),
            tip: tip.clone(),
            joints: chain.joints().iter().map(|j| j.name.clone()).collect(),
            hand: Vec::new(),
        });
        if chain.dof() == 0 {
            return Err(invalid(format!("nothing moves between {base} and {tip}")));
        }

        // Shapes.
        let mut by_reason: Vec<(String, Vec<String>)> = Vec::new();
        for (file, error) in &missing {
            let why = match error {
                RoboticsError::InvalidParameter(why) => why.clone(),
                other => other.to_string(),
            };
            match by_reason.iter_mut().find(|(known, _)| *known == why) {
                Some((_, files)) => files.push(file.clone()),
                None => by_reason.push((why, vec![file.clone()])),
            }
        }
        for (why, files) in by_reason {
            let without = model.links.iter().filter(|link| {
                link.collisions.iter().any(|c| {
                    matches!(&c.geometry, Geometry::Mesh { filename, .. } if files.contains(filename))
                })
            });
            let links = without.map(|link| link.name.clone()).collect();
            findings.push(Finding::MeshesMissing { files, links, why });
        }
        if !looks.is_empty() {
            findings.push(Finding::VisualsUsed(looks));
        } else if !config.visuals {
            let (_, bare) = RobotModel::parse(urdf, true)?;
            if !bare.is_empty() {
                findings.push(Finding::OnlyVisible(bare));
            }
        }
        if (0..chain.link_names().len()).all(|k| chain.shaped_links(k).is_empty()) {
            findings.push(Finding::NoShapes);
        }

        // Joints.
        for joint in chain.joints() {
            let name = joint.name.clone();
            let (lower, upper) = (joint.lower, joint.upper);
            if lower >= upper {
                findings.push(Finding::Stuck(name.clone()));
            } else if !joint.prismatic && lower.abs().max(upper.abs()) > 13.0 {
                findings.push(Finding::Degrees {
                    joint: name.clone(),
                    lower,
                    upper,
                });
            }
            let given = model.joint(&name);
            if given
                .and_then(|j| j.limits)
                .is_some_and(|l| l.velocity == 0.0)
            {
                findings.push(Finding::NoVelocity(name.clone()));
            }
        }
        let assumed = chain.joints().iter().map(|j| j.max_acceleration);
        findings.push(Finding::Accelerations(assumed.collect()));
        if chain.dof() < 6 {
            findings.push(Finding::FewJoints(chain.dof()));
        }

        let mut scene = PlanningScene::new(chain);
        let touching = check_pairs(&mut scene, config, &mut findings);
        let home = home(&scene, config, touching, &mut findings);
        findings.sort_by_key(|f| std::cmp::Reverse(f.severity()));
        Ok(Self {
            model,
            arm,
            arms,
            scene,
            home,
            findings,
        })
    }

    /// Asks for `count` random tool poses within reach, and for motions from the
    /// home state to them, but starts none after `at_most`.
    pub fn try_out(&self, count: usize, at_most: Duration, seed: u64) -> RoboticsResult<Trial> {
        let chain = self.scene.chain();
        let mut rng = StdRng::seed_from_u64(seed);
        let mut state = || {
            let mut any = (0..10_000).map(|_| chain.random_state(&mut rng));
            any.find(|q| self.scene.is_state_valid(q))
        };
        let mut trial = Trial::default();
        let ik = IkConfig {
            position_only: chain.dof() < 6,
            ..Default::default()
        };
        let config = RrtConnectConfig {
            max_time: Some(Duration::from_secs(2)),
            ..Default::default()
        };
        let planner = RrtConnect::new(&self.scene, config)?;
        let (mut solving, mut planning) = (Vec::new(), Vec::new());
        let start = Instant::now();
        for _ in 0..count {
            if start.elapsed() > at_most {
                break;
            }
            let Some(any) = state() else {
                break;
            };
            let pose = chain.forward_kinematics(&any);
            let begin = Instant::now();
            let found = solve_ik(chain, &pose, &self.home, &ik);
            solving.push(begin.elapsed());
            trial.poses += 1;
            trial.reached += usize::from(found.is_ok());
            let begin = Instant::now();
            let path = planner.plan_to_pose(&self.home, &pose, &ik, 8);
            let timed = path.and_then(|(path, _)| {
                parameterize_collision_free(&self.scene, &path, &Default::default())
            });
            planning.push(begin.elapsed());
            trial.plans += 1;
            trial.planned += usize::from(timed.is_ok());
        }
        let median = |times: &mut Vec<Duration>| {
            times.sort_unstable();
            times.get(times.len() / 2).copied().unwrap_or_default()
        };
        trial.ik_time = median(&mut solving);
        trial.plan_time = median(&mut planning);
        trial.longest_plan = planning.last().copied().unwrap_or_default();
        Ok(trial)
    }

    /// What was found out, for programs that read an SRDF, such as MoveIt.
    pub fn to_srdf(&self) -> String {
        let escaped = |text: &str| {
            let text = text.replace('&', "&amp;").replace('<', "&lt;");
            text.replace('"', "&quot;")
        };
        let mut srdf = format!("<robot name=\"{}\">\n", escaped(&self.model.name));
        let (base, tip) = (escaped(&self.arm.base), escaped(&self.arm.tip));
        let _ = writeln!(
            srdf,
            "  <group name=\"arm\">\n    <chain base_link=\"{base}\" tip_link=\"{tip}\"/>\n  </group>"
        );
        srdf.push_str("  <group_state name=\"home\" group=\"arm\">\n");
        let chain = self.scene.chain();
        for (joint, value) in chain.joints().iter().zip(&self.home) {
            let name = escaped(&joint.name);
            let _ = writeln!(srdf, "    <joint name=\"{name}\" value=\"{value:.4}\"/>");
        }
        srdf.push_str("  </group_state>\n");
        for (first, second, reason) in self.scene.disabled_pairs() {
            let index = |name: &str| chain.link_index(name).unwrap_or_default();
            let (a, b) = (index(&first), index(&second));
            for one in chain.shaped_links(a) {
                for other in chain.shaped_links(b) {
                    let _ = writeln!(
                        srdf,
                        "  <disable_collisions link1=\"{}\" link2=\"{}\" reason=\"{reason:?}\"/>",
                        escaped(one),
                        escaped(other)
                    );
                }
            }
        }
        srdf.push_str("</robot>\n");
        srdf
    }
}

/// Two links, and in which share of all states they touch.
type Touching = (String, String, f64);

/// Finds out which links need no check. The others that touch, the most often
/// first.
fn check_pairs(
    scene: &mut PlanningScene,
    config: &SetupConfig,
    findings: &mut Vec<Finding>,
) -> Vec<Touching> {
    /// Links that touch in more of all states do so by design.
    const ALWAYS: f64 = 0.95;
    /// Links that come this close \[m\] in some random state may well touch in
    /// one that is rarer.
    const CLOSE: f64 = 0.02;
    /// The others do not if they stay further apart than this \[m\] where they
    /// are brought together on purpose.
    const NEARLY: f64 = 0.005;
    let mut allowed = Vec::new();
    let mut touching = Vec::new();
    let name = |scene: &PlanningScene, k: usize| {
        let chain = scene.chain();
        let shaped = chain.shaped_links(k).first();
        shaped.unwrap_or(&chain.link_names()[k]).clone()
    };
    for pair in scene.sampled_pairs(config.samples, CLOSE, config.seed) {
        let (a, b) = pair.links;
        let share = pair.hits as f64 / config.samples.max(1) as f64;
        let (first, second) = (name(scene, a), name(scene, b));
        if share >= ALWAYS {
            allowed.push((a, b, DisableReason::Default));
            findings.push(Finding::AlwaysTouch {
                first,
                second,
                share,
            });
            continue;
        }
        if pair.hits > 0 {
            touching.push((first.clone(), second.clone(), share));
        }
        if pair.at_zero {
            findings.push(Finding::TouchAtZero {
                first,
                second,
                share,
            });
        } else if !pair.close && !scene.can_come_close((a, b), NEARLY, config.seed) {
            allowed.push((a, b, DisableReason::Never));
        }
    }
    scene.allow_pairs(&allowed);
    touching.sort_by(|a, b| b.2.total_cmp(&a.2));
    touching
}

/// A state to start from.
fn home(
    scene: &PlanningScene,
    config: &SetupConfig,
    touching: Vec<Touching>,
    findings: &mut Vec<Finding>,
) -> Vec<f64> {
    let chain = scene.chain();
    let middle: Vec<f64> = chain
        .joints()
        .iter()
        .map(|j| match j.continuous {
            true => 0.0,
            false => (j.lower + j.upper) / 2.0,
        })
        .collect();
    let mut rng = StdRng::seed_from_u64(config.seed);
    let count = config.samples.clamp(1, 1_000);
    let states: Vec<Vec<f64>> = (0..count).map(|_| chain.random_state(&mut rng)).collect();
    let free: Vec<&Vec<f64>> = states.iter().filter(|q| scene.is_state_valid(q)).collect();
    let share = free.len() as f64 / count as f64;
    if free.is_empty() {
        findings.push(Finding::NeverFree);
    }
    if share < 0.1 {
        let mut pairs = touching;
        pairs.truncate(3);
        findings.push(Finding::RarelyFree { share, pairs });
    }
    // How well the tool moves in the direction in which it moves the worst.
    let rows = chain.dof().min(6);
    let nimble = |q: &[f64]| {
        let sizes = chain.jacobian(q).singular_values();
        sizes.get(rows - 1).copied().unwrap_or(0.0)
    };
    let scored: Vec<(f64, &Vec<f64>)> = free.iter().map(|q| (nimble(q), *q)).collect();
    let best = scored.iter().map(|s| s.0).fold(0.0, f64::max);
    let far = |q: &Vec<f64>| -> f64 {
        let each = q.iter().zip(&middle).zip(chain.joints());
        let each = each.map(|((q, m), j)| ((q - m) / (j.upper - j.lower).max(1e-9)).powi(2));
        each.sum()
    };
    let good = scored.into_iter().filter(|s| s.0 >= 0.5 * best);
    let closest = good.min_by(|a, b| far(a.1).total_cmp(&far(b.1)));
    closest.map_or(middle, |(_, q)| q.clone())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sample_robots::ARM6_URDF;

    const CONFIG: fn() -> SetupConfig = || SetupConfig {
        samples: 500,
        ..Default::default()
    };

    /// A robot of joints "name kind parent child", with more in each of them.
    fn robot(joints: &[&str]) -> String {
        let mut links = std::collections::BTreeSet::new();
        let mut text = String::new();
        for joint in joints {
            let mut words = joint.splitn(5, ' ');
            let mut next = || words.next().unwrap_or_default();
            let (name, kind, parent, child, more) = (next(), next(), next(), next(), next());
            links.extend([parent, child]);
            let _ = write!(
                text,
                r#"<joint name="{name}" type="{kind}"><parent link="{parent}"/><child link="{child}"/>
                <origin xyz="0.1 0 0.1"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" velocity="1" effort="1"/>{more}</joint>"#
            );
        }
        for link in links {
            let _ = write!(text, r#"<link name="{link}"/>"#);
        }
        format!(r#"<robot name="r">{text}</robot>"#)
    }

    /// Joints one after the other, named `{name}1` and so on, from a link.
    fn row(name: &str, from: &str, count: usize) -> Vec<String> {
        let link = |k: usize| match k {
            0 => from.to_string(),
            _ => format!("{name}_l{k}"),
        };
        (1..=count)
            .map(|k| format!("{name}{k} revolute {} {}", link(k - 1), link(k)))
            .collect()
    }

    fn arms(parts: &[Vec<String>], more: &[&str]) -> Vec<Arm> {
        let rows = parts.iter().flatten().map(String::as_str);
        let all: Vec<&str> = rows.chain(more.iter().copied()).collect();
        find_arms(&RobotModel::from_urdf_str(&robot(&all)).unwrap())
    }

    #[test]
    fn finds_the_arm_before_its_fingers() {
        // Two fingers, one of which follows the other.
        let follows = r#"f2 prismatic palm r <mimic joint="f1"/>"#;
        let fingers = ["mount fixed a_l6 palm", "f1 prismatic palm l", follows];
        let more = [&fingers[..], &["t fixed palm my_tcp"]].concat();
        let found = arms(&[row("a", "base", 6)], &more);
        assert_eq!(found.len(), 1);
        assert_eq!((&found[0].base[..], &found[0].tip[..]), ("base", "my_tcp"));
        assert_eq!(found[0].joints, ["a1", "a2", "a3", "a4", "a5", "a6"]);
        assert_eq!(found[0].hand.len(), 2);
        // Without a name for the tool, it is the link with the fingers.
        assert_eq!(arms(&[row("a", "base", 6)], &fingers)[0].tip, "palm");
        // One finger that goes by its name, on a small arm.
        let found = arms(&[row("a", "base", 4)], &["gripper revolute a_l4 jaw"]);
        assert_eq!(found[0].joints.len(), 4);
        let found = arms(&[row("a", "base", 4)], &["roll revolute a_l4 end"]);
        assert_eq!(found[0].joints.len(), 5);
    }

    #[test]
    fn finds_the_arms_of_larger_robots() {
        // On wheels, with a lift, a head and two arms.
        let parts = [
            row("head", "torso", 2),
            row("left", "torso", 7),
            row("right", "torso", 7),
        ];
        let more = [
            "drive planar world base",
            "w1 continuous base wheel_l",
            "w2 continuous base wheel_r",
            "lift prismatic base torso",
        ];
        let found = arms(&parts, &more);
        assert_eq!(found.len(), 2);
        assert!(found
            .iter()
            .all(|a| a.base == "torso" && a.joints.len() == 7));
        // A single arm takes the lift along.
        let found = arms(&parts[..2], &more);
        assert_eq!((&found[0].base[..], found[0].joints.len()), ("base", 8));
        // Legs are none, unless there is nothing else.
        let legs = [row("fl_leg", "base", 4), row("fr_leg", "base", 4)];
        assert_eq!(arms(&legs, &[]).len(), 2);
        let all = [legs.to_vec(), vec![row("arm", "base", 6)]].concat();
        let found = arms(&all, &[]);
        assert_eq!((found.len(), &found[0].tip[..]), (1, "arm_l6"));
        let wheels = &more[1..3];
        assert_eq!(arms(&[], wheels).len(), 0);
    }

    /// Joints that slide one another, as those of a telescope do.
    #[test]
    fn goes_on_beyond_joints_that_follow() {
        let second = r#"t2 prismatic b_l0 b_l1 <mimic joint="t1"/>"#;
        let more = ["lift prismatic base m", "t1 prismatic m b_l0", second];
        let found = arms(&[row("wrist", "b_l1", 3)], &more);
        assert_eq!(
            found[0].joints,
            ["lift", "t1", "wrist1", "wrist2", "wrist3"]
        );
        assert_eq!(found[0].tip, "wrist_l3");
    }

    fn folder(name: &str) -> PathBuf {
        let folder = std::env::temp_dir().join(format!("rr_setup_{name}_{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        folder
    }

    /// The sample arm, with a mesh in place of its first shape.
    fn with_mesh(name: &str) -> String {
        let urdf = ARM6_URDF;
        let start = urdf.find("<geometry>").unwrap();
        let end = urdf.find("</geometry>").unwrap();
        format!(
            r#"{}<geometry><mesh filename="{name}"/>{}"#,
            &urdf[..start],
            &urdf[end..]
        )
    }

    #[test]
    fn sets_up_an_arm_that_plans() {
        let arm = ArmSetup::from_urdf_str(ARM6_URDF, "robot.urdf", &CONFIG()).unwrap();
        assert_eq!(arm.scene.chain().dof(), 6);
        assert!(arm.scene.is_state_valid(&arm.home));
        let bad = |f: &&Finding| f.severity() == Severity::Error;
        assert_eq!(arm.findings.iter().find(bad), None);
        let trial = arm.try_out(10, Duration::from_secs(60), 1).unwrap();
        assert_eq!((trial.poses, trial.plans), (10, 10));
        assert!(trial.reached >= 9 && trial.planned >= 9, "{trial}");

        // Links that are not checked do not touch.
        let names = arm.scene.chain().link_names();
        let never = |a: usize, b: usize| {
            let pair = (names[a].clone(), names[b].clone(), DisableReason::Never);
            arm.scene.disabled_pairs().contains(&pair)
        };
        let fresh = PlanningScene::new(arm.scene.chain().clone());
        let all = fresh.sampled_pairs(20_000, 0.0, 7);
        let (free, others): (Vec<_>, Vec<_>) =
            all.iter().partition(|p| never(p.links.0, p.links.1));
        assert!(!free.is_empty() && free.iter().all(|p| p.hits == 0));
        assert!(others.iter().any(|p| p.hits > 0));

        // What it writes means the same.
        let mut again = PlanningScene::new(arm.scene.chain().clone());
        again.allow_from_srdf(&arm.to_srdf()).unwrap();
        let sorted = |scene: &PlanningScene| {
            let pairs = scene.disabled_pairs().into_iter();
            let mut pairs: Vec<_> = pairs.map(|(a, b, _)| (a, b)).collect();
            pairs.sort();
            pairs
        };
        assert_eq!(sorted(&again), sorted(&arm.scene));

        let of = |base: Option<&str>, tip: &str| {
            let config = SetupConfig {
                base: base.map(String::from),
                tip: Some(tip.to_string()),
                ..CONFIG()
            };
            ArmSetup::from_urdf_str(ARM6_URDF, "robot.urdf", &config)
        };
        let half = of(Some(&arm.arm.base), &arm.scene.chain().link_names()[4]).unwrap();
        assert!(half.scene.chain().dof() < 6);
        assert!(half
            .findings
            .contains(&Finding::FewJoints(half.scene.chain().dof())));
        assert!(of(None, "nothing").is_err());
    }

    #[test]
    fn finds_meshes_and_says_which_are_missing() {
        let folder = folder("meshes");
        let package = folder.join("other_name");
        std::fs::create_dir_all(package.join("urdf")).unwrap();
        std::fs::create_dir_all(package.join("meshes")).unwrap();
        let xml = "<package><name>my_arm</name></package>";
        std::fs::write(package.join("package.xml"), xml).unwrap();
        // In millimetres.
        let mesh = "v 0 0 0\nv 90 0 0\nv 0 90 0\nv 0 0 90\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 1 4 3\n";
        std::fs::write(package.join("meshes/base.obj"), mesh).unwrap();
        let file = package.join("urdf/arm.urdf");
        let set_up = |mesh: &str| {
            std::fs::write(&file, with_mesh(mesh)).unwrap();
            ArmSetup::from_urdf_file(&file, &CONFIG()).unwrap()
        };
        for name in [
            "package://my_arm/meshes/base.obj",
            "../meshes/base.obj",
            "file:///home/me/my_arm/other_name/meshes/base.obj",
        ] {
            let arm = set_up(name);
            let small =
                |f: &Finding| matches!(f, Finding::Millimetres { size, .. } if *size == 90.0);
            assert!(arm.findings.iter().any(small), "{name}: {:?}", arm.findings);
            assert!(arm.model.unread_meshes().is_empty());
        }
        let arm = set_up("package://nowhere/base.obj");
        assert_eq!(arm.findings[0].severity(), Severity::Error);
        assert!(arm.findings[0]
            .to_string()
            .contains("'nowhere' was not found"));
        let arm = set_up("package://my_arm/meshes/bose.obj");
        assert!(
            matches!(&arm.findings[0], Finding::MeshesMissing { files, .. } if files.len() == 1)
        );
        std::fs::remove_dir_all(folder).unwrap();
    }

    #[test]
    fn sets_up_from_files_in_memory() {
        let mesh = |name: &str| {
            format!(
                r#"<collision><geometry><mesh filename="{name}"/></geometry></collision></link>"#
            )
        };
        let solid = "solid s\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 0.1 0 0\nvertex 0 0.1 0\nendloop\nendfacet\nfacet normal 1 0 0\nouter loop\nvertex 0 0 0\nvertex 0 0.1 0\nvertex 0 0 0.1\nendloop\nendfacet\nendsolid s\n";
        let text = |name: &str| {
            let all = row("a", "base", 6);
            let joints: Vec<&str> = all.iter().map(String::as_str).collect();
            let link = r#"<link name="a_l3"/>"#;
            let with = format!(r#"<link name="a_l3">{}"#, mesh(name));
            robot(&joints).replace(link, &with).into_bytes()
        };
        let package = b"<package><name>my_arm</name></package>".to_vec();
        // The name in the URDF, where the mesh is, and whether it is found.
        for (name, at, found) in [
            ("package://my_arm/m/a.stl", "clone-main/m/a.stl", true),
            ("../m/a.stl", "clone-main/m/a.stl", true),
            ("/home/me/ws/clone-main/m/a.stl", "clone-main/m/a.stl", true),
            // Only the folder with the meshes was dropped.
            ("package://other/x/m/a.stl", "m/a.stl", true),
            ("package://other/x/m/a.stl", "a.stl", true),
            ("package://other/x/m/a.stl", "m/b.stl", false),
        ] {
            let mut files = Files::default();
            files.add("clone-main/package.xml", Some(package.clone()));
            files.add("clone-main/urdf/arm.urdf", Some(text(name)));
            files.add(at, None);
            let needed = files.meshes_of("clone-main/urdf/arm.urdf").unwrap();
            assert_eq!(needed.len(), usize::from(found), "{name} at {at}");
            let missing = |files: &Files| {
                let arm = ArmSetup::from_files(files, "clone-main/urdf/arm.urdf", &CONFIG());
                let findings = arm.unwrap().findings.into_iter();
                let mut whys = findings.filter_map(|f| match f {
                    Finding::MeshesMissing { why, .. } => Some(why),
                    _ => None,
                });
                whys.next()
            };
            assert!(missing(&files).is_some(), "it is not read yet");
            for file in needed {
                files.add(file, Some(solid.as_bytes().to_vec()));
            }
            assert_eq!(missing(&files).is_none(), found, "{name} at {at}");
        }
        // Either could be meant.
        let mut files = Files::default();
        files.add("arm.urdf", Some(text("package://other/x/a.stl")));
        files.add("m/a.stl", None);
        files.add("n/a.stl", None);
        assert!(files.meshes_of("arm.urdf").unwrap().is_empty());
        assert!(files.meshes_of("other.urdf").is_err());
    }

    #[test]
    fn says_what_is_wrong_with_the_file() {
        let set_up = |urdf: &str| ArmSetup::from_urdf_str(urdf, "robot.urdf", &CONFIG());
        let has = |urdf: &str, wanted: &dyn Fn(&Finding) -> bool| {
            let found = set_up(urdf).unwrap().findings;
            assert!(found.iter().any(wanted), "{found:?}");
            assert!(found.iter().all(|f| !f.to_string().is_empty()));
        };
        let six = row("a", "base", 6);
        let six: Vec<&str> = six.iter().map(String::as_str).collect();
        let plain = robot(&six);
        has(&plain, &|f| *f == Finding::NoShapes);
        let first = |from: &str, to: &str| plain.replacen(from, to, 1);
        has(
            &first(r#"lower="-1" upper="1""#, r#"lower="-170" upper="170""#),
            &|f| matches!(f, Finding::Degrees { joint, .. } if joint == "a1"),
        );
        has(&first(r#"lower="-1" upper="1" "#, ""), &|f| {
            *f == Finding::Stuck("a1".into())
        });
        has(&first(r#"velocity="1""#, r#"velocity="0""#), &|f| {
            *f == Finding::NoVelocity("a1".into())
        });
        // Links with something to look at only.
        let looks = ARM6_URDF.replace("collision>", "visual>");
        has(
            &looks,
            &|f| matches!(f, Finding::VisualsUsed(links) if links.len() > 3),
        );
        let config = SetupConfig {
            visuals: false,
            ..CONFIG()
        };
        let arm = ArmSetup::from_urdf_str(&looks, "robot.urdf", &config).unwrap();
        assert!(arm.findings.contains(&Finding::NoShapes));
        assert!(matches!(arm.findings[1], Finding::OnlyVisible(_)));
        // A ball around it all.
        let ball = r#"<collision><geometry><sphere radius="9"/></geometry></collision>"#;
        let all = plain.replace(
            r#"<link name="a_l3"/>"#,
            &format!(r#"<link name="a_l3">{ball}</link>"#),
        );
        let all = all.replace(
            r#"<link name="a_l5"/>"#,
            &format!(r#"<link name="a_l5">{ball}</link>"#),
        );
        has(
            &all,
            &|f| matches!(f, Finding::AlwaysTouch { share, .. } if *share == 1.0),
        );

        // Traces of xacro only matter where they say something of the robot.
        let xacro = first(
            "<link",
            r#"<x:a xmlns:x="http://www.ros.org/wiki/xacro"/><link"#,
        );
        assert!(set_up(&xacro).unwrap_err().to_string().contains("xacro"));
        assert!(set_up(&first("0.1 0 0.1", "${x} 0 0")).is_err());
        let harmless = "<!-- <xacro:a/> ${b} --><gazebo><c>${d}</c></gazebo><link";
        assert!(set_up(&first("<link", harmless)).is_ok());
    }
}
