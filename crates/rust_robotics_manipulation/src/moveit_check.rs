//! Says what is wrong with the YAML files of a `*_moveit_config`, before MoveIt runs.
//!
//! MoveIt takes no notice of a setting whose name it does not know, and of most other
//! mistakes it only tells once the arm is to move. [`Check`] reads `kinematics.yaml`,
//! `joint_limits.yaml`, `ompl_planning.yaml`, `moveit_controllers.yaml` and
//! `ros2_controllers.yaml` together with the robot and its SRDF and names the lines;
//! [`Config::correct`] puts right what leaves no doubt and keeps everything else in the
//! files, comments too.
//!
//! What is an error here was tried out with the `move_group` and the `ros2_control` of
//! each [`Distro`], see `scripts/parity/moveit_config_check.py`. [`Config::upgrade`] only
//! shows what another version of ROS 2 changes.
//!
//! [`Check::advice`] is about settings that are right and make trouble once the arm moves, as
//! measured with `scripts/parity/arm_settings_bench.py`. Only [`Config::take_advice`] sets
//! them otherwise.

mod advice;
mod controllers;
mod distro;
mod near;
mod ompl;
#[cfg(test)]
mod tests;
mod yaml;

use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::fmt;
use std::ops::Range;
use std::path::{Path, PathBuf};

use rust_robotics_core::RoboticsResult;

use crate::files::{Files, Packages, Source};
use crate::moveit::{self, leads, MoveItFiles, Srdf};
use crate::robot_model::RobotModel;
use crate::setup::Severity;
use crate::srdf_fix::in_package;
use crate::xacro;
pub use advice::Advice;
pub use distro::Distro;
use near::near;
use yaml::{Kind, Node, Word};

/// Which of the files of MoveIt it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[non_exhaustive]
pub enum Part {
    /// `kinematics.yaml`
    Kinematics,
    /// `joint_limits.yaml`
    JointLimits,
    /// `ompl_planning.yaml`
    Ompl,
    /// `moveit_controllers.yaml`
    MoveItControllers,
    /// `ros2_controllers.yaml`, which is for ros2_control
    Ros2Controllers,
}

impl Part {
    /// How the file is usually called.
    pub fn name(self) -> &'static str {
        match self {
            Self::Kinematics => "kinematics.yaml",
            Self::JointLimits => "joint_limits.yaml",
            Self::Ompl => "ompl_planning.yaml",
            Self::MoveItControllers => "moveit_controllers.yaml",
            Self::Ros2Controllers => "ros2_controllers.yaml",
        }
    }
}

/// A file and what is in it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConfigFile {
    pub part: Part,
    pub path: PathBuf,
    /// Its path from the folder with the packages, such as
    /// `arm_moveit_config/config/kinematics.yaml`.
    pub in_package: PathBuf,
    pub text: String,
}

/// The YAML files that belong to one robot, those that are there.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct ConfigFiles {
    pub files: Vec<ConfigFile>,
    /// What the launch files of the package say, as some settings can be there.
    pub launch: String,
}

/// Something that is wrong with a file.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Finding {
    /// An error keeps something from working, a warning is about a setting that has no
    /// effect.
    pub severity: Severity,
    pub part: Part,
    /// From 1.
    pub line: usize,
    /// Its name with those that it is in, with dots between.
    pub setting: String,
    pub what: String,
    /// What to write instead, if that leaves no doubt.
    pub fix: Option<Fix>,
}

impl fmt::Display for Finding {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.setting.is_empty() {
            true => write!(f, "{}", self.what)?,
            false => write!(f, "{}: {}", self.setting, self.what)?,
        }
        match &self.fix {
            Some(fix) => write!(f, " ({fix})"),
            None => Ok(()),
        }
    }
}

/// What to write instead.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Fix {
    /// Empty if something is added.
    pub from: String,
    pub to: String,
    edits: Vec<(Range<usize>, String)>,
}

impl fmt::Display for Fix {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.from.is_empty() {
            true => write!(f, "add {}", self.to),
            false => write!(f, "{} -> {}", self.from, self.to),
        }
    }
}

impl Fix {
    /// Another word in the same place.
    fn word(word: &Word, to: &str) -> Option<Self> {
        let at = word.place.at.clone();
        (!at.is_empty()).then(|| Self {
            from: word.text.clone(),
            to: to.to_owned(),
            edits: vec![(at, to.to_owned())],
        })
    }

    fn value(node: &Node, to: &str) -> Option<Self> {
        let text = node.text()?.to_owned();
        let place = node.place.clone();
        Self::word(&Word { text, place }, to)
    }

    fn and(mut self, other: Option<Self>) -> Self {
        if let Some(other) = other {
            self.from = format!("{}, {}", self.from, other.from);
            self.to = format!("{}, {}", self.to, other.to);
            self.edits.extend(other.edits);
        }
        self
    }

    fn apply(&self, text: &str) -> String {
        let mut edits = self.edits.clone();
        edits.sort_by_key(|(at, _)| at.start);
        let mut text = text.to_owned();
        for (at, new) in edits.into_iter().rev() {
            text.replace_range(at, &new);
        }
        text
    }
}

/// Something that was put right.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Change {
    pub part: Part,
    /// In the file as it was then.
    pub line: usize,
    pub setting: String,
    pub fix: Fix,
}

impl fmt::Display for Change {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.setting, self.fix)
    }
}

/// What [`Config::correct`] makes.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Corrected {
    /// All files, also those that stay as they are.
    pub files: ConfigFiles,
    pub changes: Vec<Change>,
    /// What is left to be done by hand.
    pub check: Check,
}

/// The files together with the robot that they are for.
#[derive(Debug, Clone)]
#[non_exhaustive]
pub struct Config {
    pub files: ConfigFiles,
    pub model: RobotModel,
    pub srdf: Srdf,
    /// The version of ROS 2 that they are for.
    pub distro: Distro,
}

impl Config {
    /// For the default version of ROS 2, see [`Config::distro`].
    pub fn new(files: ConfigFiles, model: RobotModel, srdf: Srdf) -> Self {
        Self {
            files,
            model,
            srdf,
            distro: Distro::default(),
        }
    }

    /// Reads the files of a package that [`crate::moveit::find`] found.
    pub fn read(found: &MoveItFiles, package_dirs: &[PathBuf]) -> RoboticsResult<Self> {
        Self::read_from(found, package_dirs, Source::Disk)
    }

    /// The same with files in memory.
    pub fn read_in_files(found: &MoveItFiles, files: &Files) -> RoboticsResult<Self> {
        Self::read_from(found, &[], Source::Files(files))
    }

    fn read_from(
        found: &MoveItFiles,
        package_dirs: &[PathBuf],
        source: Source,
    ) -> RoboticsResult<Self> {
        let arguments = &found.xacro_arguments;
        let around = Packages::new(&found.urdf, package_dirs, source);
        let text = source.read(&found.urdf)?;
        let mut urdf = String::from_utf8_lossy(&text).into_owned();
        if xacro::is_xacro(&urdf) || found.urdf.extension().is_some_and(|e| e == "xacro") {
            urdf = xacro::expand(Some(&urdf), &found.urdf, &around, arguments)?.urdf;
        }
        let around = Packages::new(&found.srdf, package_dirs, source);
        Ok(Self::new(
            ConfigFiles::find_from(found, source),
            RobotModel::parse(&urdf, false)?.0,
            moveit::read_srdf(&found.srdf, &around, arguments)?,
        ))
    }

    pub fn check(&self) -> Check {
        Check::of(self)
    }

    /// What is wrong with this version of ROS 2 and was not with the one `from` which the
    /// files are.
    pub fn upgrade(&self, from: Distro) -> Check {
        let mut now = self.check();
        now.advice.clear();
        let mut before = self.clone();
        before.distro = from;
        let before = before.check().findings;
        now.findings.retain(|new| {
            let same = |old: &Finding| {
                (old.part, old.line, &old.setting, old.severity)
                    == (new.part, new.line, &new.setting, new.severity)
            };
            !before.iter().any(same)
        });
        now
    }

    /// Puts right what leaves no doubt.
    pub fn correct(&self) -> Corrected {
        self.correct_all(|now| now.check.findings.clone())
    }

    /// Of what [`Config::upgrade`] shows, puts right what leaves no doubt.
    pub fn correct_from(&self, from: Distro) -> Corrected {
        let is_new = |now: &Corrected| {
            let now = self.with(now.files.clone());
            now.upgrade(from)
        };
        let mut all = self.correct_all(|now| is_new(now).findings);
        all.check = is_new(&all);
        all
    }

    fn with(&self, files: ConfigFiles) -> Self {
        Self {
            files,
            ..self.clone()
        }
    }

    /// Of the findings that `of` picks.
    fn correct_all(&self, of: impl Fn(&Corrected) -> Vec<Finding>) -> Corrected {
        let mut now = Corrected {
            files: self.files.clone(),
            changes: Vec::new(),
            check: self.check(),
        };
        let mut passed: Vec<Finding> = Vec::new();
        loop {
            let mut open = of(&now).into_iter();
            let open = open.find(|f| f.fix.is_some() && !passed.contains(f));
            let Some(finding) = open else {
                return now;
            };
            let mut next = now.with(&finding, self);
            // With its right name, the value may turn out to be of the wrong kind, and
            // another file may have to say the same.
            for _ in 0..2 {
                let follows = |f: &&Finding| {
                    let near = f.part != finding.part || f.line == finding.line;
                    near && f.fix.is_some() && !now.check.findings.contains(f)
                };
                match next.check.findings.iter().find(follows).cloned() {
                    Some(more) => next = next.with(&more, self),
                    None => break,
                }
            }
            let (before, after) = (now.check.bad(), next.check.bad());
            match after.0 <= before.0 && after < before {
                true => now = next,
                false => passed.push(finding),
            }
        }
    }

    /// Those that are not as they were.
    pub fn changed<'a>(&self, now: &'a Corrected) -> Vec<&'a ConfigFile> {
        let pairs = self.files.files.iter().zip(&now.files.files);
        let changed = pairs.filter(|(old, new)| old.text != new.text);
        changed.map(|(_, new)| new).collect()
    }
}

/// What is wrong with the files.
#[derive(Debug, Clone, PartialEq, Default)]
#[non_exhaustive]
pub struct Check {
    /// In the order of the files and lines.
    pub findings: Vec<Finding>,
    /// What MoveIt takes, and what makes trouble once the arm moves. Empty for
    /// [`Config::upgrade`].
    pub advice: Vec<Advice>,
}

impl ConfigFiles {
    /// Those next to the SRDF and the joint limits, chosen like `moveit_configs_utils`
    /// does it.
    fn find_from(found: &MoveItFiles, source: Source) -> Self {
        let near = |file: &Path| {
            let dir = file.parent().unwrap_or(Path::new(""));
            let beside = dir.parent().map(|dir| dir.join("config"));
            [Some(dir.to_path_buf()), beside]
        };
        let files = [found.joint_limits.as_deref(), Some(&found.srdf)];
        let mut dirs: Vec<PathBuf> = Vec::new();
        for dir in files.into_iter().flatten().flat_map(near).flatten() {
            // The settings of one of several robots can be in a folder in `config`.
            let inside = dir.parent().filter(|up| up.ends_with("config"));
            let up = inside.map(Path::to_path_buf);
            for dir in [Some(dir.clone()), up].into_iter().flatten() {
                if !dirs.contains(&dir) {
                    dirs.push(dir);
                }
            }
        }
        let read = |path: &Path| {
            let bytes = source.read(path).ok()?;
            String::from_utf8(bytes).ok()
        };
        let mut all = Self::default();
        let mut add = |part, path: PathBuf| {
            if let Some(text) = read(&path) {
                all.files.push(ConfigFile {
                    part,
                    in_package: in_package(source, &path),
                    path,
                    text,
                });
            }
        };
        let first = |name: &str| {
            let mut paths = dirs.iter().map(|dir| dir.join(name));
            paths.find(|path| source.is_file(path))
        };
        for (part, path) in [
            (Part::Kinematics, first("kinematics.yaml")),
            (Part::JointLimits, found.joint_limits.clone()),
            (Part::Ompl, first("ompl_planning.yaml")),
            (
                Part::MoveItControllers,
                dirs.iter().find_map(|dir| {
                    let names = source.names(dir).into_iter();
                    let names: Vec<_> = names
                        .filter_map(|n| Some(n.strip_suffix("_controllers.yaml")?.to_owned()))
                        .filter(|name| !["ros", "ros2"].contains(&&name[..]))
                        .collect();
                    let robot = found.srdf.file_name().unwrap_or_default().to_string_lossy();
                    let robot = robot.split('.').next().unwrap_or_default().to_owned();
                    let usual = ["moveit".to_owned(), "moveit2".to_owned(), robot];
                    let of = match &names[..] {
                        [one] => Some(one),
                        _ => usual.iter().find(|name| names.contains(name)),
                    };
                    Some(dir.join(format!("{}_controllers.yaml", of?)))
                }),
            ),
            (
                Part::Ros2Controllers,
                first("ros2_controllers.yaml").or(first("ros_controllers.yaml")),
            ),
        ] {
            if let Some(path) = path {
                add(part, path);
            }
        }
        for dir in dirs.iter().filter_map(|dir| dir.parent()) {
            let launch = dir.join("launch");
            for name in source.names(&launch) {
                if ![".py", ".xml", ".yaml"].iter().any(|e| name.ends_with(e)) {
                    continue;
                }
                let text = read(&launch.join(name)).unwrap_or_default();
                for line in text.lines().filter(|l| !l.trim_start().starts_with('#')) {
                    all.launch.push_str(line);
                    all.launch.push('\n');
                }
            }
        }
        all
    }

    /// Files that were chosen in another way.
    pub fn new(files: Vec<ConfigFile>) -> Self {
        Self {
            files,
            launch: String::new(),
        }
    }

    pub fn get(&self, part: Part) -> Option<&ConfigFile> {
        self.files.iter().find(|file| file.part == part)
    }
}

/// What the program does if a value is of the wrong kind.
#[derive(Clone, Copy)]
enum Wrong {
    /// `move_group` ends.
    Stops(&'static str),
    Only(&'static str),
}

const NO_START: Wrong = Wrong::Stops("move_group ends right after its start");

struct Looker<'a> {
    distro: Distro,
    model: &'a RobotModel,
    srdf: &'a Srdf,
    launch: &'a str,
    /// Of the file that is looked at.
    text: &'a str,
    part: Part,
    /// The controllers that MoveIt is told of, each as often as it is.
    moveit_names: Vec<String>,
    findings: Vec<Finding>,
}

fn join(names: &[String]) -> String {
    match names {
        [all @ .., last] if all.len() > 5 => {
            format!(
                "{} and {} more up to {last}",
                all[..3].join(", "),
                all.len() - 3
            )
        }
        [] => String::new(),
        [one] => one.clone(),
        [all @ .., last] => format!("{} and {last}", all.join(", ")),
    }
}

/// Is filled in by something else.
fn open(name: &str) -> bool {
    name.contains(['$', '{', '(', '*'])
}

impl Looker<'_> {
    fn found(
        &mut self,
        severity: Severity,
        line: usize,
        setting: impl Into<String>,
        what: impl Into<String>,
        fix: Option<Fix>,
    ) {
        self.findings.push(Finding {
            severity,
            part: self.part,
            line,
            setting: setting.into(),
            what: what.into(),
            fix,
        });
    }

    /// Settings that only other versions of ROS 2 have. Returns them, too.
    fn of_others<'n>(&mut self, at: &str, map: &'n Node, owner: &str) -> Vec<&'n str> {
        let mut all = Vec::new();
        for (key, _) in map.map() {
            if let Some(others) = self.distro.elsewhere(owner, &key.text) {
                let what = self.only(&others);
                let setting = format!("{at}{}", key.text);
                self.found(Severity::Warning, key.place.line, setting, what, None);
                all.push(&key.text[..]);
            }
        }
        all
    }

    fn only(&self, others: &str) -> String {
        format!("has no effect in ROS 2 {}, only in {others}", self.distro)
    }

    /// Looks at the names in a map: those of the `known` that count as `needed` make an
    /// error if they are misspelt. Whether all needed ones are there now or could be.
    fn names(&mut self, at: &str, map: &Node, known: &[&str], needed: &[&str], others: Others) {
        let given: HashSet<&str> = map.map().iter().map(|(key, _)| &key.text[..]).collect();
        let mut seen = HashSet::new();
        for (key, _) in map.map() {
            let setting = format!("{at}{}", key.text);
            if !seen.insert(&key.text) {
                self.found(
                    Severity::Warning,
                    key.place.line,
                    &setting,
                    "is there twice, and only the last one counts",
                    None,
                );
            }
            if known.contains(&&key.text[..]) || open(&key.text) {
                continue;
            }
            let free = known.iter().copied().filter(|name| !given.contains(name));
            if let Some(meant) = near(&key.text, free) {
                let (severity, what) = match needed.contains(&meant) {
                    true => (
                        Severity::Error,
                        format!("{meant} is missing, this is another name"),
                    ),
                    false => (Severity::Warning, "nothing reads this name".to_owned()),
                };
                let fix = Fix::word(key, meant);
                self.found(severity, key.place.line, &setting, what, fix);
            } else if let Others::Useless(what) = others {
                self.found(Severity::Warning, key.place.line, &setting, what, None);
            }
        }
    }

    /// Whether a value is of this kind; says so if not.
    fn kind(&mut self, setting: &str, node: &Node, wanted: &str, wrong: Wrong) -> bool {
        let is = node.kind();
        let text = node.text().unwrap_or_default();
        // Something in it is filled in later.
        if is == Kind::Text && open(text) || is == Kind::Nothing {
            return true;
        }
        let inside = yaml::kind(text);
        let (good, named, new) = match wanted {
            "double" => {
                let whole = |t: &str| t.chars().all(|c| c.is_ascii_digit() || "+-".contains(c));
                let new = match (is, inside) {
                    (Kind::Integer, _) | (Kind::Text, Kind::Integer) => {
                        whole(text).then(|| format!("{text}.0"))
                    }
                    (Kind::Text, Kind::Double) => Some(text.to_owned()),
                    _ => None,
                };
                (is == Kind::Double, "a number with a point, like 1.0", new)
            }
            "integer" => {
                let short = text.strip_suffix(".0").or(text.strip_suffix('.'));
                let new = match (is, inside) {
                    (Kind::Double, _) => short.map(str::to_owned),
                    (Kind::Text, Kind::Integer) => Some(text.to_owned()),
                    _ => None,
                };
                (is == Kind::Integer, "a whole number without a point", new)
            }
            "bool" => {
                let new = match (is, inside, text) {
                    (Kind::Text, Kind::Bool, _) => Some(text.to_owned()),
                    (Kind::Integer, _, "0") => Some("false".into()),
                    (Kind::Integer, _, "1") => Some("true".into()),
                    _ => None,
                };
                (is == Kind::Bool, "true or false", new)
            }
            "string" => {
                let new = node.text().map(|text| format!("\"{text}\""));
                (is == Kind::Text, "a text", new)
            }
            "strings" => {
                let words = node.list().iter().all(|item| item.kind() == Kind::Text);
                let new = (is == Kind::Text && !text.contains([',', ' ', '[']) && !text.is_empty())
                    .then(|| format!("[{text}]"));
                (is == Kind::List && words, "a list of names", new)
            }
            _ => return true,
        };
        if good {
            return true;
        }
        let fix = new.and_then(|new| Fix::value(node, &new));
        let (severity, then) = match wrong {
            Wrong::Stops(then) => (Severity::Error, then),
            Wrong::Only(then) => (Severity::Warning, then),
        };
        let what = format!("has to be {named}: {then}");
        self.found(severity, node.place.line, setting, what, fix);
        false
    }

    fn kinds(&mut self, at: &str, map: &Node, known: &[(&str, &str)], wrong: Wrong) {
        for (name, kind) in known {
            if let Some((_, value)) = map.entry(name) {
                self.kind(&format!("{at}{name}"), value, kind, wrong);
            }
        }
    }

    /// The launch system stops at values that are not there.
    fn nothing(&mut self, at: &str, node: &Node) {
        self.nothing_at(at, node, "has no value, which stops the launch file");
    }

    fn nothing_at(&mut self, at: &str, node: &Node, what: &str) {
        for (key, value) in node.map() {
            let setting = format!("{at}{}", key.text);
            if value.kind() == Kind::Nothing {
                self.found(Severity::Error, key.place.line, &setting, what, None);
            }
            self.nothing_at(&format!("{setting}."), value, what);
        }
    }

    /// The joint names in a list. Returns those that the robot has, and those that it
    /// may have.
    fn joints(&mut self, setting: &str, words: &[Word], then: &str) -> BTreeSet<String> {
        let given: HashSet<&str> = words.iter().map(|w| &w.text[..]).collect();
        let mut there = BTreeSet::new();
        for word in words {
            if self.model.joint(&word.text).is_some() || open(&word.text) {
                there.insert(word.text.clone());
                continue;
            }
            let free = self.moving().filter(|name| !given.contains(name));
            let fix = near(&word.text, free).and_then(|meant| Fix::word(word, meant));
            let what = format!("the robot has no joint {}: {then}", word.text);
            self.found(Severity::Error, word.place.line, setting, what, fix);
        }
        there
    }

    /// The joints that have a motor of their own.
    fn moving(&self) -> impl Iterator<Item = &'_ str> + '_ {
        let all = self.model.joints.iter().filter(|joint| leads(joint));
        all.map(|joint| &joint.name[..])
    }

    /// The groups, and the joints with a motor in each.
    fn groups(&self) -> Vec<(&str, BTreeSet<&str>)> {
        let of = |group| {
            let all = self
                .srdf
                .joints_of(group, self.model, &mut HashSet::new())
                .ok();
            let own = all.into_iter().flatten().filter(|joint| leads(joint));
            let own = own.map(|joint| &joint.name[..]);
            own.filter(|name| !self.srdf.passive_joints.iter().any(|p| p == name))
                .collect::<BTreeSet<_>>()
        };
        let all = self.srdf.groups.iter();
        all.map(|group| (&group.name[..], of(group))).collect()
    }

    /// A map whose names are groups. Returns those that are.
    fn group_names<'n>(&mut self, map: &'n [(Word, Node)], what: &str) -> Vec<&'n (Word, Node)> {
        let serious = self.part == Part::Kinematics;
        let srdf = self.srdf;
        let named = |name: &str| srdf.groups.iter().any(|group| group.name == name);
        let mut good = Vec::new();
        for entry in map {
            let key = &entry.0;
            if named(&key.text) || open(&key.text) || srdf.groups.is_empty() {
                good.push(entry);
                continue;
            }
            let groups = srdf.groups.iter().map(|group| &group.name[..]);
            let free = groups.filter(|name| map.iter().all(|(key, _)| key.text != **name));
            let fix = near(&key.text, free).and_then(|meant| Fix::word(key, meant));
            let all: Vec<String> = srdf.groups.iter().map(|g| g.name.clone()).collect();
            let what = format!(
                "the SRDF has no group of this name, only {}: {what}",
                join(&all)
            );
            // One that is left over from another robot does no harm.
            let severity = match serious && fix.is_some() {
                true => Severity::Error,
                false => Severity::Warning,
            };
            self.found(severity, key.place.line, &key.text, what, fix);
            good.push(entry);
        }
        good
    }

    fn kinematics(&mut self, root: &Node) {
        // Some give the file to a program as it is.
        let mut root = root;
        while let [(key, inside)] = root.map() {
            let wrapped = ["ros__parameters", "robot_description_kinematics"];
            if key.text != "/**" && !wrapped.contains(&&key.text[..]) {
                break;
            }
            if key.text == "/**" {
                let built = self.launch.contains("MoveItConfigsBuilder");
                self.found(
                    if built { Severity::Error } else { Severity::Note },
                    key.place.line,
                    "",
                    "this is only read by programs that get the file itself; MoveItConfigsBuilder needs the groups at the top",
                    None,
                );
            }
            root = inside;
        }
        const SOLVER: [(&str, &str); 3] = [
            ("kinematics_solver", "string"),
            ("kinematics_solver_search_resolution", "double"),
            ("kinematics_solver_timeout", "double"),
        ];
        if root.map().is_empty() {
            let what =
                "there is no solver for any group, so that poses of the tool cannot be reached";
            self.found(Severity::Error, root.place.line.max(1), "", what, None);
        }
        self.nothing("", root);
        let what = "it gets no solver, so that poses of its tool cannot be reached";
        for (key, group) in self.group_names(root.map(), what) {
            let at = format!("{}.", key.text);
            let solver = group.get("kinematics_solver").and_then(Node::text);
            let own = solver
                .map(|solver| self.distro.of(solver))
                .unwrap_or_default();
            let mut known: Vec<_> = SOLVER.to_vec();
            known.extend(&own);
            let mut names: Vec<_> = known.iter().map(|k| k.0).collect();
            let others = match own.is_empty() {
                // The solver may have more.
                true => Others::Fine,
                false => Others::Useless("neither MoveIt nor this solver reads it"),
            };
            const OLD: &str = "kinematics_solver_attempts";
            if let Some((old, _)) = group.entry(OLD) {
                let what = "MoveIt 2 does not read it any more";
                let setting = format!("{at}{OLD}");
                self.found(Severity::Warning, old.place.line, setting, what, None);
                names.push(OLD);
            }
            if self.distro == Distro::Humble {
                names.push("kinematics_solver_ik_links");
            }
            if let (Some(solver), false) = (solver, own.is_empty()) {
                names.extend(self.of_others(&at, group, solver));
            }
            self.names(&at, group, &names, &["kinematics_solver"], others);
            if self.distro == Distro::Humble {
                // It makes a number of whatever is one.
                known.retain(|(name, _)| {
                    let own = SOLVER[1..].iter().any(|(own, _)| own == name);
                    let is_number = |value: &Node| {
                        let text = value.text().unwrap_or_default();
                        text.parse::<f64>().is_ok()
                    };
                    !(own && group.get(name).is_some_and(is_number))
                });
            }
            self.kinds(&at, group, &known, NO_START);
            match group.entry("kinematics_solver") {
                Some((_, value)) => {
                    self.plugin(&format!("{at}kinematics_solver"), value, "solver", what)
                }
                None if !group.map().is_empty() => {
                    let near = group.map().iter().find_map(|(key, _)| {
                        near(&key.text, names.iter().copied()).filter(|n| *n == "kinematics_solver")
                    });
                    if near.is_none() {
                        let what = format!("has no kinematics_solver: {what}");
                        self.found(Severity::Error, key.place.line, &key.text, what, None);
                    }
                }
                None => {}
            }
        }
    }

    /// The name of a plugin that is almost one of those that come with MoveIt.
    fn plugin(&mut self, setting: &str, value: &Node, owner: &str, then: &str) {
        let Some(text) = value.text() else { return };
        if self.plugin_of_others(setting, value, owner, then, None) {
            return;
        }
        let all = self.distro.of(owner);
        if all.iter().any(|(name, _)| *name == text) {
            return;
        }
        if let Some(meant) = near(text, all.iter().map(|(name, _)| *name)) {
            let what = format!("there is no plugin {text}: {then}");
            let fix = Fix::value(value, meant);
            self.found(Severity::Error, value.place.line, setting, what, fix);
        }
    }

    /// The same for one that only other versions have. Whether it is.
    fn plugin_of_others(
        &mut self,
        setting: &str,
        value: &Node,
        owner: &str,
        then: &str,
        instead: Option<&str>,
    ) -> bool {
        let text = value.text().unwrap_or_default();
        let Some(others) = self.distro.elsewhere(owner, text) else {
            return false;
        };
        let what = format!(
            "there is no {text} in ROS 2 {}, only in {others}: {then}",
            self.distro
        );
        let fix = instead.and_then(|new| Fix::value(value, new));
        self.found(Severity::Error, value.place.line, setting, what, fix);
        true
    }

    fn joint_limits(&mut self, root: &Node, timed: bool) {
        const TOP: [&str; 9] = [
            "joint_limits",
            "default_velocity_scaling_factor",
            "default_acceleration_scaling_factor",
            "default_robot_padding",
            "default_robot_scale",
            "default_object_padding",
            "default_attached_padding",
            "cartesian_limits",
            "shape_transform_cache_lookup_wait_time",
        ];
        const OWN: [(&str, &str); 8] = [
            ("has_velocity_limits", "bool"),
            ("max_velocity", "double"),
            ("has_acceleration_limits", "bool"),
            ("max_acceleration", "double"),
            ("has_jerk_limits", "bool"),
            ("max_jerk", "double"),
            ("min_position", "double"),
            ("max_position", "double"),
        ];
        // For the planners of Pilz and the like.
        const MORE: [&str; 9] = [
            "has_position_limits",
            "has_deceleration_limits",
            "max_deceleration",
            "has_effort_limits",
            "max_effort",
            "angle_wraparound",
            "has_soft_limits",
            "soft_lower_limit",
            "soft_upper_limit",
        ];
        // Humble plans without them.
        let needed: &[&str] = match self.distro {
            Distro::Humble => &[],
            _ => &["joint_limits"],
        };
        self.names("", root, &TOP, needed, Others::Fine);
        self.nothing("", root);
        let empty = Node {
            place: yaml::Place::default(),
            value: yaml::Content::Map(Vec::new()),
        };
        let joints = root.entry("joint_limits");
        let (top, joints) = joints.map_or((1, &empty), |(key, node)| (key.place.line, node));
        let model = self.model;
        let known: Vec<&str> = OWN.iter().map(|k| k.0).chain(MORE).collect();
        for (key, joint) in joints.map() {
            let at = format!("joint_limits.{}.", key.text);
            if model.joint(&key.text).is_none() && !open(&key.text) {
                let free = self.moving().filter(|name| joints.get(name).is_none());
                let fix = near(&key.text, free).and_then(|meant| Fix::word(key, meant));
                // One of a hand that is not there does no harm.
                self.found(
                    Severity::Warning,
                    key.place.line,
                    &at[..at.len() - 1],
                    "the robot has no such joint, so that its limits have no effect",
                    fix,
                );
            }
            let useless = Others::Useless("nothing reads this name");
            self.names(&at, joint, &known, &[], useless);
            for (has, max) in [
                ("has_velocity_limits", "max_velocity"),
                ("has_acceleration_limits", "max_acceleration"),
                ("has_jerk_limits", "max_jerk"),
            ] {
                let (flag, value) = (joint.entry(has), joint.entry(max));
                if let Some((_, flag)) = flag {
                    self.kind(&format!("{at}{has}"), flag, "bool", NO_START);
                }
                match (flag, value) {
                    (Some((_, flag)), Some((_, value))) if flag.is(true) => {
                        self.kind(&format!("{at}{max}"), value, "double", NO_START);
                    }
                    (None, Some((name, _))) => {
                        let misspelt = joint.map().iter().any(|(key, _)| {
                            key.text != max && near(&key.text, [has].into_iter()).is_some()
                        });
                        if !misspelt {
                            let what = format!("has no effect without {has}: true");
                            let fix = self.line_before(name, &format!("{has}: true"));
                            let setting = format!("{at}{max}");
                            self.found(Severity::Warning, name.place.line, setting, what, fix);
                        }
                    }
                    (Some((name, flag)), None) if flag.is(true) => {
                        let misspelt = joint.map().iter().any(|(key, _)| {
                            key.text != has && near(&key.text, [max].into_iter()).is_some()
                        });
                        if !misspelt {
                            let what = format!("has no effect without {max}");
                            let setting = format!("{at}{has}");
                            self.found(Severity::Warning, name.place.line, setting, what, None);
                        }
                    }
                    _ => {}
                }
            }
            for name in ["min_position", "max_position"] {
                if let Some((_, value)) = joint.entry(name) {
                    self.kind(&format!("{at}{name}"), value, "double", NO_START);
                }
            }
            if let Some((name, _)) = joint
                .entry("has_position_limits")
                .filter(|(_, v)| v.is(false))
            {
                if joint
                    .get("min_position")
                    .or(joint.get("max_position"))
                    .is_some()
                {
                    let setting = format!("{at}has_position_limits");
                    let what = "MoveIt does not read this: the limits on the position count, unless they are taken out";
                    self.found(Severity::Warning, name.place.line, setting, what, None);
                }
            }
        }
        if !timed {
            return;
        }
        let humble = self.distro == Distro::Humble;
        let useless = |value: f64| value <= 0.0;
        // Without these, no motion of the group comes out of the planner.
        let mut wanted: BTreeSet<String> = (self.groups().iter())
            .flat_map(|(_, joints)| joints.iter().map(|j| j.to_string()))
            .collect();
        if humble {
            // Here those that follow another one count as well.
            let halves = joints.map().iter().filter(|(key, joint)| {
                let on = joint.get("has_acceleration_limits");
                let half =
                    on.is_some_and(|on| on.is(true)) && joint.get("max_acceleration").is_none();
                half && self.model.joint(&key.text).is_some()
            });
            wanted.extend(halves.map(|(key, _)| key.text.clone()));
        }
        let mut missing: BTreeMap<&str, (usize, Vec<String>)> = BTreeMap::new();
        for name in &wanted {
            let entry = joints.entry(name);
            // The names in the file are only known later.
            if entry.is_none() && joints.map().iter().any(|(key, _)| open(&key.text)) {
                continue;
            }
            let line = entry.map_or(top, |(key, _)| key.place.line);
            let mut say = |what, line| {
                let all = missing.entry(what).or_insert((line, Vec::new()));
                all.1.push(name.clone());
            };
            let joint = entry.map_or(&empty, |(_, node)| node);
            let of = |has: &str, max: &str| {
                let on = joint.entry(has).filter(|(_, v)| !v.is(false));
                let value = joint.get(max);
                let value = value.filter(|v| v.kind() != Kind::Nothing);
                (joint.entry(has), on.and(value))
            };
            match of("has_acceleration_limits", "max_acceleration") {
                // It counts as 0.
                (Some((has, flag)), None) if humble && flag.is(true) => {
                    say("acceleration above 0", has.place.line)
                }
                (Some((has, _)), None) => say("acceleration", has.place.line),
                (None, _) => say("acceleration", line),
                (_, Some(value)) if value.number().is_some_and(useless) => {
                    say("acceleration above 0", value.place.line)
                }
                _ => {}
            }
            match of("has_velocity_limits", "max_velocity") {
                (Some((has, flag)), _) if flag.is(false) => say("velocity", has.place.line),
                (_, Some(value)) if value.number().is_some_and(useless) => {
                    say("velocity above 0", value.place.line)
                }
                _ => {}
            }
        }
        for (what, (line, names)) in missing {
            if humble && !what.ends_with('0') {
                let unit = match what {
                    "velocity" => "rad/s",
                    _ => "rad/s²",
                };
                let what = format!(
                    "no limit on the {what} for {}, so that MoveIt takes 1 {unit}: put in those of the arm (has_{what}_limits: true, max_{what})",
                    join(&names)
                );
                self.found(Severity::Warning, line, "joint_limits", what, None);
                continue;
            }
            let (of, one) = match &names[..] {
                [one] => (one.clone(), "it"),
                all => (join(all), "them"),
            };
            let then = match humble {
                true => "gives motions no time",
                false => "plans no motion",
            };
            let what = format!(
                "no limit on the {what} for {of}, so that MoveIt {then} with {one}: put in those of the arm (has_{0}_limits: true, max_{0})",
                what.split(' ').next().unwrap_or_default()
            );
            self.found(Severity::Error, line, "joint_limits", what, None);
        }
    }

    /// Something to stand beside it.
    fn line_before(&self, word: &Word, new: &str) -> Option<Fix> {
        let at = word.place.at.start;
        (!word.place.at.is_empty()).then(|| Fix {
            from: String::new(),
            to: new.to_owned(),
            edits: vec![(at..at, format!("{new}\u{0}"))],
        })
    }
}

/// What to say of names that are not known and not almost known.
#[derive(Clone, Copy)]
enum Others {
    Fine,
    Useless(&'static str),
}

impl Check {
    fn of(config: &Config) -> Self {
        let files = &config.files;
        let mut looker = Looker {
            distro: config.distro,
            model: &config.model,
            srdf: &config.srdf,
            launch: &files.launch,
            text: "",
            part: Part::Kinematics,
            moveit_names: Vec::new(),
            findings: Vec::new(),
        };
        let mut roots: BTreeMap<Part, Node> = BTreeMap::new();
        for file in &files.files {
            looker.part = file.part;
            match yaml::parse(&file.text) {
                Ok(root) => {
                    roots.insert(file.part, root);
                }
                Err((line, what)) => {
                    let what = format!("is no YAML, so that nothing starts with it: {what}");
                    looker.found(Severity::Error, line, "", what, None);
                }
            }
        }
        if let Some(root) = roots.get(&Part::Kinematics) {
            looker.part = Part::Kinematics;
            looker.kinematics(root);
        }
        let mut timed = true;
        if let Some(root) = roots.get(&Part::Ompl) {
            looker.part = Part::Ompl;
            looker.text = files.get(Part::Ompl).map_or("", |file| &file.text);
            looker.ompl(root);
            timed = looker.times(root);
        }
        if let Some(root) = roots.get(&Part::JointLimits) {
            looker.part = Part::JointLimits;
            looker.joint_limits(root, timed);
        }
        let moveit = roots.get(&Part::MoveItControllers);
        if let Some(simple) = moveit.and_then(|r| r.get("moveit_simple_controller_manager")) {
            let listed = simple.get("controller_names").map(Node::words);
            let own = simple.map().iter().map(|(key, _)| key.text.clone());
            let listed = listed.into_iter().flatten().map(|word| word.text);
            looker.moveit_names = own.chain(listed).collect();
        }
        let ros2 = roots.get(&Part::Ros2Controllers).map(|root| {
            looker.part = Part::Ros2Controllers;
            looker.spawners();
            looker.ros2_controllers(root)
        });
        if let Some(root) = roots.get(&Part::MoveItControllers) {
            looker.part = Part::MoveItControllers;
            looker.moveit_controllers(root, ros2.as_ref());
        }
        let mut findings = looker.findings;
        findings.sort_by_key(|f| (f.part, f.line));
        findings.dedup();
        let advice = Vec::new();
        Self { findings, advice }.advised(config, &roots)
    }

    pub fn count(&self, severity: Severity) -> usize {
        let all = self.findings.iter();
        all.filter(|f| f.severity == severity).count()
    }

    fn bad(&self) -> (usize, usize) {
        (self.count(Severity::Error), self.count(Severity::Warning))
    }
}

impl Corrected {
    fn with(&self, finding: &Finding, config: &Config) -> Self {
        let mut next = self.clone();
        let fix = finding.fix.clone().expect("it has one");
        let file = next.files.files.iter_mut().find(|f| f.part == finding.part);
        if let Some(file) = file {
            file.text = finish(&fix.apply(&file.text));
        }
        next.changes.push(Change {
            part: finding.part,
            line: finding.line,
            setting: finding.setting.clone(),
            fix,
        });
        next.check = config.with(next.files.clone()).check();
        next
    }
}

/// Puts what was added into a line of its own, or beside the other in `{...}`.
fn finish(text: &str) -> String {
    let Some(mark) = text.find('\u{0}') else {
        return text.to_owned();
    };
    let line = text[..mark].rfind('\n').map_or(0, |k| k + 1);
    let start = &text[line..mark];
    let indent = &start[..start.len() - start.trim_start().len()];
    let between = match start.contains('{') || start.trim_start().starts_with('-') {
        true if start.contains('{') => ", ".to_owned(),
        true => format!("\n{indent}  "),
        false => format!("\n{indent}"),
    };
    text.replacen('\u{0}', &between, 1)
}
