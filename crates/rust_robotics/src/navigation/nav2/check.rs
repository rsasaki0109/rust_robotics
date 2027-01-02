//! What is wrong with a parameter file of Nav2, for those who stay with Nav2:
//!
//! ```no_run
//! # use rust_robotics::navigation::nav2::check::Check;
//! # fn demo() -> Result<(), Box<dyn std::error::Error>> {
//! let check = Check::read("nav2_params.yaml")?;
//! println!("{check}");
//! # Ok(())
//! # }
//! ```
//!
//! Nav2 takes no notice of a name that it does not know, so that a setting
//! that is misspelt, or in the wrong place, changes nothing and nobody is told.
//! It does not start with a value of another kind than the one it wants, and `20`
//! is another kind than `20.0`; what it says then is far from the line in the file.
//!
//! Which names there are was asked of Nav2 itself, with all of the plugins that
//! come with it, see [`Known`]. Plugins from elsewhere are named in
//! [`unchecked`](Check::unchecked).
//!
//! The behavior trees of Nav2 (`.xml`) are looked at in the same way: nodes and ports
//! that this version does not have, values that it refuses, and variables that nothing
//! writes.
//!
//! And some settings are right, and make trouble on the way. Those that were measured to
//! do so are in [`advice`](Check::advice).

mod advice;
mod fix;
mod known;
mod names;
mod trees;
mod upgrade;

pub use advice::Advice;
pub use fix::{Change, Corrected, Fix};
pub use known::Known;
pub use upgrade::{Moved, Upgrade};

use std::collections::BTreeMap;
use std::fmt;
use std::path::Path;

use super::super::files::{items, lines, plain, read_text, Line};
use super::{distance, invalid, is_node, show, RoboticsError, RoboticsResult, COSTMAPS};

/// What comes of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Outcome {
    /// Nav2 does not start, or only a part of it.
    Fails,
    /// Nav2 starts, and does not do what the file says.
    Ignored,
    /// Without effect because of another setting, which may be on purpose.
    Unused,
}

/// Something that is wrong.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Finding {
    pub outcome: Outcome,
    /// In the file, from 1.
    pub line: usize,
    /// Node and parameter, such as `controller_server FollowPath.vx_max`.
    pub setting: String,
    pub what: String,
    /// What to write instead, if there is no doubt; see [`Check::correct`].
    pub fix: Option<Fix>,
}

/// What came of a check. Prints as a report.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Check {
    /// In the order of the file.
    pub findings: Vec<Finding>,
    /// What Nav2 takes as it is, and would be better otherwise. Not for
    /// [`Check::upgrade`], nor for trees.
    pub advice: Vec<Advice>,
    /// Settings that were looked at.
    pub settings: usize,
    /// Nodes and plugins that do not come with Nav2.
    pub unchecked: Vec<String>,
    /// The version that the names are from.
    pub version: String,
    /// What there is, and what that is: node, place in it, and owner in the table.
    owned: Vec<(String, String, String)>,
    /// Of a behavior tree, and not of parameters.
    tree: bool,
}

impl Known {
    fn has_list(&self, list: &Listed) -> bool {
        match list.list {
            "motion_model" => self.owners.contains_key("mppi::DiffDriveMotionModel"),
            // As in the BT navigator of Humble.
            name => self.get(list.of, name).is_some(),
        }
    }
}

/// Kinds of things that a node or plugin has a list of, each with settings
/// under its name.
struct Listed {
    of: &'static str,
    /// The setting with the list.
    list: &'static str,
    /// What each of them is, or `""` for a plugin, which says so itself.
    kind: &'static str,
}

const fn listed(of: &'static str, list: &'static str, kind: &'static str) -> Listed {
    Listed { of, list, kind }
}

const LISTS: [Listed; 27] = [
    listed("controller_server", "controller_plugins", ""),
    listed("controller_server", "goal_checker_plugins", ""),
    listed("controller_server", "progress_checker_plugins", ""),
    // Only one in Humble.
    listed("controller_server", "progress_checker_plugin", ""),
    listed("controller_server", "path_handler_plugins", ""),
    listed(
        "nav2_controller::CompositeProgressChecker",
        "progress_checker_plugins",
        "",
    ),
    // Since Lyrical a plugin as well.
    listed(MPPI, "motion_model", ""),
    listed("planner_server", "planner_plugins", ""),
    listed("smoother_server", "smoother_plugins", ""),
    listed("behavior_server", "behavior_plugins", ""),
    listed("bt_navigator", "navigators", ""),
    listed("waypoint_follower", "waypoint_task_executor_plugin", ""),
    listed("costmap", "plugins", ""),
    listed("costmap", "filters", ""),
    listed("nav2_costmap_2d::PluginContainerLayer", "plugins", ""),
    listed("route_server", "edge_cost_functions", ""),
    listed("route_server", "operations", ""),
    listed("route_server", "graph_file_loader", ""),
    listed("docking_server", "dock_plugins", ""),
    listed("docking_server", "docks", "dock"),
    listed("collision_monitor", "polygons", "polygon"),
    listed(
        "collision_monitor",
        "observation_sources",
        "collision_source",
    ),
    listed("collision_detector", "polygons", "polygon"),
    listed(
        "collision_detector",
        "observation_sources",
        "collision_source",
    ),
    listed("polygon", "velocity_polygons", "velocity_polygon"),
    listed(
        "nav2_costmap_2d::ObstacleLayer",
        "observation_sources",
        "observation_source",
    ),
    listed(
        "nav2_costmap_2d::VoxelLayer",
        "observation_sources",
        "observation_source",
    ),
];

/// Settings that take one of a few words, and stop Nav2 with others.
const CHOICES: [(&str, &str, &[&str]); 7] = [
    (
        "amcl",
        "robot_model_type",
        &[
            "nav2_amcl::DifferentialMotionModel",
            "nav2_amcl::OmniMotionModel",
        ],
    ),
    (MPPI, "motion_model", &["DiffDrive", "Omni", "Ackermann"]),
    (
        "nav2_smac_planner::SmacPlannerHybrid",
        "motion_model_for_search",
        &["DUBIN", "REEDS_SHEPP"],
    ),
    (
        "polygon",
        "action_type",
        &["stop", "slowdown", "limit", "approach", "none"],
    ),
    (
        "polygon",
        "type",
        &["polygon", "circle", "velocity_polygon"],
    ),
    (
        "collision_source",
        "type",
        &["scan", "pointcloud", "range", "polygon", "costmap"],
    ),
    (
        "observation_source",
        "data_type",
        &["LaserScan", "PointCloud2"],
    ),
];

/// Settings that are only read with another one: owner, how they begin, the
/// other one and what it has to be.
const ONLY_WITH: [(&str, &str, &str, &str); 7] = [
    (MPPI, "AckermannConstraints.", "motion_model", "Ackermann"),
    ("collision_source", "min_height", "type", "pointcloud"),
    ("collision_source", "max_height", "type", "pointcloud"),
    (
        "collision_source",
        "use_global_height",
        "type",
        "pointcloud",
    ),
    ("polygon", "slowdown_ratio", "action_type", "slowdown"),
    ("polygon", "linear_limit", "action_type", "limit"),
    ("polygon", "angular_limit", "action_type", "limit"),
];

const MPPI: &str = "nav2_mppi_controller::MPPIController";
const DWB: &str = "dwb_core::DWBLocalPlanner";

const CRITIC: &str = "it is not in the list of critics";

/// Settings with other names than now, and whether they still mean the same. Only
/// used where the new one is known. From the migration guides of Nav2, and those of the
/// behavior server from the defaults of both versions.
const RENAMED: [(&str, &str, bool); 9] = [
    (
        "default_bt_xml_filename",
        "default_nav_to_pose_bt_xml",
        false,
    ),
    ("progress_checker_plugin", "progress_checker_plugins", true),
    ("costmap_topic", "local_costmap_topic", true),
    ("footprint_topic", "local_footprint_topic", true),
    ("viz_expansions", "debug_visualizations", true),
    ("final_rotation", "prefer_final_rotation", false),
    ("motion_target_dist", "max_lookahead", false),
    ("dock_backwards", "dock_direction", false),
    ("max_points", "min_points", false),
];

/// Nodes with other names than now.
const OLD_NODES: [(&str, &str); 2] = [
    ("recoveries_server", "behavior_server"),
    ("map_saver_server", "map_saver"),
];

/// Whether a version takes one of the words of [`CHOICES`].
fn allowed(owner: &str, word: &str, known: &Known) -> bool {
    match (owner, word) {
        ("polygon", "velocity_polygon" | "limit" | "none") => known.since("jazzy"),
        ("collision_source", "polygon") => known.since("jazzy"),
        ("collision_source", "costmap") => known.since("lyrical"),
        _ => true,
    }
}

/// The corners that the numbers of a polygon make, as the versions since Jazzy
/// want them: `"[[0.3, 0.2], …]"`.
fn corners(list: &str) -> Option<String> {
    let all = items(plain(list));
    let numbers = all.iter().all(|v| plain(v).parse::<f64>().is_ok());
    if !numbers || all.len() % 2 != 0 {
        return None;
    }
    let pairs = all.chunks(2).map(|p| format!("[{}, {}]", p[0], p[1]));
    let pairs: Vec<String> = pairs.collect();
    Some(format!("\"[{}]\"", pairs.join(", ")))
}

/// The kind of a value as ROS takes it, which depends on how it is written.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Bool,
    Int,
    Double,
    Text,
    List(&'static str),
    /// Of several kinds, which ROS does not read.
    Mixed,
    EmptyList,
    Nothing,
    /// Not known before it is started, or of no use to look at.
    Any,
}

impl Kind {
    fn of(value: &str) -> Self {
        let quoted = value.starts_with(['"', '\'']);
        if quoted || value.starts_with(['|', '>']) {
            return Self::Text;
        }
        if value.is_empty() {
            return Self::Nothing;
        }
        // Filled in when it is launched.
        if value.contains("$(") {
            return Self::Any;
        }
        if let Some(list) = value.strip_prefix('[') {
            let list = list.strip_suffix(']').unwrap_or(list);
            let kinds: Vec<Self> = items(list).into_iter().map(Self::of).collect();
            return match kinds[..] {
                [] => Self::EmptyList,
                _ if kinds.contains(&Self::Any) => Self::Any,
                [first, ..] if kinds.iter().any(|&k| k != first) => Self::Mixed,
                [Self::Bool, ..] => Self::List("bools"),
                [Self::Int, ..] => Self::List("ints"),
                [Self::Double, ..] => Self::List("doubles"),
                [Self::Text, ..] => Self::List("strings"),
                _ => Self::Mixed,
            };
        }
        let words = ["y", "yes", "true", "on", "n", "no", "false", "off"];
        let small = value.to_lowercase();
        let first = small[..1].to_uppercase() + &small[1..];
        if words.contains(&&small[..])
            && [&small, &first, &small.to_uppercase()].contains(&&value.to_string())
        {
            return Self::Bool;
        }
        let digits = value.strip_prefix(['+', '-']).unwrap_or(value);
        let hex = digits.strip_prefix("0x").or(digits.strip_prefix("0X"));
        if hex.is_some_and(|h| i64::from_str_radix(h, 16).is_ok()) || value.parse::<i64>().is_ok() {
            return Self::Int;
        }
        let special = [".inf", ".nan"].contains(&&digits.to_lowercase()[..]);
        if special || value.parse::<f64>().is_ok() {
            return Self::Double;
        }
        Self::Text
    }

    /// As the table names it.
    fn name(self) -> &'static str {
        match self {
            Self::Bool => "bool",
            Self::Int => "int",
            Self::Double => "double",
            Self::Text => "string",
            Self::List(kind) => kind,
            Self::Mixed | Self::EmptyList | Self::Nothing | Self::Any => "",
        }
    }
}

/// How people call the kinds in the table.
fn called(kind: &str) -> &str {
    match kind {
        "bool" => "true or false",
        "int" => "a whole number",
        "double" => "a number with a point",
        "string" => "a text",
        "bools" => "a list of true and false",
        "ints" => "a list of whole numbers",
        "doubles" => "a list of numbers with points",
        "strings" => "a list of texts",
        other => other,
    }
}

/// The value as it has to be written, if that is clear.
fn rewritten(value: &str, wanted: &str) -> Option<String> {
    let inside = plain(value);
    // 026 was more likely 0.26 than 26.
    let sure = |v: &str| {
        let digits = v.trim().trim_start_matches(['-', '+']);
        !(digits.starts_with('0') && digits[1..].starts_with(|c: char| c.is_ascii_digit()))
    };
    let pointed = |v: &str| {
        let number: f64 = v.trim().parse().ok().filter(|_| sure(v))?;
        let text = v.trim().to_string();
        let whole = !text.contains(['.', 'e', 'E', 'n']);
        number
            .is_finite()
            .then(|| if whole { text + ".0" } else { text })
    };
    match wanted {
        "double" if !value.starts_with('[') => pointed(inside),
        "doubles" => {
            let all: Option<Vec<_>> = items(inside).into_iter().map(pointed).collect();
            all.filter(|a| !a.is_empty())
                .map(|a| format!("[{}]", a.join(", ")))
        }
        "int" => {
            let number: f64 = inside.parse().ok().filter(|_| sure(inside))?;
            (number.fract() == 0.0).then(|| format!("{number:.0}"))
        }
        "bool" => match &inside.to_lowercase()[..] {
            "true" | "1" => Some("true".into()),
            "false" | "0" => Some("false".into()),
            _ => None,
        },
        "string" if value.starts_with('[') => match Kind::of(value) {
            Kind::List("strings") => {
                let all: Vec<_> = items(inside).into_iter().map(plain).collect();
                Some(format!("\"{}\"", all.join(" ")))
            }
            _ => Some(format!("\"{value}\"")),
        },
        "string" => Some(format!("\"{inside}\"")),
        "strings" if !value.starts_with('[') => {
            let all: Vec<_> = inside.split([' ', ',']).filter(|v| !v.is_empty()).collect();
            Some(format!("[{}]", all.join(", ")))
        }
        _ => None,
    }
}

/// A setting in the file.
struct Entry {
    node: String,
    /// With dots.
    name: String,
    value: String,
    line: usize,
    /// Another one follows that replaces it.
    replaced: bool,
}

/// Settings below a name, and what they are for.
struct Section {
    /// Where it is, such as `FollowPath` or `obstacle_layer.scan`, or `""` for the
    /// node itself.
    at: String,
    owners: Vec<String>,
}

impl Section {
    /// The name within it, if that is where the setting is.
    fn within<'a>(&self, name: &'a str) -> Option<&'a str> {
        match &self.at[..] {
            "" => Some(name),
            at => name.strip_prefix(at)?.strip_prefix('.'),
        }
    }
}

impl Check {
    /// Look at a parameter file, or at a behavior tree. An error if it cannot be read,
    /// or is neither.
    pub fn read(yaml: impl AsRef<Path>) -> RoboticsResult<Self> {
        let yaml = yaml.as_ref();
        Self::parse(&read_text(yaml)?, &Known::default()).map_err(|e| match e {
            RoboticsError::InvalidParameter(e) => invalid(&format!("{}: {e}", yaml.display())),
            e => e,
        })
    }

    /// The same from the text of such a file, for some version of Nav2.
    pub fn parse(yaml: &str, known: &Known) -> RoboticsResult<Self> {
        if trees::is_tree(yaml) {
            return trees::parse(yaml, known);
        }
        let mut check = Self::new(known);
        let entries = check.entries(yaml);
        if entries.is_empty() && check.findings.is_empty() {
            return Err(invalid("there are no ros__parameters in it"));
        }
        check.settings = entries.len();
        let mut nodes: Vec<&str> = Vec::new();
        for e in &entries {
            if !nodes.contains(&&e.node[..]) {
                nodes.push(&e.node);
            }
        }
        for node in nodes {
            check.node(node, &entries, known);
        }
        check.together(&entries);
        check.default_trees(&entries);
        check.advice = advice::all(&check.owned, &entries, known);
        check.findings.sort_by_key(|f| f.line);
        check.unchecked.dedup();
        Ok(check)
    }

    /// Whether it was a behavior tree, and not a parameter file.
    pub fn is_tree(&self) -> bool {
        self.tree
    }

    /// How many there are of a kind.
    pub fn count(&self, outcome: Outcome) -> usize {
        self.findings
            .iter()
            .filter(|f| f.outcome == outcome)
            .count()
    }

    fn found(&mut self, outcome: Outcome, line: usize, setting: &str, what: impl Into<String>) {
        self.findings.push(Finding {
            outcome,
            line,
            setting: setting.to_string(),
            what: what.into(),
            fix: None,
        });
    }

    /// How to correct what was found last.
    fn fix(&mut self, fix: Option<Fix>) {
        if let Some(last) = self.findings.last_mut() {
            last.fix = fix;
        }
    }

    /// An empty one, for some version.
    fn new(known: &Known) -> Self {
        Self {
            findings: Vec::new(),
            advice: Vec::new(),
            settings: 0,
            unchecked: Vec::new(),
            version: known.version.clone(),
            owned: Vec::new(),
            tree: false,
        }
    }

    /// The settings, and what keeps ROS from reading the file at all.
    fn entries(&mut self, yaml: &str) -> Vec<Entry> {
        const ALL: &str = "no node starts with this file, since ROS cannot read it";
        for (k, line) in yaml.lines().enumerate() {
            let space = &line[..line.len() - line.trim_start().len()];
            let bare = line.trim_start();
            if space.contains('\t') && !bare.is_empty() && !bare.starts_with('#') {
                self.found(
                    Outcome::Fails,
                    k + 1,
                    bare.split(':').next().unwrap_or(bare),
                    format!("there is a tab before it, where only spaces may be; {ALL}"),
                );
            }
        }
        // How far in the other lines are says nothing then.
        if !self.findings.is_empty() {
            return Vec::new();
        }
        let all = lines(yaml);
        // One without parameters is wrong once.
        let mut lacking: Vec<&str> = Vec::new();
        let mut entries: Vec<Entry> = Vec::new();
        for (
            k,
            Line {
                path,
                value,
                number,
            },
        ) in all.iter().enumerate()
        {
            let below = all.get(k + 1);
            let below =
                below.is_some_and(|n| n.path.len() > path.len() && n.path.starts_with(path));
            let at = path.iter().position(|p| p == "ros__parameters");
            let named = path.join(" ");
            let Some(at) = at.filter(|&at| path.len() > at + 1) else {
                if !below && !lacking.contains(&&path[0][..]) {
                    lacking.push(&path[0]);
                    let what = if at.is_some() {
                        "there is nothing below it".to_string()
                    } else {
                        let near = path.iter().find(|p| {
                            let p = p.to_lowercase();
                            p.starts_with("ros_") && p.contains("param")
                        });
                        match near {
                            Some(p) => format!("it has to be ros__parameters, not {p}"),
                            None => "there is no ros__parameters above it".into(),
                        }
                    };
                    self.found(Outcome::Fails, *number, &named, format!("{what}; {ALL}"));
                }
                continue;
            };
            if value.is_empty() && below {
                continue;
            }
            let node = path[..at].join("/").trim_matches('/').to_string();
            // An anchor and a tag say nothing about the value.
            let mut value = &value[..];
            while value.starts_with(['&', '!']) {
                value = value.split_once(' ').map_or("", |(_, v)| v.trim());
            }
            let name = path[at + 1..].join(".");
            let setting = title(&node, &name);
            let mut better = None;
            let bad = match Kind::of(value) {
                Kind::Nothing => Some("it has no value".to_string()),
                Kind::Mixed => {
                    better = rewritten(value, "doubles").filter(|_| !value.contains(['"', '\'']));
                    Some(format!(
                        "{value} has values of several kinds{}",
                        better
                            .as_ref()
                            .map_or(String::new(), |b| format!("; write {b}"))
                    ))
                }
                _ if value.starts_with('*') => {
                    Some("ROS knows no references to other places of a file".into())
                }
                _ => None,
            };
            let mut value = value.to_string();
            if let Some(bad) = bad {
                self.found(Outcome::Fails, *number, &setting, format!("{bad}; {ALL}"));
                self.fix(better.map(|to| Fix::Value {
                    from: value.clone(),
                    to,
                }));
                // So that nothing more is said about it.
                value = "$()".into();
            }
            let same = |e: &&mut Entry| e.node == node && e.name == name && !e.replaced;
            if let Some(first) = entries.iter_mut().find(same) {
                first.replaced = true;
                let line = first.line;
                let kinds = [&first.value, &value].map(|v| Kind::of(v));
                let (outcome, more) = match kinds[0] == kinds[1] || kinds.contains(&Kind::Any) {
                    true => (Outcome::Ignored, "which replaces this one"),
                    // Seen with Nav2, which then takes the kind of the first.
                    false => (
                        Outcome::Fails,
                        "with a value of another kind; the node does not start",
                    ),
                };
                let what = format!("it is there again in line {number}, {more}");
                self.found(outcome, line, &setting, what);
            }
            entries.push(Entry {
                node,
                name,
                value,
                line: *number,
                replaced: false,
            });
        }
        entries
    }

    /// Everything that is given to one node.
    fn node(&mut self, node: &str, entries: &[Entry], known: &Known) {
        let own: Vec<&Entry> = entries
            .iter()
            .filter(|e| e.node == node && !e.replaced)
            .collect();
        let line = own.first().map_or(1, |e| e.line);
        let short = node.rsplit('/').next().unwrap_or(node);
        if node == "**" {
            self.everywhere(&own, known);
            return;
        }
        let is_costmap = COSTMAPS.contains(&short);
        if is_costmap && !is_node(node, &format!("{short}/{short}")) {
            let what = format!(
                "the node is {short}/{short}, so that the name has to be there twice; none of its {} settings are read",
                own.len()
            );
            self.found(Outcome::Ignored, line, node, what);
        }
        let given = |name: &str| own.iter().any(|e| e.name == name);
        // Several of these run with names of their own.
        let owner = if is_costmap {
            "costmap"
        } else if known.is_node(short) {
            short
        } else if short.starts_with("lifecycle_manager") {
            "lifecycle_manager"
        } else if given("mask_topic") {
            "costmap_filter_info_server"
        } else if given("yaml_filename") {
            "map_server"
        } else {
            self.stranger(node, short, own.len(), line, known);
            return;
        };

        let needed: &[&str] = match owner {
            "docking_server" => &["dock_plugins"],
            _ if owner.starts_with("collision_") => &["polygons", "observation_sources"],
            _ => &[],
        };
        if owner == "docking_server"
            && !known.since("jazzy")
            && !given("docks")
            && !given("dock_database")
        {
            let what = "it or dock_database has to be there; the node does not start";
            self.found(Outcome::Fails, line, &title(node, "docks"), what);
        }
        for name in needed.iter().filter(|n| !given(n)) {
            let what = "it has to be there; the node does not start";
            self.found(Outcome::Fails, line, &title(node, name), what);
        }
        let mut sections = vec![Section {
            at: String::new(),
            owners: vec![owner.to_string()],
        }];
        // Those that are listed may list others.
        let mut next = 0;
        while next < sections.len() {
            let more = self.listed_by(&sections[next], node, &own, entries, known);
            sections.extend(more);
            next += 1;
        }
        for section in &sections {
            for owner in &section.owners {
                let owned = (node.to_string(), section.at.clone(), owner.clone());
                self.owned.push(owned);
            }
        }
        // Several names below one that nobody reads are one mistake.
        let mut unread: BTreeMap<String, (usize, usize)> = BTreeMap::new();
        for e in &own {
            let Some(section) = home(&sections, &e.name) else {
                continue;
            };
            let name = section.within(&e.name).unwrap_or(&e.name);
            if section.owners.is_empty()
                || name.starts_with("qos_overrides")
                || e.name == "use_sim_time"
            {
                continue;
            }
            let is_known = |o: &String| known.get(o, &spelt(o, name)).is_some();
            let setting = title(node, &e.name);
            if let Some(why) = without(section, name, &own, known) {
                // All of a critic are one thing.
                match name.split_once('.').filter(|_| why.starts_with(CRITIC)) {
                    Some((critic, _)) => {
                        let at = format!("{}.{critic}", section.at);
                        unread.entry(at).or_insert((e.line, 0)).1 += 1;
                    }
                    None => self.found(Outcome::Unused, e.line, &setting, why),
                }
                continue;
            }
            if section.owners.iter().any(is_known) {
                self.value(e, &setting, section, name, known);
                continue;
            }
            // A plugin that nobody asked for?
            if let Some((group, _)) = name.split_once('.') {
                let at = match &section.at[..] {
                    "" => group.to_string(),
                    at => format!("{at}.{group}"),
                };
                let is_one = ["plugin", "type"]
                    .iter()
                    .any(|k| given(&format!("{at}.{k}")));
                let whole = section.owners.iter().any(|o| {
                    let mut names = known.owners.get(o).into_iter().flatten();
                    names.any(|(n, _)| n.starts_with(&format!("{group}.")))
                });
                if is_one || !whole {
                    let count = unread.entry(at).or_insert((e.line, 0));
                    count.1 += 1;
                    continue;
                }
            }
            let codes = name == "error_code_names" && owner == "bt_navigator";
            if codes && known.get(owner, "error_code_name_prefixes").is_some() {
                let what = "it is error_code_name_prefixes now, without _error_code at the end of each; the node does not start with the old one";
                self.found(Outcome::Fails, e.line, &setting, what);
                let all = names(&e.value);
                let all = all.iter().all(|n| n.ends_with("_error_code"));
                self.fix(all.then(|| Fix::Renamed {
                    from: name.into(),
                    to: "error_code_name_prefixes".into(),
                    without: "_error_code".into(),
                }));
                continue;
            }
            let (what, near) = self.unknown(section, name, &sections, known);
            self.found(Outcome::Ignored, e.line, &setting, what);
            // Not if it is there already, or its value would be a wrong one then.
            let near = near.filter(|near| {
                let full = match e.name.strip_suffix(name) {
                    Some(before) => format!("{before}{near}"),
                    None => near.clone(),
                };
                let kind = section.owners.iter().find_map(|o| known.get(o, near));
                let kind = kind.map_or("bool", |p| &p.kind);
                !given(&full)
                    && (fits(Kind::of(&e.value), kind) || rewritten(&e.value, kind).is_some())
            });
            let last = |n: &str| n.rsplit('.').next().unwrap_or(n).to_string();
            self.fix(near.map(|to| Fix::Name {
                from: last(name),
                to: last(&to),
            }));
        }
        for (at, (line, count)) in unread {
            let (outcome, what) = unlisted(&at, count, &sections, &own, known);
            self.found(outcome, line, &title(node, &at), what);
        }
    }

    /// A node that Nav2 does not have.
    fn stranger(&mut self, node: &str, short: &str, count: usize, line: usize, known: &Known) {
        let renamed = OLD_NODES.iter().find(|(old, _)| *old == short);
        let nodes = known.owners.keys().map(String::as_str);
        let nodes = nodes.filter(|n| known.is_node(n));
        let near = || {
            let all = nodes.chain(COSTMAPS);
            all.filter(|n| distance(n, short) <= 2).min()
        };
        let wanted = renamed.map(|(_, new)| *new).or_else(near);
        match wanted {
            Some(wanted) => {
                let what = format!("there is no such node, it is called {wanted}; none of its {count} settings are read");
                self.found(Outcome::Ignored, line, node, what);
            }
            None => self.unchecked.push(node.to_string()),
        }
    }

    /// Settings under `/**`, which every node gets.
    fn everywhere(&mut self, own: &[&Entry], known: &Known) {
        for e in own {
            let mut kinds = known
                .owners
                .values()
                .filter_map(|o| o.get(&e.name))
                .peekable();
            if e.name == "use_sim_time" || e.name.contains('.') {
                continue;
            }
            let setting = title("/**", &e.name);
            if kinds.peek().is_none() {
                self.found(Outcome::Ignored, e.line, &setting, "no node of Nav2 has it");
                continue;
            }
            let kind = Kind::of(&e.value);
            if !kinds.any(|p| fits(kind, &p.kind)) {
                self.found(Outcome::Fails, e.line, &setting, "it is of another kind");
            }
        }
    }

    /// The sections that one has lists of, and what is wrong with those lists.
    fn listed_by(
        &mut self,
        section: &Section,
        node: &str,
        own: &[&Entry],
        entries: &[Entry],
        known: &Known,
    ) -> Vec<Section> {
        let mut found = Vec::new();
        let full = |name: &str| match &section.at[..] {
            "" => name.to_string(),
            at => format!("{at}.{name}"),
        };
        let get = |name: &str| own.iter().find(|e| e.name == full(name)).copied();
        for list in LISTS
            .iter()
            .filter(|l| section.owners.iter().any(|o| o == l.of))
            .filter(|l| known.has_list(l))
        {
            let entry = get(list.list);
            let default = known.get(list.of, list.list).map_or("", |p| &p.default);
            let ids = names(entry.map_or(default, |e| &e.value));
            let by_default = ids == names(default);
            let line = entry.or(own.first().copied()).map_or(1, |e| e.line);
            for id in ids {
                let at = full(&id);
                if !list.kind.is_empty() {
                    let below = format!("{at}.");
                    let none = !own.iter().any(|e| e.name.starts_with(&below));
                    if none && list.kind != "observation_source" {
                        let what = format!("{id} is listed in it, but there are no settings for that; the node does not start");
                        self.found(Outcome::Fails, line, &title(node, &full(list.list)), what);
                    } else if let Some(missing) = incomplete(list.kind, &at, own) {
                        let first = own.iter().find(|e| e.name.starts_with(&below));
                        let line = first.map_or(line, |e| e.line);
                        let what = format!("{missing}; the node does not start");
                        self.found(Outcome::Fails, line, &title(node, &at), what);
                    }
                    found.push(Section {
                        at,
                        owners: vec![list.kind.into()],
                    });
                    continue;
                }
                let plugin = own.iter().find(|e| e.name == format!("{at}.plugin"));
                let usual = known.get(list.of, &format!("{id}.plugin"));
                let usual = usual.filter(|_| by_default).map(|p| p.default.clone());
                let (kind, line) = match (plugin, usual) {
                    (Some(e), _) if e.value == "$()" => (String::new(), line),
                    (Some(e), _) => (plain(&e.value).to_string(), e.line),
                    (None, Some(usual)) => (usual, line),
                    (None, None) => {
                        let elsewhere = entries
                            .iter()
                            .any(|e| e.node == "**" && e.name == format!("{at}.plugin"));
                        if !elsewhere && list.list == "motion_model" {
                            self.motion_model(section, node, entry, own, line);
                        } else if !elsewhere {
                            let what = format!("{at} is listed in it, but {at}.plugin does not say what that is; the node does not start");
                            self.found(Outcome::Fails, line, &title(node, &full(list.list)), what);
                        }
                        (String::new(), line)
                    }
                };
                let setting = title(node, &format!("{at}.plugin"));
                let owners = self.plugin(&kind, line, &setting, known);
                let mut owners: Vec<String> = owners.into_iter().collect();
                let shim = owners.iter().any(|o| o.contains("RotationShim"));
                if shim && known.get(&owners[0], "primary_controller.plugin").is_some() {
                    self.primary_controller(&at, own, node, line, known, &mut found);
                } else if shim {
                    let e = own
                        .iter()
                        .find(|e| e.name == format!("{at}.primary_controller"));
                    let kind = e.map_or("", |e| plain(&e.value));
                    let line = e.map_or(line, |e| e.line);
                    let setting = title(node, &format!("{at}.primary_controller"));
                    if e.is_none() {
                        let what = "it has to be there; the node does not start";
                        self.found(Outcome::Fails, line, &setting, what);
                    }
                    match self.plugin(kind, line, &setting, known) {
                        Some(other) => owners.push(other),
                        // It has names that are not known here.
                        None => owners.clear(),
                    }
                }
                self.critics(&at, &owners, own, node, known);
                found.push(Section { at, owners });
            }
        }
        found
    }

    /// A kind of plugin, if it comes with Nav2.
    fn plugin(&mut self, kind: &str, line: usize, setting: &str, known: &Known) -> Option<String> {
        if kind.is_empty() || kind.contains("$(") {
            return None;
        }
        if known.get("plugin", kind).is_some() {
            return Some(kind.to_string());
        }
        let plugins = || {
            known
                .owners
                .get("plugin")
                .into_iter()
                .flatten()
                .map(|(p, _)| p)
        };
        let bare = |k: &str| k.replace("::", "/").to_lowercase();
        let near = plugins()
            .filter(|p| distance(&bare(p), &bare(kind)) <= 2)
            .min_by_key(|p| distance(&bare(p), &bare(kind)));
        let package = kind.split([':', '/']).next().unwrap_or(kind);
        let ours = plugins().any(|p| p.split([':', '/']).next() == Some(package));
        match near {
            Some(near) => {
                let what =
                    format!("there is no plugin {kind}, it is {near}; the node does not start");
                self.found(Outcome::Fails, line, setting, what);
                self.fix(Some(Fix::Item {
                    from: kind.into(),
                    to: near.clone(),
                }));
                Some(near.clone())
            }
            None if ours => {
                let what = format!("{package} has no plugin {kind}; the node does not start");
                self.found(Outcome::Fails, line, setting, what);
                None
            }
            None => {
                self.unchecked.push(kind.to_string());
                None
            }
        }
    }

    /// The motion model of MPPI, which is a plugin since Lyrical.
    fn motion_model(
        &mut self,
        section: &Section,
        node: &str,
        entry: Option<&Entry>,
        own: &[&Entry],
        line: usize,
    ) {
        let at = &section.at;
        let get = |name: &str| own.iter().find(|e| e.name == format!("{at}.{name}"));
        let model = entry.map_or("diff_drive", |e| plain(&e.value));
        let small = model.to_lowercase().replace('_', "");
        let kind = ["DiffDrive", "Omni", "Ackermann"];
        let kind = kind.into_iter().find(|k| k.to_lowercase() == small);
        let radius = get("AckermannConstraints.min_turning_r");
        let radius = radius.filter(|_| kind == Some("Ackermann"));
        let radius = radius.map_or(String::new(), |r| format!(", min_turning_r: {}", r.value));
        let plugin = kind.unwrap_or("DiffDrive");
        let add = format!("{model}: {{plugin: \"mppi::{plugin}MotionModel\"{radius}}}");
        // Beside its name, or else beside the plugin that it is for.
        let plugin = get("plugin");
        let beside = entry.map(|e| (e.line, "motion_model"));
        let beside = beside.or(plugin.map(|e| (e.line, "plugin")));
        let (line, name) = beside.unwrap_or((line, "motion_model"));
        let what = format!("motion models are plugins in this version, and {at}.{model}.plugin does not say which; the node does not start without {add}");
        self.found(
            Outcome::Fails,
            line,
            &title(node, &format!("{at}.{name}")),
            what,
        );
        self.fix(kind.map(|_| Fix::Add(add)));
    }

    /// The controller within the rotation shim, which has a section of its own since
    /// Lyrical.
    fn primary_controller(
        &mut self,
        at: &str,
        own: &[&Entry],
        node: &str,
        line: usize,
        known: &Known,
        found: &mut Vec<Section>,
    ) {
        let inner = format!("{at}.primary_controller");
        let get = |name: &str| own.iter().find(|e| e.name == name);
        if let Some(e) = get(&inner) {
            let what = format!("it is a section now, with plugin: {} and the settings of that below it; the node does not start", e.value);
            self.found(Outcome::Fails, e.line, &title(node, &inner), what);
        }
        let setting = format!("{inner}.plugin");
        let mut owners = Vec::new();
        if let Some(e) = get(&setting) {
            let kind = plain(&e.value).to_string();
            owners.extend(self.plugin(&kind, e.line, &title(node, &setting), known));
            self.critics(&inner, &owners, own, node, known);
        } else if get(&inner).is_none() {
            let what = "it has to be there; the node does not start";
            self.found(Outcome::Fails, line, &title(node, &setting), what);
        }
        found.push(Section { at: inner, owners });
    }

    /// The critics that a controller lists.
    fn critics(&mut self, at: &str, owners: &[String], own: &[&Entry], node: &str, known: &Known) {
        let Some(owner) = owners.iter().find(|o| [MPPI, DWB].contains(&&o[..])) else {
            return;
        };
        let name = format!("{at}.critics");
        let Some(e) = own.iter().find(|e| e.name == name) else {
            let line = own.iter().find(|e| e.name.starts_with(at));
            let line = line.or(own.first()).map_or(1, |e| e.line);
            let (outcome, what) = match owner == DWB {
                true => (Outcome::Fails, "the node does not start"),
                false => (
                    Outcome::Ignored,
                    "no critic is used, and nothing leads the robot to its goal",
                ),
            };
            let what = format!("there is no such list; without it {what}");
            self.found(outcome, line, &title(node, &name), what);
            return;
        };
        let end = if owner == MPPI { "Critic" } else { "" };
        let all = known.groups(owner, end);
        for critic in names(&e.value) {
            let bare = if owner == DWB {
                short(&critic)
            } else {
                &critic[..]
            };
            let given = |n: &str| own.iter().any(|e| e.name == format!("{at}.{n}"));
            // Those may come from elsewhere.
            if all.contains(&bare)
                || critic.contains("$(")
                || given(&format!("{critic}.class"))
                || given("default_critic_namespaces")
            {
                continue;
            }
            let near = all.iter().min_by_key(|a| distance(a, bare));
            let near = near.filter(|a| distance(a, bare) <= 2);
            let what = format!(
                "there is no critic {critic}{}; the node does not start",
                near.map_or(String::new(), |n| format!(", it is {n}"))
            );
            self.found(Outcome::Fails, e.line, &title(node, &name), what);
            let to = near.map(|near| critic.replacen(bare, near, 1));
            self.fix(to.map(|to| Fix::Item {
                from: critic.clone(),
                to,
            }));
        }
    }

    /// The value of a setting that there is.
    fn value(&mut self, e: &Entry, setting: &str, section: &Section, name: &str, known: &Known) {
        let find = |o: &String| known.get(o, &spelt(o, name));
        let Some(p) = section.owners.iter().find_map(find) else {
            return;
        };
        let kind = Kind::of(&e.value);
        if !fits(kind, &p.kind) {
            let mut better = None;
            let what = if kind == Kind::EmptyList {
                format!(
                    "an empty list has no kind, and it has to be {}",
                    called(&p.kind)
                )
            } else {
                better = match name {
                    "points" => corners(&e.value).filter(|_| p.kind == "string"),
                    _ => rewritten(&e.value, &p.kind),
                };
                format!(
                    "{} is {}, and it has to be {}{}",
                    e.value,
                    called(kind.name()),
                    called(&p.kind),
                    better.as_ref().map_or(String::new(), |b| format!(": {b}"))
                )
            };
            self.found(
                Outcome::Fails,
                e.line,
                setting,
                what + "; the node does not start",
            );
            self.fix(better.map(|to| Fix::Value {
                from: e.value.clone(),
                to,
            }));
            return;
        }
        if name == "points" && section.owners.iter().any(|o| o.ends_with("polygon")) {
            let numbers = plain(&e.value).split(['[', ']', ',', ' ']);
            let numbers = numbers.filter(|n| !n.is_empty()).count();
            if numbers < 8 && !e.value.contains("$(") {
                let what = "a polygon needs four corners or more; the node does not start";
                self.found(Outcome::Fails, e.line, setting, what);
            }
        }
        // Before Jazzy all of them had to be there.
        if name == "plugin_lib_names" && p.default.trim_matches(['[', ']']).is_empty() {
            let all = names(&e.value);
            let own: Vec<_> = all
                .iter()
                .filter(|n| known.get("bt_library", n).is_some())
                .collect();
            if let [first, more @ ..] = &own[..] {
                let and = match more.len() {
                    0 => String::new(),
                    n => format!(" and {n} more in it"),
                };
                let what = format!("Nav2 loads {first}{and} by itself, and does not start if they are listed; only those of others go here");
                self.found(Outcome::Fails, e.line, setting, what);
                self.fix(Some(Fix::Without(own.into_iter().cloned().collect())));
            }
        }
        if name == "plugin_lib_names" {
            for lib in names(&e.value) {
                let has = |k: &Known| k.get("bt_library", &lib).is_some();
                if has(known) {
                    continue;
                }
                let what = match known.others(has) {
                    (Some(old), _) => format!("{} was the last with {lib}", old.distro),
                    (_, Some(new)) => format!("{lib} is new in {}", new.distro),
                    _ => continue,
                };
                self.found(
                    Outcome::Fails,
                    e.line,
                    setting,
                    what + "; the node does not start",
                );
                let own_only = p.default.trim_matches(['[', ']']).is_empty();
                self.fix(own_only.then(|| Fix::Without(vec![lib.clone()])));
            }
        }
        let axes = [
            "max_velocity",
            "min_velocity",
            "max_accel",
            "max_decel",
            "deadband_velocity",
        ];
        let axes = axes.contains(&name) && section.owners.iter().any(|o| o == "velocity_smoother");
        if axes && kind == Kind::List("doubles") && items(plain(&e.value)).len() != 3 {
            let what = "it has to be three numbers, for x, y and turning; the node does not start";
            self.found(Outcome::Fails, e.line, setting, what);
        }
        let of = |(owner, of, _): &&(&str, &str, &[&str])| {
            let same = |o: &String| o.replace('/', "::") == *owner;
            *of == name && section.owners.iter().any(same)
        };
        if let (Some((owner, _, choices)), Kind::Text) = (CHOICES.iter().find(of), kind) {
            let value = plain(&e.value);
            let choices: Vec<&str> = choices
                .iter()
                .copied()
                .filter(|c| allowed(owner, c, known))
                .collect();
            if !choices.contains(&value) {
                let what = format!(
                    "'{value}' is none of {}; the node does not start",
                    choices.join(", ")
                );
                self.found(Outcome::Fails, e.line, setting, what);
                let small = value.to_lowercase();
                let mut near = choices.iter().filter(|c| {
                    let c = c.to_lowercase();
                    distance(&c, &small) <= 2.min(small.len() / 3)
                        || (small.len() > 5 && c.contains(&small))
                });
                let near = near.next().filter(|_| near.next().is_none());
                self.fix(near.map(|to| Fix::Item {
                    from: value.into(),
                    to: to.to_string(),
                }));
            }
        }
    }

    /// What to say about a name that there is not, and the one that was meant
    /// if there is little doubt.
    fn unknown(
        &self,
        section: &Section,
        name: &str,
        all: &[Section],
        known: &Known,
    ) -> (String, Option<String>) {
        let (before, last) = name.rsplit_once('.').map_or(("", name), |(b, l)| (b, l));
        let has = |n: &str| section.owners.iter().any(|o| known.get(o, n).is_some());
        let mut renamed = RENAMED.iter().filter(|r| r.0 == name && has(r.1));
        if let Some((_, new, same)) = renamed.next_back() {
            let what = format!("Nav2 has no such setting any more, it is {new}");
            return match same {
                true => (what, Some(new.to_string())),
                false => (
                    what + ", but look at what it wants, since more than the name has changed",
                    None,
                ),
            };
        }
        // Not misspelt, if another version has it.
        let of = |k: &Known| section.owners.iter().any(|o| k.get_like(o, name).is_some());
        let (older, newer) = known.others(of);
        // Nearly the same one, or one with a word more or less.
        let names = section.owners.iter().filter_map(|o| known.owners.get(o));
        let names = names.flatten().map(|(n, _)| &n[..]);
        let names = names.chain(["use_sim_time"]);
        let sorted = |n: &str| {
            let mut all: Vec<char> = n.chars().collect();
            all.sort_unstable();
            all
        };
        let split = |n: &'_ str| -> (String, String) {
            let (b, l) = n.rsplit_once('.').unwrap_or(("", n));
            (b.to_string(), l.to_string())
        };
        let bare = |n: &str| n.replace(['_', '-'], "").to_lowercase();
        let mut near: Vec<(usize, &str)> = names
            .filter_map(|n| {
                let (b, l) = split(n);
                // Letters in another order are an easy mistake.
                let far = match sorted(&bare(&l)) == sorted(&bare(last)) {
                    true => 0,
                    false => distance(&l, last),
                };
                let close = far <= 2.min(last.len() / 4);
                (b == before && (close || a_word_apart(&l, last)))
                    .then_some((if close { far } else { 3 }, n))
            })
            .collect();
        near.sort_unstable();
        near.retain({
            let least = near.first().map_or(0, |n| n.0);
            move |n| n.0 == least
        });
        if (1..=3).contains(&near.len()) {
            let sure = near.len() == 1 && near[0].0 < 3 && older.or(newer).is_none();
            let near: Vec<&str> = near.into_iter().map(|(_, n)| n).collect();
            let what = format!("Nav2 has no such setting, it is {}", near.join(" or "));
            return (what, sure.then(|| near[0].to_string()));
        }
        // The right one in the wrong place, or of another version.
        let knows = |o: &String| known.get(o, name).is_some();
        let here = all
            .iter()
            .find(|s| s.at != section.at && s.owners.iter().any(knows));
        if let Some(here) = here.filter(|_| name != "plugin") {
            let what = match &here.at[..] {
                "" => "Nav2 has no such setting there; the node itself has, one level up".into(),
                at => format!("Nav2 has no such setting there; {at} has"),
            };
            return (what, None);
        }
        let version = match (older, newer) {
            (Some(old), _) => Some(format!("{} was the last with it", old.distro)),
            (_, Some(new)) => Some(format!("it is new in {}", new.distro)),
            _ => None,
        };
        if let Some(version) = version {
            let what = format!("Nav2 {} has no such setting, {version}", self.version);
            return (what, None);
        }
        let mut elsewhere: Vec<&String> = known
            .owners
            .iter()
            .filter(|(o, _)| known.is_node(o) || o.contains(':'))
            .filter(|(_, names)| names.contains_key(name))
            .map(|(o, _)| o)
            .collect();
        elsewhere.sort();
        let what = match elsewhere[..] {
            [one] | [one, _] => {
                let of = section.owners.first().map_or("", |o| &o[..]);
                format!("this is a setting of {one}, which {of} does not have")
            }
            _ => format!("Nav2 {} has no such setting", self.version),
        };
        (what, None)
    }

    /// What the trees need that Nav2 drives by if the file names no other.
    fn default_trees(&mut self, entries: &[Entry]) {
        let own = |e: &&Entry| is_node(&e.node, "bt_navigator") && !e.replaced;
        if !entries.iter().any(|e| own(&e)) {
            return;
        }
        let get = |name: &str| entries.iter().filter(own).find(|e| e.name == name);
        let theirs = |value: &str| {
            let shipped = ["to_pose", "through_poses"].map(|n| {
                let file = format!("navigate_{n}_w_replanning_and_recovery.xml");
                plain(value).ends_with(&file)
            });
            value.contains("nav2_bt_navigator") && shipped.contains(&true)
        };
        // It has a tree for each, whether they are used or not.
        let mut trees = Vec::new();
        for navigator in ["navigate_to_pose", "navigate_through_poses"] {
            let tree = navigator.replacen("navigate", "default_nav", 1) + "_bt_xml";
            let other = get("navigators").is_some_and(|e| !e.value.contains(navigator));
            let named =
                get(&tree).is_some_and(|e| !plain(&e.value).is_empty() && !theirs(&e.value));
            if !other && !named {
                trees.push(tree);
            }
        }
        if trees.is_empty() {
            return;
        }
        let mut names = names::Names::default();
        names.add("", entries, |_, _| None);
        for (line, setting, what) in names.of_default_trees(&trees.join(" and ")) {
            self.found(Outcome::Fails, line, &setting, what);
        }
    }

    /// Settings that do not go together.
    fn together(&mut self, entries: &[Entry]) {
        let get = |node: &str, name: &str| {
            let mut all = entries.iter().filter(|e| !e.replaced);
            all.find(|e| is_node(&e.node, node) && e.name == name)
        };
        let number = |e: Option<&Entry>| e.and_then(|e| super::number(&e.value));
        let controller = "controller_server";
        let frequency = number(get(controller, "controller_frequency")).unwrap_or(20.0);
        let smoother = get("velocity_smoother", "max_velocity");
        let most = smoother.and_then(|e| {
            let list = items(plain(&e.value)).into_iter();
            let list: Option<Vec<f64>> = list.map(super::number).collect();
            list.and_then(|l| l.first().copied()).map(|v| (v, e))
        });
        for plugin in entries
            .iter()
            .filter(|e| is_node(&e.node, controller) && e.name.ends_with(".plugin") && !e.replaced)
        {
            let id = plugin.name.trim_end_matches(".plugin");
            let of = |name: &str| get(controller, &format!("{id}.{name}"));
            if plain(&plugin.value) == MPPI {
                let dt = of("model_dt");
                let step = number(dt).unwrap_or(0.05);
                if frequency > 0.0 && 1.0 / frequency > step + 1e-6 {
                    let e = dt
                        .or(get(controller, "controller_frequency"))
                        .unwrap_or(plugin);
                    self.found(
                        Outcome::Fails,
                        e.line,
                        &title(controller, &e.name),
                        format!(
                            "MPPI steps {} s ahead at a time, less than the {} s between two commands; the node does not start",
                            show(step),
                            show(1.0 / frequency)
                        ),
                    );
                }
            }
            let speed = ["vx_max", "max_vel_x", "desired_linear_vel"];
            let speed = speed.iter().find_map(|n| of(n));
            if let (Some((most, cap)), Some(e)) = (most, speed) {
                if let Some(v) = number(Some(e)).filter(|v| *v > most + 1e-9) {
                    self.found(
                        Outcome::Unused,
                        cap.line,
                        &title("velocity_smoother", &cap.name),
                        format!(
                            "it lets no more than {} m/s through, and {} in line {} is {}",
                            show(most),
                            e.name,
                            e.line,
                            show(v)
                        ),
                    );
                }
            }
        }
        for e in entries.iter().filter(|e| !e.replaced) {
            let Some(at) = e.name.strip_suffix("obstacle_max_range") else {
                continue;
            };
            let clear = get(&e.node, &format!("{at}raytrace_max_range"));
            let (Some(mark), Some(clear)) = (number(Some(e)), clear) else {
                continue;
            };
            if number(Some(clear)).is_some_and(|c| c < mark) {
                self.found(
                    Outcome::Unused,
                    clear.line,
                    &title(&e.node, &clear.name),
                    format!(
                        "obstacles are marked up to {} m and cleared only up to {} m, so that some stay when they are gone",
                        show(mark),
                        plain(&clear.value)
                    ),
                );
            }
        }
    }
}

/// Node and parameter, as people name them.
fn title(node: &str, name: &str) -> String {
    let short = node.rsplit('/').next().unwrap_or(node);
    let short = if short == "**" { "/**" } else { short };
    format!("{short} {name}")
}

/// Whether one has all words of the other and at most two more, such as
/// `simulation_step` and `simulation_time_step`.
fn a_word_apart(a: &str, b: &str) -> bool {
    let words = |n: &str| -> Vec<String> { n.split('_').map(String::from).collect() };
    let (a, b) = (words(a), words(b));
    let (few, many) = if a.len() < b.len() { (a, b) } else { (b, a) };
    few.len() >= 2 && many.len() - few.len() <= 2 && few.iter().all(|w| many.contains(w))
}

/// The items of a list, or the words of a text.
/// The one of these that is meant, if it is only one.
fn spelt_near<'a>(name: &str, all: impl Iterator<Item = &'a str>) -> Option<&'a str> {
    trees::near_few(name, all)
}

fn names(value: &str) -> Vec<String> {
    let all = items(plain(value)).into_iter();
    let all = all.flat_map(|v| plain(v).split_whitespace());
    all.map(String::from).collect()
}

fn fits(kind: Kind, wanted: &str) -> bool {
    kind == Kind::Any || ["", "any", kind.name()].contains(&wanted)
}

/// What such a section has to have and does not.
fn incomplete(kind: &str, at: &str, own: &[&Entry]) -> Option<String> {
    let get = |n: &str| own.iter().find(|e| e.name == format!("{at}.{n}"));
    if !["polygon", "dock"].contains(&kind) {
        return None;
    }
    let Some(of) = get("type") else {
        return Some("it has no type".into());
    };
    if kind == "dock" {
        let pose = get("pose").is_some();
        return (!pose).then(|| "it has no pose".into());
    }
    if get("polygon_sub_topic").is_some() {
        return None;
    }
    let approach = get("action_type").is_some_and(|a| plain(&a.value) == "approach");
    let (wanted, there) = match plain(&of.value) {
        "circle" => ("radius", get("radius").is_some()),
        // There is a topic for the shape of the robot by itself.
        "polygon" if approach => return None,
        "polygon" => ("points", get("points").is_some()),
        "velocity_polygon" => ("velocity_polygons", get("velocity_polygons").is_some()),
        _ => return None,
    };
    (!there).then(|| format!("it has neither {wanted} nor a polygon_sub_topic"))
}

/// The innermost section that a setting is in.
fn home<'a>(sections: &'a [Section], name: &str) -> Option<&'a Section> {
    let all = sections.iter().filter(|s| s.within(name).is_some());
    all.max_by_key(|s| s.at.len())
}

/// A critic of DWB without the end that it may have.
fn short(critic: &str) -> &str {
    critic.strip_suffix("Critic").unwrap_or(critic)
}

/// How a name is spelt in the table.
fn spelt(owner: &str, name: &str) -> String {
    match name.split_once('.') {
        Some((critic, rest)) if owner == DWB => format!("{}.{rest}", short(critic)),
        _ => name.to_string(),
    }
}

/// Which other setting keeps one from being read.
fn without(section: &Section, name: &str, own: &[&Entry], known: &Known) -> Option<String> {
    let get = |n: &str| {
        let full = match &section.at[..] {
            "" => n.to_string(),
            at => format!("{at}.{n}"),
        };
        own.iter().find(|e| e.name == full).map(|e| e.value.clone())
    };
    for owner in &section.owners {
        known.get(owner, &spelt(owner, name))?;
        let of =
            |(o, begin, ..): &&(&str, &str, &str, &str)| *o == owner && name.starts_with(begin);
        if let Some((_, _, other, needed)) = ONLY_WITH.iter().find(of) {
            let default = known.get(owner, other).map(|p| p.default.clone());
            let now = get(other).or(default).unwrap_or_default();
            let now = match plain(&now) {
                "" if owner == "collision_source" => "scan",
                now => now,
            };
            if now != *needed && !now.contains("$(") {
                return Some(match now {
                    "" => format!("it is only read with {other}: {needed}"),
                    now => format!("it is only read with {other}: {needed}, which is {now}"),
                });
            }
        }
        if [MPPI, DWB].contains(&&owner[..]) {
            let critic = name.split_once('.').map(|(group, _)| group);
            let is_one = |c: &&str| owner == DWB || c.ends_with("Critic");
            if let Some(critic) = critic.filter(is_one) {
                let list = get("critics").unwrap_or_default();
                if !list.contains("$(") && !names(&list).iter().any(|c| c == critic) {
                    return Some(CRITIC.into());
                }
            }
        }
    }
    None
}

/// What to say about settings under a name that nothing asks for.
fn unlisted(
    at: &str,
    count: usize,
    sections: &[Section],
    own: &[&Entry],
    known: &Known,
) -> (Outcome, String) {
    let none = match count {
        1 => "its setting is not read".to_string(),
        n => format!("none of its {n} settings are read"),
    };
    if home(sections, at).is_some_and(|s| {
        s.within(at).is_some_and(|name| {
            without(s, &format!("{name}.enabled"), own, known).as_deref() == Some(CRITIC)
                || without(s, &format!("{name}.scale"), own, known).as_deref() == Some(CRITIC)
        })
    }) {
        return (Outcome::Unused, format!("{CRITIC}; {none}"));
    }
    // One that is listed and has no settings.
    let near = sections.iter().find(|s| {
        let below = format!("{}.", s.at);
        !s.at.is_empty()
            && distance(&s.at, at) <= 2
            && !own.iter().any(|e| e.name.starts_with(&below))
    });
    if let Some(near) = near {
        return (
            Outcome::Ignored,
            format!("the one that is listed is {}; {none}", near.at),
        );
    }
    let get = |k: &str| own.iter().find(|e| e.name == format!("{at}.{k}"));
    let parent = home(sections, at);
    let lists: Vec<&str> = LISTS
        .iter()
        .filter(|l| known.has_list(l))
        .filter(|l| known.has_list(l))
        .filter(|l| parent.is_some_and(|p| p.owners.iter().any(|o| o == l.of)))
        .filter(|l| l.kind.is_empty() == get("plugin").is_some())
        .map(|l| l.list)
        .collect();
    let listed = match (get("plugin").or(get("type")), &lists[..]) {
        (Some(_), [one]) => format!("it is not in {one}"),
        (Some(_), [first @ .., last]) => format!("it is not in {} or {last}", first.join(", ")),
        // It may be a whole group in the wrong place.
        _ => {
            let elsewhere = known.is_node(at) || COSTMAPS.contains(&at);
            match elsewhere {
                true => "it is a node, and has to begin at the left".to_string(),
                false => {
                    let short = at.rsplit('.').next().unwrap_or(at);
                    let below = format!("{short}.");
                    let has = |k: &Known| {
                        let owners = parent.into_iter().flat_map(|p| &p.owners);
                        let mut names = owners.filter_map(|o| k.owners.get(o)).flatten();
                        names.any(|(n, _)| n.starts_with(&below))
                    };
                    let version = match known.others(has) {
                        (Some(old), _) => format!(", {} was the last with it", old.distro),
                        (_, Some(new)) => format!(", it is new in {}", new.distro),
                        _ => String::new(),
                    };
                    format!(
                        "Nav2 {} has nothing of this name there{version}",
                        known.version
                    )
                }
            }
        }
    };
    let outcome = match get("plugin").or(get("type")) {
        Some(_) => Outcome::Unused,
        None => Outcome::Ignored,
    };
    (outcome, format!("{listed}; {none}"))
}

impl fmt::Display for Check {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let tree = "Nav2 does not take the tree, or a drive ends there:";
        let other = "Worth a look:";
        for (outcome, about) in [
            (Outcome::Fails, "Nav2 does not start with these:"),
            (
                Outcome::Ignored,
                "Nav2 takes no notice of these, and does not say so:",
            ),
            (
                Outcome::Unused,
                "Without effect, or less than it looks, because of other settings:",
            ),
        ] {
            if self.count(outcome) == 0 {
                continue;
            }
            let about = match outcome {
                Outcome::Fails if self.tree => tree,
                Outcome::Unused if self.tree => other,
                _ => about,
            };
            writeln!(f, "{about}")?;
            for x in self.findings.iter().filter(|x| x.outcome == outcome) {
                writeln!(f, "  line {}, {}: {}", x.line, x.setting, x.what)?;
            }
        }
        if !self.advice.is_empty() {
            writeln!(f, "Nav2 takes these, and they make trouble on the way:")?;
            for a in &self.advice {
                writeln!(f, "  {a}")?;
            }
        }
        if !self.unchecked.is_empty() {
            writeln!(
                f,
                "Not of Nav2, so not checked: {}",
                self.unchecked.join(", ")
            )?;
        }
        write!(
            f,
            "{} {}, compared with those of Nav2 {}. Stop it: {}, ignored: {}, {}: {}",
            self.settings,
            if self.tree {
                "nodes and ports"
            } else {
                "settings"
            },
            self.version,
            self.count(Outcome::Fails),
            self.count(Outcome::Ignored),
            if self.tree {
                "worth a look"
            } else {
                "less effect than it looks"
            },
            self.count(Outcome::Unused)
        )?;
        match self.advice.len() {
            0 => Ok(()),
            n => write!(f, ", trouble on the way: {n}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Right for Nav2, with all kinds of values.
    const GOOD: &str = r#"
/**:
  ros__parameters:
    use_sim_time: True
controller_server:
  ros__parameters:
    controller_frequency: 20.0
    progress_checker_plugins: ["progress_checker"]
    goal_checker_plugins: ["goal_checker"] # one is enough
    controller_plugins: [FollowPath]
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 5e-1
    goal_checker:
      plugin: "nav2_controller::SimpleGoalChecker"
      stateful: yes
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      model_dt: 0.05
      time_steps: 56
      vx_max: 0.5
      motion_model: DiffDrive
      critics:
        [
          "ConstraintCritic", "GoalCritic",
        ]
      GoalCritic: {enabled: true, cost_weight: 5.0}
local_costmap:
  local_costmap:
    ros__parameters:
      width: 3
      footprint: "[[0.2, 0.2], [0.2, -0.2],
        [-0.2, -0.2], [-0.2, 0.2]]"
      plugins:
        - obstacle_layer
      obstacle_layer:
        plugin: nav2_costmap_2d::ObstacleLayer
        observation_sources: scan
        scan:
          topic: /scan
          obstacle_max_range: 2.5
          raytrace_max_range: 3.0
velocity_smoother:
  ros__parameters:
    max_velocity: [0.5, 0.0, 2.0]
"#;

    fn check(yaml: &str) -> Check {
        Check::parse(yaml, &Known::default()).unwrap()
    }

    /// The findings after a change to the good file.
    fn after(old: &str, new: &str) -> Vec<Finding> {
        assert_eq!(GOOD.matches(old).count(), 1, "{old}");
        check(&GOOD.replace(old, new)).findings
    }

    /// The only one, and that it is at the change.
    fn only(old: &str, new: &str, outcome: Outcome, what: &str) {
        let found = after(old, new);
        assert_eq!(found.len(), 1, "{new}: {found:?}");
        assert_eq!(found[0].outcome, outcome, "{found:?}");
        assert!(found[0].what.contains(what), "{found:?}");
    }

    #[test]
    fn nothing_is_wrong_with_a_good_file() {
        let check = check(GOOD);
        assert_eq!(check.findings, []);
        assert_eq!(check.unchecked, Vec::<String>::new());
        assert!(check.version.starts_with("1.3."), "{}", check.version);
    }

    // What Nav2 does with each of these was seen with 1.3.14 of ROS 2 Jazzy, by
    // scripts/parity/nav2_check.py.
    #[test]
    fn what_stops_nav2_is_found() {
        use Outcome::Fails;
        only(
            "vx_max: 0.5",
            "vx_max: -1",
            Fails,
            "-1 is a whole number, and it has to be a number with a point: -1.0; the node",
        );
        only("width: 3", "width: 3.0", Fails, "a whole number: 3;");
        only(
            "time_steps: 56",
            "time_steps: \"56\"",
            Fails,
            "\"56\" is a text",
        );
        only("stateful: yes", "stateful: 1", Fails, "true or false: true");
        only("stateful: yes", "stateful:", Fails, "no node starts");
        only(
            "[0.5, 0.0, 2.0]",
            "[0.5, 0, 2.0]",
            Fails,
            "write [0.5, 0.0, 2.0]; no node starts",
        );
        only("[0.5, 0.0, 2.0]", "[1, 0, 2]", Fails, ": [1.0, 0.0, 2.0]");
        only("[0.5, 0.0, 2.0]", "[]", Fails, "an empty list");
        only("[0.5, 0.0, 2.0]", "[0.5, 2.0]", Fails, "three numbers");
        only(
            "observation_sources: scan",
            "observation_sources: [scan]",
            Fails,
            ": \"scan\"",
        );
        only(
            "nav2_controller::SimpleGoalChecker",
            "nav2_controller/SimpleGoalChecker",
            Fails,
            "it is nav2_controller::SimpleGoalChecker",
        );
        only(
            "nav2_controller::SimpleGoalChecker",
            "nav2_controller::ExactGoalChecker",
            Fails,
            "nav2_controller has no plugin",
        );
        only(
            "motion_model: DiffDrive",
            "motion_model: Diff",
            Fails,
            "DiffDrive, Omni, Ackermann",
        );
        only(
            "\"ConstraintCritic\"",
            "\"ConstrainCritic\"",
            Fails,
            "it is ConstraintCritic",
        );
        only(
            "model_dt: 0.05",
            "model_dt: 0.02",
            Fails,
            "less than the 0.05 s",
        );
        only("    width: 3", "\twidth: 3", Fails, "there is a tab");
        only(
            "goal_checker_plugins: [\"goal_checker\"]",
            "goal_checker_plugins: [goal_checker, other]",
            Fails,
            "other.plugin does not say",
        );
        only(
            "controller_frequency: 20.0",
            "controller_frequency: *f",
            Fails,
            "references",
        );
        let found = check("bt_navigator:\n  ros__parameters:\n    plugin_lib_names: [mine, nav2_wait_action_bt_node, nav2_spin_action_bt_node]");
        assert!(
            found.findings[0]
                .what
                .contains("nav2_wait_action_bt_node and 1 more"),
            "{found}"
        );
        let found = check("velocity_smoother:\n  ros_parameters:\n    max_accel: 1");
        assert!(
            found.findings[0].what.contains("not ros_parameters"),
            "{found}"
        );
    }

    #[test]
    fn what_nav2_ignores_is_found() {
        use Outcome::Ignored;
        only("vx_max: 0.5", "vx_maxx: 0.5", Ignored, "it is vx_max");
        only("vx_max: 0.5", "vxmax: 0.5", Ignored, "it is vx_max");
        only("vx_max: 0.5", "stateful: true", Ignored, "goal_checker has");
        only(
            "vx_max: 0.5",
            "smooth_corners: true",
            Ignored,
            "a setting of route_server",
        );
        only(
            "    controller_frequency: 20.0",
            "    vx_max: 0.5",
            Ignored,
            "FollowPath has",
        );
        only(
            "progress_checker_plugins",
            "progress_checker_plugin",
            Ignored,
            "it is progress_checker_plugins",
        );
        only(
            "use_sim_time: True",
            "use_sim_tim: True",
            Ignored,
            "no node of Nav2",
        );
        only(
            "velocity_smoother:",
            "velocity_smother:",
            Ignored,
            "it is called velocity_smoother; none of its 1",
        );
        only(
            "width: 3",
            "width: 3\n      width: 4",
            Ignored,
            "again in line 32",
        );
        let once = GOOD.replace("local_costmap:\n  local_costmap:", "local_costmap:");
        let found = check(&once).findings;
        assert!(
            found.iter().any(|f| f.what.contains("there twice")),
            "{found:?}"
        );
        let found = check("docking_server:\n  ros__parameters:\n    dock_plugins: []\n    controller:\n      simulation_step: 0.1");
        let found = found.findings.iter().filter(|f| f.outcome == Ignored);
        let what: Vec<_> = found.map(|f| f.what.clone()).collect();
        assert_eq!(
            what,
            ["Nav2 has no such setting, it is controller.simulation_time_step"]
        );
    }

    #[test]
    fn sections_have_to_be_whole() {
        let polygon = |more: &str| {
            let yaml = format!("collision_monitor:\n  ros__parameters:\n    observation_sources: [scan]\n    scan: {{topic: /scan}}\n    polygons: [Near]\n    Near: {{{more}}}");
            let found = check(&yaml).findings;
            found.into_iter().map(|f| f.what).collect::<Vec<_>>()
        };
        assert_eq!(
            polygon("type: circle, radius: 0.5, action_type: stop"),
            Vec::<String>::new()
        );
        assert_eq!(
            polygon("type: polygon, action_type: approach"),
            Vec::<String>::new()
        );
        assert!(polygon("type: polygon, action_type: stop")[0].contains("neither points"));
        assert!(polygon("radius: 0.5, action_type: stop")[0].contains("no type"));
        let name = GOOD.replace("critics:", "critic:");
        let found = check(&name).findings;
        assert!(
            found.iter().any(|f| f.what.contains("no critic is used")),
            "{found:?}"
        );
        assert!(
            found.iter().any(|f| f.what.contains("it is critics")),
            "{found:?}"
        );
        let dock = "docking_server:\n  ros__parameters:\n    dock_plugins: [d]\n    d: {plugin: 'opennav_docking::SimpleChargingDock'}\n    docks: [home]\n    home: {type: d}";
        assert_eq!(
            check(dock).findings[0].what,
            "it has no pose; the node does not start"
        );
    }

    #[test]
    fn what_another_setting_makes_useless_is_found() {
        use Outcome::Unused;
        only(
            "\"ConstraintCritic\", \"GoalCritic\"",
            "\"ConstraintCritic\"",
            Unused,
            "not in the list of critics; none of its 2",
        );
        only(
            "vx_max: 0.5",
            "AckermannConstraints.min_turning_r: 0.2",
            Unused,
            "motion_model: Ackermann, which is DiffDrive",
        );
        only(
            "[0.5, 0.0, 2.0]",
            "[0.3, 0.0, 2.0]",
            Unused,
            "no more than 0.3 m/s through",
        );
        only(
            "raytrace_max_range: 3.0",
            "raytrace_max_range: 2.0",
            Unused,
            "cleared only up to 2.0 m",
        );
        only(
            "    progress_checker:",
            "    other:\n      plugin: nav2_controller::PoseProgressChecker\n    progress_checker:",
            Unused,
            "it is not in controller_plugins, goal_checker_plugins or progress_checker_plugins",
        );
    }

    #[test]
    fn what_is_not_of_nav2_is_left_alone() {
        let yaml = GOOD.replace("nav2_mppi_controller::MPPIController", "mine::Controller")
            + "ekf_node:\n  ros__parameters:\n    odom0: 1\n";
        let check = check(&yaml);
        assert_eq!(check.findings, []);
        assert_eq!(check.unchecked, ["mine::Controller", "ekf_node"]);
        // Nor is what is only known when it is launched.
        assert_eq!(after("vx_max: 0.5", "vx_max: $(var speed)"), []);
        assert!(Check::parse("a: 1.0", &Known::default()).is_ok());
        assert!(Check::parse("# nothing", &Known::default()).is_err());
    }

    #[test]
    fn another_version_can_be_given() {
        let table = "# Parameters of Nav2 9.9, made up\ncontroller_server\tspeed\tdouble\t1.0\n";
        let known = Known::parse(table).unwrap();
        let yaml = "controller_server:\n  ros__parameters:\n    speed: 2.0\n    controller_frequency: 20.0";
        let check = Check::parse(yaml, &known).unwrap();
        assert_eq!(check.findings.len(), 1);
        assert_eq!(check.findings[0].what, "Nav2 9.9 has no such setting");
        assert!(check
            .to_string()
            .contains("line 4, controller_server controller_frequency"));
        assert!(Known::parse("nothing").is_err());
    }

    fn found_in(distro: &str, yaml: &str) -> Vec<(Outcome, String)> {
        let check = Check::parse(yaml, &Known::of(distro).unwrap()).unwrap();
        let of = check.findings.into_iter();
        of.map(|f| (f.outcome, f.setting + ": " + &f.what))
            .collect()
    }

    #[test]
    fn every_version_has_its_table() {
        let all: Vec<&str> = Known::distros().collect();
        assert_eq!(all, ["humble", "jazzy", "kilted", "lyrical"]);
        for distro in all {
            let known = Known::of(distro).unwrap();
            assert_eq!(known.distro(), distro);
            assert!(known.version().starts_with("1."));
            assert!(known
                .get(
                    "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
                    "lookahead_dist"
                )
                .is_some());
        }
        assert_eq!(Known::default().distro(), "jazzy");
        assert!(Known::of("noetic").is_none());
    }

    #[test]
    fn each_version_takes_something_else() {
        let polygon = |points: &str| {
            format!("collision_monitor:\n  ros__parameters:\n    observation_sources: [s]\n    s: {{type: scan, topic: /scan}}\n    polygons: [A]\n    A:\n      type: polygon\n      action_type: stop\n      points: {points}\n")
        };
        let list = polygon("[0.3, 0.3, 0.3, -0.3, -0.3, -0.3, -0.3, 0.3]");
        assert_eq!(found_in("humble", &list), []);
        let text = polygon("\"[[0.3, 0.3], [0.3, -0.3], [-0.3, -0.3], [-0.3, 0.3]]\"");
        assert_eq!(found_in("jazzy", &text), []);
        assert_eq!(found_in("jazzy", &list).len(), 1);
        let fixed = Check::correct(&list, &Known::default()).unwrap();
        assert_eq!(fixed.text, text);
        // A triangle is no polygon for Nav2.
        let few = polygon("\"[[0.3, 0.3], [0.3, -0.3], [-0.3, -0.3]]\"");
        assert!(found_in("lyrical", &few)[0].1.contains("four corners"));

        let source = |kind: &str| text.replace("type: scan", &format!("type: {kind}"));
        assert_eq!(
            found_in(
                "humble",
                &source("polygon").replace(
                    &text[text.find("\"[").unwrap()..],
                    "[0.3, 0.3, 0.3, -0.3, -0.3, -0.3, -0.3, 0.3]\n"
                )
            )
            .len(),
            1
        );
        assert_eq!(found_in("kilted", &source("costmap")).len(), 1);
        assert_eq!(found_in("lyrical", &source("costmap")), []);

        let shim = |primary: &str| {
            format!("controller_server:\n  ros__parameters:\n    controller_plugins: [F]\n    F:\n      plugin: \"nav2_rotation_shim_controller::RotationShimController\"\n      primary_controller{primary}\n")
        };
        let rpp = "\"nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController\"";
        let (old, new) = (
            shim(&format!(": {rpp}")),
            shim(&format!(": {{plugin: {rpp}, lookahead_dist: 0.5}}")),
        );
        for distro in ["humble", "jazzy", "kilted"] {
            assert_eq!(found_in(distro, &old), []);
            assert!(found_in(distro, &new).iter().any(|f| f.0 == Outcome::Fails));
        }
        assert!(found_in("lyrical", &old)
            .iter()
            .any(|f| f.0 == Outcome::Fails));
        assert_eq!(found_in("lyrical", &new), []);
    }

    #[test]
    fn says_which_version_has_a_setting() {
        let yaml = "velocity_smoother:\n  ros__parameters:\n    stamp_smoothed_velocity_with_smoothing_time: true\n";
        assert_eq!(found_in("jazzy", yaml), []);
        let gone = found_in("kilted", yaml);
        assert!(gone[0].1.contains("jazzy was the last with it"), "{gone:?}");
        let gone = found_in("humble", yaml);
        assert!(gone[0].1.contains("it is new in"), "{gone:?}");
        // Read from the filters of a costmap, though only once they run.
        let filter = "local_costmap:\n  local_costmap:\n    ros__parameters:\n      robot_radius: 0.2\n      filters: [f]\n      f: {plugin: \"nav2_costmap_2d::SpeedFilter\", filter_info_topic: a, speed_limit_topic: b}\n";
        assert_eq!(found_in("jazzy", filter), []);
    }

    #[test]
    fn the_default_trees_need_what_they_ask_for() {
        let of = |navigator: &str, planners: &str, behaviors: &str| {
            let yaml = format!("bt_navigator:\n  ros__parameters:\n    global_frame: map\n{navigator}planner_server:\n  ros__parameters:\n    planner_plugins: [{planners}]\nbehavior_server:\n  ros__parameters:\n    behavior_plugins: [{behaviors}]\n");
            let check = Check::parse(&yaml, &Known::default()).unwrap();
            let all = check
                .findings
                .into_iter()
                .filter(|f| f.what.contains("default tree"));
            all.map(|f| format!("{:?} {}: {}", f.outcome, f.setting, f.what))
                .collect::<Vec<_>>()
        };
        let all = "spin, backup, wait";
        assert!(of("", "GridBased, Smac", all).is_empty());
        let said = of("", "Smac", all);
        assert!(
            said.len() == 1 && said[0].contains("asks for the planner GridBased"),
            "{said:?}"
        );
        let said = of("", "GridBased", "spin, wait");
        assert!(
            said.len() == 1 && said[0].contains("needs backup as well"),
            "{said:?}"
        );
        // One tree of your own is not enough, as bt_navigator loads both.
        let one = "    default_nav_to_pose_bt_xml: /my.xml\n";
        let said = of(one, "GridBased", "spin, wait");
        assert!(
            said.len() == 1 && said[0].contains("unless default_nav_through_poses_bt_xml of"),
            "{said:?}"
        );
        let both = format!("{one}    default_nav_through_poses_bt_xml: /my.xml\n");
        assert!(of(&both, "Smac", "spin").is_empty());
        let alone = format!("{one}    navigators: [navigate_to_pose]\n");
        assert!(of(&alone, "Smac", "spin").is_empty());
        let shipped = "    default_nav_to_pose_bt_xml: $(find-pkg-share nav2_bt_navigator)/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml\n";
        assert_eq!(of(shipped, "Smac", all).len(), 1);
    }
}
