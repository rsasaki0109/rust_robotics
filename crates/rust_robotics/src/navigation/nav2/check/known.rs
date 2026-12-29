//! The parameters that versions of Nav2 have.

use std::collections::{BTreeMap, HashMap};
use std::sync::OnceLock;

use super::super::invalid;
use super::names::Names;
use super::Check;
use crate::core::RoboticsResult;

/// The parameters that a version of Nav2 has. The default is that of ROS 2 Jazzy.
///
/// `scripts/parity/nav2_parameters.py` of this repository asked Nav2 for them;
/// it does the same for another version where that is installed.
#[derive(Debug, Clone)]
pub struct Known {
    /// Of ROS 2, such as `jazzy`.
    pub(super) distro: String,
    pub(super) version: String,
    /// By node, kind of plugin, or kind of section.
    pub(super) owners: HashMap<String, BTreeMap<String, Parameter>>,
    /// Of the parameter files that go with a tree.
    pub(super) names: Names,
}

#[derive(Debug, Clone)]
pub(super) struct Parameter {
    /// As in the table: `double`, `strings` and so on.
    pub(super) kind: String,
    pub(super) default: String,
}

/// From the oldest on.
const TABLES: [&str; 4] = [
    include_str!("../parameters/humble.tsv"),
    include_str!("../parameters/jazzy.tsv"),
    include_str!("../parameters/kilted.tsv"),
    include_str!("../parameters/lyrical.tsv"),
];

/// All that come with this crate.
pub(super) fn all() -> &'static [Known] {
    static ALL: OnceLock<Vec<Known>> = OnceLock::new();
    ALL.get_or_init(|| {
        let read = |t: &&str| Known::parse(t).expect("the table comes with the crate");
        TABLES.iter().map(read).collect()
    })
}

impl Default for Known {
    fn default() -> Self {
        all()[1].clone()
    }
}

impl Known {
    /// Those that come with this crate, from the oldest on: `humble`, `jazzy`,
    /// `kilted` and `lyrical`.
    pub fn distros() -> impl Iterator<Item = &'static str> {
        all().iter().map(|k| &k.distro[..])
    }

    /// Nav2 of a version of ROS 2, if it is one of [`distros`](Self::distros).
    pub fn of(distro: &str) -> Option<Self> {
        all().iter().find(|k| k.distro == distro).cloned()
    }

    /// With a parameter file that trees are used with: they can only ask for the
    /// planners, controllers and so on that it lists. With several files, one of them has
    /// to. A file that is no parameter file says nothing.
    ///
    /// ```
    /// use rust_robotics::navigation::nav2::check::{Check, Known};
    ///
    /// let yaml = "planner_server:\n  ros__parameters:\n    planner_plugins: [GridBased]\n";
    /// let known = Known::default().with_parameters("nav2_params.yaml", yaml);
    /// let tree = r#"<root BTCPP_format="4"><BehaviorTree ID="MainTree">
    ///     <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBase"/>
    /// </BehaviorTree></root>"#;
    /// let check = Check::parse(tree, &known).unwrap();
    /// assert!(check.findings[0].what.contains("no planner GridBase, only GridBased"));
    /// ```
    pub fn with_parameters(mut self, file: &str, yaml: &str) -> Self {
        let entries = Check::new(&self).entries(yaml);
        let mut names = std::mem::take(&mut self.names);
        names.add(file, &entries, |node, name| {
            self.get(node, name).map(|p| &p.default[..])
        });
        self.names = names;
        self
    }

    /// The version of Nav2, such as `1.3.14`.
    pub fn version(&self) -> &str {
        &self.version
    }

    /// The version of ROS 2 that it is for, such as `jazzy`.
    pub fn distro(&self) -> &str {
        &self.distro
    }

    /// From what `nav2_parameters.py` prints.
    pub fn parse(table: &str) -> RoboticsResult<Self> {
        let mut known = Self {
            distro: String::new(),
            version: String::new(),
            owners: HashMap::new(),
            names: Names::default(),
        };
        for line in table.lines() {
            if let Some(about) = line.strip_prefix('#') {
                let after = |what: &str| {
                    let word = about.split(what).nth(1)?.split([',', ' ']).next()?;
                    Some(word.to_string())
                };
                known.version = after("Nav2 ").unwrap_or_default();
                known.distro = after("ROS 2 ").unwrap_or_default();
                continue;
            }
            let mut columns = line.split('\t');
            let (Some(owner), Some(name)) = (columns.next(), columns.next()) else {
                continue;
            };
            let mut next = || columns.next().unwrap_or("").to_string();
            let parameter = Parameter {
                kind: next(),
                default: next(),
            };
            let of = known.owners.entry(owner.to_string()).or_default();
            of.insert(name.to_string(), parameter);
        }
        if !known.owners.contains_key("controller_server") {
            return Err(invalid("this is no table of the parameters of Nav2"));
        }
        Ok(known)
    }

    pub(super) fn get(&self, owner: &str, name: &str) -> Option<&Parameter> {
        self.owners.get(owner)?.get(name)
    }

    /// The same with the way that another version writes the names of plugins.
    pub(super) fn get_like(&self, owner: &str, name: &str) -> Option<&Parameter> {
        let with = |from, to| self.get(&owner.replace(from, to), name);
        self.get(owner, name)
            .or_else(|| with("/", "::"))
            .or_else(|| with("::", "/"))
    }

    /// Where it is among those that come with this crate, by age.
    fn age(&self) -> Option<usize> {
        all().iter().position(|k| k.distro == self.distro)
    }

    /// Whether it is this one or a later one. True for tables without a name.
    pub(super) fn since(&self, distro: &str) -> bool {
        let from = all().iter().position(|k| k.distro == distro);
        self.age().map_or(true, |own| Some(own) >= from)
    }

    /// The nearest older and newer ones that have something.
    pub(super) fn others(
        &self,
        has: impl Fn(&Self) -> bool,
    ) -> (Option<&'static Self>, Option<&'static Self>) {
        let Some(own) = self.age() else {
            return (None, None);
        };
        let (older, newer) = all().split_at(own);
        let older = older.iter().rev().find(|k| has(k));
        (older, newer.iter().skip(1).find(|k| has(k)))
    }

    /// A node, and not a section or a list of names.
    pub(super) fn is_node(&self, owner: &str) -> bool {
        let other = ["bt_library", "plugin", "costmap", "polygon", "dock"];
        let other = other.contains(&owner) || owner.ends_with("_polygon");
        let other = other || owner.ends_with("_source") || owner.contains([':', '/']);
        !other && self.owners.contains_key(owner)
    }

    /// Names that begin like this, without the part after the next dot.
    pub(super) fn groups(&self, owner: &str, end: &str) -> Vec<&str> {
        let names = self.owners.get(owner).into_iter().flatten();
        let mut found: Vec<&str> = names
            .filter_map(|(n, _)| n.split_once('.').map(|(group, _)| group))
            .filter(|group| group.ends_with(end))
            .collect();
        found.dedup();
        found
    }
}
