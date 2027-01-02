//! What is wrong with a behavior tree of Nav2.
//!
//! Which nodes there are, their ports, and what they cannot do without was asked of
//! Nav2 itself, by `scripts/parity/nav2_trees.py` of this repository.

mod xml;

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;
use std::sync::OnceLock;

use super::super::{distance, invalid};
use super::fix::{Change, Corrected, Fix};
use super::names::Names;
use super::upgrade::{Moved, Upgrade};
use super::{a_word_apart, Check, Finding, Known, Outcome};
use crate::core::RoboticsResult;
use xml::{written, Attribute, Element, Word};

/// By version of ROS 2, from the oldest on.
const TABLES: [(&str, &str); 4] = [
    ("humble", include_str!("../trees/humble.tsv")),
    ("jazzy", include_str!("../trees/jazzy.tsv")),
    ("kilted", include_str!("../trees/kilted.tsv")),
    ("lyrical", include_str!("../trees/lyrical.tsv")),
];

/// The nodes of a version.
type Nodes = BTreeMap<&'static str, Node>;

#[derive(Debug, Default)]
struct Node {
    /// `Action`, `Condition`, `Control`, `Decorator` or `SubTree`.
    kind: &'static str,
    /// Where it is from, if Nav2 does not load that by itself.
    extra: Option<&'static str>,
    /// Without these ports the tree is refused.
    load: Vec<&'static str>,
    /// Without these ports a drive ends where the node is reached.
    run: Vec<&'static str>,
    /// What it takes from the navigator, which a subtree does not have by itself.
    keys: Vec<&'static str>,
    ports: BTreeMap<&'static str, Port>,
}

#[derive(Debug)]
struct Port {
    /// `in`, `out` or `both`.
    direction: &'static str,
    kind: &'static str,
    default: &'static str,
}

fn tables() -> &'static [(&'static str, Nodes)] {
    static ALL: OnceLock<Vec<(&str, Nodes)>> = OnceLock::new();
    ALL.get_or_init(|| {
        let read = TABLES.iter().map(|&(distro, table)| (distro, nodes(table)));
        read.collect()
    })
}

fn nodes(table: &'static str) -> Nodes {
    let mut nodes = Nodes::new();
    for line in table.lines().filter(|l| !l.starts_with('#')) {
        let columns: Vec<&str> = line.split('\t').collect();
        let [name, port, kind, from, more] = columns[..] else {
            continue;
        };
        let node = nodes.entry(name).or_default();
        if !port.is_empty() {
            let port_of = Port {
                direction: kind,
                kind: from,
                default: more,
            };
            node.ports.insert(port, port_of);
            continue;
        }
        node.kind = kind;
        let needs = |what: &'static str| more.split(',').filter_map(move |m| m.strip_prefix(what));
        node.extra = more.starts_with("extra").then_some(from);
        node.load = needs("load:").collect();
        node.run = needs("run:").collect();
        node.keys = needs("key:").collect();
    }
    nodes
}

/// Nodes with other names than before, that still do the same. Only used where the new
/// one is known. From the migration guides of Nav2 and BehaviorTree.CPP.
const RENAMED: [(&str, &str); 5] = [
    ("SequenceStar", "SequenceWithMemory"),
    ("SubTreePlus", "SubTree"),
    ("IsPathValid", "ValidatePath"),
    ("IsStopped", "CheckStopStatus"),
    ("IsPoseOccupied", "CheckPoseOccupancy"),
];

/// The same for ports.
const PORTS: [(&str, &str, &str); 5] = [
    ("Parallel", "success_threshold", "success_count"),
    ("Parallel", "failure_threshold", "failure_count"),
    ("TruncatePathLocal", "robot_frame", "robot_base_frame"),
    ("SubTree", "__autoremap", "_autoremap"),
    ("SubTree", "__shared_blackboard", "_autoremap"),
];

/// What a node of the version 4 of BehaviorTree.CPP can have besides its ports.
const CONDITIONS: [&str; 7] = [
    "_skipIf",
    "_successIf",
    "_failureIf",
    "_while",
    "_onSuccess",
    "_onFailure",
    "_onHalted",
];
const OTHERS: [&str; 5] = ["_post", "_description", "_autoremap", "_fullpath", "_uid"];

/// What the navigator itself writes, and of which kind it is if that is always the same.
const GIVEN: [(&str, &str); 11] = [
    ("goal", "geometry_msgs/PoseStamped"),
    ("goals", ""),
    ("node", "the node of the navigator"),
    ("server_timeout", ""),
    ("bt_loop_duration", ""),
    ("wait_for_service_timeout", ""),
    ("number_recoveries", ""),
    ("odom_smoother", ""),
    ("tf_buffer", ""),
    ("initial_pose_received", ""),
    ("waypoint_statuses", ""),
];

/// How the trees of Nav2 are called up to Kilted.
const USUAL: &str = "MainTree";
/// Trees that Nav2 for Lyrical brings, and reads before any other.
const BROUGHT: [&str; 15] = [
    "FollowPoint",
    "NavToPoseWithConsistentReplanningAndIfPathBecomesInvalid",
    "NavigateOnRouteGraphWRecovery",
    "NavigateThroughPosesWReplanningAndRecovery",
    "NavigateToPoseWBoundsCheck",
    "NavigateToPoseWReplanningAndRecovery",
    "NavigateToPoseWReplanningGoalPatienceAndRecovery",
    "NavigateWRecoveryAndReplanningOnlyIfPathBecomesInvalid",
    "NavigateWReplanningOnlyIfGoalIsUpdated",
    "NavigateWReplanningOnlyIfPathBecomesInvalid",
    "NavigateWRoutingGlobalPlanningAndControlWRecovery",
    "NavigateWithReplanningDistance",
    "NavigateWithReplanningSpeed",
    "NavigateWithReplanningTime",
    "OdometryCalibration",
];

type Edits = Vec<(Range<usize>, String)>;

/// A tree while it is looked at.
struct Look<'a> {
    text: &'a str,
    distro: &'static str,
    nodes: &'static Nodes,
    /// Of the parameter files that go with it.
    robot: &'a Names,
    /// Whether it is version 4 of BehaviorTree.CPP and not 3.
    four: bool,
    found: Vec<(Finding, Edits)>,
    names: usize,
    unchecked: Vec<String>,
}

/// Whether a file is one, and not a parameter file.
pub(super) fn is_tree(text: &str) -> bool {
    text.trim_start_matches('\u{feff}')
        .trim_start()
        .starts_with('<')
}

pub(super) fn parse(text: &str, known: &Known) -> RoboticsResult<Check> {
    Ok(look(text, known)?.check(known))
}

fn look<'a>(text: &'a str, known: &'a Known) -> RoboticsResult<Look<'a>> {
    let mut all = tables().iter();
    let Some((distro, nodes)) = all.find(|(d, _)| *d == known.distro) else {
        return Err(invalid(
            "there is no table of the nodes of behavior trees for this version of Nav2",
        ));
    };
    let mut look = Look {
        text,
        distro,
        nodes,
        robot: &known.names,
        four: *distro != "humble",
        found: Vec::new(),
        names: 0,
        unchecked: Vec::new(),
    };
    let looks_like = text.contains("<BehaviorTree") || text.contains("BTCPP_format");
    match xml::read(text) {
        Ok(root) if root.name.text == "root" || looks_like => look.root(&root),
        Err(e) if looks_like => look.found(Outcome::Fails, e.line, "the file", e.what),
        Err(e) => return Err(invalid(&format!("line {}: {}", e.line, e.what))),
        Ok(_) => return Err(invalid("there is no behavior tree in it")),
    }
    look.found.sort_by_key(|(f, _)| f.line);
    look.unchecked.sort();
    look.unchecked.dedup();
    Ok(look)
}

/// How a file is corrected, one after the other; see [`Check::correct`].
pub(super) fn correct(
    text: &str,
    from: Option<&Known>,
    known: &Known,
) -> RoboticsResult<Corrected> {
    let mut changes: Vec<Change> = Vec::new();
    let mut now = text.to_string();
    let mut passed: Vec<Finding> = Vec::new();
    let change = |f: &Finding| Change {
        line: f.line,
        setting: f.setting.clone(),
        fix: f.fix.clone().expect("only those with one are asked for"),
    };
    // What only the old version tells first, as names are other ones after it.
    if let Some(from) = from {
        let mut all = look(&now, known)?.moved(from).0;
        all.retain(|(_, edits)| !edits.is_empty());
        all.sort_by_key(|(_, edits)| std::cmp::Reverse(edits[0].0.start));
        for (finding, edits) in &all {
            now = edited(&now, edits);
            changes.insert(0, change(finding));
        }
    }
    loop {
        let at = look(&now, known)?;
        let open = |(f, _): &&(Finding, Edits)| f.fix.is_some() && !passed.contains(f);
        let Some((finding, edits)) = at.found.iter().find(open) else {
            return Ok(Corrected {
                check: at.check(known),
                text: now,
                changes,
            });
        };
        let next = edited(&now, edits);
        let count = |look: &Look| {
            let of = |o| look.found.iter().filter(|(f, _)| f.outcome == o).count();
            (
                of(Outcome::Fails),
                of(Outcome::Ignored),
                of(Outcome::Unused),
            )
        };
        if count(&look(&next, known)?) < count(&at) {
            changes.push(change(finding));
            now = next;
        } else {
            passed.push(finding.clone());
        }
    }
}

fn edited(text: &str, edits: &Edits) -> String {
    let mut text = text.to_string();
    let mut edits = edits.clone();
    edits.sort_by_key(|(at, _)| std::cmp::Reverse(at.start));
    for (at, new) in edits {
        text.replace_range(at, &new);
    }
    text
}

pub(super) fn upgrade(text: &str, from: &Known, to: &Known) -> RoboticsResult<Upgrade> {
    let before = parse(text, from)?;
    let look = look(text, to)?;
    let (other, moved) = look.moved(from);
    let mut check = look.check(to);
    let is_old = |f: &Finding| {
        let same = |b: &&Finding| b.line == f.line && b.setting == f.setting;
        let of = before.findings.iter().filter(same);
        of.map(|b| b.outcome).min().is_some_and(|b| b <= f.outcome)
    };
    check.findings.retain(|f| !is_old(f));
    check.findings.extend(other.into_iter().map(|(f, _)| f));
    check.findings.sort_by_key(|f| f.line);
    Ok(Upgrade {
        check,
        from: from.version.clone(),
        moved,
    })
}

/// The name of a variable in `{name}`.
fn variable(value: &str) -> Option<&str> {
    let name = value.strip_prefix('{')?.strip_suffix('}')?;
    (!name.is_empty()).then_some(name)
}

fn same_letters(a: &str, b: &str) -> bool {
    let bare = |n: &str| n.replace(['_', '-', ' '], "").to_lowercase();
    bare(a) == bare(b)
}

/// The one of these that is meant, if it is only one.
fn near<'a>(name: &str, all: impl Iterator<Item = &'a str>) -> Option<&'a str> {
    nearest(name, all, name.len() / 4)
}

/// The same where there are only a few, so that a letter is enough.
pub(super) fn near_few<'a>(name: &str, all: impl Iterator<Item = &'a str>) -> Option<&'a str> {
    nearest(name, all, (name.len() / 4).max(1))
}

fn nearest<'a>(name: &str, all: impl Iterator<Item = &'a str>, letters: usize) -> Option<&'a str> {
    let sorted = |n: &str| {
        let mut all: Vec<char> = n.chars().collect();
        all.sort_unstable();
        all
    };
    let ends = |n: &str| n.trim_end_matches(|c: char| c.is_ascii_digit()).to_string();
    let mut close: Vec<(usize, &str)> = all
        .filter(|n| *n != name)
        .filter_map(|n| {
            let far = match same_letters(n, name) {
                true => 0,
                // `Wait2` is another one than `Wait`.
                false if ends(n) == ends(name) => return None,
                // Letters in another order are an easy mistake.
                false if sorted(n) == sorted(name) => 1,
                false => distance(n, name),
            };
            let close = far <= letters.min(2);
            (close || a_word_apart(n, name)).then_some((if close { far } else { 3 }, n))
        })
        .collect();
    close.sort_unstable();
    close.dedup();
    match close[..] {
        [one] => Some(one.1),
        [one, two, ..] if one.0 < two.0 => Some(one.1),
        _ => None,
    }
}

/// What Nav2 makes of a value.
#[derive(Debug, Clone, PartialEq)]
enum Taken {
    Well,
    /// Not at all, and what was meant if that is clear.
    Not(Option<String>),
    /// Only this at its beginning, and what was meant.
    Part(String, Option<String>),
}

fn whole(value: &str, kind: &str, four: bool) -> Taken {
    let start = if four { value } else { value.trim_start() };
    let unsigned = kind.starts_with("unsigned");
    let sign = match start.as_bytes().first() {
        Some(b'-') if !unsigned => 1,
        Some(b'+') if !four => 1,
        _ => 0,
    };
    let digits = start[sign..].bytes().take_while(u8::is_ascii_digit).count();
    let read = &start[..sign + digits];
    let number = read.parse::<i64>().ok().filter(|n| match kind {
        "unsigned short" => u16::try_from(*n).is_ok(),
        "unsigned int" => u32::try_from(*n).is_ok(),
        "milliseconds" => true,
        _ => i32::try_from(*n).is_ok(),
    });
    let clean = value.trim().trim_start_matches('+');
    let Some(number) = number.filter(|_| digits > 0) else {
        let good = clean != value && whole(clean, kind, four) == Taken::Well;
        return Taken::Not(good.then(|| clean.to_string()));
    };
    let rest = start[read.len()..].trim();
    let meant = clean.parse::<f64>().ok();
    if rest.is_empty() || rest == "ms" || meant == Some(number as f64) {
        return Taken::Well;
    }
    let meant = meant.filter(|m| m.fract() == 0.0 && m.abs() < 1e9);
    Taken::Part(read.to_string(), meant.map(|m| format!("{m:.0}")))
}

fn real(value: &str, four: bool) -> Taken {
    let start = if four { value } else { value.trim_start() };
    let clean = value.trim().trim_start_matches('+');
    let ends = (1..=start.len())
        .rev()
        .filter(|&n| start.is_char_boundary(n));
    let number =
        |n: &usize| start[..*n].trim() == &start[..*n] && start[..*n].parse::<f64>().is_ok();
    let read = ends
        .filter(|_| !(four && start.starts_with('+')))
        .find(number);
    let Some(read) = read else {
        let good = clean != value && real(clean, four) == Taken::Well;
        return Taken::Not(good.then(|| clean.to_string()));
    };
    let rest = start[read..].trim();
    // With a unit it reads what was meant.
    if rest.chars().all(char::is_alphabetic) {
        return Taken::Well;
    }
    let pointed = clean.replacen(',', ".", 1);
    let meant = pointed.parse::<f64>().is_ok() && rest.starts_with(',');
    Taken::Part(start[..read].to_string(), meant.then_some(pointed))
}

fn taken(value: &str, kind: &str, four: bool) -> Taken {
    if four && value.starts_with("json:") {
        return Taken::Well;
    }
    match kind {
        "int" | "unsigned int" | "unsigned short" => whole(value, kind, four),
        // These are read in the old way in all versions.
        "milliseconds" => whole(value, kind, false),
        "double" | "float" => real(value, four),
        "bool" => {
            let right = ["1", "0", "true", "True", "TRUE", "false", "False", "FALSE"];
            let small = value.trim().to_lowercase();
            match &small[..] {
                _ if right.contains(&value) => Taken::Well,
                "true" | "yes" | "on" | "1" => Taken::Not(Some("true".into())),
                "false" | "no" | "off" | "0" => Taken::Not(Some("false".into())),
                _ => Taken::Not(None),
            }
        }
        "int[]" => {
            let list = value.strip_suffix(';').unwrap_or(value);
            let mut all = list.split(';').map(|v| whole(v, "int", four));
            let part = |t: &Taken| matches!(t, Taken::Part(..));
            let clean = value.replace(' ', "").replace(',', ";");
            let good = clean != value && taken(&clean, kind, four) == Taken::Well;
            let clean = good.then_some(clean);
            match all.find(|t| *t != Taken::Well) {
                Some(t) if !value.is_empty() && part(&t) => {
                    Taken::Part(value.split([',', ' ']).next().unwrap_or("").into(), clean)
                }
                Some(_) if !value.is_empty() => Taken::Not(clean),
                _ => Taken::Well,
            }
        }
        "NodeStatus" => match value {
            "SUCCESS" | "FAILURE" | "RUNNING" | "IDLE" | "SKIPPED" => Taken::Well,
            _ => {
                let upper = value.trim().to_uppercase();
                let good = ["SUCCESS", "FAILURE", "RUNNING", "SKIPPED"].contains(&&upper[..]);
                Taken::Not(good.then_some(upper))
            }
        },
        // Time, frame, position and direction with semicolons.
        "geometry_msgs/PoseStamped" if value.split(';').count() == 9 => Taken::Well,
        "geometry_msgs/PoseStamped[]" if value.is_empty() || value.split(';').count() % 9 == 0 => {
            Taken::Well
        }
        "geometry_msgs/PoseStamped" | "geometry_msgs/PoseStamped[]" => Taken::Not(None),
        "nav_msgs/Path" | "nav_msgs/Goals" => Taken::Not(None),
        "nav2_msgs/TrackingFeedback" => Taken::Not(None),
        _ => Taken::Well,
    }
}

/// Whether a port is for the name of a topic, a service or an action.
fn of_ros(port: &str) -> bool {
    let ends = ["topic_name", "_topic", "service_name", "server_name"];
    ends.iter().any(|end| port.ends_with(end))
}

/// Whether ROS takes a name.
fn is_name(value: &str) -> bool {
    let part = |c: char| c.is_ascii_alphanumeric() || "_/~{}".contains(c);
    let number = |n: &str| n.starts_with(|c: char| c.is_ascii_digit());
    let good = !value.is_empty() && !value.ends_with('/') && !value.contains("//");
    // ROS puts something in for these.
    let filled = ["{node}", "{ns}", "{namespace}"];
    let left = filled
        .iter()
        .fold(value.to_string(), |v, f| v.replace(f, "a"));
    let good = good && !left.contains(['{', '}']);
    good && value.chars().all(part) && !value.split('/').any(number)
}

/// The service of a costmap that is meant, if it has none with this name.
fn costmap_service(setting: &str, value: &str) -> Option<String> {
    let verb = match setting {
        "ClearEntireCostmap service_name" => "clear_entirely",
        "ClearCostmapExceptRegion service_name" => "clear_except",
        "ClearCostmapAroundRobot service_name" => "clear_around",
        _ => return None,
    };
    let (place, service) = value.rsplit_once('/')?;
    let costmap = place.rsplit('/').next()?;
    let known = ["local_costmap", "global_costmap"].contains(&costmap);
    let right = format!("{verb}_{costmap}");
    (known && service.starts_with("clear") && service != right).then(|| format!("{place}/{right}"))
}

/// How people call a kind.
fn called(kind: &str) -> &str {
    match kind {
        "int" => "a whole number",
        "unsigned int" | "unsigned short" => "a whole number that is not negative",
        "milliseconds" => "a whole number of milliseconds",
        "double" | "float" => "a number",
        "bool" => "true or false",
        "string" => "a text",
        "int[]" => "whole numbers with ; between them",
        "NodeStatus" => "SUCCESS, FAILURE, RUNNING or SKIPPED",
        "geometry_msgs/PoseStamped" => "a pose",
        "geometry_msgs/PoseStamped[]" | "nav_msgs/Goals" => "a list of goals",
        "nav_msgs/Path" => "a path",
        "nav2_msgs/TrackingFeedback" => "what FollowPath tells of its way",
        other => other,
    }
}

/// How many children a node wants: at least, at most, and whether the tree is refused
/// otherwise; if not, a drive ends when the node is reached.
fn children(name: &str, kind: &str, four: bool) -> (usize, usize, bool) {
    match name {
        "TryCatch" => (2, usize::MAX, true),
        "Finally" => (2, 2, true),
        "RecoveryNode" => (2, 2, false),
        "IfThenElse" => (2, 3, false),
        "WhileDoElse" => (if four { 2 } else { 3 }, 3, false),
        "PauseResumeController" => (1, 4, false),
        _ => match (kind, name.strip_prefix("Switch").map(str::parse::<usize>)) {
            ("Control", Some(Ok(cases))) => (cases + 1, cases + 1, false),
            ("Control", _) => (1, usize::MAX, true),
            ("Decorator", _) => (1, 1, true),
            _ => (0, 0, true),
        },
    }
}

fn yes(value: Option<&str>) -> bool {
    value.is_some_and(|v| ["1", "true", "True", "TRUE"].contains(&v))
}

/// One of the trees of a file.
struct Tree<'a> {
    /// Whether it is the one that the navigator starts with.
    main: bool,
    /// Whether Nav2 comes to it.
    used: bool,
    /// The variables that something in the file writes.
    written: &'a BTreeSet<String>,
    /// Whether there are parts of it that are not in this file.
    whole: bool,
}

/// What the name of a node stands for: `<Wait>` and `<Action ID="Wait">` are the same.
fn named(element: &Element) -> Option<&Word> {
    match &element.name.text[..] {
        "Action" | "Condition" | "Control" | "Decorator" => element.get("ID").map(|a| &a.value),
        _ => Some(&element.name),
    }
}

/// Of a tree. An empty one is none.
fn id_of(tree: &Element) -> Option<&str> {
    tree.value("ID").filter(|id| !id.is_empty())
}

fn walk<'a>(element: &'a Element, each: &mut impl FnMut(&'a Element)) {
    for child in &element.children {
        each(child);
        walk(child, each);
    }
}

/// `SubTreePlus` too, which is one of version 3.
fn is_subtree(element: &Element) -> bool {
    element.name.text == "SubTree" || element.name.text == "SubTreePlus"
}

fn subtrees(tree: &Element) -> Vec<&str> {
    let mut all = Vec::new();
    walk(tree, &mut |e| {
        all.extend(e.value("ID").filter(|_| is_subtree(e)));
    });
    all
}

impl<'a> Look<'a> {
    fn check(&self, known: &Known) -> Check {
        Check {
            advice: Vec::new(),
            findings: self.found.iter().map(|(f, _)| f.clone()).collect(),
            settings: self.names,
            unchecked: self.unchecked.clone(),
            version: known.version.clone(),
            owned: Vec::new(),
            tree: true,
        }
    }

    fn found(&mut self, outcome: Outcome, line: usize, setting: &str, what: impl Into<String>) {
        let finding = Finding {
            outcome,
            line,
            setting: setting.to_string(),
            what: what.into(),
            fix: None,
        };
        self.found.push((finding, Vec::new()));
    }

    /// How to correct what was found last.
    fn fix(&mut self, fix: Fix, edits: Edits) {
        if let Some(last) = self.found.last_mut() {
            *last = (last.0.clone(), edits);
            last.0.fix = Some(fix);
        }
    }

    fn rename(&mut self, at: Vec<Range<usize>>, from: &str, to: &str) {
        let (from, to) = (from.to_string(), to.to_string());
        let edits = at.into_iter().map(|a| (a, written(&to))).collect();
        self.fix(Fix::Name { from, to }, edits);
    }

    fn revalue(&mut self, value: &Word, to: &str) {
        let (from, new) = (value.text.clone(), to.to_string());
        let edits = vec![(value.at.clone(), written(to))];
        self.fix(Fix::Value { from, to: new }, edits);
    }

    /// Without this one.
    fn drop(&mut self, attribute: &Attribute) {
        let before = &self.text[..attribute.name.at.start];
        let at = before.trim_end().len()..attribute.value.at.end + 1;
        let name = attribute.name.text.clone();
        self.fix(Fix::Without(vec![name]), vec![(at, String::new())]);
    }

    /// In which other versions there is something, in words.
    fn others(&self, has: impl Fn(&Nodes) -> bool) -> Option<String> {
        let own = tables().iter().position(|(d, _)| *d == self.distro)?;
        let (older, newer) = tables().split_at(own);
        if let Some((old, _)) = older.iter().rev().find(|(_, n)| has(n)) {
            return Some(format!("{old} was the last with it"));
        }
        let (new, _) = newer.iter().skip(1).find(|(_, n)| has(n))?;
        Some(format!("it is new in {new}"))
    }

    fn root(&mut self, root: &Element) {
        if root.name.text != "root" {
            let what = "the first tag has to be <root>; Nav2 does not read the file";
            self.found(Outcome::Fails, root.line, &root.name.text, what);
            return;
        }
        let of = |name: &'static str| root.children.iter().filter(move |c| c.name.text == name);
        for include in of("include") {
            let path = include.value("path").unwrap_or("");
            self.unchecked.push(format!("the file {path}"));
        }
        self.beside(root);
        let whole = of("include").next().is_none();
        let trees: Vec<&Element> = of("BehaviorTree").collect();
        if trees.is_empty() && whole {
            let what = "there is no <BehaviorTree> in it";
            let wanted = root.value("main_tree_to_execute");
            let wanted = wanted.filter(|w| !w.is_empty()).unwrap_or(USUAL);
            self.nothing_to_use(root.line, "root", what, wanted);
            return;
        }
        let ids: Vec<&str> = trees.iter().filter_map(|t| id_of(t)).collect();
        let main = self.main(root, &trees, &ids, whole);
        self.doubles(&trees);
        // Those that come from the main one.
        let mut used: Vec<&str> = main.into_iter().collect();
        let mut at = 0;
        while at < used.len() {
            let id = used[at];
            let here = trees.iter().filter(|t| id_of(t) == Some(id));
            for next in here.flat_map(|t| subtrees(t)) {
                if !used.contains(&next) {
                    used.push(next);
                }
            }
            at += 1;
        }
        self.circles(&trees);
        let written = self.written(&trees);
        for element in &trees {
            self.names += 1;
            let id = id_of(element);
            if let Some(id) = id.filter(|id| self.four && self.nodes.contains_key(id)) {
                let what = "a tree cannot be called as a node of Nav2 is";
                self.found(Outcome::Fails, element.line, &format!("tree {id}"), what);
            }
            if let Some(id) = id.filter(|id| self.four && id.contains(char::is_whitespace)) {
                let what = "Nav2 does not take a name with a space in it";
                self.found(Outcome::Fails, element.line, &format!("tree {id}"), what);
            }
            if element.children.len() != 1 {
                let name = format!("tree {}", id.unwrap_or("without ID"));
                let what = format!(
                    "a tree has one node at its top, and not {}",
                    element.children.len()
                );
                self.found(Outcome::Fails, element.line, &name, what);
            }
            let tree = Tree {
                main: main == id,
                used: main.is_none() || id.map_or(true, |id| used.contains(&id)),
                written: &written,
                whole,
            };
            let mut kinds: BTreeMap<String, (&str, usize)> = BTreeMap::new();
            walk(element, &mut |e| self.node(e, &tree, &trees, &mut kinds));
        }
    }

    /// What Nav2 does not look at in the first tag, and beside the trees.
    fn beside(&mut self, root: &Element) {
        for a in &root.attributes {
            let of = &a.name.text[..];
            let known = ["BTCPP_format", "main_tree_to_execute"];
            if known.contains(&of) || of.starts_with("xml") || of.contains(':') {
                continue;
            }
            let meant = near(of, known.into_iter());
            let what = match meant {
                Some(meant) => format!("Nav2 has no such setting, it is {meant}"),
                None => "Nav2 has no such setting".into(),
            };
            self.found(Outcome::Ignored, a.line, &format!("root {of}"), what);
            if let Some(meant) = meant {
                self.rename(vec![a.name.at.clone()], of, meant);
            }
        }
        for e in &root.children {
            let of = &e.name.text[..];
            let known = ["BehaviorTree", "include", "TreeNodesModel"];
            if known.contains(&of) {
                continue;
            }
            let meant = near(of, known.into_iter());
            let what = match meant {
                Some(meant) => format!("Nav2 has no such tag, it is {meant}"),
                None => "Nav2 has no such tag beside the trees".into(),
            };
            self.found(Outcome::Ignored, e.line, of, what);
            if let Some(meant) = meant {
                let places = std::iter::once(e.name.at.clone()).chain(e.closing.clone());
                self.rename(places.collect(), of, meant);
            }
        }
    }

    /// Whether trees of one file are still there for the next one.
    fn keeps_trees(&self) -> bool {
        ["jazzy", "kilted"].contains(&self.distro)
    }

    /// Some versions take a tree with that name that they have from before.
    fn nothing_to_use(&mut self, line: usize, setting: &str, what: &str, wanted: &str) {
        let what = if self.keeps_trees() && wanted == USUAL {
            format!("{what}; Nav2 drives with the {USUAL} of a file from before then, such as the default one, and does not say so")
        } else if self.distro == "lyrical" && BROUGHT.contains(&wanted) {
            format!("{what}; Nav2 drives with its own of that name then, and does not say so")
        } else {
            return self.found(Outcome::Fails, line, setting, what);
        };
        self.found(Outcome::Ignored, line, setting, what);
    }

    /// The tree that is used first, if that is clear.
    fn main<'t>(
        &mut self,
        root: &'t Element,
        trees: &[&'t Element],
        ids: &[&'t str],
        whole: bool,
    ) -> Option<&'t str> {
        let main = root.get("main_tree_to_execute");
        let Some(main) = main.filter(|m| !(self.four && m.value.text.is_empty())) else {
            let named = ids.iter().filter(|id| **id == USUAL).count();
            let takes_it = self.keeps_trees() && named > 0;
            if trees.len() > 1 && !takes_it {
                let what = "with more than one tree it has to say which one is used first";
                self.nothing_to_use(root.line, "root main_tree_to_execute", what, USUAL);
                if named == 1 {
                    let add = format!("main_tree_to_execute=\"{USUAL}\"");
                    let edit = (root.end()..root.end(), format!(" {add}"));
                    self.fix(Fix::Add(add), vec![edit]);
                }
            }
            if let ([one], [], "lyrical") = (trees, ids, self.distro) {
                let what = "it needs an ID";
                self.found(Outcome::Fails, one.line, "tree without ID", what);
            }
            return match (trees, ids) {
                ([_], [id]) => Some(id),
                _ if takes_it => Some(USUAL),
                _ => None,
            };
        };
        let wanted = &main.value.text;
        if ids.contains(&&wanted[..]) {
            return Some(wanted);
        }
        if !whole {
            return None;
        }
        let nameless = trees.len() == 1 && ids.is_empty();
        let what = format!("there is no tree {wanted} in it");
        self.nothing_to_use(main.line, "root main_tree_to_execute", &what, wanted);
        let meant = match (trees, ids) {
            ([_], [id]) => Some(*id),
            _ => near(wanted, ids.iter().copied()),
        };
        if let Some(id) = meant {
            self.revalue(&main.value, id);
        } else if let ([one], true) = (trees, nameless) {
            if let Some(id) = one.get("ID") {
                self.revalue(&id.value, wanted);
                return None;
            }
            let add = format!("ID=\"{}\"", written(wanted));
            let at = one.end();
            self.fix(Fix::Add(add.clone()), vec![(at..at, format!(" {add}"))]);
        }
        None
    }

    fn doubles(&mut self, trees: &[&Element]) {
        for (n, tree) in trees.iter().enumerate() {
            let Some(id) = id_of(tree) else { continue };
            let before = trees[..n].iter().find(|t| id_of(t) == Some(id));
            let Some(before) = before else { continue };
            // Version 3 keeps the first, version 4 the last.
            let (lost, kept) = match self.four {
                true => (before.line, tree.line),
                false => (tree.line, before.line),
            };
            let what = format!("there is another tree {id} in line {kept}, and only that is used");
            self.found(Outcome::Ignored, lost, &format!("tree {id}"), what);
        }
    }

    /// Trees that use themselves, by way of others or not.
    fn circles(&mut self, trees: &[&Element]) {
        for tree in trees {
            let Some(id) = id_of(tree) else { continue };
            let mut open = subtrees(tree);
            let mut seen: Vec<&str> = Vec::new();
            while let Some(next) = open.pop() {
                if next == id {
                    let what = "it uses itself, without an end";
                    self.found(Outcome::Fails, tree.line, &format!("tree {id}"), what);
                    break;
                }
                if !seen.contains(&next) {
                    seen.push(next);
                    let here = trees.iter().filter(|t| id_of(t) == Some(next));
                    open.extend(here.flat_map(|t| subtrees(t)));
                }
            }
        }
    }

    /// The names of variables that get a value, by Nav2 or by something in the file.
    fn written(&self, trees: &[&Element]) -> BTreeSet<String> {
        let mut all: BTreeSet<String> = GIVEN.iter().map(|g| g.0.to_string()).collect();
        let mut script = |code: &str| {
            for (at, _) in code.match_indices('=') {
                let before = code[..at].trim_end_matches([':', '+', '-', '*', '/']);
                let before = before.trim_end();
                let part = |c: char| !(c.is_alphanumeric() || c == '_' || c == '@');
                let name = before.rsplit(part).next().unwrap_or("");
                all.extend((!name.is_empty()).then(|| name.to_string()));
            }
        };
        let mut every = Vec::new();
        for tree in trees {
            walk(tree, &mut |e| every.push(e));
        }
        for e in &every {
            for a in &e.attributes {
                if a.name.text == "code" || CONDITIONS.contains(&&a.name.text[..]) {
                    script(&a.value.text);
                }
            }
        }
        for e in every {
            let name = named(e).map_or("", |n| &n.text);
            let node = self.nodes.get(name).filter(|_| !is_subtree(e));
            for a in &e.attributes {
                let port = node.and_then(|n| n.ports.get(&a.name.text[..]));
                let value = &a.value.text[..];
                if port.map_or(true, |p| p.direction != "in") {
                    let bare = name == "SetBlackboard";
                    all.extend(variable(value).or(bare.then_some(value)).map(String::from));
                }
                if is_subtree(e) {
                    all.insert(a.name.text.clone());
                    // Version 3 has it without the brackets.
                    all.insert(value.to_string());
                }
            }
        }
        all
    }

    fn node(
        &mut self,
        e: &Element,
        tree: &Tree,
        trees: &[&Element],
        kinds: &mut BTreeMap<String, (&'static str, usize)>,
    ) {
        self.names += 1 + e.attributes.len();
        let Some(word) = named(e) else {
            let what = format!("<{}> needs an ID with the name of the node", e.name.text);
            self.found(Outcome::Fails, e.line, &e.name.text, what);
            return;
        };
        let explicit = word.at != e.name.at;
        let mut name = &word.text[..];
        if !self.nodes.contains_key(name) {
            let Some(meant) = self.stranger(e, word, explicit) else {
                return;
            };
            name = meant;
        }
        let nodes = self.nodes;
        let Some((&name, node)) = nodes.get_key_value(name) else {
            return;
        };
        if let Some(library) = node.extra {
            let what =
                format!("bt_navigator needs {library} in its plugin_lib_names for this node");
            self.found(Outcome::Unused, e.line, name, what);
        }
        self.children(e, name, node);
        if node.kind == "SubTree" {
            self.subtree(e, name, tree, trees);
            return;
        }
        // Trees that are not used are only looked at as far as this.
        let worst = |outcome| if tree.used { outcome } else { Outcome::Unused };
        for port in node.load.iter().chain(&node.run) {
            if e.get(port).is_some() {
                continue;
            }
            let ends = node.run.contains(port);
            // As good as there under its old name.
            let old = PORTS.iter().any(|p| p.2 == *port && e.get(p.1).is_some());
            let what = match ends {
                _ if old => continue,
                true => "it is missing, and a drive ends where the tree comes to this node",
                false => "it is missing, and Nav2 does not take the tree without it",
            };
            self.found(
                worst(Outcome::Fails),
                e.line,
                &format!("{name} {port}"),
                what,
            );
        }
        self.asks(e, name, node, tree);
        for a in &e.attributes {
            let of = &a.name.text[..];
            if of == "name" || of == "ID" && (explicit || !self.four) {
                continue;
            }
            let setting = format!("{name} {of}");
            if of == "ID" {
                let what = "a node cannot have an ID, only a name";
                self.found(worst(Outcome::Fails), a.line, &setting, what);
                continue;
            }
            if of.starts_with('_') {
                self.special(a, &setting, worst(Outcome::Fails), worst(Outcome::Ignored));
                continue;
            }
            match node.ports.get(of) {
                Some(port) => self.value(a, &setting, port, node, tree, kinds),
                None => self.no_port(a, name, node, worst(Outcome::Fails)),
            }
        }
    }

    /// What it asks for that the servers of the robot do not have.
    fn asks(&mut self, e: &Element, name: &str, node: &'static Node, tree: &Tree) {
        let fails = match tree.used {
            true => Outcome::Fails,
            false => Outcome::Unused,
        };
        for &port in node.ports.keys() {
            if e.value(port).is_some_and(|v| !v.is_empty()) {
                continue;
            }
            if name.ends_with("Selector") && port.starts_with("default_") {
                let what = "without it a drive ends here unless a message on its topic came before";
                self.found(Outcome::Unused, e.line, &format!("{name} {port}"), what);
            }
            if let Some(what) = self.robot.missing(port) {
                self.found(fails, e.line, &format!("{name} {port}"), what);
            }
        }
        let server = e.get("server_name").filter(|a| !a.value.text.is_empty());
        if server.is_some_and(|a| a.value.text.contains(['{', '}'])) {
            return;
        }
        let given = server.map(|a| &a.value.text[..]);
        if let Some((lacking, sure)) = self.robot.behavior(name, given) {
            let (outcome, then) = match sure {
                true => (fails, ""),
                false => (
                    Outcome::Unused,
                    " unless something else has a server with this name",
                ),
            };
            let what = format!("{}; Nav2 does not take the tree{then}", lacking.what);
            self.found(outcome, e.line, name, what);
            if let (Some(a), Some(meant)) = (server, lacking.meant) {
                self.revalue(&a.value, &meant);
            }
        }
    }

    /// A node that Nav2 does not have, and the one that is meant.
    fn stranger(&mut self, e: &Element, word: &Word, explicit: bool) -> Option<&'static str> {
        let name = &word.text[..];
        let places = || {
            let closing = e.closing.clone().filter(|_| !explicit);
            std::iter::once(word.at.clone()).chain(closing).collect()
        };
        let renamed = RENAMED.iter().find(|r| r.0 == name);
        let renamed = renamed.filter(|r| self.nodes.contains_key(r.1));
        if let Some((_, new)) = renamed {
            let what = format!("Nav2 has no such node any more, it is {new}");
            self.found(Outcome::Fails, e.line, name, what);
            self.rename(places(), name, new);
            return self.nodes.get_key_value(new).map(|(n, _)| *n);
        }
        let old = RENAMED.iter().find(|r| r.1 == name);
        if let Some((old, _)) = old.and_then(|r| self.nodes.get_key_value(r.0)) {
            let what = format!("Nav2 has no such node yet, it is {old}");
            self.found(Outcome::Fails, e.line, name, what);
            return None;
        }
        if let Some(version) = self.others(|n| n.contains_key(name)) {
            let instead = match name.starts_with("BlackboardCheck") {
                true => "; <Precondition> with a script does the same",
                false => "",
            };
            let what = format!(
                "Nav2 for {} has no such node, {version}{instead}",
                self.distro
            );
            self.found(Outcome::Fails, e.line, name, what);
            return None;
        }
        let Some(meant) = near(name, self.nodes.keys().copied()) else {
            self.unchecked.push(name.to_string());
            return None;
        };
        let what = format!("Nav2 has no such node, it is {meant}");
        self.found(Outcome::Fails, e.line, name, what);
        self.rename(places(), name, meant);
        self.nodes.get_key_value(meant).map(|(n, _)| *n)
    }

    fn children(&mut self, e: &Element, name: &str, node: &Node) {
        let (least, most, refused) = children(name, node.kind, self.four);
        let count = e.children.len();
        if (least..=most).contains(&count) {
            return;
        }
        // Version 3 leaves them out.
        let outcome = match node.kind {
            "Action" | "Condition" if !self.four => Outcome::Ignored,
            _ => Outcome::Fails,
        };
        let wanted = match (least, most) {
            (0, 0) => "no nodes".to_string(),
            (1, usize::MAX) => "at least one node".into(),
            (_, usize::MAX) => format!("at least {least} nodes"),
            (1, 1) => "one node".into(),
            _ if least == most => format!("{least} nodes"),
            _ => format!("{least} to {most} nodes"),
        };
        let then = match refused {
            true => "",
            false => ", and a drive ends where the tree comes to it",
        };
        let what = format!("it takes {wanted} inside of it and has {count}{then}");
        self.found(outcome, e.line, name, what);
    }

    fn special(&mut self, a: &Attribute, setting: &str, fails: Outcome, ignored: Outcome) {
        let of = &a.name.text[..];
        if !self.four {
            if of != "_description" {
                let what = "this is new in jazzy; Nav2 does not take the tree";
                self.found(fails, a.line, setting, what);
            }
            return;
        }
        if CONDITIONS.contains(&of) {
            match a.value.text.trim() {
                "" => self.found(fails, a.line, setting, "it cannot be empty"),
                code => self.script(code, a, setting, fails),
            }
            return;
        }
        if OTHERS.contains(&of) {
            return;
        }
        let what = "Nav2 has no such setting";
        match near(of, CONDITIONS.iter().chain(&OTHERS).copied()) {
            Some(meant) => {
                self.found(ignored, a.line, setting, format!("{what}, it is {meant}"));
                self.rename(vec![a.name.at.clone()], of, meant);
            }
            None => self.found(ignored, a.line, setting, what),
        }
    }

    /// Only as far as that something is missing at its end.
    fn script(&mut self, code: &str, a: &Attribute, setting: &str, fails: Outcome) {
        if code.ends_with([
            '=', '+', '-', '*', '/', '&', '|', '<', '>', '!', ':', '?', '(',
        ]) {
            let what = format!("something is missing at the end of {code}");
            self.found(fails, a.line, setting, what);
        }
    }

    fn no_port(&mut self, a: &Attribute, name: &'static str, node: &Node, fails: Outcome) {
        let of = &a.name.text[..];
        let setting = format!("{name} {of}");
        let mut renamed = PORTS.iter().filter(|p| p.0 == name && p.1 == of);
        if let Some((_, _, new)) = renamed.find(|p| node.ports.contains_key(p.2)) {
            let what = format!("Nav2 has no such port any more, it is {new}");
            self.found(fails, a.line, &setting, what);
            self.rename(vec![a.name.at.clone()], of, new);
            return;
        }
        if of == "check_full_path" && node.ports.contains_key("stop_at_first_collision") {
            let what = "Nav2 has no such port any more; it is stop_at_first_collision, which means the opposite";
            self.found(fails, a.line, &setting, what);
            return;
        }
        let version = self.others(|n| n.get(name).is_some_and(|n| n.ports.contains_key(of)));
        if let Some(version) = version {
            let own = of == "global_frame" && self.distro != "jazzy";
            let gone = own && version.ends_with("the last with it");
            let instead = match gone {
                true => "; Nav2 takes that of its goal now",
                false => "",
            };
            let what = format!(
                "Nav2 for {} has no such port, {version}{instead}",
                self.distro
            );
            self.found(fails, a.line, &setting, what);
            // An output that is only told and not used is the same without it.
            if gone {
                self.drop(a);
            }
            return;
        }
        let all = node.ports.keys().copied().chain(["name"]);
        match near_few(of, all) {
            Some(meant) => {
                let what = format!("Nav2 has no such port, it is {meant}");
                self.found(fails, a.line, &setting, what);
                self.rename(vec![a.name.at.clone()], of, meant);
            }
            None => {
                let has: Vec<&str> = node.ports.keys().copied().collect();
                let what = match has.len() {
                    0 => format!("{name} has no ports"),
                    1..=6 => format!("{name} has no such port, only {}", has.join(", ")),
                    _ => format!("{name} has no such port"),
                };
                self.found(fails, a.line, &setting, what);
            }
        }
    }

    fn value(
        &mut self,
        a: &Attribute,
        setting: &str,
        port: &'static Port,
        node: &'static Node,
        tree: &Tree,
        kinds: &mut BTreeMap<String, (&'static str, usize)>,
    ) {
        let value = &a.value.text[..];
        let (kind, of) = (port.kind, &a.name.text[..]);
        let worst = |outcome| if tree.used { outcome } else { Outcome::Unused };
        if let Some(name) = variable(value).filter(|n| *n != "=") {
            self.variable(a, name, setting, port, tree, kinds);
            return;
        }
        if value == "{=}" {
            return;
        }
        let known = |name: &str| tree.written.contains(name);
        // One bracket is missing, or something is around them.
        let inside = value.trim().trim_start_matches(['$', '{']);
        let inside = inside.trim_end_matches('}').trim();
        let braced = value.contains(['{', '}']) && !inside.contains(['{', '}']);
        let plain_name = value == inside && known(inside);
        let meant = known(inside).then(|| format!("{{{inside}}}"));
        if of_ros(of) && !is_name(value) {
            let what = match value {
                "" => "it is empty, which is no name for ROS".into(),
                _ => format!("{value} is no name that ROS takes"),
            };
            self.found(worst(Outcome::Fails), a.line, setting, what);
            if let Some(meant) = meant.filter(|_| braced) {
                self.revalue(&a.value, &meant);
            }
            return;
        }
        if kind == "string" && braced {
            let what = "this is taken as a text and not as a variable";
            self.found(worst(Outcome::Ignored), a.line, setting, what);
            if let Some(meant) = meant {
                self.revalue(&a.value, &meant);
            }
            return;
        }
        if of == "code" || of == "if" {
            self.script(value.trim(), a, setting, worst(Outcome::Fails));
            return;
        }
        if let Some(service) = costmap_service(setting, value) {
            let what = format!(
                "costmaps have no such service, it is {service}; Nav2 does not take the tree"
            );
            self.found(worst(Outcome::Fails), a.line, setting, what);
            self.revalue(&a.value, &service);
            return;
        }
        if let Some(lacking) = self
            .robot
            .port(of, value)
            .filter(|_| !value.is_empty() && !braced)
        {
            let what = format!("{}; a drive ends where it is asked for", lacking.what);
            self.found(worst(Outcome::Fails), a.line, setting, what);
            if let Some(meant) = lacking.meant {
                self.revalue(&a.value, &meant);
            }
            return;
        }
        // What is only used while it drives.
        let needed = node.run.contains(&a.name.text.as_str());
        let without = match port.default {
            _ if needed => ", and a drive ends where the tree comes to this node".to_string(),
            "" => ", so that nothing is taken".into(),
            default => format!(", so that Nav2 takes {default}"),
        };
        match taken(value, kind, self.four) {
            Taken::Well => {}
            Taken::Not(better) => {
                let what = match (braced || plain_name, value) {
                    (true, _) => format!("a variable is written as {{{inside}}}"),
                    (_, "") => format!("it is empty and has to be {}", called(kind)),
                    _ => format!("{value} is not {}", called(kind)),
                };
                let (outcome, what) = match self.four || needed {
                    true if self.four => (Outcome::Fails, what),
                    true => (Outcome::Fails, what + &without),
                    false => (Outcome::Ignored, what + &without),
                };
                self.found(worst(outcome), a.line, setting, what);
                let meant = meant.filter(|_| braced || plain_name).or(better);
                if let Some(meant) = meant {
                    self.revalue(&a.value, &meant);
                }
            }
            Taken::Part(read, better) => {
                let what = format!("Nav2 reads only {read} of {value}");
                self.found(worst(Outcome::Ignored), a.line, setting, what);
                if let Some(better) = better {
                    self.revalue(&a.value, &better);
                }
            }
        }
    }

    fn variable(
        &mut self,
        a: &Attribute,
        name: &str,
        setting: &str,
        port: &'static Port,
        tree: &Tree,
        kinds: &mut BTreeMap<String, (&'static str, usize)>,
    ) {
        let worst = |outcome| if tree.used { outcome } else { Outcome::Unused };
        let given = GIVEN.iter().find(|g| g.0 == name && tree.main);
        let given = given.map_or("", |g| g.1);
        let any = |kind: &str| ["", "Any", "AnyTypeAllowed"].contains(&kind);
        let before = kinds.get(name).copied();
        let before = before.or((!given.is_empty()).then_some((given, 0)));
        // A text can become something else, and not the other way round.
        if let Some((before, line)) = before {
            if before != "string" && !any(port.kind) && before != port.kind {
                let from = match line {
                    0 => "of the navigator".to_string(),
                    line => format!("in line {line}"),
                };
                let what = format!(
                    "{{{name}}} is {} {from}, and here {}",
                    called(before),
                    called(port.kind)
                );
                self.found(worst(Outcome::Fails), a.line, setting, what);
                return;
            }
        }
        let texts = before.is_some_and(|b| b.0 == "string") && port.kind != "string";
        if texts && port.direction == "out" && !any(port.kind) {
            let what = format!(
                "{{{name}}} is a text already, and a drive ends where this node writes {}",
                called(port.kind)
            );
            self.found(worst(Outcome::Fails), a.line, setting, what);
            return;
        }
        // Read when Nav2 loads the tree, before any node has written.
        let loads = ["topic_name", "service_name"].iter();
        let loads = loads.into_iter().any(|end| a.name.text.ends_with(end));
        if loads && tree.main && tree.whole && !name.starts_with('@') {
            let what = format!("{{{name}}} has no value yet when Nav2 loads the tree");
            self.found(worst(Outcome::Fails), a.line, setting, what);
            return;
        }
        if !any(port.kind) && !kinds.contains_key(name) {
            kinds.insert(name.to_string(), (port.kind, a.line));
        }
        let global = name.starts_with('@');
        if port.direction == "out" || global || tree.written.contains(name) {
            return;
        }
        // Not what is only for the nodes themselves.
        let texts = tree.written.iter().map(|n| &n[..]);
        let meant = near(name.trim(), texts.filter(|n| *n != "node"));
        let trimmed = Some(name.trim()).filter(|n| *n != name && tree.written.contains(*n));
        let what = format!("nothing in the tree writes {{{name}}}, nor does the navigator");
        let asked = self.robot.missing(&a.name.text);
        let (outcome, what) = match asked {
            Some(asked) => (Outcome::Fails, format!("{what}; {asked}")),
            None => (Outcome::Ignored, what),
        };
        match trimmed.or(meant) {
            Some(meant) => {
                let what = format!("{what}; it is {{{meant}}}");
                self.found(worst(outcome), a.line, setting, what);
                self.revalue(&a.value, &format!("{{{meant}}}"));
            }
            None if tree.whole && (loads || self.four && a.name.text.ends_with("_topic")) => {
                let what = format!("{what}, and ROS takes no name that is empty");
                self.found(worst(Outcome::Fails), a.line, setting, what);
            }
            None if tree.whole => self.found(worst(outcome), a.line, setting, what),
            None => {}
        }
    }

    fn subtree(&mut self, e: &Element, name: &str, tree: &Tree, trees: &[&Element]) {
        let worst = |outcome| if tree.used { outcome } else { Outcome::Unused };
        let Some(id) = e.get("ID") else {
            let what = "it needs an ID with the name of a tree";
            self.found(Outcome::Fails, e.line, &e.name.text, what);
            return;
        };
        let wanted = &id.value.text[..];
        let setting = format!("{} {wanted}", e.name.text);
        if self.four && self.nodes.contains_key(wanted) {
            let what = "this is a node, and not a tree";
            self.found(Outcome::Fails, id.line, &setting, what);
            return;
        }
        let plus = name == "SubTreePlus";
        for a in &e.attributes {
            let of = &a.name.text[..];
            let renamed = PORTS.iter().find(|p| p.0 == "SubTree" && p.1 == of);
            if let Some((_, _, new)) = renamed.filter(|_| self.four) {
                let what = format!("Nav2 has no such setting any more, it is {new}");
                self.found(
                    worst(Outcome::Ignored),
                    a.line,
                    &format!("SubTree {of}"),
                    what,
                );
                self.rename(vec![a.name.at.clone()], of, new);
            }
        }
        let shares = match (self.four, plus) {
            (true, _) => "_autoremap",
            (false, true) => "__autoremap",
            (false, false) => "__shared_blackboard",
        };
        let share = e.get(shares);
        if let Some(a) = share {
            let bad = taken(&a.value.text, "bool", true);
            if let Taken::Not(better) = bad {
                let what = format!("{} is not true or false", a.value.text);
                let setting = format!("{} {shares}", e.name.text);
                self.found(worst(Outcome::Fails), a.line, &setting, what);
                if let Some(better) = better {
                    self.revalue(&a.value, &better);
                }
                return;
            }
        }
        let target = trees.iter().rfind(|t| id_of(t) == Some(wanted));
        let Some(target) = target else {
            let ids = trees.iter().filter_map(|t| id_of(t));
            let meant = near(wanted, ids);
            if meant.is_none() && !tree.whole {
                return;
            }
            // Since Lyrical it can be in another file.
            if meant.is_none() && self.distro == "lyrical" {
                let what = "which has to be in a file of bt_search_directories";
                self.unchecked.push(format!("the tree {wanted}, {what}"));
                return;
            }
            let what = format!("there is no tree {wanted} in it");
            self.found(worst(Outcome::Fails), id.line, &setting, what);
            if let Some(meant) = meant {
                self.revalue(&id.value, meant);
            }
            return;
        };
        if yes(share.map(|a| &a.value.text[..])) {
            return;
        }
        let mut missing = Vec::new();
        self.keys(target, trees, &mut Vec::new(), &mut missing);
        // Variables have brackets, but not for the trees of version 3.
        let given = |key: &str| {
            let bare = !self.four && !plus;
            e.value(key).is_some_and(|v| v.contains('{') != bare)
        };
        if let Some((node, key)) = missing.iter().find(|(_, k)| !given(k)) {
            let what = format!(
                "{node} in it needs {{{key}}} of the navigator, which a subtree gets with {shares}=\"true\"",
            );
            self.found(worst(Outcome::Fails), e.line, &setting, what);
        }
    }

    /// What the nodes of a tree take from the navigator, with the nodes.
    fn keys<'t>(
        &self,
        tree: &'t Element,
        trees: &[&'t Element],
        seen: &mut Vec<&'t str>,
        all: &mut Vec<(&'static str, &'static str)>,
    ) {
        let mut below = Vec::new();
        walk(tree, &mut |e| {
            let name = named(e).map_or("", |n| &n.text[..]);
            if is_subtree(e) {
                let mut shares = PORTS.iter().filter(|p| p.0 == "SubTree");
                let shared = match self.four {
                    true => yes(e.value("_autoremap")),
                    false => shares.any(|p| yes(e.value(p.1))),
                };
                below.extend(e.value("ID").filter(|_| shared));
            } else if let Some((name, node)) = self.nodes.get_key_value(name) {
                all.extend(node.keys.iter().map(|k| (*name, *k)));
            }
        });
        for id in below {
            if !seen.contains(&id) {
                seen.push(id);
                if let Some(tree) = trees.iter().rfind(|t| id_of(t) == Some(id)) {
                    self.keys(tree, trees, seen, all);
                }
            }
        }
    }

    /// What is taken well, and means something else than with another version; and
    /// defaults that are other ones now.
    fn moved(&self, from: &Known) -> (Vec<(Finding, Edits)>, Vec<Moved>) {
        let mut own = Look {
            text: self.text,
            distro: self.distro,
            robot: self.robot,
            nodes: self.nodes,
            four: self.four,
            found: Vec::new(),
            names: 0,
            unchecked: Vec::new(),
        };
        let mut moved = Vec::new();
        let was = tables().iter().find(|(d, _)| *d == from.distro);
        let (Some((was, old)), Ok(root)) = (was, xml::read(self.text)) else {
            return (own.found, moved);
        };
        let grown = *was == "humble" && self.four;
        if grown && root.value("BTCPP_format") != Some("4") {
            let what = "Nav2 warns about files that do not say that they are of version 4";
            let setting = "root BTCPP_format";
            match root.get("BTCPP_format") {
                Some(format) => {
                    own.found(Outcome::Unused, format.line, setting, what);
                    own.revalue(&format.value, "4");
                }
                None => {
                    own.found(Outcome::Unused, root.line, setting, what);
                    let at = root.name.at.end;
                    let edit = (at..at, " BTCPP_format=\"4\"".to_string());
                    own.fix(Fix::Add("BTCPP_format=\"4\"".into()), vec![edit]);
                }
            }
        }
        let turned = "wrap_around";
        let has = |n: &Nodes| n["RoundRobin"].ports.contains_key(turned);
        let stops = has(self.nodes) && !has(old);
        walk(&root, &mut |e| {
            let Some(name) = named(e) else { return };
            if stops && name.text == "RoundRobin" && e.get(turned).is_none() {
                let what = "it does not start again after its last node any more, only with wrap_around=\"true\"";
                own.found(Outcome::Ignored, e.line, "RoundRobin wrap_around", what);
                let edit = (e.end()..e.end(), format!(" {turned}=\"true\""));
                own.fix(Fix::Add(format!("{turned}=\"true\"")), vec![edit]);
            }
            // Version 3 has the names of variables without brackets there, and so
            // they are texts now.
            if grown && e.name.text == "SubTree" {
                for a in &e.attributes {
                    let value = &a.value.text;
                    let of = &a.name.text[..];
                    if ["ID", "name"].contains(&of) || of.starts_with('_') || value.contains('{') {
                        continue;
                    }
                    let what = format!("{value} was a variable, and is a text now");
                    own.found(Outcome::Ignored, a.line, &format!("SubTree {of}"), what);
                    own.revalue(&a.value, &format!("{{{value}}}"));
                }
            }
            let renamed = RENAMED.iter().find(|r| r.0 == name.text).map(|r| r.1);
            let new = self.nodes.get(&name.text[..]);
            let new = new.or_else(|| self.nodes.get(renamed?));
            let (Some(new), Some(old)) = (new, old.get(&name.text[..])) else {
                return;
            };
            for (port, now) in &new.ports {
                let Some(before) = old.ports.get(port).map(|p| p.default) else {
                    continue;
                };
                let empty = before.is_empty() || now.default.is_empty();
                let same = match (before.parse::<f64>(), now.default.parse::<f64>()) {
                    (Ok(a), Ok(b)) => a == b,
                    _ => before == now.default,
                };
                let one = Moved {
                    setting: format!("{} {port}", name.text),
                    before: before.to_string(),
                    now: now.default.to_string(),
                };
                if !empty && !same && e.get(port).is_none() && !moved.contains(&one) {
                    moved.push(one);
                }
            }
        });
        (own.found, moved)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GOOD: &str = r#"<?xml version="1.0"?>
<!-- as it comes with Nav2 -->
<root BTCPP_format="4" main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <RecoveryNode number_of_retries="6" name="NavigateRecovery">
      <PipelineSequence name="NavigateWithReplanning">
        <PlannerSelector selected_planner="{selected_planner}" default_planner="GridBased" topic_name="planner_selector"/>
        <RateController hz="1.0">
          <ComputePathToPose goal="{goal}" path="{path}" planner_id="{selected_planner}"/>
        </RateController>
        <FollowPath path="{path}" controller_id="FollowPath"/>
      </PipelineSequence>
      <RoundRobin name="RecoveryActions">
        <ClearEntireCostmap name="Clear" service_name="local_costmap/clear_entirely_local_costmap"/>
        <Spin spin_dist="1.57"/>
        <Wait wait_duration="5.0"/>
        <Mine speed="fast"/>
      </RoundRobin>
    </RecoveryNode>
  </BehaviorTree>
</root>
"#;

    fn of(distro: &str) -> Known {
        Known::of(distro).unwrap()
    }

    fn found(distro: &str, text: &str) -> Vec<(Outcome, usize, String, String)> {
        let check = Check::parse(text, &of(distro)).unwrap();
        let each = check.findings.into_iter();
        each.map(|f| (f.outcome, f.line, f.setting, f.what))
            .collect()
    }

    /// A tree with only this in it, from line 3 on.
    fn tree(inside: &str) -> String {
        format!("<root BTCPP_format=\"4\" main_tree_to_execute=\"MainTree\">\n<BehaviorTree ID=\"MainTree\">\n{inside}\n</BehaviorTree>\n</root>\n")
    }

    fn fixed(distro: &str, text: &str) -> String {
        Check::correct(text, &of(distro)).unwrap().text
    }

    #[test]
    fn nothing_is_wrong_with_a_good_tree() {
        for distro in ["humble", "jazzy", "kilted", "lyrical"] {
            let check = Check::parse(GOOD, &of(distro)).unwrap();
            assert_eq!(check.findings, [], "{distro}");
            assert_eq!(check.unchecked, ["Mine"]);
            assert!(check.settings > 20);
        }
        let report = Check::parse(GOOD, &Known::default()).unwrap().to_string();
        assert!(
            report.contains("nodes and ports, compared with"),
            "{report}"
        );
        assert!(Check::parse("<robot name=\"a\"/>", &Known::default()).is_err());
    }

    #[test]
    fn mistakes_are_found_and_corrected() {
        for (old, new, setting, what) in [
            ("<Wait ", "<Wiat ", "Wiat", "it is Wait"),
            ("spin_dist", "spin_dst", "Spin spin_dst", "it is spin_dist"),
            ("hz=", "hhz=", "RateController hhz", "it is hz"),
            (
                " hz=\"1.0\"",
                " hz=\"+1.0\"",
                "RateController hz",
                "not a number",
            ),
            (
                "goal=\"{goal}\"",
                "goal=\"goal\"",
                "ComputePathToPose goal",
                "{goal}",
            ),
            (
                "goal=\"{goal}\"",
                "goal=\"{goal\"",
                "ComputePathToPose goal",
                "{goal}",
            ),
            (
                "e=\"MainTree\"",
                "e=\"MainTre\"",
                "root main_tree_to_execute",
                "no tree",
            ),
            (
                "goal=\"{goal}\"",
                "goal=\"{gaol}\"",
                "ComputePathToPose goal",
                "nothing",
            ),
            (
                "BTCPP_format",
                "BTCPP_fromat",
                "root BTCPP_fromat",
                "it is BTCPP_format",
            ),
        ] {
            let wrong = GOOD.replacen(old, new, 1);
            let found = found("jazzy", &wrong);
            assert_eq!(found.len(), 1, "{new}: {found:?}");
            assert_eq!(found[0].2, setting);
            assert!(found[0].3.contains(what), "{new}: {}", found[0].3);
            let line = GOOD[..GOOD.find(old).unwrap()].matches('\n').count() + 1;
            assert_eq!(found[0].1, line, "{new}");
            let text = fixed("jazzy", &wrong);
            assert_eq!(text, GOOD, "{new}");
        }
        // Both tags, and no others.
        let wrong = GOOD.replace("PipelineSequence", "PipelineSequnce");
        assert_eq!(fixed("lyrical", &wrong), GOOD);
    }

    #[test]
    fn what_stops_it_is_found() {
        for (distro, inside, what) in [
            ("jazzy", "<Wait><Wait/></Wait>", "takes no nodes"),
            ("jazzy", "<Sequence/>", "at least one node"),
            (
                "jazzy",
                "<RateController><Wait/><Wait/></RateController>",
                "one node",
            ),
            (
                "jazzy",
                "<RecoveryNode><Wait/></RecoveryNode>",
                "a drive ends",
            ),
            (
                "jazzy",
                "<ClearEntireCostmap/>",
                "is missing, and Nav2 does not",
            ),
            (
                "jazzy",
                "<Repeat><Wait/></Repeat>",
                "is missing, and a drive",
            ),
            ("jazzy", "<Wait ID=\"a\"/>", "cannot have an ID"),
            ("jazzy", "<Action/>", "needs an ID"),
            ("jazzy", "<Wait error_msg=\"{a}\"/>", "new in kilted"),
            ("kilted", "<ValidatePath/>", "it is IsPathValid"),
            (
                "jazzy",
                "<DriveOnHeading dist_to_travel=\"far\"/>",
                "far is not a number",
            ),
            ("jazzy", "<Wait _skipIf=\"a ==\"/>", "missing at the end"),
            ("humble", "<Wait _skipIf=\"true\"/>", "new in jazzy"),
            (
                "jazzy",
                "<ComputePathThroughPoses goals=\"{goal}\"/>",
                "a pose of the navigator",
            ),
            ("jazzy", "<SubTree ID=\"Other\"/>", "there is no tree Other"),
            ("jazzy", "<SubTree ID=\"MainTree\"/>", "it uses itself"),
            ("jazzy", "<Wait server_name=\"\"/>", "it is empty"),
            (
                "jazzy",
                "<IsBatteryLow min_battery=\"1\" battery_topic=\"a//b\"/>",
                "a//b is no name",
            ),
            (
                "jazzy",
                "<PlannerSelector topic_name=\"{a}\" default_planner=\"A\"/>",
                "no value yet when Nav2",
            ),
            (
                "lyrical",
                "<IsWithinPathTrackingBounds tracking_feedback=\"10\"/>",
                "10 is not what",
            ),
            (
                "jazzy",
                "<PlannerSelector topic_name=\"{goal\" default_planner=\"A\"/>",
                "{goal is no name",
            ),
            (
                "kilted",
                "<Sequence><Wait server_name=\"{a}\"/><Wait error_code_id=\"{a}\"/></Sequence>",
                "is a text already",
            ),
            ("jazzy", "<Wait/><Wait/>", "one node at its top, and not 2"),
            (
                "jazzy",
                "<Sequence><Wait/></Sequnce>",
                "</Sequnce> where <Sequence>",
            ),
        ] {
            let found = found(distro, &tree(inside));
            assert_eq!(found.len(), 1, "{inside}: {found:?}");
            assert_eq!(found[0].0, Outcome::Fails, "{inside}");
            assert!(found[0].3.contains(what), "{inside}: {}", found[0].3);
        }
    }

    #[test]
    fn what_nav2_says_nothing_about_is_found() {
        for (distro, inside, what) in [
            ("jazzy", "<Wait wait_duration=\"1,5\"/>", "only 1 of 1,5"),
            (
                "jazzy",
                "<Wait wait_duration=\"{pause}\"/>",
                "nothing in the tree writes",
            ),
            ("jazzy", "<Wait _skipif=\"true\"/>", "it is _skipIf"),
            (
                "jazzy",
                "<FollowPath controller_id=\"{a\"/>",
                "taken as a text",
            ),
            (
                "humble",
                "<Spin is_recovery=\"yes\"/>",
                "so that Nav2 takes true",
            ),
            ("humble", "<Wait><Wait/></Wait>", "takes no nodes"),
        ] {
            let found = found(distro, &tree(inside));
            assert_eq!(found.len(), 1, "{inside}: {found:?}");
            assert_eq!(found[0].0, Outcome::Ignored, "{inside}");
            assert!(found[0].3.contains(what), "{inside}: {}", found[0].3);
        }
        // Not if a script or another node writes it.
        for inside in [
            "<Sequence><Script code=\"pause := 1\"/><Wait wait_duration=\"{pause}\"/></Sequence>",
            "<Sequence><Mine out=\"{pause}\"/><Wait wait_duration=\"{pause}\"/></Sequence>",
            "<Wait wait_duration=\"1.5 s\"/>",
        ] {
            assert_eq!(found("jazzy", &tree(inside)), [], "{inside}");
        }
    }

    #[test]
    fn the_wrong_tree_is_not_used_in_silence() {
        let text = tree("<Wait/>").replace("ID=\"MainTree\"", "ID=\"Mine\"");
        for (distro, outcome) in [
            ("humble", Outcome::Fails),
            ("jazzy", Outcome::Ignored),
            ("kilted", Outcome::Ignored),
            ("lyrical", Outcome::Fails),
        ] {
            let found = found(distro, &text);
            assert_eq!(found.len(), 1);
            assert_eq!(found[0].0, outcome, "{distro}");
        }
        assert!(found("jazzy", &text)[0].3.contains("does not say so"));
        assert!(fixed("jazzy", &text).contains("main_tree_to_execute=\"Mine\""));
        // Lyrical has all trees that come with it.
        let text = text.replace("execute=\"MainTree", "execute=\"FollowPoint");
        assert_eq!(found("jazzy", &text)[0].0, Outcome::Fails);
        assert_eq!(found("lyrical", &text)[0].0, Outcome::Ignored);
    }

    #[test]
    fn subtrees_need_what_their_nodes_need() {
        let with = |attributes: &str| {
            let text = tree(&format!("<SubTree ID=\"Other\"{attributes}/>"));
            text.replace(
                "</root>",
                "<BehaviorTree ID=\"Other\"><Wait/></BehaviorTree></root>",
            )
        };
        let count = |distro: &str, attributes: &str| {
            let check = Check::parse(&with(attributes), &of(distro)).unwrap();
            check.count(Outcome::Fails)
        };
        assert_eq!(count("jazzy", ""), 1);
        assert_eq!(count("jazzy", " _autoremap=\"true\""), 0);
        assert_eq!(count("jazzy", " __shared_blackboard=\"true\""), 1);
        assert_eq!(count("humble", " __shared_blackboard=\"true\""), 0);
        assert_eq!(count("humble", " _autoremap=\"true\""), 1);
        let new = fixed("jazzy", &with(" __shared_blackboard=\"true\""));
        assert_eq!(new, with(" _autoremap=\"true\""));
        // Of trees that are not used only what Nav2 looks at.
        let unused = with("").replace("<SubTree ID=\"Other\"/>", "<Wait/>");
        let unused = unused.replace("><Wait/></B", "><Wait no=\"1\"/></B");
        assert_eq!(found("jazzy", &unused)[0].0, Outcome::Unused);
    }

    #[test]
    fn a_new_version_does_the_same_as_before() {
        let old = "<root main_tree_to_execute=\"MainTree\">\n<BehaviorTree ID=\"MainTree\">\n<SequenceStar>\n<IsPathValid path=\"{path}\"/>\n<RoundRobin><Wait/><SubTreePlus ID=\"B\" __autoremap=\"1\"/></RoundRobin>\n<FollowPath path=\"{path}\"/>\n<ComputePathToPose path=\"{path}\"/>\n</SequenceStar>\n</BehaviorTree>\n<BehaviorTree ID=\"B\"><Wait/></BehaviorTree>\n</root>\n";
        let (humble, lyrical) = (of("humble"), of("lyrical"));
        assert_eq!(found("humble", old), []);
        let upgrade = Check::upgrade(old, &humble, &lyrical).unwrap();
        let of = |setting: &str| {
            let mut all = upgrade.check.findings.iter();
            all.find(|f| f.setting == setting).unwrap().outcome
        };
        assert_eq!(of("SequenceStar"), Outcome::Fails);
        assert_eq!(of("IsPathValid"), Outcome::Fails);
        assert_eq!(of("RoundRobin wrap_around"), Outcome::Ignored);
        assert_eq!(of("root BTCPP_format"), Outcome::Unused);
        let new = Check::correct_from(old, Some(&humble), &lyrical).unwrap();
        assert_eq!(new.check.findings, []);
        assert_eq!(new.changes.len(), 6, "{:?}", new.changes);
        let expected = old
            .replace("<root", "<root BTCPP_format=\"4\"")
            .replace("SequenceStar", "SequenceWithMemory")
            .replace("IsPathValid", "ValidatePath")
            .replace("<RoundRobin", "<RoundRobin wrap_around=\"true\"")
            .replace("SubTreePlus", "SubTree")
            .replace("__autoremap", "_autoremap");
        assert_eq!(new.text, expected);
        // The names of variables had no brackets there.
        let bare = tree("<SubTree ID=\"B\" speed=\"fast\"/>").replace(
            "</root>",
            "<BehaviorTree ID=\"B\"><AlwaysSuccess/></BehaviorTree></root>",
        );
        let new = Check::correct_from(&bare, Some(&humble), &lyrical).unwrap();
        assert!(new.text.contains("speed=\"{fast}\""), "{}", new.text);
        // Defaults too.
        let moved = Check::upgrade(old, &Known::of("kilted").unwrap(), &lyrical);
        let moved = moved.unwrap().moved;
        assert!(moved.iter().any(|m| m.setting == "IsPathValid max_cost"));
    }

    #[test]
    fn numbers_as_nav2_reads_them() {
        let part = |a: &str, b: Option<&str>| Taken::Part(a.into(), b.map(String::from));
        for (value, kind, four, wanted) in [
            ("6", "int", true, Taken::Well),
            (" 6", "int", true, Taken::Not(Some("6".into()))),
            (" 6", "int", false, Taken::Well),
            ("6.0", "int", true, Taken::Well),
            ("6.5", "int", true, part("6", None)),
            ("1e2", "int", true, part("1", Some("100"))),
            ("99999999999", "int", true, Taken::Not(None)),
            ("-1", "unsigned int", true, Taken::Not(None)),
            ("100ms", "milliseconds", true, Taken::Well),
            ("-1.5e1", "double", true, Taken::Well),
            ("0.5m", "double", true, Taken::Well),
            ("1,5", "double", true, part("1", Some("1.5"))),
            ("", "double", true, Taken::Not(None)),
            ("inf", "double", true, Taken::Well),
            ("Yes", "bool", true, Taken::Not(Some("true".into()))),
            ("1;2;3", "int[]", true, Taken::Well),
            ("1; 2", "int[]", true, Taken::Not(Some("1;2".into()))),
            (
                "0;map;1;1;0;0;0;0;1",
                "geometry_msgs/PoseStamped",
                true,
                Taken::Well,
            ),
            ("1;1;0", "geometry_msgs/PoseStamped", true, Taken::Not(None)),
            (
                "success",
                "NodeStatus",
                true,
                Taken::Not(Some("SUCCESS".into())),
            ),
        ] {
            assert_eq!(taken(value, kind, four), wanted, "{value} as {kind}");
        }
    }

    #[test]
    fn libraries_with_nodes_are_known() {
        let yaml = "bt_navigator:\n  ros__parameters:\n    plugin_lib_names: [validate_path_action_bt_node, opennav_follow_action_bt_node]\n";
        assert!(found("jazzy", yaml)[0].3.contains("is new in lyrical"));
        assert!(found("lyrical", yaml)[0].3.contains("by itself"));
    }

    #[test]
    fn no_file_stops_the_check() {
        let known = Known::default();
        for end in (0..GOOD.len()).step_by(3) {
            let _ = Check::parse(&GOOD[..end], &known);
            let mut other = GOOD.to_string();
            other.remove(end);
            let _ = Check::correct(&other, &known);
        }
    }

    const ROBOT: &str = "planner_server:
  ros__parameters:
    planner_plugins: [GridBased, Smac]
controller_server:
  ros__parameters:
    controller_plugins: [FollowPath]
    goal_checker_plugins: [goal_checker, precise]
behavior_server:
  ros__parameters:
    behavior_plugins: [spin, wait]
";

    /// What is found with that robot, and the tree corrected.
    fn asked(inside: &str) -> (Vec<(Outcome, String)>, String) {
        let known = of("jazzy").with_parameters("r.yaml", ROBOT);
        let corrected = Check::correct(&tree(inside), &known).unwrap();
        let check = Check::parse(&tree(inside), &known).unwrap();
        let all = check.findings.into_iter();
        let all = all.map(|f| (f.outcome, format!("{}: {}", f.setting, f.what)));
        (all.collect(), corrected.text)
    }

    #[test]
    fn a_tree_can_only_ask_for_what_the_robot_has() {
        let path = r#"<ComputePathToPose goal="{goal}" path="{path}""#;
        let follow = format!(r#"<Sequence>{path} planner_id="Smac"/><FollowPath path="{{path}}""#);
        for (inside, what, corrected) in [
            (
                format!(r#"{path} planner_id="Gridbased"/>"#),
                "planner_server has no planner Gridbased, only GridBased, Smac (r.yaml line 3)",
                Some("\"GridBased\""),
            ),
            (
                format!(r#"{path} planner_id="Nav"/>"#),
                "no planner Nav,",
                None,
            ),
            (format!("{path}/>"), "it has to say which planner", None),
            (
                format!(r#"{path} planner_id="{{which}}"/>"#),
                "writes {which}, nor does the navigator; it has to say which planner",
                None,
            ),
            (
                format!(r#"{follow} controller_id="RPP" goal_checker_id="precise"/></Sequence>"#),
                "no controller RPP, only FollowPath (r.yaml line 6)",
                None,
            ),
            (
                format!("{follow}/></Sequence>"),
                "FollowPath goal_checker_id: it has to say which goal checker",
                None,
            ),
            (
                "<BackUp/>".into(),
                "no behavior backup, only spin, wait",
                None,
            ),
            (
                r#"<Spin server_name="spinn"/>"#.into(),
                "no behavior spinn",
                Some("\"spin\""),
            ),
        ] {
            let (all, text) = asked(&inside);
            assert!(
                all.len() == 1 && all[0].0 == Outcome::Fails,
                "{inside} {all:?}"
            );
            assert!(all[0].1.contains(what), "{all:?}");
            match corrected {
                Some(right) => assert!(text.contains(right), "{text}"),
                None => assert_eq!(text, tree(&inside)),
            }
        }
        for right in [
            format!(r#"{path} planner_id="Smac"/>"#),
            // There is only one controller, and nothing about smoothers.
            format!(r#"{follow} goal_checker_id="precise"/></Sequence>"#),
            r#"<SmoothPath unsmoothed_path="{path}" smoothed_path="{p}" smoother_id="x"/>"#.into(),
            r#"<Spin server_name="my_own_server"/>"#.into(),
        ] {
            let (all, _) = asked(&right);
            assert!(
                all.iter()
                    .all(|f| f.0 == Outcome::Ignored || f.0 == Outcome::Unused),
                "{right} {all:?}"
            );
        }
    }

    #[test]
    fn a_selector_needs_something_to_start_with() {
        let node = |more: &str| {
            tree(&format!(
                r#"<PlannerSelector selected_planner="{{p}}" topic_name="t" {more}/>"#
            ))
        };
        let all = found("jazzy", &node(""));
        assert!(all.len() == 1 && all[0].0 == Outcome::Unused, "{all:?}");
        assert!(all[0].3.contains("unless a message on its topic"));
        assert!(found("jazzy", &node(r#"default_planner="A""#)).is_empty());
    }

    #[test]
    fn one_of_several_robots_is_enough() {
        let ask = |name: &str, known: &Known| {
            let inside = format!(
                r#"<ComputePathToPose goal="{{goal}}" path="{{path}}" planner_id="{name}"/>"#
            );
            Check::parse(&tree(&inside), known).unwrap().findings.len()
        };
        let with = |known: Known, file: &str, list: &str| {
            let yaml = format!("/bot/planner_server:\n  ros__parameters:\n    {list}\n");
            known.with_parameters(file, &yaml)
        };
        let two = with(of("jazzy"), "a.yaml", "planner_plugins: [A, B]");
        let two = with(two, "b.yaml", "planner_plugins: [C]");
        assert_eq!(
            [
                ask("A", &two),
                ask("C", &two),
                ask("D", &two),
                ask("", &two)
            ],
            [0, 0, 1, 0]
        );
        // The same file again replaces what it said.
        let again = with(two.clone(), "b.yaml", "planner_plugins: [D]");
        assert_eq!([ask("C", &again), ask("D", &again)], [1, 0]);
        // Filled in at launch; and the default if there is no list.
        let later = with(two, "c.yaml", "planner_plugins: $(var planners)");
        assert_eq!(ask("D", &later), 0);
        let default = with(of("jazzy"), "a.yaml", "expected_planner_frequency: 1.0");
        assert_eq!([ask("GridBased", &default), ask("D", &default)], [0, 1]);
    }

    #[test]
    fn costmaps_have_services_with_their_names() {
        let clear = |service: &str| {
            tree(&format!(
                r#"<ClearEntireCostmap service_name="{service}"/>"#
            ))
        };
        let wrong = clear("bot/local_costmap/clear_entire_local_costmap");
        let all = found("jazzy", &wrong);
        assert!(all.len() == 1 && all[0].0 == Outcome::Fails, "{all:?}");
        let corrected = Check::correct(&wrong, &of("jazzy")).unwrap();
        assert_eq!(
            corrected.text,
            clear("bot/local_costmap/clear_entirely_local_costmap")
        );
        for other in [
            "global_costmap/clear_entirely_global_costmap",
            "mine/clear_it",
        ] {
            assert!(found("jazzy", &clear(other)).is_empty());
        }
    }
}
