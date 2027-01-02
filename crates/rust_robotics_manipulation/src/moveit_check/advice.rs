//! Settings that MoveIt takes as they are, and that make trouble once the arm moves.

use std::collections::{BTreeMap, HashSet};
use std::f64::consts::TAU;
use std::fmt;

use super::yaml::Node;
use super::{join, open, Check, Config, Corrected, Finding, Fix, Part, Severity};
use crate::moveit::leads;
use crate::robot_model::{Joint, JointType};

/// Something to set otherwise, which was measured. Prints as a few lines.
///
/// Nothing is wrong with the files: see [`Check::findings`] for that.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Advice {
    pub part: Part,
    /// From 1. The first one if the setting is not in the file.
    pub line: usize,
    /// Such as `arm.longest_valid_segment_fraction`.
    pub setting: String,
    /// What comes of it.
    pub what: String,
    /// What was seen with MoveIt 2.12.4, before and after.
    pub seen: String,
    /// What to write instead; see [`Config::take_advice`]. Empty if that is for somebody
    /// who knows the arm and what it is for.
    pub changes: Vec<(String, String)>,
    fix: Option<Fix>,
}

impl fmt::Display for Advice {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.setting, self.what)?;
        if let Some(better) = self.better() {
            write!(f, "\n    better: {better}")?;
        }
        write!(f, "\n    measured: {}", self.seen)
    }
}

impl Advice {
    /// The [`changes`](Self::changes) as a text, if there are any.
    pub fn better(&self) -> Option<String> {
        let all = self.changes.iter().map(|(s, v)| format!("{s}: {v}"));
        let all: Vec<String> = all.collect();
        (!all.is_empty()).then(|| all.join(", "))
    }
}

impl Config {
    /// The files with the [advice](Check::advice) taken, where that says what to write, after
    /// all was put right as by [`Config::correct`].
    ///
    /// The arm moves in another way then, so look at the changes.
    pub fn take_advice(&self) -> Corrected {
        let mut now = self.correct();
        let mut passed: Vec<Advice> = Vec::new();
        loop {
            let open = |a: &&Advice| a.fix.is_some() && !passed.contains(a);
            let Some(next) = now.check.advice.iter().find(open).cloned() else {
                return now;
            };
            let finding = Finding {
                severity: Severity::Note,
                part: next.part,
                line: next.line,
                setting: next.setting.clone(),
                what: String::new(),
                fix: next.fix.clone(),
            };
            let better = now.with(&finding, self);
            let less = better.check.advice.len() < now.check.advice.len();
            let (before, after) = (now.check.bad(), better.check.bad());
            match less && after.0 <= before.0 && after.1 <= before.1 {
                true => now = better,
                false => passed.push(next),
            }
        }
    }
}

/// How far the joints may turn together between two looks for collisions, and how far is
/// good \[rad\].
const FAR: f64 = 0.1;
const NEAR: f64 = 0.035;

/// Without a `projection_evaluator`, these end MoveIt or find nothing.
const PROJECTING: [&str; 7] = [
    "KPIECE", "BKPIECE", "LBKPIECE", "SBL", "PDST", "ProjEST", "STRIDE",
];
/// These look for better ways as long as they may.
const ENDLESS: [&str; 5] = [
    "RRTstar",
    "PRMstar",
    "LazyPRMstar",
    "SPARStwo",
    "AnytimePathShortening",
];

/// The nearest of 1, 2 and 5 with zeros.
fn round(value: f64) -> f64 {
    let digit = 10f64.powf(value.log10().floor());
    let each = [1.0, 2.0, 5.0, 10.0].map(|n| n * digit);
    let far = |v: &f64| (v / value).ln().abs();
    let nearest = each.into_iter().min_by(|a, b| far(a).total_cmp(&far(b)));
    nearest.unwrap_or(value)
}

fn written(value: f64) -> String {
    let text = format!("{value:.6}");
    text.trim_end_matches('0').to_owned()
}

/// A group of joints that make up an arm.
struct Arm<'a> {
    name: &'a str,
    joints: Vec<&'a Joint>,
}

pub(super) fn all(config: &Config, roots: &BTreeMap<Part, Node>) -> Vec<Advice> {
    let arms: Vec<Arm> = (config.srdf.groups.iter())
        .map(|group| {
            let all = config
                .srdf
                .joints_of(group, &config.model, &mut HashSet::new());
            let passive = &config.srdf.passive_joints;
            let own = |j: &&Joint| leads(j) && !passive.contains(&j.name);
            let mut joints: Vec<&Joint> = Vec::new();
            for joint in all.into_iter().flatten().filter(own) {
                if !joints.iter().any(|j| j.name == joint.name) {
                    joints.push(joint);
                }
            }
            // From the base on.
            joints.reverse();
            let name = &group.name[..];
            Arm { name, joints }
        })
        .filter(|arm| arm.joints.len() >= 4)
        .collect();
    let limits = roots.get(&Part::JointLimits);
    let mut all = Vec::new();
    if let Some(root) = limits {
        all.extend(speed(root));
        all.extend(turns(root, &arms));
    }
    let file = config.files.get(Part::Ompl);
    if let (Some(root), Some(file)) = (roots.get(&Part::Ompl), file) {
        all.extend(looks(root, limits, &arms, &file.text));
        for arm in &arms {
            all.extend(planner(root, arm));
        }
    }
    all.sort_by_key(|a| (a.part, a.line));
    all
}

/// Lowest and highest position, with what `joint_limits.yaml` says.
fn range(joint: &Joint, limits: Option<&Node>) -> f64 {
    let own = limits.and_then(|root| root.get("joint_limits")?.get(&joint.name));
    let given = |name: &str| own.and_then(|node| node.get(name)?.number());
    let of = joint.limits.as_ref();
    let most = match joint.joint_type {
        JointType::Continuous => TAU,
        _ => f64::INFINITY,
    };
    let lower = given("min_position").or(of.map(|l| l.lower));
    let upper = given("max_position").or(of.map(|l| l.upper));
    match (joint.joint_type, lower, upper) {
        (JointType::Continuous, ..) => TAU,
        (_, Some(lower), Some(upper)) => (upper - lower).clamp(0.0, most),
        _ => 0.0,
    }
}

/// Programs and RViz ask for a tenth of the speed if nobody says more.
fn speed(root: &Node) -> Option<Advice> {
    const NAMES: [&str; 2] = [
        "default_velocity_scaling_factor",
        "default_acceleration_scaling_factor",
    ];
    let entries = NAMES.map(|name| root.entry(name));
    let slow = entries.iter().flatten().find(|(_, value)| {
        let value = value.number();
        value.is_some_and(|v| v > 0.0 && v <= 0.1)
    });
    let missing = NAMES.iter().zip(&entries).find(|(_, e)| e.is_none());
    let (line, setting, why) = match (slow, missing) {
        (Some((key, _)), _) => (key.place.line, key.text.clone(), "with this"),
        (None, Some((name, _))) => (
            1,
            (*name).to_owned(),
            "is not there, which counts as 0.1, so that",
        ),
        _ => return None,
    };
    Some(Advice {
        part: Part::JointLimits,
        line,
        setting,
        what: format!("{why} a program that does not ask for a speed itself, by setMaxVelocityScalingFactor and setMaxAccelerationScalingFactor, moves the arm at a tenth of its limits. Higher values make it faster everywhere, so try them with care"),
        seen: "into and out of a shelf, a motion took 15 s with 0.1 and 3.3 s with 1.0 for both (Panda); 16 s and 2.3 s (UR5e)".into(),
        changes: Vec::new(),
        fix: None,
    })
}

/// Joints that can be turned round more than once, and by far.
fn turns(root: &Node, arms: &[Arm]) -> Option<Advice> {
    let mut wide: Vec<String> = Vec::new();
    for joint in arms.iter().flat_map(|arm| &arm.joints) {
        let more = joint.joint_type == JointType::Revolute && range(joint, Some(root)) > 1.5 * TAU;
        if more && !wide.contains(&joint.name) {
            wide.push(joint.name.clone());
        }
    }
    if wide.len() < 2 {
        return None;
    }
    let own = root.get("joint_limits").into_iter().flat_map(Node::map);
    let line = own.map(|(key, _)| key).find(|key| wide.contains(&key.text));
    Some(Advice {
        part: Part::JointLimits,
        line: line.map_or(1, |key| key.place.line),
        setting: "joint_limits".into(),
        what: format!("{} can turn more than once round, so that the same pose is in the search many times, and plans fail more often. If the arm does not need that, min_position: -3.1416 and max_position: 3.1416 help. That is no help for paths that keep the tool upright, and the arm has to be within them to start", join(&wide)),
        seen: "of 80 plans each, UR5e: 68 found, 79 with that, where nothing is in the way; shelf 58 and 73; between rods 25 and 39; around boxes 71 and 77; with the tool upright 72 and 58".into(),
        changes: Vec::new(),
        fix: None,
    })
}

/// How often the planner looks for collisions.
fn looks(root: &Node, limits: Option<&Node>, arms: &[Arm], text: &str) -> Option<Advice> {
    const NAME: &str = "longest_valid_segment_fraction";
    let mut changes = Vec::new();
    let mut edits = Vec::new();
    let mut lines = Vec::new();
    let mut widest: f64 = 0.0;
    for arm in arms {
        let extent: f64 = arm.joints.iter().map(|j| range(j, limits)).sum();
        let group = root.entry(arm.name);
        let map = group.map(|(_, node)| node);
        let given = map.and_then(|node| node.entry(NAME));
        // Something else says it, or nothing that could be read.
        if map.is_some_and(|node| !node.is_map())
            || given.is_some_and(|(_, v)| v.number().map_or(true, |v| v >= 1.0))
        {
            continue;
        }
        let share = given.and_then(|(_, v)| v.number()).unwrap_or(0.01);
        let most = map.and_then(|node| node.get("maximum_waypoint_distance")?.number());
        let step = (share * extent).min(most.filter(|&m| m > 0.0).unwrap_or(f64::INFINITY));
        if extent <= 0.0 || step <= FAR {
            continue;
        }
        let better = written(round(NEAR / extent));
        let edit = match (given, group) {
            (Some((_, value)), _) => Fix::value(value, &better).map(|fix| fix.edits),
            (None, Some((_, node))) => {
                let first = node.map().first().map(|(key, _)| key.place.at.clone());
                let first = first.filter(|at| !at.is_empty());
                first.and_then(|at| {
                    let start = text[..at.start].rfind('\n').map_or(0, |k| k + 1);
                    let indent = &text[start..at.start];
                    let simple = indent.chars().all(|c| c == ' ');
                    let new = format!("{NAME}: {better}\n{indent}");
                    simple.then(|| vec![(at.start..at.start, new)])
                })
            }
            (None, None) => {
                let gap = if text.ends_with('\n') || text.is_empty() {
                    ""
                } else {
                    "\n"
                };
                let new = format!("{gap}{}:\n  {NAME}: {better}\n", arm.name);
                Some(vec![(text.len()..text.len(), new)])
            }
        };
        let Some(edit) = edit.filter(|_| !open(arm.name)) else {
            continue;
        };
        widest = widest.max(step);
        edits.extend(edit);
        let key = given.or(group).map(|(key, _)| key.place.line);
        lines.push(key.unwrap_or(1));
        changes.push((format!("{}.{NAME}", arm.name), better));
    }
    let setting = changes.first()?.0.clone();
    let to: Vec<String> = changes.iter().map(|(s, v)| format!("{s}: {v}")).collect();
    Some(Advice {
        part: Part::Ompl,
        line: lines[0],
        setting,
        what: format!("the planner looks for collisions only after every {:.0} degrees that the joints turn together, and steps over what is thin. Some of these plans are refused in the end, others go through things and MoveIt says that they are good", widest.to_degrees()),
        seen: "into and out of a shelf with boards of 2 cm, 47 of 80 plans were good for MoveIt and 19 of these went through it (Panda); with 0.001 79 and 3, which only grazed it. Between rods of 1 cm 43 and 15, then 77 and 5; UR5e there 25 and 5, then 55 and 3. The search takes 0.1 s longer, and up to 0.4 s between the rods".into(),
        changes,
        fix: Some(Fix {
            from: String::new(),
            to: to.join(", "),
            edits,
        }),
    })
}

/// The planner that is taken if nobody asks for another one.
fn planner(root: &Node, arm: &Arm) -> Option<Advice> {
    let (_, group) = root.entry(arm.name)?;
    let (key, chosen) = group.entry("default_planner_config")?;
    let name = chosen.text().filter(|name| !open(name))?;
    let configs = root.get("planner_configs").filter(|c| c.is_map());
    let of = |name: &str| match configs {
        Some(all) => {
            let kind = all.get(name)?.get("type")?.text()?;
            Some(kind.trim_start_matches("geometric::").to_owned())
        }
        // Then it is one of those that MoveIt brings.
        None => Some(name.trim_end_matches("kConfigDefault").to_owned()),
    };
    let kind = of(name)?;
    let setting = format!("{}.default_planner_config", arm.name);
    let line = key.place.line;
    if PROJECTING.contains(&&kind[..]) && group.get("projection_evaluator").is_none() {
        let joints = format!("joints({},{})", arm.joints[0].name, arm.joints[1].name);
        let fix = (!key.place.at.is_empty()).then(|| Fix {
            from: String::new(),
            to: format!("projection_evaluator: {joints}"),
            edits: vec![(
                key.place.at.start..key.place.at.start,
                format!("projection_evaluator: {joints}\u{0}"),
            )],
        });
        let change = (format!("{}.projection_evaluator", arm.name), joints);
        return Some(Advice {
            part: Part::Ompl,
            line,
            setting,
            what: format!("{kind} needs a projection_evaluator, which is not there: MoveIt finds no way with it, or ends"),
            seen: "none of 7 such planners made one plan, with a Panda and a UR5e, and most ended MoveIt; with it, 16 to 17 of 20 plans on the Panda".into(),
            changes: fix.iter().map(|_| change.clone()).collect(),
            fix,
        });
    }
    let config = configs.and_then(|all| all.get(name));
    let stops = [config, Some(group)].into_iter().flatten().any(|node| {
        ["termination_condition", "optimization_objective"]
            .iter()
            .any(|name| node.get(name).is_some())
    });
    if ENDLESS.contains(&&kind[..]) && !stops {
        let listed = group.get("planner_configs").map(Node::words);
        let listed = listed.into_iter().flatten().map(|word| word.text);
        let quick = listed
            .into_iter()
            .find(|n| of(n).as_deref() == Some("RRTConnect"));
        let fix = quick.as_deref().and_then(|name| Fix::value(chosen, name));
        return Some(Advice {
            part: Part::Ompl,
            line,
            setting: setting.clone(),
            what: format!("{kind} searches for all of the time that it is given, 5 s if nobody says otherwise, also if it has a way at once"),
            seen: "every plan took 5 s, with a Panda and a UR5e, and 0.02 s with RRTConnect; the motions were hardly shorter, 1.95 s and 2.2 s (Panda) and 1.1 s with both (UR5e)".into(),
            changes: fix.iter().map(|f| (setting.clone(), f.to.clone())).collect(),
            fix,
        });
    }
    None
}

impl Check {
    pub(super) fn advised(mut self, config: &Config, roots: &BTreeMap<Part, Node>) -> Self {
        self.advice = all(config, roots);
        self
    }
}
