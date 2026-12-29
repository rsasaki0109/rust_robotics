//! `ompl_planning.yaml`.

use std::collections::BTreeSet;

use super::yaml::{Kind, Node, Word};
use super::{names, near, of, open, Fix, Looker, Others, Severity, Wrong, NO_START};

const TIMES: &str = "default_planning_response_adapters/AddTimeOptimalParameterization";

/// What `move_group` itself reads of a group or of the settings of a planner.
const OF_GROUP: [&str; 12] = [
    "projection_evaluator",
    "longest_valid_segment_fraction",
    "maximum_waypoint_distance",
    "enforce_joint_model_state_space",
    "enforce_constrained_state_space",
    "optimization_objective",
    "termination_condition",
    "simplify_solutions",
    "multi_query_planning_enabled",
    "planner_data_path",
    "load_planner_data",
    "store_planner_data",
];

/// The adapters up to ROS 2 Iron and what took their place, for requests and responses.
const OLD: [(&str, Option<&str>, Option<&str>); 8] = [
    (
        "ResolveConstraintFrames",
        Some("ResolveConstraintFrames"),
        None,
    ),
    ("FixWorkspaceBounds", Some("ValidateWorkspaceBounds"), None),
    ("FixStartStateBounds", Some("CheckStartStateBounds"), None),
    (
        "FixStartStateCollision",
        Some("CheckStartStateCollision"),
        None,
    ),
    ("FixStartStatePathConstraints", None, None),
    ("Empty", None, None),
    (
        "AddTimeOptimalParameterization",
        None,
        Some("AddTimeOptimalParameterization"),
    ),
    (
        "AddRuckigTrajectorySmoothing",
        None,
        Some("AddRuckigTrajectorySmoothing"),
    ),
];

/// What takes the place of old adapters, if all are known: those for requests and those
/// for responses.
fn renewed<'a>(old: impl Iterator<Item = &'a str>) -> Option<(Vec<String>, Vec<String>)> {
    let (mut requests, mut responses) = (Vec::new(), Vec::new());
    for name in old {
        let short = name.strip_prefix("default_planner_request_adapters/")?;
        let (_, request, response) = OLD.iter().find(|(old, ..)| *old == short)?;
        requests.extend(request.map(|n| format!("default_planning_request_adapters/{n}")));
        responses.extend(response.map(|n| format!("default_planning_response_adapters/{n}")));
    }
    // It smooths a motion that has its times.
    responses.sort_by_key(|name| name != TIMES);
    for more in ["ValidateSolution", "DisplayMotionPath"] {
        responses.push(format!("default_planning_response_adapters/{more}"));
    }
    Some((requests, responses))
}

impl Looker<'_> {
    /// Whether motions get their times from MoveIt's own adapter, which needs limits.
    pub(super) fn times(&self, root: &Node) -> bool {
        match root.get("response_adapters") {
            Some(all) => all.words().iter().any(|word| word.text == TIMES),
            None => true,
        }
    }

    /// In the launch file, too, so that it may be right without the file.
    fn launched(&self, name: &str) -> bool {
        self.launch.contains(name)
    }

    pub(super) fn ompl(&mut self, root: &Node) {
        self.nothing("", root);
        const TOP: [&str; 15] = [
            "planning_plugins",
            "request_adapters",
            "response_adapters",
            "planner_configs",
            "progress_topic",
            "default_workspace_bounds",
            "fix_start_state",
            "display_contacts_topic",
            "display_path_topic",
            "capabilities",
            "disable_capabilities",
            "totg",
            "path_tolerance",
            "resample_dt",
            "min_angle_change",
        ];
        const GONE: [&str; 6] = [
            "planning_plugin",
            "start_state_max_bounds_error",
            "start_state_max_dt",
            "jiggle_fraction",
            "max_sampling_attempts",
            "default_planner_config",
        ];
        let groups: Vec<&str> = self.srdf.groups.iter().map(|g| &g.name[..]).collect();
        // Those that could be groups are looked at below.
        let plain = Node {
            place: root.place.clone(),
            value: super::yaml::Content::Map(
                (root.map().iter())
                    .filter(|(key, value)| {
                        let group = near(&key.text, groups.iter().copied()).is_some();
                        !group && (!value.is_map() || near(&key.text, TOP.into_iter()).is_some())
                    })
                    .cloned()
                    .collect(),
            ),
        };
        let known: Vec<&str> = TOP.into_iter().chain(GONE).collect();
        let needed = ["response_adapters"];
        self.names("", &plain, &known, &needed, Others::Fine);

        self.plugins(root);
        self.adapters(root);
        for name in &GONE[1..5] {
            if let Some((key, _)) = root.entry(name) {
                let what = "MoveIt does not read this any more";
                self.found(Severity::Warning, key.place.line, *name, what, None);
            }
        }

        let configs = root.entry("planner_configs").map(|(_, value)| value);
        let planners = of("ompl");
        for (key, config) in configs.map_or(&[][..], Node::map) {
            let at = format!("planner_configs.{}.", key.text);
            let what = "it cannot be used";
            let kind = config.get("type").and_then(Node::text);
            let Some(kind) = kind else {
                if near_in(config, "type").is_none() {
                    let what = format!("has no type, so that {what}");
                    let setting = &at[..at.len() - 1];
                    self.found(Severity::Warning, key.place.line, setting, what, None);
                }
                self.names(&at, config, &["type"], &[], Others::Fine);
                continue;
            };
            if !planners.iter().any(|(name, _)| *name == kind) {
                if let Some(meant) = near(kind, planners.iter().map(|(name, _)| *name)) {
                    let value = config.get("type").expect("it was there");
                    let what = format!("there is no planner {kind}: {what}");
                    let fix = Fix::value(value, meant);
                    let setting = format!("{at}type");
                    self.found(Severity::Warning, value.place.line, setting, what, fix);
                }
                continue;
            }
            let own = names().filter(|(owner, ..)| *owner == kind);
            let known: Vec<&str> = (own.map(|(_, name, _)| name))
                .chain(["type"])
                .chain(OF_GROUP)
                .collect();
            let what = "this planner has no such setting";
            self.names(&at, config, &known, &[], Others::Useless(what));
        }

        let given: BTreeSet<&str> = configs
            .map_or(&[][..], Node::map)
            .iter()
            .map(|(key, _)| &key.text[..])
            .collect();
        let is_group = |(key, value): &&(Word, Node)| {
            let named = |name: &&str| *name == key.text;
            let known = groups.iter().any(&named);
            let settings = ["planner_configs", "default_planner_config"];
            value.is_map()
                && !TOP.iter().any(named)
                && (known
                    || near(&key.text, groups.iter().copied()).is_some()
                    || settings.iter().any(|name| value.get(name).is_some()))
        };
        let entries: Vec<(Word, Node)> = root.map().iter().filter(is_group).cloned().collect();
        for (key, group) in self.group_names(&entries, "its settings have no effect") {
            let at = format!("{}.", key.text);
            let known: Vec<&str> = OF_GROUP
                .into_iter()
                .chain(["planner_configs", "default_planner_config"])
                .collect();
            self.names(
                &at,
                group,
                &known,
                &[],
                Others::Useless("nothing reads this name"),
            );
            if let Some(list) = group.get("planner_configs") {
                self.kind(&format!("{at}planner_configs"), list, "strings", NO_START);
                for word in list.words() {
                    self.config(&format!("{at}planner_configs"), &word, &given);
                }
            }
            if let Some(one) = group.get("default_planner_config") {
                if let Some(text) = one.text() {
                    let word = Word {
                        text: text.to_owned(),
                        place: one.place.clone(),
                    };
                    self.config(&format!("{at}default_planner_config"), &word, &given);
                }
            }
            if let Some(share) = group.get("longest_valid_segment_fraction") {
                let wrong = Wrong::Only("MoveIt leaves it out");
                let setting = format!("{at}longest_valid_segment_fraction");
                let much = share.text().and_then(|t| t.parse::<f64>().ok());
                if much.is_some_and(|much| much >= 1.0) {
                    // Left out as a whole number, and worse with a point.
                    let what = "has to be far below 1, such as 0.01: with 1.0 MoveIt looks for collisions at the ends of a motion only, and leaves a number without a point out";
                    self.found(Severity::Warning, share.place.line, setting, what, None);
                } else {
                    self.kind(&setting, share, "double", wrong);
                }
            }
            if let Some(value) = group.get("projection_evaluator") {
                let text = value.text().unwrap_or_default();
                let inside = text
                    .strip_prefix("joints(")
                    .and_then(|t| t.strip_suffix(')'));
                for name in inside.into_iter().flat_map(|t| t.split(',')) {
                    let name = name.trim();
                    if self.model.joint(name).is_none() && !open(name) {
                        let what =
                            format!("the robot has no joint {name}: MoveIt leaves the setting out");
                        let setting = format!("{at}projection_evaluator");
                        self.found(Severity::Warning, value.place.line, setting, what, None);
                    }
                }
            }
        }
    }

    /// The name of settings for a planner.
    fn config(&mut self, setting: &str, word: &Word, given: &BTreeSet<&str>) {
        // Without any, those of MoveIt are taken.
        if given.is_empty() || given.contains(&word.text[..]) {
            return;
        }
        let fix = near(&word.text, given.iter().copied()).and_then(|meant| Fix::word(word, meant));
        let what = format!(
            "there is no {} in planner_configs, so that it cannot be used",
            word.text
        );
        self.found(Severity::Warning, word.place.line, setting, what, fix);
    }

    fn plugins(&mut self, root: &Node) {
        const NAME: &str = "planning_plugins";
        match (root.entry(NAME), root.entry("planning_plugin")) {
            (Some((_, value)), _) => {
                self.kind(NAME, value, "strings", NO_START);
                for item in value.list() {
                    self.plugin(
                        NAME,
                        item,
                        "planner",
                        "move_group ends right after its start",
                    );
                }
            }
            (None, Some((key, value))) => {
                if self.launched(NAME) {
                    return;
                }
                let text = value.text().unwrap_or_default();
                let fix = Fix::word(key, NAME)
                    .zip(Fix::value(value, &format!("[{text}]")))
                    .map(|(name, value)| name.and(Some(value)));
                let what = "is planning_plugins since ROS 2 Jazzy, and a list: move_group ends right after its start";
                self.found(
                    Severity::Error,
                    key.place.line,
                    "planning_plugin",
                    what,
                    fix,
                );
            }
            // The launch files of some packages add them.
            (None, None) if self.launched("planning_plugin") && !self.launched(NAME) => {
                let what = "the launch files give planning_plugin and adapters as they were before ROS 2 Jazzy, with which move_group ends right after its start: planning_plugins, request_adapters and response_adapters have to be lists";
                self.found(Severity::Error, 1, "", what, None);
            }
            (None, None) => {
                if !self.launched("planning_plugin") && near_in(root, NAME).is_none() {
                    let what = "there are no planning_plugins, without which move_group ends right after its start: [ompl_interface/OMPLPlanner]";
                    self.found(Severity::Error, 1, "", what, None);
                }
            }
        }
    }

    fn adapters(&mut self, root: &Node) {
        const REQUESTS: &str = "request_adapters";
        const RESPONSES: &str = "response_adapters";
        let requests = root.entry(REQUESTS);
        let responses = root.entry(RESPONSES);
        // Said of the plugin.
        let mut told = self.launched("planning_plugin") && !self.launched("planning_plugins");
        if let Some((key, value)) = requests {
            let old: Vec<&str> = match value.text() {
                Some(text) => text.split_whitespace().collect(),
                None => value.list().iter().filter_map(Node::text).collect(),
            };
            let is_old = |name: &&str| name.starts_with("default_planner_request_adapters/");
            if value.kind() == Kind::Text || old.iter().any(is_old) {
                let mut new = renewed(old.iter().copied());
                if let (Some((_, more)), Some(_)) = (&mut new, responses) {
                    more.clear();
                }
                let fix = new.and_then(|(requests, responses)| {
                    let list = |name: &str, all: &[String]| {
                        let items = all.iter().map(|item| format!("\n  - {item}"));
                        format!("{name}:{}", items.collect::<String>())
                    };
                    let mut lines = list(REQUESTS, &requests);
                    if !responses.is_empty() {
                        lines += &format!("\n{}", list(RESPONSES, &responses));
                    }
                    let at = key.place.at.start..self.end_of(key)?;
                    (!requests.is_empty()).then(|| Fix {
                        from: "the adapters of before".into(),
                        to: "those of Jazzy that do the same or only check".into(),
                        edits: vec![(at, lines + "\n")],
                    })
                });
                told = true;
                let what = "since ROS 2 Jazzy these are lists with other names, and what works on the result is in response_adapters: move_group ends right after its start";
                self.found(Severity::Error, key.place.line, REQUESTS, what, fix);
            } else {
                self.kind(REQUESTS, value, "strings", NO_START);
                self.adapter_names(REQUESTS, value, "request_adapter", "response_adapter");
            }
        }
        match responses {
            Some((_, value)) => {
                self.kind(RESPONSES, value, "strings", NO_START);
                self.adapter_names(RESPONSES, value, "response_adapter", "request_adapter");
            }
            None if told || self.launched(RESPONSES) || near_in(root, RESPONSES).is_some() => {}
            // Then the launch file is likely to say it all.
            None if requests.is_none() && self.launched("adapters") => {}
            None => {
                let what = format!(
                    "there are no {RESPONSES}, so that motions have no times and the controllers refuse them: [{TIMES}]"
                );
                self.found(Severity::Error, 1, "", what, None);
            }
        }
    }

    fn adapter_names(&mut self, setting: &str, list: &Node, own: &str, other: &str) {
        const ENDS: &str = "move_group ends right after its start";
        for item in list.list() {
            let text = item.text().unwrap_or_default();
            if of(other).iter().any(|(name, _)| *name == text) {
                let what = format!("{text} belongs into the {other}s: {ENDS}");
                self.found(Severity::Error, item.place.line, setting, what, None);
                continue;
            }
            self.plugin(setting, item, own, ENDS);
        }
    }

    /// Where a setting at the top ends, with all lines of its value.
    fn end_of(&self, key: &Word) -> Option<usize> {
        let start = key.place.at.start;
        if key.place.at.is_empty() || start > 0 && !self.text[..start].ends_with('\n') {
            return None;
        }
        let mut at = start;
        let mut end = start;
        for (k, line) in self.text[start..].split_inclusive('\n').enumerate() {
            let inside = line.starts_with([' ', '-']) && !line.trim().is_empty();
            if k > 0 && !inside && !line.trim().is_empty() {
                break;
            }
            at += line.len();
            if k == 0 || inside {
                end = at;
            }
        }
        Some(end)
    }
}

/// Whether there is something in its place that is almost called like this.
fn near_in<'n>(map: &'n Node, name: &str) -> Option<&'n Word> {
    let mut all = map.map().iter().map(|(key, _)| key);
    all.find(|key| near(&key.text, [name].into_iter()).is_some())
}
