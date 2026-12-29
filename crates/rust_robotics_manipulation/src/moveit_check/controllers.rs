//! `moveit_controllers.yaml` and `ros2_controllers.yaml`, and whether they fit together.

use std::collections::BTreeSet;

use super::yaml::{Node, Word};
use super::{join, near, open, Distro, Fix, Looker, Others, Severity, Wrong, NO_START};

const JTC: &str = "joint_trajectory_controller/JointTrajectoryController";
const PARALLEL: &str = "parallel_gripper_action_controller/GripperActionController";
const GRIPPER: &str = "position_controllers/GripperActionController";

/// A controller of ros2_control.
pub(super) struct Controller {
    name: String,
    /// Empty if the manager does not know it, as only its settings are there.
    kind: String,
    /// If it says so and none is misspelt.
    joints: Option<BTreeSet<String>>,
    /// Takes motions of some of its joints.
    partial: bool,
    line: usize,
}

/// What MoveIt has to call the action of a controller, and its type.
fn action(kind: &str) -> Option<(&'static str, &'static str)> {
    match kind {
        JTC => Some(("follow_joint_trajectory", "FollowJointTrajectory")),
        _ if kind.ends_with("_controllers/GripperActionController") => {
            Some(("gripper_cmd", "GripperCommand"))
        }
        PARALLEL => Some(("gripper_cmd", "ParallelGripperCommand")),
        _ => None,
    }
}

/// `a.b.c` in a map of maps.
fn walk<'n>(node: &'n Node, at: &str, found: &mut Vec<(String, &'n Word, &'n Node)>) {
    for (key, value) in node.map() {
        let name = format!("{at}{}", key.text);
        match value.is_map() {
            true => walk(value, &format!("{name}."), found),
            false => found.push((name, key, value)),
        }
    }
}

impl Looker<'_> {
    pub(super) fn ros2_controllers(&mut self, root: &Node) -> Vec<Controller> {
        const PARAMETERS: &str = "ros__parameters";
        self.nothing_at(
            "",
            root,
            "has no value: ros2_control_node cannot read the file",
        );
        // The nodes, by the last part of their names.
        let mut nodes: Vec<(&Word, &str, &Node)> = Vec::new();
        let mut open_maps = vec![root];
        while let Some(map) = open_maps.pop() {
            for (key, inside) in map.map() {
                if let Some(own) = inside.get(PARAMETERS) {
                    let name = key.text.rsplit('/').next().unwrap_or_default();
                    nodes.push((key, name, own));
                    continue;
                }
                let mut almost = inside.map().iter();
                let almost = almost.find_map(|(name, value)| {
                    near(&name.text, [PARAMETERS].into_iter())?;
                    Some((name, value))
                });
                match almost {
                    Some((name, _)) => {
                        let what = format!(
                            "{PARAMETERS} is missing, this is another name: ros2_control_node cannot read the file"
                        );
                        let fix = Fix::word(name, PARAMETERS);
                        let setting = format!("{}.{}", key.text, name.text);
                        self.found(Severity::Error, name.place.line, setting, what, fix);
                    }
                    None => open_maps.push(inside),
                }
            }
        }
        nodes.sort_by_key(|(key, ..)| key.place.line);

        const MANAGER: &str = "controller_manager";
        let manager = nodes.iter().find(|(_, name, _)| *name == MANAGER);
        let Some((_, _, manager)) = manager.copied() else {
            let mut names = nodes.iter();
            let almost = names.find(|(_, name, _)| near(name, [MANAGER].into_iter()).is_some());
            if let Some((key, ..)) = almost {
                let what =
                    "controller_manager is missing, this is another name: no controller is known";
                let fix = Fix::word(key, MANAGER);
                self.found(Severity::Error, key.place.line, &key.text, what, fix);
            }
            return Vec::new();
        };
        let mut all = self.manager(manager, &nodes);
        for controller in &mut all {
            self.controller(controller, &nodes);
        }
        for (key, name, own) in nodes {
            let known = all.iter().any(|c| c.name == name);
            if known || own.get("type").is_some() || own.get("command_interfaces").is_none() {
                continue;
            }
            all.push(Controller {
                name: name.to_owned(),
                kind: String::new(),
                joints: None,
                partial: false,
                line: key.place.line,
            });
        }
        all
    }

    /// The controllers that the manager knows.
    fn manager(&mut self, own: &Node, nodes: &[(&Word, &str, &Node)]) -> Vec<Controller> {
        let mut known = self.distro.of("controller_manager");
        known.extend([
            ("use_sim_time", "bool"),
            ("lock_memory", "bool"),
            ("thread_priority", "integer"),
            ("cpu_affinity", "any"),
        ]);
        let stops = Wrong::Stops("ros2_control_node ends right after its start");
        let mut all = Vec::new();
        for (key, value) in own.map() {
            if !value.is_map() {
                let given = |name: &&str| own.get(name).is_none();
                let plain = known.iter().map(|k| k.0).filter(|n| !n.contains('.'));
                if let Some((_, kind)) = known.iter().find(|(name, _)| *name == key.text) {
                    self.kind(&key.text, value, kind, stops);
                } else if let Some(meant) = near(&key.text, plain.filter(given)) {
                    let fix = Fix::word(key, meant);
                    let what = "nothing reads this name";
                    self.found(Severity::Warning, key.place.line, &key.text, what, fix);
                }
                continue;
            }
            let group = format!("{}.", key.text);
            if known.iter().any(|(name, _)| name.starts_with(&group)) {
                continue;
            }
            let Some(kind) = value.get("type").and_then(Node::text) else {
                let almost = value.map().iter().find_map(|(name, _)| {
                    near(&name.text, ["type"].into_iter())?;
                    Some(name)
                });
                let has_node = nodes.iter().any(|(_, name, _)| *name == key.text);
                let what = "has no type, so that it cannot be loaded";
                match almost {
                    Some(name) => {
                        let fix = Fix::word(name, "type");
                        let setting = format!("{}.{}", key.text, name.text);
                        let what = format!("the controller {what}");
                        self.found(Severity::Error, name.place.line, setting, what, fix);
                    }
                    None if has_node => {
                        self.found(Severity::Error, key.place.line, &key.text, what, None)
                    }
                    None => {}
                }
                continue;
            };
            let setting = format!("{}.type", key.text);
            let line = value.get("type").map_or(0, |v| v.place.line);
            if let Some(value) = value.get("type") {
                let then = "it cannot be loaded";
                // They have the same settings and move the same joint.
                let instead = match kind {
                    GRIPPER => Some(PARALLEL),
                    PARALLEL => Some(GRIPPER),
                    _ => None,
                };
                let then_ = match kind {
                    GRIPPER | PARALLEL => format!(
                        "{then}. With the other one, its type in moveit_controllers.yaml is {}",
                        instead.and_then(action).map_or("", |(_, type_)| type_)
                    ),
                    "effort_controllers/GripperActionController" => format!("{then}. {PARALLEL} is there, but gives the position to the hardware and not the effort"),
                    "position_controllers/JointGroupPositionController" => format!("{then}. forward_command_controller/ForwardCommandController with interface_name: position does the same"),
                    _ => then.to_owned(),
                };
                if !self.plugin_of_others(&setting, value, "controller", &then_, instead) {
                    self.plugin(&setting, value, "controller", then);
                }
            }
            all.push(Controller {
                name: key.text.clone(),
                kind: kind.to_owned(),
                joints: None,
                partial: false,
                line,
            });
        }
        all
    }

    /// The settings of one controller.
    fn controller(&mut self, controller: &mut Controller, nodes: &[(&Word, &str, &Node)]) {
        let gripper = controller
            .kind
            .ends_with("_controllers/GripperActionController");
        let owner = match gripper {
            true => GRIPPER,
            false => &controller.kind,
        };
        let known = self.distro.of(owner);
        if known.is_empty() {
            return;
        }
        let needed: &[&str] = match (&controller.kind[..], gripper) {
            (JTC, _) => &["joints", "command_interfaces", "state_interfaces"],
            (_, true) | (PARALLEL, _) => &["joint"],
            ("forward_command_controller/ForwardCommandController", _) => {
                &["joints", "interface_name"]
            }
            _ => &[],
        };
        let node = nodes.iter().find(|(_, name, _)| *name == controller.name);
        let Some((_, _, own)) = node else {
            if needed.is_empty() {
                return;
            }
            let strangers = nodes
                .iter()
                .filter(|(key, name, _)| *name != "controller_manager" && !open(&key.text));
            let meant = |name: &str| near(name, [&controller.name[..]].into_iter()).is_some();
            let almost = strangers
                .clone()
                .find(|(_, name, node)| meant(name) && node.get(needed[0]).is_some());
            let what = format!(
                "the controller {} has no {} of its own and cannot be loaded",
                controller.name, needed[0]
            );
            match almost {
                Some((key, name, _)) => {
                    // The one that MoveIt knows is right.
                    let named =
                        |name: &str| self.moveit_names.iter().filter(|n| *n == name).count();
                    let (own, other) = (named(&controller.name), named(name));
                    let manager = nodes
                        .iter()
                        .find(|(_, name, _)| *name == "controller_manager");
                    let declared = manager.and_then(|(.., m)| m.entry(&controller.name));
                    match declared.filter(|_| other > own) {
                        Some((declared, _)) => {
                            let fix = Fix::word(declared, name);
                            let (line, setting) = (declared.place.line, declared.text.clone());
                            self.found(Severity::Error, line, setting, what, fix);
                            controller.name = (*name).to_owned();
                        }
                        None => {
                            let fix = Fix::word(key, &controller.name).filter(|_| own > other);
                            self.found(Severity::Error, key.place.line, &key.text, what, fix);
                        }
                    }
                }
                None => self.found(
                    Severity::Error,
                    controller.line,
                    &controller.name,
                    what,
                    None,
                ),
            }
            return;
        };
        let at = format!("{}.", controller.name);
        const ANY: [&str; 8] = [
            "use_sim_time",
            "update_rate",
            "is_async",
            "thread_priority",
            "cpu_affinity",
            "async_parameters",
            "qos_overrides",
            "robot_description",
        ];
        // Those in maps are looked at with their whole names below.
        let tops: BTreeSet<&str> = known.iter().filter_map(|k| k.0.split('.').next()).collect();
        let mut tops: Vec<&str> = tops.into_iter().chain(ANY).collect();
        tops.extend(self.of_others(&at, own, owner));
        let what = "this controller has no such setting";
        self.names(&at, own, &tops, needed, Others::Useless(what));
        let mut found = Vec::new();
        walk(own, "", &mut found);
        let wrong = Wrong::Stops("the controller cannot be loaded");
        for (name, key, value) in found {
            let parts: Vec<&str> = name.split('.').collect();
            let fits = |known: &str| {
                let known: Vec<&str> = known.split('.').collect();
                let mut pairs = known.iter().zip(&parts);
                known.len() == parts.len() && pairs.all(|(k, p)| *k == "*" || k == p)
            };
            let setting = format!("{at}{name}");
            if let Some((_, kind)) = known.iter().find(|(known, _)| fits(known)) {
                self.kind(&setting, value, kind, wrong);
            } else if let (Some(others), true) = (self.others_with(owner, &fits), parts.len() > 1) {
                let what = self.only(&others);
                self.found(Severity::Warning, key.place.line, setting, what, None);
            } else if parts.len() > 1 && tops.contains(&parts[0]) && !ANY.contains(&parts[0]) {
                let last = parts[parts.len() - 1];
                let beside = known.iter().filter_map(|(known, _)| {
                    let known: Vec<&str> = known.split('.').collect();
                    (known.len() == parts.len() && known[0] == parts[0])
                        .then(|| known[known.len() - 1])
                });
                let fix = near(last, beside).and_then(|meant| Fix::word(key, meant));
                self.found(Severity::Warning, key.place.line, setting, what, fix);
            }
        }
        for name in needed {
            let almost = own.map().iter().any(|(key, _)| {
                key.text != *name && near(&key.text, [*name].into_iter()).is_some()
            });
            if own.get(name).is_none() && !almost {
                let what = format!("has no {name} and cannot be loaded");
                self.found(
                    Severity::Error,
                    controller.line,
                    &controller.name,
                    what,
                    None,
                );
            }
        }
        for name in ["command_interfaces", "state_interfaces"] {
            for item in own.get(name).map_or(Vec::new(), Node::words) {
                let all = ["position", "velocity", "acceleration", "effort"];
                if controller.kind == JTC && !all.contains(&&item.text[..]) && !open(&item.text) {
                    let meant = near(&item.text, all.into_iter());
                    let what = format!(
                        "there is no interface {}, only {}: the controller cannot be loaded",
                        item.text,
                        all.join(", ")
                    );
                    let fix = meant.and_then(|meant| Fix::word(&item, meant));
                    let setting = format!("{at}{name}");
                    self.found(Severity::Error, item.place.line, setting, what, fix);
                }
            }
        }
        if controller.kind == JTC {
            self.combinations(&at, own);
        }
        let then = "the controller cannot be started";
        let words = match (own.get("joints"), own.get("joint")) {
            (Some(all), _) => all.words(),
            (_, Some(one)) => one.text().map_or(Vec::new(), |text| {
                vec![Word {
                    text: text.to_owned(),
                    place: one.place.clone(),
                }]
            }),
            _ => return,
        };
        let name = match needed {
            ["joint"] => "joint",
            _ => "joints",
        };
        let there = self.joints(&format!("{at}{name}"), &words, then);
        if there.len() == words.len() && !there.iter().any(|name| open(name)) {
            controller.joints = Some(there);
        }
        controller.partial = own
            .get("allow_partial_joints_goal")
            .is_some_and(|v| v.is(true));
    }

    /// Which interfaces go together, as in `validate_jtc_parameters.hpp`.
    fn combinations(&mut self, at: &str, own: &Node) {
        let all = |name: &str| -> Option<Vec<String>> {
            let words = own.get(name)?.words().into_iter().map(|word| word.text);
            Some(words.collect()).filter(|all: &Vec<String>| !all.iter().any(|name| open(name)))
        };
        let mut wrong = Vec::new();
        if let Some(all) = all("command_interfaces") {
            let has = |name: &str| all.iter().any(|own| own == name);
            if has("velocity") && all.len() > 1 && !has("position") {
                wrong.push(("command_interfaces", "velocity goes alone or with position"));
            }
            if has("acceleration") && !has("velocity") && !has("position") {
                let what = "acceleration only goes with position and velocity";
                wrong.push(("command_interfaces", what));
            }
            let with_position = all.len() == 2 && has("position");
            if has("effort") && all.len() > 1 {
                match self.distro {
                    Distro::Humble => wrong.push(("command_interfaces", "effort goes alone")),
                    _ if !with_position => {
                        wrong.push(("command_interfaces", "effort goes alone or with position"));
                    }
                    _ => {}
                }
            }
        }
        if let Some(all) = all("state_interfaces") {
            let has = |name: &str| all.iter().any(|own| own == name);
            if has("velocity") && !has("position") {
                wrong.push(("state_interfaces", "velocity only goes with position"));
            } else if has("acceleration") && !(has("position") && has("velocity")) {
                let what = "acceleration only goes with position and velocity";
                wrong.push(("state_interfaces", what));
            }
        }
        for (name, what) in wrong {
            let line = own.get(name).map_or(1, |list| list.place.line);
            let what = format!("{what}: the controller cannot be loaded");
            self.found(Severity::Error, line, format!("{at}{name}"), what, None);
        }
    }

    /// The other versions whose table has a setting that fits.
    fn others_with(&self, owner: &str, fits: &dyn Fn(&str) -> bool) -> Option<String> {
        let all = Distro::ALL.into_iter();
        let own = all.filter(|other| other.of(owner).iter().any(|(name, _)| fits(name)));
        let own: Vec<String> = own.map(|other| other.to_string()).collect();
        (!own.is_empty()).then(|| join(&own))
    }

    /// Since ROS 2 Lyrical, controllers do not get the settings of `ros2_control_node`.
    pub(super) fn spawners(&mut self) {
        let named = |name: &str| {
            let quoted = [format!("\"{name}\""), format!("'{name}'")];
            quoted.iter().any(|name| self.launch.contains(name))
        };
        let given = ["--param-file", "\"-p\"", "'-p'"];
        if self.distro < Distro::Lyrical
            || !(named("spawner") || self.launch.contains("controller_manager spawner "))
            || !named("ros2_control_node")
            || given.iter().any(|option| self.launch.contains(option))
        {
            return;
        }
        let what = "since ROS 2 Lyrical, controllers do not get what ros2_control_node was given, and the launch files start the spawner without --param-file and this file: the controllers cannot be loaded";
        self.found(Severity::Error, 1, "", what, None);
    }

    pub(super) fn moveit_controllers(&mut self, root: &Node, ros2: Option<&Vec<Controller>>) {
        const SIMPLE: &str = "moveit_simple_controller_manager";
        const CHOICE: &str = "moveit_controller_manager";
        const EXECUTION: &str = "trajectory_execution";
        let top = [
            SIMPLE,
            CHOICE,
            EXECUTION,
            "moveit_manage_controllers",
            "allow_trajectory_execution",
            "planning_scene_monitor_options",
            "publish_planning_scene",
        ];
        self.nothing("", root);
        self.names("", root, &top, &[SIMPLE], Others::Fine);
        if let Some(execution) = root.get(EXECUTION) {
            let mut known = vec![
                ("allowed_execution_duration_scaling", "double"),
                ("allowed_goal_duration_margin", "double"),
                ("allowed_start_tolerance", "double"),
                ("execution_duration_monitoring", "bool"),
                ("execution_velocity_scaling", "double"),
                ("wait_for_trajectory_completion", "bool"),
            ];
            // Read as a setting of the whole.
            let mut more = vec!["moveit_manage_controllers"];
            let later = [
                ("control_multi_dof_joint_variables", "bool"),
                ("allowed_start_tolerance_joints", "any"),
            ];
            match self.distro {
                Distro::Humble => {
                    more.extend(later.map(|k| k.0));
                    for (name, _) in later {
                        if let Some((key, _)) = execution.entry(name) {
                            let what = "MoveIt only reads this since ROS 2 Jazzy";
                            let setting = format!("{EXECUTION}.{name}");
                            self.found(Severity::Warning, key.place.line, setting, what, None);
                        }
                    }
                }
                _ => known.extend(later),
            }
            more.extend(known.iter().map(|k| k.0));
            let what = "nothing reads this name";
            let at = format!("{EXECUTION}.");
            self.names(&at, execution, &more, &[], Others::Useless(what));
            self.kinds(&at, execution, &known, NO_START);
        }
        if let Some(value) = root.get(CHOICE) {
            let what = "MoveIt has no controllers and moves nothing";
            self.plugin(CHOICE, value, "manager", what);
            if value.text().is_some_and(|text| !text.contains("SimpleC")) {
                return;
            }
        }
        let Some((_, simple)) = root.entry(SIMPLE) else {
            let almost = root
                .map()
                .iter()
                .any(|(key, _)| near(&key.text, [SIMPLE, CHOICE].into_iter()) == Some(SIMPLE));
            if !almost && !self.launch.contains(SIMPLE) {
                let what = format!("there is no {SIMPLE}, so that MoveIt moves nothing");
                self.found(Severity::Error, root.place.line.max(1), "", what, None);
            }
            return;
        };
        self.simple(simple, ros2);
    }

    /// The controllers that MoveIt sends motions to.
    fn simple(&mut self, simple: &Node, ros2: Option<&Vec<Controller>>) {
        const LIST: &str = "controller_names";
        const AT: &str = "moveit_simple_controller_manager.";
        let entries: Vec<&(Word, Node)> = simple
            .map()
            .iter()
            .filter(|(_, value)| value.is_map())
            .collect();
        let Some((_, list)) = simple.entry(LIST) else {
            let plain = simple.map().iter().filter(|(_, value)| !value.is_map());
            let almost = plain
                .map(|(key, _)| key)
                .find(|key| near(&key.text, [LIST].into_iter()).is_some());
            let what = "without controller_names MoveIt moves nothing";
            match almost {
                Some(key) => {
                    let setting = format!("{AT}{}", key.text);
                    let fix = Fix::word(key, LIST);
                    self.found(Severity::Error, key.place.line, setting, what, fix);
                }
                None => {
                    let line = simple.place.line;
                    self.found(Severity::Error, line, AT.trim_end_matches('.'), what, None);
                }
            }
            return;
        };
        let nothing = Wrong::Stops("MoveIt moves nothing");
        if !self.kind(&format!("{AT}{LIST}"), list, "strings", nothing) {
            return;
        }
        let words = list.words();
        let listed: BTreeSet<&str> = words.iter().map(|word| &word.text[..]).collect();
        let in_ros2 = |name: &str| ros2.is_some_and(|all| all.iter().any(|c| c.name == name));
        let mut paired = BTreeSet::new();
        let mut moved: BTreeSet<String> = BTreeSet::new();
        // Whether all of them could be read.
        let mut whole = true;
        for word in &words {
            let entry = simple.entry(&word.text);
            let Some((key, entry)) = entry else {
                whole = false;
                let free = entries.iter().map(|(key, _)| key);
                let free: Vec<_> = free.filter(|key| !listed.contains(&key.text[..])).collect();
                let meant = near(&word.text, free.iter().map(|key| &key.text[..]));
                let what = format!(
                    "nothing is said of the controller {}, so that MoveIt does not use it",
                    word.text
                );
                if let Some(key) = free.into_iter().find(|key| meant == Some(&key.text)) {
                    paired.insert(&key.text[..]);
                    // That of ros2_control is right.
                    let fix = match in_ros2(&word.text) && !in_ros2(&key.text) {
                        true => Fix::word(key, &word.text),
                        false => Fix::word(word, &key.text),
                    };
                    let setting = format!("{AT}{LIST}");
                    self.found(Severity::Error, word.place.line, setting, what, fix);
                } else {
                    let setting = format!("{AT}{LIST}");
                    self.found(Severity::Error, word.place.line, setting, what, None);
                }
                continue;
            };
            let joints = self.simple_one(key, word, entry, &listed, ros2);
            whole &= joints.is_some();
            moved.extend(joints.into_iter().flatten());
        }
        for (key, value) in entries {
            let name = &key.text[..];
            if listed.contains(name) || paired.contains(name) || value.get("joints").is_none() {
                continue;
            }
            let what = "is not in controller_names, so that MoveIt does not use it";
            let setting = format!("{AT}{name}");
            let own = value.get("joints").map_or(Vec::new(), Node::words);
            let only = whole && own.iter().any(|joint| !moved.contains(&joint.text));
            let severity = match only {
                true => Severity::Error,
                false => Severity::Warning,
            };
            self.found(severity, key.place.line, setting, what, None);
        }
        if !whole {
            return;
        }
        let mut told = BTreeSet::new();
        for (group, joints) in self.groups_owned() {
            let left = joints.iter().filter(|name| !moved.contains(*name));
            let left: Vec<String> = left.cloned().collect();
            if left.is_empty() || !told.insert(left.clone()) {
                continue;
            }
            // Of a group without any it may be known.
            let severity = match left.len() == joints.len() {
                true => Severity::Warning,
                false => Severity::Error,
            };
            let what = format!(
                "no controller moves {} of the group {group}, so that MoveIt can plan for it but not move it",
                join(&left)
            );
            let setting = format!("{AT}{LIST}");
            self.found(severity, list.place.line, setting, what, None);
        }
    }

    fn groups_owned(&self) -> Vec<(String, Vec<String>)> {
        let all = self.groups().into_iter();
        all.map(|(name, joints)| {
            let joints = joints.into_iter().map(str::to_owned);
            (name.to_owned(), joints.collect())
        })
        .collect()
    }

    /// One controller of MoveIt. Returns its joints, if they are known.
    fn simple_one(
        &mut self,
        key: &Word,
        word: &Word,
        entry: &Node,
        listed: &BTreeSet<&str>,
        ros2: Option<&Vec<Controller>>,
    ) -> Option<BTreeSet<String>> {
        const KNOWN: [(&str, &str); 11] = [
            ("action_ns", "string"),
            ("type", "string"),
            ("default", "bool"),
            ("joints", "strings"),
            ("allowed_execution_duration_scaling", "double"),
            ("allowed_goal_duration_margin", "double"),
            ("max_effort", "double"),
            ("max_velocity", "double"),
            ("allow_failure", "bool"),
            ("parallel", "bool"),
            ("command_joint", "string"),
        ];
        let name = &key.text;
        let at = format!("moveit_simple_controller_manager.{name}.");
        let names = KNOWN.map(|k| k.0);
        let needed = ["action_ns", "type", "joints"];
        let useless = Others::Useless("nothing reads this name");
        self.names(&at, entry, &names, &needed, useless);
        for name in ["action_ns", "type", "joints"] {
            let almost = entry.map().iter().any(|(key, _)| {
                near(
                    &key.text,
                    names.into_iter().filter(|n| entry.get(n).is_none()),
                ) == Some(name)
            });
            if entry.get(name).is_none() && !almost {
                let what = format!("has no {name}, so that MoveIt does not use this controller");
                let setting = at.trim_end_matches('.');
                self.found(Severity::Error, key.place.line, setting, what, None);
            }
        }
        let given = entry
            .get("type")
            .and_then(Node::text)
            .unwrap_or_default()
            .to_owned();
        let mut read = KNOWN.to_vec();
        if self.distro == Distro::Humble {
            for name in ["allow_failure", "parallel", "command_joint"] {
                read.retain(|(known, _)| *known != name);
                if let Some((key, _)) = entry.entry(name) {
                    let what = "MoveIt of ROS 2 Humble reads this beside controller_names, for all grippers";
                    let setting = format!("{at}{name}");
                    self.found(Severity::Warning, key.place.line, setting, what, None);
                }
            }
            if let Some((key, _)) = entry.entry("max_velocity") {
                let what = "MoveIt only reads this since ROS 2 Jazzy";
                let setting = format!("{at}max_velocity");
                self.found(Severity::Warning, key.place.line, setting, what, None);
            }
            read.retain(|(known, _)| *known != "max_velocity");
        } else {
            let mut only = |type_: &str, names: &[&str]| {
                if given == type_ || !given.ends_with("GripperCommand") {
                    return;
                }
                read.retain(|(known, _)| !names.contains(known));
                for name in names {
                    if let Some((key, _)) = entry.entry(name) {
                        let what = format!("MoveIt only reads this for a {type_}");
                        let setting = format!("{at}{name}");
                        self.found(Severity::Warning, key.place.line, setting, what, None);
                    }
                }
            };
            only(
                "GripperCommand",
                &["allow_failure", "parallel", "command_joint"],
            );
            only("ParallelGripperCommand", &["max_velocity"]);
        }
        let wrong = Wrong::Stops("MoveIt does not use this controller");
        self.kinds(&at, entry, &read, wrong);
        let kind = entry.get("type");
        let action_ns = entry.get("action_ns");
        let own = ros2.and_then(|all| all.iter().find(|c| c.name == *name));

        // What both have to say.
        let text = |node: Option<&Node>| node.and_then(Node::text).unwrap_or_default().to_owned();
        let (kind_, action_) = (text(kind), text(action_ns));
        let mut types = vec![
            ("FollowJointTrajectory", "follow_joint_trajectory"),
            ("GripperCommand", "gripper_cmd"),
        ];
        if self.distro > Distro::Humble {
            types.push(("ParallelGripperCommand", "gripper_cmd"));
        }
        let wanted = own.and_then(|own| action(&own.kind));
        if let (Some(value), false) = (kind, open(&kind_)) {
            let line = value.place.line;
            let known = types.iter().any(|(name, _)| *name == kind_);
            let setting = format!("{at}type");
            match wanted {
                Some((_, wanted)) if kind_ != wanted => {
                    let what = format!(
                        "ros2_controllers.yaml has a {} of this name, which takes a {wanted}: no motion gets there",
                        own.map_or("", |own| &own.kind)
                    );
                    let fix = Fix::value(value, wanted);
                    self.found(Severity::Error, line, setting, what, fix);
                }
                None if !known => {
                    let meant = match &kind_[..] {
                        "ParallelGripperCommand" => Some("GripperCommand"),
                        _ => near(&kind_, types.iter().map(|t| t.0)),
                    };
                    let fix = meant.and_then(|meant| Fix::value(value, meant));
                    let all: Vec<&str> = types.iter().map(|t| t.0).collect();
                    let what = format!(
                        "MoveIt knows no {kind_}, only {}: it does not use this controller",
                        all.join(", ")
                    );
                    self.found(Severity::Error, line, setting, what, fix);
                }
                _ => {}
            }
        }
        if let (Some(value), false) = (action_ns, open(&action_)) {
            let line = value.place.line;
            let setting = format!("{at}action_ns");
            let usual = types.iter().find(|(name, _)| *name == kind_).map(|t| t.1);
            match (wanted, usual) {
                (Some((wanted, _)), _) if action_ != wanted => {
                    let what = format!("the controller calls it {wanted}: no motion gets there");
                    let fix = Fix::value(value, wanted);
                    self.found(Severity::Error, line, setting, what, fix);
                }
                (None, Some(usual))
                    if action_ != usual && near(&action_, [usual].into_iter()).is_some() =>
                {
                    let what = format!("the controllers call it {usual}: no motion gets there");
                    let fix = Fix::value(value, usual);
                    self.found(Severity::Error, line, setting, what, fix);
                }
                _ => {}
            }
        }

        let list = entry.get("joints")?;
        let words = list.words();
        let then = "MoveIt finds no controller for the joint that is meant";
        let setting = format!("{at}joints");
        let joints = self.joints(&setting, &words, then);
        let good = joints.len() == words.len() && !joints.iter().any(|name| open(name));
        for word in &words {
            let joint = self.model.joint(&word.text);
            let Some(mimic) = joint.and_then(|joint| joint.mimic.as_ref()) else {
                continue;
            };
            if !joints.contains(&mimic.joint) {
                let what = format!(
                    "{} only follows {}, which is the one that MoveIt moves",
                    word.text, mimic.joint
                );
                let fix = Fix::word(word, &mimic.joint);
                self.found(Severity::Error, word.place.line, &setting, what, fix);
            }
        }

        if let (Some(all), false) = (ros2, all_open(name)) {
            match own {
                Some(own) if own.kind.is_empty() => {
                    let what = "ros2_controllers.yaml has settings for it, but its controller_manager does not have it with a type: it cannot be loaded";
                    let setting = at.trim_end_matches('.');
                    self.found(Severity::Error, key.place.line, setting, what, None);
                }
                None if !all.is_empty() => {
                    let free = all.iter().map(|c| &c.name[..]);
                    let free = free.filter(|name| !listed.contains(name));
                    let same = free.clone().filter(|name| {
                        let of = all.iter().find(|c| c.name == **name);
                        let theirs = of.and_then(|c| c.joints.as_ref());
                        good && theirs == Some(&joints)
                    });
                    let mut same = same.collect::<Vec<_>>();
                    same.truncate(2);
                    let meant = match same[..] {
                        [one] => Some(one),
                        _ => near(name, free),
                    };
                    let fix = meant
                        .and_then(|meant| Some(Fix::word(word, meant)?.and(Fix::word(key, meant))));
                    let what = "is not in ros2_controllers.yaml: no motion gets there, unless it is started by something else";
                    let severity = match meant {
                        Some(_) => Severity::Error,
                        None => Severity::Warning,
                    };
                    let setting = at.trim_end_matches('.');
                    self.found(severity, key.place.line, setting, what, fix);
                }
                Some(Controller {
                    joints: Some(theirs),
                    partial,
                    kind,
                    ..
                }) if good && kind == JTC => {
                    let missing = |a: &BTreeSet<String>, b: &BTreeSet<String>| {
                        a.difference(b).cloned().collect::<Vec<_>>()
                    };
                    let (more, less) = (missing(&joints, theirs), missing(theirs, &joints));
                    let elsewhere = |name: &String| {
                        let others = all.iter().filter(|c| listed.contains(&c.name[..]));
                        let mut others = others.filter_map(|c| c.joints.as_ref());
                        others.any(|joints| joints.contains(name))
                    };
                    if !more.is_empty() {
                        let what = format!(
                            "the controller in ros2_controllers.yaml does not have {} and refuses motions with it",
                            join(&more)
                        );
                        let severity = match more.iter().all(elsewhere) {
                            true => Severity::Warning,
                            false => Severity::Error,
                        };
                        self.found(severity, list.place.line, &setting, what, None);
                    }
                    if !less.is_empty() && !partial {
                        let what = format!(
                            "the controller in ros2_controllers.yaml has {} as well and refuses motions without it, unless it has allow_partial_joints_goal: true",
                            join(&less)
                        );
                        self.found(Severity::Error, list.place.line, &setting, what, None);
                    }
                }
                _ => {}
            }
        }
        good.then_some(joints)
    }
}

/// In a namespace of its own, or named later.
fn all_open(name: &str) -> bool {
    open(name) || name.contains('/')
}
