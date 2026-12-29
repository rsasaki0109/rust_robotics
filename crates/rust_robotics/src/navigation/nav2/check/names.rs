//! Names that a parameter file gives to planners, controllers and so on, and that
//! behavior trees ask for.

use super::{is_node, names, spelt_near, Entry, Kind};

/// Something that a server has several of.
pub(super) struct Listing {
    server: &'static str,
    list: &'static str,
    /// In words, for one of them.
    pub(super) one: &'static str,
    /// Ports of nodes that take such a name.
    ports: [&'static str; 2],
}

const fn listing(
    server: &'static str,
    list: &'static str,
    one: &'static str,
    ports: [&'static str; 2],
) -> Listing {
    Listing {
        server,
        list,
        one,
        ports,
    }
}

const LISTINGS: [Listing; 7] = [
    listing(
        "planner_server",
        "planner_plugins",
        "planner",
        ["planner_id", "default_planner"],
    ),
    listing(
        "controller_server",
        "controller_plugins",
        "controller",
        ["controller_id", "default_controller"],
    ),
    listing(
        "controller_server",
        "goal_checker_plugins",
        "goal checker",
        ["goal_checker_id", "default_goal_checker"],
    ),
    listing(
        "controller_server",
        "progress_checker_plugins",
        "progress checker",
        ["progress_checker_id", "default_progress_checker"],
    ),
    listing(
        "controller_server",
        "path_handler_plugins",
        "path handler",
        ["path_handler_id", "default_path_handler"],
    ),
    listing(
        "smoother_server",
        "smoother_plugins",
        "smoother",
        ["smoother_id", "default_smoother"],
    ),
    listing(
        "behavior_server",
        "behavior_plugins",
        "behavior",
        ["server_name", ""],
    ),
];

/// Nodes that ask a behavior, by the name that they ask for if they are not told one.
const BEHAVIORS: [(&str, &str); 10] = [
    ("Spin", "spin"),
    ("Wait", "wait"),
    ("BackUp", "backup"),
    ("DriveOnHeading", "drive_on_heading"),
    ("AssistedTeleop", "assisted_teleop"),
    ("CancelSpin", "spin"),
    ("CancelWait", "wait"),
    ("CancelBackUp", "backup"),
    ("CancelDriveOnHeading", "drive_on_heading"),
    ("CancelAssistedTeleop", "assisted_teleop"),
];

/// What the default trees of Nav2 ask for, in all versions, by list.
const DEFAULT_TREES: [(&str, &[&str]); 3] = [
    ("planner_plugins", &["GridBased"]),
    ("controller_plugins", &["FollowPath"]),
    ("behavior_plugins", &["spin", "wait", "backup"]),
];

/// What one parameter file lists.
#[derive(Debug, Clone)]
struct Listed {
    file: String,
    /// By place in [`LISTINGS`].
    of: usize,
    names: Vec<String>,
    /// Where, unless it is the default of Nav2.
    line: Option<usize>,
}

/// The names in all parameter files that go with a tree.
#[derive(Debug, Clone, Default)]
pub(super) struct Names {
    all: Vec<Listed>,
}

/// What is wrong with a name that a tree asks for.
pub(super) struct Lacking {
    /// Who does not have it, and what there is.
    pub(super) what: String,
    /// The one that is meant.
    pub(super) meant: Option<String>,
}

impl Names {
    /// Those of a parameter file. `default` gives the default of a setting.
    pub(super) fn add<'a>(
        &mut self,
        file: &str,
        entries: &[Entry],
        default: impl Fn(&str, &str) -> Option<&'a str>,
    ) {
        self.all.retain(|a| a.file != file);
        for (of, l) in LISTINGS.iter().enumerate() {
            let own = |e: &&Entry| is_node(&e.node, l.server) && !e.replaced;
            // Another file may have it.
            if !entries.iter().any(|e| own(&e)) {
                continue;
            }
            let given = entries.iter().filter(own).find(|e| e.name == l.list);
            let Some(value) = given
                .map(|e| &e.value[..])
                .or_else(|| default(l.server, l.list))
            else {
                continue;
            };
            // Filled in at launch.
            let names = names(value);
            if Kind::of(value) == Kind::Any || names.iter().any(|n| n.contains('$')) {
                self.all.push(Listed {
                    file: file.into(),
                    of,
                    names: Vec::new(),
                    line: None,
                });
                continue;
            }
            self.all.push(Listed {
                file: file.into(),
                of,
                names,
                line: given.map(|e| e.line),
            });
        }
    }

    /// All lists of a kind, unless one of them is not known.
    fn of(&self, of: usize) -> Vec<&Listed> {
        let all: Vec<&Listed> = self.all.iter().filter(|a| a.of == of).collect();
        match all.iter().any(|a| a.names.is_empty()) {
            true => Vec::new(),
            false => all,
        }
    }

    /// Whether a name that a node gives in a port is in one of the files.
    pub(super) fn port(&self, port: &str, name: &str) -> Option<Lacking> {
        let of = LISTINGS.iter().position(|l| l.ports.contains(&port))?;
        if LISTINGS[of].one == "behavior" {
            return None;
        }
        self.lacking(of, name)
    }

    /// Whether a node can do without that port: only if there is one alone.
    pub(super) fn missing(&self, port: &str) -> Option<String> {
        let of = LISTINGS.iter().position(|l| l.ports[0] == port)?;
        let l = &LISTINGS[of];
        let all = self.of(of);
        if l.one == "behavior" || all.is_empty() || all.iter().any(|a| a.names.len() < 2) {
            return None;
        }
        Some(format!(
            "it has to say which {}, as {} has more than one: {}",
            l.one,
            l.server,
            there(&all)
        ))
    }

    /// Whether there is the behavior that a node asks, and whether it cannot be elsewhere.
    pub(super) fn behavior(&self, node: &str, server: Option<&str>) -> Option<(Lacking, bool)> {
        let (_, usual) = BEHAVIORS.iter().find(|b| b.0 == node)?;
        let of = LISTINGS.iter().position(|l| l.one == "behavior")?;
        let name = server.unwrap_or(usual);
        let lacking = self.lacking(of, name.trim_start_matches('/'))?;
        // Someone else may have a server with a name of its own.
        let own = server.is_some() && !BEHAVIORS.iter().any(|b| b.1 == name);
        let sure = !own || lacking.meant.is_some();
        Some((lacking, sure))
    }

    fn lacking(&self, of: usize, name: &str) -> Option<Lacking> {
        let (l, all) = (&LISTINGS[of], self.of(of));
        let has = |a: &&Listed| a.names.iter().any(|n| n == name);
        if all.is_empty() || all.iter().any(has) {
            return None;
        }
        let names = all.iter().flat_map(|a| a.names.iter().map(|n| &n[..]));
        Some(Lacking {
            what: format!("{} has no {} {name}, only {}", l.server, l.one, there(&all)),
            meant: spelt_near(name, names).map(String::from),
        })
    }

    /// What the default trees ask for and this file does not have: line, setting and what.
    pub(super) fn of_default_trees(&self, trees: &str) -> Vec<(usize, String, String)> {
        let mut found = Vec::new();
        for listed in &self.all {
            let l = &LISTINGS[listed.of];
            let Some(line) = listed.line.filter(|_| !listed.names.is_empty()) else {
                continue;
            };
            let setting = format!("{} {}", l.server, l.list);
            let but = format!("unless {trees} of bt_navigator names a tree of your own");
            let (tree, drive) = match trees {
                "default_nav_through_poses_bt_xml" => (
                    "the default tree of Nav2 for several poses",
                    "each drive with it",
                ),
                _ => ("the default tree of Nav2", "each drive"),
            };
            let wanted = DEFAULT_TREES.iter().find(|d| d.0 == l.list);
            let wanted = wanted.map_or(&[][..], |d| d.1).iter();
            let lacks: Vec<&str> = wanted
                .copied()
                .filter(|w| !listed.names.iter().any(|n| n == w))
                .collect();
            if !lacks.is_empty() {
                let lacks = lacks.join(" and ");
                let what = match l.one != "behavior" {
                    true => format!(
                        "{tree} asks for the {} {lacks}, so that {drive} ends at once, {but}",
                        l.one
                    ),
                    false => {
                        format!("{tree} needs {lacks} as well; bt_navigator does not start, {but}")
                    }
                };
                found.push((line, setting, what));
            } else if ["goal checker", "progress checker"].contains(&l.one)
                && listed.names.len() > 1
            {
                let what = format!(
                    "{tree} does not say which {} of these, so that {drive} ends at once, {but}",
                    l.one
                );
                found.push((line, setting, what));
            }
        }
        found
    }
}

/// What there is, and where it is written.
fn there(all: &[&Listed]) -> String {
    let each = all.iter().map(|a| {
        let at = match a.line {
            Some(line) => format!("{} line {line}", a.file),
            None => format!("the default, as {} does not say", a.file),
        };
        format!("{} ({at})", a.names.join(", "))
    });
    each.collect::<Vec<_>>().join("; ")
}
