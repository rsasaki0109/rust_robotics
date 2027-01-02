//! What becomes of a parameter file with another version of Nav2.

use std::fmt;

use super::{title, trees, without, Check, Finding, Known, Outcome, Section};
use crate::core::RoboticsResult;

/// What is different with another version of Nav2. Prints as a report.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Upgrade {
    /// The new version, and only what is not wrong with the old one already.
    pub check: Check,
    /// The version before.
    pub from: String,
    /// What the file does not say, and is another value now.
    pub moved: Vec<Moved>,
}

/// A default that is another one than before.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Moved {
    /// Node and parameter.
    pub setting: String,
    pub before: String,
    pub now: String,
}

/// Settings that are called the same and mean something else: owner, name, the
/// first version with the new meaning, and what that is. From the migration guides of
/// Nav2.
const MEANINGS: [(&str, &str, &str, &str); 3] = [
    (
        "behavior_server",
        "global_frame",
        "jazzy",
        "what this was is called local_frame now, and this one is only for behaviors that use the global costmap",
    ),
    (
        "nav2_constrained_smoother/ConstrainedSmoother",
        "w_curve",
        "lyrical",
        "the costs are weighed in another way, so that all weights have to be tuned again",
    ),
    (
        "nav2_constrained_smoother/ConstrainedSmoother",
        "w_smooth",
        "lyrical",
        "the costs are weighed in another way, so that all weights have to be tuned again",
    ),
];

impl Check {
    /// What is different if this file is used with `to` instead of `from`.
    pub fn upgrade(yaml: &str, from: &Known, to: &Known) -> RoboticsResult<Upgrade> {
        if trees::is_tree(yaml) {
            return trees::upgrade(yaml, from, to);
        }
        let before = Self::parse(yaml, from)?;
        let mut check = Self::parse(yaml, to)?;
        check.advice.clear();
        let mut reader = check.clone();
        reader.findings.clear();
        let entries = reader.entries(yaml);
        let given = |node: &str, name: &str| {
            let of = |e: &&super::Entry| (e.node == "**" || e.node == node) && e.name == name;
            entries.iter().rfind(of)
        };
        let mut moved: Vec<Moved> = Vec::new();
        for (node, at, owner) in &check.owned.clone() {
            let full = |name: &str| match &at[..] {
                "" => name.to_string(),
                at => format!("{at}.{name}"),
            };
            for (of, name, since, what) in MEANINGS {
                let new = to.since(since) && !from.since(since);
                let entry = given(node, &full(name)).filter(|_| new && owner == of);
                // Not if the file knows of it.
                let known = name == "global_frame" && given(node, "local_frame").is_some();
                let entry = entry.filter(|_| !known);
                if let Some(e) = entry {
                    check.found(Outcome::Unused, e.line, &title(node, &full(name)), what);
                }
            }
            let own: Vec<_> = entries.iter().filter(|e| &e.node == node).collect();
            let section = Section {
                at: at.clone(),
                owners: vec![owner.clone()],
            };
            for (name, now) in to.owners.get(owner).into_iter().flatten() {
                let old = match from.get_like(owner, name) {
                    Some(old) => old.default.clone(),
                    // As it was before one could choose.
                    None if name == "enable_stamped_cmd_vel" => "false".into(),
                    None => continue,
                };
                let now = &now.default;
                let same = |v: &str| v.replace('/', "::");
                let plugins = name.ends_with("plugin") || name.ends_with("_names");
                let plugins = plugins || name.ends_with("_prefixes");
                // How often nodes say that they are alive is of no interest.
                let plugins = plugins || name == "bond_heartbeat_period";
                let skip = plugins || old.is_empty() || now.is_empty() || same(&old) == same(now);
                if skip || given(node, &full(name)).is_some() {
                    continue;
                }
                // Not of a critic that is not there.
                if without(&section, name, &own, to).is_some() {
                    continue;
                }
                moved.push(Moved {
                    setting: title(node, &full(name)),
                    before: old,
                    now: now.clone(),
                });
            }
        }
        let is_old = |f: &Finding| {
            let same = |b: &&Finding| b.line == f.line && b.setting == f.setting;
            let of = before.findings.iter().filter(same);
            of.map(|b| b.outcome).min().is_some_and(|b| b <= f.outcome)
        };
        check.findings.retain(|f| !is_old(f));
        check.findings.sort_by_key(|f| f.line);
        moved.dedup();
        Ok(Upgrade {
            check,
            from: from.version.clone(),
            moved,
        })
    }
}

impl Upgrade {
    /// The part of the report on [`moved`](Self::moved), a line for each; empty if there
    /// are none.
    pub fn defaults(&self) -> String {
        if self.moved.is_empty() {
            return String::new();
        }
        let lines = self.moved.iter().map(|m| format!("  {m}\n"));
        let lines: String = lines.collect();
        format!("Not in the file, and another default than before:\n{lines}")
    }
}

impl fmt::Display for Moved {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (now, before) = (&self.now, &self.before);
        write!(f, "{}: {now} instead of {before}", self.setting)
    }
}

impl fmt::Display for Upgrade {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}{}", self.defaults(), self.check)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn changes(yaml: &str, from: &str, to: &str) -> Upgrade {
        let (from, to) = (Known::of(from).unwrap(), Known::of(to).unwrap());
        Check::upgrade(yaml, &from, &to).unwrap()
    }

    #[test]
    fn only_what_is_different() {
        let yaml = "controller_server:\n  ros__parameters:\n    controller_frequenzy: 20.0\nbt_navigator:\n  ros__parameters:\n    error_code_names: [follow_path_error_code]\n";
        // The first is misspelt in both.
        let same = changes(yaml, "jazzy", "jazzy");
        assert!(same.check.findings.is_empty() && same.moved.is_empty());
        let new = changes(yaml, "jazzy", "kilted");
        assert_eq!(new.check.findings.len(), 1, "{new}");
        assert_eq!(new.check.count(Outcome::Fails), 1);
        assert_eq!(new.check.findings[0].line, 6);
        let stamped = Moved {
            setting: "controller_server enable_stamped_cmd_vel".into(),
            before: "false".into(),
            now: "true".into(),
        };
        assert!(new.moved.contains(&stamped), "{new}");
        assert!(new.to_string().contains("Not in the file"));
        // Nothing of nodes that the file does not have, and not if it says so.
        assert!(new
            .moved
            .iter()
            .all(|m| m.setting.starts_with("controller_server")
                || m.setting.starts_with("bt_navigator")));
        let given = yaml.replace(
            "controller_frequenzy: 20.0",
            "enable_stamped_cmd_vel: false",
        );
        assert!(!changes(&given, "jazzy", "kilted").moved.contains(&stamped));
    }

    #[test]
    fn the_same_name_for_something_else() {
        let yaml = "behavior_server:\n  ros__parameters:\n    global_frame: odom\n";
        let found = changes(yaml, "humble", "jazzy").check.findings;
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].outcome, Outcome::Unused);
        assert!(found[0].what.contains("local_frame"));
        assert_eq!(changes(yaml, "jazzy", "lyrical").check.findings, []);
    }
}
