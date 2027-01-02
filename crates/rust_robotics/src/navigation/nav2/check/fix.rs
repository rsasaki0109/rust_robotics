//! Corrects a parameter file where there is no doubt about what was meant.

use std::fmt;

use super::super::super::files::{lines, plain, without_comment};
use super::RoboticsResult;
use super::{trees, Check, Finding, Known, Outcome};

/// What to write instead.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum Fix {
    /// The setting is called something else.
    Name { from: String, to: String },
    /// The value is written in another way.
    Value { from: String, to: String },
    /// Something else is meant by the value, or by one in the list.
    Item { from: String, to: String },
    /// This has to stand beside it.
    Add(String),
    /// It is called something else, and its items end without this.
    Renamed {
        from: String,
        to: String,
        without: String,
    },
    /// The list has these, which do not go there.
    Without(Vec<String>),
}

impl fmt::Display for Fix {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Name { from, to } | Self::Value { from, to } | Self::Item { from, to } => {
                write!(f, "{from} -> {to}")
            }
            Self::Add(what) => write!(f, "with {what}"),
            Self::Renamed { from, to, without } => {
                write!(f, "{from} -> {to}, without {without}")
            }
            Self::Without(items) => match &items[..] {
                [one] => write!(f, "without {one}"),
                all => write!(f, "without {} and {} more", all[0], all.len() - 1),
            },
        }
    }
}

/// Something that was corrected.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Change {
    /// In the file as it was, from 1.
    pub line: usize,
    /// Node and parameter, as it was.
    pub setting: String,
    pub fix: Fix,
}

impl fmt::Display for Change {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "line {}, {}: {}", self.line, self.setting, self.fix)
    }
}

/// A file after [`Check::correct`].
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Corrected {
    /// Everything else in it is as it was, comments too.
    pub text: String,
    pub changes: Vec<Change>,
    /// Of the new text: what is left to be done by hand.
    pub check: Check,
}

impl Check {
    /// The file with everything corrected that has a [`Finding::fix`], one after
    /// the other. One that would keep Nav2 from starting is left out.
    ///
    /// Settings that were ignored so far take effect with that.
    pub fn correct(yaml: &str, known: &Known) -> RoboticsResult<Corrected> {
        Self::correct_from(yaml, None, known)
    }

    /// The same for a file that was for another version so far: a behavior tree also
    /// gets what it needs to do the same as before.
    pub fn correct_from(
        yaml: &str,
        from: Option<&Known>,
        known: &Known,
    ) -> RoboticsResult<Corrected> {
        if trees::is_tree(yaml) {
            return trees::correct(yaml, from, known);
        }
        let mut now = Corrected {
            text: yaml.to_string(),
            changes: Vec::new(),
            check: Self::parse(yaml, known)?,
        };
        let mut passed: Vec<Finding> = Vec::new();
        loop {
            // Those that take lines out come last, so that the others keep their numbers.
            let open = |f: &&Finding| f.fix.is_some() && !passed.contains(f);
            let mut all: Vec<&Finding> = now.check.findings.iter().filter(open).collect();
            all.sort_by_key(|f| match f.fix {
                Some(Fix::Without(_) | Fix::Add(_)) => (1, usize::MAX - f.line),
                _ => (0, f.line),
            });
            let Some(finding) = all.first().map(|&f| f.clone()) else {
                return Ok(now);
            };
            match now.after(&finding, known) {
                Some(next) => now = next,
                None => passed.push(finding),
            }
        }
    }
}

impl Corrected {
    /// With one more change, if that makes it better.
    fn after(&self, finding: &Finding, known: &Known) -> Option<Self> {
        let mut next = self.with(finding, known)?;
        // The value may have to be written in another way for the new name.
        if let Some(Fix::Name { to, .. }) = &finding.fix {
            let of = |f: &&Finding| {
                f.line == finding.line
                    && f.setting.ends_with(&to[..])
                    && matches!(f.fix, Some(Fix::Value { .. }))
            };
            let value = next.check.findings.iter().find(of).cloned();
            if let Some(value) = value {
                next = next.with(&value, known)?;
            }
        }
        let count = |c: &Check| (c.count(Outcome::Fails), c.count(Outcome::Ignored));
        let (before, after) = (count(&self.check), count(&next.check));
        (after.0 <= before.0 && after < before).then_some(next)
    }

    pub(super) fn with(&self, finding: &Finding, known: &Known) -> Option<Self> {
        let fix = finding.fix.as_ref()?;
        let text = apply(&self.text, finding.line, &finding.setting, fix)?;
        let mut changes = self.changes.clone();
        changes.push(Change {
            line: finding.line,
            setting: finding.setting.clone(),
            fix: fix.clone(),
        });
        Some(Self {
            check: Check::parse(&text, known).ok()?,
            text,
            changes,
        })
    }
}

/// The text with a change to the setting in this line, if that can be found there.
fn apply(text: &str, line: usize, setting: &str, fix: &Fix) -> Option<String> {
    let start: usize = text
        .split_inclusive('\n')
        .take(line - 1)
        .map(str::len)
        .sum();
    let all = lines(text);
    let next = all.iter().map(|l| l.number).find(|&n| n > line);
    let count = next.map_or(usize::MAX, |n| n - line);
    let rest = text[start..].split_inclusive('\n');
    let end = start + rest.take(count).map(str::len).sum::<usize>();
    // The name, and all of its value.
    let part = &text[start..end];
    let first = part.split_inclusive('\n').next()?;
    let code = without_comment(first.trim_end_matches(['\n', '\r']));
    let name = setting.rsplit(['.', ' ']).next()?;
    let (at, value) = place_of(code, name)?;
    let new = match fix {
        Fix::Name { from, to } => {
            debug_assert_eq!(from, name);
            format!("{}{to}{}", &part[..at], &part[at + from.len()..])
        }
        Fix::Value { from, to } => {
            // Over several lines it is not written like this.
            let after = &code[value..];
            let rest = after.trim_start().strip_prefix(&from[..])?;
            // Another setting may follow in the same line.
            if !rest.trim_start().is_empty() && !rest.trim_start().starts_with([',', '}']) {
                return None;
            }
            let from_at = code.len() - rest.len() - from.len();
            format!("{}{to}{}", &part[..from_at], &part[from_at + from.len()..])
        }
        Fix::Item { from, to } => {
            let at = value + word(&uncommented(part)[value..], from)?;
            format!("{}{to}{}", &part[..at], &part[at + from.len()..])
        }
        Fix::Add(what) => {
            let before = &code[..at];
            let own = before.trim().is_empty();
            match own {
                true => {
                    // On a line of its own, after all of the value.
                    let end = if first.ends_with("\r\n") {
                        "\r\n"
                    } else {
                        "\n"
                    };
                    let part = match part.ends_with('\n') {
                        true => part.to_string(),
                        false => format!("{part}{end}"),
                    };
                    format!("{part}{before}{what}{end}")
                }
                false => format!("{before}{what}, {}", &part[at..]),
            }
        }
        Fix::Renamed { from, to, without } => {
            let rest = &part[at + from.len()..];
            format!("{}{to}{}", &part[..at], rest.replace(&without[..], ""))
        }
        Fix::Without(items) => without(part, value, items)?,
    };
    Some(format!("{}{new}{}", &text[..start], &text[end..]))
}

/// Where the last part of a name is in a line, and where its value begins.
fn place_of(code: &str, name: &str) -> Option<(usize, usize)> {
    let mut found = None;
    let mut from = 0;
    while let Some(at) = word(&code[from..], name) {
        let (at, end) = (from + at, from + at + name.len());
        let after = code[end..].trim_start_matches(['"', '\'']).trim_start();
        if let Some(value) = after.strip_prefix(':') {
            // Twice in a line: which one is meant is not clear.
            if found.is_some() {
                return None;
            }
            found = Some((at, code.len() - value.len()));
        }
        from = end;
    }
    found
}

/// Where a word is that is no part of a longer one.
fn word(text: &str, wanted: &str) -> Option<usize> {
    let part = |c: char| c.is_alphanumeric() || c == '_' || c == ':' || c == '/';
    let mut all = text.match_indices(wanted);
    let whole = all.find(|(at, _)| {
        let after = &text[at + wanted.len()..];
        let ends = !after.starts_with(part) || after.starts_with(':') && !after.starts_with("::");
        ends && !text[..*at].ends_with(part)
    });
    whole.map(|(at, _)| at)
}

/// The same length, with blanks for the comments.
fn uncommented(text: &str) -> String {
    let each = text.split_inclusive('\n').map(|line| {
        let code = without_comment(line);
        format!("{code}{}", " ".repeat(line.len() - code.len()))
    });
    each.collect()
}

/// A setting without some items of its list, or nothing if none are left.
fn without(part: &str, value: usize, items: &[String]) -> Option<String> {
    let item_of = |line: &str| {
        let item = without_comment(line).trim().strip_prefix("- ")?;
        Some(plain(item).to_string())
    };
    let mut lines_of = part.split_inclusive('\n');
    let first = lines_of.next()?;
    let rest: Vec<&str> = lines_of.collect();
    if rest.iter().any(|l| item_of(l).is_some()) {
        let left = rest.iter().filter(|l| match item_of(l) {
            Some(item) => !items.contains(&item),
            None => true,
        });
        let left: Vec<&str> = left.copied().collect();
        let any = left.iter().any(|l| item_of(l).is_some());
        return Some(if any { first } else { "" }.to_string() + &left.concat());
    }
    let mut new = part.to_string();
    for item in items {
        let code = uncommented(&new);
        let mut at = value + word(&code[value..], item)?;
        let mut end = at + item.len();
        if code[..at].ends_with(['"', '\'']) {
            (at, end) = (at - 1, end + 1);
        }
        let after = code[end..].trim_start();
        if let Some(after) = after.strip_prefix(',') {
            end = code.len() - after.trim_start().len();
        } else if let Some(before) = code[..at].trim_end().strip_suffix(',') {
            at = before.len();
        }
        new.replace_range(at..end, "");
    }
    let code = uncommented(&new);
    let left = code[value..].trim();
    let empty = left.strip_prefix('[')?.strip_suffix(']')?.trim().is_empty();
    Some(if empty { String::new() } else { new })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn correct(yaml: &str) -> Corrected {
        Check::correct(yaml, &Known::default()).unwrap()
    }

    const WRONG: &str = r#"# My robot
controller_server:
  ros__parameters:
    controller_frequency: 20 # Hz, 20 is enough
    progress_checker_plugin: "progress_checker"
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "nav2_mppi_controller/MPPIController"   # good
      motion_model: diffdrive
      critics: [
        "GoalCritic", # GoalCritc
        "GoalAngelCritic"]
      GoalCritic: {cost_wieght: 5, enabled: "true"}
      vx_maxx: 1
velocity_smoother:
  ros__parameters:
    max_velocity: [0.5, 0, 2.0]
bt_navigator:
  ros__parameters:
    plugin_lib_names:
      - nav2_wait_action_bt_node
      # mine
      - my_node
      - "nav2_spin_action_bt_node"
    default_server_timeout: 20
"#;

    #[test]
    fn corrects_what_is_clear_and_keeps_the_rest() {
        let after = correct(WRONG);
        let expected = r#"# My robot
controller_server:
  ros__parameters:
    controller_frequency: 20.0 # Hz, 20 is enough
    progress_checker_plugins: [progress_checker]
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"   # good
      motion_model: DiffDrive
      critics: [
        "GoalCritic", # GoalCritc
        "GoalAngleCritic"]
      GoalCritic: {cost_weight: 5.0, enabled: true}
      vx_max: 1.0
velocity_smoother:
  ros__parameters:
    max_velocity: [0.5, 0.0, 2.0]
bt_navigator:
  ros__parameters:
    plugin_lib_names:
      # mine
      - my_node
    default_server_timeout: 20
"#;
        assert_eq!(after.text, expected);
        assert_eq!(after.check.count(Outcome::Fails), 0, "{}", after.check);
        assert_eq!(after.check.count(Outcome::Ignored), 0, "{}", after.check);
        let first = after.changes[0].to_string();
        let expected = "line 4, controller_server controller_frequency: 20 -> 20.0";
        assert_eq!(first, expected);
        // Nothing is left to do.
        assert_eq!(correct(&after.text).changes, []);
    }

    #[test]
    fn lines_may_end_as_on_windows() {
        let after = correct(&WRONG.replace('\n', "\r\n"));
        assert_eq!(after.text, correct(WRONG).text.replace('\n', "\r\n"));
    }

    #[test]
    fn a_list_goes_with_its_last_item() {
        let of = |list: &str| {
            let yaml = format!("bt_navigator:\n  ros__parameters:\n    plugin_lib_names: {list}\n    bt_loop_duration: 10\n");
            correct(&yaml).text.lines().nth(2).unwrap().to_string()
        };
        assert_eq!(of("[nav2_wait_action_bt_node]"), "    bt_loop_duration: 10");
        assert_eq!(
            of("\n    - nav2_wait_action_bt_node"),
            "    bt_loop_duration: 10"
        );
        assert_eq!(
            of("[mine, 'nav2_wait_action_bt_node']"),
            "    plugin_lib_names: [mine]"
        );
        assert_eq!(
            of("[nav2_wait_action_bt_node, mine] # x"),
            "    plugin_lib_names: [mine] # x"
        );
    }

    #[test]
    fn what_is_not_clear_stays() {
        for yaml in [
            // The right one is there as well.
            "velocity_smoother:\n  ros__parameters:\n    velocity_timeout: 0.3\n    velocity_timeuot: 0.5\n",
            // No number can be made of it.
            "velocity_smoother:\n  ros__parameters:\n    velocity_timeout: often\n",
            // Was it 0.26?
            "velocity_smoother:\n  ros__parameters:\n    max_velocity: [026, 0.0, 1.0]\n",
            // It could be two.
            "behavior_server:\n  ros__parameters:\n    glocal_footprint_topic: /mine\n",
            "amcl:\n  ros__parameters:\n    robot_model_type: \n",
        ] {
            let after = correct(yaml);
            assert_eq!(after.text, yaml);
            assert_eq!(after.changes, []);
            assert_eq!(after.check.findings.len(), 1, "{yaml}");
        }
        assert!(Check::correct("# nothing", &Known::default()).is_err());
    }

    #[test]
    fn corrections_for_a_version() {
        let fixed = |distro: &str, yaml: &str| {
            let after = Check::correct(yaml, &Known::of(distro).unwrap()).unwrap();
            assert_eq!(after.check.findings, [], "{distro}: {}", after.text);
            after.text
        };
        let bt = |names: &str| format!("bt_navigator:\n  ros__parameters:\n    {names}\n");
        let old = bt(
            "error_code_names:\n      - follow_path_error_code # mine\n      - \"dock_error_code\"",
        );
        let new = bt("error_code_name_prefixes:\n      - follow_path # mine\n      - \"dock\"");
        assert_eq!(fixed("jazzy", &old), old);
        assert_eq!(fixed("kilted", &old), new);

        // A plugin for the motion model, beside its name.
        let start = "controller_server:\n  ros__parameters:\n    controller_plugins: [F]\n    F:\n      plugin: \"nav2_mppi_controller::MPPIController\"\n      critics: [GoalCritic]\n";
        let old = format!("{start}      motion_model: \"DiffDrive\" # two wheels\n");
        assert_eq!(fixed("kilted", &old), old);
        let add = "      DiffDrive: {plugin: \"mppi::DiffDriveMotionModel\"}\n";
        assert_eq!(fixed("lyrical", &old), format!("{old}{add}"));
        // The last line may have no end.
        assert_eq!(fixed("lyrical", old.trim_end()), format!("{old}{add}"));
        let add = "      diff_drive: {plugin: \"mppi::DiffDriveMotionModel\"}\n";
        let beside = start.replace("      critics", &format!("{add}      critics"));
        assert_eq!(fixed("lyrical", start), beside);
        let short = "controller_server: {ros__parameters: {controller_plugins: [F], F: {plugin: \"nav2_mppi_controller::MPPIController\", critics: [GoalCritic], motion_model: Omni}}}\n";
        assert_eq!(
            fixed("lyrical", short),
            short.replace(
                "motion_model: Omni",
                "Omni: {plugin: \"mppi::OmniMotionModel\"}, motion_model: Omni"
            )
        );
        // It says something else where it is new, so it stays.
        let old = "behavior_server:\n  ros__parameters:\n    costmap_topic: a\n";
        assert_eq!(fixed("humble", old), old);
        assert_eq!(fixed("jazzy", old), old.replace("costmap", "local_costmap"));
    }
}
