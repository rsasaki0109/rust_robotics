//! Settings that Nav2 takes as they are, and that make trouble on the way.

use std::fmt;

use super::super::super::files::{items, plain};
use super::super::{number, show};
use super::fix::Corrected;
use super::{title, Check, Entry, Finding, Fix, Known, Outcome, DWB, MPPI};
use crate::core::RoboticsResult;

const RPP: &str = "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController";

/// Something to set otherwise, which was measured. Prints as a few lines.
///
/// Nothing is wrong with the file: see [`Check::findings`] for that.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Advice {
    /// In the file, from 1. Of the plugin or node if the setting is not in the file.
    pub line: usize,
    /// Node and parameter, such as `controller_server FollowPath.vx_max`.
    pub setting: String,
    /// What comes of it.
    pub what: String,
    /// What was seen with Nav2 1.3.14, before and after.
    pub seen: String,
    /// What to write instead, by node and parameter; see [`Check::take_advice`]. Empty if
    /// that depends on the robot, as `what` says.
    pub changes: Vec<(String, String)>,
    /// How to write that into the file, by line and setting.
    fixes: Vec<(usize, String, Fix)>,
}

impl fmt::Display for Advice {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "line {}, {}: {}", self.line, self.setting, self.what)?;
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

impl Check {
    /// The file with the [`advice`](Self::advice) taken, where that says what to write, after
    /// everything was corrected as by [`correct`](Self::correct).
    ///
    /// The robot drives in another way then, so look at the changes.
    pub fn take_advice(yaml: &str, known: &Known) -> RoboticsResult<Corrected> {
        let mut now = Self::correct(yaml, known)?;
        let mut passed: Vec<Advice> = Vec::new();
        loop {
            let open = |a: &&Advice| !a.fixes.is_empty() && !passed.contains(a);
            let Some(next) = now.check.advice.iter().find(open).cloned() else {
                return Ok(now);
            };
            match now.advised(&next, known) {
                Some(better) => now = better,
                None => passed.push(next),
            }
        }
    }
}

impl Corrected {
    /// With all that one asks for, if Nav2 takes that and it is no longer asked for.
    fn advised(&self, advice: &Advice, known: &Known) -> Option<Self> {
        let mut next = self.clone();
        // From the end, so that lines that are added do not move the others.
        let mut fixes = advice.fixes.clone();
        fixes.sort_by_key(|f| std::cmp::Reverse(f.0));
        for (line, setting, fix) in fixes {
            let finding = Finding {
                outcome: Outcome::Unused,
                line,
                setting,
                what: String::new(),
                fix: Some(fix),
            };
            next = next.with(&finding, known)?;
        }
        let bad = |c: &Check| c.count(Outcome::Fails) + c.count(Outcome::Ignored);
        let left = next.check.advice.len() < self.check.advice.len();
        (left && bad(&next.check) <= bad(&self.check)).then_some(next)
    }
}

/// A controller or costmap in the file, with the defaults for what it does not say.
struct Of<'a> {
    entries: &'a [Entry],
    known: &'a Known,
    node: &'a str,
    /// Such as `FollowPath`, or empty for the node itself.
    at: &'a str,
    owner: &'a str,
}

impl Of<'_> {
    fn full(&self, name: &str) -> String {
        match self.at {
            "" => name.to_string(),
            at => format!("{at}.{name}"),
        }
    }

    fn entry(&self, name: &str) -> Option<&Entry> {
        let full = self.full(name);
        let mut all = self.entries.iter().filter(|e| !e.replaced);
        all.find(|e| e.node == self.node && e.name == full)
    }

    /// As in the file, or else the default. Nothing if it is only known when launched.
    fn text(&self, name: &str) -> Option<String> {
        let given = self.entry(name).map(|e| e.value.clone());
        let given = given.or_else(|| Some(self.known.get(self.owner, name)?.default.clone()))?;
        (!given.contains("$(")).then(|| plain(&given).to_string())
    }

    fn number(&self, name: &str) -> Option<f64> {
        number(&self.text(name)?)
    }

    fn is(&self, name: &str) -> bool {
        self.text(name)
            .is_some_and(|v| ["true", "yes", "on"].contains(&&v.to_lowercase()[..]))
    }

    /// Whether it can turn on the spot. Not if it is not known.
    fn turns(&self) -> bool {
        let model = self.text("motion_model").unwrap_or_default();
        !model.to_lowercase().contains("ackermann")
    }

    /// Where to add what is not there.
    fn beside(&self) -> Option<&Entry> {
        let of = |e: &&Entry| {
            let own = e.node == self.node && !e.replaced;
            let rest = match self.at {
                "" => Some(&e.name[..]),
                at => e.name.strip_prefix(at).and_then(|n| n.strip_prefix('.')),
            };
            own && rest.is_some_and(|r| !r.contains('.'))
        };
        let all = || self.entries.iter().filter(of);
        all().find(|e| e.name.ends_with("plugin")).or(all().next())
    }

    /// What to write, and how.
    fn to(&self, name: &str, value: String) -> Option<Change> {
        let setting = title(self.node, &self.full(name));
        let (line, at, fix) = match self.entry(name) {
            Some(e) => {
                let (from, to) = (e.value.clone(), value.clone());
                (e.line, setting.clone(), Fix::Value { from, to })
            }
            None => {
                let beside = self.beside()?;
                let add = Fix::Add(format!("{name}: {value}"));
                (beside.line, title(self.node, &beside.name), add)
            }
        };
        Some(Change {
            said: (setting, value),
            fix: (line, at, fix),
        })
    }

    fn line(&self, name: &str) -> usize {
        let entry = self.entry(name).or_else(|| self.beside());
        entry.map_or(1, |e| e.line)
    }

    fn advise(&self, name: &str, what: String, seen: &str, changes: Vec<Option<Change>>) -> Advice {
        // All or nothing.
        let changes: Option<Vec<Change>> = changes.into_iter().collect();
        let (changes, fixes) = changes
            .unwrap_or_default()
            .into_iter()
            .map(|c| (c.said, c.fix))
            .unzip();
        Advice {
            line: self.line(name),
            setting: title(self.node, &self.full(name)),
            what,
            seen: seen.to_string(),
            changes,
            fixes,
        }
    }
}

struct Change {
    said: (String, String),
    fix: (usize, String, Fix),
}

/// As a number with a point.
fn pointed(value: f64) -> String {
    let text = show(value);
    match text.contains('.') {
        true => text,
        false => text + ".0",
    }
}

/// What there is to say about a file whose settings were found to belong to these: node,
/// place in it, and owner in the table.
pub(super) fn all(
    owned: &[(String, String, String)],
    entries: &[Entry],
    known: &Known,
) -> Vec<Advice> {
    let of = |owner: &str| {
        let owner = owner.to_string();
        owned.iter().filter(move |o| o.2 == owner).map(move |o| Of {
            entries,
            known,
            node: &o.0,
            at: &o.1,
            owner: &o.2,
        })
    };
    let costmaps: Vec<Of> = of("costmap").collect();
    let costmap = |name: &str| costmaps.iter().find(|c| c.node.ends_with(name));
    let smoother = of("velocity_smoother").find(|s| s.at.is_empty());
    let mut advice = Vec::new();
    for c in of(MPPI) {
        advice.extend(inversion(&c));
        advice.extend(backwards(&c));
        advice.extend(speed(&c, costmap("local_costmap"), smoother.as_ref()));
        advice.extend(acceleration(&c, smoother.as_ref()));
    }
    for c in of(RPP) {
        advice.extend(turning(&c));
    }
    for c in costmaps.iter() {
        for layer in of("nav2_costmap_2d::InflationLayer").filter(|l| l.node == c.node) {
            advice.extend(inflation(c, &layer));
        }
    }
    let controllers: Vec<Of> = [MPPI, RPP, DWB].into_iter().flat_map(of).collect();
    for p in of("nav2_controller::SimpleProgressChecker") {
        advice.extend(progress(&p, &controllers, smoother.as_ref()));
    }
    advice.sort_by_key(|a| a.line);
    advice
}

/// How fast the robot can be told to go.
fn fastest(c: &Of, smoother: Option<&Of>) -> Option<f64> {
    let name = match c.owner {
        MPPI => "vx_max",
        RPP => "desired_linear_vel",
        _ => "max_vel_x",
    };
    let most = smoother.and_then(|s| list(&s.text("max_velocity")?)?.first().copied());
    let own = c.number(name)?;
    Some(most.map_or(own, |m| m.min(own)))
}

fn list(value: &str) -> Option<Vec<f64>> {
    items(value).into_iter().map(number).collect()
}

/// Paths that turn back: MPPI looks past the turn, and stands between the two ways.
fn inversion(c: &Of) -> Option<Advice> {
    // It is elsewhere in later versions, where this was not measured.
    c.known.get(c.owner, "enforce_path_inversion")?;
    if c.text("enforce_path_inversion")? != "false" {
        return None;
    }
    Some(c.advise(
        "enforce_path_inversion",
        "where a path turns back on itself, as into a room and out again with NavigateThroughPoses, the robot all but stands before the turn, and may give up".into(),
        "into three rooms and out again, 168 s, 226 s and given up after 205 s; with true 78 s, 83 s and 90 s",
        vec![c.to("enforce_path_inversion", "true".into())],
    ))
}

/// A way that begins behind the robot, all of which it may drive backwards.
fn backwards(c: &Of) -> Option<Advice> {
    let weight = "PreferForwardCritic.cost_weight";
    let listed = c.text("critics")?.contains("PreferForwardCritic");
    let now = c.number(weight)?;
    let listed = listed && c.is("PreferForwardCritic.enabled");
    if !listed || now >= 10.0 || c.number("vx_min")? >= 0.0 || !c.turns() {
        return None;
    }
    Some(c.advise(
        weight,
        "when the way begins behind it the robot drives backwards for a while before it turns round, or all of the way if it may drive fast, also if it sees nothing there".into(),
        "14 m with the goal behind it took 38 to 44 s, 2 m of them backwards; with 20.0 it was 34 s and none; at 1 m/s 52 s, all of it backwards, and 20 s",
        vec![c.to(weight, "20.0".into())],
    ))
}

/// A speed that MPPI does not reach with the rest as it is.
fn speed(c: &Of, costmap: Option<&Of>, smoother: Option<&Of>) -> Option<Advice> {
    let wanted = c.number("vx_max")?;
    let most = fastest(c, smoother)?;
    if most < 0.6 {
        return None;
    }
    let ahead = wanted * c.number("model_dt")? * c.number("time_steps")?;
    let (spread, needed) = (c.number("vx_std")?, 0.4 * wanted);
    let mut lacks = Vec::new();
    let mut changes = Vec::new();
    if spread < 0.9 * needed {
        lacks.push(format!("vx_std is {}", show(spread)));
        changes.push(c.to("vx_std", pointed((needed * 100.0).round() / 100.0)));
    }
    let up = |v: f64| (v * 10.0 - 1e-6).ceil() / 10.0;
    if let Some(prune) = c.number("prune_distance").filter(|p| *p < 0.9 * ahead) {
        lacks.push(format!("prune_distance is {}", show(prune)));
        changes.push(c.to("prune_distance", pointed(up(ahead))));
    }
    if let Some(costmap) = costmap {
        for name in ["width", "height"] {
            let Some(size) = costmap.number(name).filter(|s| *s < 1.8 * ahead) else {
                continue;
            };
            let wide = (2.0 * ahead).ceil() + 1.0;
            lacks.push(format!("the local costmap has a {name} of {}", show(size)));
            changes.push(costmap.to(name, show(wide)));
        }
    }
    if lacks.is_empty() {
        return None;
    }
    let what = format!(
        "the robot does not get to {} m/s: MPPI thinks {} m ahead for that, and {}",
        show(wanted),
        show(ahead),
        lacks.join(", ")
    );
    Some(c.advise("vx_max", what, "14 m with vx_max: 1.0 took 29 s, and the robot never got over 0.6 m/s; with the changes 16 s, at 1.0 m/s, three times out of three", changes))
}

/// The limits of a slow robot, in the wrong place.
fn acceleration(c: &Of, smoother: Option<&Of>) -> Option<Advice> {
    let (forward, turning) = (c.number("ax_max")?, c.number("az_max")?);
    if forward.abs() > 0.5 && turning.abs() > 1.0 {
        return None;
    }
    let mut changes = Vec::new();
    let name = if turning.abs() <= 1.0 {
        "az_max"
    } else {
        "ax_max"
    };
    if forward.abs() <= 0.5 {
        changes.push(c.to("ax_max", "3.0".into()));
        changes.push(c.to("ax_min", "-3.0".into()));
    }
    if turning.abs() <= 1.0 {
        changes.push(c.to("az_max", "3.5".into()));
    }
    // What the robot can do has to be said there instead.
    if let Some(s) = smoother {
        for (name, sign) in [("max_accel", 1.0), ("max_decel", -1.0)] {
            let now = s
                .text(name)
                .and_then(|t| list(&t))
                .filter(|l| l.len() == 3)?;
            let least = |v: f64, own: f64| sign * v.abs().min(own.abs());
            let new = [least(now[0], forward), now[1], least(now[2], turning)];
            if new[..] != now[..] {
                let new = new.map(pointed).join(", ");
                changes.push(s.to(name, format!("[{new}]")));
            }
        }
    } else {
        changes.clear();
    }
    let what = "MPPI hardly gets away from where it stands with so little, and waits in the way or turns on the spot; the limits of the robot can be in the velocity_smoother instead";
    Some(c.advise(name, what.into(), "of nine drives with 0.4 m/s2 and 0.6 rad/s2 here, five had not arrived after 90 s; with that in the velocity_smoother instead all did, in 21 to 32 s", changes))
}

/// Curves where the robot could turn on the spot.
fn turning(c: &Of) -> Option<Advice> {
    if c.text("use_rotate_to_heading")? != "false" || c.is("allow_reversing") {
        return None;
    }
    Some(c.advise(
        "use_rotate_to_heading",
        "when the way begins behind it the robot drives a curve, and another one if that does not fit; true is better unless it cannot turn on the spot".into(),
        "six drives took 25 to 75 s; with true 14 to 23 s",
        Vec::new(),
    ))
}

/// Less room around things than the robot takes up.
fn inflation(costmap: &Of, layer: &Of) -> Option<Advice> {
    let now = layer.number("inflation_radius")?;
    let corners = costmap.text("footprint").map(|t| {
        let text = t.replace(['[', ']'], " ");
        let all: Vec<f64> = text.split([',', ' ']).filter_map(number).collect();
        all.chunks_exact(2)
            .map(|c| c[0].hypot(c[1]))
            .collect::<Vec<_>>()
    });
    let corners = corners.filter(|c| c.len() > 2);
    let (size, which) = match &corners {
        Some(all) => (
            all.iter().copied().fold(0.0, f64::max),
            "from its middle to its corners",
        ),
        None => (costmap.number("robot_radius")?, "its radius"),
    };
    if now >= size || layer.text("enabled").as_deref() == Some("false") {
        return None;
    }
    let what = format!(
        "that is less than the robot is, {} m {which}, so that nothing keeps it away from walls",
        show(size)
    );
    let better = pointed(((size + 0.2).max(0.7) * 20.0).ceil() / 20.0);
    let seen = match corners {
        Some(_) => "a robot of 0.9 m by 0.4 m with 0.25 touched walls in two runs of two and did not get out of a room; with 0.7 it did neither",
        None => "a robot with a radius of 0.22 and 0.2 here came within 1 to 9 mm of walls in three runs of three; with 0.7 it kept 0.19 m, and took a third longer",
    };
    Some(layer.advise(
        "inflation_radius",
        what,
        seen,
        vec![layer.to("inflation_radius", better)],
    ))
}

/// Further than the robot gets in that time.
fn progress(p: &Of, controllers: &[Of], smoother: Option<&Of>) -> Option<Advice> {
    let (radius, time) = (
        p.number("required_movement_radius")?,
        p.number("movement_time_allowance")?,
    );
    let speeds = controllers.iter().map(|c| fastest(c, smoother));
    let speed = speeds.flatten().filter(|v| *v > 0.0).reduce(f64::min)?;
    if time < 0.0 || speed * time >= radius {
        return None;
    }
    let what = format!(
        "{} s are too short for the {} m that it asks for: at {} m/s the robot gets {} m far, and every drive is given up or begun again",
        show(time), show(radius), show(speed), show(speed * time)
    );
    let better = pointed((4.0 * radius / speed).ceil());
    Some(p.advise(
        "movement_time_allowance",
        what,
        "at 0.2 m/s with 2 s, three drives of three were given up; with 10 s all arrived",
        vec![p.to("movement_time_allowance", better)],
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// As the parameters that come with Nav2, as far as it matters here.
    const SHIPPED: &str = r#"controller_server:
  ros__parameters:
    controller_frequency: 20.0
    progress_checker_plugins: ["progress_checker"]
    controller_plugins: ["FollowPath"]
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.5
      movement_time_allowance: 10.0
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController" # the best
      time_steps: 56
      model_dt: 0.05
      ax_max: 3.0
      ax_min: -3.0
      az_max: 3.5
      vx_std: 0.2
      vx_max: 0.5
      vx_min: -0.35
      prune_distance: 1.7
      motion_model: "DiffDrive"
      critics: ["GoalCritic", "PreferForwardCritic"]
      PreferForwardCritic:
        enabled: true
        cost_weight: 5.0
local_costmap:
  local_costmap:
    ros__parameters:
      width: 3
      height: 3
      robot_radius: 0.22
      plugins: ["inflation_layer"]
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        inflation_radius: 0.7
velocity_smoother:
  ros__parameters:
    max_velocity: [0.5, 0.0, 2.0]
    max_accel: [2.5, 0.0, 3.2]
    max_decel: [-2.5, 0.0, -3.2]
"#;
    const MPPI_LINES: std::ops::Range<usize> = 10..25;

    fn changed(all: &[(&str, &str)]) -> String {
        let mut yaml = SHIPPED.to_string();
        for (from, to) in all {
            assert_eq!(yaml.matches(from).count(), 1, "{from}");
            yaml = yaml.replace(from, to);
        }
        yaml
    }

    /// The same with a controller that looks at one point ahead.
    fn pursuing(settings: &str) -> String {
        let lines = SHIPPED.lines().enumerate();
        let mut left: Vec<String> = lines
            .filter(|(k, _)| !MPPI_LINES.contains(k))
            .map(|(_, l)| l.to_string())
            .collect();
        let new = format!("      plugin: \"{RPP}\"\n{settings}");
        left.insert(MPPI_LINES.start, new.trim_end().to_string());
        left.join("\n") + "\n"
    }

    fn check(yaml: &str) -> Check {
        let check = Check::parse(yaml, &Known::default()).unwrap();
        assert_eq!(check.findings, [], "{check}");
        check
    }

    fn names(yaml: &str) -> Vec<String> {
        let all = check(yaml).advice.into_iter();
        all.map(|a| a.setting.split(['.', ' ']).next_back().unwrap().to_string())
            .collect()
    }

    fn tuned(yaml: &str) -> Corrected {
        let after = Check::take_advice(yaml, &Known::default()).unwrap();
        assert_eq!(after.check.findings, [], "{}", after.check);
        after
    }

    const ALWAYS: [&str; 2] = ["enforce_path_inversion", "cost_weight"];

    #[test]
    fn what_is_shipped_has_two() {
        let all = check(SHIPPED);
        assert_eq!(names(SHIPPED), ALWAYS);
        // One of them is not in the file, and named at the controller.
        assert_eq!(all.advice[0].line, 11);
        assert_eq!(all.advice[1].line, 25);
        let said = all.to_string();
        assert!(said.contains("trouble on the way:\n  line 11, controller_server FollowPath.enforce_path_inversion: where a path turns back"), "{said}");
        assert!(said.contains("better: controller_server FollowPath.enforce_path_inversion: true\n    measured: into three rooms"), "{said}");
        assert!(said.ends_with("trouble on the way: 2"), "{said}");

        let after = tuned(SHIPPED);
        assert_eq!(after.check.advice, []);
        assert!(!after.check.to_string().contains("trouble"));
        let expected = SHIPPED
            .replace(
                "# the best\n",
                "# the best\n      enforce_path_inversion: true\n",
            )
            .replace("cost_weight: 5.0", "cost_weight: 20.0");
        assert_eq!(after.text, expected);
        assert_eq!(after.changes.len(), 2);
        // To correct a file leaves that alone.
        let same = Check::correct(SHIPPED, &Known::default()).unwrap();
        assert_eq!(same.text, SHIPPED);
    }

    #[test]
    fn a_robot_that_is_to_drive_fast() {
        let fast = [
            ("vx_max: 0.5", "vx_max: 1.0"),
            ("[0.5, 0.0, 2.0]", "[1.0, 0.0, 2.0]"),
        ];
        let yaml = changed(&fast);
        let speed = &check(&yaml).advice[1];
        assert_eq!(speed.setting, "controller_server FollowPath.vx_max");
        let what = "the robot does not get to 1 m/s: MPPI thinks 2.8 m ahead for that, and vx_std is 0.2, prune_distance is 1.7, the local costmap has a width of 3, the local costmap has a height of 3";
        assert_eq!(speed.what, what);
        let text = tuned(&yaml).text;
        for there in [
            "vx_std: 0.4",
            "prune_distance: 2.8",
            "width: 7",
            "height: 7",
        ] {
            assert!(text.contains(there), "{there} in {text}");
        }
        // Not if it is held back elsewhere, which is said as a finding.
        let held = Check::parse(&changed(&fast[..1]), &Known::default()).unwrap();
        assert_eq!((held.advice.len(), held.findings.len()), (2, 1), "{held}");
    }

    #[test]
    fn a_slow_robot_says_so_in_the_right_place() {
        let yaml = changed(&[
            ("ax_max: 3.0", "ax_max: 0.4"),
            ("ax_min: -3.0", "ax_min: -0.4"),
            ("az_max: 3.5", "az_max: 0.6"),
        ]);
        assert_eq!(names(&yaml)[1], "az_max");
        let text = tuned(&yaml).text;
        let expected = SHIPPED
            .replace("[2.5, 0.0, 3.2]", "[0.4, 0.0, 0.6]")
            .replace("[-2.5, 0.0, -3.2]", "[-0.4, 0.0, -0.6]");
        assert_eq!(text, tuned(&expected).text);
        // Nowhere to say it: that is left to the person.
        let at = yaml.find("velocity_smoother").unwrap();
        let alone = check(&yaml[..at]);
        assert_eq!(alone.advice[1].changes, []);
        assert!(tuned(&yaml[..at]).text.contains("az_max: 0.6"));
        assert_eq!(names(&changed(&[("az_max: 3.5", "az_max: 1.5")])), ALWAYS);
    }

    #[test]
    fn room_for_the_robot() {
        let small = changed(&[("inflation_radius: 0.7", "inflation_radius: 0.2")]);
        let advice = &check(&small).advice;
        assert_eq!(advice.len(), 3);
        assert!(
            advice[2].what.contains("0.22 m its radius"),
            "{}",
            advice[2]
        );
        assert!(tuned(&small).text.contains("inflation_radius: 0.7"));
        let long = [
            (
                "robot_radius: 0.22",
                "footprint: \"[[0.45, 0.2], [0.45, -0.2], [-0.45, -0.2], [-0.45, 0.2]]\"",
            ),
            ("inflation_radius: 0.7", "inflation_radius: 0.45"),
        ];
        let advice = &check(&changed(&long)).advice[2];
        assert!(
            advice
                .what
                .contains("0.4924 m from its middle to its corners"),
            "{advice}"
        );
        assert!(advice.seen.contains("0.9 m by 0.4 m"));
        assert_eq!(names(&changed(&long[..1])), ALWAYS);
    }

    #[test]
    fn time_to_get_on() {
        let slow = [
            ("vx_max: 0.5", "vx_max: 0.1"),
            ("allowance: 10.0", "allowance: 4.0"),
        ];
        let yaml = changed(&slow);
        assert_eq!(names(&yaml)[0], "movement_time_allowance");
        assert!(tuned(&yaml).text.contains("movement_time_allowance: 20.0"));
        assert_eq!(names(&changed(&slow[1..])), ALWAYS);
    }

    #[test]
    fn pursuit_of_a_point() {
        assert_eq!(names(&pursuing("")), [""; 0]);
        let curves = pursuing("      use_rotate_to_heading: false\n");
        assert_eq!(names(&curves), ["use_rotate_to_heading"]);
        // It may be one that steers.
        assert_eq!(tuned(&curves).text, curves);
        let back = "      use_rotate_to_heading: false\n      allow_reversing: true\n";
        assert_eq!(names(&pursuing(back)), [""; 0]);
    }

    #[test]
    fn not_where_it_says_nothing() {
        // Only known when it is launched.
        let open = changed(&[
            ("vx_max: 0.5", "vx_max: $(var speed)"),
            ("inflation_radius: 0.7", "inflation_radius: $(var room)"),
            ("robot_radius: 0.22", "robot_radius: $(var size)"),
        ]);
        assert_eq!(names(&open), ALWAYS);
        // One that steers has to drive backwards, and one that cannot does not.
        for (from, to) in [("DiffDrive", "Ackermann"), ("vx_min: -0.35", "vx_min: 0.0")] {
            assert_eq!(names(&changed(&[(from, to)])), ALWAYS[..1], "{to}");
        }
        // It is another plugin in Lyrical, which was not measured.
        let lyrical = Known::of("lyrical").unwrap();
        let there = Check::parse(SHIPPED, &lyrical).unwrap();
        assert!(
            !there.to_string().contains("enforce_path_inversion"),
            "{there}"
        );
        // What is different with another version is another question.
        let upgrade = Check::upgrade(SHIPPED, &Known::default(), &lyrical).unwrap();
        assert_eq!(upgrade.check.advice, []);
    }
}
