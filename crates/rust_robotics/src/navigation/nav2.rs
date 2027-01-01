//! The settings of a robot that drives with Nav2 already, from the
//! `nav2_params.yaml` that it is started with:
//!
//! ```no_run
//! # use rust_robotics::navigation::{nav2::Nav2Params, Navigator, OccupancyMap};
//! # fn demo(map: &OccupancyMap) -> Result<(), Box<dyn std::error::Error>> {
//! let params = Nav2Params::read("nav2_params.yaml")?;
//! println!("{params}");
//! let mut navigator = Navigator::new(params.config, map)?;
//! # Ok(())
//! # }
//! ```
//!
//! What describes the robot and how close it may come is taken over: its shape,
//! speeds and accelerations, tolerances, ranges and safety distances. Weights
//! and other tuning of Nav2's planners and controllers mean nothing here. Nothing is
//! dropped in silence: what is not in [`taken`](Nav2Params::taken) is in
//! [`left`](Nav2Params::left), and what makes a difference is in
//! [`cautions`](Nav2Params::cautions), with names that look misspelt, which Nav2
//! ignores without a word.
//!
//! The parameters that come with Nav2 give the default [`NavigatorConfig`].

pub mod check;

use std::cell::{Cell, RefCell};
use std::fmt;
use std::path::Path;

use super::files::{read_text, Settings};
use super::*;

/// The default of `cost_scaling_factor` in Nav2's parameter file. Costs count
/// differently here, so that ours goes with it in proportion.
const SHIPPED_SCALING: f64 = 3.0;
/// Smallest `goal_tolerance` with which every goal was reached at the first
/// try, with the shapes and limits of several robots \[m\].
const CLOSEST: f64 = 0.1;
/// Stands for a time that never ends \[s\].
const FOR_EVER: f64 = 1e6;

/// A setting that was taken over.
#[derive(Debug, Clone, PartialEq)]
pub struct Taken {
    /// Node and parameter, such as `controller_server FollowPath.vx_max`.
    pub setting: String,
    pub value: String,
    /// What it sets here.
    pub becomes: String,
}

/// Something that the robot will do differently, or that looks wrong.
#[derive(Debug, Clone, PartialEq)]
pub struct Caution {
    /// Node and parameter.
    pub setting: String,
    pub why: String,
}

/// Settings of a node that have no use here.
#[derive(Debug, Clone, PartialEq)]
pub struct Left {
    pub node: String,
    pub settings: Vec<String>,
    pub why: String,
}

/// What [`Navigator`] takes from the parameter file of Nav2. Prints as a
/// report.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Nav2Params {
    pub config: NavigatorConfig,
    /// Where the laser scans of the costmaps come from.
    pub scan_topic: Option<String>,
    pub odom_topic: Option<String>,
    /// Where the stick is heard while somebody [drives by hand](Navigator::drive_by_hand).
    pub teleop_topic: Option<String>,
    /// From the filters in the file, if it was read with [`read`](Self::read)
    /// and their masks are there; for [`Navigator::set_zones`].
    pub zones: Zones,
    /// The file has such filters, but not what they need, so that
    /// [`zones`](Self::zones) lacks them.
    pub zones_missing: bool,
    /// How long to stand still at each waypoint \[s\].
    pub waypoint_pause: f64,
    /// Whether to leave out the other waypoints if one cannot be reached.
    pub stop_on_failure: bool,
    pub taken: Vec<Taken>,
    pub cautions: Vec<Caution>,
    pub left: Vec<Left>,
}

impl Nav2Params {
    /// Read a parameter file. Fails if there is nothing of Nav2 in it, or a value
    /// that is needed is not a valid one.
    pub fn read(yaml: impl AsRef<Path>) -> RoboticsResult<Self> {
        let yaml = yaml.as_ref();
        let new = Self::from_text(&read_text(yaml)?, Some(yaml));
        new.map_err(|e| match e {
            RoboticsError::InvalidParameter(e) => invalid(&format!("{}: {e}", yaml.display())),
            e => e,
        })
    }

    /// The same from the text of such a file.
    pub fn parse(yaml: &str) -> RoboticsResult<Self> {
        Self::from_text(yaml, None)
    }

    fn from_text(yaml: &str, path: Option<&Path>) -> RoboticsResult<Self> {
        let file = File::new(yaml);
        if !NODES.iter().any(|n| file.has(n)) {
            return Err(invalid(
                "there are no parameters of Nav2's controller_server or costmaps in it",
            ));
        }
        let mut params = Self {
            config: NavigatorConfig::default(),
            scan_topic: None,
            odom_topic: file.get("bt_navigator", "odom_topic").map(String::from),
            teleop_topic: None,
            zones: Zones::new(),
            zones_missing: false,
            waypoint_pause: 0.0,
            stop_on_failure: false,
            taken: Vec::new(),
            cautions: Vec::new(),
            left: Vec::new(),
        };
        if let Some(topic) = params.odom_topic.clone() {
            params.took("bt_navigator odom_topic", &topic, "odom_topic");
        }
        params.shape(&file)?;
        params.speeds(&file)?;
        params.goals(&file)?;
        params.costmaps(&file, path)?;
        params.behaviors(&file)?;
        params.collision_monitor(&file)?;
        params.waypoints(&file)?;
        params.others(&file);
        params.misspelt(&file);
        params.leave(&file);
        Ok(params)
    }

    fn took(&mut self, setting: &str, value: &str, becomes: &str) {
        self.taken.push(Taken {
            setting: setting.into(),
            value: value.into(),
            becomes: becomes.into(),
        });
    }

    fn mind(&mut self, setting: &str, why: impl Into<String>) {
        self.cautions.push(Caution {
            setting: setting.into(),
            why: why.into(),
        });
    }

    /// Take a number over, if it is there.
    fn number(
        &mut self,
        file: &File,
        (node, name): (&str, &str),
        becomes: &str,
        to: impl FnOnce(&mut NavigatorConfig, f64),
    ) -> RoboticsResult<()> {
        if let Some(value) = file.number(node, name)? {
            to(&mut self.config, value);
            self.took(&format!("{node} {name}"), &show(value), becomes);
        }
        Ok(())
    }

    /// What to do at each of several goals.
    fn waypoints(&mut self, file: &File) -> RoboticsResult<()> {
        let node = "waypoint_follower";
        if let Some(value) = file.get(node, "stop_on_failure") {
            self.stop_on_failure = file.is(node, "stop_on_failure");
            self.took(&format!("{node} stop_on_failure"), value, "stop_on_failure");
        }
        let id = file.get(node, "waypoint_task_executor_plugin");
        let id = id.unwrap_or("wait_at_waypoint").to_string();
        let plugin = file.get(node, &format!("{id}.plugin")).unwrap_or("");
        if !(plugin.is_empty() || plugin.ends_with("WaitAtWaypoint")) {
            self.mind(
                &format!("{node} {id}.plugin"),
                format!("'{plugin}' is not run; the robot only comes to each waypoint"),
            );
            return Ok(());
        }
        let name = format!("{id}.waypoint_pause_duration");
        let pause = file.number(node, &name)?;
        let enabled = file.get(node, &format!("{id}.enabled")).is_none()
            || file.is(node, &format!("{id}.enabled"));
        if let Some(pause) = pause.filter(|_| enabled) {
            self.waypoint_pause = 1e-3 * pause.max(0.0);
            self.took(&format!("{node} {name}"), &show(pause), "waypoint_pause");
        }
        Ok(())
    }

    fn shape(&mut self, file: &File) -> RoboticsResult<()> {
        let mut found: Vec<(&str, Outline, f64)> = Vec::new();
        for costmap in COSTMAPS {
            // As in Nav2, the outline counts if there are both.
            let corners = file.get(costmap, "footprint");
            let corners = corners.filter(|c| !matches!(c.trim(), "" | "[]"));
            let radius = file.number(costmap, "robot_radius")?;
            let padding = file.number(costmap, "footprint_padding")?.unwrap_or(0.0);
            let outline = match (corners, radius) {
                (Some(corners), _) => {
                    let corners: String = corners.chars().filter(|c| !c.is_whitespace()).collect();
                    // Without quotes the outer brackets are gone.
                    let corners = match corners.starts_with("[[") {
                        true => corners,
                        false => format!("[{corners}]"),
                    };
                    let outline = Footprint::from_nav2(&corners);
                    Outline::Corners(outline.map_err(|e| named(costmap, "footprint", &e))?)
                }
                (None, Some(radius)) => Outline::Radius(radius),
                (None, None) => continue,
            };
            found.push((costmap, outline, padding));
        }
        if let [(_, a, _), (_, b, _)] = &found[..] {
            if a != b {
                self.mind(
                    "local_costmap, global_costmap",
                    "the robot has another shape in each; the outline is used if one of them has one, else the larger radius",
                );
            }
        }
        // Corners say more than a radius.
        let size = |o: &Outline| match o {
            Outline::Corners(_) => f64::INFINITY,
            Outline::Radius(r) => *r,
        };
        let best = found
            .into_iter()
            .reduce(|a, b| if size(&b.1) > size(&a.1) { b } else { a });
        let Some((costmap, outline, padding)) = best else {
            self.mind(
                "local_costmap robot_radius",
                format!(
                    "the size of the robot is not in the file; {} m is assumed",
                    show(self.config.robot_radius)
                ),
            );
            return Ok(());
        };
        let more = match padding > 0.0 {
            true => format!(", with footprint_padding {}", show(padding)),
            false => String::new(),
        };
        match outline {
            Outline::Corners(corners) => {
                let text = file.get(costmap, "footprint").unwrap_or_default();
                self.took(
                    &format!("{costmap} footprint"),
                    text,
                    &format!("footprint{more}"),
                );
                self.config.footprint = Some(corners.padded(padding.max(0.0)));
            }
            Outline::Radius(radius) => {
                self.took(
                    &format!("{costmap} robot_radius"),
                    &show(radius),
                    &format!("robot_radius{more}"),
                );
                self.config.robot_radius = radius + padding.max(0.0);
            }
        }
        Ok(())
    }

    /// From the controller, and the velocity smoother behind it.
    fn speeds(&mut self, file: &File) -> RoboticsResult<()> {
        let node = "controller_server";
        let plugins = file.list(node, "controller_plugins");
        let id = plugins.first().cloned().unwrap_or("FollowPath".into());
        if plugins.len() > 1 {
            self.mind(
                "controller_server controller_plugins",
                format!("only the limits of the first one, {id}, are taken"),
            );
        }
        let of = |name: &str| format!("{id}.{name}");
        let mut plugin = file.get(node, &of("plugin")).unwrap_or("").to_string();
        if plugin.contains("RotationShim") {
            // Its controller has the same name.
            let primary = file
                .get(node, &of("primary_controller"))
                .or_else(|| file.get(node, &of("primary_controller.plugin")));
            plugin = primary.unwrap_or("").to_string();
        }
        // Forwards, backwards, turning, and how fast these change.
        let names: [&str; 5] = if plugin.contains("MPPI") {
            ["vx_max", "vx_min", "wz_max", "ax_max", "az_max"]
        } else if plugin.contains("DWB") {
            [
                "max_vel_x",
                "min_vel_x",
                "max_vel_theta",
                "acc_lim_x",
                "acc_lim_theta",
            ]
        } else if plugin.contains("RegulatedPurePursuit") {
            ["desired_linear_vel", "", "", "", "max_angular_accel"]
        } else if plugin.contains("Graceful") {
            ["v_linear_max", "", "v_angular_max", "", ""]
        } else {
            if file.has(node) {
                self.mind(
                    &format!("{node} {}", of("plugin")),
                    format!("the limits of '{plugin}' are not known here; those of the velocity_smoother count, or the defaults"),
                );
            }
            [""; 5]
        };
        let mut limits: [Option<(f64, String)>; 5] = Default::default();
        for (limit, name) in limits.iter_mut().zip(names) {
            if !name.is_empty() {
                *limit = file.number(node, &of(name))?.map(|v| (v, of(name)));
            }
        }
        if plugin.contains("RegulatedPurePursuit") && !file.is(node, &of("allow_reversing")) {
            limits[1] = Some((0.0, of("allow_reversing")));
        }
        let mut limits =
            limits.map(|l| l.map(|(v, name): (f64, String)| (v, format!("{node} {name}"))));

        // Whatever the controller asks for, these cut off.
        let smoother = "velocity_smoother";
        for (name, forward, turning) in [
            ("max_velocity", 0, 2),
            ("min_velocity", 1, 2),
            ("max_accel", 3, 4),
            ("max_decel", 3, 4),
        ] {
            let Some(values) = file.numbers(smoother, name)? else {
                continue;
            };
            let [x, _, turn] = values[..] else {
                return Err(named(smoother, name, &"it must be three numbers"));
            };
            for (k, value) in [(forward, x), (turning, turn.abs())] {
                // Only backwards is negative.
                let value = if k == 1 { value } else { value.abs() };
                let tighter = limits[k]
                    .as_ref()
                    .map_or(true, |(v, _)| value.abs() < v.abs());
                if tighter {
                    limits[k] = Some((value, format!("{smoother} {name}")));
                }
            }
        }
        let c = &mut self.config.controller;
        for (limit, (to, becomes)) in limits.into_iter().zip([
            (&mut c.vx_max, "controller.vx_max"),
            (&mut c.vx_min, "controller.vx_min"),
            (&mut c.wz_max, "controller.wz_max"),
            (&mut c.ax_max, "controller.ax_max"),
            (&mut c.az_max, "controller.az_max"),
        ]) {
            let Some((value, setting)) = limit else {
                continue;
            };
            // A lowest speed may be for going forwards.
            let value = match becomes.ends_with("vx_min") {
                true => value.min(0.0),
                false => value,
            };
            *to = value;
            self.taken.push(Taken {
                setting,
                value: show(value),
                becomes: becomes.into(),
            });
        }
        let c = &self.config.controller;
        for (value, name) in [
            (c.vx_max, "forward speed"),
            (c.wz_max, "yaw rate"),
            (c.ax_max, "acceleration"),
            (c.az_max, "yaw acceleration"),
        ] {
            if value <= 0.0 {
                return Err(invalid(&format!(
                    "the largest {name} in it is {}, so the robot could not move",
                    show(value)
                )));
            }
        }
        if c.vx_min >= 0.0 {
            self.mind(
                "controller_server",
                "the robot only goes forwards; it still backs up to get free, as with Nav2's BackUp",
            );
        }
        // It would look beyond the local costmap at this speed.
        let c = &self.config.controller;
        let ahead = c.vx_max * c.model_dt * c.time_steps as f64;
        self.config.local_size = self.config.local_size.max(2.0 * ahead);

        let model = file.get(node, &of("motion_model")).unwrap_or("DiffDrive");
        if model == "Ackermann" {
            self.mind(
                &format!("{node} {}", of("motion_model")),
                "a robot that steers like a car cannot be driven: this one turns on the spot",
            );
        }
        let sideways = ["max_vel_y", "vy_max"].map(|n| file.number(node, &of(n)));
        let [dwb, mppi] = sideways;
        if model == "Omni" || (plugin.contains("DWB") && dwb?.is_some_and(|v| v > 0.0)) {
            self.mind(
                &format!(
                    "{node} {}",
                    of(if model == "Omni" {
                        "motion_model"
                    } else {
                        "max_vel_y"
                    })
                ),
                "the robot will not go sideways: it is driven like one with two wheels",
            );
        }
        mppi?;
        if let Some(rate) = file.number(node, "controller_frequency")? {
            let ours = 1.0 / self.config.controller.model_dt;
            if (rate - ours).abs() > 0.5 {
                self.mind(
                    "controller_server controller_frequency",
                    format!(
                        "commands have to be asked for {} times a second here",
                        show(ours)
                    ),
                );
            }
        }
        Ok(())
    }

    fn goals(&mut self, file: &File) -> RoboticsResult<()> {
        let node = "controller_server";
        let first = |list: &str, usual: &str| {
            let plugins = file.list(node, list);
            plugins.first().cloned().unwrap_or(usual.into())
        };
        let id = first("goal_checker_plugins", "goal_checker");
        self.number(
            file,
            (node, &format!("{id}.xy_goal_tolerance")),
            "goal_tolerance",
            |c, v| {
                c.goal_tolerance = v.max(CLOSEST);
                c.goal_approach = c.goal_approach.min(0.5 * c.goal_tolerance);
            },
        )?;
        self.number(
            file,
            (node, &format!("{id}.yaw_goal_tolerance")),
            "yaw_tolerance",
            |c, v| c.yaw_tolerance = v,
        )?;
        let name = format!("{id}.xy_goal_tolerance");
        if file.number(node, &name)?.is_some_and(|v| v < CLOSEST) {
            self.mind(
                &format!("{node} {name}"),
                format!(
                    "it is {} m here: the robot tries to come within {} m, but may stop there if it cannot",
                    show(CLOSEST),
                    show(self.config.goal_approach)
                ),
            );
        }
        let checker = file.get(node, &format!("{id}.plugin")).unwrap_or("");
        if checker.contains("PositionGoalChecker") {
            let any = std::f64::consts::TAU;
            self.config.yaw_tolerance = any;
            self.took(
                &format!("{node} {id}.plugin"),
                checker,
                "yaw_tolerance, any",
            );
        } else if checker.contains("StoppedGoalChecker") {
            self.mind(
                &format!("{node} {id}.plugin"),
                "a goal counts as reached without waiting for the robot to stand",
            );
        }
        // One checker had its name in a single setting before.
        let checkers = file.list(node, "progress_checker_plugins");
        let one = file.get(node, "progress_checker_plugin").map(String::from);
        let id = checkers.first().cloned().or(one);
        let id = id.unwrap_or("progress_checker".into());
        self.number(
            file,
            (node, &format!("{id}.required_movement_radius")),
            "progress_radius",
            |c, v| c.progress_radius = v,
        )?;
        self.number(
            file,
            (node, &format!("{id}.movement_time_allowance")),
            "progress_time",
            |c, v| c.progress_time = v,
        )?;
        self.number(
            file,
            (node, "failure_tolerance"),
            "failure_tolerance",
            // Nav2 never gives up if it is negative.
            |c, v| c.failure_tolerance = if v < 0.0 { FOR_EVER } else { v },
        )
    }

    fn costmaps(&mut self, file: &File, path: Option<&Path>) -> RoboticsResult<()> {
        let (local, global) = ("local_costmap", "global_costmap");
        let mut filters = Vec::new();
        // Inflation: the wider one, since there is one for both.
        let mut inflation: Vec<(&str, String, f64, Option<f64>)> = Vec::new();
        for costmap in COSTMAPS {
            let layers = file.layers(costmap);
            for (id, plugin) in &layers {
                if file.get(costmap, &format!("{id}.enabled")).is_some()
                    && !file.is(costmap, &format!("{id}.enabled"))
                {
                    continue;
                }
                let name = |n: &str| format!("{id}.{n}");
                if plugin.ends_with("InflationLayer") {
                    let radius = file.number(costmap, &name("inflation_radius"))?;
                    let scaling = file.number(costmap, &name("cost_scaling_factor"))?;
                    if let Some(radius) = radius {
                        inflation.push((costmap, id.clone(), radius, scaling));
                    }
                } else if plugin.ends_with("KeepoutFilter") || plugin.ends_with("SpeedFilter") {
                    filters.push(format!("{costmap} {id}"));
                } else if !["StaticLayer", "ObstacleLayer", "VoxelLayer"]
                    .iter()
                    .any(|known| plugin.ends_with(known))
                {
                    self.mind(
                        &format!("{costmap} {id}"),
                        format!(
                            "there is no layer like '{plugin}' here; what it sees is not avoided"
                        ),
                    );
                }
            }
            if file.has(costmap)
                && !layers.is_empty()
                && !layers.iter().any(|(_, p)| p.ends_with("InflationLayer"))
            {
                self.mind(
                    &format!("{costmap} plugins"),
                    "there is no inflation layer among them; the default one is used",
                );
            }
        }
        if !filters.is_empty() {
            self.filters(file, path, &filters.join(", "));
        }
        if let [(_, _, a, x), (_, _, b, y)] = inflation[..] {
            if (a, x) != (b, y) {
                self.mind(
                    "local_costmap, global_costmap",
                    "their inflation differs; there is one for both here, the wider one",
                );
            }
        }
        let wider = inflation
            .into_iter()
            .reduce(|a, b| if b.2 > a.2 { b } else { a });
        if let Some((costmap, id, radius, scaling)) = wider {
            let setting = |name: &str| format!("{costmap} {id}.{name}");
            self.config.inflation.inflation_radius = radius;
            self.took(
                &setting("inflation_radius"),
                &show(radius),
                "inflation.inflation_radius",
            );
            if let Some(scaling) = scaling {
                let shipped = self.config.inflation.cost_scaling_factor;
                let ours = shipped * scaling / SHIPPED_SCALING;
                self.config.inflation.cost_scaling_factor = ours;
                let becomes = format!(
                    "inflation.cost_scaling_factor {}, as costs count differently",
                    show(ours)
                );
                self.took(&setting("cost_scaling_factor"), &show(scaling), &becomes);
            }
            let inside = match &self.config.footprint {
                Some(f) => f.inscribed_radius(),
                None => self.config.robot_radius,
            };
            if radius <= inside {
                self.mind(
                    &setting("inflation_radius"),
                    format!("it does not go beyond the robot, {} m from its middle to its side; nothing keeps it away from walls", show(inside)),
                );
            }
        }

        // Scans enter both costmaps alike.
        let layers = |costmap: &str| -> Vec<String> {
            let marks = |p: &str| p.ends_with("ObstacleLayer") || p.ends_with("VoxelLayer");
            let layers = file.layers(costmap).into_iter();
            layers.filter(|(_, p)| marks(p)).map(|(id, _)| id).collect()
        };
        let mut sources: Vec<(&str, String, String)> = Vec::new();
        for costmap in COSTMAPS {
            for layer in layers(costmap) {
                for source in file.list(costmap, &format!("{layer}.observation_sources")) {
                    sources.push((costmap, layer.clone(), source));
                }
            }
        }
        let get = |s: &(&str, String, String), name: &str| {
            file.get(s.0, &format!("{}.{}.{name}", s.1, s.2))
        };
        let is_laser =
            |s: &(&str, String, String)| get(s, "data_type").map_or(true, |t| t == "LaserScan");
        let laser = sources.iter().find(|s| is_laser(s)).cloned();
        let mut told: Vec<&String> = Vec::new();
        for s in &sources {
            let used = laser.as_ref().is_some_and(|l| l.2 == s.2);
            if used || told.contains(&&s.2) {
                continue;
            }
            told.push(&s.2);
            let what = match is_laser(s) {
                true => "scans of several lasers have to be merged into one before",
                false => "only laser scans are used; what this sees is not avoided unless it is turned into one",
            };
            self.mind(&format!("{} {}.{}", s.0, s.1, s.2), what);
        }
        if let Some(s) = laser {
            let (costmap, prefix) = (s.0, format!("{}.{}", s.1, s.2));
            if let Some(topic) = get(&s, "topic").map(String::from) {
                let setting = format!("{costmap} {prefix}.topic");
                if topic.contains(['<', '$']) {
                    self.mind(
                        &setting,
                        "a launch file fills this in; the topic has to be given",
                    );
                } else {
                    self.took(&setting, &topic, "scan_topic");
                    self.scan_topic = Some(topic);
                }
            }
            for (name, to) in [
                ("obstacle_max_range", 0),
                ("obstacle_min_range", 1),
                ("raytrace_max_range", 2),
                ("raytrace_min_range", 3),
            ] {
                self.number(
                    file,
                    (costmap, &format!("{prefix}.{name}")),
                    &format!("obstacles.{name}"),
                    |c, v| {
                        let o = &mut c.obstacles;
                        *[
                            &mut o.obstacle_max_range,
                            &mut o.obstacle_min_range,
                            &mut o.raytrace_max_range,
                            &mut o.raytrace_min_range,
                        ][to] = v;
                    },
                )?;
            }
            for name in ["marking", "clearing"] {
                if get(&s, name).is_some() && !file.is(costmap, &format!("{prefix}.{name}")) {
                    self.mind(
                        &format!("{costmap} {prefix}.{name}"),
                        "a scan always marks and clears here",
                    );
                }
            }
        }

        // The larger side, since it is square.
        let mut side: Option<(f64, &str)> = None;
        for name in ["width", "height"] {
            if let Some(v) = file.number(local, name)? {
                if side.map_or(true, |(s, _)| v > s) {
                    side = Some((v, name));
                }
            }
        }
        if let Some((side, name)) = side {
            let least = self.config.local_size;
            let default = NavigatorConfig::default().local_size;
            let needed = if least > default { least } else { 0.0 };
            self.config.local_size = side.max(needed);
            self.took(&format!("{local} {name}"), &show(side), "local_size");
            if needed > side {
                self.mind(
                    &format!("{local} {name}"),
                    format!(
                        "at this speed the controller looks further ahead than that; it is {:.1} m here",
                        needed
                    ),
                );
            }
        }
        if let Some(threshold) = file.number(global, "lethal_cost_threshold")? {
            if (0.0..=100.0).contains(&threshold) {
                self.config.map.lethal_cost_threshold = threshold as i8;
                self.took(
                    &format!("{global} lethal_cost_threshold"),
                    &show(threshold),
                    "map.lethal_cost_threshold",
                );
            }
        }
        // A planner without unknown cells in its map goes through them.
        let ids = file.list("planner_server", "planner_plugins");
        let id = ids.first().cloned().unwrap_or("GridBased".into());
        for (node, name) in [
            (global, "track_unknown_space".to_string()),
            ("planner_server", format!("{id}.allow_unknown")),
        ] {
            let Some(value) = file.get(node, &name).map(String::from) else {
                continue;
            };
            let on = file.is(node, &name);
            let becomes = if node == global {
                self.config.map.track_unknown_space = on;
                "map.track_unknown_space"
            } else {
                self.config.planner.allow_unknown = on;
                "planner.allow_unknown"
            };
            self.took(&format!("{node} {name}"), &value, becomes);
        }
        Ok(())
    }

    /// Zones, if the servers of their masks are in the same file.
    fn filters(&mut self, file: &File, path: Option<&Path>, setting: &str) {
        let here = file.entries.iter().any(|e| e.name == "mask_topic");
        let zones = match path.filter(|_| here) {
            Some(path) => Zones::from_nav2(path).map_err(|e| e.to_string()),
            None => Err("the servers of its masks are not in this file; give the one they are in to Zones::from_nav2".into()),
        };
        match zones {
            Ok(zones) => {
                self.zones = zones;
                let names = [
                    "mask_topic",
                    "topic_name",
                    "yaml_filename",
                    "type",
                    "base",
                    "multiplier",
                ];
                let masks = |e: &&Entry| {
                    let server = |o: &Entry| {
                        o.node == e.node && ["mask_topic", "topic_name"].contains(&&o.name[..])
                    };
                    names.contains(&&e.name[..]) && file.entries.iter().any(server)
                };
                file.entries
                    .iter()
                    .filter(masks)
                    .for_each(|e| e.seen.set(true));
                self.took(setting, "their masks", "zones");
            }
            Err(e) => {
                self.zones_missing = true;
                self.mind(setting, format!("the zones are missing: {e}"));
            }
        }
    }

    fn behaviors(&mut self, file: &File) -> RoboticsResult<()> {
        // Its older name.
        let node = match file.has("recoveries_server") {
            true => "recoveries_server",
            false => "behavior_server",
        };
        for (name, becomes) in [
            ("min_rotational_vel", "recovery_motion.spin_speed"),
            ("max_rotational_vel", "recovery_motion.spin_speed"),
            ("rotational_acc_lim", "recovery_motion.spin_decel"),
            ("simulate_ahead_time", "recovery_motion.look_ahead"),
        ] {
            self.number(file, (node, name), becomes, |c, v| {
                let motion = &mut c.recovery_motion;
                match name {
                    "min_rotational_vel" => motion.spin_speed.0 = v,
                    "max_rotational_vel" => motion.spin_speed.1 = v,
                    "rotational_acc_lim" => motion.spin_decel = v,
                    _ => motion.look_ahead = v,
                }
            })?;
        }
        let name = "cmd_vel_teleop";
        if let Some(topic) = file.get(node, name).filter(|t| !t.is_empty()) {
            self.teleop_topic = Some(topic.to_string());
            self.took(&format!("{node} {name}"), topic, "teleop_topic");
        }
        // Getting free is not to be faster than the base can go.
        let (c, motion) = (&self.config.controller, &mut self.config.recovery_motion);
        motion.drive_speed = motion.drive_speed.min(c.vx_max);
        motion.spin_speed.1 = motion.spin_speed.1.min(c.wz_max);
        motion.spin_speed.0 = motion.spin_speed.0.min(motion.spin_speed.1);
        let tree = [
            "default_nav_to_pose_bt_xml",
            "default_nav_through_poses_bt_xml",
        ];
        for name in tree {
            if file
                .get("bt_navigator", name)
                .is_some_and(|v| !v.is_empty())
            {
                self.mind(
                    &format!("bt_navigator {name}"),
                    "behavior trees are not run; planning again, recoveries and giving up are built in",
                );
            }
        }
        Ok(())
    }

    fn collision_monitor(&mut self, file: &File) -> RoboticsResult<()> {
        let node = "collision_monitor";
        for id in file.list(node, "polygons") {
            let name = |n: &str| format!("{id}.{n}");
            if file.get(node, &name("enabled")).is_some() && !file.is(node, &name("enabled")) {
                continue;
            }
            let action = file.get(node, &name("action_type")).unwrap_or("");
            if action != "approach" {
                self.mind(
                    &format!("{node} {id}"),
                    format!("there is no '{action}' zone here; keep Nav2's collision_monitor behind, it works with any commands"),
                );
                continue;
            }
            for n in [
                "time_before_collision",
                "simulation_time_step",
                "min_points",
            ] {
                let becomes = format!("monitor.fixed.{n}");
                self.number(file, (node, &name(n)), &becomes, |c, v| {
                    let fixed = &mut c.monitor.fixed;
                    match n {
                        "time_before_collision" => fixed.time_before_collision = v,
                        "simulation_time_step" => fixed.simulation_time_step = v,
                        _ => fixed.min_points = v.max(1.0) as usize,
                    }
                })?;
            }
        }
        Ok(())
    }

    /// Whole nodes that do something for which there is nothing here.
    fn others(&mut self, file: &File) {
        if file
            .get("amcl", "robot_model_type")
            .is_some_and(|m| m.contains("Omni"))
            && !self.cautions.iter().any(|c| c.why.contains("sideways"))
        {
            self.mind(
                "amcl robot_model_type",
                "the robot will not go sideways: it is driven like one with two wheels",
            );
        }
    }

    /// Names that nobody asks for but that are nearly like one that was asked for.
    fn misspelt(&mut self, file: &File) {
        let missing = file.missing.borrow();
        let last = |name: &str| name.rsplit('.').next().unwrap_or(name).to_string();
        let within = |name: &str| name.rfind('.').map_or(String::new(), |k| name[..k].into());
        let mut found = Vec::new();
        for e in file.entries.iter().filter(|e| !e.seen.get()) {
            let name = last(&e.name);
            // Sideways and upwards there is something for each.
            if name.len() < 6 || ["_y", "vy_", "ay_", "_z"].iter().any(|s| name.contains(s)) {
                continue;
            }
            let alike = missing.iter().find(|(node, wanted)| {
                is_node(&e.node, node)
                    && within(wanted) == within(&e.name)
                    && last(wanted).len() >= 6
                    && (1..=2).contains(&distance(&name, &last(wanted)))
            });
            if let Some((_, wanted)) = alike {
                found.push((format!("{} {}", e.node, e.name), last(wanted)));
            }
        }
        drop(missing);
        for (setting, wanted) in found {
            self.mind(
                &setting,
                format!("this looks like {wanted} misspelt; Nav2 takes no notice of it either"),
            );
        }
    }

    fn leave(&mut self, file: &File) {
        let named = |e: &Entry| {
            let node = e.node.rsplit('/').next().unwrap_or(&e.node);
            format!("{node} {}", e.name)
        };
        let taken: Vec<String> = self.taken.iter().map(|t| t.setting.clone()).collect();
        let left = file.entries.iter();
        for e in left.filter(|e| !(e.seen.get() && taken.contains(&named(e)))) {
            let node = e.node.rsplit('/').next().unwrap_or(&e.node);
            let why = REASONS
                .iter()
                .find(|(nodes, _)| nodes.iter().any(|n| node.starts_with(n)))
                .map_or("this node is not one that Navigator replaces", |r| r.1);
            match self.left.iter_mut().find(|l| l.node == e.node) {
                Some(l) => l.settings.push(e.name.clone()),
                None => self.left.push(Left {
                    node: e.node.clone(),
                    settings: vec![e.name.clone()],
                    why: why.into(),
                }),
            }
        }
    }
}

impl fmt::Display for Nav2Params {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(f, "Taken over:")?;
        for t in &self.taken {
            writeln!(f, "  {}: {} -> {}", t.setting, t.value, t.becomes)?;
        }
        if !self.cautions.is_empty() {
            writeln!(f, "Mind:")?;
            for c in &self.cautions {
                writeln!(f, "  {}: {}", c.setting, c.why)?;
            }
        }
        writeln!(f, "Not used:")?;
        for l in &self.left {
            match &l.settings[..] {
                few if few.len() <= 4 => {
                    writeln!(f, "  {} ({}): {}", l.node, few.join(", "), l.why)?;
                }
                many => writeln!(f, "  {} ({} settings): {}", l.node, many.len(), l.why)?,
            }
        }
        Ok(())
    }
}

const COSTMAPS: [&str; 2] = ["local_costmap", "global_costmap"];
/// One of these has to be there.
const NODES: [&str; 3] = ["controller_server", "local_costmap", "global_costmap"];

/// Why settings of nodes whose names begin like this are not used.
const REASONS: [(&[&str], &str); 8] = [
    (
        &["amcl", "map_server", "map_saver", "lifecycle_manager"],
        "it goes on as before, beside Navigator",
    ),
    (
        &["controller_server", "planner_server", "smoother_server"],
        "tuning of Nav2's own; the planner and controller here are others and need none",
    ),
    (
        &["local_costmap", "global_costmap"],
        "of no use here: one scan, cells as large as those of the map, nothing published",
    ),
    (
        &["behavior_server", "recoveries_server", "bt_navigator"],
        "planning again, recoveries and giving up are built in",
    ),
    (
        &["velocity_smoother"],
        "commands keep to the accelerations already",
    ),
    (
        &["collision_monitor"],
        "every command is checked already, against the scan",
    ),
    (
        &["waypoint_follower"],
        "Navigator takes a list of goals and needs none of these",
    ),
    (
        &["docking_server", "route_server"],
        "there is nothing like it here",
    ),
];

#[derive(PartialEq)]
enum Outline {
    Radius(f64),
    Corners(Footprint),
}

/// The parameters in a file, and who asked for them.
struct File {
    entries: Vec<Entry>,
    /// Asked for but not there.
    missing: RefCell<Vec<(String, String)>>,
}

struct Entry {
    node: String,
    /// With dots.
    name: String,
    value: String,
    seen: Cell<bool>,
}

fn is_node(full: &str, node: &str) -> bool {
    let rest = full.strip_suffix(node);
    rest.is_some_and(|r| r.is_empty() || r.ends_with('/'))
}

impl File {
    fn new(yaml: &str) -> Self {
        let settings = Settings::parse(yaml);
        let entries = settings
            .0
            .iter()
            .enumerate()
            .filter_map(|(k, (path, value))| {
                let at = path.iter().position(|p| p == "ros__parameters")?;
                if path.len() == at + 1 {
                    return None;
                }
                // One with others below is no value itself.
                let below = settings.0.get(k + 1);
                if value.is_empty() && below.is_some_and(|(p, _)| p.starts_with(path)) {
                    return None;
                }
                Some(Entry {
                    node: path[..at].join("/").trim_matches('/').to_string(),
                    name: path[at + 1..].join("."),
                    value: value.clone(),
                    seen: Cell::new(false),
                })
            });
        Self {
            entries: entries.collect(),
            missing: RefCell::default(),
        }
    }

    fn has(&self, node: &str) -> bool {
        self.entries.iter().any(|e| is_node(&e.node, node))
    }

    fn get(&self, node: &str, name: &str) -> Option<&str> {
        // A later one replaces an earlier one, and "/**" is for all nodes.
        let found = self.entries.iter().filter(|e| e.name == name);
        let own = found.filter(|e| is_node(&e.node, node) || e.node == "**");
        match own.last() {
            Some(e) => {
                for e in self.entries.iter().filter(|o| o.name == name) {
                    if is_node(&e.node, node) || e.node == "**" {
                        e.seen.set(true);
                    }
                }
                Some(&e.value)
            }
            None => {
                let asked = (node.to_string(), name.to_string());
                self.missing.borrow_mut().push(asked);
                None
            }
        }
    }

    fn is(&self, node: &str, name: &str) -> bool {
        let value = self.get(node, name).unwrap_or("");
        matches!(value.to_lowercase().as_str(), "true" | "yes" | "on" | "1")
    }

    fn number(&self, node: &str, name: &str) -> RoboticsResult<Option<f64>> {
        self.get(node, name)
            .map(|v| number(v).ok_or_else(|| named(node, name, &format!("'{v}' is no number"))))
            .transpose()
    }

    fn list(&self, node: &str, name: &str) -> Vec<String> {
        let value = self.get(node, name).unwrap_or("");
        let items = value.split([',', ' ']).map(|v| {
            let quotes = |c: char| c == '"' || c == '\'' || c.is_whitespace();
            v.trim_matches(quotes).to_string()
        });
        items.filter(|v| !v.is_empty()).collect()
    }

    fn numbers(&self, node: &str, name: &str) -> RoboticsResult<Option<Vec<f64>>> {
        let Some(value) = self.get(node, name).map(String::from) else {
            return Ok(None);
        };
        let numbers: Option<Vec<f64>> = value.split(',').map(number).collect();
        let bad = || named(node, name, &format!("'{value}' is no list of numbers"));
        numbers.ok_or_else(bad).map(Some)
    }

    /// Names and kinds of the layers and filters of a costmap.
    fn layers(&self, costmap: &str) -> Vec<(String, String)> {
        let mut ids = self.list(costmap, "plugins");
        ids.extend(self.list(costmap, "filters"));
        let kind = |id: &String| {
            let plugin = self.get(costmap, &format!("{id}.plugin"));
            plugin.unwrap_or("").to_string()
        };
        ids.iter().map(|id| (id.clone(), kind(id))).collect()
    }
}

fn number(text: &str) -> Option<f64> {
    text.trim().parse().ok().filter(|v: &f64| v.is_finite())
}

fn named(node: &str, name: &str, what: &dyn fmt::Display) -> RoboticsError {
    invalid(&format!("{node} {name}: {what}"))
}

/// No more digits than it needs.
fn show(value: f64) -> String {
    let text = format!("{value:.4}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0" } else { text }.to_string()
}

/// Letters to change, add or leave out to turn one word into the other.
fn distance(a: &str, b: &str) -> usize {
    let b: Vec<char> = b.chars().collect();
    let mut row: Vec<usize> = (0..=b.len()).collect();
    for (i, x) in a.chars().enumerate() {
        let mut corner = std::mem::replace(&mut row[0], i + 1);
        for (j, y) in b.iter().enumerate() {
            let change = corner + usize::from(x != *y);
            corner = row[j + 1];
            row[j + 1] = change.min(corner + 1).min(row[j] + 1);
        }
    }
    row[b.len()]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The values that come with Nav2, in the ways in which they are written.
    const SHIPPED: &str = r#"
bt_navigator:
  ros__parameters:
    odom_topic: /odom
controller_server:
  ros__parameters:
    controller_frequency: 20.0
    failure_tolerance: 0.3
    progress_checker_plugins: ["progress_checker"]
    goal_checker_plugins: ["general_goal_checker"] # "precise_goal_checker"
    controller_plugins: ["FollowPath"]
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.5
      movement_time_allowance: 10.0
    general_goal_checker:
      stateful: True
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.25
      yaw_goal_tolerance: 0.25
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      ax_max: 3.0
      ax_min: -3.0
      az_max: 3.5
      vx_max: 0.5
      vx_min: -0.35
      vy_max: 0.5
      wz_max: 1.9
      motion_model: "DiffDrive"
      critics: [
        "ConstraintCritic", "CostCritic",
        "GoalCritic"]
      ConstraintCritic:
        enabled: true
        cost_weight: 4.0
local_costmap:
  local_costmap:
    ros__parameters:
      width: 3
      height: 3
      robot_radius: 0.22
      plugins: ["voxel_layer", "inflation_layer"]
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.70
      voxel_layer:
        plugin: "nav2_costmap_2d::VoxelLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 3.0
          raytrace_min_range: 0.0
          obstacle_max_range: 2.5
          obstacle_min_range: 0.0
global_costmap:
  global_costmap:
    ros__parameters:
      robot_radius: 0.22
      track_unknown_space: true
      plugins: ["static_layer", "inflation_layer"]
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.7
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner::NavfnPlanner"
      tolerance: 0.5
      allow_unknown: true
behavior_server:
  ros__parameters:
    simulate_ahead_time: 2.0
    max_rotational_vel: 1.0
    min_rotational_vel: 0.4
    rotational_acc_lim: 3.2
velocity_smoother:
  ros__parameters:
    max_velocity: [0.5, 0.0, 2.0]
    min_velocity: [-0.5, 0.0, -2.0]
    max_accel: [2.5, 0.0, 3.2]
    max_decel: [-2.5, 0.0, -3.2]
collision_monitor:
  ros__parameters:
    polygons: ["FootprintApproach"]
    FootprintApproach:
      type: "polygon"
      action_type: "approach"
      time_before_collision: 1.2
      simulation_time_step: 0.1
      min_points: 6
"#;

    fn parse(yaml: &str) -> Nav2Params {
        Nav2Params::parse(yaml).unwrap()
    }

    /// The shipped file with something else in it.
    fn with(changes: &[(&str, &str)]) -> Nav2Params {
        let text = changes.iter().fold(SHIPPED.to_string(), |text, (a, b)| {
            assert!(text.contains(a), "{a}");
            text.replace(a, b)
        });
        parse(&text)
    }

    fn warned(params: &Nav2Params, setting: &str, why: &str) -> bool {
        let mut cautions = params.cautions.iter();
        cautions.any(|c| c.setting.contains(setting) && c.why.contains(why))
    }

    #[test]
    fn what_comes_with_nav2_is_the_default() {
        let params = parse(SHIPPED);
        assert_eq!(params.config, NavigatorConfig::default());
        assert_eq!(params.cautions, []);
        assert_eq!(params.scan_topic.as_deref(), Some("/scan"));
        assert_eq!(params.odom_topic.as_deref(), Some("/odom"));
        assert_eq!(params.teleop_topic, None);
        let other = "behavior_server:\n  ros__parameters:\n    cmd_vel_teleop: /stick\n\
            controller_server:\n  ros__parameters:\n    controller_frequency: 20.0\n";
        assert_eq!(parse(other).teleop_topic.as_deref(), Some("/stick"));
    }

    #[test]
    fn nothing_is_dropped_in_silence() {
        let params = parse(SHIPPED);
        let taken = |e: &Entry| {
            let name = format!("{} {}", e.node.rsplit('/').next().unwrap(), e.name);
            params.taken.iter().any(|t| t.setting == name)
        };
        let left = |e: &Entry| {
            let mut left = params.left.iter();
            left.any(|l| l.node == e.node && l.settings.contains(&e.name))
        };
        let file = File::new(SHIPPED);
        assert!(file.entries.len() > 60, "{}", file.entries.len());
        for e in &file.entries {
            assert!(taken(e) != left(e), "{} {}", e.node, e.name);
        }
        let report = params.to_string();
        let line = "controller_server FollowPath.vx_max: 0.5 -> controller.vx_max";
        assert!(report.contains(line), "{report}");
    }

    #[test]
    fn a_footprint_is_read_however_it_is_written() {
        let corners = Footprint::from_nav2("[[0.3, 0.2], [0.3, -0.2], [-0.3, -0.2], [-0.3, 0.2]]");
        let corners = Some(corners.unwrap());
        for text in [
            "footprint: \"[[0.3, 0.2], [0.3, -0.2], [-0.3, -0.2], [-0.3, 0.2]]\"",
            "footprint: '[ [0.3, 0.2], [0.3, -0.2], [-0.3, -0.2], [-0.3, 0.2] ]'",
            "footprint: [[0.3, 0.2], [0.3, -0.2], [-0.3, -0.2], [-0.3, 0.2]]",
            "footprint: \"[[0.3, 0.2],\n         [0.3, -0.2],  # a corner\n         [-0.3, -0.2], [-0.3, 0.2]]\"",
        ] {
            let params = with(&[("robot_radius: 0.22", text)]);
            assert_eq!(params.config.footprint, corners, "{text}");
            assert_eq!(params.config.controller.vx_max, 0.5, "{text}");
        }
        let empty = with(&[(
            "robot_radius: 0.22",
            "footprint: \"[]\"\n      robot_radius: 0.3",
        )]);
        assert_eq!(empty.config.footprint, None);
        assert_eq!(empty.config.robot_radius, 0.3);
        let padded = with(&[(
            "robot_radius: 0.22",
            "robot_radius: 0.3\n      footprint_padding: 0.02",
        )]);
        assert!((padded.config.robot_radius - 0.32).abs() < 1e-12);
    }

    #[test]
    fn limits_come_from_the_controller_and_what_cuts_it_off() {
        let limits = |p: &Nav2Params| {
            let c = &p.config.controller;
            [c.vx_max, c.vx_min, c.wz_max, c.ax_max, c.az_max]
        };
        let slow = with(&[
            ("[0.5, 0.0, 2.0]", "[0.3, 0.0, 1.0]"),
            ("[-0.5, 0.0, -2.0]", "[-0.1, 0.0, -1.0]"),
        ]);
        assert_eq!(limits(&slow), [0.3, -0.1, 1.0, 2.5, 3.2]);

        let controller = |text: &str| {
            parse(&format!(
                "/**:\n  ros__parameters:\n    use_sim_time: true\nrobot1:\n  controller_server:\n    ros__parameters:\n{text}"
            ))
        };
        let dwb = controller(
            "      controller_plugins: [Go]\n      Go.plugin: dwb_core::DWBLocalPlanner\n      Go.max_vel_x: 0.26\n      Go.min_vel_x: 0.0\n      Go.max_vel_theta: 0.8\n      Go.acc_lim_x: 1.5\n      Go.acc_lim_theta: 2.0\n      Go.max_vel_y: 0.2\n",
        );
        assert_eq!(limits(&dwb), [0.26, 0.0, 0.8, 1.5, 2.0]);
        assert!(warned(&dwb, "Go.max_vel_y", "sideways"));
        assert!(warned(&dwb, "controller_server", "only goes forwards"));
        // Getting free keeps to the limits too.
        assert_eq!(dwb.config.recovery_motion.spin_speed, (0.4, 0.8));

        let shim = controller(
            "      FollowPath:\n        plugin: nav2_rotation_shim_controller::RotationShimController\n        primary_controller: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController\n        desired_linear_vel: 0.1\n        max_angular_accel: 1.0\n",
        );
        assert_eq!(limits(&shim), [0.1, 0.0, 1.9, 2.5, 1.0]);
        assert_eq!(shim.config.recovery_motion.drive_speed, 0.1);

        let unknown = with(&[("nav2_mppi_controller::MPPIController", "my::Controller")]);
        assert!(warned(&unknown, "FollowPath.plugin", "my::Controller"));
    }

    #[test]
    fn a_fast_robot_looks_further_ahead() {
        let fast = with(&[("vx_max: 0.5", "vx_max: 2.0"), ("[0.5, 0", "[2.0, 0")]);
        let c = &fast.config.controller;
        let ahead = c.vx_max * c.model_dt * c.time_steps as f64;
        assert!(fast.config.local_size >= 2.0 * ahead);
        assert!(warned(&fast, "local_costmap", "further ahead"));
    }

    #[test]
    fn what_works_differently_is_said() {
        let params = with(&[
            ("xy_goal_tolerance: 0.25", "xy_goal_tolerance: 0.02"),
            ("controller_frequency: 20.0", "controller_frequency: 10.0"),
            ("inflation_radius: 0.7", "inflation_radius: 0.1"),
            ("observation_sources: scan", "observation_sources: scan depth"),
            (
                "          topic: /scan",
                "          topic: /scan\n        depth:\n          topic: /points\n          data_type: PointCloud2\n        unused: x",
            ),
            ("action_type: \"approach\"", "action_type: stop"),
            (
                "    odom_topic: /odom",
                "    odom_topic: /odom\n    default_nav_to_pose_bt_xml: my.xml",
            ),
        ]);
        assert_eq!(params.config.goal_tolerance, 0.1);
        assert_eq!(params.config.goal_approach, 0.05);
        for (setting, why) in [
            ("xy_goal_tolerance", "0.1 m"),
            ("controller_frequency", "20 times"),
            ("inflation_radius", "beyond the robot"),
            ("voxel_layer.depth", "only laser scans"),
            ("FootprintApproach", "'stop'"),
            ("default_nav_to_pose_bt_xml", "behavior trees"),
        ] {
            assert!(warned(&params, setting, why), "{setting}\n{params}");
        }
    }

    #[test]
    fn what_to_do_at_waypoints() {
        let none = parse(SHIPPED);
        assert_eq!((none.waypoint_pause, none.stop_on_failure), (0.0, false));
        let of = |more: &str| {
            parse(&format!(
                "{SHIPPED}waypoint_follower:\n  ros__parameters:\n    loop_rate: 20\n    stop_on_failure: true\n    waypoint_task_executor_plugin: \"here\"\n    here:\n      plugin: \"{more}\n      waypoint_pause_duration: 200\n"
            ))
        };
        let params = of("nav2_waypoint_follower::WaitAtWaypoint\"\n      enabled: True");
        assert_eq!((params.waypoint_pause, params.stop_on_failure), (0.2, true));
        let left = params.left.iter().find(|l| l.node == "waypoint_follower");
        assert!(left.is_some(), "{params}");
        let params = of("nav2_waypoint_follower::WaitAtWaypoint\"\n      enabled: False");
        assert_eq!(params.waypoint_pause, 0.0);
        let params = of("nav2_waypoint_follower::PhotoAtWaypoint\"");
        assert!(warned(&params, "here.plugin", "is not run"), "{params}");
    }

    #[test]
    fn the_later_one_counts_as_in_nav2() {
        let everywhere = |speed: f64| {
            format!("/**:\n  ros__parameters:\n    FollowPath:\n      vx_max: {speed}\n")
        };
        let after = parse(&(SHIPPED.to_string() + &everywhere(0.3)));
        assert_eq!(after.config.controller.vx_max, 0.3);
        let before = parse(&(everywhere(0.3) + SHIPPED));
        assert_eq!(before.config, parse(SHIPPED).config);
    }

    #[test]
    fn misspelt_names_are_noticed() {
        let params = with(&[
            ("      vx_max: 0.5", "      vx_maxx: 0.3"),
            ("inflation_radius: 0.70", "inflation_raduis: 0.9"),
        ]);
        assert!(warned(
            &params,
            "inflation_raduis",
            "inflation_radius misspelt"
        ));
        assert!(warned(&params, "vx_maxx", "vx_max misspelt"), "{params}");
        assert_eq!(parse(SHIPPED).cautions, []);
    }

    #[test]
    fn errors_name_the_setting() {
        let error = |yaml: &str| Nav2Params::parse(yaml).unwrap_err().to_string();
        assert!(error("arm:\n  joints: 6\n").contains("no parameters of Nav2"));
        for (from, to, what) in [
            ("wz_max: 1.9", "wz_max: $(var turn)", "FollowPath.wz_max"),
            (
                "[0.5, 0.0, 2.0]",
                "[0.5, 2.0]",
                "velocity_smoother max_velocity",
            ),
            (
                "robot_radius: 0.22",
                "footprint: \"[[0, 1]]\"",
                "local_costmap footprint",
            ),
            ("vx_max: 0.5", "vx_max: 0.0", "could not move"),
        ] {
            let e = error(&SHIPPED.replace(from, to));
            assert!(e.contains(what), "{e}");
        }
        let missing = Nav2Params::read("nowhere.yaml").unwrap_err().to_string();
        assert!(missing.contains("nowhere.yaml"), "{missing}");
    }

    #[test]
    fn zones_come_along() {
        let folder = std::env::temp_dir().join(format!("rr_nav2_{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let filters = "\n      filters: [keepout_filter]\n      keepout_filter:\n        plugin: nav2_costmap_2d::KeepoutFilter\n        enabled: true\n        filter_info_topic: /info\n";
        let servers = "costmap_filter_info_server:\n  ros__parameters:\n    type: 0\n    filter_info_topic: /info\n    mask_topic: /mask\n    base: 0.0\n    multiplier: 1.0\nfilter_mask_server:\n  ros__parameters:\n    topic_name: /mask\n    yaml_filename: mask.yaml\n";
        let text = SHIPPED.replacen(
            "\n      track_unknown_space: true\n",
            &format!("\n      track_unknown_space: true{filters}"),
            1,
        );
        std::fs::write(folder.join("mask.pgm"), b"P2 2 1 255 0 255").unwrap();
        std::fs::write(
            folder.join("mask.yaml"),
            "image: mask.pgm\nresolution: 1.0\norigin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
        )
        .unwrap();
        let file = folder.join("nav2_params.yaml");
        std::fs::write(&file, format!("{text}{servers}")).unwrap();
        let params = Nav2Params::read(&file);
        std::fs::remove_dir_all(&folder).unwrap();
        let params = params.unwrap();
        assert_ne!(params.zones, Zones::new(), "{params}");
        assert_eq!(params.cautions, []);
        // Without them it says so.
        let alone = parse(&text);
        assert!(alone.zones_missing && !params.zones_missing);
        assert!(warned(&alone, "keepout_filter", "Zones::from_nav2"));
    }
}
