//! `rust_robotics::navigation::Navigator` as a ROS 2 node: takes the place
//! of Nav2's servers between a localizer and the base. See
//! docs/ros2_integration.md for topics and settings.

mod localizer;

use std::{
    cell::RefCell, env, fs::File, io::BufWriter, rc::Rc, sync::Arc, time::Duration,
    time::SystemTime,
};

use localizer::{compose, yaw_of, Localizer, Odometry};
use rust_robotics::control::diff_drive_mppi::DiffDriveMppiConfig;
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::navigation::{
    nav2::Nav2Params, record::Recorder, tiles::TileFiles, zones::Zones, Footprint, Goal,
    NavigationStatus, Navigator, NavigatorConfig, OccupancyMap, RobotState, Scan,
};
use safe_drive::{
    context::Context,
    error::DynError,
    logger::Logger,
    msg::{
        builtin_interfaces::UnsafeTime,
        common_interfaces::{geometry_msgs, nav_msgs, sensor_msgs, std_msgs},
        interfaces::rosgraph_msgs,
    },
    pr_info, pr_warn,
    qos::{
        policy::{DurabilityPolicy, ReliabilityPolicy},
        Profile,
    },
    topic::publisher::Publisher,
};

/// Zero commands sent after the end of a drive, before falling silent so
/// that others may use the base.
const STOP_COMMANDS: usize = 20;

/// Waiting for sensors for so long is worth an explanation \[s\].
const LONG_WAIT: f64 = 3.0;

fn text(name: &str, default: &str) -> String {
    env::var(name).unwrap_or_else(|_| default.to_string())
}

fn number(name: &str, default: f64) -> Result<f64, DynError> {
    match env::var(name) {
        Ok(raw) => raw
            .trim()
            .parse()
            .map_err(|_| format!("{name} is not a number: '{raw}'").into()),
        Err(_) => Ok(default),
    }
}

/// What is set in the environment, over what is in `d`.
fn configuration(d: NavigatorConfig) -> Result<NavigatorConfig, DynError> {
    let c = d.controller.clone();
    let footprint = match text("NAVIGATOR_FOOTPRINT", "").trim() {
        // A radius that is given replaces the outline in a file.
        "" if env::var("NAVIGATOR_ROBOT_RADIUS").is_ok() => None,
        "" => d.footprint.clone(),
        corners => {
            Some(Footprint::from_nav2(corners).map_err(|e| format!("NAVIGATOR_FOOTPRINT: {e}"))?)
        }
    };
    Ok(NavigatorConfig {
        footprint,
        robot_radius: number("NAVIGATOR_ROBOT_RADIUS", d.robot_radius)?,
        goal_tolerance: number("NAVIGATOR_GOAL_TOLERANCE", d.goal_tolerance)?,
        yaw_tolerance: number("NAVIGATOR_YAW_TOLERANCE", d.yaw_tolerance)?,
        command_delay: number("NAVIGATOR_COMMAND_DELAY", d.command_delay)?,
        map_window: number("NAVIGATOR_MAP_WINDOW", d.map_window)?,
        controller: DiffDriveMppiConfig {
            vx_max: number("NAVIGATOR_MAX_SPEED", c.vx_max)?,
            vx_min: -number("NAVIGATOR_MAX_REVERSE_SPEED", -c.vx_min)?,
            wz_max: number("NAVIGATOR_MAX_YAW_RATE", c.wz_max)?,
            ax_max: number("NAVIGATOR_MAX_ACCEL", c.ax_max)?,
            az_max: number("NAVIGATOR_MAX_YAW_ACCEL", c.az_max)?,
            ..c
        },
        ..d
    })
}

fn seconds(t: &UnsafeTime) -> f64 {
    f64::from(t.sec) + 1e-9 * f64::from(t.nanosec)
}

fn planar(pose: &geometry_msgs::msg::Pose) -> Option<Pose2D> {
    let (p, q) = (&pose.position, &pose.orientation);
    let yaw = yaw_of(q.x, q.y, q.z, q.w)?;
    (p.x.is_finite() && p.y.is_finite()).then(|| Pose2D::new(p.x, p.y, yaw))
}

struct Node {
    config: NavigatorConfig,
    zones: Zones,
    /// Laser on the robot.
    laser: Pose2D,
    localizer: Localizer,
    navigator: Option<Recorder<BufWriter<File>>>,
    /// Where to record drives, if at all, and how many files there are.
    record: (String, usize),
    map_frame: String,
    /// Latest time from /clock, if that is used.
    clock: Option<f64>,
    status: NavigationStatus,
    /// When it began, and whether it was explained.
    since: (f64, bool),
    /// Time of the last scan that was used, and how many in a row were not.
    scans: (f64, usize),
    stops_left: usize,
    commands: Publisher<geometry_msgs::msg::Twist>,
    paths: Publisher<nav_msgs::msg::Path>,
    statuses: Publisher<std_msgs::msg::String>,
    explanations: Publisher<std_msgs::msg::String>,
    logger: Logger,
}

impl Node {
    fn on_map(&mut self, msg: &nav_msgs::msg::OccupancyGrid) {
        let info = &msg.info;
        let Some(origin) = planar(&info.origin).filter(|o| o.yaw.abs() < 1e-6) else {
            pr_warn!(
                self.logger,
                "ignoring a map that is rotated or has no valid origin"
            );
            return;
        };
        let map = OccupancyMap {
            width: info.width as usize,
            height: info.height as usize,
            resolution: f64::from(info.resolution),
            origin: Point2D::new(origin.x, origin.y),
            cells: msg.data.as_slice(),
        };
        let new = match self.record.0.is_empty() {
            true => Navigator::new(self.config.clone(), &map).map(Recorder::off),
            false => {
                // Each map begins another file.
                self.record.1 += 1;
                let (name, count) = &self.record;
                let name = match count {
                    1 => name.clone(),
                    n => format!("{name}.{n}"),
                };
                match File::create(&name) {
                    Ok(file) => {
                        pr_info!(self.logger, "recording to {}", name);
                        Recorder::new(self.config.clone(), &map, BufWriter::new(file))
                    }
                    Err(e) => {
                        pr_warn!(self.logger, "not recording to {}: {}", name, e);
                        Navigator::new(self.config.clone(), &map).map(Recorder::off)
                    }
                }
            }
        };
        match new {
            Ok(mut new) => {
                if let Err(e) = new.set_zones(self.zones.clone()) {
                    // Rather stand still than go where it must not.
                    pr_warn!(
                        self.logger,
                        "ignoring a map: its zones are not usable: {}",
                        e
                    );
                    return;
                }
                let goals = self.navigator.iter().flat_map(|n| n.goals().copied());
                let goals: Vec<Goal> = goals.collect();
                if !goals.is_empty() && new.set_goals(goals).is_err() {
                    pr_warn!(self.logger, "the goal is not on the new map");
                }
                self.navigator = Some(new);
                self.map_frame = msg.header.frame_id.get_string();
                pr_info!(self.logger, "map of {} x {} cells", map.width, map.height);
            }
            Err(e) => pr_warn!(self.logger, "ignoring a map: {}", e),
        }
    }

    fn on_goal(&mut self, msg: &geometry_msgs::msg::PoseStamped) {
        let frame = msg.header.frame_id.get_string();
        let Some(navigator) = &mut self.navigator else {
            pr_warn!(self.logger, "ignoring a goal: no map yet");
            return;
        };
        if frame != self.map_frame {
            pr_warn!(self.logger, "ignoring a goal in frame '{}'", frame);
            return;
        }
        let goal = Goal {
            position: Point2D::new(msg.pose.position.x, msg.pose.position.y),
            // Without a valid orientation any heading will do.
            yaw: planar(&msg.pose).map(|p| p.yaw),
        };
        match navigator.set_goal(goal) {
            Ok(()) => pr_info!(
                self.logger,
                "goal ({:.2}, {:.2})",
                goal.position.x,
                goal.position.y
            ),
            Err(e) => pr_warn!(self.logger, "ignoring a goal: {}", e),
        }
    }

    fn on_scan(&mut self, msg: &sensor_msgs::msg::LaserScan) {
        let time = seconds(&msg.header.stamp);
        let Some(navigator) = &mut self.navigator else {
            return;
        };
        let robot = match (self.localizer.pose_at(time), self.localizer.latest()) {
            (Some(robot), _) => {
                self.scans = (time, 0);
                robot
            }
            (None, Some(now)) => {
                self.scans.1 += 1;
                let off = now.time - time;
                if self.scans.1 % 50 == 10 {
                    pr_warn!(
                        self.logger,
                        "{} scans in a row carry a time for which there is no pose; that of the odometry is {:.2} s later",
                        self.scans.1,
                        off
                    );
                }
                // If all are like that the navigator is to see it.
                let timeout = self.config.scan_timeout;
                let all = off.abs() > timeout && now.time - self.scans.0 > timeout;
                match self.localizer.pose_at(now.time).filter(|_| all) {
                    Some(robot) => robot,
                    None => return,
                }
            }
            (None, None) => return,
        };
        let ranges: Vec<f64> = msg.ranges.iter().map(|&r| f64::from(r)).collect();
        navigator.observe_scan(&Scan::from_ranges(
            compose(robot, self.laser),
            time,
            f64::from(msg.angle_min),
            f64::from(msg.angle_increment),
            &ranges,
            (f64::from(msg.range_min), f64::from(msg.range_max)),
        ));
    }

    fn on_odometry(&mut self, msg: &nav_msgs::msg::Odometry) {
        if let Some(pose) = planar(&msg.pose.pose) {
            self.localizer.add_odometry(Odometry {
                time: seconds(&msg.header.stamp),
                pose,
                linear: msg.twist.twist.linear.x,
                angular: msg.twist.twist.angular.z,
            });
        }
    }

    /// One control period.
    fn step(&mut self, time: f64) -> Result<(), DynError> {
        let Some(navigator) = &mut self.navigator else {
            return Ok(());
        };
        let speed = self
            .localizer
            .latest()
            .map_or((0.0, 0.0), |o| (o.linear, o.angular));
        // An unknown pose makes the navigator stop and wait.
        let unknown = Pose2D::new(f64::NAN, f64::NAN, f64::NAN);
        let update = navigator.update(&RobotState {
            pose: self.localizer.pose_at(time).unwrap_or(unknown),
            linear: speed.0,
            angular: speed.1,
            time,
        });
        let ended = matches!(
            update.status,
            NavigationStatus::Idle | NavigationStatus::Reached | NavigationStatus::Failed
        );
        self.stops_left = match ended {
            true => self.stops_left.saturating_sub(1),
            false => STOP_COMMANDS + 1,
        };
        if self.stops_left > 0 {
            send_command(&self.commands, update.linear, update.angular)?;
        }
        if update.planned {
            let path = navigator.path();
            let mut msg = nav_msgs::msg::Path::new().ok_or("cannot allocate a Path")?;
            msg.header.frame_id.assign(&self.map_frame);
            msg.poses = geometry_msgs::msg::PoseStampedSeq::<0>::new(path.len())
                .ok_or("cannot allocate poses")?;
            for (to, p) in msg.poses.as_slice_mut().iter_mut().zip(path) {
                to.header.frame_id.assign(&self.map_frame);
                (to.pose.position.x, to.pose.position.y) = (p.x, p.y);
                to.pose.orientation.w = 1.0;
            }
            self.paths.send(&msg)?;
        }
        if update.status != self.status {
            self.status = update.status;
            self.since = (time, false);
            let mut msg = std_msgs::msg::String::new().ok_or("cannot allocate a String")?;
            msg.data.assign(&format!("{:?}", update.status));
            self.statuses.send(&msg)?;
            let at = navigator.pose().unwrap_or(unknown);
            pr_info!(
                self.logger,
                "{:?} at ({:.2}, {:.2}, {:.2}), cost {:?} global, {:?} local, path of {} points, commands {:.2} s late",
                update.status,
                at.x,
                at.y,
                at.yaw,
                navigator.global_costmap().cost_at_world(at.x, at.y),
                navigator.local_costmap().cost_at_world(at.x, at.y),
                navigator.path().len(),
                navigator.command_delay()
            );
        }
        let explain = match update.status {
            NavigationStatus::Failed => true,
            NavigationStatus::WaitingForSensors => time - self.since.0 > LONG_WAIT,
            _ => false,
        };
        if explain && !self.since.1 {
            self.since.1 = true;
            let why = navigator.explain().to_string();
            pr_warn!(self.logger, "{}", why);
            let mut msg = std_msgs::msg::String::new().ok_or("cannot allocate a String")?;
            msg.data.assign(&why);
            self.explanations.send(&msg)?;
        }
        if ended && self.stops_left == 1 {
            navigator.flush();
        }
        if let Some(e) = navigator.error().filter(|_| !self.record.0.is_empty()) {
            pr_warn!(self.logger, "no longer recording: {}", e);
            self.record.0.clear();
        }
        Ok(())
    }
}

fn send_command(
    publisher: &Publisher<geometry_msgs::msg::Twist>,
    linear: f64,
    angular: f64,
) -> Result<(), DynError> {
    let mut msg = geometry_msgs::msg::Twist::new().ok_or("cannot allocate a Twist")?;
    msg.linear.x = linear;
    msg.angular.z = angular;
    publisher.send(&msg)
}

fn time_of_day() -> Result<f64, DynError> {
    let since = SystemTime::now().duration_since(SystemTime::UNIX_EPOCH)?;
    Ok(since.as_secs_f64())
}

fn main() -> Result<(), DynError> {
    // What the robot had for Nav2 comes first, the environment after it.
    let nav2 = match text("NAVIGATOR_NAV2_PARAMS", "") {
        file if file.is_empty() => None,
        file => Some(Nav2Params::read(file)?),
    };
    let of_nav2 = |topic: fn(&Nav2Params) -> &Option<String>, usual: &str| {
        let topic = nav2.as_ref().and_then(|p| topic(p).clone());
        topic.unwrap_or(usual.to_string())
    };
    let odom_topic = text("NAVIGATOR_ODOM_TOPIC", &of_nav2(|p| &p.odom_topic, "/odom"));
    let scan_topic = text("NAVIGATOR_SCAN_TOPIC", &of_nav2(|p| &p.scan_topic, "/scan"));
    let config = configuration(nav2.as_ref().map(|p| p.config.clone()).unwrap_or_default())?;
    let period = config.controller.model_dt;
    let use_sim_time = text("NAVIGATOR_USE_SIM_TIME", "false") == "true";
    let pose_topic = text("NAVIGATOR_POSE_TOPIC", "/amcl_pose");

    let zones = match text("NAVIGATOR_ZONES", "") {
        file if file.is_empty() => match &nav2 {
            Some(p) if p.zones_missing => {
                return Err(format!(
                    "NAVIGATOR_NAV2_PARAMS has zones that cannot be read, so that NAVIGATOR_ZONES is needed\n{p}"
                )
                .into());
            }
            Some(p) => p.zones.clone(),
            None => Zones::new(),
        },
        file => Zones::from_nav2(file)?,
    };

    // A map cut into tiles, read from disk as the robot goes, instead of one
    // from a map server.
    let tiles = text("NAVIGATOR_MAP_TILES", "");
    let navigator = match tiles.is_empty() {
        true => None,
        false => {
            let files = Arc::new(TileFiles::open(&tiles)?);
            let mut navigator = Navigator::with_tiles(config.clone(), files)?;
            if !zones.is_empty() {
                navigator.set_zones(zones.clone())?;
            }
            Some(Recorder::off(navigator))
        }
    };

    let record = text("NAVIGATOR_RECORD", "");
    if !(record.is_empty() || tiles.is_empty()) {
        return Err("a drive on a map of tiles cannot be recorded".into());
    }

    let ctx = Context::new()?;
    let node = ctx.create_node("navigator_node", None, Default::default())?;
    let latched = || Profile {
        durability: DurabilityPolicy::TransientLocal,
        reliability: ReliabilityPolicy::Reliable,
        depth: 1,
        ..Default::default()
    };
    let sensor = || Profile {
        reliability: ReliabilityPolicy::BestEffort,
        ..Default::default()
    };
    let logger = Logger::new("navigator_node");
    if let Some(p) = &nav2 {
        pr_info!(logger, "settings made for Nav2\n{}", p);
        for c in &p.cautions {
            pr_warn!(logger, "{}: {}", c.setting, c.why);
        }
    }
    let state = Rc::new(RefCell::new(Node {
        config,
        zones,
        laser: Pose2D::new(
            number("NAVIGATOR_LASER_X", 0.0)?,
            number("NAVIGATOR_LASER_Y", 0.0)?,
            number("NAVIGATOR_LASER_YAW", 0.0)?,
        ),
        localizer: match pose_topic.is_empty() {
            true => Localizer::with_odometry_on_map(),
            false => Localizer::default(),
        },
        navigator,
        record: (record, 0),
        map_frame: text("NAVIGATOR_MAP_FRAME", "map"),
        clock: None,
        status: NavigationStatus::Idle,
        since: (0.0, false),
        scans: (f64::NEG_INFINITY, 0),
        stops_left: 0,
        commands: node.create_publisher(&text("NAVIGATOR_CMD_TOPIC", "/cmd_vel"), None)?,
        paths: node.create_publisher("/planned_path", Some(latched()))?,
        statuses: node.create_publisher("/navigation_status", Some(latched()))?,
        explanations: node.create_publisher("/navigation_explanation", Some(latched()))?,
        logger,
    }));

    let mut selector = ctx.create_selector()?;
    macro_rules! subscribe {
        ($type:ty, $topic:expr, $qos:expr, |$node:ident, $msg:ident| $body:expr) => {{
            let state = state.clone();
            selector.add_subscriber(
                node.create_subscriber::<$type>($topic, $qos)?,
                Box::new(move |$msg| {
                    let $node = &mut *state.borrow_mut();
                    $body
                }),
            );
        }};
    }
    if tiles.is_empty() {
        subscribe!(
            nav_msgs::msg::OccupancyGrid,
            &text("NAVIGATOR_MAP_TOPIC", "/map"),
            Some(latched()),
            |node, msg| node.on_map(&msg)
        );
    }
    subscribe!(
        nav_msgs::msg::Odometry,
        &odom_topic,
        Some(sensor()),
        |node, msg| node.on_odometry(&msg)
    );
    subscribe!(
        sensor_msgs::msg::LaserScan,
        &scan_topic,
        Some(sensor()),
        |node, msg| node.on_scan(&msg)
    );
    subscribe!(
        geometry_msgs::msg::PoseStamped,
        "/goal_pose",
        None,
        |node, msg| node.on_goal(&msg)
    );
    if !pose_topic.is_empty() {
        subscribe!(
            geometry_msgs::msg::PoseWithCovarianceStamped,
            &pose_topic,
            Some(latched()),
            |node, msg| {
                if let Some(pose) = planar(&msg.pose.pose) {
                    node.localizer.correct(pose, seconds(&msg.header.stamp));
                }
            }
        );
    }
    if use_sim_time {
        subscribe!(
            rosgraph_msgs::msg::Clock,
            "/clock",
            Some(sensor()),
            |node, msg| node.clock = Some(seconds(&msg.clock))
        );
    }

    let mut last = f64::NEG_INFINITY;
    let mut wait = Duration::from_secs_f64(period);
    loop {
        // Sleep until a message comes or the next step is due.
        if let Err(e) = selector.wait_timeout(wait) {
            // Shutting down: do not leave the base driving.
            let _ = send_command(&state.borrow().commands, 0.0, 0.0);
            return Err(e);
        }
        let mut node = state.borrow_mut();
        let now = match use_sim_time {
            true => node.clock,
            false => Some(time_of_day()?),
        };
        let Some(now) = now else { continue };
        // Keep the rate; start afresh after a pause or a jump back.
        if now >= last + period || now < last {
            last = if (now - last - period).abs() < period {
                last + period
            } else {
                now
            };
            node.step(now)?;
        }
        // With simulated time /clock wakes it; the step may have taken a
        // while with the time of day.
        let left = match use_sim_time {
            true => period,
            false => last + period - time_of_day()?,
        };
        wait = Duration::from_secs_f64(left.clamp(1e-4, period));
    }
}
