//! `rust_robotics::navigation::Navigator` as a ROS 2 node: takes the place
//! of Nav2's servers between a localizer and the base. See
//! docs/ros2_integration.md for topics and settings.

mod localizer;
mod recall;
mod tf;

use std::{
    cell::RefCell, env, fs::File, io::BufWriter, path::Path, rc::Rc, sync::Arc, time::Duration,
    time::SystemTime,
};

use localizer::{compose, yaw_of, Localizer, Odometry};
use recall::Recall;
use rust_robotics::control::diff_drive_mppi::DiffDriveMppiConfig;
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::navigation::{
    explore::{Explorer, ExplorerConfig, ExplorerStatus},
    nav2::Nav2Params,
    record::Recorder,
    tiles::TileFiles,
    zones::Zones,
    Footprint, Goal, MapFile, NavigationStatus, Navigator, NavigatorConfig, OccupancyMap,
    RobotState, Scan,
};
use safe_drive::{
    context::Context,
    error::DynError,
    logger::Logger,
    msg::{
        builtin_interfaces::UnsafeTime,
        common_interfaces::{geometry_msgs, nav_msgs, sensor_msgs, std_msgs, visualization_msgs},
        interfaces::rosgraph_msgs,
        I8Seq,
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

/// While exploring, the map is sent and written this often \[s\].
const SEND_MAP: f64 = 2.0;
const WRITE_MAP: f64 = 30.0;

/// `map -> odom` is good for this long, as from AMCL \[s\].
const TF_AHEAD: f64 = 0.1;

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

/// Numbers with commas between them, `None` if it is not set.
fn numbers<const N: usize>(name: &str) -> Result<Option<[f64; N]>, DynError> {
    let raw = text(name, "");
    if raw.trim().is_empty() {
        return Ok(None);
    }
    let all: Result<Vec<f64>, _> = raw.split(',').map(|v| v.trim().parse()).collect();
    match all.ok().and_then(|v| v.try_into().ok()) {
        Some(v) => Ok(Some(v)),
        None => Err(format!("{name} is not {N} numbers with commas between: '{raw}'").into()),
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

fn stamp(t: f64) -> UnsafeTime {
    UnsafeTime {
        sec: t.floor() as i32,
        nanosec: ((t - t.floor()) * 1e9) as u32,
    }
}

fn planar(pose: &geometry_msgs::msg::Pose) -> Option<Pose2D> {
    let (p, q) = (&pose.position, &pose.orientation);
    let yaw = yaw_of(q.x, q.y, q.z, q.w)?;
    (p.x.is_finite() && p.y.is_finite()).then(|| Pose2D::new(p.x, p.y, yaw))
}

/// Makes a map of its own.
struct Exploring {
    explorer: Explorer,
    /// Where the map goes.
    file: String,
    status: Option<ExplorerStatus>,
    /// When the map was last sent and written.
    sent: f64,
    written: f64,
}

struct Node {
    config: NavigatorConfig,
    zones: Zones,
    /// Laser on the robot.
    laser: Pose2D,
    localizer: Localizer,
    navigator: Option<Recorder<BufWriter<File>>>,
    exploring: Option<Exploring>,
    /// There is no other localizer: the scans correct the odometry.
    alone: bool,
    recall: Option<Recall>,
    /// The last scan, on the map.
    scan: Option<Scan>,
    /// Frames of the odometry and of the robot, as the odometry says.
    frames: (String, String),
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
    maps: Option<Publisher<nav_msgs::msg::OccupancyGrid>>,
    transforms: Option<Publisher<tf::TFMessage>>,
    explored: Option<(
        Publisher<std_msgs::msg::String>,
        Publisher<std_msgs::msg::String>,
    )>,
    places: Option<Publisher<visualization_msgs::msg::MarkerArray>>,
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
        self.begin(&map, msg.header.frame_id.get_string());
    }

    /// Drive on this map from now on.
    fn begin(&mut self, map: &OccupancyMap, frame: String) {
        let new = match self.record.0.is_empty() {
            true => Navigator::new(self.config.clone(), map).map(Recorder::off),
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
                        Recorder::new(self.config.clone(), map, BufWriter::new(file))
                    }
                    Err(e) => {
                        pr_warn!(self.logger, "not recording to {}: {}", name, e);
                        Navigator::new(self.config.clone(), map).map(Recorder::off)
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
                new.set_doubts(self.doubts());
                let goals = self.navigator.iter().flat_map(|n| n.goals().copied());
                let goals: Vec<Goal> = goals.collect();
                if !goals.is_empty() && new.set_goals(goals).is_err() {
                    pr_warn!(self.logger, "the goal is not on the new map");
                }
                self.navigator = Some(new);
                self.map_frame = frame;
                pr_info!(self.logger, "map of {} x {} cells", map.width, map.height);
            }
            Err(e) => pr_warn!(self.logger, "ignoring a map: {}", e),
        }
    }

    fn doubts(&self) -> Vec<rust_robotics::navigation::Doubt> {
        let doubts = self.recall.as_ref().map(Recall::doubts);
        doubts.and_then(Result::ok).unwrap_or_default()
    }

    fn on_goal(&mut self, msg: &geometry_msgs::msg::PoseStamped) {
        let frame = msg.header.frame_id.get_string();
        if self.exploring.is_some() {
            pr_warn!(self.logger, "ignoring a goal: still exploring");
            return;
        }
        let doubts = self.doubts();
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
        navigator.set_doubts(doubts);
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
        if self.navigator.is_none() && self.exploring.is_none() {
            return;
        }
        // The explorer wants all by the odometry.
        let exploring = self.exploring.is_some();
        let pose_at = |time| match exploring {
            true => self.localizer.odometry_at(time),
            false => self.localizer.pose_at(time),
        };
        let robot = match (pose_at(time), self.localizer.latest()) {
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
                match pose_at(now.time).filter(|_| all) {
                    Some(robot) => robot,
                    None => return,
                }
            }
            (None, None) => return,
        };
        let ranges: Vec<f64> = msg.ranges.iter().map(|&r| f64::from(r)).collect();
        let mut scan = Scan::from_ranges(
            compose(robot, self.laser),
            time,
            f64::from(msg.angle_min),
            f64::from(msg.angle_increment),
            &ranges,
            (f64::from(msg.range_min), f64::from(msg.range_max)),
        );
        if let Some(e) = &mut self.exploring {
            e.explorer.observe_scan(&scan);
        } else if let Some(navigator) = &mut self.navigator {
            navigator.observe_scan(&scan);
            if let Some(by) = navigator.take_correction().filter(|_| self.alone) {
                self.localizer.shift(by);
            }
            if let Some(Err(e)) = self.recall.as_mut().map(|r| r.observe(navigator)) {
                pr_warn!(self.logger, "{}", e);
            }
        }
        if self.recall.is_some() {
            if let Some(robot) = self.localizer.pose_at(time) {
                scan.sensor = compose(robot, self.laser);
                self.scan = Some(scan);
            }
        }
    }

    fn on_odometry(&mut self, msg: &nav_msgs::msg::Odometry) {
        if self.frames.0.is_empty() {
            self.frames.0 = msg.header.frame_id.get_string();
        }
        if self.frames.1.is_empty() {
            self.frames.1 = msg.child_frame_id.get_string();
        }
        if let Some(pose) = planar(&msg.pose.pose) {
            self.localizer.add_odometry(Odometry {
                time: seconds(&msg.header.stamp),
                pose,
                linear: msg.twist.twist.linear.x,
                angular: msg.twist.twist.angular.z,
            });
        }
    }

    /// What a camera has recognized.
    fn on_things(&mut self, msg: &visualization_msgs::msg::MarkerArray) {
        let Some(recall) = &mut self.recall else {
            return;
        };
        // An empty one has no time.
        let latest = self.localizer.latest().map(|o| o.time);
        let time = match msg.markers.iter().next() {
            Some(m) if seconds(&m.header.stamp) > 0.0 => Some(seconds(&m.header.stamp)),
            _ => latest,
        };
        let Some(robot) = time.and_then(|t| self.localizer.pose_at(t)) else {
            pr_warn!(self.logger, "ignoring what was seen: no pose for that time");
            return;
        };
        let near = |s: &&Scan| time.is_some_and(|t| (s.time - t).abs() < 0.5);
        let scan = self.scan.as_ref().filter(near);
        let frames = (self.map_frame.as_str(), self.frames.1.as_str());
        match recall.see(msg, frames, robot, scan) {
            Ok(0) => {}
            Ok(n) => pr_warn!(
                self.logger,
                "ignoring {} of {} things: they need a name in `text` and a place in '{}' or '{}'",
                n,
                msg.markers.len(),
                self.map_frame,
                self.frames.1
            ),
            Err(e) => pr_warn!(self.logger, "{}", e),
        }
    }

    /// Somebody asks where something is.
    fn on_question(&mut self, name: &str) -> Result<(), DynError> {
        let (Some(recall), Some(places)) = (&self.recall, &self.places) else {
            return Ok(());
        };
        let time = self.localizer.latest().map_or(0.0, |o| o.time);
        let robot = self.localizer.pose_at(time).unwrap_or(Pose2D::origin());
        let found = recall.find(name, Point2D::new(robot.x, robot.y))?;
        pr_info!(self.logger, "'{}' may be at {} places", name, found.len());
        places.send(&recall::markers(&found, &self.map_frame, || stamp(time))?)
    }

    /// The robot's frame on the map, for others.
    fn send_transform(&self) -> Result<(), DynError> {
        let (Some(to), Some(at), Some(last)) = (
            &self.transforms,
            self.localizer.map_to_odom(),
            self.localizer.latest(),
        ) else {
            return Ok(());
        };
        to.send(&tf::TFMessage::of(
            &self.map_frame,
            &self.frames.0,
            at,
            stamp(last.time + TF_AHEAD),
        )?)
    }

    fn send_map(&self, map: &MapFile, time: f64) -> Result<(), DynError> {
        let Some(maps) = &self.maps else {
            return Ok(());
        };
        let mut msg = nav_msgs::msg::OccupancyGrid::new().ok_or("cannot allocate a map")?;
        msg.header.stamp = stamp(time);
        msg.header.frame_id.assign(&self.map_frame);
        msg.info.map_load_time = stamp(time);
        msg.info.resolution = map.resolution as f32;
        (msg.info.width, msg.info.height) = (map.width as u32, map.height as u32);
        (msg.info.origin.position.x, msg.info.origin.position.y) = (map.origin.x, map.origin.y);
        msg.info.origin.orientation.w = 1.0;
        msg.data = I8Seq::<0>::new(map.cells.len()).ok_or("cannot allocate the cells")?;
        msg.data.as_slice_mut().copy_from_slice(&map.cells);
        maps.send(&msg)
    }

    /// One control period without a map. With the last one the map is ready, and the
    /// robot takes goals on it.
    fn explore(&mut self, mut exploring: Exploring, time: f64) -> Result<(), DynError> {
        let speed = self
            .localizer
            .latest()
            .map_or((0.0, 0.0), |o| (o.linear, o.angular));
        let odometry = self.localizer.odometry_at(time);
        let explorer = &mut exploring.explorer;
        let update = explorer.update(&RobotState {
            pose: odometry.unwrap_or(Pose2D::new(f64::NAN, f64::NAN, f64::NAN)),
            linear: speed.0,
            angular: speed.1,
            time,
        });
        send_command(&self.commands, update.linear, update.angular)?;
        if let (Some(pose), Some(odometry)) = (explorer.pose(), odometry) {
            self.localizer.place(pose, odometry);
        }
        self.send_transform()?;
        if update.planned {
            send_path(&self.paths, &self.map_frame, explorer.path())?;
        }
        let status = explorer.status();
        let finished = status == ExplorerStatus::Finished;
        if exploring.status != Some(status) {
            exploring.status = Some(status);
            pr_info!(self.logger, "{:?}", status);
            if let Some((statuses, reports)) = &self.explored {
                send_text(statuses, &format!("{status:?}"))?;
                if finished {
                    let report = explorer.report().to_string();
                    pr_info!(self.logger, "{}", report);
                    send_text(reports, &report)?;
                }
            }
        }
        if explorer.pose().is_none() {
            self.exploring = Some(exploring);
            return Ok(());
        }
        let due = |last: f64, every: f64| finished || time - last >= every || time < last;
        let (send, write) = (
            due(exploring.sent, SEND_MAP),
            due(exploring.written, WRITE_MAP),
        );
        if send || write {
            let map = explorer.map();
            if send {
                exploring.sent = time;
                self.send_map(&map, time)?;
            }
            if write {
                exploring.written = time;
                self.write_map(&map, &exploring.file);
            }
            if finished {
                pr_info!(self.logger, "the map is in {}", exploring.file);
                self.stops_left = STOP_COMMANDS;
                self.begin(&map.map(), self.map_frame.clone());
                return Ok(());
            }
        }
        self.exploring = Some(exploring);
        Ok(())
    }

    /// The robot goes on if that fails.
    fn write_map(&self, map: &MapFile, file: &str) {
        if let Err(e) = map.write(file) {
            pr_warn!(self.logger, "cannot write the map: {}", e);
        }
    }

    /// What there is to do before the end.
    fn close(&mut self) {
        let _ = send_command(&self.commands, 0.0, 0.0);
        if let Some(e) = self
            .exploring
            .take()
            .filter(|e| e.explorer.pose().is_some())
        {
            self.write_map(&e.explorer.map(), &e.file);
        }
        if let Some(Err(e)) = self.recall.as_mut().map(|r| r.save(true)) {
            pr_warn!(self.logger, "{}", e);
        }
        if let Some(navigator) = &mut self.navigator {
            navigator.flush();
        }
    }

    /// One control period.
    fn step(&mut self, time: f64) -> Result<(), DynError> {
        if let Some(exploring) = self.exploring.take() {
            return self.explore(exploring, time);
        }
        self.send_transform()?;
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
            send_path(&self.paths, &self.map_frame, path)?;
        }
        if update.status != self.status {
            self.status = update.status;
            self.since = (time, false);
            send_text(&self.statuses, &format!("{:?}", update.status))?;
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
            send_text(&self.explanations, &why)?;
        }
        if ended && self.stops_left == 1 {
            navigator.flush();
            if let Some(Err(e)) = self.recall.as_mut().map(|r| r.save(true)) {
                pr_warn!(self.logger, "{}", e);
            }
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

fn send_path(
    publisher: &Publisher<nav_msgs::msg::Path>,
    frame: &str,
    path: &[Point2D],
) -> Result<(), DynError> {
    let mut msg = nav_msgs::msg::Path::new().ok_or("cannot allocate a Path")?;
    msg.header.frame_id.assign(frame);
    msg.poses =
        geometry_msgs::msg::PoseStampedSeq::<0>::new(path.len()).ok_or("cannot allocate poses")?;
    for (to, p) in msg.poses.as_slice_mut().iter_mut().zip(path) {
        to.header.frame_id.assign(frame);
        (to.pose.position.x, to.pose.position.y) = (p.x, p.y);
        to.pose.orientation.w = 1.0;
    }
    publisher.send(&msg)
}

fn send_text(publisher: &Publisher<std_msgs::msg::String>, text: &str) -> Result<(), DynError> {
    let mut msg = std_msgs::msg::String::new().ok_or("cannot allocate a String")?;
    msg.data.assign(text);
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
    let mut config = configuration(nav2.as_ref().map(|p| p.config.clone()).unwrap_or_default())?;
    let period = config.controller.model_dt;
    let use_sim_time = text("NAVIGATOR_USE_SIM_TIME", "false") == "true";
    let explore = text("NAVIGATOR_EXPLORE", "");
    // Whoever has made the map knows where the robot is on it.
    let alone = !explore.is_empty() || text("NAVIGATOR_LOCALIZE", "false") == "true";
    if alone {
        config.align_to_map = true;
    }
    let usual = if alone { "/initialpose" } else { "/amcl_pose" };
    let pose_topic = text("NAVIGATOR_POSE_TOPIC", usual);
    let laser = Pose2D::new(
        number("NAVIGATOR_LASER_X", 0.0)?,
        number("NAVIGATOR_LASER_Y", 0.0)?,
        number("NAVIGATOR_LASER_YAW", 0.0)?,
    );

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

    let memory = text("NAVIGATOR_MEMORY", "");
    let exploring = match explore.is_empty() {
        true => None,
        false => {
            if !tiles.is_empty() {
                return Err("NAVIGATOR_EXPLORE makes a map, NAVIGATOR_MAP_TILES is one".into());
            }
            if !zones.is_empty() {
                return Err("zones need a map: explore without them first".into());
            }
            // Neither is to be lost, and what is remembered is about another map.
            for file in [&explore, &memory] {
                if Path::new(file).exists() {
                    return Err(format!("{file} is there already, explore to another file").into());
                }
            }
            let d = ExplorerConfig::default();
            let area = numbers::<4>("NAVIGATOR_EXPLORE_AREA")?;
            Some(Exploring {
                explorer: Explorer::new(ExplorerConfig {
                    navigator: config.clone(),
                    sensor: laser,
                    range: number("NAVIGATOR_EXPLORE_RANGE", d.range)?,
                    area: area.map(|[x, y, u, v]| [Point2D::new(x, y), Point2D::new(u, v)]),
                    ..d
                })?,
                file: explore,
                status: None,
                sent: f64::NEG_INFINITY,
                written: f64::NEG_INFINITY,
            })
        }
    };
    let is_exploring = exploring.is_some();
    let recall = match memory.is_empty() {
        true => None,
        false => {
            let camera = numbers::<2>("NAVIGATOR_CAMERA")?;
            Some(Recall::open(&memory, camera.map(|[a, r]| (a, r)))?)
        }
    };
    let remembers = recall.is_some();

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
    if let Some(r) = &recall {
        pr_info!(logger, "{} things are remembered in {}", r.len(), memory);
    }
    let map_topic = text("NAVIGATOR_MAP_TOPIC", "/map");
    let state = Rc::new(RefCell::new(Node {
        config,
        zones,
        laser,
        localizer: match pose_topic.is_empty() || alone {
            true => Localizer::with_odometry_on_map(),
            false => Localizer::default(),
        },
        navigator,
        exploring,
        alone,
        recall,
        scan: None,
        frames: (String::new(), text("NAVIGATOR_BASE_FRAME", "")),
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
        maps: match is_exploring {
            true => Some(node.create_publisher(&map_topic, Some(latched()))?),
            false => None,
        },
        transforms: match alone {
            true => Some(node.create_publisher("/tf", None)?),
            false => None,
        },
        explored: match is_exploring {
            true => Some((
                node.create_publisher("/exploration_status", Some(latched()))?,
                node.create_publisher("/exploration_report", Some(latched()))?,
            )),
            false => None,
        },
        places: match remembers {
            true => Some(node.create_publisher("/thing_places", Some(latched()))?),
            false => None,
        },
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
    if tiles.is_empty() && !is_exploring {
        subscribe!(
            nav_msgs::msg::OccupancyGrid,
            &map_topic,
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
            // Somebody's click is over once it was; what AMCL has said is not.
            if alone { None } else { Some(latched()) },
            |node, msg| {
                if node.exploring.is_some() {
                    pr_warn!(node.logger, "ignoring a pose: still exploring");
                } else if let Some(pose) = planar(&msg.pose.pose) {
                    node.localizer.correct(pose, seconds(&msg.header.stamp));
                }
            }
        );
    }
    if remembers {
        subscribe!(
            visualization_msgs::msg::MarkerArray,
            "/things_seen",
            None,
            |node, msg| node.on_things(&msg)
        );
        subscribe!(std_msgs::msg::String, "/find_thing", None, |node, msg| {
            if let Err(e) = node.on_question(&msg.data.get_string()) {
                pr_warn!(node.logger, "{}", e);
            }
        });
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
            state.borrow_mut().close();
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
            if let Err(e) = node.step(now) {
                node.close();
                return Err(e);
            }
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
