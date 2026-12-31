//! Tells Nav2 where the robot is, in place of AMCL, and makes the map while somebody
//! drives, in place of SLAM Toolbox. Drives nothing itself. See
//! docs/ros2_integration.md for topics and settings.

mod localizer;
mod mount;
mod ros;
mod tf;

use std::{cell::RefCell, collections::VecDeque, path::Path, rc::Rc, time::Duration};

use localizer::{compose, Localizer, Odometry};
use mount::{Frames, Mount};
use ros::{
    latched, map_message, number, planar, seconds, send_text, sensor, stamp, text, time_of_day,
    TF_AHEAD,
};
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::navigation::{
    explore::{Explorer, ExplorerConfig},
    locate::Locator,
    MapFile, OccupancyMap, RobotState, Scan,
};
use safe_drive::{
    context::Context,
    error::DynError,
    logger::Logger,
    msg::{
        common_interfaces::{geometry_msgs, nav_msgs, sensor_msgs, std_msgs},
        interfaces::rosgraph_msgs,
    },
    pr_info, pr_warn,
    qos::Profile,
    topic::publisher::Publisher,
};

/// The transform is sent, and the map worked on, so often \[s\].
const PERIOD: f64 = 0.05;
/// While it is made, the map is sent and written so often \[s\].
const SEND_MAP: f64 = 2.0;
const WRITE_MAP: f64 = 30.0;
/// A scan waits so long for the transform of its time \[s\].
const WAIT: f64 = 0.5;
/// After so long without what it needs, it says so \[s\].
const LONG: f64 = 3.0;
/// A jump of the pose that is worth a warning \[m\].
const ELSEWHERE: f64 = 0.7;
/// Standard deviations that `/amcl_pose` claims \[m\], \[rad\]: about what it is off by on
/// records of real robots.
const SPREAD: (f64, f64) = (0.05, 0.02);

enum Way {
    /// No map yet: one is to come on the topic.
    Waiting,
    Making {
        explorer: Box<Explorer>,
        /// Where the map goes.
        file: String,
        sent: f64,
        written: f64,
    },
    Knowing(Box<Locator>),
}

struct Node {
    way: Way,
    /// By the transform from the odometry's frame, as Nav2 has it.
    odometry: Localizer,
    fixed: Frames,
    laser: Option<Mount>,
    /// Frames of the map, the odometry and the robot. The last is what the odometry's
    /// transforms lead to.
    frames: (String, String, String),
    waiting: VecDeque<(f64, Vec<f64>, [f64; 4])>,
    /// Somebody said where it is before there was a map or odometry.
    told: Option<Pose2D>,
    clock: Option<f64>,
    /// When it began, when the last scan came and was used, and what was last said to be
    /// missing.
    since: Option<f64>,
    came: Option<f64>,
    used: Option<f64>,
    missing: &'static str,
    status: String,
    sender: String,
    transforms: Publisher<tf::TFMessage>,
    maps: Option<Publisher<nav_msgs::msg::OccupancyGrid>>,
    poses: Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>,
    statuses: Publisher<std_msgs::msg::String>,
    logger: Logger,
}

impl Node {
    fn on_transform(&mut self, msg: &tf::TFMessage) {
        let (_, odometry, robot) = &mut self.frames;
        for (child, time, pose) in msg.poses_in(odometry) {
            if robot.is_empty() {
                *robot = child.clone();
                pr_info!(self.logger, "the odometry is '{}' -> '{}'", odometry, child);
            }
            if child == *robot {
                self.odometry.add_odometry(Odometry {
                    time,
                    pose,
                    linear: 0.0,
                    angular: 0.0,
                });
            }
        }
        self.work_off();
    }

    fn on_map(&mut self, msg: &nav_msgs::msg::OccupancyGrid) {
        let info = &msg.info;
        let Some(origin) = planar(&info.origin).filter(|o| o.yaw.abs() < 1e-6) else {
            pr_warn!(
                self.logger,
                "ignoring a map that is rotated or has no valid origin"
            );
            return;
        };
        self.frames.0 = msg.header.frame_id.get_string();
        self.know(&OccupancyMap {
            width: info.width as usize,
            height: info.height as usize,
            resolution: f64::from(info.resolution),
            origin: Point2D::new(origin.x, origin.y),
            cells: msg.data.as_slice(),
        });
    }

    fn know(&mut self, map: &OccupancyMap) {
        match Locator::new(map) {
            Ok(mut locator) => {
                pr_info!(self.logger, "map of {} x {} cells", map.width, map.height);
                // With another map of the same place it is still where it was.
                if let (Way::Knowing(old), Some(now)) = (&self.way, self.odometry.latest()) {
                    if let Some(pose) = old.pose(now.pose) {
                        locator.place(pose, now.pose);
                    }
                }
                self.way = Way::Knowing(Box::new(locator));
                self.place();
            }
            Err(e) => pr_warn!(self.logger, "ignoring a map: {}", e),
        }
    }

    /// Somebody says where it is.
    fn on_pose(&mut self, msg: &geometry_msgs::msg::PoseWithCovarianceStamped) {
        if matches!(&self.way, Way::Making { explorer, .. } if explorer.is_on_map()) {
            pr_warn!(self.logger, "ignoring a pose: the map is being made");
        } else if let Some(pose) = planar(&msg.pose.pose) {
            self.told = Some(pose);
            self.place();
        }
    }

    fn place(&mut self) {
        let Some(now) = self.odometry.latest() else {
            return;
        };
        let ready = match &self.way {
            Way::Waiting => false,
            // It has to have seen something first.
            Way::Making { explorer, .. } => !explorer.trail().is_empty(),
            Way::Knowing(_) => true,
        };
        let Some(pose) = self.told.take_if(|_| ready) else {
            return;
        };
        pr_info!(self.logger, "told to be at ({:.2}, {:.2})", pose.x, pose.y);
        match &mut self.way {
            Way::Waiting => {}
            Way::Making { explorer, .. } => explorer.place(pose, now.pose),
            Way::Knowing(locator) => locator.place(pose, now.pose),
        }
    }

    fn on_scan(&mut self, msg: &sensor_msgs::msg::LaserScan) {
        let time = seconds(&msg.header.stamp);
        self.came = Some(time);
        if self.laser.is_none() {
            self.sender = msg.header.frame_id.get_string();
            self.laser = self.fixed.mount(&self.frames.2, &self.sender);
            let Some(m) = self.laser else {
                return;
            };
            pr_info!(
                self.logger,
                "the laser '{}' is at ({:.3}, {:.3}) on the robot, turned by {:.1} degrees{}",
                self.sender,
                m.pose.x,
                m.pose.y,
                m.pose.yaw.to_degrees(),
                if m.flipped { ", upside down" } else { "" }
            );
            if m.tilted {
                pr_warn!(self.logger, "the laser is not level, by its transform");
            }
        }
        if self.waiting.back().is_some_and(|b| time < b.0) {
            // The clock went back.
            self.waiting.clear();
        }
        self.waiting.push_back((
            time,
            msg.ranges.iter().map(|&r| f64::from(r)).collect(),
            [
                msg.angle_min,
                msg.angle_increment,
                msg.range_min,
                msg.range_max,
            ]
            .map(f64::from),
        ));
        self.work_off();
    }

    /// Use the scans that the odometry has caught up with.
    fn work_off(&mut self) {
        let Some(now) = self.odometry.latest().map(|o| o.time) else {
            return;
        };
        while let Some((time, ..)) = self.waiting.front() {
            if *time > now {
                // It may still come.
                let newest = self.waiting.back().map_or(now, |b| b.0);
                if newest - time > WAIT {
                    self.waiting.pop_front();
                    continue;
                }
                return;
            }
            let Some((time, ranges, [from, step, near, far])) = self.waiting.pop_front() else {
                return;
            };
            let (Some(at), Some(laser)) = (self.odometry.odometry_at(time), self.laser) else {
                continue;
            };
            let way = if laser.flipped { -1.0 } else { 1.0 };
            let sensor = compose(at, laser.pose);
            let scan =
                Scan::from_ranges(sensor, time, way * from, way * step, &ranges, (near, far));
            if self.used.is_none() {
                if let Way::Making { explorer, .. } = &mut self.way {
                    if let Err(e) = explorer.set_sensor(laser.pose) {
                        pr_warn!(self.logger, "{}", e);
                    }
                }
            }
            self.used = Some(time);
            match &mut self.way {
                Way::Waiting => {}
                Way::Making { explorer, .. } => explorer.observe_scan(&scan),
                Way::Knowing(locator) => {
                    let before = locator.pose(at);
                    let fits = locator.observe(&scan, at);
                    if let Some(pose) = locator.pose(at).filter(|_| fits) {
                        let far = before.map_or(0.0, |b| (b.x - pose.x).hypot(b.y - pose.y));
                        if far > ELSEWHERE {
                            pr_warn!(
                                self.logger,
                                "the robot is {:.1} m from where it was taken to be, at ({:.2}, {:.2})",
                                far,
                                pose.x,
                                pose.y
                            );
                        }
                        if let Err(e) = self.send_pose(pose, time) {
                            pr_warn!(self.logger, "{}", e);
                        }
                    }
                }
            }
        }
    }

    fn send_pose(&self, pose: Pose2D, time: f64) -> Result<(), DynError> {
        let mut msg =
            geometry_msgs::msg::PoseWithCovarianceStamped::new().ok_or("cannot allocate a pose")?;
        msg.header.stamp = stamp(time);
        msg.header.frame_id.assign(&self.frames.0);
        let to = &mut msg.pose.pose;
        (to.position.x, to.position.y) = (pose.x, pose.y);
        (to.orientation.z, to.orientation.w) = (0.5 * pose.yaw).sin_cos();
        let c = &mut msg.pose.covariance;
        (c[0], c[7], c[35]) = (
            SPREAD.0 * SPREAD.0,
            SPREAD.0 * SPREAD.0,
            SPREAD.1 * SPREAD.1,
        );
        self.poses.send(&msg)
    }

    fn step(&mut self, now: f64) -> Result<(), DynError> {
        self.place();
        let latest = self.odometry.latest().copied();
        let mut to_send = None;
        let status = match &mut self.way {
            Way::Waiting => "WaitingForMap".to_string(),
            Way::Making {
                explorer,
                file,
                sent,
                written,
            } => {
                if let Some(o) = latest {
                    explorer.look_on(&RobotState {
                        pose: o.pose,
                        linear: 0.0,
                        angular: 0.0,
                        time: o.time,
                    });
                }
                if explorer.pose().is_some() {
                    let due = |last: f64, every: f64| now - last >= every || now < last;
                    let (send, write) = (due(*sent, SEND_MAP), due(*written, WRITE_MAP));
                    if send || write {
                        let map = explorer.map();
                        if write {
                            *written = now;
                            if let Err(e) = map.write(&*file) {
                                pr_warn!(self.logger, "cannot write the map: {}", e);
                            }
                        }
                        if send {
                            *sent = now;
                            to_send = Some(map);
                        }
                    }
                }
                match explorer.is_on_map() {
                    true => "Mapping".to_string(),
                    false => "Searching".to_string(),
                }
            }
            Way::Knowing(locator) => locator.status().to_string(),
        };
        if let (Some(map), Some(maps)) = (to_send, &self.maps) {
            maps.send(&map_message(&map, &self.frames.0, now)?)?;
        }
        if status != self.status {
            pr_info!(self.logger, "{}", status);
            send_text(&self.statuses, &status)?;
            self.status = status;
        }
        if let Some(o) = latest {
            let origin = match &self.way {
                Way::Waiting => None,
                Way::Making { explorer, .. } => explorer.pose().map(|p| {
                    self.odometry.place(p, o.pose);
                    self.odometry.map_to_odom()
                }),
                Way::Knowing(locator) => Some(locator.map_to_odometry()),
            };
            if let Some(origin) = origin.flatten() {
                self.transforms.send(&tf::TFMessage::of(
                    &self.frames.0,
                    &self.frames.1,
                    origin,
                    stamp(o.time + TF_AHEAD),
                )?)?;
            }
        }
        self.miss(now)
    }

    /// Say it if something does not come.
    fn miss(&mut self, now: f64) -> Result<(), DynError> {
        let since = *self.since.get_or_insert(now);
        if now < since {
            self.since = Some(now);
        }
        let recent = |t: Option<f64>| t.is_some_and(|t| (now - t).abs() < LONG);
        let of = self.odometry.latest().map(|o| o.time);
        let missing = if now - since < LONG {
            return Ok(());
        } else if self.came.is_none() {
            "no scans"
        } else if of.is_none() {
            "no odometry"
        } else if self.laser.is_none() {
            "no laser"
        } else if !recent(self.came) || !recent(of) {
            "old"
        } else if !recent(self.used) {
            "no match"
        } else {
            ""
        };
        if missing == self.missing {
            return Ok(());
        }
        self.missing = missing;
        let (_, odometry, robot) = &self.frames;
        let why = match missing {
            "no scans" => "There are no scans. NAVIGATOR_SCAN_TOPIC is their topic.".to_string(),
            "no odometry" => format!("Nothing on /tf leads from '{odometry}' to the robot. The base or robot_localization has to send that. NAVIGATOR_ODOM_FRAME is the name of the frame."),
            "no laser" => format!("It is not known where the laser is on the robot: no fixed transform connects '{}' with '{robot}'. Usually robot_state_publisher sends it on /tf_static; if not, set NAVIGATOR_LASER_X, _Y and _YAW.", self.sender),
            "old" => format!("Now it is {now:.1} s, but the last scan is of {:.1} s and the last transform from '{odometry}' of {:.1} s. Either they have stopped, or the clocks do not agree (NAVIGATOR_USE_SIM_TIME).", self.came.unwrap_or(0.0), of.unwrap_or(0.0)),
            "no match" => format!("Scans and transforms from '{odometry}' come, but never for the same time: the last are of {:.2} s and {:.2} s.", self.came.unwrap_or(0.0), of.unwrap_or(0.0)),
            _ => {
                pr_info!(self.logger, "all it needs is there");
                return Ok(());
            }
        };
        pr_warn!(self.logger, "{}", why);
        send_text(&self.statuses, &why)?;
        self.status = why;
        Ok(())
    }

    fn close(&mut self) {
        if let Way::Making { explorer, file, .. } = &mut self.way {
            if !explorer.is_on_map() {
                pr_warn!(
                    self.logger,
                    "the robot was not found on the map, so there is no {}",
                    file
                );
            }
            if let (Some(_), Some(o)) = (explorer.pose(), self.odometry.latest()) {
                // Also what is still to be corrected.
                for _ in 0..2000 {
                    explorer.look_on(&RobotState {
                        pose: o.pose,
                        linear: 0.0,
                        angular: 0.0,
                        time: o.time,
                    });
                }
                match explorer.map().write(&*file) {
                    Ok(()) => pr_info!(self.logger, "the map is in {}", file),
                    Err(e) => pr_warn!(self.logger, "cannot write the map: {}", e),
                }
            }
        }
    }
}

fn main() -> Result<(), DynError> {
    let use_sim_time = text("NAVIGATOR_USE_SIM_TIME", "false") == "true";
    let file = text("NAVIGATOR_MAP", "");
    let names = ["X", "Y", "YAW", "FLIPPED"].map(|n| format!("NAVIGATOR_LASER_{n}"));
    let laser = match names.iter().any(|n| std::env::var(n).is_ok()) {
        false => None,
        true => {
            let pose = Pose2D::new(
                number(&names[0], 0.0)?,
                number(&names[1], 0.0)?,
                number(&names[2], 0.0)?,
            );
            Some(Mount::new(pose, text(&names[3], "false") == "true"))
        }
    };
    let own = match !file.is_empty() && Path::new(&file).exists() {
        true => Some(MapFile::read(&file)?),
        false => None,
    };
    // Going on with a map: where the new one goes.
    let new = text("NAVIGATOR_NEW_MAP", "");
    if !new.is_empty() {
        if own.is_none() {
            return Err(
                "NAVIGATOR_NEW_MAP goes on with the map of NAVIGATOR_MAP, which is not there"
                    .into(),
            );
        }
        for path in [Path::new(&new), &Path::new(&new).with_extension("pgm")] {
            if path.exists() {
                return Err(format!(
                    "{} is there already, and is not overwritten: go on with it (NAVIGATOR_MAP), or give the new map another name",
                    path.display()
                )
                .into());
            }
        }
    }
    let making = !new.is_empty() || (own.is_none() && !file.is_empty());
    let out = if new.is_empty() { &file } else { &new };
    let way = match making {
        false => Way::Waiting,
        true => {
            let folder = Path::new(out)
                .parent()
                .filter(|p| !p.as_os_str().is_empty());
            if folder.is_some_and(|f| !f.is_dir()) {
                return Err(format!("there is no folder for {out}").into());
            }
            let d = ExplorerConfig::default();
            let config = ExplorerConfig {
                range: number("NAVIGATOR_EXPLORE_RANGE", d.range)?,
                ..d
            };
            Way::Making {
                explorer: Box::new(match &own {
                    Some(map) => Explorer::going_on(config, &map.map())?,
                    None => Explorer::new(config)?,
                }),
                file: out.clone(),
                sent: f64::NEG_INFINITY,
                written: f64::NEG_INFINITY,
            }
        }
    };

    let ctx = Context::new()?;
    let node = ctx.create_node("locator_node", None, Default::default())?;
    let logger = Logger::new("locator_node");
    let map_topic = text("NAVIGATOR_MAP_TOPIC", "/map");
    let several = |d: Profile| Profile { depth: 100, ..d };
    let state = Rc::new(RefCell::new(Node {
        way,
        odometry: Localizer::with_odometry_on_map(),
        fixed: Frames::default(),
        laser,
        frames: (
            text("NAVIGATOR_MAP_FRAME", "map"),
            text("NAVIGATOR_ODOM_FRAME", "odom"),
            text("NAVIGATOR_BASE_FRAME", ""),
        ),
        waiting: VecDeque::new(),
        told: None,
        clock: None,
        since: None,
        came: None,
        used: None,
        missing: "",
        status: String::new(),
        sender: String::new(),
        transforms: node.create_publisher("/tf", None)?,
        maps: match file.is_empty() {
            true => None,
            false => Some(node.create_publisher(&map_topic, Some(latched()))?),
        },
        poses: node.create_publisher("/amcl_pose", Some(latched()))?,
        statuses: node.create_publisher("/localization_status", Some(latched()))?,
        logger,
    }));
    if let Some(map) = &own {
        let mut node = state.borrow_mut();
        pr_info!(node.logger, "the map is {}", file);
        if making {
            pr_info!(
                node.logger,
                "it is gone on with; the new map goes to {} and is complete once this node is stopped",
                new
            );
        } else {
            node.know(&map.map());
        }
        let time = if use_sim_time { 0.0 } else { time_of_day()? };
        if let Some(maps) = &node.maps {
            maps.send(&map_message(map, &node.frames.0, time)?)?;
        }
    } else if making {
        let node = state.borrow();
        pr_info!(
            node.logger,
            "{} is not there yet: it is made while somebody drives the robot, and is complete once this node is stopped",
            file
        );
    }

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
    subscribe!(
        tf::TFMessage,
        "/tf_static",
        Some(several(latched())),
        |node, msg| msg.read_into(&mut node.fixed)
    );
    subscribe!(
        tf::TFMessage,
        "/tf",
        Some(several(Profile::default())),
        |node, msg| node.on_transform(&msg)
    );
    subscribe!(
        sensor_msgs::msg::LaserScan,
        &text("NAVIGATOR_SCAN_TOPIC", "/scan"),
        Some(sensor()),
        |node, msg| node.on_scan(&msg)
    );
    subscribe!(
        geometry_msgs::msg::PoseWithCovarianceStamped,
        "/initialpose",
        None,
        |node, msg| node.on_pose(&msg)
    );
    if file.is_empty() {
        subscribe!(
            nav_msgs::msg::OccupancyGrid,
            &map_topic,
            Some(latched()),
            |node, msg| node.on_map(&msg)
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

    // Ctrl-C is how it is meant to end, also in the middle of a step. safe_drive keeps the type of
    // this to itself.
    let end = |e: DynError| match e.to_string() == "Signaled" {
        true => Ok(()),
        false => Err(e),
    };
    let mut last = f64::NEG_INFINITY;
    loop {
        if let Err(e) = selector.wait_timeout(Duration::from_secs_f64(PERIOD)) {
            state.borrow_mut().close();
            return end(e);
        }
        let mut node = state.borrow_mut();
        let now = match use_sim_time {
            true => node.clock,
            false => Some(time_of_day()?),
        };
        let Some(now) = now else { continue };
        if now >= last + 0.9 * PERIOD || now < last {
            last = now;
            if let Err(e) = node.step(now) {
                node.close();
                return end(e);
            }
        }
    }
}
