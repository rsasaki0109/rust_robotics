//! `rust_robotics::navigation::Navigator` as a ROS 2 node: takes the place
//! of Nav2's servers between a localizer and the base. See
//! docs/ros2_integration.md for topics and settings.

mod action;
mod lifecycle;
mod localizer;
mod mount;
mod recall;
mod ros;
mod stop;
mod tf;

use std::{
    cell::RefCell,
    env,
    fs::File,
    io::BufWriter,
    path::Path,
    rc::Rc,
    sync::Arc,
    time::{Duration, Instant},
};

use action::{left_of, Actions, Errand, Fault, Place, Progress, Unreachable, Way};
use localizer::{compose, Localizer, Odometry};
use mount::{Frames, Mount};
use recall::Recall;
use ros::{
    amcl_pose, latched, map_message, number, numbers, path_message, planar, seconds, send_text,
    sensor, stamp, text, time_of_day, TF_AHEAD,
};
use rust_robotics::control::diff_drive_mppi::DiffDriveMppiConfig;
use rust_robotics::control::recovery::{MotionStatus, Movement};
use rust_robotics::core::{Point2D, Pose2D, RoboticsError};
use rust_robotics::navigation::{
    by_hand::{ByHand, Hindrance},
    explore::{Explorer, ExplorerConfig, ExplorerStatus},
    nav2::Nav2Params,
    orders::NoWayKind,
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
        common_interfaces::{geometry_msgs, nav_msgs, sensor_msgs, std_msgs, visualization_msgs},
        interfaces::rosgraph_msgs,
    },
    pr_info, pr_warn,
    qos::Profile,
    topic::publisher::Publisher,
};

/// Places that the robot is sent to are looked at for so long in one period \[s\].
const LOOK_AHEAD: f64 = 0.02;

/// Zero commands sent after the end of a drive, before falling silent so
/// that others may use the base.
const STOP_COMMANDS: usize = 20;

/// Waiting for sensors for so long is worth an explanation, and so is not to know
/// where the laser is \[s\].
const LONG_WAIT: f64 = 3.0;

/// Of several goals all but the last are passed as near as this \[m\].
const PASS: f64 = 0.5;

/// `/amcl_pose` is sent when the robot has moved by this, as AMCL does \[m\], \[rad\].
const MOVED: (f64, f64) = (0.25, 0.2);

/// What holds back a robot that is driven by hand is told after so long \[s\], and again if it is
/// so far from there \[m\].
const HELD_BACK: (f64, f64) = (0.3, 0.5);

/// While exploring, the map is sent and written this often \[s\].
const SEND_MAP: f64 = 2.0;
const WRITE_MAP: f64 = 30.0;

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

type Drive = Recorder<BufWriter<File>>;

struct Node {
    config: NavigatorConfig,
    zones: Zones,
    /// Laser on the robot, `None` until it is known.
    laser: Option<Mount>,
    /// What is fixed to what.
    fixed: Frames,
    /// When the first scan came of which it is not known from where, and whether that
    /// was said.
    lost: (Option<f64>, bool),
    localizer: Localizer,
    navigator: Option<Drive>,
    /// In its place while somebody steers, or a movement is made, and it is not known where
    /// the robot is on a map: this one goes by the odometry.
    blind: Option<Drive>,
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
    /// What the stick says is good for so long \[s\].
    stick_time: f64,
    /// Since when the robot is held back while somebody steers, and where that was told last.
    held_back: (Option<f64>, Option<Point2D>),
    commands: Commands,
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
    /// A goal that came by topic, and to which there was no way then.
    doubtful: Option<Place>,
    /// Goals that came by the action of Nav2.
    actions: Rc<RefCell<Actions>>,
    /// If there is no AMCL: for where the robot is, and where it was last sent.
    poses: Option<(
        Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>,
        Option<Pose2D>,
    )>,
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
                let old = self.navigator.as_ref();
                let path = old.map_or(Vec::new(), |n| n.path_left().to_vec());
                let by_hand = old.and_then(|n| n.by_hand());
                let set = match (path.is_empty(), goals.is_empty()) {
                    _ if by_hand.is_some() => {
                        let left = by_hand.and_then(|h| h.left).map(|t| t.max(0.01));
                        new.drive_by_hand(left, self.stick_time)
                    }
                    (false, _) => new.follow_path(&path),
                    (_, false) => new.set_goals(goals),
                    _ => Ok(()),
                };
                if set.is_err() {
                    pr_warn!(self.logger, "the goal is not on the new map");
                }
                self.navigator = Some(new);
                self.map_frame = frame;
                self.actions.borrow_mut().map_changed();
                pr_info!(self.logger, "map of {} x {} cells", map.width, map.height);
            }
            Err(e) => pr_warn!(self.logger, "ignoring a map: {}", e),
        }
    }

    fn doubts(&self) -> Vec<rust_robotics::navigation::Doubt> {
        let doubts = self.recall.as_ref().map(Recall::doubts);
        doubts.and_then(Result::ok).unwrap_or_default()
    }

    /// A goal by topic.
    fn on_goal(&mut self, msg: &geometry_msgs::msg::PoseStamped) -> Result<(), DynError> {
        if let Err(why) = self.can_drive() {
            pr_warn!(self.logger, "ignoring a goal: {}", why);
            return Ok(());
        }
        let place = Place::of(msg);
        self.doubtful = None;
        match self.go_to(&[place.clone()]) {
            Ok(()) => {
                let actions = self.actions.clone();
                let mut actions = actions.borrow_mut();
                let navigator = self.navigator.as_mut().filter(|_| !actions.just_tries());
                if navigator.is_some_and(|n| n.end_of_way(None, place.goal).is_none()) {
                    self.stand_still();
                    self.doubtful = Some(place);
                }
                actions.replaced()
            }
            Err((_, why)) => {
                pr_warn!(self.logger, "ignoring a goal: {}", why);
                Ok(())
            }
        }
    }

    fn can_drive(&self) -> Result<(), &'static str> {
        match (&self.exploring, &self.navigator) {
            (Some(_), _) => Err("still exploring"),
            (None, None) => Err("no map yet"),
            _ => Ok(()),
        }
    }

    /// What is to drive by hand or make a movement.
    fn at_hand(&mut self) -> Result<&mut Drive, (Fault, String)> {
        let lost = self.localizer.map_to_odom().is_none();
        if self.exploring.is_none() && !lost && self.navigator.is_some() {
            self.blind = None;
        } else {
            if let Some(navigator) = &mut self.navigator {
                navigator.cancel();
            }
            let new = Navigator::without_map(self.config.clone());
            let new = new.map_err(|e| (Fault::Invalid, e.to_string()))?;
            if !self.zones.is_empty() {
                pr_warn!(
                    self.logger,
                    "it is not known where the robot is on a map, so that zones do not keep it out"
                );
            }
            self.blind = Some(Recorder::off(new));
        }
        let drive = self.blind.as_mut().or(self.navigator.as_mut());
        drive.ok_or_else(|| (Fault::Frame, "no map yet".to_string()))
    }

    /// Or why not, with the number that Nav2 has for it.
    fn go_to(&mut self, places: &[Place]) -> Result<(), (Fault, String)> {
        for place in places {
            self.is_on_map(&place.frame)?;
        }
        let mut goals: Vec<Goal> = places.iter().map(|p| p.goal).collect();
        // The robot only passes the others.
        if let Some((_, passed)) = goals.split_last_mut() {
            passed.iter_mut().for_each(|g| g.yaw = None);
        }
        let doubts = self.doubts();
        let none = || (Fault::OffMap, "no map yet".to_string());
        let navigator = self.navigator.as_mut().ok_or_else(none)?;
        self.blind = None;
        navigator.set_doubts(doubts);
        let said = goals.iter().map(|g| g.position);
        let said: Vec<String> = said.map(|p| format!("({:.2}, {:.2})", p.x, p.y)).collect();
        let set = navigator.set_goals(goals);
        set.map_err(|e| (Fault::OffMap, e.to_string()))?;
        pr_info!(self.logger, "goal {}", said.join(", "));
        Ok(())
    }

    fn is_on_map(&self, frame: &str) -> Result<(), (Fault, String)> {
        if frame == self.map_frame {
            return Ok(());
        }
        let why = format!("it is in frame '{frame}', not '{}'", self.map_frame);
        Err((Fault::Frame, why))
    }

    /// Likewise along a path that somebody gave.
    fn go_along(&mut self, (frame, path): &Way) -> Result<(), (Fault, String)> {
        if !path.is_empty() {
            self.is_on_map(frame)?;
        }
        let none = || (Fault::OffMap, "no map yet".to_string());
        let navigator = self.navigator.as_mut().ok_or_else(none)?;
        self.blind = None;
        let set = navigator.follow_path(path);
        set.map_err(|e| (Fault::Invalid, e.to_string()))?;
        pr_info!(self.logger, "a path of {} poses", path.len());
        Ok(())
    }

    fn make(
        &mut self,
        movement: Movement,
        speed: Option<f64>,
        time: Option<f64>,
    ) -> Result<(), (Fault, String)> {
        let navigator = self.at_hand()?;
        let set = navigator.make_movement(movement, speed, time);
        set.map_err(|e| (Fault::Invalid, e.to_string()))?;
        pr_info!(self.logger, "{:?}", movement);
        Ok(())
    }

    /// Somebody takes over.
    fn take_over(&mut self, time: Option<f64>) -> Result<(), (Fault, String)> {
        let stick_time = self.stick_time;
        let set = self.at_hand()?.drive_by_hand(time, stick_time);
        set.map_err(|e| (Fault::Invalid, e.to_string()))?;
        self.held_back = (None, None);
        let how = self.blind.is_some();
        let how = if how { ", by the odometry" } else { "" };
        pr_info!(self.logger, "driven by hand{}", how);
        Ok(())
    }

    /// What the stick says counts only while somebody steers.
    fn on_stick(&mut self, twist: &geometry_msgs::msg::Twist) {
        let by_hand = |n: &&mut Recorder<_>| n.by_hand().is_some();
        let drive = self.blind.as_mut().or(self.navigator.as_mut());
        let Some(navigator) = drive.filter(by_hand) else {
            return;
        };
        if let Err(e) = navigator.steer(twist.linear.x, twist.angular.z) {
            pr_warn!(self.logger, "ignoring the stick: {}", e);
        }
    }

    /// Whoever steered is done.
    fn on_let_go(&mut self) -> Result<(), DynError> {
        let Some(navigator) = self.blind.as_mut().or(self.navigator.as_mut()) else {
            return Ok(());
        };
        if navigator.by_hand().is_none() {
            return Ok(());
        }
        navigator.let_go();
        let mut actions = self.actions.borrow_mut();
        match actions.is_by_hand() {
            true => actions.reached(0.0),
            false => Ok(()),
        }
    }

    /// Tells whoever steers why the robot does not do as it is told.
    fn tell_what_holds_it(
        &mut self,
        now: Option<ByHand>,
        blind: bool,
        time: f64,
    ) -> Result<(), DynError> {
        let Some(hindrance) = now.and_then(|h| h.hindrance) else {
            // The same place is worth telling again once the robot was free.
            if self.held_back.0.take().is_none() {
                self.held_back.1 = None;
            }
            return Ok(());
        };
        let since = *self.held_back.0.get_or_insert(time);
        let at = hindrance.at();
        let same = |p: Point2D| (p.x - at.x).hypot(p.y - at.y) < HELD_BACK.1;
        if time - since < HELD_BACK.0 || self.held_back.1.is_some_and(same) {
            return Ok(());
        }
        self.held_back.1 = Some(at);
        let why = match (blind, self.localizer.map_to_odom()) {
            (false, _) => format!("Driven by hand, {hindrance}."),
            // While a map is being made that is where others look.
            (true, Some(frame)) => format!("Driven by hand, {}.", seen_from(hindrance, frame)),
            (true, None) => {
                format!("Driven by hand, {hindrance}. That is by the odometry, without a map.")
            }
        };
        pr_info!(self.logger, "{}", why);
        send_text(&self.explanations, &why)
    }

    /// The way that somebody wants to know.
    fn find(&mut self, errand: &Errand) -> Result<Way, (Fault, String)> {
        let frame = self.map_frame.clone();
        let none = || (Fault::OffMap, "no map yet".to_string());
        match errand {
            Errand::FindWay(from, goals) => {
                for place in from.iter().chain(goals) {
                    self.is_on_map(&place.frame)?;
                }
                let from = from.as_ref().map(|p| {
                    let at = p.goal.position;
                    Pose2D::new(at.x, at.y, p.goal.yaw.unwrap_or(0.0))
                });
                let goals: Vec<Goal> = goals.iter().map(|p| p.goal).collect();
                let navigator = self.navigator.as_mut().ok_or_else(none)?;
                let way = navigator.way(from, &goals);
                way.map(|way| (frame, way))
                    .map_err(|no| (no.kind.into(), no.to_string()))
            }
            Errand::Smooth((of, path)) => {
                self.is_on_map(of)?;
                let navigator = self.navigator.as_mut().ok_or_else(none)?;
                match navigator.smoothed(path) {
                    Ok(way) => Ok((frame, way)),
                    Err(e @ RoboticsError::PlanningError(_)) => {
                        Err((Fault::Blocked, e.to_string()))
                    }
                    Err(e) => Err((Fault::Invalid, e.to_string())),
                }
            }
            _ => Err((Fault::Invalid, "that is no question".into())),
        }
    }

    /// Whether the places that the robot was sent to can be reached, before it sets off. False as
    /// long as that is not done.
    fn look_ahead(&mut self, actions: &mut Actions) -> Result<bool, DynError> {
        let began = Instant::now();
        while let Some((from, place)) = actions.to_look_at() {
            // Else a robot that drives would not be watched.
            if began.elapsed().as_secs_f64() > LOOK_AHEAD {
                self.stand_still();
                return Ok(false);
            }
            if let Err(no) = self.is_on_map(&place.frame) {
                actions.looked(Err(no));
                continue;
            }
            let Some(navigator) = &mut self.navigator else {
                actions.cannot_look();
                break;
            };
            if let Some(end) = navigator.end_of_way(from, place.goal) {
                actions.looked(Ok(Some(end)));
                continue;
            }
            // To find out why takes longer.
            if self.stand_still() {
                return Ok(false);
            }
            let Some(navigator) = &mut self.navigator else {
                break;
            };
            match navigator.way(from, &[place.goal]) {
                Ok(way) => actions.looked(Ok(way.last().copied())),
                Err(no) if no.for_good => actions.looked(Err((no.kind.into(), no.to_string()))),
                Err(no) if no.kind == NoWayKind::Shut || no.kind == NoWayKind::GoalBlocked => {
                    // That may be gone by the time that the robot is there.
                    let what = actions.looks_at();
                    let said = format!("The robot goes to look, but for now {what} is shut: {no}");
                    pr_info!(self.logger, "{}", said);
                    send_text(&self.explanations, &said)?;
                    actions.looked(Ok(None));
                }
                Err(_) => actions.cannot_look(),
            }
        }
        if let Some(said) = actions.judge()? {
            pr_warn!(self.logger, "{}", said);
            send_text(&self.explanations, &said)?;
            if !actions.is_active() {
                self.stand_still();
            }
        }
        Ok(true)
    }

    /// Says whether the robot was driving until now.
    fn stand_still(&mut self) -> bool {
        use NavigationStatus::{Failed, Idle, Reached};
        let mut drove = false;
        for navigator in self.blind.iter_mut().chain(&mut self.navigator) {
            drove |= !matches!(navigator.status(), Idle | Reached | Failed);
            navigator.cancel();
        }
        drove
    }

    /// There was no way to a goal that came by topic. If that is for good, the robot stays.
    fn look_at_doubtful(&mut self) -> Result<(), DynError> {
        let Some(place) = self.doubtful.take() else {
            return Ok(());
        };
        let way = self.navigator.as_mut().map(|n| n.way(None, &[place.goal]));
        let why = match way {
            Some(Err(no)) if no.for_good => no.to_string(),
            _ => match self.go_to(&[place]) {
                Ok(()) => return Ok(()),
                Err((_, why)) => why,
            },
        };
        let said = format!("The robot does not set off.\n{why}");
        pr_warn!(self.logger, "{}", said);
        send_text(&self.explanations, &said)
    }

    /// What was asked for by the action since the last period.
    fn heed_actions(&mut self, time: f64) -> Result<(), DynError> {
        let actions = self.actions.clone();
        let mut actions = actions.borrow_mut();
        while let Some(errand) = actions.question() {
            let began = Instant::now();
            let answer = self.find(&errand);
            if let Err((_, why)) = &answer {
                pr_info!(self.logger, "asked for a way: {}", why);
            }
            actions.answer(answer, began.elapsed().as_secs_f64())?;
        }
        match actions.take()? {
            true => self.doubtful = None,
            false => self.look_at_doubtful()?,
        }
        if actions.is_cancelled()? {
            self.stand_still();
            pr_info!(self.logger, "the goal was cancelled");
            actions.cancelled()?;
        }
        if !self.look_ahead(&mut actions)? {
            return Ok(());
        }
        if let Some(errand) = actions.set_off(time) {
            let set = match errand {
                Errand::Path(way) => self.go_along(&way),
                Errand::Movement(Ok((movement, speed, time))) => self.make(movement, speed, time),
                Errand::ByHand(time) => self.take_over(time),
                Errand::Movement(Err(why)) => Err((Fault::Invalid, why.to_string())),
                Errand::Places(places) | Errand::Waypoints(places, ..) => self.go_to(&places),
                _ => Err((Fault::Invalid, "that is a question".into())),
            };
            if let Err((fault, why)) = set {
                pr_warn!(self.logger, "ignoring a goal: {}", why);
                // Nor is it to go on to the one before, which this was to replace.
                self.stand_still();
                actions.failed(fault, &why, time)?;
            }
        }
        Ok(())
    }

    /// Where this scan comes from, if the fixed transforms say it by now.
    fn find_laser(&mut self, msg: &sensor_msgs::msg::LaserScan) -> Option<Mount> {
        let now = self.localizer.latest()?.time;
        let from = msg.header.frame_id.get_string();
        let robots: Vec<&str> = match self.frames.1.as_str() {
            "" => vec!["base_footprint", "base_link"],
            named => vec![named],
        };
        let found = robots.iter().find_map(|r| self.fixed.mount(r, &from));
        if let Some(m) = found {
            pr_info!(
                self.logger,
                "the laser '{}' is at ({:.3}, {:.3}) on the robot, turned by {:.1} degrees{}",
                from,
                m.pose.x,
                m.pose.y,
                m.pose.yaw.to_degrees(),
                if m.flipped { ", upside down" } else { "" }
            );
            if m.tilted {
                pr_warn!(self.logger, "the laser is not level, by its transform");
            }
            if let Some(Err(e)) = self
                .exploring
                .as_mut()
                .map(|e| e.explorer.set_sensor(m.pose))
            {
                pr_warn!(self.logger, "{}", e);
                return None;
            }
            self.laser = found;
            return found;
        }
        let since = *self.lost.0.get_or_insert(now);
        if now - since > LONG_WAIT && !self.lost.1 {
            self.lost.1 = true;
            let why = format!(
                "It is not known where the laser is on the robot: no fixed transform connects '{from}' with '{}'. The robot stands still until one comes on /tf_static. If nothing sends it, set NAVIGATOR_LASER_X, _Y and _YAW; all 0 if the laser is in the middle and looks ahead.",
                robots.join("' or '")
            );
            pr_warn!(self.logger, "{}", why);
            if let Err(e) = send_text(&self.explanations, &why) {
                pr_warn!(self.logger, "{}", e);
            }
        }
        None
    }

    fn on_scan(&mut self, msg: &sensor_msgs::msg::LaserScan) {
        let time = seconds(&msg.header.stamp);
        let Some(laser) = self.laser.or_else(|| self.find_laser(msg)) else {
            return;
        };
        if self.navigator.is_none() && self.exploring.is_none() && self.blind.is_none() {
            return;
        }
        // These want all by the odometry.
        let by_odometry = self.exploring.is_some() || self.blind.is_some();
        let pose_at = |time| match by_odometry {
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
        let way = if laser.flipped { -1.0 } else { 1.0 };
        let mut scan = Scan::from_ranges(
            compose(robot, laser.pose),
            time,
            way * f64::from(msg.angle_min),
            way * f64::from(msg.angle_increment),
            &ranges,
            (f64::from(msg.range_min), f64::from(msg.range_max)),
        );
        if by_odometry {
            if let Some(blind) = &mut self.blind {
                blind.observe_scan(&scan);
            }
            if let Some(e) = &mut self.exploring {
                e.explorer.observe_scan(&scan);
            }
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
                scan.sensor = compose(robot, laser.pose);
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

    /// Tells those who wait for AMCL where the robot is.
    fn send_pose(&mut self, time: f64) -> Result<(), DynError> {
        let (Some((to, last)), Some(pose)) = (&mut self.poses, self.localizer.pose_at(time)) else {
            return Ok(());
        };
        let moved = last.is_none_or(|l: Pose2D| {
            let turned = (pose.yaw - l.yaw).sin().atan2((pose.yaw - l.yaw).cos());
            (pose.x - l.x).hypot(pose.y - l.y) > MOVED.0 || turned.abs() > MOVED.1
        });
        if moved {
            *last = Some(pose);
            to.send(&amcl_pose(pose, &self.map_frame, time)?)?;
        }
        Ok(())
    }

    fn send_map(&self, map: &MapFile, time: f64) -> Result<(), DynError> {
        match &self.maps {
            Some(maps) => maps.send(&map_message(map, &self.map_frame, time)?),
            None => Ok(()),
        }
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
        let state = RobotState {
            pose: odometry.unwrap_or(Pose2D::new(f64::NAN, f64::NAN, f64::NAN)),
            linear: speed.0,
            angular: speed.1,
            time,
        };
        let planned = match self.blind {
            // It only looks on, and goes on from where the robot is then.
            Some(_) => {
                explorer.look_on(&state);
                false
            }
            None => {
                let update = explorer.update(&state);
                self.commands.send(update.linear, update.angular, time)?;
                update.planned
            }
        };
        if let (Some(pose), Some(odometry)) = (explorer.pose(), odometry) {
            self.localizer.place(pose, odometry);
        }
        self.send_transform()?;
        if planned {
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
        let time = self.localizer.latest().map_or(0.0, |o| o.time);
        for k in 0..3 {
            if let Err(e) = self.commands.send(0.0, 0.0, time) {
                pr_warn!(self.logger, "cannot tell the robot to stand still: {}", e);
            }
            if k == 0 {
                // Nobody is to wait for it in vain.
                let _ = self.actions.borrow_mut().stopped();
            }
            // What is sent right before the end may not go out.
            std::thread::sleep(Duration::from_millis(30));
        }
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
        self.heed_actions(time)?;
        if let Some(exploring) = self.exploring.take() {
            self.explore(exploring, time)?;
        } else {
            self.send_transform()?;
            self.send_pose(time)?;
        }
        if let Some(mut blind) = self.blind.take() {
            let ended = self.drive(&mut blind, true, time)?;
            // Until the robot was told often enough to stand still.
            let done = ended && (self.stops_left == 0 || self.exploring.is_some());
            self.blind = (!done).then_some(blind);
            return Ok(());
        }
        if self.exploring.is_some() {
            return Ok(());
        }
        if let Some(mut navigator) = self.navigator.take() {
            let result = self.drive(&mut navigator, false, time);
            self.navigator = Some(navigator);
            result?;
        }
        Ok(())
    }

    /// Likewise, by what drives at present: without a map that goes by the odometry. Whether the
    /// robot is done.
    fn drive(&mut self, navigator: &mut Drive, blind: bool, time: f64) -> Result<bool, DynError> {
        let speed = self
            .localizer
            .latest()
            .map_or((0.0, 0.0), |o| (o.linear, o.angular));
        // An unknown pose makes the navigator stop and wait.
        let unknown = Pose2D::new(f64::NAN, f64::NAN, f64::NAN);
        let pose = match blind {
            true => self.localizer.odometry_at(time),
            false => self.localizer.pose_at(time),
        };
        let update = navigator.update(&RobotState {
            pose: pose.unwrap_or(unknown),
            linear: speed.0,
            angular: speed.1,
            time,
        });
        pass(navigator)?;
        self.tell_what_holds_it(navigator.by_hand(), blind, time)?;
        let ended = matches!(
            update.status,
            NavigationStatus::Idle | NavigationStatus::Reached | NavigationStatus::Failed
        );
        self.stops_left = match ended {
            true => self.stops_left.saturating_sub(1),
            false => STOP_COMMANDS + 1,
        };
        if self.stops_left > 0 {
            self.commands.send(update.linear, update.angular, time)?;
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
            let why = why_failed(navigator);
            if !why.is_empty() {
                pr_warn!(self.logger, "{}", why);
                send_text(&self.explanations, &why)?;
            }
        }
        let mut actions = self.actions.borrow_mut();
        if actions.is_driving() {
            match update.status {
                NavigationStatus::Reached => actions.reached(time)?,
                NavigationStatus::Failed => {
                    let why = why_failed(navigator);
                    let (fault, first) = match navigator.movement() {
                        _ if actions.is_by_hand() => {
                            (Fault::TimedOut, "The time for driving by hand is over.\n")
                        }
                        Some((MotionStatus::TimedOut, _)) => {
                            (Fault::TimedOut, "It was not done in the time allowed.\n")
                        }
                        Some(_) => (Fault::Blocked, ""),
                        None if actions.is_on_path() => {
                            (Fault::Stuck, "The robot gets no farther on the path.\n")
                        }
                        None => (Fault::NoWay, ""),
                    };
                    actions.failed(fault, (first.to_string() + &why).trim_end(), time)?;
                }
                NavigationStatus::Idle => {
                    let why = "the goal is not on the new map";
                    actions.failed(Fault::OffMap, why, time)?;
                }
                status => {
                    let pose = navigator.pose().unwrap_or(unknown);
                    actions.tell(&Progress {
                        pose,
                        frame: if blind {
                            &self.frames.0
                        } else {
                            &self.map_frame
                        },
                        left: left_through(navigator, pose),
                        goals: navigator.goals().count(),
                        speed: self.config.controller.vx_max,
                        drives: speed.0,
                        done: navigator.movement().map_or(0.0, |m| m.1),
                        recovering: matches!(status, NavigationStatus::Recovering(_)),
                        time,
                    })?;
                }
            }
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
        Ok(ended)
    }
}

/// Nothing if there is nothing to say, as after a time limit.
fn why_failed(navigator: &Navigator) -> String {
    let why = navigator.explain();
    match why.problems.is_empty() {
        true => String::new(),
        false => why.to_string(),
    }
}

/// How far it is still to the last goal, straight from each to the next \[m\].
fn left_through(navigator: &Navigator, pose: Pose2D) -> f64 {
    let path = navigator.path_left();
    if !path.is_empty() {
        let steps = path.windows(2);
        return steps
            .map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y))
            .sum();
    }
    let goals: Vec<&Goal> = navigator.goals().collect();
    let between = |w: &[&Goal]| {
        let (a, b) = (w[0].position, w[1].position);
        (a.x - b.x).hypot(a.y - b.y)
    };
    left_of(navigator.path(), goals.first().copied(), pose)
        + goals.windows(2).map(between).sum::<f64>()
}

/// The same where `frame` has it, in which the odometry's origin is there.
fn seen_from(hindrance: Hindrance, frame: Pose2D) -> Hindrance {
    let to = |p: Point2D| {
        let p = compose(frame, Pose2D::new(p.x, p.y, 0.0));
        Point2D::new(p.x, p.y)
    };
    match hindrance {
        Hindrance::Something { at, distance } => Hindrance::Something {
            at: to(at),
            distance,
        },
        Hindrance::SomethingMoving { at, distance } => Hindrance::SomethingMoving {
            at: to(at),
            distance,
        },
        // Without a map there are no zones.
        other => other,
    }
}

/// On to the next goal, if there is one, without stopping at this.
fn pass(navigator: &mut Drive) -> Result<(), DynError> {
    let Some(pose) = navigator.pose() else {
        return Ok(());
    };
    // Straight it may be near behind a wall.
    let more = navigator.goals().nth(1).is_some() && !navigator.path().is_empty();
    if more && left_of(navigator.path(), None, pose) < PASS {
        let rest: Vec<Goal> = navigator.goals().skip(1).copied().collect();
        navigator.set_goals(rest)?;
    }
    Ok(())
}

/// Bases take one or the other, and are deaf to what they do not take.
enum Commands {
    Plain(Publisher<geometry_msgs::msg::Twist>),
    Stamped(Publisher<geometry_msgs::msg::TwistStamped>),
}

impl Commands {
    fn send(&self, linear: f64, angular: f64, time: f64) -> Result<(), DynError> {
        match self {
            Self::Plain(to) => {
                let mut msg = geometry_msgs::msg::Twist::new().ok_or("cannot allocate a Twist")?;
                (msg.linear.x, msg.angular.z) = (linear, angular);
                to.send(&msg)
            }
            Self::Stamped(to) => {
                let mut msg = geometry_msgs::msg::TwistStamped::new()
                    .ok_or("cannot allocate a TwistStamped")?;
                msg.header.stamp = stamp(time);
                (msg.twist.linear.x, msg.twist.angular.z) = (linear, angular);
                to.send(&msg)
            }
        }
    }
}

fn send_path(
    publisher: &Publisher<nav_msgs::msg::Path>,
    frame: &str,
    path: &[Point2D],
) -> Result<(), DynError> {
    let poses = path.iter().map(|p| Pose2D::new(p.x, p.y, 0.0));
    publisher.send(&path_message(frame, &poses.collect::<Vec<_>>())?)
}

fn main() -> Result<(), DynError> {
    stop::listen();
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
    let mut explore = text("NAVIGATOR_EXPLORE", "");
    // One file for all days: it is made on the first and used from then on.
    let mut own_map = None;
    match text("NAVIGATOR_MAP", "") {
        file if file.is_empty() => {}
        _ if !explore.is_empty() => {
            return Err("NAVIGATOR_MAP explores by itself if there is no such file yet, NAVIGATOR_EXPLORE is not needed".into());
        }
        file if Path::new(&file).exists() => own_map = Some((MapFile::read(&file)?, file)),
        file => explore = file,
    }
    // Whoever has made the map knows where the robot is on it.
    let localize = match own_map {
        Some(_) => "true",
        None => "false",
    };
    let alone = !explore.is_empty() || text("NAVIGATOR_LOCALIZE", localize) == "true";
    if alone {
        config.align_to_map = true;
    }
    let usual = if alone { "/initialpose" } else { "/amcl_pose" };
    let pose_topic = text("NAVIGATOR_POSE_TOPIC", usual);
    let names = ["X", "Y", "YAW", "FLIPPED"].map(|n| format!("NAVIGATOR_LASER_{n}"));
    let laser = match names.iter().any(|n| env::var(n).is_ok()) {
        // The transforms say it.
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
    if own_map.is_some() && !tiles.is_empty() {
        return Err("NAVIGATOR_MAP and NAVIGATOR_MAP_TILES are both a map".into());
    }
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
                    sensor: laser.map_or(Pose2D::origin(), |l| l.pose),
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
    // There may be several who send these.
    let fixed = || Profile {
        depth: 100,
        ..latched()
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
    let cmd_topic = text("NAVIGATOR_CMD_TOPIC", "/cmd_vel");
    let of_nav2 = nav2.as_ref();
    let pause = of_nav2.map_or(0.0, |p| p.waypoint_pause);
    let pause = number("NAVIGATOR_WAYPOINT_PAUSE", pause)?;
    let stick_topic = of_nav2.and_then(|p| p.teleop_topic.clone());
    let stick_topic = stick_topic.unwrap_or("/cmd_vel_teleop".into());
    let stick_topic = text("NAVIGATOR_TELEOP_TOPIC", &stick_topic);
    let stick_time = number("NAVIGATOR_TELEOP_TIMEOUT", 0.5)?;
    if stick_time.is_nan() || stick_time <= 0.0 {
        return Err("NAVIGATOR_TELEOP_TIMEOUT has to be above 0".into());
    }
    let stop_on_failure = of_nav2.is_some_and(|p| p.stop_on_failure);
    let unreachable = Unreachable::named(&text("NAVIGATOR_UNREACHABLE", ""))
        .ok_or("NAVIGATOR_UNREACHABLE has to be refuse, skip or try")?;
    let actions = Rc::new(RefCell::new(Actions::new(
        pause,
        stop_on_failure,
        unreachable,
    )));
    let name = text("NAVIGATOR_ACTION", "navigate_to_pose");
    // Next to a Nav2 that runs its own nodes answer.
    let like_nav2 = name.ends_with("navigate_to_pose");
    let without_amcl = (alone || pose_topic.is_empty()) && pose_topic != "/amcl_pose" && like_nav2;
    let state = Rc::new(RefCell::new(Node {
        config,
        zones,
        laser,
        fixed: Frames::default(),
        lost: (None, false),
        localizer: match pose_topic.is_empty() || alone {
            true => Localizer::with_odometry_on_map(),
            false => Localizer::default(),
        },
        navigator,
        blind: None,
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
        stick_time,
        held_back: (None, None),
        commands: match text("NAVIGATOR_CMD_STAMPED", "false") == "true" {
            true => Commands::Stamped(node.create_publisher(&cmd_topic, None)?),
            false => Commands::Plain(node.create_publisher(&cmd_topic, None)?),
        },
        paths: node.create_publisher("/planned_path", Some(latched()))?,
        statuses: node.create_publisher("/navigation_status", Some(latched()))?,
        explanations: node.create_publisher("/navigation_explanation", Some(latched()))?,
        maps: match is_exploring || own_map.is_some() {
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
        doubtful: None,
        actions: actions.clone(),
        poses: match without_amcl {
            true => Some((node.create_publisher("/amcl_pose", Some(latched()))?, None)),
            false => None,
        },
        logger,
    }));

    let has_map = own_map.is_some();
    if let Some((map, file)) = own_map {
        let mut node = state.borrow_mut();
        pr_info!(node.logger, "the map is {}", file);
        let frame = node.map_frame.clone();
        node.begin(&map.map(), frame);
        node.send_map(
            &map,
            time_of_day().map_or(0.0, |t| if use_sim_time { 0.0 } else { t }),
        )?;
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
    if laser.is_none() {
        subscribe!(tf::TFMessage, "/tf_static", Some(fixed()), |node, msg| msg
            .read_into(&mut node.fixed));
    }
    if tiles.is_empty() && !is_exploring && !has_map {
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
        |node, msg| if let Err(e) = node.on_goal(&msg) {
            pr_warn!(node.logger, "{}", e);
        }
    );
    if !name.is_empty() {
        let state = state.clone();
        // Some things need no map.
        let ready = move |needs_map: bool| {
            let node = state.borrow();
            let why = match stop::asked() {
                true => Err("the node is being stopped"),
                false if needs_map => node.can_drive(),
                false => Ok(()),
            };
            why.inspect_err(|why| pr_warn!(node.logger, "refusing a goal: {}", why))
                .is_ok()
        };
        if !action::serve_all(&node, &mut selector, &name, &actions, ready)? {
            let logger = Logger::new("navigator_node");
            pr_info!(
                logger,
                "nav2_msgs is not installed, so goals come on /goal_pose only"
            );
        }
    }
    if like_nav2 {
        // As the base takes it.
        match text("NAVIGATOR_CMD_STAMPED", "false") == "true" {
            true => subscribe!(
                geometry_msgs::msg::TwistStamped,
                &stick_topic,
                None,
                |node, msg| node.on_stick(&msg.twist)
            ),
            false => subscribe!(
                geometry_msgs::msg::Twist,
                &stick_topic,
                None,
                |node, msg| node.on_stick(&msg)
            ),
        }
        subscribe!(
            std_msgs::msg::Empty,
            "/preempt_teleop",
            None,
            |node, _msg| if let Err(e) = node.on_let_go() {
                pr_warn!(node.logger, "{}", e);
            }
        );
    }
    if let Some(before) = name.strip_suffix("navigate_to_pose") {
        let nodes = [
            "bt_navigator",
            "waypoint_follower",
            "planner_server",
            "controller_server",
            "smoother_server",
            "behavior_server",
        ];
        for who in nodes {
            let state = state.clone();
            // That one drives without a map too.
            let always = who == "behavior_server";
            let ready = move || always || state.borrow().can_drive().is_ok();
            lifecycle::serve(&node, &mut selector, &format!("{before}{who}"), ready)?;
        }
    }
    if without_amcl {
        let state = state.clone();
        // Not before there is a map that the pose is on.
        let ready = move || {
            let node = state.borrow();
            let pose = node.localizer.latest().map(|o| o.time);
            let pose = pose.and_then(|t| node.localizer.pose_at(t));
            node.can_drive().is_ok() && pose.is_some()
        };
        lifecycle::serve(&node, &mut selector, "amcl", ready)?;
    }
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

    // Ctrl-C is how it is meant to end, also in the middle of a step. safe_drive keeps the type of
    // this to itself.
    let end = |e: DynError| match e.to_string() == "Signaled" {
        true => Ok(()),
        false => Err(e),
    };
    let mut last = f64::NEG_INFINITY;
    let mut wait = Duration::from_secs_f64(period);
    loop {
        if stop::asked() {
            state.borrow_mut().close();
            // Whoever sent a goal just now has yet to ask how it ended.
            for _ in 0..20 {
                let _ = selector.wait_timeout(Duration::from_millis(5));
            }
            return Ok(());
        }
        // Sleep until a message comes or the next step is due.
        if let Err(e) = selector.wait_timeout(wait) {
            // Shutting down: do not leave the base driving.
            state.borrow_mut().close();
            return end(e);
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
                return end(e);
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
