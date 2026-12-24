//! `rust_robotics::navigation::Navigator` as a ROS 2 node: takes the place
//! of Nav2's servers between a localizer and the base. See
//! docs/ros2_integration.md for topics and settings.

mod localizer;

use std::{cell::RefCell, env, rc::Rc, sync::Arc, time::Duration, time::SystemTime};

use localizer::{compose, yaw_of, Localizer, Odometry};
use rust_robotics::control::diff_drive_mppi::DiffDriveMppiConfig;
use rust_robotics::core::{Point2D, Pose2D};
use rust_robotics::navigation::{
    tiles::TileFiles, Goal, NavigationStatus, Navigator, NavigatorConfig, OccupancyMap, RobotState,
    Scan,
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

fn configuration() -> Result<NavigatorConfig, DynError> {
    let d = NavigatorConfig::default();
    let c = d.controller.clone();
    Ok(NavigatorConfig {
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
    /// Laser on the robot.
    laser: Pose2D,
    localizer: Localizer,
    navigator: Option<Navigator>,
    map_frame: String,
    /// Latest time from /clock, if that is used.
    clock: Option<f64>,
    status: NavigationStatus,
    stops_left: usize,
    commands: Publisher<geometry_msgs::msg::Twist>,
    paths: Publisher<nav_msgs::msg::Path>,
    statuses: Publisher<std_msgs::msg::String>,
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
        match Navigator::new(self.config.clone(), &map) {
            Ok(mut new) => {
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
        let (Some(navigator), Some(robot)) = (&mut self.navigator, self.localizer.pose_at(time))
        else {
            return;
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
            let mut msg = std_msgs::msg::String::new().ok_or("cannot allocate a String")?;
            msg.data.assign(&format!("{:?}", update.status));
            self.statuses.send(&msg)?;
            let at = self.localizer.pose_at(time).unwrap_or(unknown);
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
    let config = configuration()?;
    let period = config.controller.model_dt;
    let use_sim_time = text("NAVIGATOR_USE_SIM_TIME", "false") == "true";
    let pose_topic = text("NAVIGATOR_POSE_TOPIC", "/amcl_pose");

    // A map cut into tiles, read from disk as the robot goes, instead of one
    // from a map server.
    let tiles = text("NAVIGATOR_MAP_TILES", "");
    let navigator = match tiles.is_empty() {
        true => None,
        false => {
            let files = Arc::new(TileFiles::open(&tiles)?);
            Some(Navigator::with_tiles(config.clone(), files)?)
        }
    };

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
    let state = Rc::new(RefCell::new(Node {
        config,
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
        map_frame: text("NAVIGATOR_MAP_FRAME", "map"),
        clock: None,
        status: NavigationStatus::Idle,
        stops_left: 0,
        commands: node.create_publisher(&text("NAVIGATOR_CMD_TOPIC", "/cmd_vel"), None)?,
        paths: node.create_publisher("/planned_path", Some(latched()))?,
        statuses: node.create_publisher("/navigation_status", Some(latched()))?,
        logger: Logger::new("navigator_node"),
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
        &text("NAVIGATOR_ODOM_TOPIC", "/odom"),
        Some(sensor()),
        |node, msg| node.on_odometry(&msg)
    );
    subscribe!(
        sensor_msgs::msg::LaserScan,
        &text("NAVIGATOR_SCAN_TOPIC", "/scan"),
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
