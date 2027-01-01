//! Drives through a place that there is no map of, and makes one.
//!
//! An [`Explorer`] is given odometry and laser scans, as a robot has them, and says
//! how to drive until everything that can be reached was seen. It does what otherwise
//! takes somebody with a joystick: it matches the scans
//! ([`LidarGraphSlam`]), picks the place from where it will see the most
//! for the way there, drives with a [`Navigator`], and comes back.
//!
//! Choosing where to go for the sake of the map is what is called active SLAM. The other
//! half of it is to go back to a known place when the pose has become doubtful, which
//! [`revisit_after`](ExplorerConfig::revisit_after) does. It is off unless asked for: in
//! simulated offices the robot comes past known places often enough as it is, and the
//! maps did not get better by it.
//!
//! With [`going_on`](Explorer::going_on) it begins with an earlier map: it finds out where
//! on that the robot is, adds what was not seen yet, and mends what has changed.
//!
//! ```no_run
//! use rust_robotics::navigation::explore::{Explorer, ExplorerConfig, ExplorerStatus};
//! # use rust_robotics::navigation::{RobotState, Scan};
//! # fn scan() -> Option<Scan> { None }
//! # fn odometry() -> RobotState { unimplemented!() }
//! # fn send(_: f64, _: f64) {}
//! # fn main() -> rust_robotics::core::RoboticsResult<()> {
//! let mut explorer = Explorer::new(ExplorerConfig::default())?;
//! while explorer.status() != ExplorerStatus::Finished {
//!     if let Some(scan) = scan() {
//!         explorer.observe_scan(&scan);
//!     }
//!     let update = explorer.update(&odometry());
//!     send(update.linear, update.angular);
//! }
//! explorer.map().write("map.yaml")?;
//! println!("{}", explorer.report());
//! # Ok(())
//! # }
//! ```

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::fmt;

use nalgebra::Vector2;
use rust_robotics_slam::lidar_graph_slam::{LidarGraphSlam, LidarGraphSlamConfig};
use rust_robotics_slam::lidar_occupancy::{CellState, OccupancyConfig, OccupancyGrid};
use rust_robotics_slam::scan_to_map::{compose_pose, relative_pose};

use super::*;
use earlier::{Drawn, Earlier};

mod earlier;

/// Where to go is decided on cells of about this size \[m\].
const COARSE: f64 = 0.1;
/// Room beyond the robot's radius on the way to a place that is chosen \[m\].
const ROOM: f64 = 0.08;
/// A border to what is unknown is looked at from within this distance \[m\], and is
/// not worth it if it is shorter than this \[m\].
const BORDER: (f64, f64) = (1.0, 0.3);
/// Rays to tell what will be seen from somewhere, how finely they are gone along
/// \[m\], and how far into the unknown they are taken to go \[m\].
const RAYS: (usize, f64, f64) = (90, 0.1, 4.0);
/// Places this close together are taken for the same \[m\].
const SAME: f64 = 0.5;
/// Whether what it goes for is still worth it is looked at this often \[s\].
const LOOK: f64 = 1.0;
/// Room around what was seen when the map is made larger \[m\].
const GROW: f64 = 8.0;
/// Scans that are put into a new map in each update.
const AT_ONCE: usize = 8;
/// Less motion than this between scans is not worth matching them \[m\], \[rad\].
const STILL_HERE: (f64, f64) = (0.02, 0.01);
/// A known place counts for a revisit if the way there is this share of the way
/// since the robot was there, or less.
const SHORTCUT: f64 = 0.4;
/// Points in space that was seen free belong to something that moves, below this
/// evidence, unless they are more than this share of the scan.
const MOVES: (f32, f64) = (-1.5, 0.3);
/// Scans go into the map this far apart \[m\], \[rad\].
const APART: (f64, f64) = (0.4, 0.4);
/// The map is made anew if a scan in it is off by more than this \[m\], \[rad\].
const OFF: (f64, f64) = (0.05, 0.01);
/// Going on with an earlier map, what was drawn into it becomes the earlier map after so
/// many nodes of the graph, so that neither memory nor work grow with the way.
const LONG: usize = 600;
/// Time to get somewhere: at least so much \[s\], and so much for each metre
/// \[s/m\].
const PATIENCE: (f64, f64) = (40.0, 8.0);

/// Parameters of an [`Explorer`].
#[derive(Debug, Clone)]
pub struct ExplorerConfig {
    /// How it drives. Scans are not aligned to the map by the navigator, whatever it
    /// says there: matching them is done here.
    pub navigator: NavigatorConfig,
    /// How scans are matched.
    pub slam: LidarGraphSlamConfig,
    /// Where the sensor is on the robot.
    pub sensor: Pose2D,
    /// Side of the cells of the map \[m\].
    pub resolution: f64,
    /// How far the sensor sees \[m\]. What it reports from further off is left out. It
    /// is less if the scans say so, by beams that end closer without hitting anything.
    pub range: f64,
    /// It looks at nothing outside of this rectangle, as beyond a door that is left
    /// open: lower and upper corner, in coordinates of the odometry at the start.
    pub area: Option<[Point2D; 2]>,
    /// Less than this that it would see is not worth a way \[m²\].
    pub least_gain: f64,
    /// A place counts half as much if it is this much further away \[m\].
    pub halving: f64,
    /// Having come this far without recognizing where it is, it goes back to a place
    /// that it knows, if one is close \[m\]. Infinite for never, which is the default;
    /// 40 is something to try where maps come out bent.
    pub revisit_after: f64,
    /// Go back to where it started when all was seen.
    pub come_back: bool,
}

impl Default for ExplorerConfig {
    fn default() -> Self {
        Self {
            navigator: NavigatorConfig::default(),
            slam: LidarGraphSlamConfig {
                deferred_optimization: true,
                ..Default::default()
            },
            sensor: Pose2D::origin(),
            resolution: 0.05,
            range: 8.0,
            area: None,
            least_gain: 0.5,
            halving: 5.0,
            revisit_after: f64::INFINITY,
            come_back: true,
        }
    }
}

/// What an [`Explorer`] is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExplorerStatus {
    /// No scan has come yet, or none lately.
    WaitingForSensors,
    /// On the way to see something new.
    Exploring,
    /// On the way to a place that it knows, to find out where exactly it is.
    Revisiting,
    /// All was seen; on the way to where it started.
    Returning,
    /// The map is ready.
    Finished,
}

/// Why something was left out.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LeftOut {
    /// The robot does not fit through to where it could look at it.
    NoWay,
    /// It drove there and did not arrive; this is what the navigator said.
    GaveUp(String),
}

/// A place where the map ends that was not looked at.
#[derive(Debug, Clone, PartialEq)]
pub struct Opening {
    pub at: Point2D,
    pub why: LeftOut,
}

/// What came of it.
#[derive(Debug, Clone, PartialEq)]
pub struct ExplorerReport {
    /// Ground that was seen to be free \[m²\].
    pub seen: f64,
    /// Way of the robot \[m\].
    pub travelled: f64,
    /// Times that it recognized a place, and that it went to one for that.
    pub recognized: usize,
    pub revisits: usize,
    /// Where the map ends though there may be more.
    pub left_out: Vec<Opening>,
    /// Whether it is where it started. Only if it was to come back.
    pub back: Option<bool>,
}

impl fmt::Display for ExplorerReport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{:.0} m² seen in {:.0} m. A place was recognized {} times, {} of them after going there for it.",
            self.seen, self.travelled, self.recognized, self.revisits.min(self.recognized)
        )?;
        for opening in &self.left_out {
            let Point2D { x, y } = opening.at;
            write!(f, "\nNot seen: what is beyond ({x:.2}, {y:.2}). ")?;
            match &opening.why {
                LeftOut::NoWay => {
                    write!(f, "The robot does not fit through to where it could look.")?
                }
                LeftOut::GaveUp(why) => write!(f, "It gave up on the way: {why}")?,
            }
        }
        if self.back == Some(false) {
            write!(f, "\nIt did not get back to where it started.")?;
        }
        Ok(())
    }
}

/// The reason is only worked out when somebody asks, since that takes a while.
#[derive(Debug)]
enum Failure {
    Of(Box<Navigator>),
    Because(String),
}

/// Pose by odometry, beams, and the pose that was matched.
type Matched = (Pose2D, Vec<(f64, f64)>, Pose2D);

/// A scan that is in the map: which node of the graph it hangs on, and where.
#[derive(Debug, Clone)]
struct Shot {
    node: usize,
    offset: Pose2D,
    beams: Vec<(f64, f64)>,
}

/// A map in the making.
#[derive(Debug)]
struct Making {
    grid: OccupancyGrid,
    nodes: Vec<Pose2D>,
    /// Pose of the matcher at the last of the nodes.
    front: Pose2D,
    done: usize,
}

#[derive(Debug)]
struct Leg {
    navigator: Navigator,
    target: Point2D,
    /// When it is enough \[s\].
    until: f64,
}

/// Explores and maps. See the [module](self).
#[derive(Debug)]
pub struct Explorer {
    config: ExplorerConfig,
    slam: Option<LidarGraphSlam>,
    status: ExplorerStatus,
    shots: Vec<Shot>,
    grid: OccupancyGrid,
    /// Where the nodes are in it.
    placed: Vec<Pose2D>,
    making: Option<Making>,
    /// The graph or the size of the map has changed.
    stale: bool,
    /// Where the matcher's frame is on the map in use: the same place in both.
    anchor: (Pose2D, Pose2D),
    /// The last scan that was matched: pose by odometry, beams and the matched
    /// pose.
    matched: Option<Matched>,
    scan: Option<Scan>,
    state: Option<RobotState>,
    start: Point2D,
    leg: Option<Leg>,
    looked: f64,
    /// Places where it was to look, and those that it did not get to.
    been: Vec<Point2D>,
    given_up: Vec<(Point2D, Failure)>,
    travelled: f64,
    /// Way at which the last revisit was over.
    revisited: f64,
    revisits: usize,
    back: Option<bool>,
    earlier: Option<Earlier>,
    /// The robot's place on it is known, and the map in use is laid on it.
    joined: bool,
    /// By how much the graph was moved to lie on it, until the map is made anew.
    moved: Option<Pose2D>,
    /// Places recognized in graphs that are over.
    recognized: usize,
}

impl Explorer {
    /// Fails if a parameter is out of range.
    pub fn new(mut config: ExplorerConfig) -> RoboticsResult<Self> {
        for (name, value) in [
            ("resolution", config.resolution),
            ("range", config.range),
            ("least_gain", config.least_gain),
            ("halving", config.halving),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(invalid(&format!("{name} must be positive and finite")));
            }
        }
        if config.revisit_after.is_nan() || config.revisit_after <= 0.0 {
            return Err(invalid("revisit_after must be positive"));
        }
        if ![config.sensor.x, config.sensor.y, config.sensor.yaw]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err(invalid("the pose of the sensor must be finite"));
        }
        config.navigator.align_to_map = false;
        config.slam.deferred_optimization = true;
        // Told now instead of on the way.
        let blank = OccupancyMap {
            width: 20,
            height: 20,
            resolution: config.resolution,
            origin: Point2D::new(0.0, 0.0),
            cells: &[0; 400],
        };
        Navigator::new(config.navigator.clone(), &blank)?;
        Ok(Self {
            grid: blank_grid(&config, None, Vector2::zeros(), Vector2::zeros()),
            config,
            slam: None,
            status: ExplorerStatus::WaitingForSensors,
            shots: Vec::new(),
            placed: Vec::new(),
            making: None,
            stale: false,
            anchor: (Pose2D::origin(), Pose2D::origin()),
            matched: None,
            scan: None,
            state: None,
            start: Point2D::new(0.0, 0.0),
            leg: None,
            looked: f64::NEG_INFINITY,
            been: Vec::new(),
            given_up: Vec::new(),
            travelled: 0.0,
            revisited: 0.0,
            revisits: 0,
            back: None,
            earlier: None,
            joined: false,
            moved: None,
            recognized: 0,
        })
    }

    /// Goes on with an earlier map of the place, whoever made it. The new one has the
    /// same coordinates and size of cells, so that places on it stay what they were.
    ///
    /// The robot may be anywhere on it, or [`place`](Self::place) says where. As long as
    /// that is not known ([`is_on_map`](Self::is_on_map)), [`map`](Self::map) is the
    /// earlier one and [`pose`](Self::pose) is `None`. From then on what was seen, also
    /// before, is drawn over the earlier map: what was not seen yet is added, what is no
    /// longer there is taken away once beams go through it, and what is new is drawn once
    /// some scans have hit it. Somebody who walks by leaves nothing.
    /// [`update`](Self::update) drives only to what is on neither map;
    /// [`look_on`](Self::look_on) mends the map wherever the robot is driven.
    ///
    /// `area` in the configuration is in coordinates of the earlier map.
    ///
    /// Fails if a parameter is out of range or the map is empty.
    pub fn going_on(mut config: ExplorerConfig, map: &OccupancyMap<'_>) -> RoboticsResult<Self> {
        config.resolution = map.resolution;
        let earlier = Earlier::new(map)?;
        Ok(Self {
            earlier: Some(earlier),
            ..Self::new(config)?
        })
    }

    /// Whether [`map`](Self::map) and [`pose`](Self::pose) are what this has found out:
    /// always, unless it [goes on](Self::going_on) with a map on which the robot has not
    /// been found yet.
    pub fn is_on_map(&self) -> bool {
        self.earlier.is_none() || self.joined
    }

    /// Somebody knows where the robot is on the earlier map, to half a metre or so, where
    /// its odometry says `odometry`. Nothing happens without an earlier map, before the first
    /// scan, once it has found that out itself, or if something is not finite.
    pub fn place(&mut self, pose: Pose2D, odometry: Pose2D) {
        let sound = |p: Pose2D| [p.x, p.y, p.yaw].iter().all(|v| v.is_finite());
        let (Some(earlier), Some((before, _, front))) = (&mut self.earlier, &self.matched) else {
            return;
        };
        if self.joined || !(sound(pose) && sound(odometry)) {
            return;
        }
        let front = *front;
        let there = compose_pose(front, relative_pose(*before, odometry));
        earlier.place(pose, there);
        if let Some(scan) = self.scan.clone() {
            let body = compose_pose(
                scan.sensor,
                relative_pose(self.config.sensor, Pose2D::origin()),
            );
            let at = compose_pose(front, relative_pose(*before, body));
            self.lay_on_earlier(&scan, at, 0.0, false);
        }
    }

    /// Where a scan is on the earlier map that was taken at `front`.
    fn lay_on_earlier(&mut self, scan: &Scan, front: Pose2D, way: f64, is_node: bool) {
        let (Some(earlier), Some(slam)) = (&mut self.earlier, &mut self.slam) else {
            return;
        };
        let scan = Scan {
            sensor: compose_pose(front, self.config.sensor),
            ..scan.clone()
        };
        if let Some(by) = earlier.observe(&scan, front, way, slam, is_node) {
            let before = self.moved.unwrap_or(Pose2D::origin());
            self.moved = Some(compose_pose(by, before));
            self.making = None;
            self.stale = true;
        }
    }

    /// What was drawn becomes the earlier map, and the graph begins anew.
    fn begin_anew(&mut self) {
        let Some((body, beams, front)) = self.matched.take() else {
            return;
        };
        let pose = compose_pose(self.anchor.0, relative_pose(self.anchor.1, front));
        let map = self.map();
        let (Ok(mut earlier), Some(old)) = (Earlier::new(&map.map()), &self.slam) else {
            self.matched = Some((body, beams, front));
            return;
        };
        self.recognized += old.loop_closures().len();
        earlier.go_on_at(pose);
        self.earlier = Some(earlier);
        self.shots.clear();
        self.anchor = (pose, pose);
        self.placed = vec![pose];
        let here = Vector2::new(pose.x, pose.y);
        self.grid = blank_grid(&self.config, self.earlier.as_ref(), here, here);
        let mut slam = LidarGraphSlam::new(self.config.slam, pose);
        slam.update(Pose2D::origin(), &points(&beams));
        self.slam = Some(slam);
        self.matched = Some((body, beams, pose));
        self.keep_shot();
    }

    /// The map in use.
    fn drawn(&self) -> Drawn<'_> {
        Drawn::new(&self.grid, self.earlier.as_ref().filter(|_| self.joined))
    }

    /// Where the sensor is on the robot, if that is known only after the start. Fails
    /// after the first scan, or if the pose is not finite.
    pub fn set_sensor(&mut self, sensor: Pose2D) -> RoboticsResult<()> {
        if ![sensor.x, sensor.y, sensor.yaw]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err(invalid("the pose of the sensor must be finite"));
        }
        if self.scan.is_some() {
            return Err(invalid("the sensor has been in use already"));
        }
        self.config.sensor = sensor;
        Ok(())
    }

    /// Take in a scan. Its `sensor` is where the sensor was by the odometry. Once it
    /// has finished, scans are left out and the map stays as it is.
    pub fn observe_scan(&mut self, scan: &Scan) {
        let s = scan.sensor;
        if self.status == ExplorerStatus::Finished {
            return;
        }
        if ![s.x, s.y, s.yaw, scan.time].iter().all(|v| v.is_finite()) {
            return;
        }
        // Nothing is known of what is beyond the end of a beam that hit nothing.
        let ends = scan.misses.iter().map(|p| p.x.hypot(p.y));
        let aside = self.config.sensor.x.hypot(self.config.sensor.y);
        let reach = ends.fold(f64::INFINITY, f64::min) - aside;
        if reach > 0.0 {
            self.config.range = self.config.range.min(reach);
        }
        let body = compose_pose(s, relative_pose(self.config.sensor, Pose2D::origin()));
        self.scan = Some(scan.clone());
        if let Some(leg) = &mut self.leg {
            let sensor = compose_pose(
                on_map(&self.anchor, &self.matched, body),
                self.config.sensor,
            );
            leg.navigator.observe_scan(&Scan {
                sensor,
                ..scan.clone()
            });
        }
        let delta = match &self.matched {
            Some((before, ..)) => relative_pose(*before, body),
            None => Pose2D::origin(),
        };
        let still = delta.x.hypot(delta.y) < STILL_HERE.0 && delta.yaw.abs() < STILL_HERE.1;
        if self.matched.is_some() && still {
            return;
        }
        let mut beams = beams(scan, &self.config);
        self.leave_out_what_moves(&mut beams, body);
        let points = points(&beams);
        let first = self.slam.is_none();
        let config = self.config.slam;
        let slam = self
            .slam
            .get_or_insert_with(|| LidarGraphSlam::new(config, body));
        let is_node = slam.update(delta, &points).new_node.is_some();
        let front = slam.front_end_pose();
        if first {
            self.anchor = (body, body);
            self.start = Point2D::new(body.x, body.y);
            let here = Vector2::new(body.x, body.y);
            self.grid = blank_grid(&self.config, None, here, here);
        }
        self.matched = Some((body, beams, front));
        if is_node {
            self.placed.push(compose_pose(
                self.anchor.0,
                relative_pose(self.anchor.1, front),
            ));
        }
        let far = self.shots.last().map(|shot| {
            let slam = self.slam.as_ref().map(|s| s.node_front_end_poses());
            let node = slam.and_then(|all| all.get(shot.node).copied());
            let last = compose_pose(node.unwrap_or(front), shot.offset);
            let d = relative_pose(last, front);
            d.x.hypot(d.y) >= APART.0 || d.yaw.abs() >= APART.1
        });
        if is_node || far != Some(false) {
            self.keep_shot();
        }
        self.lay_on_earlier(scan, front, delta.x.hypot(delta.y), is_node);
    }

    /// In place of [`update`](Self::update) while someone else drives, by hand or in a
    /// record: only the map is made. To be called as often as that. Once `update` is called
    /// again it goes on from where the robot is by then. `false` if there is no scan yet, or
    /// the state is not finite.
    pub fn look_on(&mut self, state: &RobotState) -> bool {
        // It may be elsewhere by the time that this one drives again.
        self.leg = None;
        let sound = self.take_in(state) && self.matched.is_some();
        if sound {
            self.work_on_map();
        }
        sound
    }

    /// Whether the state can be used.
    fn take_in(&mut self, state: &RobotState) -> bool {
        let p = state.pose;
        let sound = [p.x, p.y, p.yaw, state.time].iter().all(|v| v.is_finite());
        if let (Some(before), true) = (&self.state, sound) {
            self.travelled += (p.x - before.pose.x).hypot(p.y - before.pose.y);
        }
        if sound {
            self.state = Some(*state);
        }
        sound
    }

    /// The command for the next control period. `state` is by the odometry.
    pub fn update(&mut self, state: &RobotState) -> NavigationUpdate {
        let p = state.pose;
        let sound = self.take_in(state);
        let stop = |status| NavigationUpdate {
            linear: 0.0,
            angular: 0.0,
            status,
            planned: false,
        };
        if self.status == ExplorerStatus::Finished {
            return stop(NavigationStatus::Reached);
        }
        if self.matched.is_none() || !sound {
            return stop(NavigationStatus::WaitingForSensors);
        }
        self.work_on_map();
        let pose = on_map(&self.anchor, &self.matched, p);
        if self.leg.is_some() && state.time - self.looked >= LOOK {
            self.looked = state.time;
            self.look_again(pose, state.time);
        }
        if self.leg.is_none() && !self.decide(pose, state.time) {
            return stop(NavigationStatus::Driving);
        }
        let Some(leg) = &mut self.leg else {
            return stop(NavigationStatus::Reached);
        };
        let update = leg.navigator.update(&RobotState { pose, ..*state });
        match update.status {
            NavigationStatus::Reached => self.arrived(true),
            NavigationStatus::Failed => self.arrived(false),
            _ => {}
        }
        update
    }

    /// What it is doing.
    pub fn status(&self) -> ExplorerStatus {
        self.status
    }

    /// Time between calls of [`update`](Self::update) \[s\].
    pub fn period(&self) -> f64 {
        self.config.navigator.controller.model_dt
    }

    /// Where the robot is on the map, once there is a scan and, if there is an earlier
    /// map, its place on that is known.
    pub fn pose(&self) -> Option<Pose2D> {
        self.here().filter(|_| self.is_on_map())
    }

    /// Where it is on the map in use.
    fn here(&self) -> Option<Pose2D> {
        self.matched.as_ref()?;
        let state = self.state?;
        Some(on_map(&self.anchor, &self.matched, state.pose))
    }

    /// Where it is going, on the map.
    pub fn target(&self) -> Option<Point2D> {
        self.leg.as_ref().map(|leg| leg.target)
    }

    /// The way there.
    pub fn path(&self) -> &[Point2D] {
        self.leg.as_ref().map_or(&[], |leg| leg.navigator.path())
    }

    /// The map so far, as large as what is known.
    pub fn map(&self) -> MapFile {
        match self.earlier.as_ref().filter(|_| !self.joined) {
            Some(earlier) => {
                let [low, high] = earlier.corners();
                let grid = blank_grid(&self.config, Some(earlier), low, high);
                map_of(&Drawn::new(&grid, Some(earlier)))
            }
            None => map_of(&self.drawn()),
        }
    }

    /// The poses from which the scans in the map were taken, corrected. When going on
    /// with an earlier map, those of the last few hundred metres.
    pub fn trail(&self) -> Vec<Pose2D> {
        self.slam.as_ref().map_or(Vec::new(), |s| s.node_poses())
    }

    /// How far it has come since it last recognized a place, as the way through
    /// everything that is linked goes, from the start \[m\].
    pub fn drift(&self) -> f64 {
        self.links_from_here().first().copied().unwrap_or(0.0)
    }

    /// What came of it so far.
    pub fn report(&self) -> ExplorerReport {
        let drawn = self.drawn();
        let (width, height) = self.grid.size();
        let free = |k: &usize| drawn.state(k % width, k / width) == CellState::Free;
        let cells = (0..width * height).filter(free).count();
        let mut left_out: Vec<Opening> = Vec::new();
        for (at, why) in &self.given_up {
            left_out.push(Opening {
                at: *at,
                why: LeftOut::GaveUp(match why {
                    Failure::Of(navigator) => navigator.explain().to_string(),
                    Failure::Because(why) => why.clone(),
                }),
            });
        }
        if let Some(pose) = self.here() {
            let here = Point2D::new(pose.x, pose.y);
            let known = Known::new(&self.drawn(), &self.config, here);
            for border in known.borders() {
                let at = known.middle(border[border.len() / 2]);
                let range = self.config.range;
                let near = |o: &Opening| (o.at.x - at.x).hypot(o.at.y - at.y) < 2.0 * SAME;
                // Not if it is still going to look there.
                let views = known.views(&border);
                // Nor for the corner behind a cupboard.
                let least = self.config.least_gain * if views.is_empty() { 1.0 } else { 4.0 };
                let shut = !views.into_iter().any(|v| self.gain(&known, v).is_some());
                if shut
                    && self.is_inside(at)
                    && !left_out.iter().any(near)
                    && known.gain(at, range) >= least
                {
                    left_out.push(Opening {
                        at,
                        why: LeftOut::NoWay,
                    });
                }
            }
        }
        ExplorerReport {
            seen: cells as f64 * self.grid.resolution().powi(2),
            travelled: self.travelled,
            recognized: self.recognized + self.slam.as_ref().map_or(0, |s| s.loop_closures().len()),
            revisits: self.revisits,
            left_out,
            back: self.back,
        }
    }

    fn is_inside(&self, p: Point2D) -> bool {
        self.config.area.map_or(true, |[a, b]| {
            p.x >= a.x && p.y >= a.y && p.x <= b.x && p.y <= b.y
        })
    }

    /// Points where the map shows free space are of something that has come there,
    /// unless the pose is wrong.
    fn leave_out_what_moves(&self, beams: &mut [(f64, f64)], body: Pose2D) {
        if self.matched.is_none() {
            return;
        }
        let pose = on_map(&self.anchor, &self.matched, body);
        let (width, height) = self.grid.size();
        let moves = |(k, (angle, r)): (usize, &(f64, f64))| {
            if !r.is_finite() {
                return None;
            }
            let (sin, cos) = (pose.yaw + angle).sin_cos();
            let at = Vector2::new(pose.x + r * cos, pose.y + r * sin);
            let (x, y) = self.grid.cell_of(at)?;
            if self.grid.log_odds(x, y) > MOVES.0 {
                return Some((k, false));
            }
            let near = |c: usize, end: usize| c.saturating_sub(3)..(c + 4).min(end);
            let wall =
                near(y, height).any(|y| near(x, width).any(|x| self.grid.log_odds(x, y) > 0.0));
            Some((k, !wall))
        };
        let all: Vec<(usize, bool)> = beams.iter().enumerate().filter_map(moves).collect();
        let gone = all.iter().filter(|p| p.1).count();
        if (gone as f64) < MOVES.1 * all.len() as f64 {
            for (k, _) in all.iter().filter(|p| p.1) {
                beams[*k].1 = f64::NAN;
            }
        }
    }

    /// Put the last scan into the map, for good.
    fn keep_shot(&mut self) {
        let (Some(slam), Some((_, beams, front))) = (&self.slam, &self.matched) else {
            return;
        };
        let fronts = slam.node_front_end_poses();
        let Some(last) = fronts.last() else { return };
        let pose = compose_pose(self.anchor.0, relative_pose(self.anchor.1, *front));
        self.shots.push(Shot {
            node: fronts.len() - 1,
            offset: relative_pose(*last, *front),
            beams: beams.clone(),
        });
        self.grid.insert_beams(pose, beams, self.config.range);
        // Before it reaches the edge.
        let (width, height) = self.grid.size();
        let size = Vector2::new(width as f64, height as f64) * self.grid.resolution();
        let (low, high) = (self.grid.origin(), self.grid.origin() + size);
        let room = self.config.range + 2.0;
        if pose.x - low.x < room
            || pose.y - low.y < room
            || high.x - pose.x < room
            || high.y - pose.y < room
        {
            self.stale = true;
        }
    }

    /// A little of the work on the graph and on a new map; the robot goes on in the
    /// old one until that is ready.
    fn work_on_map(&mut self) {
        let Some(slam) = &mut self.slam else { return };
        let optimizing = slam.optimization_pending();
        slam.background_step(3);
        if optimizing && !slam.optimization_pending() {
            let moved = slam
                .node_poses()
                .into_iter()
                .zip(&self.placed)
                .any(|(p, q)| {
                    let d = relative_pose(*q, p);
                    d.x.hypot(d.y) > OFF.0 || d.yaw.abs() > OFF.1
                });
            self.stale |= moved;
        }
        if self.making.is_none() && self.stale && !slam.optimization_pending() {
            self.stale = false;
            let nodes = slam.node_poses();
            let mut low = Vector2::new(f64::INFINITY, f64::INFINITY);
            let mut high = -low;
            for p in &nodes {
                low = low.inf(&Vector2::new(p.x, p.y));
                high = high.sup(&Vector2::new(p.x, p.y));
            }
            let fronts = slam.node_front_end_poses();
            let joins = self.joined || self.moved.is_some();
            let earlier = self.earlier.as_ref().filter(|_| joins);
            self.making = fronts.last().map(|front| Making {
                grid: blank_grid(&self.config, earlier, low, high),
                nodes,
                front: *front,
                done: 0,
            });
        }
        let Some(making) = &mut self.making else {
            let long = self.joined && self.moved.is_none() && slam.node_poses().len() >= LONG;
            let settled = !slam.background_pending();
            if long && settled && self.earlier.as_ref().is_some_and(Earlier::fits) {
                self.begin_anew();
            }
            return;
        };
        let fronts = slam.node_front_end_poses();
        // Nodes that came after it was begun hang on the last one before.
        let last = making.nodes.len() - 1;
        let anchor = (making.nodes[last], making.front);
        let place = |front: &Pose2D| compose_pose(anchor.0, relative_pose(anchor.1, *front));
        for shot in self.shots.iter().skip(making.done).take(AT_ONCE) {
            let node = match making.nodes.get(shot.node) {
                Some(node) => *node,
                None => place(&fronts[shot.node]),
            };
            let pose = compose_pose(node, shot.offset);
            making
                .grid
                .insert_beams(pose, &shot.beams, self.config.range);
            making.done += 1;
        }
        if making.done < self.shots.len() {
            return;
        }
        self.placed = making.nodes.clone();
        self.placed.extend(fronts[last + 1..].iter().map(place));
        if let Some(making) = self.making.take() {
            self.grid = making.grid;
        }
        if let Some(by) = self.moved.take() {
            self.joined = true;
            let to = |p: Point2D| {
                let p = compose_pose(by, Pose2D::new(p.x, p.y, 0.0));
                Point2D::new(p.x, p.y)
            };
            self.start = to(self.start);
            for p in &mut self.been {
                *p = to(*p);
            }
            for (p, _) in &mut self.given_up {
                *p = to(*p);
            }
        }
        let before = std::mem::replace(&mut self.anchor, anchor);
        // Where it goes moves along with where the robot is.
        let Some((_, _, front)) = &self.matched else {
            return;
        };
        let [old, new] = [before, anchor].map(|a| compose_pose(a.0, relative_pose(a.1, *front)));
        if let Some(leg) = &self.leg {
            let q = relative_pose(old, Pose2D::new(leg.target.x, leg.target.y, 0.0));
            let q = compose_pose(new, q);
            let until = leg.until;
            match self.set_out(Point2D::new(q.x, q.y)) {
                Ok(()) => {
                    if let Some(leg) = &mut self.leg {
                        leg.until = until;
                    }
                }
                Err(_) => self.leg = None,
            }
        }
    }

    /// A navigator to `target`, on the map as it is now.
    fn set_out(&mut self, target: Point2D) -> RoboticsResult<()> {
        let map = map_of(&self.drawn());
        let mut navigator = Navigator::new(self.config.navigator.clone(), &map.map())?;
        navigator.set_goal(Goal {
            position: target,
            yaw: None,
        })?;
        if let Some(before) = self.leg.take() {
            navigator.carry_on(before.navigator);
            // It may be from another map.
            navigator.trail.clear();
        }
        if let Some(scan) = &self.scan {
            let body = compose_pose(
                scan.sensor,
                relative_pose(self.config.sensor, Pose2D::origin()),
            );
            let here = on_map(&self.anchor, &self.matched, body);
            navigator.observe_scan(&Scan {
                sensor: compose_pose(here, self.config.sensor),
                ..scan.clone()
            });
        }
        let time = self.state.map_or(0.0, |s| s.time);
        self.leg = Some(Leg {
            navigator,
            target,
            until: time + PATIENCE.0,
        });
        Ok(())
    }

    /// Whether where it goes is still worth it, and can be reached as far as is
    /// known by now.
    fn look_again(&mut self, pose: Pose2D, time: f64) {
        let Some(leg) = &self.leg else { return };
        if time > leg.until {
            self.arrived(false);
            return;
        }
        let target = leg.target;
        let here = Point2D::new(pose.x, pose.y);
        let known = Known::new(&self.drawn(), &self.config, here);
        let way = known.cell(target).map_or(f64::INFINITY, |c| known.way[c]);
        match self.status {
            ExplorerStatus::Exploring => {
                // What was to be seen there has been seen on the way, or it turned out
                // that there is no way.
                let gain = known.gain(target, self.config.range);
                if gain < self.config.least_gain || !way.is_finite() {
                    self.been.push(target);
                    self.next_leg();
                }
            }
            ExplorerStatus::Revisiting if !way.is_finite() => {
                self.revisited = self.travelled;
                self.next_leg();
            }
            _ => {}
        }
    }

    /// Choose anew, but go on with what the navigator has learned.
    fn next_leg(&mut self) {
        let Some(pose) = self.here() else { return };
        let time = self.state.map_or(0.0, |s| s.time);
        self.decide(pose, time);
    }

    /// Where to next. False if the map has to be made first.
    fn decide(&mut self, pose: Pose2D, time: f64) -> bool {
        self.looked = time;
        let here = Point2D::new(pose.x, pose.y);
        let known = Known::new(&self.drawn(), &self.config, here);
        if self.travelled - self.revisited >= self.config.revisit_after {
            if let Some(target) = self.known_place(&known) {
                if self.set_out(target).is_ok() {
                    if let Some(leg) = &mut self.leg {
                        leg.until += PATIENCE.1 * self.config.revisit_after;
                    }
                    self.status = ExplorerStatus::Revisiting;
                    self.back = None;
                    return true;
                }
            }
        }
        while let Some(target) = self.best_view(&known) {
            if self.set_out(target).is_ok() {
                let way = known.cell(target).map_or(0.0, |c| known.way[c]);
                if let Some(leg) = &mut self.leg {
                    leg.until += PATIENCE.1 * way;
                }
                self.status = ExplorerStatus::Exploring;
                // Perhaps it was back already when the map showed something more.
                self.back = None;
                return true;
            }
            self.given_up.push((
                target,
                Failure::Because("there is no such place on the map".into()),
            ));
        }
        let pending = self.slam.as_ref().is_some_and(|s| s.background_pending());
        if pending || self.making.is_some() || self.stale {
            // It may look different then.
            self.leg = None;
            return false;
        }
        let away = (here.x - self.start.x).hypot(here.y - self.start.y);
        let tolerance = self.config.navigator.goal_tolerance;
        if self.config.come_back && self.back.is_none() {
            if away > tolerance && self.set_out(self.start).is_ok() {
                let way = known.cell(self.start).map_or(0.0, |c| known.way[c]);
                if let Some(leg) = &mut self.leg {
                    leg.until += PATIENCE.1 * if way.is_finite() { way } else { away };
                }
                self.status = ExplorerStatus::Returning;
                return true;
            }
            self.back = Some(away <= tolerance);
        }
        self.leg = None;
        self.status = ExplorerStatus::Finished;
        true
    }

    /// What there is to see from this cell, if it was not there yet and it is enough.
    fn gain(&self, known: &Known, cell: usize) -> Option<f64> {
        let p = known.middle(cell);
        let near = |q: &Point2D| (p.x - q.x).hypot(p.y - q.y) < SAME;
        if self.been.iter().any(near) || self.given_up.iter().any(|(q, _)| near(q)) {
            return None;
        }
        let gain = known.gain(p, self.config.range);
        (gain >= self.config.least_gain).then_some(gain)
    }

    /// The place from where it sees the most for the way.
    fn best_view(&self, known: &Known) -> Option<Point2D> {
        let mut best: Option<(f64, Point2D)> = None;
        let most = std::f64::consts::PI * self.config.range.powi(2);
        for border in known.borders() {
            if !self.is_inside(known.middle(border[border.len() / 2])) {
                continue;
            }
            for cell in known.views(&border) {
                let worth = 0.5f64.powf(known.way[cell] / self.config.halving);
                if best.is_some_and(|b| most * worth <= b.0) {
                    continue;
                }
                let Some(gain) = self.gain(known, cell) else {
                    continue;
                };
                if best.map_or(true, |b| gain * worth > b.0) {
                    best = Some((gain * worth, known.middle(cell)));
                }
            }
        }
        best.map(|b| b.1)
    }

    /// The shortest way from the last node to each through what is linked \[m\].
    fn links_from_here(&self) -> Vec<f64> {
        let Some(slam) = &self.slam else {
            return Vec::new();
        };
        let count = slam.node_poses().len();
        let mut next: Vec<Vec<(usize, f64)>> = vec![Vec::new(); count];
        for e in slam.edges() {
            // A place that was recognized is as good as the first time there.
            let recognized = e.to != e.from + 1;
            let long = match recognized {
                true => 0.0,
                false => e.measurement.x.hypot(e.measurement.y),
            };
            next[e.from].push((e.to, long));
            next[e.to].push((e.from, long));
        }
        let mut way = vec![f64::INFINITY; count];
        let mut heap = BinaryHeap::new();
        if count > 0 {
            way[count - 1] = 0.0;
            heap.push((Reverse(Far(0.0)), count - 1));
        }
        while let Some((Reverse(Far(d)), k)) = heap.pop() {
            if d > way[k] {
                continue;
            }
            for &(n, long) in &next[k] {
                if d + long < way[n] {
                    way[n] = d + long;
                    heap.push((Reverse(Far(d + long)), n));
                }
            }
        }
        way
    }

    /// A place that is close, though the robot was there long ago.
    fn known_place(&self, known: &Known) -> Option<Point2D> {
        let slam = self.slam.as_ref()?;
        let links = self.links_from_here();
        let limit = self.config.revisit_after;
        let poses = slam.node_poses();
        let places = poses.iter().zip(&links).filter(|(_, l)| **l >= limit);
        let ways = places.filter_map(|(p, link)| {
            let p = Point2D::new(p.x, p.y);
            let way = known.way[known.cell(p)?];
            (way <= SHORTCUT * link).then_some((way, p))
        });
        ways.min_by(|a, b| a.0.total_cmp(&b.0)).map(|w| w.1)
    }

    fn arrived(&mut self, there: bool) {
        let Some(target) = self.target() else { return };
        match self.status {
            ExplorerStatus::Revisiting => {
                self.revisited = self.travelled;
                self.revisits += usize::from(there);
            }
            ExplorerStatus::Returning => self.back = Some(there),
            _ if there => {
                self.keep_shot();
                self.been.push(target);
            }
            _ => {
                if let Some(leg) = self.leg.take() {
                    let why = Failure::Of(Box::new(leg.navigator));
                    self.given_up.push((target, why));
                }
            }
        }
        self.next_leg();
    }
}

/// Where the robot is on the map in use, by its odometry since the last match.
fn on_map(anchor: &(Pose2D, Pose2D), matched: &Option<Matched>, odometry: Pose2D) -> Pose2D {
    let Some((before, _, front)) = matched else {
        return odometry;
    };
    let front = compose_pose(*front, relative_pose(*before, odometry));
    compose_pose(anchor.0, relative_pose(anchor.1, front))
}

/// Direction of a range in the frame of the robot.
fn beam(k: usize, count: usize) -> f64 {
    rust_robotics_slam::scan_to_map::beam_angle(k, count)
}

fn points(beams: &[(f64, f64)]) -> Vec<Vector2<f64>> {
    let hits = beams.iter().filter(|(_, r)| r.is_finite());
    hits.map(|(angle, r)| Vector2::new(r * angle.cos(), r * angle.sin()))
        .collect()
}

/// As large as what is known.
fn map_of(drawn: &Drawn) -> MapFile {
    let (low, high) = known_part_of(drawn);
    let (r, corner) = (drawn.grid.resolution(), drawn.grid.origin());
    let cells = (low.1..high.1).flat_map(|y| (low.0..high.0).map(move |x| (x, y)));
    let cells = cells.map(|(x, y)| match drawn.state(x, y) {
        CellState::Unknown => -1,
        CellState::Free => 0,
        CellState::Occupied => 100,
    });
    MapFile {
        width: high.0 - low.0,
        height: high.1 - low.1,
        resolution: r,
        origin: Point2D::new(corner.x + low.0 as f64 * r, corner.y + low.1 as f64 * r),
        cells: cells.collect(),
    }
}

/// Room for poses between these corners, and for the earlier map.
fn blank_grid(
    config: &ExplorerConfig,
    earlier: Option<&Earlier>,
    low: Vector2<f64>,
    high: Vector2<f64>,
) -> OccupancyGrid {
    let r = config.resolution;
    let room = Vector2::new(config.range + GROW, config.range + GROW);
    let (mut low, mut high) = (low - room, high + room);
    let mut from = Vector2::zeros();
    if let Some(earlier) = earlier {
        let corners = earlier.corners();
        (low, high) = (low.inf(&corners[0]), high.sup(&corners[1]));
        from = corners[0];
    }
    // Cells stay where they are when the map grows.
    let snap = |v: f64, from: f64| ((v - from) / r).floor() * r + from;
    OccupancyGrid::new(
        Vector2::new(snap(low.x, from.x), snap(low.y, from.y)),
        high,
        OccupancyConfig {
            resolution: r,
            // A leg of a chair is hit by one beam in five or so from far away.
            miss: -0.2,
            free_threshold: -0.15,
            ..Default::default()
        },
    )
}

/// First and last corner, in cells, of the part in which something is known, and a
/// little around it.
fn known_part_of(drawn: &Drawn) -> ((usize, usize), (usize, usize)) {
    let (width, height) = drawn.grid.size();
    let (mut low, mut high) = ((width, height), (0, 0));
    for y in 0..height {
        let is_known = |x: &usize| drawn.state(*x, y) != CellState::Unknown;
        let Some(first) = (0..width).find(is_known) else {
            continue;
        };
        let last = (first..width).rev().find(is_known).unwrap_or(first);
        low = (low.0.min(first), low.1.min(y));
        high = (high.0.max(last), y);
    }
    if low.0 > high.0 {
        return ((0, 0), (width.min(1), height.min(1)));
    }
    const AROUND: usize = 10;
    (
        (low.0.saturating_sub(AROUND), low.1.saturating_sub(AROUND)),
        (
            (high.0 + 1 + AROUND).min(width),
            (high.1 + 1 + AROUND).min(height),
        ),
    )
}

/// A beam for each of so many sectors all round: its angle and range as seen from the
/// robot's centre. The range is infinite where it hit nothing and not a number where it
/// did not look.
fn beams(scan: &Scan, config: &ExplorerConfig) -> Vec<(f64, f64)> {
    let (sin, cos) = config.sensor.yaw.sin_cos();
    let seen = |p: &Point2D, hit: bool| {
        let (x, y) = (
            config.sensor.x + cos * p.x - sin * p.y,
            config.sensor.y + sin * p.x + cos * p.y,
        );
        let far = x.hypot(y);
        let hit = hit && far <= config.range;
        (y.atan2(x), if hit { far } else { f64::INFINITY })
    };
    let mut all: Vec<(f64, f64)> = scan
        .hits
        .iter()
        .map(|p| seen(p, true))
        .chain(scan.misses.iter().map(|p| seen(p, false)))
        .filter(|p| p.0.is_finite())
        .collect();
    all.sort_by(|a, b| a.0.total_cmp(&b.0));
    // As many directions as each has a beam.
    let mut gaps: Vec<f64> = all.windows(2).map(|w| w[1].0 - w[0].0).collect();
    gaps.sort_by(f64::total_cmp);
    let gap = gaps.get(gaps.len() / 2).copied().unwrap_or(0.1).max(1e-3);
    let count = (std::f64::consts::TAU / (1.05 * gap)).clamp(36.0, 2880.0) as usize;
    let mut beams: Vec<(f64, f64)> = (0..count).map(|k| (beam(k, count), f64::NAN)).collect();
    for (angle, far) in all {
        let k = (angle + std::f64::consts::PI) / std::f64::consts::TAU * count as f64;
        let nearest = &mut beams[k.round() as usize % count];
        if nearest.1.is_nan() || far < nearest.1 {
            *nearest = (angle, far);
        }
    }
    beams
}

/// A distance that can be sorted.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Far(f64);

impl Eq for Far {}

impl PartialOrd for Far {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Far {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

/// What is known, in larger cells, and how far it is to each.
struct Known {
    width: usize,
    height: usize,
    resolution: f64,
    origin: Point2D,
    cells: Vec<CellState>,
    /// Way of the robot to each cell that it can stand on \[m\].
    way: Vec<f64>,
    /// Cells next to those where it cannot stand.
    tight: Vec<bool>,
    /// Free cells that hang together with the one of the robot. Others are where a scan
    /// went through a wall by a little.
    open: Vec<bool>,
    /// Unknown cells next to something: hardly more than a crack in a wall.
    crack: Vec<bool>,
}

impl Known {
    fn new(drawn: &Drawn, config: &ExplorerConfig, robot: Point2D) -> Self {
        let grid = drawn.grid;
        let (low, high) = known_part_of(drawn);
        let times = ((COARSE / grid.resolution()).round() as usize).max(1);
        let width = (high.0 - low.0).div_ceil(times);
        let height = (high.1 - low.1).div_ceil(times);
        let mut cells = vec![CellState::Unknown; width * height];
        for y in 0..high.1 - low.1 {
            for x in 0..high.0 - low.0 {
                let cell = &mut cells[y / times * width + x / times];
                match drawn.state(low.0 + x, low.1 + y) {
                    CellState::Occupied => *cell = CellState::Occupied,
                    CellState::Free if *cell == CellState::Unknown => *cell = CellState::Free,
                    _ => {}
                }
            }
        }
        let corner = grid.origin() + Vector2::new(low.0 as f64, low.1 as f64) * grid.resolution();
        let mut known = Self {
            width,
            height,
            resolution: grid.resolution() * times as f64,
            origin: Point2D::new(corner.x, corner.y),
            way: vec![f64::INFINITY; cells.len()],
            tight: vec![false; cells.len()],
            open: vec![false; cells.len()],
            crack: vec![false; cells.len()],
            cells,
        };
        known.go_everywhere(config.navigator.robot_radius + ROOM, robot);
        known
    }

    fn cell(&self, p: Point2D) -> Option<usize> {
        let x = ((p.x - self.origin.x) / self.resolution).floor();
        let y = ((p.y - self.origin.y) / self.resolution).floor();
        let inside = x >= 0.0 && y >= 0.0 && x < self.width as f64 && y < self.height as f64;
        inside.then(|| y as usize * self.width + x as usize)
    }

    fn middle(&self, cell: usize) -> Point2D {
        let at = |k: usize| (k as f64 + 0.5) * self.resolution;
        Point2D::new(
            self.origin.x + at(cell % self.width),
            self.origin.y + at(cell / self.width),
        )
    }

    /// Cells within `reach` cells, with how far they are.
    fn around(&self, cell: usize, reach: i64) -> impl Iterator<Item = (usize, f64)> + '_ {
        let (x, y) = ((cell % self.width) as i64, (cell / self.width) as i64);
        (-reach..=reach)
            .flat_map(move |dy| (-reach..=reach).map(move |dx| (dx, dy)))
            .filter(move |(dx, dy)| {
                (0..self.width as i64).contains(&(x + dx))
                    && (0..self.height as i64).contains(&(y + dy))
            })
            .map(move |(dx, dy)| {
                let far = (dx as f64).hypot(dy as f64);
                (((y + dy) * self.width as i64 + x + dx) as usize, far)
            })
    }

    /// Find the way to all cells that have so much room.
    fn go_everywhere(&mut self, room: f64, robot: Point2D) {
        let reach = room / self.resolution;
        let mut open: Vec<bool> = self.cells.iter().map(|c| *c == CellState::Free).collect();
        for k in (0..self.cells.len()).filter(|k| self.cells[*k] == CellState::Occupied) {
            for (n, _) in self.around(k, 1).collect::<Vec<_>>() {
                self.crack[n] = self.cells[n] == CellState::Unknown;
            }
            for (n, far) in self.around(k, reach.ceil() as i64 + 1).collect::<Vec<_>>() {
                if far <= reach {
                    open[n] = false;
                }
                self.tight[n] = true;
            }
        }
        let Some(here) = self.cell(robot) else { return };
        let mut next = vec![here];
        self.open[here] = true;
        while let Some(k) = next.pop() {
            for (n, far) in self.around(k, 1).collect::<Vec<_>>() {
                if far == 1.0 && self.cells[n] == CellState::Free && !self.open[n] {
                    self.open[n] = true;
                    next.push(n);
                }
            }
        }
        // It may stand closer to something than it would go.
        for (n, far) in self.around(here, reach.ceil() as i64 + 1) {
            if far <= reach + 1.0 && self.cells[n] == CellState::Free {
                open[n] = true;
            }
        }
        let mut way = std::mem::take(&mut self.way);
        let mut heap = BinaryHeap::from([(Reverse(Far(0.0)), here)]);
        way[here] = 0.0;
        while let Some((Reverse(Far(d)), k)) = heap.pop() {
            if d > way[k] {
                continue;
            }
            for (n, far) in self.around(k, 1) {
                let to = d + far * self.resolution;
                if open[n] && to < way[n] {
                    way[n] = to;
                    heap.push((Reverse(Far(to)), n));
                }
            }
        }
        self.way = way;
    }

    /// Free cells next to unknown ones, those that hang together as one.
    fn borders(&self) -> Vec<Vec<usize>> {
        // Next to a wall it is only noise, or where a wall goes on.
        let is_border = |k: usize| {
            self.open[k]
                && self
                    .around(k, 1)
                    .any(|(n, far)| far == 1.0 && self.cells[n] == CellState::Unknown)
                && self
                    .around(k, 1)
                    .all(|(n, _)| self.cells[n] != CellState::Occupied)
        };
        let mut seen = vec![false; self.cells.len()];
        let mut all = Vec::new();
        for k in 0..self.cells.len() {
            if seen[k] || !is_border(k) {
                continue;
            }
            seen[k] = true;
            let mut one = vec![k];
            let mut done = 0;
            while let Some(&cell) = one.get(done) {
                done += 1;
                let more: Vec<usize> = self
                    .around(cell, 1)
                    .map(|(n, _)| n)
                    .filter(|n| !seen[*n] && is_border(*n))
                    .collect();
                for n in more {
                    seen[n] = true;
                    one.push(n);
                }
            }
            if one.len() as f64 * self.resolution >= BORDER.1 {
                all.push(one);
            }
        }
        all
    }

    /// Cells that the robot can get to and look at the border from: the nearest to
    /// the robot, and to some places on the border.
    fn views(&self, border: &[usize]) -> Vec<usize> {
        let reach = (BORDER.0 / self.resolution) as i64;
        let mut views = Vec::new();
        let step = (border.len() / 6).max(1);
        for &cell in border.iter().step_by(step) {
            let sees = |n: &(usize, f64)| self.way[n.0].is_finite() && self.is_clear(n.0, cell);
            let near = self.around(cell, reach).filter(sees);
            // Close to the border, but not for a long way round.
            // Nor at a wall that may go on where it is not seen yet.
            let cost = |n: &(usize, f64)| {
                n.1 * self.resolution + self.way[n.0] + if self.tight[n.0] { 1.0 } else { 0.0 }
            };
            if let Some(n) = near.min_by(|a, b| cost(a).total_cmp(&cost(b))) {
                if !views.contains(&n.0) {
                    views.push(n.0);
                }
            }
        }
        views
    }

    fn is_clear(&self, a: usize, b: usize) -> bool {
        let (a, b) = (self.middle(a), self.middle(b));
        let far = (a.x - b.x).hypot(a.y - b.y);
        let steps = (far / (0.5 * self.resolution)).ceil().max(1.0) as usize;
        (0..=steps).all(|k| {
            let t = k as f64 / steps as f64;
            let p = Point2D::new(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
            self.cell(p)
                .is_some_and(|c| self.cells[c] != CellState::Occupied)
        })
    }

    /// Unknown ground that may be seen from there \[m²\].
    fn gain(&self, from: Point2D, range: f64) -> f64 {
        let (rays, step, deep) = RAYS;
        let turn = std::f64::consts::TAU / rays as f64;
        let mut area = 0.0;
        for k in 0..rays {
            let (sin, cos) = (k as f64 * turn).sin_cos();
            let mut unknown = 0.0;
            for n in 1..=(range / step) as usize {
                let r = n as f64 * step;
                let p = Point2D::new(from.x + r * cos, from.y + r * sin);
                let cell = self.cell(p);
                match cell.map(|c| self.cells[c]) {
                    Some(CellState::Occupied) => break,
                    Some(CellState::Free) => {}
                    _ if cell.is_some_and(|c| self.crack[c]) => break,
                    _ => {
                        area += r * step * turn;
                        unknown += step;
                        if unknown > deep {
                            break;
                        }
                    }
                }
            }
        }
        area
    }
}
