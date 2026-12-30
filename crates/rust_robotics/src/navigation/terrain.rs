//! Drives in 3D: over ramps, below and across bridges, and from one storey to
//! another.
//!
//! A [`TerrainNavigator`] takes the points of a 3D map instead of a floor plan,
//! and those of a 3D lidar or depth camera instead of a flat scan. The way is
//! planned over the ground found in the map, see
//! [`surface_map`](rust_robotics_planning::surface_map). For driving, the ground
//! along the way is spread out flat as far as nothing lies above it, and a
//! [`Navigator`] takes the robot over that sheet, with all that it does about
//! people, things that are not on the map and places where it gets stuck. Before
//! the way comes to be above or below itself, the next sheet takes over.
//!
//! ```
//! use rust_robotics::control::regulated_pure_pursuit::unicycle_step;
//! use rust_robotics::navigation::{terrain::*, NavigationStatus};
//! use rust_robotics::prelude::*;
//!
//! # fn main() -> RoboticsResult<()> {
//! // A ramp of 6 m that ends 1 m up.
//! let height = |x: f64| ((x - 2.0) / 6.0).clamp(0.0, 1.0);
//! let ground: Vec<Point3D> = (0..200 * 60)
//!     .map(|i| (0.05 * (i % 200) as f64, 0.05 * (i / 200) as f64))
//!     .map(|(x, y)| Point3D::new(x, y, height(x)))
//!     .collect();
//! let mut navigator = TerrainNavigator::new(TerrainConfig::default(), ground.iter().copied())?;
//! navigator.set_goal(TerrainGoal::position(9.0, 1.5, 1.0))?;
//!
//! let (mut pose, mut speed) = (Pose2D::new(1.0, 1.5, 0.0), (0.0, 0.0));
//! for k in 0..600 {
//!     let time = k as f64 * navigator.period();
//!     let position = Point3D::new(pose.x, pose.y, height(pose.x));
//!     // What the sensor sees: here the ground, and nothing on it.
//!     let sensor = Point3D::new(pose.x, pose.y, position.z + 0.4);
//!     navigator.observe_points(&PointScan { sensor, time, points: ground.clone() });
//!     let state = TerrainState { position, yaw: pose.yaw, linear: speed.0, angular: speed.1, time };
//!     let update = navigator.update(&state);
//!     if update.status == NavigationStatus::Reached {
//!         break;
//!     }
//!     speed = (update.linear, update.angular);
//!     pose = unicycle_step(pose, speed.0 * navigator.pitch().cos(), speed.1, navigator.period());
//! }
//! assert_eq!(navigator.status(), NavigationStatus::Reached);
//! # Ok(())
//! # }
//! ```
//!
//! When it does not get to its goal, [`TerrainNavigator::explain`] says why, with
//! the place, what is there and the limit that would do.
//!
//! A drive can be [recorded](record) and gone through again.
//!
//! Where the ground ends at a drop, the robot keeps away as from a wall, although
//! no sensor shows one. That is known from the map only: a hole that is not on
//! the map is not seen. As with [`Navigator`], this does not replace a
//! safety-rated stop.

use std::collections::{HashSet, VecDeque};
use std::fmt;

use super::*;
use rust_robotics_core::Point3D;
pub use rust_robotics_planning::surface_map::{
    Limit, MapFault, NoWay, Sheet, Shortfall, Surface, SurfaceConfig, SurfaceId, SurfaceMap,
};

pub mod record;

/// Ground this far around the way is surely on the sheet \[m\], and if it can be
/// any further off, as far as this.
const MARGIN: f64 = 1.5;
const REACH: f64 = 12.0;
/// The next sheet takes over this long before the end of one \[m\].
const OVERLAP: f64 = 1.2;
/// The robot is looked for on the way as far from it as this \[m\].
const OFF_THE_WAY: f64 = 3.0;
/// Edges this close to the sensor count when a command is checked \[m\].
const EDGES: f64 = 1.5;
/// Directions that the points of a 3D scan are sorted into.
const DIRECTIONS: usize = 360;
/// How often another way is looked for since something shuts the present one.
const DETOURS: usize = 5;

/// Parameters of a [`TerrainNavigator`].
#[derive(Debug, Clone, PartialEq)]
pub struct TerrainConfig {
    /// What the robot can drive over. Its radius is taken from `navigator`.
    pub ground: SurfaceConfig,
    /// The rest. Scans are not aligned to the map, whatever it says there: give
    /// the pose in 3D as well as it is known.
    pub navigator: NavigatorConfig,
}

impl Default for TerrainConfig {
    fn default() -> Self {
        Self {
            ground: SurfaceConfig::default(),
            navigator: NavigatorConfig {
                align_to_map: false,
                ..Default::default()
            },
        }
    }
}

/// Where to go. The height says which storey is meant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerrainGoal {
    pub position: Point3D,
    /// Heading to turn to on arrival \[rad\], if it matters.
    pub yaw: Option<f64>,
}

impl TerrainGoal {
    /// A place to reach with any heading.
    pub fn position(x: f64, y: f64, z: f64) -> Self {
        Self {
            position: Point3D::new(x, y, z),
            yaw: None,
        }
    }
}

/// What the robot measures about itself.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerrainState {
    /// Where it touches the ground, in map coordinates.
    pub position: Point3D,
    /// Heading as seen from above \[rad\].
    pub yaw: f64,
    /// Speed along the ground \[m/s\].
    pub linear: f64,
    /// Yaw rate \[rad/s\].
    pub angular: f64,
    /// \[s\], on any clock that does not jump.
    pub time: f64,
}

/// Points that a 3D lidar or a depth camera saw at once. Merge those of several.
#[derive(Debug, Clone, PartialEq)]
pub struct PointScan {
    /// Where the sensor was, in map coordinates.
    pub sensor: Point3D,
    /// When \[s\], on the clock of [`TerrainState::time`].
    pub time: f64,
    /// In map coordinates, those on the ground too: they show what is free.
    pub points: Vec<Point3D>,
}

/// Cells where the ground on a sheet ends.
#[derive(Debug, Clone)]
pub(super) struct Edges {
    sheet: Arc<Sheet>,
}

impl Edges {
    /// Points on the closed cells near the sensor, in map coordinates.
    pub(super) fn near(&self, sensor: Pose2D) -> Vec<Point2D> {
        let s = &self.sheet;
        let range = |v: f64, from: f64, cells: usize| {
            let at = |v: f64| ((v - from) / s.resolution).floor().clamp(0.0, cells as f64) as usize;
            at(v - EDGES)..at(v + EDGES + s.resolution)
        };
        let mut found = Vec::new();
        for y in range(sensor.y, s.origin.y, s.height) {
            for x in range(sensor.x, s.origin.x, s.width) {
                if !s.closed()[y * s.width + x] {
                    continue;
                }
                // As dense as a scan would show it.
                for (dx, dy) in [(0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75)] {
                    found.push(Point2D::new(
                        s.origin.x + (x as f64 + dx) * s.resolution,
                        s.origin.y + (y as f64 + dy) * s.resolution,
                    ));
                }
            }
        }
        found
    }
}

/// What of a 3D scan counts on a sheet, as seen from above and from the sensor. With
/// few digits, since it is recorded: the robot then does the same with and without.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Sight {
    pub(super) sensor: Point3D,
    pub(super) time: f64,
    /// The nearest obstacle in each direction, and its height above the sensor \[cm\].
    pub(super) hits: Vec<([f32; 2], i16)>,
    /// The furthest ground in the others.
    pub(super) misses: Vec<[f32; 2]>,
}

/// Whether what the legs see is kept, or comes from a recording.
#[derive(Debug)]
enum Tape {
    Off,
    Keep(Vec<Sight>),
    /// For the next legs.
    Give(VecDeque<Sight>),
}

/// The part of the way that is driven on one sheet.
#[derive(Debug)]
struct Leg {
    navigator: Navigator,
    sheet: Arc<Sheet>,
    /// Height of the ground in each cell, also near by where there is none.
    floor: Vec<f64>,
    /// The way goes on elsewhere from this surface on, and the next sheet takes
    /// over at that one.
    last: usize,
    switch: usize,
}

/// Takes a robot over the ground of a 3D map to its goal, see the
/// [module](self).
#[derive(Debug)]
pub struct TerrainNavigator {
    config: TerrainConfig,
    map: SurfaceMap,
    goal: Option<TerrainGoal>,
    way: Vec<SurfaceId>,
    /// How far along the way the robot is.
    at: usize,
    leg: Option<Leg>,
    /// Ground found taken on the way to this goal.
    blocked: HashSet<SurfaceId>,
    detours: usize,
    status: NavigationStatus,
    scan: Option<PointScan>,
    sight: Option<Sight>,
    tape: Tape,
    pitch: f64,
    /// Where it was at the last update, and where it last had to go.
    last: Option<Point3D>,
    asked: Option<Point3D>,
}

/// Why a [`TerrainNavigator`] does not get to its goal.
#[derive(Debug, Clone, PartialEq)]
pub struct TerrainExplanation {
    /// What is wrong with the way over the ground, if there is none. All of it
    /// has to be put right.
    pub ground: Vec<NoWay>,
    /// What the map may have to do with that. Any one of these is enough instead.
    pub map: Vec<MapFault>,
    /// What is wrong with driving there: sensors, pose, base, and what stands
    /// around on the present sheet. Its places are seen from above.
    pub driving: Option<explain::Explanation>,
}

impl fmt::Display for TerrainExplanation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (k, no_way) in self.ground.iter().enumerate() {
            write!(f, "{}{no_way}", if k == 0 { "" } else { "\n" })?;
        }
        for fault in &self.map {
            write!(f, "\n{fault}")?;
        }
        match &self.driving {
            Some(driving) if self.ground.is_empty() => write!(f, "{driving}"),
            Some(driving) => write!(f, "\n{driving}"),
            None if self.ground.is_empty() => write!(f, "there is a way over the ground"),
            None => Ok(()),
        }
    }
}

impl TerrainNavigator {
    /// From the points of a 3D map, z up.
    pub fn new(
        mut config: TerrainConfig,
        points: impl IntoIterator<Item = Point3D>,
    ) -> RoboticsResult<Self> {
        config.navigator.settle_footprint()?;
        config.navigator.align_to_map = false;
        config.ground.robot_radius = config.navigator.robot_radius;
        let map = SurfaceMap::from_points(points, config.ground)?;
        Self::on(config.navigator, map)
    }

    /// On ground that was found before, as [loaded](SurfaceMap::load) from a file. The
    /// radius of the robot has to be that of the map.
    pub fn on(mut navigator: NavigatorConfig, map: SurfaceMap) -> RoboticsResult<Self> {
        navigator.settle_footprint()?;
        navigator.align_to_map = false;
        let config = TerrainConfig {
            ground: *map.config(),
            navigator,
        };
        if config.ground.robot_radius != config.navigator.robot_radius {
            return Err(invalid("the map is for a robot of another radius"));
        }
        // Checked now, since a later failure would strand the robot.
        let blank = OccupancyMap {
            width: 10,
            height: 10,
            resolution: config.ground.resolution,
            origin: Point2D::origin(),
            cells: &[0; 100],
        };
        Navigator::new(config.navigator.clone(), &blank)?;
        Ok(Self {
            config,
            map,
            goal: None,
            way: Vec::new(),
            at: 0,
            leg: None,
            blocked: HashSet::new(),
            detours: 0,
            status: NavigationStatus::Idle,
            scan: None,
            sight: None,
            tape: Tape::Off,
            pitch: 0.0,
            last: None,
            asked: None,
        })
    }

    /// Drive to `goal`, dropping any earlier one. Fails, leaving everything as it
    /// was, if the robot has no place there; [`SurfaceMap::why_not`] knows a place
    /// near by.
    pub fn set_goal(&mut self, goal: TerrainGoal) -> RoboticsResult<()> {
        let p = goal.position;
        let at = self.map.surface_at(p, self.config.ground.robot_height);
        let free = at.is_some_and(|id| self.map.is_free(id));
        if !free || goal.yaw.is_some_and(|yaw| !yaw.is_finite()) {
            return Err(invalid(&format!(
                "the robot has no place at the goal ({:.2}, {:.2}, {:.2})",
                p.x, p.y, p.z
            )));
        }
        self.goal = Some(goal);
        self.asked = Some(p);
        self.leg = None;
        self.way.clear();
        self.blocked.clear();
        self.detours = 0;
        self.status = NavigationStatus::WaitingForSensors;
        Ok(())
    }

    /// Forget the goal; the next commands are zero.
    pub fn cancel(&mut self) {
        self.finish(NavigationStatus::Idle);
    }

    /// Take in the points of a 3D sensor. What stands on the ground, or hangs so
    /// low above it that the robot does not fit below, is an obstacle. What is
    /// hardly higher than a step or than the ground [scatters](SurfaceMap::scatter)
    /// is not told from the ground.
    pub fn observe_points(&mut self, scan: &PointScan) {
        let s = scan.sensor;
        if ![s.x, s.y, s.z, scan.time].iter().all(|v| v.is_finite()) {
            return;
        }
        if let Some(leg) = &self.leg {
            let sight = leg.sight(scan, &self.config, self.map.scatter());
            self.see(sight);
        }
        self.scan = Some(scan.clone());
    }

    fn see(&mut self, sight: Sight) {
        if let Some(leg) = &mut self.leg {
            leg.navigator.observe_scan(&sight.flat());
        }
        if let Tape::Keep(all) = &mut self.tape {
            all.push(sight.clone());
        }
        self.sight = Some(sight);
    }

    /// The command for the next period, along the ground. Call it every
    /// [`period`](Self::period) seconds and send what it returns, zeros included.
    pub fn update(&mut self, state: &TerrainState) -> NavigationUpdate {
        let p = state.position;
        self.last = Some(p).filter(|p| [p.x, p.y, p.z].iter().all(|v| v.is_finite()));
        let here = self
            .map
            .surface_at(p, self.config.ground.robot_height)
            .filter(|_| state.yaw.is_finite());
        let stop = |status, planned| NavigationUpdate {
            linear: 0.0,
            angular: 0.0,
            status,
            planned,
        };
        let (Some(goal), Some(here)) = (self.goal, here) else {
            if self.goal.is_some() {
                self.status = NavigationStatus::WaitingForSensors;
            }
            return stop(self.status, false);
        };
        self.pitch = self.map.pitch(here, state.yaw);
        let mut planned = false;
        if self.leg.is_none() {
            planned = true;
            if self.plan(p, goal).is_err() || self.begin_leg(here, goal).is_err() {
                self.finish(NavigationStatus::Failed);
                return stop(self.status, true);
            }
        }
        self.follow(p);
        let over = |leg: &Leg, at: usize, end: usize| {
            leg.last < end && (at >= leg.switch || leg.navigator.goals().next().is_none())
        };
        let end = self.way.len() - 1;
        if self.leg.as_ref().is_some_and(|leg| over(leg, self.at, end))
            && self.begin_leg(here, goal).is_err()
        {
            self.finish(NavigationStatus::Failed);
            return stop(self.status, planned);
        }
        let Some(leg) = &mut self.leg else {
            return stop(self.status, planned);
        };
        // It drives on the ground as seen from above.
        let flat = self.pitch.cos();
        let mut update = leg.navigator.update(&RobotState {
            pose: Pose2D::new(p.x, p.y, state.yaw),
            linear: state.linear * flat,
            angular: state.angular,
            time: state.time,
        });
        let c = &self.config.navigator.controller;
        update.linear = (update.linear / flat).clamp(c.vx_min, c.vx_max);
        update.planned |= planned;
        self.status = update.status;
        match update.status {
            NavigationStatus::Reached if leg.last == end => {
                self.finish(NavigationStatus::Reached);
            }
            NavigationStatus::Reached => self.status = NavigationStatus::Driving,
            NavigationStatus::Failed => {
                if self.shut_what_is_taken() && self.plan(p, goal).is_ok() {
                    // Another way, from the next update on.
                    self.at = 0;
                    if self.begin_leg(here, goal).is_ok() {
                        self.status = NavigationStatus::Driving;
                    } else {
                        self.finish(NavigationStatus::Failed);
                    }
                } else {
                    // The leg stays, to be asked why.
                    self.goal = None;
                }
            }
            _ => {}
        }
        update.status = self.status;
        update
    }

    /// Time between calls of [`update`](Self::update) \[s\].
    pub fn period(&self) -> f64 {
        self.config.navigator.controller.model_dt
    }

    /// What it was doing at the last update.
    pub fn status(&self) -> NavigationStatus {
        self.status
    }

    /// The ground of the map.
    pub fn map(&self) -> &SurfaceMap {
        &self.map
    }

    /// Take other limits for the ground, such as those of [`NoWay::Limits`] or of a
    /// [`MapFault`], and another radius with them. The robot has to be able to do that.
    /// The goal is dropped.
    pub fn set_ground(&mut self, ground: SurfaceConfig) -> RoboticsResult<()> {
        let mut navigator = self.config.navigator.clone();
        if ground.robot_radius != self.config.ground.robot_radius {
            if navigator.footprint.is_some() {
                return Err(invalid("the radius comes from the footprint"));
            }
            navigator.robot_radius = ground.robot_radius;
            navigator.settle_footprint()?;
        }
        self.map = self.map.with_config(ground)?;
        self.config = TerrainConfig { ground, navigator };
        self.finish(NavigationStatus::Idle);
        self.asked = None;
        self.blocked.clear();
        Ok(())
    }

    /// Why it does not get to the goal, also after it has given up. The limits
    /// named were tried. Not for every period: it can take seconds.
    pub fn explain(&self) -> TerrainExplanation {
        let ends = self.last.zip(self.asked);
        let ground = ends.map_or_else(Vec::new, |(from, to)| {
            self.map.why_not(from, to, &self.blocked)
        });
        // On ground that it cannot leave, the sheet has nothing to add.
        let seen = ground.iter().all(|w| matches!(w, NoWay::Taken { .. }));
        let map = match ends {
            Some((from, to)) if !seen => self.map.faults(from, to),
            _ => vec![],
        };
        let leg = self.leg.as_ref().filter(|_| seen);
        TerrainExplanation {
            ground,
            map,
            driving: leg.map(|leg| leg.navigator.explain()),
        }
    }

    /// Where it is on its way to; none once it has arrived or given up.
    pub fn goal(&self) -> Option<TerrainGoal> {
        self.goal
    }

    /// The whole way to the goal that the robot is on; empty if there is none.
    pub fn way(&self) -> Vec<Point3D> {
        let all = self.map.surfaces();
        self.way.iter().map(|id| all[*id].position).collect()
    }

    /// Slope of the ground along the robot's heading at the last update \[rad\],
    /// positive uphill.
    pub fn pitch(&self) -> f64 {
        self.pitch
    }

    /// Goes over the present sheet. After giving up, it can
    /// [explain](Navigator::explain) why.
    pub fn navigator(&self) -> Option<&Navigator> {
        self.leg.as_ref().map(|leg| &leg.navigator)
    }

    /// What stood in the way in the last scan, the nearest in each direction.
    pub fn obstacles(&self) -> Vec<Point3D> {
        let all = self.sight.iter().flat_map(|sight| {
            let s = sight.sensor;
            sight.hits.iter().map(move |([x, y], z)| {
                Point3D::new(
                    s.x + f64::from(*x),
                    s.y + f64::from(*y),
                    s.z + 0.01 * f64::from(*z),
                )
            })
        });
        all.collect()
    }

    /// How often another way was taken as the one before was shut, since the goal
    /// was set.
    pub fn detours(&self) -> usize {
        self.detours
    }

    fn finish(&mut self, status: NavigationStatus) {
        self.status = status;
        self.goal = None;
        self.leg = None;
        self.way.clear();
    }

    fn plan(&mut self, from: Point3D, goal: TerrainGoal) -> RoboticsResult<()> {
        self.way = self.map.plan_around(from, goal.position, &self.blocked)?;
        self.at = 0;
        Ok(())
    }

    /// Look how far along the way it is, not going back.
    fn follow(&mut self, p: Point3D) {
        let Some(leg) = &self.leg else { return };
        let all = self.map.surfaces();
        let away = |k: &usize| all[self.way[*k]].position.distance(&p);
        let near = (self.at..=leg.last).min_by(|a, b| away(a).total_cmp(&away(b)));
        if let Some(k) = near.filter(|k| away(k) < OFF_THE_WAY) {
            self.at = k;
        }
    }

    /// Spread out the ground from here on, and drive on it.
    fn begin_leg(&mut self, here: SurfaceId, goal: TerrainGoal) -> RoboticsResult<()> {
        // Under the robot too, which may be off the way.
        let ahead: Vec<usize> = std::iter::once(here)
            .chain(self.way[self.at..].iter().copied())
            .collect();
        let end = self.way.len() - 1;
        let overlap = (OVERLAP / self.config.ground.resolution).ceil() as usize;
        let mut margin = MARGIN;
        let (sheet, last) = loop {
            let sheet = self.map.sheet(&ahead, margin, REACH);
            let last = (self.at + sheet.steps).saturating_sub(2).min(end);
            if last == end || last > self.at + 2 * overlap {
                break (sheet, last);
            }
            // The way winds up closely.
            margin *= 0.7;
            if margin < self.config.ground.robot_radius {
                return Err(invalid("the way has no room between its storeys"));
            }
        };
        let cells: Vec<i8> = sheet.closed().iter().map(|c| 100 * i8::from(*c)).collect();
        let flat = OccupancyMap {
            width: sheet.width,
            height: sheet.height,
            resolution: sheet.resolution,
            origin: sheet.origin,
            cells: &cells,
        };
        let sheet = Arc::new(sheet);
        let mut navigator = Navigator::new(self.config.navigator.clone(), &flat)?;
        navigator.keep_from_edges(sheet.clone(), &flat)?;
        let p = self.map.surfaces()[self.way[last]].position;
        navigator.set_goal(if last == end {
            Goal {
                position: Point2D::new(goal.position.x, goal.position.y),
                yaw: goal.yaw,
            }
        } else {
            Goal::position(p.x, p.y)
        })?;
        if let Some(before) = self.leg.take() {
            navigator.carry_on(before.navigator);
        }
        let leg = Leg {
            navigator,
            floor: floor(&sheet, &self.map),
            sheet,
            last,
            switch: last.saturating_sub(overlap),
        };
        let sight = match (&mut self.tape, &self.scan) {
            (Tape::Give(all), _) => all.pop_front(),
            (_, scan) => scan
                .as_ref()
                .map(|scan| leg.sight(scan, &self.config, self.map.scatter())),
        };
        self.leg = Some(leg);
        if let Some(sight) = sight {
            self.see(sight);
        }
        Ok(())
    }

    /// Keep from now on off the ground that something was seen on. Returns whether
    /// that is anything new.
    fn shut_what_is_taken(&mut self) -> bool {
        let Some(leg) = &self.leg else { return false };
        if self.detours >= DETOURS {
            return false;
        }
        let map = leg.navigator.global_costmap();
        let before = self.blocked.len();
        for y in 0..map.height() {
            for x in 0..map.width() {
                if map.cost(x, y) != LETHAL_OBSTACLE {
                    continue;
                }
                let (wx, wy) = map.map_to_world(x, y);
                let cell = leg.sheet.cell_at(wx, wy);
                let open = cell.filter(|c| !leg.sheet.closed()[*c]);
                self.blocked
                    .extend(open.and_then(|c| leg.sheet.surface_in(c)));
            }
        }
        self.detours += 1;
        self.blocked.len() > before
    }
}

impl Leg {
    /// Make a 3D scan flat.
    fn sight(&self, scan: &PointScan, config: &TerrainConfig, scatter: f64) -> Sight {
        let s = scan.sensor;
        let ground = &config.ground;
        // Lower things are taken for ground: the wheels get over them, or it is only
        // the ground itself that scatters.
        let low = ground.max_step + ground.max_slope.tan() * ground.resolution + scatter;
        let own = 0.5 * config.navigator.robot_radius;
        // The nearest obstacle and the furthest ground each way.
        let mut hits = [(f64::INFINITY, [0.0; 2], 0); DIRECTIONS];
        let mut free = [(0.0f64, [0.0; 2]); DIRECTIONS];
        for p in &scan.points {
            let Some(cell) = self.sheet.cell_at(p.x, p.y) else {
                continue;
            };
            let above = p.z - self.floor[cell];
            let seen = Point2D::new(p.x - s.x, p.y - s.y);
            let away = seen.x.hypot(seen.y);
            // Not a number where no ground is near.
            if !(above >= -low && above <= ground.robot_height) || away < own {
                continue;
            }
            let turn = seen.y.atan2(seen.x) / std::f64::consts::TAU;
            let k = (turn.rem_euclid(1.0) * DIRECTIONS as f64) as usize % DIRECTIONS;
            let short = [seen.x as f32, seen.y as f32];
            if above > low {
                if away < hits[k].0 {
                    hits[k] = (away, short, (100.0 * (p.z - s.z)).round() as i16);
                }
            } else if away > free[k].0 {
                free[k] = (away, short);
            }
        }
        let open = hits.iter().zip(&free);
        let misses = open.filter(|(hit, free)| hit.0.is_infinite() && free.0 > 0.0);
        Sight {
            sensor: s,
            time: scan.time,
            misses: misses.map(|(_, free)| free.1).collect(),
            hits: hits
                .iter()
                .filter(|h| h.0.is_finite())
                .map(|h| (h.1, h.2))
                .collect(),
        }
    }
}

impl Sight {
    fn flat(&self) -> Scan {
        let point = |p: &[f32; 2]| Point2D::new(f64::from(p[0]), f64::from(p[1]));
        Scan {
            sensor: Pose2D::new(self.sensor.x, self.sensor.y, 0.0),
            time: self.time,
            misses: self.misses.iter().map(point).collect(),
            hits: self.hits.iter().map(|(p, _)| point(p)).collect(),
        }
    }
}

impl Navigator {
    /// Take the closed cells of a sheet for walls, although no scan shows them.
    fn keep_from_edges(
        &mut self,
        sheet: Arc<Sheet>,
        flat: &OccupancyMap<'_>,
    ) -> RoboticsResult<()> {
        let layout = TileLayout {
            width: flat.width,
            height: flat.height,
            resolution: flat.resolution,
            origin_x: flat.origin.x,
            origin_y: flat.origin.y,
            tile: (TILE / flat.resolution).round().clamp(1.0, 4096.0) as usize,
        };
        let source = Arc::new(PackedMap::new(layout, flat.cells)?);
        let blank = self.local.costmap().same_geometry();
        let mut local = LayeredCostmap::new(blank).with_rolling_window(true);
        local.add_layer(TiledLayer::new(source, self.config.map.clone()))?;
        local.add_layer(ObstacleLayer::new(self.config.obstacles.clone()))?;
        local.add_layer(InflationLayer::new(self.config.inflation.clone())?)?;
        local.add_layer(ZoneLayer::new(self.config.inflation.clone()))?;
        self.local = local;
        self.edges = Some(Edges { sheet });
        Ok(())
    }

    /// Go on from where another one left off.
    pub(super) fn carry_on(&mut self, before: Navigator) {
        self.delay = before.delay;
        self.pending = before.pending;
        self.last = before.last;
        self.trail = before.trail;
        self.pose = before.pose;
    }
}

/// Height of the ground in each cell, and of the nearest ground in those around.
fn floor(sheet: &Sheet, map: &SurfaceMap) -> Vec<f64> {
    let mut height: Vec<f64> = (0..sheet.width * sheet.height)
        .map(|cell| {
            let id = sheet.surface_in(cell);
            id.map_or(f64::NAN, |id| map.surfaces()[id].position.z)
        })
        .collect();
    // Walls and what stands by them.
    let mut open: Vec<usize> = (0..height.len()).filter(|c| !height[*c].is_nan()).collect();
    for _ in 0..(0.5 / sheet.resolution).ceil() as usize {
        let mut next = Vec::new();
        for cell in open {
            let (x, y) = (cell % sheet.width, cell / sheet.width);
            let around = [
                (x > 0).then(|| cell - 1),
                (x + 1 < sheet.width).then(|| cell + 1),
                (y > 0).then(|| cell - sheet.width),
                (y + 1 < sheet.height).then(|| cell + sheet.width),
            ];
            for n in around.into_iter().flatten() {
                if height[n].is_nan() {
                    height[n] = height[cell];
                    next.push(n);
                }
            }
        }
        open = next;
    }
    height
}
