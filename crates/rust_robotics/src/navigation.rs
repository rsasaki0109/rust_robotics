//! Drives a differential-drive robot to a goal: costmaps, replanning,
//! control, collision monitor and recovery wired together, the counterpart
//! of Nav2's `bt_navigator` with its default behavior tree.
//!
//! Give a [`Navigator`] a map and a [`Goal`], hand it every laser scan, and
//! call [`Navigator::update`] once per control period for the command to
//! send. It has no clock, threads or middleware of its own.
//!
//! ```
//! use rust_robotics::control::regulated_pure_pursuit::unicycle_step;
//! use rust_robotics::navigation::*;
//! use rust_robotics::prelude::*;
//!
//! # fn main() -> RoboticsResult<()> {
//! // An empty room of 4 m x 4 m.
//! let map = OccupancyMap { width: 80, height: 80, resolution: 0.05, origin: Point2D::new(0.0, 0.0), cells: &[0; 6400] };
//! let mut navigator = Navigator::new(NavigatorConfig::default(), &map)?;
//! navigator.set_goal(Goal::position(3.0, 2.0))?;
//!
//! let (mut pose, mut speed) = (Pose2D::new(1.0, 2.0, 0.0), (0.0, 0.0));
//! for k in 0..200 {
//!     let time = k as f64 * navigator.period();
//!     // Nothing within the range of 3.5 m in any of 90 directions.
//!     let scan = Scan::from_ranges(pose, time, -3.14, 0.07, &[f64::INFINITY; 90], (0.1, 3.5));
//!     navigator.observe_scan(&scan);
//!     let update = navigator.update(&RobotState { pose, linear: speed.0, angular: speed.1, time });
//!     if update.status == NavigationStatus::Reached {
//!         break;
//!     }
//!     speed = (update.linear, update.angular);
//!     pose = unicycle_step(pose, speed.0, speed.1, navigator.period());
//! }
//! assert_eq!(navigator.status(), NavigationStatus::Reached);
//! # Ok(())
//! # }
//! ```
//!
//! Of a map larger than [`NavigatorConfig::map_window`] only the surroundings
//! of the robot are held cell by cell. The rest stays packed in memory, or on
//! disk if the navigator is made [`with_tiles`](Navigator::with_tiles).
//!
//! When it does not get to its goal, [`Navigator::explain`] says why, and
//! [`record`] keeps a drive so that it can be gone through again.
//!
//! It can also be asked for a way, be given a path, or be told to back up: see [`orders`]. And
//! somebody may steer while it looks out: see [`by_hand`].
//!
//! With ramps, bridges and storeys above one another, use a
//! [`TerrainNavigator`](terrain::TerrainNavigator).
//!
//! Places to keep out of, or to go slowly in, are given as
//! [`zones`]; those made for Nav2 can be read from their files.
//!
//! The robot is round unless its [`footprint`](NavigatorConfig::footprint) says
//! otherwise. Then its heading matters too: it lines up with a doorway, backs out
//! where it cannot turn, and turns the way round that is free. Commands are kept away from what the last
//! scan shows, so an obstacle the sensor cannot see is not avoided unless it
//! is on the map; this does not replace a safety-rated stop.

/// Maps cut into tiles, for [`Navigator::with_tiles`].
pub mod tiles {
    pub use rust_robotics_planning::costmap::{PackedMap, TileFiles, TileLayout, TileSource};
}

mod alignment;
pub mod by_hand;
pub mod explain;
#[cfg(feature = "slam")]
pub mod explore;
mod files;
pub mod locate;
pub mod memory;
pub mod nav2;
pub mod orders;
pub mod record;
mod shape;
pub mod terrain;
mod vacated;
pub mod zones;

pub use files::MapFile;

use std::any::Any;
use std::collections::VecDeque;
use std::sync::Arc;

use alignment::MapAligner;
use rust_robotics_control::collision_monitor::CollisionMonitorConfig;
use rust_robotics_control::command_delay::CommandDelay;
use rust_robotics_control::diff_drive_mppi::{CostGrid, DiffDriveMppi, DiffDriveMppiConfig};
use rust_robotics_control::evasive_monitor::{
    fixed_points, EvasiveMonitor, EvasiveMonitorConfig, MotionState,
};
use rust_robotics_control::moving_obstacle_tracker::{
    MovingObstacle, MovingObstacleTracker, MovingObstacleTrackerConfig,
};
use rust_robotics_control::recovery::{
    MotionStatus, Movement, Progress, ProgressChecker, RecoveryAction, RecoveryMotion,
    RecoveryMotionConfig, RecoverySequence,
};
use rust_robotics_core::{normalize_angle, Point2D, Pose2D, RoboticsError, RoboticsResult};
use shape::Shape;
use zones::{ZoneLayer, Zones};

pub use rust_robotics_planning::costmap::Footprint;
use rust_robotics_planning::costmap::{
    plan_in_time, CellBounds, Costmap2D, CostmapPlanner, CostmapPlannerConfig, GoalRoutes,
    InflationLayer, InflationLayerConfig, Layer, LayeredCostmap, ObstacleLayer,
    ObstacleLayerConfig, PackedMap, RouteGraph, RouteKeeper, RouteKeeperConfig, StaticLayer,
    StaticLayerConfig, TileLayout, TileSource, TiledLayer, TimedPlannerConfig,
    INSCRIBED_INFLATED_OBSTACLE, LETHAL_OBSTACLE, NO_INFORMATION,
};

/// While approaching a goal: progress that counts \[m\], and how long to wait
/// for it \[s\]. Turning aside for the last few centimetres and back to the
/// goal's heading takes longer than they are worth.
const APPROACH_STEP: f64 = 0.02;
const APPROACH_PATIENCE: f64 = 0.7;
/// Within `APPROACH_REACH` \[m\] of a goal the robot brakes no harder than
/// `APPROACH_DECEL` \[m/s^2\], where the controller alone would creep, and
/// changes its yaw rate by no more than `APPROACH_TURN` \[rad/s^2\].
const APPROACH_REACH: f64 = 0.7;
const APPROACH_DECEL: f64 = 0.6;
const APPROACH_TURN: f64 = 0.3;
/// Within this distance of a goal \[m\], and pointing at it this well \[rad\],
/// the robot goes straight to it if nothing is in between. It stands still
/// to turn where it points off by this much \[rad\].
const STRAIGHT: (f64, f64, f64) = (0.5, 1.2, 0.5);
/// The way counts as shorter if it is by this much \[m\], and may be found shut
/// this many times without getting shorter before that counts as no progress.
const SHUT: (f64, usize) = (0.5, 3);
/// Standing still for this long \[s\] with something within this distance of
/// the robot's radius \[m\], it is hemmed in and goes back at once.
const HEMMED_IN: (f64, f64) = (1.0, 0.03);
/// Something on the move this close to a taken goal \[m\], up to this long ago \[s\], may
/// be what took it, and may go on, if it moved for so long \[s\].
const MAY_GO_ON: (f64, f64, f64) = (1.5, 15.0, 0.6);
/// Having come less far than this \[m\] on the way back, it was held there.
const HELD: f64 = 0.1;
/// Commands below these count as standing still \[m/s\], \[rad/s\].
const STILL: (f64, f64) = (0.02, 0.05);
/// Deceleration into the turn to a goal's heading \[m/s^2\].
const STOP_DECEL: f64 = 1.0;
/// The turn ends within the tolerance once it is this slow \[rad/s\] or
/// this close \[rad\].
const TURN_END: (f64, f64) = (0.25, 0.05);
/// Distance between the places remembered for going back \[m\], and their
/// number.
const TRAIL_SPACING: f64 = 0.1;
const TRAIL_LENGTH: usize = 50;
/// Doubtful places this close together are shut by the same thing \[m\], and finding
/// that they are takes about as long as going this far \[m\].
const DOUBT: (f64, f64) = (0.45, 3.0);
/// Routes given up within this distance of each other were blocked at the
/// same place \[m\]. The second time, the place is avoided from then on.
const SAME_PLACE: f64 = 0.7;
/// Least cost of cells an obstacle comes by when it goes up and down a line,
/// and how much room to leave there \[m\].
const BUSY_COST: (u8, f64) = (180, 0.1);
/// How often the way past what goes up and down is timed \[s\], how far ahead
/// on the route \[m\], how far beyond the crossing it leads \[m\], and how much
/// room to either side is searched \[m\].
const CROSSING: (f64, f64, f64, f64) = (0.5, 5.0, 0.6, 1.5);
/// Coming back to a line within this distance belongs to the same crossing
/// \[m\].
const BACK_AGAIN: f64 = 2.5;
/// A timed way is kept while the robot is this close to where it should be,
/// while it ends this close to the path, and with this much room to what
/// moves, which looks larger than it is and is less than a new one needs \[m\]. If there is no other, it
/// is enough if there is that room for so long \[s\].
const KEPT: (f64, f64, f64, f64) = (0.25, 0.5, -0.03, 4.0);
/// Room to moving obstacles that a timed way needs, and how much more is
/// better \[m\]. Tracked obstacles look some 5 cm larger than they are, and in
/// a doorway there is none to spare.
const TIMED_ROOM: (f64, f64) = (0.02, 0.26);
/// Room to moving obstacles that the controller aims for on a timed way \[m\].
const CROSSING_ROOM: f64 = 0.12;
/// While waiting, the robot turns towards where it will go: gain \[1/s\],
/// fastest \[rad/s\], acceleration \[rad/s^2\] and good enough \[rad\].
const FACING: (f64, f64, f64, f64) = (2.0, 0.8, 1.6, 0.15);
/// Length of a pause in the timed way that makes the robot stop for it, and
/// time on the way before it that is not worth going \[s\].
const PAUSE: f64 = 0.6;
const SHORT_STEP: f64 = 0.3;
/// Longest wait for a way past that counts as intended \[s\].
const LONGEST_WAIT: f64 = 60.0;
/// Scan points this close to a moving obstacle belong to it \[m\].
const MOVING_MARGIN: f64 = 0.1;
/// Side of the tiles a large map is cut into \[m\].
const TILE: f64 = 10.0;
/// Cells around a robot without a map \[m\].
const NO_MAP_CELL: f64 = 0.05;
/// The window on a large map follows once the robot is this part of its side
/// away from the middle.
const WINDOW_SLACK: f64 = 0.15;
/// Smallest window on a large map \[m\].
const LEAST_WINDOW: f64 = 30.0;

/// A ROS-style occupancy grid, row by row from the origin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OccupancyMap<'a> {
    /// Cells along x.
    pub width: usize,
    /// Cells along y.
    pub height: usize,
    /// Side of a cell \[m\].
    pub resolution: f64,
    /// Corner of the first cell.
    pub origin: Point2D,
    /// `-1` for unknown, otherwise the occupancy in percent.
    pub cells: &'a [i8],
}

/// Parameters of [`Navigator`]. The defaults are the ones measured against
/// Nav2 in `docs/nav2_parity.md`.
#[derive(Debug, Clone, PartialEq)]
pub struct NavigatorConfig {
    /// Radius of the robot \[m\]. Replaces the radius in `inflation`,
    /// `controller` and `monitor`.
    pub robot_radius: f64,
    /// Outline of a robot that is not round, x to the front and y to the left of
    /// the point it turns about. [`Footprint::from_nav2`] reads that of Nav2.
    /// Replaces `robot_radius` by that of the largest circle inside.
    pub footprint: Option<Footprint>,
    /// Close enough to a goal \[m\].
    pub goal_tolerance: f64,
    /// Inside `goal_tolerance` the robot goes on until it is this close \[m\],
    /// or comes no closer.
    pub goal_approach: f64,
    /// Close enough to a goal's heading, if it has one \[rad\].
    pub yaw_tolerance: f64,
    /// Time from sending a command to the base acting on it \[s\].
    pub command_delay: f64,
    /// Start from `command_delay` but correct it by how the speeds of the
    /// robot follow the commands.
    pub learn_command_delay: bool,
    /// Correct the poses given by laying each scan over the map. Localizers
    /// are often 10 cm off, which makes walls look like obstacles beside them.
    /// Where a scan does not fit the map, the pose is used as it is.
    pub align_to_map: bool,
    /// Without a scan for this long the robot stops \[s\].
    pub scan_timeout: f64,
    /// Update the global costmap and plan again this often \[s\].
    pub plan_period: f64,
    /// Side of the local costmap \[m\].
    pub local_size: f64,
    /// Of a map that is longer or wider than this, only a square of this side
    /// around the robot is kept at full detail \[m\]. Routes beyond it are
    /// planned from tile to tile. At least 30 m.
    pub map_window: f64,
    /// How to read the map.
    pub map: StaticLayerConfig,
    /// How scans enter both costmaps.
    pub obstacles: ObstacleLayerConfig,
    /// Inflation of both costmaps.
    pub inflation: InflationLayerConfig,
    /// The global planner.
    pub planner: CostmapPlannerConfig,
    /// When to change to another route.
    pub route: RouteKeeperConfig,
    /// The controller, with the limits of the robot; its `model_dt` is the
    /// control period.
    pub controller: DiffDriveMppiConfig,
    /// Finds moving obstacles.
    pub tracker: MovingObstacleTrackerConfig,
    /// Checks every command. Its period and limits are replaced by those of
    /// `controller`.
    pub monitor: EvasiveMonitorConfig,
    /// The controller may fail for this long before it counts \[s\].
    pub failure_tolerance: f64,
    /// The robot is stuck unless it comes this far \[m\]...
    pub progress_radius: f64,
    /// ...within this time \[s\].
    pub progress_time: f64,
    /// What to try when stuck, and how often.
    pub recovery: RecoverySequence,
    /// How recovery movements are driven. The turn to a goal's heading keeps
    /// to its speeds and time.
    pub recovery_motion: RecoveryMotionConfig,
    /// Yaw acceleration of the turn to a goal's heading \[rad/s^2\].
    pub turn_accel: f64,
}

impl Default for NavigatorConfig {
    fn default() -> Self {
        Self {
            robot_radius: 0.22,
            footprint: None,
            goal_tolerance: 0.25,
            goal_approach: 0.12,
            yaw_tolerance: 0.25,
            command_delay: 0.0,
            learn_command_delay: true,
            align_to_map: true,
            scan_timeout: 1.0,
            plan_period: 1.0,
            local_size: 3.0,
            map_window: 50.0,
            map: StaticLayerConfig::default(),
            obstacles: ObstacleLayerConfig::default(),
            inflation: InflationLayerConfig {
                inflation_radius: 0.7,
                cost_scaling_factor: 6.0,
                ..Default::default()
            },
            planner: CostmapPlannerConfig {
                cost_penalty: 10.0,
                ..Default::default()
            },
            route: RouteKeeperConfig::default(),
            // Gentler, and further from obstacles, than the controller alone.
            controller: DiffDriveMppiConfig {
                calm_az_max: 0.8,
                temperature: 3.0,
                smoothness_weight: 40.0,
                moving_smoothness_weight: 20.0,
                obstacle_weight: 20.0,
                path_weight: 1000.0,
                ..Default::default()
            },
            tracker: MovingObstacleTrackerConfig {
                map_margin: 0.15,
                ..Default::default()
            },
            monitor: EvasiveMonitorConfig::default(),
            failure_tolerance: 0.3,
            progress_radius: 0.5,
            progress_time: 10.0,
            recovery: RecoverySequence::default(),
            recovery_motion: RecoveryMotionConfig::default(),
            turn_accel: 0.5,
        }
    }
}

/// Where to go, in map coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Goal {
    pub position: Point2D,
    /// Heading to turn to on arrival \[rad\], if it matters.
    pub yaw: Option<f64>,
}

impl Goal {
    /// A place to reach with any heading.
    pub fn position(x: f64, y: f64) -> Self {
        Self {
            position: Point2D::new(x, y),
            yaw: None,
        }
    }

    /// A place to reach with this heading.
    pub fn pose(pose: Pose2D) -> Self {
        Self {
            position: Point2D::new(pose.x, pose.y),
            yaw: Some(pose.yaw),
        }
    }
}

/// One turn of a laser scanner. Merge the scans of several.
#[derive(Debug, Clone, PartialEq)]
pub struct Scan {
    /// Where the sensor was, in map coordinates.
    pub sensor: Pose2D,
    /// When \[s\], on the clock of [`RobotState::time`].
    pub time: f64,
    /// Points hit, in the sensor's frame.
    pub hits: Vec<Point2D>,
    /// Ends of the beams that hit nothing, in the sensor's frame.
    pub misses: Vec<Point2D>,
}

impl Scan {
    /// From ranges at equal angles, as in ROS's `LaserScan`: beams beyond
    /// `limits` (shortest and longest valid range) hit nothing, shorter and
    /// NaN ones are dropped.
    pub fn from_ranges(
        sensor: Pose2D,
        time: f64,
        angle_min: f64,
        angle_increment: f64,
        ranges: &[f64],
        limits: (f64, f64),
    ) -> Self {
        let (mut hits, mut misses) = (Vec::new(), Vec::new());
        for (i, &range) in ranges.iter().enumerate() {
            let (sin, cos) = (angle_min + i as f64 * angle_increment).sin_cos();
            if range > limits.1 {
                misses.push(Point2D::new(limits.1 * cos, limits.1 * sin));
            } else if range >= limits.0 {
                hits.push(Point2D::new(range * cos, range * sin));
            }
        }
        Self {
            sensor,
            time,
            hits,
            misses,
        }
    }
}

/// What the robot measures about itself.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RobotState {
    /// In map coordinates.
    pub pose: Pose2D,
    /// Forward speed \[m/s\].
    pub linear: f64,
    /// Yaw rate \[rad/s\].
    pub angular: f64,
    /// Present time \[s\], from any starting point.
    pub time: f64,
}

/// What a [`Navigator`] is doing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NavigationStatus {
    /// It has no goal.
    Idle,
    /// It stands still for lack of a recent scan or a valid state, and will
    /// go on when they come.
    WaitingForSensors,
    /// On the way.
    Driving,
    /// At the goal, turning to its heading.
    Turning,
    /// Stuck and trying this, or asked to by
    /// [`make_movement`](Navigator::make_movement).
    Recovering(Movement),
    /// It has reached the last goal, or done the movement.
    Reached,
    /// It has given up; [`Navigator::explain`] says why. A new goal starts
    /// afresh.
    Failed,
}

/// Answer of [`Navigator::update`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavigationUpdate {
    /// Forward speed to send \[m/s\].
    pub linear: f64,
    /// Yaw rate to send \[rad/s\].
    pub angular: f64,
    pub status: NavigationStatus,
    /// The planner ran in this update.
    pub planned: bool,
}

/// A place where the way may be shut, though the map does not show it. A
/// [`SpatialMemory`](memory::SpatialMemory) tells of them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Doubt {
    pub at: Point2D,
    /// How likely it is shut, from 0 to 1.
    pub chance: f64,
}

/// The last scan, in map coordinates.
#[derive(Debug, Clone)]
struct Seen {
    sensor: Pose2D,
    time: f64,
    /// Hits that belong into the costmaps.
    hits: Vec<Point2D>,
    misses: Vec<Point2D>,
    /// Hits that do not belong to a moving obstacle.
    fixed: Vec<Point2D>,
}

/// A map of which the global costmap shows only a part.
#[derive(Debug)]
struct LargeMap {
    source: Arc<dyn TileSource>,
    graph: RouteGraph,
    /// To the present goal.
    routes: Option<GoalRoutes>,
}

/// Takes a robot to its goals.
#[derive(Debug)]
pub struct Navigator {
    config: NavigatorConfig,
    global: LayeredCostmap,
    large: Option<LargeMap>,
    local: LayeredCostmap,
    planner: RouteKeeper,
    controller: DiffDriveMppi,
    tracker: MovingObstacleTracker,
    aligner: Option<MapAligner>,
    monitor: EvasiveMonitor,
    progress: ProgressChecker,
    recovery: RecoverySequence,
    status: NavigationStatus,
    goals: VecDeque<Goal>,
    path: Vec<Point2D>,
    scan: Option<Seen>,
    /// Commands the base has not acted on yet, oldest first.
    pending: VecDeque<(f64, f64)>,
    delay: CommandDelay,
    /// Where the robot was in the last update.
    pose: Option<Pose2D>,
    /// The last command.
    last: (f64, f64),
    /// Recovery movement under way.
    motion: Option<(Movement, RecoveryMotion)>,
    /// Where the last attempt to go back began.
    went_back: Option<Point2D>,
    /// Where routes to the present goal were given up.
    given_up: Vec<Point2D>,
    /// Places the robot came through lately, oldest first, without loops.
    trail: VecDeque<Point2D>,
    /// Places that may be shut, and whether the way to the present goal has been
    /// chosen with them in mind.
    doubts: (Vec<Doubt>, bool),
    replan: bool,
    last_plan: Option<f64>,
    /// When the way past what goes up and down was last timed, and whether
    /// the controller follows it instead of `path`.
    timed: (f64, bool),
    /// The way in time that it is on.
    kept: Option<KeptWay>,
    /// Waiting for such a way to open, the heading it starts with, and for
    /// how long so far \[s\].
    holding: Option<f64>,
    held_for: f64,
    /// Whether it has waited for something to leave the goal, when something last
    /// moved near there.
    goal_taken: GoalTaken,
    /// How long the controller has been failing \[s\].
    failing: f64,
    /// How long the robot has been standing although it has a path \[s\].
    standing: f64,
    /// When the turn to the goal's heading began.
    turning_since: Option<f64>,
    /// Closest the robot has come within `goal_tolerance`, and when.
    closest: Option<(f64, f64)>,
    /// Shortest way left so far \[m\], and how often the way has turned out to
    /// be shut since then.
    nearest: (f64, usize),
    zones: Zones,
    /// For a robot that is not round.
    shape: Option<Shape>,
    /// Speed allowed now by the zones \[m/s\].
    allowed: f64,
    /// Time that is not counted when looking for progress, as the robot has to go
    /// very slowly \[s\].
    slowed: f64,
    watch: explain::Watch,
    /// On ground in 3D, where that ends.
    edges: Option<terrain::Edges>,
    orders: orders::Orders,
    hand: Option<by_hand::Hand>,
    /// It was made [`without_map`](Navigator::without_map).
    no_map: bool,
    views: vacated::Views,
}

/// What is in the way at a goal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Taken {
    OnMap,
    Seen,
}

#[derive(Debug, Clone, Copy, Default)]
struct GoalTaken {
    waited: bool,
    moved: Option<f64>,
    moving_for: f64,
}

impl Navigator {
    /// Fails if a parameter is out of range or the map's size does not
    /// match its cells.
    pub fn new(config: NavigatorConfig, map: &OccupancyMap<'_>) -> RoboticsResult<Self> {
        let (width, height, origin) = (map.width, map.height, map.origin);
        if map.resolution * width.max(height) as f64 > config.map_window {
            let layout = TileLayout {
                width,
                height,
                resolution: map.resolution,
                origin_x: origin.x,
                origin_y: origin.y,
                tile: (TILE / map.resolution).round().clamp(1.0, 4096.0) as usize,
            };
            return Self::with_tiles(config, Arc::new(PackedMap::new(layout, map.cells)?));
        }
        let blank = Costmap2D::new(width, height, map.resolution, origin.x, origin.y, 0)?;
        let layer = || {
            StaticLayer::from_occupancy_with_config(width, height, map.cells, config.map.clone())
        };
        let mut known = LayeredCostmap::new(blank.clone());
        known.add_layer(layer()?)?;
        known.update_map(Pose2D::origin());
        let known = known.into_costmap();
        let mut global = LayeredCostmap::new(blank);
        global.add_layer(layer()?)?;
        Self::assemble(config, global, None, &known)
    }

    /// For a robot that has no map, or does not know where it is on it: poses and scans are by the
    /// odometry. It takes no goals and no paths, but somebody can [drive it by
    /// hand](Self::drive_by_hand) and it can [make a movement](Self::make_movement), without
    /// running into what it sees.
    pub fn without_map(config: NavigatorConfig) -> RoboticsResult<Self> {
        let map = OccupancyMap {
            width: 2,
            height: 2,
            resolution: NO_MAP_CELL,
            origin: Point2D::new(0.0, 0.0),
            cells: &[-1; 4],
        };
        let config = NavigatorConfig {
            align_to_map: false,
            ..config
        };
        let mut navigator = Self::new(config, &map)?;
        navigator.no_map = true;
        Ok(navigator)
    }

    /// Drive on a map cut into tiles, of which only those near the robot are
    /// read while driving. [`TileFiles`](tiles::TileFiles)
    /// leaves them on disk. All of them are gone through once here, to learn
    /// the ways through the map.
    pub fn with_tiles(
        mut config: NavigatorConfig,
        source: Arc<dyn TileSource>,
    ) -> RoboticsResult<Self> {
        if !(config.map_window.is_finite() && config.map_window >= LEAST_WINDOW) {
            return Err(invalid("map_window must be finite and at least 30 m"));
        }
        config.settle_footprint()?;
        // The graph must keep the same distance from obstacles.
        config.inflation.inscribed_radius = config.robot_radius;
        let layout = *source.layout();
        let side = (config.map_window / layout.resolution).round() as usize;
        let window = Costmap2D::new(
            side,
            side,
            layout.resolution,
            layout.origin_x,
            layout.origin_y,
            NO_INFORMATION,
        )?;
        let graph = RouteGraph::new(
            source.clone(),
            config.map.clone(),
            config.inflation.clone(),
            config.planner.clone(),
        )?;
        let known = known_part(&source, &config.map, &window)?;
        let mut global = LayeredCostmap::new(window)
            .with_rolling_window(true)
            .with_rolling_slack(WINDOW_SLACK * config.map_window);
        global.add_layer(TiledLayer::new(source.clone(), config.map.clone()))?;
        let large = LargeMap {
            source,
            graph,
            routes: None,
        };
        Self::assemble(config, global, Some(large), &known)
    }

    /// `global` has the map as its only layer yet, and `known` shows the same
    /// part of it without inflation.
    fn assemble(
        mut config: NavigatorConfig,
        mut global: LayeredCostmap,
        large: Option<LargeMap>,
        known: &Costmap2D,
    ) -> RoboticsResult<Self> {
        config.settle_footprint()?;
        let period = config.controller.model_dt;
        for (name, value) in [
            ("robot_radius", config.robot_radius),
            ("goal_tolerance", config.goal_tolerance),
            ("turn_accel", config.turn_accel),
            ("yaw_tolerance", config.yaw_tolerance),
            ("scan_timeout", config.scan_timeout),
            ("plan_period", config.plan_period),
            ("local_size", config.local_size),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(invalid(&format!("{name} must be positive and finite")));
            }
        }
        for (name, value) in [
            ("command_delay", config.command_delay),
            ("goal_approach", config.goal_approach),
            ("failure_tolerance", config.failure_tolerance),
        ] {
            if !(value.is_finite() && value >= 0.0) {
                return Err(invalid(&format!("{name} must be finite and not negative")));
            }
        }
        config.inflation.inscribed_radius = config.robot_radius;
        config.controller.robot_radius = config.robot_radius;
        let c = &config.controller;
        config.monitor = EvasiveMonitorConfig {
            fixed: CollisionMonitorConfig {
                robot_radius: config.robot_radius,
                ..config.monitor.fixed
            },
            horizon: config.monitor.horizon,
            dt: period,
            vx_max: c.vx_max,
            vx_min: c.vx_min,
            wz_max: c.wz_max,
            ax_max: c.ax_max,
            az_max: c.az_max,
        };
        if config.footprint.is_some() {
            let least = &mut config.monitor.fixed.min_points;
            *least = (*least).min(shape::FEW_POINTS);
        }
        // Checked now, since a later failure would strand the robot.
        RecoveryMotion::new(
            config.recovery_motion,
            Movement::Wait(0.0),
            Pose2D::origin(),
        )?;

        let shape = Shape::new(&config, known.resolution())?;
        let mut controller = DiffDriveMppi::new(config.controller.clone())?;
        let mut monitor = EvasiveMonitor::new(config.monitor)?;
        if shape.is_some() {
            controller.set_outline(config.corners());
            monitor = monitor.with_outline(config.corners())?;
        }
        let tracker = MovingObstacleTracker::new(config.tracker.clone(), &grid(known)?)?;
        let aligner = match config.align_to_map {
            true => Some(MapAligner::new(&grid(known)?)),
            false => None,
        };
        global.add_layer(ObstacleLayer::new(config.obstacles.clone()))?;
        global.add_layer(StuckPlaces::new(config.robot_radius))?;
        global.add_layer(BusyLines::default())?;
        global.add_layer(InflationLayer::new(config.inflation.clone())?)?;
        global.add_layer(ZoneLayer::new(config.inflation.clone()))?;
        let side = (config.local_size / known.resolution()).round().max(1.0) as usize;
        let mut local = LayeredCostmap::new(Costmap2D::new(
            side,
            side,
            known.resolution(),
            known.origin_x(),
            known.origin_y(),
            0,
        )?)
        .with_rolling_window(true);
        local.add_layer(ObstacleLayer::new(config.obstacles.clone()))?;
        local.add_layer(InflationLayer::new(config.inflation.clone())?)?;
        local.add_layer(ZoneLayer::new(config.inflation.clone()))?;

        let limits = (config.controller.ax_max, config.controller.az_max);
        let delay = CommandDelay::new(period, limits, config.command_delay)?;
        Ok(Self {
            global,
            large,
            local,
            planner: RouteKeeper::new(CostmapPlanner::new(config.planner.clone())?, config.route)?,
            controller,
            tracker,
            aligner,
            monitor,
            shape,
            progress: ProgressChecker::new(config.progress_radius, config.progress_time)?,
            recovery: config.recovery.clone(),
            status: NavigationStatus::Idle,
            goals: VecDeque::new(),
            path: Vec::new(),
            scan: None,
            pending: delay.pending().collect(),
            delay,
            pose: None,
            last: (0.0, 0.0),
            motion: None,
            went_back: None,
            given_up: Vec::new(),
            doubts: (Vec::new(), false),
            trail: VecDeque::new(),
            replan: false,
            last_plan: None,
            timed: (f64::NEG_INFINITY, false),
            kept: None,
            holding: None,
            held_for: 0.0,
            goal_taken: GoalTaken::default(),
            failing: 0.0,
            standing: 0.0,
            turning_since: None,
            closest: None,
            nearest: (f64::INFINITY, 0),
            zones: Zones::new(),
            allowed: f64::INFINITY,
            slowed: 0.0,
            watch: explain::Watch::default(),
            edges: None,
            orders: orders::Orders::default(),
            hand: None,
            no_map: false,
            views: vacated::Views::default(),
            config,
        })
    }

    /// Drive to `goal`, dropping any earlier ones. The robot need not stop
    /// first.
    pub fn set_goal(&mut self, goal: Goal) -> RoboticsResult<()> {
        self.set_goals([goal])
    }

    /// Visit these goals in turn. Fails, leaving everything as it was, if
    /// there are none or one is not on the map.
    pub fn set_goals(&mut self, goals: impl IntoIterator<Item = Goal>) -> RoboticsResult<()> {
        let goals: VecDeque<Goal> = goals.into_iter().collect();
        let on_map = |g: &Goal| self.is_on_map(g);
        if goals.is_empty() {
            return Err(invalid("there is no goal"));
        }
        if self.no_map {
            return Err(invalid("a goal needs a map, and there is none"));
        }
        if let Some(g) = goals.iter().find(|g| !on_map(g)) {
            let (cells, resolution, x, y) = match &self.large {
                Some(large) => {
                    let l = large.source.layout();
                    ((l.width, l.height), l.resolution, l.origin_x, l.origin_y)
                }
                None => {
                    let m = self.global.costmap();
                    (
                        (m.width(), m.height()),
                        m.resolution(),
                        m.origin_x(),
                        m.origin_y(),
                    )
                }
            };
            return Err(invalid(&format!(
                "every goal must be a finite pose on the map: ({:.2}, {:.2}) is not, the map goes from ({x:.2}, {y:.2}) to ({:.2}, {:.2})",
                g.position.x,
                g.position.y,
                x + cells.0 as f64 * resolution,
                y + cells.1 as f64 * resolution
            )));
        }
        self.goals = goals;
        self.begin_goal();
        Ok(())
    }

    fn is_on_map(&self, g: &Goal) -> bool {
        let (x, y) = (g.position.x, g.position.y);
        let inside = match &self.large {
            Some(large) => {
                let l = large.source.layout();
                let within = |v: f64, from: f64, cells: usize| {
                    v >= from && v < from + cells as f64 * l.resolution
                };
                within(x, l.origin_x, l.width) && within(y, l.origin_y, l.height)
            }
            None => self.global.costmap().cost_at_world(x, y).is_some(),
        };
        inside && !self.no_map && g.yaw.map_or(true, f64::is_finite)
    }

    /// For a robot without a localizer: by how much the odometry has gone wrong since
    /// the last time, according to the scans. What was at `p` on the map is at `c` + `p`
    /// turned by `c.yaw`, and the poses that are given from now on have to be corrected
    /// so. Asked after each scan it follows the robot for any distance, while otherwise
    /// a pose is corrected by half a metre at most.
    ///
    /// `None` if the last scan did not fit the map, or
    /// [`align_to_map`](NavigatorConfig::align_to_map) is not set.
    pub fn take_correction(&mut self) -> Option<Pose2D> {
        let aligner = self.aligner.as_mut()?;
        aligner.fits().then(|| aligner.take())
    }

    /// From the next goal on, take another way instead of one that may be shut, if that
    /// is expected to be quicker: a sure way of 30 m rather than one of 20 m that is
    /// shut half of the time and would have to be gone back. They replace those from
    /// before.
    pub fn set_doubts(&mut self, doubts: Vec<Doubt>) {
        let sound = |d: &Doubt| d.at.x.is_finite() && d.at.y.is_finite() && d.chance > 0.0;
        self.doubts.0 = doubts;
        self.doubts.0.retain(sound);
    }

    /// Forget the goals; the next commands are zero.
    pub fn cancel(&mut self) {
        self.finish(NavigationStatus::Idle);
    }

    /// Take in a scan. Points that are not finite are ignored, as is a scan
    /// whose sensor pose is not.
    pub fn observe_scan(&mut self, scan: &Scan) {
        let mut s = scan.sensor;
        if ![s.x, s.y, s.yaw, scan.time].iter().all(|v| v.is_finite()) {
            return;
        }
        let mut fits = false;
        if let Some(aligner) = &mut self.aligner {
            s = aligner.observe(s, &scan.hits);
            fits = aligner.fits();
        }
        if self.status != NavigationStatus::Failed {
            self.watch.scan(scan, fits.then_some(s.yaw));
        }
        let (sin, cos) = s.yaw.sin_cos();
        let to_map = |points: &[Point2D]| -> Vec<Point2D> {
            points
                .iter()
                .filter(|p| p.x.is_finite() && p.y.is_finite())
                .map(|p| Point2D::new(s.x + cos * p.x - sin * p.y, s.y + sin * p.x + cos * p.y))
                .collect()
        };
        let (hits, misses) = (to_map(&scan.hits), to_map(&scan.misses));
        self.tracker
            .set_robot(Point2D::new(s.x, s.y), self.config.robot_radius);
        self.tracker.update_scan(&hits, scan.time);
        if self.hand.is_some() || self.no_map {
            self.views.add(s, scan.time, &hits, &misses);
        }
        let moving = self.moving_obstacles(scan.time);
        // What goes up and down will be elsewhere when the robot gets there.
        let mut shuttling = moving.clone();
        shuttling.retain(|o| o.turns.is_some());
        let mut seen = Seen {
            sensor: s,
            time: scan.time,
            fixed: fixed_points(&hits, &moving, MOVING_MARGIN),
            hits: fixed_points(&hits, &shuttling, MOVING_MARGIN),
            misses,
        };
        if let Some(edges) = &self.edges {
            seen.fixed.extend(edges.near(s));
        }
        self.show_walls_in_zones();
        mark(&mut self.local, &seen, s);
        self.see_corners();
        self.scan = Some(seen);
    }

    /// The command for the next period. Call it every [`period`](Self::period)
    /// seconds and send what it returns, zeros included.
    pub fn update(&mut self, state: &RobotState) -> NavigationUpdate {
        let mut planned = false;
        let mut state = *state;
        if self.status != NavigationStatus::Failed {
            // After that it stays as it was.
            self.watch.state(&state, self.last);
        }
        if let Some(aligner) = &mut self.aligner {
            state.pose = aligner.update(state.pose, (state.linear, state.angular), state.time);
        }
        self.pose = Some(state.pose);
        let state = &state;
        self.record(state.pose);
        if self.config.learn_command_delay {
            self.delay.observe(state.linear, state.angular, state.time);
            self.pending = self.delay.pending().collect();
        }
        let by_hand = self.hand.is_some();
        let idle = self.goals.is_empty() && !self.is_moving_as_told() && !by_hand;
        let command = if idle || !self.may_go_on_by_hand(state.time) {
            (0.0, 0.0)
        } else if !self.sensors_ready(state) {
            self.status = NavigationStatus::WaitingForSensors;
            if state.pose.x.is_finite() && state.pose.y.is_finite() {
                self.restart_progress(state.pose, state.time);
            }
            (0.0, 0.0)
        } else if by_hand {
            self.slow_down(state.pose);
            self.go_by_hand(state)
        } else if self.is_moving_as_told() {
            self.slow_down(state.pose);
            let wanted = self.move_as_told(state);
            let wanted = self.keep_to_limit(wanted);
            let command = self.limit(wanted, state);
            self.watch.command(wanted, command);
            command
        } else {
            self.arrive(state);
            match self.goals.front().copied() {
                Some(goal) => {
                    self.slow_down(state.pose);
                    let wanted = self.pursue(goal, state, &mut planned);
                    let wanted = self.keep_to_limit(wanted);
                    let command = self.limit(wanted, state);
                    self.watch.command(wanted, command);
                    command
                }
                None => (0.0, 0.0),
            }
        };
        self.last = command;
        self.pending.push_back(command);
        self.pending.pop_front();
        self.delay.sent(command.0, command.1);
        NavigationUpdate {
            linear: command.0,
            angular: command.1,
            status: self.status,
            planned,
        }
    }

    /// Time between calls of [`update`](Self::update) \[s\].
    pub fn period(&self) -> f64 {
        self.config.controller.model_dt
    }

    /// The configuration in use.
    pub fn config(&self) -> &NavigatorConfig {
        &self.config
    }

    /// What it was doing at the last update.
    pub fn status(&self) -> NavigationStatus {
        self.status
    }

    /// Goals left, the present one first.
    pub fn goals(&self) -> impl Iterator<Item = &Goal> {
        self.goals.iter()
    }

    /// The path being followed; empty if there is none.
    pub fn path(&self) -> &[Point2D] {
        &self.path
    }

    /// Recovery actions taken since the present goal was set, not counting
    /// the first clearing of the costmaps.
    pub fn recoveries(&self) -> usize {
        self.recovery.recoveries()
    }

    /// Time from sending a command to the base acting on it, as set or as
    /// learned so far \[s\].
    pub fn command_delay(&self) -> f64 {
        self.delay.delay()
    }

    /// Where the robot was in the last [`update`](Self::update), corrected if
    /// [`align_to_map`](NavigatorConfig::align_to_map) is set. `None` before
    /// the first.
    pub fn pose(&self) -> Option<Pose2D> {
        self.pose
    }

    /// The last scan as it came, before any correction of its pose. After
    /// giving up, the last one before that.
    pub fn last_scan(&self) -> Option<&Scan> {
        self.watch.last_scan()
    }

    /// Obstacles that are on the move at `time`.
    pub fn moving_obstacles(&self, time: f64) -> Vec<MovingObstacle> {
        let mut moving = self.tracker.obstacles(time);
        if self.hand.is_some() || self.no_map {
            // Whoever steers is not to be stopped for a wall that only seems to come.
            moving.retain(|o| self.views.has_moved(o, time));
        }
        moving
    }

    /// Map and observed obstacles, used for planning. Of a large map only the
    /// part around the robot.
    pub fn global_costmap(&self) -> &Costmap2D {
        self.global.costmap()
    }

    /// Observed obstacles around the robot, used for control.
    pub fn local_costmap(&self) -> &Costmap2D {
        self.local.costmap()
    }

    /// Add a place to the trail, or cut off what came after an earlier visit.
    fn record(&mut self, pose: Pose2D) {
        if !(pose.x.is_finite() && pose.y.is_finite()) {
            return;
        }
        let away = |p: &Point2D| (p.x - pose.x).hypot(p.y - pose.y);
        if let Some(k) = self
            .trail
            .iter()
            .position(|p| away(p) < 0.8 * TRAIL_SPACING)
        {
            self.trail.truncate(k + 1);
            return;
        }
        let gone = self.trail.back().map_or(f64::INFINITY, away);
        if gone > 5.0 * TRAIL_SPACING {
            // The start, or a jump of the localization.
            self.trail.clear();
        }
        if gone >= TRAIL_SPACING {
            self.trail.push_back(Point2D::new(pose.x, pose.y));
            if self.trail.len() > TRAIL_LENGTH {
                self.trail.pop_front();
            }
        }
    }

    fn sensors_ready(&self, state: &RobotState) -> bool {
        let p = state.pose;
        [p.x, p.y, p.yaw, state.linear, state.angular, state.time]
            .iter()
            .all(|v| v.is_finite())
            && self
                .scan
                .as_ref()
                .is_some_and(|s| (state.time - s.time).abs() <= self.config.scan_timeout)
    }

    fn begin_goal(&mut self) {
        self.orders = orders::Orders::default();
        self.hand = None;
        self.watch.begin(self.goals.front().copied());
        self.recovery.reset();
        self.nearest = (f64::INFINITY, 0);
        self.forget_stuck_places();
        if let Some(shape) = &mut self.shape {
            shape.seen.clear();
            shape.stuck = None;
        }
        self.given_up.clear();
        self.doubts.1 = false;
        self.motion = None;
        self.went_back = None;
        self.turning_since = None;
        self.closest = None;
        self.holding = None;
        self.kept = None;
        self.held_for = 0.0;
        self.goal_taken = GoalTaken::default();
        self.failing = 0.0;
        self.standing = 0.0;
        self.path.clear();
        self.forget_stretches();
        self.replan = true;
        self.status = NavigationStatus::Driving;
        self.progress = self.new_progress();
    }

    /// A checker that starts counting at its first pose.
    fn new_progress(&self) -> ProgressChecker {
        ProgressChecker::new(self.config.progress_radius, self.config.progress_time)
            .unwrap_or(self.progress)
    }

    fn restart_progress(&mut self, pose: Pose2D, time: f64) {
        self.progress.restart(pose, time - self.slowed);
    }

    /// Look up how fast the robot may go.
    fn slow_down(&mut self, pose: Pose2D) {
        self.allowed = self.zone_limit(pose);
        // Half of this would be too slow to count as progress.
        let least = 2.0 * self.config.progress_radius / self.config.progress_time;
        self.slowed += self.period() * (1.0 - (self.allowed / least).min(1.0));
    }

    /// Slower on the same arc, if a zone asks for it.
    fn keep_to_limit(&self, (v, w): (f64, f64)) -> (f64, f64) {
        let brake = self.config.controller.ax_max * self.period();
        let most = self.allowed.max(self.last.0.abs() - brake);
        if v.abs() <= most {
            return (v, w);
        }
        let share = most / v.abs();
        (v * share, w * share)
    }

    fn finish(&mut self, status: NavigationStatus) {
        self.goals.clear();
        self.orders.drop_all();
        self.hand = None;
        self.path.clear();
        self.forget_stretches();
        self.motion = None;
        self.turning_since = None;
        self.controller.reset();
        self.planner.reset();
        self.status = status;
    }

    /// Tick off the goals the robot is at.
    fn arrive(&mut self, state: &RobotState) {
        if !self.is_on_last_stretch(state.pose) {
            return;
        }
        while let Some(goal) = self.goals.front().copied() {
            let distance = (state.pose.x - goal.position.x).hypot(state.pose.y - goal.position.y);
            // Once there, a turn on the spot must not be broken off.
            if self.turning_since.is_none() && !self.is_close(distance, state.time) {
                return;
            }
            if let Some(yaw) = goal.yaw {
                let error = self.yaw_error(yaw, state).abs();
                let slow = self.last.1.abs() <= TURN_END.0 || error <= TURN_END.1;
                let still_turning = self.turning_since.is_some() && !slow;
                if error > self.config.yaw_tolerance || still_turning {
                    if self.turning_since.is_none() && self.turn_error(yaw, state).is_none() {
                        // There is no room here; the path arrives with the heading.
                        return;
                    }
                    self.motion = None;
                    let since = *self.turning_since.get_or_insert(state.time);
                    if state.time - since > self.config.recovery_motion.time_allowance {
                        self.watch.turn_failed();
                        self.finish(NavigationStatus::Failed);
                    }
                    return;
                }
            }
            if self.goals.len() == 1 {
                self.finish(NavigationStatus::Reached);
            } else {
                self.goals.pop_front();
                self.begin_goal();
            }
        }
    }

    /// Whether the robot is within the tolerance and as near as it gets.
    fn is_close(&mut self, distance: f64, time: f64) -> bool {
        let tolerance = self.config.goal_tolerance;
        let Some((least, since)) = self.closest else {
            if distance <= tolerance {
                self.closest = Some((distance, time));
            }
            return distance <= self.config.goal_approach.min(tolerance);
        };
        if distance < least - APPROACH_STEP {
            self.closest = Some((distance, time));
        }
        // Pushed out again it need not return: it has been there.
        distance <= self.config.goal_approach
            || distance > least + APPROACH_STEP
            || time - since > APPROACH_PATIENCE
    }

    /// Angle left to turn once the commands under way have taken effect.
    fn yaw_error(&self, yaw: f64, state: &RobotState) -> f64 {
        let coming: f64 = self.pending.iter().map(|c| c.1 * self.period()).sum();
        normalize_angle(yaw - state.pose.yaw - coming)
    }

    /// The command that serves `goal` best, before the collision check.
    fn pursue(&mut self, goal: Goal, state: &RobotState, planned: &mut bool) -> (f64, f64) {
        if let (Some(yaw), Some(_)) = (goal.yaw, self.turning_since) {
            self.status = NavigationStatus::Turning;
            let error = self.turn_error(yaw, state);
            let error = error.unwrap_or_else(|| self.yaw_error(yaw, state));
            let (slowest, fastest) = self.config.recovery_motion.spin_speed;
            let accel = self.config.turn_accel;
            let wanted = (2.0 * accel * error.abs())
                .sqrt()
                .min(fastest)
                .max(0.5 * slowest);
            // From the last command on, within the acceleration.
            let last = self.last.1;
            let step = accel * self.period();
            let turn = (wanted * error.signum()).clamp(last - step, last + step);
            // Come to a stop as gently.
            let last = self.last.0;
            let step = STOP_DECEL * self.period();
            return (last - last.clamp(-step, step), turn);
        }

        let (pose, time) = (state.pose, state.time);
        let mut failed = false;
        // Half a period of slack, for a caller's clock that jitters.
        let due = self.config.plan_period - 0.5 * self.period();
        if self.last_plan.map_or(true, |t| time - t >= due) {
            self.last_plan = Some(time);
            self.mark_global(pose);
            self.replan = true;
        }
        if self.replan && self.motion.is_none() {
            self.replan = false;
            *planned = true;
            if !self.doubts.1 && !self.is_following() {
                self.doubts.1 = true;
                self.weigh_doubts(goal.position, pose);
            }
            failed = !self.plan(goal.position, pose, time);
            if failed && self.forget_stuck_places() {
                // The only way may be through one of them after all.
                self.global.update_map(pose);
                failed = !self.plan(goal.position, pose, time);
            }
            if failed {
                self.nearest.1 += 1;
                // The recovery may clear it.
                if let Some(costs) = self.global.layer::<ObstacleLayer>().and_then(|l| l.costs()) {
                    let map = self.global.costmap();
                    self.watch.shut((map.origin_x(), map.origin_y()), costs);
                }
            }
        }

        // Something goes up and down here: not a place to rest, but one where
        // the way will be open in a moment.
        let in_its_way = self.is_in_the_way(pose, time);
        if in_its_way && matches!(self.motion, Some((Movement::Wait(_), _))) {
            self.motion = None;
            self.restart_progress(pose, time);
        }

        let near_goal = |o: &MovingObstacle| distance(o.at(0.0), goal.position) < MAY_GO_ON.0;
        if self.tracker.obstacles(time).iter().any(near_goal) {
            // For a moment that may be another side of something coming into view.
            self.goal_taken.moving_for += self.period();
            if self.goal_taken.moving_for > MAY_GO_ON.2 {
                self.goal_taken.moved = Some(time);
            }
        } else {
            self.goal_taken.moving_for = 0.0;
        }
        let waiting = matches!(self.motion, Some((Movement::Wait(_), _)));
        if waiting && self.goal_taken.waited && self.last_plan == Some(time) {
            // No longer than it takes.
            if self.what_takes(goal.position).is_none() {
                self.motion = None;
                self.replan = true;
                self.restart_progress(pose, time);
            }
        }

        let mut command = (0.0, 0.0);
        let mut hemmed_in = false;
        if let Some((movement, mut motion)) = self.motion.take() {
            let status = self.step_motion(movement, &mut motion, pose);
            if let MotionStatus::Running(linear, angular) = status {
                command = (linear, angular);
                self.motion = Some((movement, motion));
            }
        } else {
            if *planned || time - self.timed.0 >= CROSSING.0 {
                self.time_crossing(pose, time);
            }
            if let Some(heading) = self.holding {
                command = self.face(heading, state);
                self.held_for += self.period();
                if self.held_for < LONGEST_WAIT {
                    self.restart_progress(pose, time);
                }
                self.failing = 0.0;
            } else if let Some(turn) = self.line_up(state) {
                command = turn;
                self.failing = 0.0;
            } else if let Some(c) = self.control(state) {
                command = match self.is_last_stretch() {
                    true => self.approach(c, goal.position, state),
                    false => c,
                };
                self.failing = 0.0;
            } else {
                self.failing += self.period();
                failed |= self.failing > self.config.failure_tolerance;
            }
            match self.progress.update(pose, time - self.slowed) {
                Progress::Moved => {
                    // Seen from the other side, what shuts the way may look
                    // open again. Do not go round it for ever.
                    if self.nearest.1 < SHUT.1 {
                        self.goal_taken.waited = false;
                        self.recovery.progressed();
                    }
                    self.held_for = 0.0;
                }
                Progress::Waiting => {}
                Progress::Stuck => failed = true,
            }
            // The last command, since the collision check may have stopped it.
            if self.holding.is_none() && self.last.0.abs() < STILL.0 && self.last.1.abs() < STILL.1
            {
                self.standing += self.period();
            } else {
                self.standing = 0.0;
            }
            hemmed_in = !in_its_way && self.standing > HEMMED_IN.0 && self.is_hemmed_in(pose);
        }

        if self.is_following() {
            // Whoever gave the path is to decide what to do if it does not work.
            if !self.gets_on(pose, time) {
                self.give_up_path(pose);
                return (0.0, 0.0);
            }
        } else if failed || hemmed_in {
            command = (0.0, 0.0);
            if !self.recover(state, hemmed_in) {
                return command;
            }
        } else if self.motion.is_some() {
            self.restart_progress(pose, time);
            self.replan = true;
        }
        self.status = match self.motion {
            Some((movement, _)) => NavigationStatus::Recovering(movement),
            None => NavigationStatus::Driving,
        };
        command
    }

    /// The next command of a movement, as far as there is room for it.
    fn step_motion(
        &self,
        movement: Movement,
        motion: &mut RecoveryMotion,
        pose: Pose2D,
    ) -> MotionStatus {
        let map = self.local.costmap();
        let fixed = self.scan.as_ref().map_or(&[][..], |s| &s.fixed);
        let touching = self.monitor.is_touching(pose, fixed);
        // Without a trail it is as any other drive back, unless it is in a tight
        // place already.
        let here = map.cost_at_world(pose.x, pose.y);
        let tight = touching || here.is_some_and(|c| c >= INSCRIBED_INFLATED_OBSTACLE);
        let retracing = match movement {
            Movement::Retrace(_) => motion.knows_the_way() || tight,
            // Away from something is what others ask for, too.
            _ => tight && self.is_moving_as_told(),
        };
        motion.update(pose, self.config.controller.model_dt, |p| {
            if !retracing && !self.corners_fit(p) {
                return false;
            }
            // Turning on the spot is safe for a round robot with room.
            let turning = (p.x, p.y) == (pose.x, pose.y);
            // It got here this way, however tight the map says it is;
            // the monitor keeps it from coming closer to anything.
            let limit = if retracing {
                LETHAL_OBSTACLE
            } else {
                INSCRIBED_INFLATED_OBSTACLE
            };
            (turning && (retracing || !touching))
                || (!turning && map.cost_at_world(p.x, p.y).is_some_and(|c| c < limit))
        })
    }

    /// Enter the last scan into the global costmap.
    fn mark_global(&mut self, pose: Pose2D) {
        let Some(seen) = &self.scan else {
            return;
        };
        let room = self.reach() + BUSY_COST.1;
        if let Some(layer) = self.global.layer_mut::<BusyLines>() {
            layer.lines.clear();
            let lines = self.tracker.lines();
            layer.lines.extend(lines.map(|(a, b, r)| (a, b, r + room)));
        }
        let corner = |map: &Costmap2D| (map.origin_x(), map.origin_y());
        let before = corner(self.global.costmap());
        mark(&mut self.global, seen, pose);
        if let Some(large) = &self.large {
            if corner(self.global.costmap()) != before {
                let map = known_part(&large.source, &self.config.map, self.global.costmap());
                if let Some(grid) = map.as_ref().ok().and_then(|m| grid(m).ok()) {
                    self.tracker.set_static_map(&grid);
                    if let Some(aligner) = &mut self.aligner {
                        aligner.set_map(&grid);
                    }
                }
            }
        }
    }

    /// Find a path; false if there is none.
    fn plan(&mut self, goal: Point2D, pose: Pose2D, time: f64) -> bool {
        if self.is_following() {
            return self.follow_given(pose);
        }
        let here = Point2D::new(pose.x, pose.y);
        let out = self.way_out(here);
        let start = out.unwrap_or(here);
        let with_corners = self.shape.is_some();
        let plan = with_corners.then(|| self.plan_with_corners(goal, pose, out, time));
        let map = self.global.costmap();
        let plan = match &mut self.large {
            _ if plan.is_some() => plan.unwrap_or_else(|| Err(invalid(""))),
            None => self.planner.plan(map, start, goal, time),
            Some(large) => {
                if large.routes.as_ref().map_or(true, |r| r.goal() != goal) {
                    large.routes = large.graph.routes_to(goal).ok();
                }
                let Some(routes) = &large.routes else {
                    return false;
                };
                // Farther in than obstacles beyond the edge would reach.
                let margin = self.config.inflation.inflation_radius + 2.0 * map.resolution();
                self.planner
                    .plan_beyond(map, start, &large.graph, routes, margin, time)
            }
        };
        let plan = plan.map(|mut path| {
            if out.is_some() {
                // Not found by a planner, but by looking along it.
                path.points.insert(0, here);
            }
            path
        });
        if let Some(p) = self.planner.given_up() {
            // A narrow gap may look closed from near and open from afar. Do
            // not go to and fro for it.
            let same = |q: &Point2D| (q.x - p.x).hypot(q.y - p.y) < SAME_PLACE;
            if self.given_up.iter().any(same) {
                self.avoid_place(Pose2D::new(p.x, p.y, 0.0));
            } else {
                self.given_up.push(p);
            }
        }
        match plan {
            Ok(path) if path.points.len() >= 2 => {
                let before = std::mem::replace(&mut self.path, path.points);
                if !self.follow_stretch() {
                    self.path = before;
                    return false;
                }
                let left = self.path.windows(2);
                let left: f64 = left.map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y)).sum();
                if left < self.nearest.0 - SHUT.0 {
                    self.nearest = (left, 0);
                }
                true
            }
            _ => false,
        }
    }

    /// Where the path crosses the line of something that goes up and down,
    /// find out when to go: the controller gets a path that ends where the
    /// robot has to wait, or `holding` is set if that is here.
    fn time_crossing(&mut self, pose: Pose2D, time: f64) {
        self.holding = None;
        let _ = self
            .controller
            .set_moving_margin(self.config.controller.moving_margin);
        let followed = std::mem::replace(&mut self.timed, (time, false)).1;
        if !self.is_plain() {
            self.kept = None;
            return;
        }
        if let Some((way, step)) = self.timed_way(pose, time) {
            let same = |p: &Pose2D, q: &Pose2D| (p.x, p.y) == (q.x, q.y);
            let long = (PAUSE / step).ceil() as usize;
            let pause = way
                .windows(long + 1)
                .position(|w| w.iter().all(|p| same(p, &w[0])));
            // At first the step may be too short to matter.
            if pause.is_some_and(|k| k as f64 * step <= SHORT_STEP) {
                // Face the way it will go already.
                let k = pause.unwrap_or(0);
                let onward = way[k..].iter().find(|p| !same(p, &way[k]));
                self.holding = Some(onward.map_or(pose.yaw, |p| p.yaw));
                self.timed.1 = true;
                return;
            }
            let end = pause.map_or(way.len(), |k| k + 1);
            let mut points = vec![Point2D::new(pose.x, pose.y)];
            points.extend((1..end).map(|k| {
                let (a, b, c) = (way[k - 1], way[k], way[(k + 1).min(end - 1)]);
                Point2D::new((a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0)
            }));
            if pause.is_none() {
                let last = way[way.len() - 1];
                let last = self.nearest_on_path(Point2D::new(last.x, last.y));
                points.extend(self.path[last..].iter().skip(1));
            }
            if self.controller.set_path(&points).is_ok() {
                let _ = self.controller.set_moving_margin(CROSSING_ROOM);
                self.timed.1 = true;
                return;
            }
        }
        if followed && self.path.len() >= 2 {
            // It has been a path before.
            let _ = self.controller.set_path(&self.path);
        }
    }

    /// Whether the robot is where something goes up and down just now.
    fn is_in_the_way(&self, pose: Pose2D, time: f64) -> bool {
        let here = Point2D::new(pose.x, pose.y);
        let moving = self.tracker.obstacles(time);
        let room = self.reach() + BUSY_COST.1;
        moving.iter().any(|o| passes_by(o, here, room))
    }

    /// Stop and turn to `heading`.
    fn face(&self, heading: f64, state: &RobotState) -> (f64, f64) {
        // Without room it stays as it is.
        self.face_by(self.turn_error(heading, state).unwrap_or(0.0), FACING.3)
    }

    /// Stop and turn by `error`, until it is no more than `enough`.
    fn face_by(&self, error: f64, enough: f64) -> (f64, f64) {
        let (gain, fastest, accel, _) = FACING;
        let wanted = if error.abs() > enough {
            (gain * error).clamp(-fastest, fastest)
        } else {
            0.0
        };
        let (v, w) = self.last;
        let step = accel * self.period();
        let slower = STOP_DECEL * self.period();
        (
            v - v.clamp(-slower, slower),
            wanted.clamp(w - step, w + step),
        )
    }

    fn nearest_on_path(&self, p: Point2D) -> usize {
        let away = |q: &Point2D| (q.x - p.x).hypot(q.y - p.y);
        (0..self.path.len())
            .min_by(|&i, &j| away(&self.path[i]).total_cmp(&away(&self.path[j])))
            .unwrap_or(0)
    }

    /// The way past everything that goes up and down across the next stretch
    /// of the path, step by step. `None` if there is nothing or no way.
    fn timed_way(&mut self, pose: Pose2D, time: f64) -> Option<(Vec<Pose2D>, f64)> {
        let kept = self.kept.take();
        let moving = self.tracker.obstacles(time);
        if self.path.len() < 2 || moving.iter().all(|o| o.turns.is_none()) {
            return None;
        }
        let here = Point2D::new(pose.x, pose.y);
        let away = |a: &Point2D, b: &Point2D| (a.x - b.x).hypot(a.y - b.y);
        let ahead = &self.path[self.nearest_on_path(here)..];
        let (mut gone, mut last_in, mut target) = (0.0, None, ahead.len() - 1);
        let mut beyond = false;
        let room = self.reach() + BUSY_COST.1;
        for (k, p) in ahead.iter().enumerate() {
            if k > 0 {
                gone += away(&ahead[k - 1], p);
            }
            if gone < CROSSING.1 && moving.iter().any(|o| passes_by(o, *p, room)) {
                // The way may leave a line and come back to it, as where the
                // robot waits beside the end of one that leads through a door.
                last_in = Some(gone);
                beyond = false;
                target = ahead.len() - 1;
            } else if !beyond && last_in.map_or(gone > CROSSING.1, |g| gone > g + CROSSING.2) {
                target = k;
                beyond = true;
            }
            if beyond && last_in.map_or(true, |g| gone > g + BACK_AGAIN) {
                break;
            }
        }
        last_in?;
        let mut low = here;
        let mut high = here;
        for p in &ahead[..=target] {
            low = Point2D::new(low.x.min(p.x), low.y.min(p.y));
            high = Point2D::new(high.x.max(p.x), high.y.max(p.y));
        }
        let more = CROSSING.3;
        let bounds = (
            Point2D::new(low.x - more, low.y - more),
            Point2D::new(high.x + more, high.y + more),
        );
        let config = TimedPlannerConfig {
            robot_radius: self.reach(),
            cost_penalty: self.config.planner.cost_penalty,
            margin: TIMED_ROOM.0,
            comfort: TIMED_ROOM.1,
            ..Default::default()
        };
        // Straight on is no more than a guess.
        let at = |t: f64| {
            let known = |o: &&MovingObstacle| o.turns.is_some() || t <= 3.0;
            let there = |o: &MovingObstacle| (o.at(t), o.radius);
            moving.iter().filter(known).map(there).collect::<Vec<_>>()
        };
        let map = self.global.costmap();
        // Stick to a way once chosen: the next best may lead round the other
        // side, and changing to and fro takes longer than either.
        let kept = kept.and_then(|k| {
            let gone = ((time - k.since) / k.step).round() as usize;
            let way = k.way.get(gone..).filter(|w| w.len() > 1)?;
            let away = |p: &Pose2D| (p.x - pose.x).hypot(p.y - pose.y);
            // It may be early.
            let first =
                (0..way.len().min(5)).min_by(|&a, &b| away(&way[a]).total_cmp(&away(&way[b])))?;
            let last = way[way.len() - 1];
            let end = self.path[self.nearest_on_path(Point2D::new(last.x, last.y))];
            if (end.x - last.x).hypot(end.y - last.y) > KEPT.1 {
                return None;
            }
            let clear = |seconds: f64| {
                let steps = (seconds / k.step) as usize;
                let ahead = way.iter().enumerate().take(steps).skip(first + 1);
                away(&way[first]) < KEPT.0
                    && ahead.into_iter().all(|(n, p)| {
                        let cost = map.cost_at_world(p.x, p.y);
                        let clear = |(q, r): &(Point2D, f64)| {
                            (p.x - q.x).hypot(p.y - q.y) - r - self.reach() > KEPT.2
                        };
                        cost.is_some_and(|c| c < INSCRIBED_INFLATED_OBSTACLE)
                            && at(n as f64 * k.step).iter().all(clear)
                    })
            };
            let good = (clear(f64::INFINITY), clear(KEPT.3));
            Some(((way[first..].to_vec(), k.step), good))
        });
        let found = match kept {
            Some((kept, (true, _))) => Some(kept),
            _ => {
                let before = kept.as_ref().map_or(&[][..], |k| &k.0 .0);
                plan_in_time(&config, map, bounds, pose, ahead[target], before, at)
                    .or_else(|| kept.filter(|k| k.1 .1).map(|k| k.0))
            }
        };
        let found = found.filter(|(way, _)| self.corners_fit_along(way));
        self.kept = found.as_ref().map(|(way, step)| KeptWay {
            way: way.clone(),
            step: *step,
            since: time,
        });
        found
    }

    /// Command along the path, `None` if there is no path or no safe way.
    fn control(&mut self, state: &RobotState) -> Option<(f64, f64)> {
        if self.path.is_empty() {
            return None;
        }
        self.controller
            .set_moving_obstacles(&self.tracker.obstacles(state.time));
        self.controller
            .set_pending_commands(self.pending.iter().copied());
        self.controller.set_speed_limit(self.allowed).ok()?;
        let mut local = grid(self.local.costmap()).ok()?;
        if let Some(shape) = &self.shape {
            let (blocked, close) = shape.local_headings();
            local = local.with_headings(blocked, close).ok()?;
        }
        let command = self
            .controller
            .compute_velocity_commands(state.pose, state.linear, state.angular, &local)
            .ok()?;
        Some((command.linear, command.angular))
    }

    /// Keep up speed towards a goal close by, along the arc of `command`.
    fn approach(&self, command: (f64, f64), goal: Point2D, state: &RobotState) -> (f64, f64) {
        let (v, w) = command;
        let left = (goal.x - state.pose.x).hypot(goal.y - state.pose.y);
        let c = &self.config.controller;
        let speed = (2.0 * APPROACH_DECEL * left).sqrt().min(c.vx_max);
        if !self.is_plain() {
            // It may not be there yet.
            return command;
        }
        // Among moving obstacles slowing down may be on purpose.
        if left > APPROACH_REACH || !self.tracker.obstacles(state.time).is_empty() {
            return command;
        }
        if let Some(straight) = self.straight(goal, left, speed, state) {
            return straight;
        }
        if v < STILL.0 {
            return command;
        }
        // Not beyond the present speed.
        let scale = (speed.min(self.last.0) / v).max(1.0);
        let step = APPROACH_TURN * self.period();
        let turn = (w * scale).clamp(self.last.1 - step, self.last.1 + step);
        (v * scale, turn)
    }

    /// Straight to a goal `left` away, at no more than `speed`. The controller
    /// weighs being near something against getting there, and may turn to and
    /// fro over the last bit.
    fn straight(
        &self,
        goal: Point2D,
        left: f64,
        speed: f64,
        state: &RobotState,
    ) -> Option<(f64, f64)> {
        let (x, y) = (goal.x - state.pose.x, goal.y - state.pose.y);
        let error = self.yaw_error(y.atan2(x), state);
        if left > STRAIGHT.0 || error.abs() > STRAIGHT.1 {
            return None;
        }
        let map = self.local.costmap();
        let steps = (2.0 * left / map.resolution()).ceil().max(1.0);
        let free = (0..=steps as usize).all(|k| {
            let part = k as f64 / steps;
            let cost = map.cost_at_world(state.pose.x + part * x, state.pose.y + part * y);
            cost.is_some_and(|c| c < INSCRIBED_INFLATED_OBSTACLE)
        });
        if !free {
            return None;
        }
        let (_, turn) = self.face_by(error, 0.0);
        let step = STOP_DECEL * self.period();
        let wanted = speed * (1.0 - error.abs() / STRAIGHT.2).max(0.0);
        let last = self.last.0;
        Some((wanted.clamp(last - step, last + step), turn))
    }

    /// Whether something fixed is so close that there is no room to turn or
    /// drive on.
    fn is_hemmed_in(&self, pose: Pose2D) -> bool {
        let reach = self.config.robot_radius + HEMMED_IN.1;
        self.scan.as_ref().is_some_and(|s| {
            if self.shape.is_some() {
                return self.monitor.is_near(pose, &s.fixed, HEMMED_IN.1);
            }
            let near = |p: &Point2D| (p.x - pose.x).hypot(p.y - pose.y) < reach;
            s.fixed.iter().any(near)
        })
    }

    /// What keeps the robot from standing at `goal` or as near as the planner
    /// may end. `None` if nothing does, or if it is beyond the map.
    fn what_takes(&self, goal: Point2D) -> Option<Taken> {
        let map = self.global.costmap();
        let size = map.resolution();
        let cells = |reach: f64| {
            let n = (reach / size).ceil() as i32;
            let steps = (-n..=n).flat_map(move |i| (-n..=n).map(move |j| (i, j)));
            steps
                .map(move |(i, j)| (f64::from(i) * size, f64::from(j) * size))
                .filter(move |(x, y)| x.hypot(*y) <= reach)
                .filter_map(move |(x, y)| map.world_to_map(goal.x + x, goal.y + y))
        };
        map.world_to_map(goal.x, goal.y)?;
        let free = |(x, y): (usize, usize)| {
            let cost = map.cost(x, y);
            cost < INSCRIBED_INFLATED_OBSTACLE
                || (cost == NO_INFORMATION && self.config.planner.allow_unknown)
        };
        if cells(self.config.planner.tolerance).any(free) {
            return None;
        }
        let seen = self.global.layer::<ObstacleLayer>()?.costs()?;
        let around = self.reach() + self.config.planner.tolerance + size;
        let by_what_was_seen =
            cells(around).any(|(x, y)| seen[y * map.width() + x] == LETHAL_OBSTACLE);
        Some(match by_what_was_seen {
            true => Taken::Seen,
            false => Taken::OnMap,
        })
    }

    /// Start the next recovery action, or the next one that goes back; false
    /// when there is nothing left to try.
    fn recover(&mut self, state: &RobotState, go_back: bool) -> bool {
        self.failing = 0.0;
        self.standing = 0.0;
        self.restart_progress(state.pose, state.time);
        self.replan = true;
        if let Some(shape) = &mut self.shape {
            shape.stuck = Some(Point2D::new(state.pose.x, state.pose.y));
        }
        self.forget_stretches();
        let before = self.recovery.recoveries();
        // Still where it was when it last tried to go back.
        let held = self
            .went_back
            .take()
            .is_some_and(|p| (p.x - state.pose.x).hypot(p.y - state.pose.y) < HELD);
        let action = if held {
            self.recovery.next_wait()
        } else if go_back {
            self.recovery.next_retrace()
        } else {
            self.recovery.next_action()
        };
        // Turning and going back do not help if the goal is taken. What was seen there may
        // leave; what is on the map does not.
        let action = match (action, self.goals.front().map(|g| g.position)) {
            (Some(RecoveryAction::Move(_)), Some(goal)) if !go_back && !held => {
                let since = self.goal_taken.moved.map(|t| state.time - t);
                match self.what_takes(goal) {
                    Some(_) if since.is_some_and(|s| s < MAY_GO_ON.1) => action,
                    Some(Taken::Seen) if !self.goal_taken.waited => {
                        self.goal_taken.waited = true;
                        let waits = self.recovery.actions().iter().filter_map(|a| match a {
                            RecoveryAction::Move(Movement::Wait(s)) => Some(*s),
                            _ => None,
                        });
                        let longest = waits.fold(0.0, f64::max);
                        (longest > 0.0).then_some(RecoveryAction::Move(Movement::Wait(longest)))
                    }
                    Some(_) => None,
                    None => action,
                }
            }
            _ => action,
        };
        match action {
            Some(RecoveryAction::ClearCostmaps) => {
                for map in [&mut self.global, &mut self.local] {
                    if let Some(layer) = map.layer_mut::<ObstacleLayer>() {
                        layer.reset();
                    }
                }
            }
            Some(RecoveryAction::Move(movement)) => {
                let config = self.config.recovery_motion;
                // A movement of invalid size is skipped.
                let motion = if let Movement::Retrace(length) = movement {
                    self.avoid_place(state.pose);
                    self.went_back = Some(Point2D::new(state.pose.x, state.pose.y));
                    let trail = self.trail.make_contiguous();
                    RecoveryMotion::retrace(config, length, trail, state.pose)
                } else {
                    RecoveryMotion::new(config, movement, state.pose)
                };
                self.motion = motion.ok().map(|motion| (movement, motion));
            }
            None => {
                self.finish(NavigationStatus::Failed);
                return false;
            }
        }
        if self.recovery.recoveries() > before {
            self.path.clear();
            self.forget_stretches();
            self.controller.reset();
            self.planner.reset();
        }
        if let Some(seen) = &self.scan {
            mark(&mut self.local, seen, state.pose);
        }
        self.see_corners();
        self.mark_global(state.pose);
        true
    }

    /// Keep out of places that may be shut if another way is expected to be quicker.
    fn weigh_doubts(&mut self, goal: Point2D, pose: Pose2D) {
        let here = Point2D::new(pose.x, pose.y);
        // The robot stands there, or wants to.
        let room = self.config.robot_radius + self.config.goal_tolerance;
        let away = |d: &&Doubt| [here, goal].iter().all(|p| distance(*p, d.at) > room);
        let mut left: Vec<Doubt> = self.doubts.0.iter().filter(away).copied().collect();
        let Ok(mut planner) = CostmapPlanner::new(self.config.planner.clone()) else {
            return;
        };
        if left.is_empty() {
            return;
        }
        // It may still show what was shut on the way to the last goal.
        self.global.update_map(pose);
        let mut way = match planner.plan(self.global.costmap(), here, goal) {
            Ok(way) => way.points,
            _ => return,
        };
        let long = |way: &[Point2D]| -> f64 { way.windows(2).map(|w| distance(w[0], w[1])).sum() };
        let near = self.config.robot_radius + self.global.costmap().resolution();
        // The first doubtful place on a way, and how much longer that is likely to make
        // it: if it is shut, the robot has to go there, find out, and come back.
        let first = |way: &[Point2D], left: &[Doubt]| {
            let is_near = |p: &Point2D| left.iter().any(|d| distance(d.at, *p) <= near);
            let k = way.iter().position(is_near)?;
            let mut place: Vec<Doubt> = Vec::new();
            let mut rest = left.to_vec();
            let (mut at, mut reach, mut done) = (way[k], near, 0);
            loop {
                let (more, others): (Vec<Doubt>, _) =
                    rest.into_iter().partition(|d| distance(d.at, at) <= reach);
                place.extend(more);
                rest = others;
                let Some(next) = place.get(done) else { break };
                (at, reach) = (next.at, DOUBT.0);
                done += 1;
            }
            let chance = place.iter().map(|d| d.chance).fold(0.0, f64::max);
            let chance = chance.min(0.99);
            let worth = 2.0 * (long(&way[..=k]) + DOUBT.1) * chance / (1.0 - chance);
            Some((place, rest, worth))
        };
        while let Some((place, rest, worth)) = first(&way, &left) {
            left = rest;
            let before = self.stuck_places(|all| all.len());
            self.stuck_places(|all| all.extend(place.iter().map(|d| d.at)));
            self.global.update_map(pose);
            let other = planner.plan(self.global.costmap(), here, goal);
            let other = other.ok().filter(|other| {
                let more = first(&other.points, &left).map_or(0.0, |f| f.2);
                long(&other.points) + more < long(&way) + worth
            });
            if let Some(other) = other {
                way = other.points;
            } else {
                self.stuck_places(|all| all.truncate(before));
                self.global.update_map(pose);
            }
        }
    }

    fn stuck_places<T: Default>(&mut self, change: impl FnOnce(&mut Vec<Point2D>) -> T) -> T {
        self.global.request_full_update();
        let layer = self.global.layer_mut::<StuckPlaces>();
        layer.map_or_else(T::default, |l| change(&mut l.places))
    }

    /// Plan round this place from now on, unless the goal is there.
    fn avoid_place(&mut self, pose: Pose2D) {
        let near = |g: &Goal| {
            let away = (g.position.x - pose.x).hypot(g.position.y - pose.y);
            away <= self.config.robot_radius + self.config.goal_tolerance
        };
        if self.goals.front().is_some_and(near) {
            return;
        }
        if let Some(layer) = self.global.layer_mut::<StuckPlaces>() {
            layer.places.push(Point2D::new(pose.x, pose.y));
        }
        self.global.request_full_update();
    }

    /// Whether there were any.
    fn forget_stuck_places(&mut self) -> bool {
        let layer = self.global.layer_mut::<StuckPlaces>();
        let any = layer.is_some_and(|l| !std::mem::take(&mut l.places).is_empty());
        if any {
            self.global.request_full_update();
        }
        any
    }

    /// Keep a command from causing a collision.
    fn limit(&mut self, command: (f64, f64), state: &RobotState) -> (f64, f64) {
        let retracing = matches!(self.motion, Some((Movement::Retrace(_), _)));
        let escaping = retracing || self.is_moving_as_told();
        let moving = self.moving_obstacles(state.time);
        let motion = MotionState {
            pose: state.pose,
            linear: state.linear,
            angular: state.angular,
            pending: self.pending.make_contiguous(),
        };
        let fixed = self.scan.as_ref().map_or(&[][..], |s| &s.fixed);
        if escaping {
            self.monitor.limit_escape(&motion, command, fixed, &moving)
        } else {
            self.monitor.limit(&motion, command, fixed, &moving)
        }
    }
}

/// A way in time that the robot is on.
#[derive(Debug)]
struct KeptWay {
    /// Poses, one for each step from `since` on.
    way: Vec<Pose2D>,
    step: f64,
    since: f64,
}

/// Blocks the places where the robot could not get on.
#[derive(Debug)]
struct StuckPlaces {
    places: Vec<Point2D>,
    /// How far round them paths are kept away \[m\].
    radius: f64,
}

impl StuckPlaces {
    fn new(radius: f64) -> Self {
        let places = Vec::new();
        Self { places, radius }
    }
}

impl Layer for StuckPlaces {
    fn name(&self) -> &str {
        "stuck_places"
    }

    /// Changes come with a request for a full update.
    fn update_bounds(&mut self, _: Pose2D, _: &Costmap2D, _: &mut CellBounds) {}

    fn update_costs(&mut self, master: &mut Costmap2D, bounds: CellBounds) {
        let width = master.width();
        for p in &self.places {
            let (x, y) = master.world_to_map_unbounded(p.x, p.y);
            let reach = (self.radius / master.resolution()).ceil() as i64;
            for (dx, dy) in (-reach..=reach).flat_map(|i| (-reach..=reach).map(move |j| (i, j))) {
                let away = (dx as f64).hypot(dy as f64) * master.resolution();
                let (Ok(mx), Ok(my)) = (usize::try_from(x + dx), usize::try_from(y + dy)) else {
                    continue;
                };
                let inside = (bounds.min_x..bounds.max_x).contains(&mx)
                    && (bounds.min_y..bounds.max_y).contains(&my);
                if inside && away <= self.radius {
                    // Centres are kept out; it is not an obstacle to inflate.
                    let cell = &mut master.data_mut()[my * width + mx];
                    *cell = (*cell).max(INSCRIBED_INFLATED_OBSTACLE);
                }
            }
        }
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// Whether an obstacle that goes up and down leaves less than `room` to `p`.
fn passes_by(o: &MovingObstacle, p: Point2D, room: f64) -> bool {
    // Its line, from the times of its turns.
    o.turns.is_some_and(|(left, between)| {
        let (a, b) = (o.at(left), o.at(left + between));
        distance_to_segment(p, a, b) < o.radius + room
    })
}

fn distance(a: Point2D, b: Point2D) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

fn distance_to_segment(p: Point2D, a: Point2D, b: Point2D) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let (x, y) = (p.x - a.x, p.y - a.y);
    let along = (x * dx + y * dy) / (dx * dx + dy * dy).max(1e-9);
    let t = along.clamp(0.0, 1.0);
    (x - t * dx).hypot(y - t * dy)
}

/// Makes it expensive to pass where obstacles go up and down.
#[derive(Debug, Default)]
struct BusyLines {
    /// Ends, and how far from the line it applies \[m\].
    lines: Vec<(Point2D, Point2D, f64)>,
    /// The cells that were raised last time.
    raised: Option<CellBounds>,
}

impl Layer for BusyLines {
    fn name(&self) -> &str {
        "busy_lines"
    }

    fn update_bounds(&mut self, _: Pose2D, master: &Costmap2D, bounds: &mut CellBounds) {
        if let Some(before) = self.raised.take() {
            bounds.union(&before);
        }
        let mut raised = CellBounds::empty();
        let last = (master.width() as i64 - 1, master.height() as i64 - 1);
        for (a, b, reach) in &self.lines {
            for (sx, sy) in [(-1.0, -1.0), (1.0, 1.0)] {
                for p in [a, b] {
                    let (x, y) = master.world_to_map_unbounded(p.x + sx * reach, p.y + sy * reach);
                    raised.include_cell(x.clamp(0, last.0) as usize, y.clamp(0, last.1) as usize);
                }
            }
        }
        if !raised.is_empty() {
            bounds.union(&raised);
            self.raised = Some(raised);
        }
    }

    fn update_costs(&mut self, master: &mut Costmap2D, bounds: CellBounds) {
        for (a, b, reach) in &self.lines {
            let low = master.world_to_map_unbounded(a.x.min(b.x) - reach, a.y.min(b.y) - reach);
            let high = master.world_to_map_unbounded(a.x.max(b.x) + reach, a.y.max(b.y) + reach);
            let range = |low: i64, high: i64, min: usize, max: usize| {
                low.max(min as i64) as usize..(high + 1).clamp(0, max as i64) as usize
            };
            for my in range(low.1, high.1, bounds.min_y, bounds.max_y) {
                for mx in range(low.0, high.0, bounds.min_x, bounds.max_x) {
                    let p = Point2D::new(
                        master.origin_x() + (mx as f64 + 0.5) * master.resolution(),
                        master.origin_y() + (my as f64 + 0.5) * master.resolution(),
                    );
                    if distance_to_segment(p, *a, *b) <= *reach {
                        let width = master.width();
                        let cell = &mut master.data_mut()[my * width + mx];
                        *cell = (*cell).max(BUSY_COST.0);
                    }
                }
            }
        }
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// Enter a scan into a costmap centred on the robot.
fn mark(map: &mut LayeredCostmap, seen: &Seen, robot: Pose2D) {
    if let Some(layer) = map.layer_mut::<ObstacleLayer>() {
        let sensor = Point2D::new(seen.sensor.x, seen.sensor.y);
        layer.add_scan_with_misses(sensor, &seen.hits, &seen.misses);
    }
    map.update_map(robot);
}

/// What the map shows where `window` is, without inflation.
fn known_part(
    source: &Arc<dyn TileSource>,
    config: &StaticLayerConfig,
    window: &Costmap2D,
) -> RoboticsResult<Costmap2D> {
    let mut known = LayeredCostmap::new(window.same_geometry());
    known.add_layer(TiledLayer::new(source.clone(), config.clone()))?;
    known.update_map(Pose2D::origin());
    Ok(known.into_costmap())
}

fn grid(map: &Costmap2D) -> RoboticsResult<CostGrid<'_>> {
    CostGrid::new(
        map.data(),
        map.width(),
        map.height(),
        map.resolution(),
        Point2D::new(map.origin_x(), map.origin_y()),
    )
}

fn invalid(message: &str) -> RoboticsError {
    RoboticsError::InvalidParameter(message.to_string())
}

#[cfg(test)]
mod tests;
