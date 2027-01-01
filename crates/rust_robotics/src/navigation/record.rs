//! Drives to look at again: a [`Recorder`] writes down everything a
//! [`Navigator`] gets, and a [`Replay`] gives it to another one, which does the
//! same again, bit for bit. No simulator, clock or middleware is needed.
//!
//! ```
//! # use rust_robotics::navigation::{*, record::*};
//! # use rust_robotics::prelude::*;
//! # fn main() -> RoboticsResult<()> {
//! # let map = OccupancyMap { width: 80, height: 80, resolution: 0.05, origin: Point2D::new(0.0, 0.0), cells: &[0; 6400] };
//! # let state = RobotState { pose: Pose2D::new(1.0, 2.0, 0.0), linear: 0.0, angular: 0.0, time: 0.0 };
//! let mut file = Vec::new(); // or a std::fs::File, best in a BufWriter
//! let mut navigator = Recorder::new(NavigatorConfig::default(), &map, &mut file)?;
//! navigator.set_goal(Goal::position(3.0, 2.0))?;
//! navigator.update(&state); // and so on, as with a Navigator
//! drop(navigator);
//!
//! let mut replay = Replay::new(&file[..])?;
//! while let Some(step) = replay.step()? {
//!     assert!(step.same);
//! }
//! println!("{}", replay.navigator().explain()); // No scan has come yet.
//! # Ok(())
//! # }
//! ```
//!
//! Drives in 3D have a [recorder of their own](super::terrain::record).
//!
//! Navigators [with tiles](Navigator::with_tiles) cannot be recorded, as the map
//! goes into the recording.
//!
//! The same holds for the same build of this library on the same kind of
//! computer; others may round differently, which `same` tells.

use std::io::{self, Read, Write};
use std::ops::Deref;

use super::orders::NoWay;
use super::terrain::{SurfaceConfig, TerrainGoal, TerrainState};
use super::zones::{Mask, Rule, SpeedUnit};
use super::*;
use rust_robotics_core::Point3D;

const MAGIC: &[u8; 8] = b"RRNAV\x00\x00\x02";
/// Of a robot that is not round, whose corners follow.
const MAGIC_CORNERS: &[u8; 8] = b"RRNAV\x00\x00\x03";

/// A [`Navigator`] that writes down what it gets. Read from it as from a
/// `Navigator`.
///
/// A drive takes 16 bytes for each point of a scan: about 100 MB an hour for
/// 360 points 5 times a second.
#[derive(Debug)]
pub struct Recorder<W: Write> {
    navigator: Navigator,
    /// `None` once it has failed.
    sink: Option<W>,
    error: Option<io::Error>,
}

impl<W: Write> Recorder<W> {
    /// Fails as [`Navigator::new`] does, or if nothing can be written.
    pub fn new(
        mut config: NavigatorConfig,
        map: &OccupancyMap<'_>,
        mut sink: W,
    ) -> RoboticsResult<Self> {
        config.settle_footprint()?;
        let corners = config.corners().to_vec();
        let mut head = MAGIC.to_vec();
        if !corners.is_empty() {
            head = MAGIC_CORNERS.to_vec();
            corners.put(&mut head);
        }
        config.put(&mut head);
        (map.width, map.height).put(&mut head);
        (map.resolution, map.origin).put(&mut head);
        let navigator = Navigator::new(config, map)?;
        head.extend(map.cells.iter().map(|&c| c as u8));
        checksum(&head[MAGIC.len()..]).put(&mut head);
        sink.write_all(&head).map_err(RoboticsError::IoError)?;
        Ok(Self {
            navigator,
            sink: Some(sink),
            error: None,
        })
    }

    /// Only passes everything on, for programs that record on demand.
    pub fn off(navigator: Navigator) -> Self {
        Self {
            navigator,
            sink: None,
            error: None,
        }
    }

    /// See [`Navigator::set_goal`].
    pub fn set_goal(&mut self, goal: Goal) -> RoboticsResult<()> {
        self.set_goals([goal])
    }

    /// See [`Navigator::set_goals`].
    pub fn set_goals(&mut self, goals: impl IntoIterator<Item = Goal>) -> RoboticsResult<()> {
        let goals: Vec<Goal> = goals.into_iter().collect();
        self.navigator.set_goals(goals.iter().copied())?;
        self.write(&Event::Goals(goals));
        Ok(())
    }

    /// See [`Navigator::way`].
    pub fn way(&mut self, from: Option<Pose2D>, goals: &[Goal]) -> Result<Vec<Pose2D>, NoWay> {
        self.write(&Event::Way(from, goals.to_vec()));
        self.navigator.way(from, goals)
    }

    /// See [`Navigator::end_of_way`].
    pub fn end_of_way(&mut self, from: Option<Pose2D>, goal: Goal) -> Option<Pose2D> {
        self.write(&Event::Way(from, vec![goal]));
        self.navigator.end_of_way(from, goal)
    }

    /// See [`Navigator::unreachable`].
    pub fn unreachable(&mut self, from: Option<Pose2D>, goals: &[Goal]) -> Vec<NoWay> {
        let in_parts = self.navigator.large.is_some();
        super::orders::unreachable_by(from, goals, in_parts, |from, goal| self.way(from, &[goal]))
    }

    /// See [`Navigator::smoothed`].
    pub fn smoothed(&mut self, path: &[Pose2D]) -> RoboticsResult<Vec<Pose2D>> {
        self.write(&Event::Smoothed(path.to_vec()));
        self.navigator.smoothed(path)
    }

    /// See [`Navigator::follow_path`].
    pub fn follow_path(&mut self, path: &[Pose2D]) -> RoboticsResult<()> {
        self.navigator.follow_path(path)?;
        self.write(&Event::Path(path.to_vec()));
        Ok(())
    }

    /// See [`Navigator::make_movement`].
    pub fn make_movement(
        &mut self,
        movement: Movement,
        speed: Option<f64>,
        time: Option<f64>,
    ) -> RoboticsResult<()> {
        self.navigator.make_movement(movement, speed, time)?;
        self.write(&Event::Movement(movement, (speed, time)));
        Ok(())
    }

    /// See [`Navigator::drive_by_hand`].
    pub fn drive_by_hand(&mut self, time: Option<f64>, good_for: f64) -> RoboticsResult<()> {
        self.navigator.drive_by_hand(time, good_for)?;
        self.write(&Event::ByHand(time, good_for));
        Ok(())
    }

    /// See [`Navigator::steer`].
    pub fn steer(&mut self, linear: f64, angular: f64) -> RoboticsResult<()> {
        self.navigator.steer(linear, angular)?;
        self.write(&Event::Steer(linear, angular));
        Ok(())
    }

    /// See [`Navigator::let_go`].
    pub fn let_go(&mut self) {
        self.navigator.let_go();
        self.write(&Event::LetGo);
    }

    /// See [`Navigator::cancel`].
    pub fn cancel(&mut self) {
        self.navigator.cancel();
        self.write(&Event::Cancel);
    }

    /// See [`Navigator::set_zones`].
    pub fn set_zones(&mut self, zones: Zones) -> RoboticsResult<()> {
        self.navigator.set_zones(zones.clone())?;
        self.write(&Event::Zones(zones));
        Ok(())
    }

    /// See [`Navigator::set_doubts`].
    pub fn set_doubts(&mut self, doubts: Vec<Doubt>) {
        self.write(&Event::Doubts(doubts.clone()));
        self.navigator.set_doubts(doubts);
    }

    /// See [`Navigator::take_correction`].
    pub fn take_correction(&mut self) -> Option<Pose2D> {
        let taken = self.navigator.take_correction();
        if taken.is_some() {
            self.write(&Event::Corrected);
        }
        taken
    }

    /// See [`Navigator::observe_scan`].
    pub fn observe_scan(&mut self, scan: &Scan) {
        self.navigator.observe_scan(scan);
        self.write(&Event::Scan(scan.clone()));
    }

    /// See [`Navigator::update`].
    pub fn update(&mut self, state: &RobotState) -> NavigationUpdate {
        let update = self.navigator.update(state);
        self.write(&Event::Update(*state, Outcome::of(&update)));
        update
    }

    /// Pass on what the sink holds back, as before looking at a file.
    pub fn flush(&mut self) {
        if let Some(Err(e)) = self.sink.as_mut().map(Write::flush) {
            (self.sink, self.error) = (None, Some(e));
        }
    }

    /// What kept it from writing on. The robot goes on driving then.
    pub fn error(&self) -> Option<&io::Error> {
        self.error.as_ref()
    }

    fn write(&mut self, event: &Event) {
        let Some(sink) = &mut self.sink else { return };
        let mut bytes = Vec::new();
        event.put(&mut bytes);
        if let Err(e) = sink.write_all(&bytes) {
            (self.sink, self.error) = (None, Some(e));
        }
    }
}

impl<W: Write> Deref for Recorder<W> {
    type Target = Navigator;

    fn deref(&self) -> &Navigator {
        &self.navigator
    }
}

/// One call of [`Navigator::update`] in a [`Replay`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReplayStep {
    pub state: RobotState,
    pub update: NavigationUpdate,
    /// The command that was sent when it was recorded \[m/s\], \[rad/s\].
    pub recorded: (f64, f64),
    /// Command and status are what they were, bit for bit.
    pub same: bool,
}

/// Goes through what a [`Recorder`] has written.
#[derive(Debug)]
pub struct Replay<R: Read> {
    navigator: Navigator,
    source: R,
    /// Width, height, resolution, origin and cells of the map.
    map: (usize, usize, f64, Point2D, Vec<i8>),
}

impl<R: Read> Replay<R> {
    /// Fails if this is not a recording of this version, or `source` cannot be
    /// read.
    pub fn new(source: R) -> RoboticsResult<Self> {
        Self::with(source, |_| {})
    }

    /// With other parameters than it was recorded with: what would they have
    /// answered? The robot still moves as it did, so this is good for looking
    /// at a moment, not for judging a whole drive.
    pub fn with(mut source: R, change: impl FnOnce(&mut NavigatorConfig)) -> RoboticsResult<Self> {
        let mut magic = [0; 8];
        source
            .read_exact(&mut magic)
            .map_err(RoboticsError::IoError)?;
        if &magic != MAGIC && &magic != MAGIC_CORNERS {
            return Err(invalid(match super::terrain::record::is_terrain(&magic) {
                true => "a recording of a drive in 3D, which is for a TerrainReplay",
                false => "not a recording of a drive, or of another version",
            }));
        }
        let head = |source: &mut R| -> io::Result<_> {
            // Also as it was read, for the checksum.
            let mut read = Vec::new();
            let mut footprint = None;
            if &magic == MAGIC_CORNERS {
                let corners = Code::get(&mut Tee(source, &mut read))?;
                footprint = Some(Footprint::polygon(corners).map_err(|_| broken())?);
            }
            let mut config = NavigatorConfig::get(&mut Tee(source, &mut read))?;
            config.footprint = footprint;
            let (width, height) = <(usize, usize)>::get(&mut Tee(source, &mut read))?;
            let place = <(f64, Point2D)>::get(&mut Tee(source, &mut read))?;
            let count = width.checked_mul(height).ok_or_else(broken)?;
            let start = read.len();
            source.take(count as u64).read_to_end(&mut read)?;
            // With parameters that are not what they were, anything could happen.
            if u64::get(source)? != checksum(&read) {
                return Err(broken());
            }
            let cells: Vec<i8> = read[start..].iter().map(|&c| c as i8).collect();
            Ok((config, width, height, place.0, place.1, cells))
        };
        let (mut config, width, height, resolution, origin, cells) =
            head(&mut source).map_err(RoboticsError::IoError)?;
        change(&mut config);
        let map = OccupancyMap {
            width,
            height,
            resolution,
            origin,
            cells: &cells,
        };
        Ok(Self {
            navigator: Navigator::new(config, &map)?,
            source,
            map: (width, height, resolution, origin, cells),
        })
    }

    /// Go on to the next update. `None` at the end, or where the recording
    /// breaks off.
    pub fn step(&mut self) -> RoboticsResult<Option<ReplayStep>> {
        loop {
            let event = match Event::get(&mut self.source) {
                Ok(event) => event,
                Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => return Ok(None),
                Err(e) => return Err(RoboticsError::IoError(e)),
            };
            match event {
                Event::Goals(goals) => self.navigator.set_goals(goals)?,
                Event::Cancel => self.navigator.cancel(),
                Event::Way(from, goals) => drop(self.navigator.way(from, &goals)),
                Event::Smoothed(path) => drop(self.navigator.smoothed(&path)),
                Event::Path(path) => self.navigator.follow_path(&path)?,
                Event::Movement(movement, (speed, time)) => {
                    self.navigator.make_movement(movement, speed, time)?;
                }
                Event::ByHand(time, good_for) => self.navigator.drive_by_hand(time, good_for)?,
                Event::Steer(v, w) => self.navigator.steer(v, w)?,
                Event::LetGo => self.navigator.let_go(),
                Event::Zones(zones) => self.navigator.set_zones(zones)?,
                Event::Doubts(doubts) => self.navigator.set_doubts(doubts),
                Event::Scan(scan) => self.navigator.observe_scan(&scan),
                Event::Corrected => drop(self.navigator.take_correction()),
                Event::Update(state, recorded) => {
                    let update = self.navigator.update(&state);
                    return Ok(Some(ReplayStep {
                        state,
                        update,
                        recorded: (recorded.linear, recorded.angular),
                        same: Outcome::of(&update).bits() == recorded.bits(),
                    }));
                }
            }
        }
    }

    /// The map it drove by.
    pub fn map(&self) -> OccupancyMap<'_> {
        let (width, height, resolution, origin, ref cells) = self.map;
        OccupancyMap {
            width,
            height,
            resolution,
            origin,
            cells,
        }
    }

    /// As it is after the last step.
    pub fn navigator(&self) -> &Navigator {
        &self.navigator
    }
}

enum Event {
    Goals(Vec<Goal>),
    Cancel,
    Scan(Scan),
    Update(RobotState, Outcome),
    Zones(Zones),
    Doubts(Vec<Doubt>),
    Corrected,
    Way(Option<Pose2D>, Vec<Goal>),
    Path(Vec<Pose2D>),
    Smoothed(Vec<Pose2D>),
    /// With its speed and time.
    Movement(Movement, (Option<f64>, Option<f64>)),
    ByHand(Option<f64>, f64),
    Steer(f64, f64),
    LetGo,
}

#[derive(Clone, Copy)]
pub(super) struct Outcome {
    pub(super) linear: f64,
    pub(super) angular: f64,
    status: u8,
}

impl Outcome {
    pub(super) fn of(update: &NavigationUpdate) -> Self {
        Self {
            linear: update.linear,
            angular: update.angular,
            status: match update.status {
                NavigationStatus::Idle => 0,
                NavigationStatus::WaitingForSensors => 1,
                NavigationStatus::Driving => 2,
                NavigationStatus::Turning => 3,
                NavigationStatus::Recovering(_) => 4,
                NavigationStatus::Reached => 5,
                NavigationStatus::Failed => 6,
            },
        }
    }

    pub(super) fn bits(self) -> (u64, u64, u8) {
        (self.linear.to_bits(), self.angular.to_bits(), self.status)
    }
}

/// FNV-1a: tells accidents, not intent.
pub(super) fn checksum(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |sum, &b| {
        (sum ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

/// Reads and keeps what was read.
pub(super) struct Tee<'a, R>(pub(super) &'a mut R, pub(super) &'a mut Vec<u8>);

impl<R: Read> Read for Tee<'_, R> {
    fn read(&mut self, to: &mut [u8]) -> io::Result<usize> {
        let n = self.0.read(to)?;
        self.1.extend_from_slice(&to[..n]);
        Ok(n)
    }
}

/// To bytes and back.
pub(super) trait Code: Sized {
    fn put(&self, to: &mut Vec<u8>);
    fn get(from: &mut impl Read) -> io::Result<Self>;
}

macro_rules! numbers {
    ($($t:ty),*) => {$(
        impl Code for $t {
            fn put(&self, to: &mut Vec<u8>) {
                to.extend(self.to_le_bytes());
            }

            fn get(from: &mut impl Read) -> io::Result<Self> {
                let mut bytes = [0; std::mem::size_of::<$t>()];
                from.read_exact(&mut bytes)?;
                Ok(Self::from_le_bytes(bytes))
            }
        }
    )*};
}

/// Structs field by field. All have to be listed, or it does not compile. One
/// after a semicolon is written elsewhere.
macro_rules! structs {
    ($($t:ident { $($field:ident),* $(,)? $(; $apart:ident)? })*) => {$(
        impl Code for $t {
            fn put(&self, to: &mut Vec<u8>) {
                let Self { $($field,)* $($apart: _)? } = self;
                $($field.put(to);)*
            }

            fn get(from: &mut impl Read) -> io::Result<Self> {
                Ok(Self { $($field: Code::get(from)?,)* $($apart: Default::default())? })
            }
        }
    )*};
}

numbers!(u8, i8, i16, u16, u64, f32, f64);

impl Code for usize {
    fn put(&self, to: &mut Vec<u8>) {
        (*self as u64).put(to);
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        u64::get(from)?.try_into().map_err(|_| broken())
    }
}

impl Code for bool {
    fn put(&self, to: &mut Vec<u8>) {
        to.push(u8::from(*self));
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        Ok(u8::get(from)? != 0)
    }
}

impl<A: Code, B: Code> Code for (A, B) {
    fn put(&self, to: &mut Vec<u8>) {
        self.0.put(to);
        self.1.put(to);
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        Ok((A::get(from)?, B::get(from)?))
    }
}

impl<T: Code> Code for Option<T> {
    fn put(&self, to: &mut Vec<u8>) {
        self.is_some().put(to);
        if let Some(v) = self {
            v.put(to);
        }
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        Ok(match bool::get(from)? {
            true => Some(T::get(from)?),
            false => None,
        })
    }
}

impl<T: Code> Code for Vec<T> {
    fn put(&self, to: &mut Vec<u8>) {
        self.len().put(to);
        self.iter().for_each(|v| v.put(to));
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        // The count may be wrong, so memory is not asked for in advance.
        (0..usize::get(from)?).map(|_| T::get(from)).collect()
    }
}

pub(super) fn broken() -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, "broken recording")
}

structs! {
    NavigatorConfig {
        robot_radius, goal_tolerance, goal_approach, yaw_tolerance, command_delay,
        learn_command_delay, align_to_map, scan_timeout, plan_period, local_size, map_window,
        map, obstacles, inflation, planner, route, controller, tracker, monitor,
        failure_tolerance, progress_radius, progress_time, recovery, recovery_motion, turn_accel;
        footprint
    }
    StaticLayerConfig { lethal_cost_threshold, track_unknown_space, use_maximum }
    ObstacleLayerConfig {
        obstacle_max_range, obstacle_min_range, raytrace_max_range, raytrace_min_range,
        clearing, marking,
    }
    InflationLayerConfig { inflation_radius, cost_scaling_factor, inscribed_radius, inflate_unknown }
    CostmapPlannerConfig {
        cost_penalty, tight_penalty, tight_cost, allow_unknown, unknown_cost, max_iterations,
        tolerance, start_tolerance, smooth_path,
    }
    RouteKeeperConfig { length_ratio, length_margin, patience }
    DiffDriveMppiConfig {
        time_steps, model_dt, batch_size, vx_max, vx_min, wz_max, ax_max, az_max, calm_az_max,
        vx_std, wz_std, noise_correlation, temperature, moving_temperature, obstacle_weight,
        tight_cost, tight_weight, tight_speed, robot_radius, moving_weight, moving_margin,
        moving_alert, path_weight, progress_weight, heading_weight, reverse_weight,
        smoothness_weight, moving_smoothness_weight, detour_margin, allow_unknown, seed,
    }
    MovingObstacleTrackerConfig {
        gate, window, min_speed, min_travel, max_size, map_margin, coast,
    }
    EvasiveMonitorConfig { fixed, horizon, dt, vx_max, vx_min, wz_max, ax_max, az_max }
    CollisionMonitorConfig { robot_radius, time_before_collision, simulation_time_step, min_points }
    RecoveryMotionConfig { drive_speed, spin_speed, spin_decel, look_ahead, time_allowance }
    SurfaceConfig {
        resolution, robot_radius, robot_height, max_step, max_slope, fill_gaps, scatter,
    }
    Point2D { x, y }
    Point3D { x, y, z }
    Pose2D { x, y, yaw }
    Goal { position, yaw }
    Scan { sensor, time, hits, misses }
    RobotState { pose, linear, angular, time }
    TerrainGoal { position, yaw }
    TerrainState { position, yaw, linear, angular, time }
    Outcome { linear, angular, status }
    Zones { masks }
    Mask { rule, width, height, resolution, origin, cells }
}

impl Code for Rule {
    fn put(&self, to: &mut Vec<u8>) {
        let (kind, base, multiplier) = match *self {
            Self::KeepOut => (0u8, 0.0, 0.0),
            Self::Speed {
                base,
                multiplier,
                unit: SpeedUnit::Percent,
            } => (1, base, multiplier),
            Self::Speed {
                base,
                multiplier,
                unit: SpeedUnit::MetresPerSecond,
            } => (2, base, multiplier),
        };
        (kind, (base, multiplier)).put(to);
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        let (kind, (base, multiplier)) = <(u8, (f64, f64))>::get(from)?;
        let unit = match kind {
            0 => return Ok(Self::KeepOut),
            1 => SpeedUnit::Percent,
            2 => SpeedUnit::MetresPerSecond,
            _ => return Err(broken()),
        };
        Ok(Self::Speed {
            base,
            multiplier,
            unit,
        })
    }
}

impl Code for RecoverySequence {
    fn put(&self, to: &mut Vec<u8>) {
        self.actions().to_vec().put(to);
        self.max_recoveries().put(to);
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        let (actions, most) = Code::get(from)?;
        Self::new(actions, most).map_err(|_| broken())
    }
}

impl Code for RecoveryAction {
    fn put(&self, to: &mut Vec<u8>) {
        let (kind, size) = match *self {
            Self::ClearCostmaps => (0u8, 0.0),
            Self::Move(Movement::Spin(a)) => (1, a),
            Self::Move(Movement::Drive(d)) => (2, d),
            Self::Move(Movement::Wait(t)) => (3, t),
            Self::Move(Movement::Retrace(d)) => (4, d),
        };
        (kind, size).put(to);
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        let (kind, size) = <(u8, f64)>::get(from)?;
        Ok(match kind {
            0 => Self::ClearCostmaps,
            1 => Self::Move(Movement::Spin(size)),
            2 => Self::Move(Movement::Drive(size)),
            3 => Self::Move(Movement::Wait(size)),
            4 => Self::Move(Movement::Retrace(size)),
            _ => return Err(broken()),
        })
    }
}

impl Code for Doubt {
    fn put(&self, to: &mut Vec<u8>) {
        (self.at, self.chance).put(to);
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        let (at, chance) = Code::get(from)?;
        Ok(Self { at, chance })
    }
}

impl Code for Event {
    fn put(&self, to: &mut Vec<u8>) {
        match self {
            Self::Goals(goals) => {
                to.push(1);
                goals.put(to);
            }
            Self::Cancel => to.push(2),
            Self::Scan(scan) => {
                to.push(3);
                scan.put(to);
            }
            Self::Update(state, outcome) => {
                to.push(4);
                state.put(to);
                outcome.put(to);
            }
            Self::Zones(zones) => {
                to.push(5);
                zones.put(to);
            }
            Self::Doubts(doubts) => {
                to.push(6);
                doubts.put(to);
            }
            Self::Corrected => to.push(7),
            Self::Way(from, goals) => {
                to.push(8);
                from.put(to);
                goals.put(to);
            }
            Self::Path(path) => {
                to.push(9);
                path.put(to);
            }
            Self::Smoothed(path) => {
                to.push(11);
                path.put(to);
            }
            Self::Movement(movement, limits) => {
                to.push(10);
                RecoveryAction::Move(*movement).put(to);
                limits.put(to);
            }
            Self::ByHand(time, good_for) => {
                to.push(12);
                time.put(to);
                good_for.put(to);
            }
            Self::Steer(linear, angular) => {
                to.push(13);
                (*linear, *angular).put(to);
            }
            Self::LetGo => to.push(14),
        }
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        Ok(match u8::get(from)? {
            1 => Self::Goals(Code::get(from)?),
            2 => Self::Cancel,
            3 => Self::Scan(Code::get(from)?),
            4 => Self::Update(Code::get(from)?, Code::get(from)?),
            5 => Self::Zones(Code::get(from)?),
            6 => Self::Doubts(Code::get(from)?),
            7 => Self::Corrected,
            8 => Self::Way(Code::get(from)?, Code::get(from)?),
            9 => Self::Path(Code::get(from)?),
            11 => Self::Smoothed(Code::get(from)?),
            12 => Self::ByHand(Code::get(from)?, Code::get(from)?),
            13 => Self::Steer(Code::get(from)?, Code::get(from)?),
            14 => Self::LetGo,
            10 => match RecoveryAction::get(from)? {
                RecoveryAction::Move(movement) => Self::Movement(movement, Code::get(from)?),
                RecoveryAction::ClearCostmaps => return Err(broken()),
            },
            _ => return Err(broken()),
        })
    }
}
