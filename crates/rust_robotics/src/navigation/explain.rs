//! Why a robot does not get to its goal, and what would help.
//!
//! [`Navigator::explain`] can be asked at any time, also after it has given up.
//! It goes from what everything else rests on, the sensors, to the pose, the
//! goal, the way there and the base, and tells what is wrong in numbers and
//! places on the map. Each [`Fix`] about the map was tried: with it there is a
//! way.
//!
//! Several things can be wrong at once, such as a sensor mounted the wrong way and
//! a goal inside of a cupboard. What comes later is looked at as it would be with
//! the first fix for all before it, as far as the last scan tells: then each
//! problem is told, and it takes the first fix of all of them.

use std::collections::{BinaryHeap, VecDeque};
use std::fmt;

use super::*;

mod corners;

/// Commands compared with what the base did, and how many it takes.
const DRIVES: (usize, usize) = (200, 30);
/// Scans kept to find out how late they are, and how many it takes.
const SCANS: (usize, usize) = (100, 20);
/// Shift between scans and poses that counts \[s\], least spread of the yaw
/// rates to tell it from \[rad/s\], and least square of the correlation.
const LATE: (f64, f64, f64) = (0.08, 0.1, 0.5);
/// A scan with a smaller share of its points on the map's walls does not fit.
/// Elsewhere it must fit this well, and this much better.
const FITS: (f64, f64, f64) = (0.5, 0.7, 0.25);
/// Shares that differ by less are about the same.
const ABOUT: f64 = 0.1;
/// How far round the robot to look for where a scan fits, and in what steps
/// \[m\]. With a wrong heading the error grows as it drives.
const SEARCH: (f64, f64) = (5.0, 0.25);
/// A place given within this distance was meant to be the same \[m\].
const SAME: f64 = 0.3;
/// How far from the robot or goal a free place is looked for \[m\].
const NEARBY: f64 = 3.0;
/// Room beside the robot in places that are suggested \[m\].
const SPARE: f64 = 0.05;
/// Commands that lead at least this far \[m\], \[rad\] can be compared, and the
/// base does not follow if it does less than this share of them.
const FOLLOWS: (f64, f64, f64) = (0.2, 0.4, 0.2);

/// A goal that can be reached from no more than this is closed in \[m²\].
const ENCLOSED: f64 = 0.5;
/// A goal or place that is suggested although there is no way to it yet has at
/// least this much space around \[m²\], and is this much nearer than one to
/// which there is \[m\].
const OPEN: (f64, f64) = (2.0, 1.0);
/// What a scan shows this close to walls of the map is taken for them \[m\].
const BESIDE: f64 = 0.2;

/// What stands somewhere.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Obstacle {
    /// It is on the map.
    OnMap,
    /// The scans show it, the map does not.
    Seen,
    /// Neither knows what is there.
    Unknown,
    /// Nothing, but it is a [zone](super::zones) to keep out of.
    Zone,
}

/// What is wrong.
#[derive(Debug, Clone, PartialEq)]
pub enum Reason {
    /// The last state had a pose or speed that is not a number.
    NoPose,
    /// No scan has come since the goal was set, or none ever.
    NoScan,
    /// The last scan came this long ago \[s\].
    ScansStopped { ago: f64 },
    /// Scans keep coming, but their time is this much behind that of the
    /// robot's state, or ahead of it if negative \[s\].
    ClocksDiffer { behind: f64 },
    /// Scans show what was there this much before the time they carry \[s\],
    /// or after it if negative, as is seen when the robot turns.
    ScansLate { by: f64 },
    /// Only this share of the scan's points lies on walls of the map: the robot
    /// is not where it is said to be, or the map or the sensor is another.
    ScanOffMap { share: f64 },
    /// The robot is closer to something than its radius.
    RobotBlocked {
        by: Obstacle,
        at: Point2D,
        distance: f64,
    },
    /// So is the goal.
    GoalBlocked {
        by: Obstacle,
        at: Point2D,
        distance: f64,
    },
    /// The robot could stand at the goal, but not get out of there: it is closed
    /// in on all sides, `at` the nearest.
    GoalEnclosed { by: Obstacle, at: Point2D },
    /// The widest way to the goal is this wide at its narrowest place \[m\], and
    /// the robot needs `needed`. A width of zero means closed.
    TooNarrow {
        by: Obstacle,
        at: Point2D,
        width: f64,
        needed: f64,
    },
    /// The robot is not round, and at its heading a corner or side of it is where
    /// something stands.
    CornerBlocked { by: Obstacle, at: Point2D },
    /// It is not round, and does not fit at the goal with this heading, or with
    /// any.
    HeadingBlocked {
        yaw: Option<f64>,
        by: Obstacle,
        at: Point2D,
    },
    /// It is not round: the way to the goal is wide enough, but the robot cannot
    /// turn there as it would have to.
    NoRoomToTurn { by: Obstacle, at: Point2D },
    /// The base was told to go this far \[m\] and turn this much \[rad\], and did
    /// so much less.
    BaseDoesNotFollow {
        told: (f64, f64),
        done: (f64, f64),
        /// The speeds that it reports say otherwise.
        reported: bool,
    },
    /// The base moves, but the speeds that it reports are about zero.
    NoSpeeds,
    /// The base turns the other way round than told.
    TurnsBackwards,
    /// It drives backwards when told to go forwards.
    DrivesBackwards,
    /// The next command would lead too close to this.
    HeldBack { at: Point2D, distance: f64 },
    /// It has waited this long for something that goes up and down to leave the
    /// way \[s\].
    WaitingToCross { since: f64 },
    /// It did not manage to turn to the goal's heading in time.
    TurnTooSlow,
    /// It gave up after this many recoveries, but there is a way now.
    WayIsOpen { recoveries: usize },
}

/// Something that helps.
#[derive(Debug, Clone, PartialEq)]
pub enum Fix {
    /// Add this to the time of the scans \[s\].
    ShiftScanTimes(f64),
    /// The sensor is mounted turned by this much more \[rad\]: then this share of
    /// the scan fits the map.
    TurnSensor { by: f64, share: f64 },
    /// It is mounted upside down: likewise.
    FlipSensor { share: f64 },
    /// The robot is here: likewise.
    MoveEstimate { pose: Pose2D, share: f64 },
    /// Drive the robot here by hand; there is a way on from there.
    MoveRobot(Point2D),
    /// Use this goal, the nearest that can be reached.
    MoveGoal(Point2D),
    /// Arrive at the goal with this heading \[rad\].
    TurnGoal(f64),
    /// Clear the way at these places.
    Clear(Vec<Point2D>),
    /// Take away the zones to keep out of at these places.
    OpenZones(Vec<Point2D>),
    /// Set the radius to this, if the robot is that small \[m\].
    SmallerRadius(f64),
    /// Give the goal again.
    TryAgain,
}

/// One thing that is wrong, and what helps.
#[derive(Debug, Clone, PartialEq)]
pub struct Problem {
    pub reason: Reason,
    pub fixes: Vec<Fix>,
}

/// Answer of [`Navigator::explain`].
#[derive(Debug, Clone, PartialEq)]
pub struct Explanation {
    /// What the most rests on comes first. Empty if nothing is wrong.
    pub problems: Vec<Problem>,
}

impl fmt::Display for Reason {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let what = |by: &Obstacle| match by {
            Obstacle::OnMap => "something on the map",
            Obstacle::Seen => "something that is not on the map",
            Obstacle::Unknown => "unknown space",
            Obstacle::Zone => "a zone to keep out of",
        };
        let deg = |a: f64| a.to_degrees();
        match self {
            Self::NoPose => write!(f, "The robot's pose is not known: the last state has a pose, speed or time that is not a number."),
            Self::NoScan => write!(f, "No scan has come yet."),
            Self::ScansStopped { ago } => write!(f, "Scans have stopped coming: the last one came {ago:.1} s ago."),
            Self::ClocksDiffer { behind } => {
                let way = if *behind > 0.0 { "behind" } else { "ahead of" };
                write!(f, "Scans keep coming, but the time they carry is {:.2} s {way} that of the robot's state: the clocks differ, or the wrong one is used.", behind.abs())
            }
            Self::ScansLate { by } => {
                let way = if *by > 0.0 { "older" } else { "newer" };
                write!(f, "What scans show is {:.2} s {way} than the time they carry, as is seen when the robot turns.", by.abs())
            }
            Self::ScanOffMap { share } => write!(f, "The scan does not fit the map: {:.0} % of its points lie on walls. The robot is not where it is said to be, or the sensor or the map is not as given.", 100.0 * share),
            Self::RobotBlocked { by, at, distance } if *distance > 0.0 => write!(f, "The robot is {distance:.2} m from {} at ({:.2}, {:.2}), closer than its radius.", what(by), at.x, at.y),
            Self::RobotBlocked { by, .. } => write!(f, "The robot is inside {}.", what(by)),
            Self::GoalBlocked { by, at, distance } if *distance > 0.0 => write!(f, "The robot cannot stand at the goal: it is {distance:.2} m from {} at ({:.2}, {:.2}), closer than the robot's radius.", what(by), at.x, at.y),
            Self::GoalBlocked { by, .. } => write!(f, "The robot cannot stand at the goal: it is inside {}.", what(by)),
            Self::GoalEnclosed { by, at } => write!(f, "The goal is closed in on all sides by {}, the nearest at ({:.2}, {:.2}).", what(by), at.x, at.y),
            Self::TooNarrow { by, at, width, needed } => {
                let (x, y) = (at.x, at.y);
                match *width > 0.0 {
                    true => write!(f, "No way to the goal is wide enough: the widest is {width:.2} m wide at ({x:.2}, {y:.2}), next to {}, and the robot needs more than {needed:.2} m.", what(by)),
                    false => write!(f, "There is no way to the goal: it is closed by {} at ({x:.2}, {y:.2}).", what(by)),
                }
            }
            Self::CornerBlocked { by, at } => write!(f, "The robot's outline touches {} at ({:.2}, {:.2}).", what(by), at.x, at.y),
            Self::HeadingBlocked { yaw, by, at } => {
                write!(f, "The robot does not fit at the goal")?;
                match yaw {
                    Some(yaw) => write!(f, " with heading {:.0} deg", deg(*yaw))?,
                    None => write!(f, ", whatever its heading")?,
                }
                write!(f, ": its outline would touch {} at ({:.2}, {:.2}).", what(by), at.x, at.y)
            }
            Self::NoRoomToTurn { by, at } => write!(f, "The robot cannot get round at ({:.2}, {:.2}): the way is wide enough, but not for turning there, next to {}.", at.x, at.y, what(by)),
            Self::BaseDoesNotFollow { told, done, reported } => {
                write!(f, "The base does not follow: it was told to go {:.2} m and turn {:.0} deg, and went {:.2} m and turned {:.0} deg.", told.0, deg(told.1), done.0, deg(done.1))?;
                if *reported {
                    write!(f, " The speeds it reports say that it moves: its wheels slip, or the pose is not updated.")?;
                }
                Ok(())
            }
            Self::NoSpeeds => write!(f, "The base moves, but the speeds it reports are zero."),
            Self::TurnsBackwards => write!(f, "The base turns the other way round than it is told."),
            Self::DrivesBackwards => write!(f, "The base drives backwards when it is told to go forwards."),
            Self::HeldBack { at, distance } => write!(f, "The robot is held back from driving into something at ({:.2}, {:.2}), {distance:.2} m from its centre.", at.x, at.y),
            Self::WaitingToCross { since } => write!(f, "The robot has waited {since:.1} s for something that goes up and down to leave the way."),
            Self::TurnTooSlow => write!(f, "The robot is at the goal but did not manage to turn to its heading in time."),
            Self::WayIsOpen { recoveries } => write!(f, "The robot gave up after {recoveries} recoveries, but there is a way to the goal now."),
        }
    }
}

impl fmt::Display for Fix {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ShiftScanTimes(by) => write!(f, "add {by:+.2} s to the time of the scans, or find what delays them"),
            Self::TurnSensor { by, share } => write!(f, "turn the sensor's mounting by {:.0} deg: {:.0} % of the points fit then", by.to_degrees(), 100.0 * share),
            Self::FlipSensor { share } => write!(f, "mirror the scans, as for a sensor mounted upside down: {:.0} % of the points fit then", 100.0 * share),
            Self::MoveEstimate { pose, share } => write!(f, "tell the localizer that the robot is at ({:.2}, {:.2}) with heading {:.0} deg: {:.0} % of the points fit there", pose.x, pose.y, pose.yaw.to_degrees(), 100.0 * share),
            Self::MoveRobot(p) => write!(f, "drive it by hand to ({:.2}, {:.2}); there is a way on from there", p.x, p.y),
            Self::MoveGoal(p) => write!(f, "use ({:.2}, {:.2}), the nearest goal that can be reached", p.x, p.y),
            Self::TurnGoal(yaw) => write!(f, "arrive with heading {:.0} deg", yaw.to_degrees()),
            Self::Clear(places) | Self::OpenZones(places) => {
                let zones = matches!(self, Self::OpenZones(_));
                write!(f, "{}", if zones { "take away the zone to keep out of at" } else { "clear the way at" })?;
                for (k, p) in places.iter().enumerate() {
                    write!(f, "{} ({:.2}, {:.2})", if k > 0 { " and" } else { "" }, p.x, p.y)?;
                }
                write!(f, "; there is {} then", if zones { "a way" } else { "one" })
            }
            Self::SmallerRadius(r) => write!(f, "set robot_radius to {r:.2} m, but only if the robot is that small; there is a way then"),
            Self::TryAgain => write!(f, "give the goal again"),
        }
    }
}

impl Explanation {
    /// Whether the first goal suggested for this problem was only looked at by
    /// itself: there is no way to it yet, or nobody knows from where.
    fn no_way_after(&self, k: usize) -> bool {
        let lost =
            |p: &Problem| matches!(p.reason, Reason::ScanOffMap { .. }) && p.fixes.is_empty();
        let shut = |p: &Problem| {
            matches!(
                p.reason,
                Reason::TooNarrow { .. } | Reason::GoalEnclosed { .. }
            )
        };
        self.problems[..k].iter().any(lost) || self.problems[k + 1..].iter().any(shut)
    }
}

impl fmt::Display for Explanation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.problems.is_empty() {
            return write!(f, "Nothing is wrong.");
        }
        for (k, problem) in self.problems.iter().enumerate() {
            if k > 0 {
                writeln!(f)?;
            }
            write!(f, "{}", problem.reason)?;
            let no_way = self.no_way_after(k);
            for (n, fix) in problem.fixes.iter().enumerate() {
                match fix {
                    Fix::MoveGoal(p) if no_way && n == 0 => write!(
                        f,
                        "\n  - use ({:.2}, {:.2}), the nearest goal where the robot can stand",
                        p.x, p.y
                    )?,
                    _ => write!(f, "\n  - {fix}")?,
                }
            }
        }
        if self.problems.iter().filter(|p| !p.fixes.is_empty()).count() > 1 {
            write!(
                f,
                "\nThese are wrong at once: it takes the first suggestion for each of them."
            )?;
        }
        Ok(())
    }
}

/// What the base did in one period after a command \[m\], \[rad\].
#[derive(Debug, Clone, Copy)]
struct Drive {
    told: (f64, f64),
    done: (f64, f64),
    reported: (f64, f64),
}

/// What is remembered for an explanation, since the goal was set.
#[derive(Debug, Default)]
pub(super) struct Watch {
    /// The present goal, or the last one if it was given up.
    goal: Option<Goal>,
    drives: VecDeque<Drive>,
    /// Pose and time as given in the last update.
    before: Option<(Pose2D, f64)>,
    state: Option<RobotState>,
    /// The last scan as it came, and when that was by the time of the states.
    scan: Option<(Scan, Option<f64>)>,
    /// Yaw rates, and corrections of the scan's heading by the map.
    turns: VecDeque<(f64, f64)>,
    /// The controller wanted to go and was stopped, in the last update.
    held_back: bool,
    turn_failed: bool,
    /// What was seen when there was last no way, and the corner of that map.
    shut: Option<((f64, f64), Vec<u8>)>,
}

impl Watch {
    pub(super) fn begin(&mut self, goal: Option<Goal>) {
        *self = Self {
            goal,
            scan: self.scan.take(),
            state: self.state,
            ..Self::default()
        };
    }

    pub(super) fn last_scan(&self) -> Option<&Scan> {
        self.scan.as_ref().map(|(scan, _)| scan)
    }

    pub(super) fn turn_failed(&mut self) {
        self.turn_failed = true;
    }

    pub(super) fn shut(&mut self, corner: (f64, f64), costs: &[u8]) {
        let (at, kept) = self.shut.get_or_insert_with(Default::default);
        *at = corner;
        kept.clear();
        kept.extend_from_slice(costs);
    }

    /// `corrected` is the heading of the sensor if the scan fits the map.
    pub(super) fn scan(&mut self, scan: &Scan, corrected: Option<f64>) {
        if let (Some(yaw), Some(state)) = (corrected, &self.state) {
            if state.angular.is_finite() {
                push(
                    &mut self.turns,
                    SCANS.0,
                    (state.angular, normalize_angle(yaw - scan.sensor.yaw)),
                );
            }
        }
        self.scan = Some((scan.clone(), self.state.map(|s| s.time)));
    }

    /// `last` is the command of the update before.
    pub(super) fn state(&mut self, state: &RobotState, last: (f64, f64)) {
        self.state = Some(*state);
        let p = state.pose;
        if ![p.x, p.y, p.yaw, state.linear, state.angular, state.time]
            .iter()
            .all(|v| v.is_finite())
        {
            self.before = None;
            return;
        }
        if let Some((q, then)) = self.before.replace((p, state.time)) {
            let dt = state.time - then;
            let moving = last.0.abs() >= STILL.0 || last.1.abs() >= STILL.1;
            if moving && dt > 0.0 && dt < 0.5 {
                let (sin, cos) = q.yaw.sin_cos();
                push(
                    &mut self.drives,
                    DRIVES.0,
                    Drive {
                        told: (last.0 * dt, last.1 * dt),
                        done: (
                            cos * (p.x - q.x) + sin * (p.y - q.y),
                            normalize_angle(p.yaw - q.yaw),
                        ),
                        reported: (state.linear * dt, state.angular * dt),
                    },
                );
            }
        }
    }

    pub(super) fn command(&mut self, wanted: (f64, f64), sent: (f64, f64)) {
        let still = |c: (f64, f64)| c.0.abs() < STILL.0 && c.1.abs() < STILL.1;
        self.held_back = still(sent) && !still(wanted);
    }

    /// How much older scans are than the time they carry \[s\].
    fn lateness(&self) -> Option<f64> {
        let n = self.turns.len();
        if n < SCANS.1 {
            return None;
        }
        let n = n as f64;
        let mean = |f: fn(&(f64, f64)) -> f64| self.turns.iter().map(f).sum::<f64>() / n;
        let (w, y) = (mean(|t| t.0), mean(|t| t.1));
        let (mut ww, mut wy, mut yy) = (0.0, 0.0, 0.0);
        for t in &self.turns {
            let (a, b) = (t.0 - w, t.1 - y);
            ww += a * a;
            wy += a * b;
            yy += b * b;
        }
        let clear = (ww / n).sqrt() >= LATE.1 && wy * wy >= LATE.2 * ww * yy;
        // The pose of a time too late has turned too far already.
        let late = -wy / ww;
        (clear && late.abs() >= LATE.0).then_some(late)
    }

    fn base(&self) -> Option<Reason> {
        if self.drives.len() < DRIVES.1 {
            return None;
        }
        let sum = |f: &dyn Fn(&Drive) -> f64| self.drives.iter().map(f).sum::<f64>();
        let far = |f: fn(&Drive) -> (f64, f64)| (sum(&|d| f(d).0.abs()), sum(&|d| f(d).1.abs()));
        let (told, done, reported) = (far(|d| d.told), far(|d| d.done), far(|d| d.reported));
        let less = |a: (f64, f64), b: (f64, f64)| {
            let enough = (b.0 >= FOLLOWS.0, b.1 >= FOLLOWS.1);
            (enough.0 || enough.1)
                && (!enough.0 || a.0 < FOLLOWS.2 * b.0)
                && (!enough.1 || a.1 < FOLLOWS.2 * b.1)
        };
        if less(done, told) {
            return Some(Reason::BaseDoesNotFollow {
                told,
                done,
                reported: less(done, reported),
            });
        }
        // Commands take effect late, so compare them with what was done up to
        // half a second later.
        let against = |k: fn((f64, f64)) -> f64, least: f64| {
            let strongest = (0..=10)
                .map(|late| {
                    let later = self.drives.iter().skip(late);
                    let (mut ab, mut aa, mut bb) = (0.0, 0.0, 0.0);
                    for (a, b) in self.drives.iter().zip(later) {
                        let (a, b) = (k(a.told), k(b.done));
                        (ab, aa, bb) = (ab + a * b, aa + a * a, bb + b * b);
                    }
                    ab / (aa * bb).sqrt().max(1e-12)
                })
                .max_by(|a, b| a.abs().total_cmp(&b.abs()));
            k(told) >= least && strongest.is_some_and(|c| c < -0.5)
        };
        if against(|v| v.1, 0.5 * FOLLOWS.1) {
            return Some(Reason::TurnsBackwards);
        }
        if against(|v| v.0, 0.5 * FOLLOWS.0) {
            return Some(Reason::DrivesBackwards);
        }
        less(reported, done).then_some(Reason::NoSpeeds)
    }
}

fn push<T>(list: &mut VecDeque<T>, most: usize, item: T) {
    if list.len() == most {
        list.pop_front();
    }
    list.push_back(item);
}

impl Navigator {
    /// Why the robot does not get to its goal, or did not, and what would help.
    /// This takes some milliseconds for each 10 000 cells of the global
    /// costmap, and some tenths of a second if the scan does not fit the map,
    /// so ask when something is wrong, not in every period.
    pub fn explain(&self) -> Explanation {
        let mut problems = Vec::new();
        self.look_for(&mut problems);
        let problems = problems
            .into_iter()
            .map(|(reason, fixes)| Problem { reason, fixes });
        Explanation {
            problems: problems.collect(),
        }
    }

    /// Why there is no way from `from` to `goal`, by all that is known.
    pub(super) fn explain_way(&self, from: Pose2D, goal: Goal) -> Explanation {
        let seen = self.global.layer::<ObstacleLayer>().and_then(|l| l.costs());
        let mut problems = Vec::new();
        self.look_at_way(from, goal, seen, &mut problems);
        let problems = problems
            .into_iter()
            .map(|(reason, fixes)| Problem { reason, fixes });
        Explanation {
            problems: problems.collect(),
        }
    }

    /// Whether there is none by the map and the zones alone.
    pub(super) fn is_shut_for_good(&self, from: Pose2D, goal: Goal) -> bool {
        let of_robot = |r: &Reason| {
            matches!(
                r,
                Reason::RobotBlocked { .. } | Reason::CornerBlocked { .. }
            )
        };
        let mut problems = Vec::new();
        match self.is_connected(from, goal.position) {
            Some(false) => return true,
            Some(true) => self.look_at_corners(goal, from, None, &mut problems),
            None => self.look_at_way(from, goal, None, &mut problems),
        }
        problems.iter().any(|(reason, _)| !of_robot(reason))
    }

    /// Whether the map and the zones leave a round robot a way, if that is easily said.
    fn is_connected(&self, from: Pose2D, goal: Point2D) -> Option<bool> {
        if self.large.is_some() {
            return None;
        }
        let (known, planner) = (self.known(), &self.config.planner);
        let blocks =
            |c: u8| c == LETHAL_OBSTACLE || (c == NO_INFORMATION && !planner.allow_unknown);
        let cells = known.data().iter().zip(self.closed(&known));
        let fixed: Vec<bool> = cells.map(|(&c, zone)| blocks(c) || zone).collect();
        let ways = Ways::new(&known, self.config.robot_radius);
        let room = ways.room(&fixed);
        let (start, end) = (ways.cell(Point2D::new(from.x, from.y))?, ways.cell(goal)?);
        let first = ways.nearest(&room, start, planner.start_tolerance, |_| true)?;
        let reached = ways.reachable(&room, first);
        let there = ways.nearest(&room, end, planner.tolerance, |c| reached[c]);
        Some(there.is_some())
    }

    fn look_at_way(
        &self,
        from: Pose2D,
        goal: Goal,
        seen: Option<&[u8]>,
        problems: &mut Vec<(Reason, Vec<Fix>)>,
    ) {
        let here = Point2D::new(from.x, from.y);
        self.look_at_map(goal.position, here, seen, true, problems);
        if problems.is_empty() {
            self.look_at_corners(goal, from, seen, problems);
        }
    }

    fn look_for(&self, problems: &mut Vec<(Reason, Vec<Fix>)>) {
        let watch = &self.watch;
        if watch.goal.is_none() && self.status == NavigationStatus::Failed {
            // It was to make a movement.
            problems.extend(watch.base().map(|reason| (reason, vec![])));
            problems.extend(self.held_back_at());
            return;
        }
        let ended = self.goals.is_empty();
        let waits = self.hand.is_some() || self.is_moving_as_told();
        let waits = waits && self.status == NavigationStatus::WaitingForSensors;
        if ended && self.status != NavigationStatus::Failed && !waits {
            return;
        }
        let Some(state) = &watch.state else { return };
        let p = state.pose;
        if !([p.x, p.y, p.yaw, state.linear, state.angular, state.time].iter())
            .all(|v| v.is_finite())
        {
            problems.push((Reason::NoPose, vec![]));
            return;
        }
        let Some((scan, came)) = &watch.scan else {
            problems.push((Reason::NoScan, vec![]));
            return;
        };
        let behind = state.time - scan.time;
        let late = behind.abs() > self.config.scan_timeout;
        let mut layer = self.global.layer::<ObstacleLayer>().and_then(|l| l.costs());
        if late {
            let ago = came.map_or(0.0, |t| state.time - t);
            let behind = came.map_or(behind, |t| t - scan.time);
            problems.push(match ago > self.config.scan_timeout {
                true => (Reason::ScansStopped { ago }, vec![]),
                false => {
                    // None of them was used.
                    layer = None;
                    (
                        Reason::ClocksDiffer { behind },
                        vec![Fix::ShiftScanTimes(behind)],
                    )
                }
            });
        } else if let Some(by) = watch.lateness() {
            problems.push((Reason::ScansLate { by }, vec![Fix::ShiftScanTimes(-by)]));
        }
        // Whoever steers knows where to.
        let Some(goal) = watch.goal else { return };
        let mut pose = self.pose.unwrap_or(p);
        let off = self.scan_off_map(scan);
        let is_off = off.is_some();
        let mut again = None;
        if let Some(off) = off {
            // Obstacles are not where they seem to be then, but where the first
            // fix puts them.
            if let Some((sensor, flipped)) = off.sensor {
                again = Some(self.seen_from(sensor, flipped, scan));
            }
            if let Some(Fix::MoveEstimate { pose: there, .. }) = off.fixes.first() {
                pose = *there;
            }
            problems.push((off.reason, off.fixes));
        } else if late && layer.is_none() {
            again = Some(self.seen_from(scan.sensor, false, scan));
        }
        problems.extend(watch.base().map(|reason| (reason, vec![])));
        if watch.turn_failed {
            problems.push((Reason::TurnTooSlow, vec![]));
        }
        if late || is_off {
            let here = Point2D::new(pose.x, pose.y);
            if is_off && again.is_none() {
                // Nobody knows where it is, but the goal can be on the map.
                self.look_at_goal(goal.position, problems);
            } else {
                let seen = again.as_deref().or(layer);
                self.look_at_map(goal.position, here, seen, false, problems);
            }
            return;
        }
        let found = problems.len();
        let here = Point2D::new(pose.x, pose.y);
        self.look_at_map(goal.position, here, layer, true, problems);
        if problems.len() == found && self.nearest.1 > 0 {
            // It has cleared the map since, and has not come nearer.
            let map = self.global.costmap();
            let corner = (map.origin_x(), map.origin_y());
            if let Some((_, seen)) = watch.shut.as_ref().filter(|s| s.0 == corner) {
                self.look_at_map(goal.position, here, Some(seen), true, problems);
            }
        }
        if problems.len() == found {
            self.look_at_corners(goal, pose, layer, problems);
        }
        if problems.len() > found {
            return;
        }
        if self.holding.is_some() {
            let since = self.held_for;
            problems.push((Reason::WaitingToCross { since }, vec![]));
        } else if watch.held_back {
            problems.extend(
                self.nearest_hit(pose)
                    .map(|(at, distance)| (Reason::HeldBack { at, distance }, vec![])),
            );
        }
        if ended && problems.is_empty() {
            // Of no use if the path leads through something all the same.
            problems.extend(self.held_back_at());
        }
        if ended && problems.is_empty() {
            let recoveries = self.recoveries();
            problems.push((Reason::WayIsOpen { recoveries }, vec![Fix::TryAgain]));
        }
    }

    fn nearest_hit(&self, pose: Pose2D) -> Option<(Point2D, f64)> {
        let hits = self.scan.as_ref()?.hits.iter();
        hits.map(|p| (*p, (p.x - pose.x).hypot(p.y - pose.y)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }

    /// Costs of what the scan shows and the map does not, if the sensor was there.
    fn seen_from(&self, sensor: Pose2D, flipped: bool, scan: &Scan) -> Vec<u8> {
        let known = self.known();
        let walls: Vec<bool> = known.data().iter().map(|&c| c == LETHAL_OBSTACLE).collect();
        let ways = Ways::new(&known, BESIDE);
        let room = ways.room(&walls);
        let mut costs = vec![0; walls.len()];
        let (sin, cos) = sensor.yaw.sin_cos();
        for hit in &scan.hits {
            let (x, y) = (hit.x, if flipped { -hit.y } else { hit.y });
            let at = Point2D::new(sensor.x + cos * x - sin * y, sensor.y + sin * x + cos * y);
            if let Some(cell) = ways.cell(at).filter(|&c| ways.fits(room[c])) {
                costs[cell] = LETHAL_OBSTACLE;
            }
        }
        costs
    }

    /// Whether the robot could stand at the goal by the map alone.
    fn look_at_goal(&self, goal: Point2D, problems: &mut Vec<(Reason, Vec<Fix>)>) {
        let known = self.known();
        let zone = self.closed(&known);
        let costs = known.data().iter().zip(&zone);
        let fixed: Vec<bool> = costs.map(|(&c, z)| c == LETHAL_OBSTACLE || *z).collect();
        let ways = Ways::new(&known, self.config.robot_radius);
        let room = ways.room(&fixed);
        let Some(end) = ways.cell(goal) else { return };
        let tolerance = self.config.planner.tolerance;
        if ways.nearest(&room, end, tolerance, |_| true).is_none() {
            let (cell, distance) = ways.obstacle(&fixed, end);
            let instead = ways.roomy(&room, end, &ways.open(&room));
            let by = match known.data()[cell] {
                LETHAL_OBSTACLE => Obstacle::OnMap,
                _ => Obstacle::Zone,
            };
            let at = ways.point(cell);
            problems.push((
                Reason::GoalBlocked { by, at, distance },
                instead
                    .map(|c| Fix::MoveGoal(ways.point(c)))
                    .into_iter()
                    .collect(),
            ));
        }
    }

    fn scan_off_map(&self, scan: &Scan) -> Option<OffMap> {
        let map = MapAligner::new(&grid(&self.known()).ok()?);
        let points = alignment::thinned(&scan.hits);
        // The best near by, as the navigator corrects small errors.
        let near = |pose: Pose2D, points: &[Point2D]| {
            let (at, share) = map.settle(pose, points);
            let small = map.may_correct(pose, at);
            let at = if small && share > map.share(pose, points) {
                at
            } else {
                pose
            };
            (at, map.clear_share(at, points))
        };
        let (_, share) = near(scan.sensor, &points);
        if points.len() < 30 || share >= FITS.0 {
            return None;
        }
        let good = |s: f64| s >= FITS.1 && s >= share + FITS.2;
        let mut fixes = Vec::new();
        let mirrored: Vec<Point2D> = points.iter().map(|p| Point2D::new(p.x, -p.y)).collect();
        let (mirror, flipped) = near(scan.sensor, &mirrored);
        let mut sensor = None;
        // All headings here and round here, with a third of the points first.
        let few: Vec<Point2D> = points.iter().step_by(3).copied().collect();
        let mut starts = Vec::new();
        let steps = (SEARCH.0 / SEARCH.1) as i32;
        for (i, j) in (-steps..=steps).flat_map(|i| (-steps..=steps).map(move |j| (i, j))) {
            let (x, y) = (f64::from(i) * SEARCH.1, f64::from(j) * SEARCH.1);
            for k in 0..24 {
                let yaw = scan.sensor.yaw + f64::from(k) * std::f64::consts::TAU / 24.0;
                let at = Pose2D::new(scan.sensor.x + x, scan.sensor.y + y, normalize_angle(yaw));
                starts.push((map.rough_share(at, &few), x.hypot(y), at));
            }
        }
        // Of those that fit about equally well the nearest.
        starts.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.total_cmp(&b.1)));
        // Of neighbours, the best one is enough.
        let mut apart: Vec<Pose2D> = Vec::new();
        for (_, _, at) in starts {
            let same = |p: &Pose2D| {
                (p.x - at.x).hypot(p.y - at.y) < 1.5 * SEARCH.1
                    && normalize_angle(p.yaw - at.yaw).abs() < 0.4
            };
            if !apart.iter().any(same) {
                apart.push(at);
            }
            if apart.len() == 60 {
                break;
            }
        }
        let away = |p: &Pose2D| (p.x - scan.sensor.x).hypot(p.y - scan.sensor.y);
        let best = apart
            .into_iter()
            .map(|at| near(at, &points))
            .max_by(|a, b| (a.1 - 0.01 * away(&a.0)).total_cmp(&(b.1 - 0.01 * away(&b.0))));
        // One that is only turned is likelier than one elsewhere, as things that are
        // not on the map can fit there by chance.
        let turned = (0..24).map(|k| {
            let yaw = scan.sensor.yaw + f64::from(k) * std::f64::consts::TAU / 24.0;
            near(
                Pose2D::new(scan.sensor.x, scan.sensor.y, normalize_angle(yaw)),
                &points,
            )
        });
        let turned = turned
            .filter(|(at, _)| away(at) < SAME)
            .max_by(|a, b| a.1.total_cmp(&b.1));
        let best = match (best, turned) {
            (Some(best), Some(turned)) if turned.1 >= best.1 - ABOUT => Some(turned),
            (best, _) => best,
        };
        if let Some((at, fit)) = best.filter(|b| good(b.1)) {
            let by = normalize_angle(at.yaw - scan.sensor.yaw);
            if away(&at) < SAME && by.abs() > 0.35 {
                fixes.push(Fix::TurnSensor { by, share: fit });
            }
            // The sensor is somewhere on the robot.
            let robot = self.watch.state.map_or(scan.sensor, |s| s.pose);
            let pose = alignment::moved_along(scan.sensor, at, robot);
            fixes.push(Fix::MoveEstimate { pose, share: fit });
            sensor = Some((at, false));
        }
        if good(flipped) {
            fixes.insert(0, Fix::FlipSensor { share: flipped });
            sensor = Some((mirror, true));
        }
        (!fixes.is_empty() || share < 0.5 * FITS.0).then_some(OffMap {
            reason: Reason::ScanOffMap { share },
            fixes,
            sensor,
        })
    }

    /// The map without anything seen, as far as the global costmap reaches.
    fn known(&self) -> Costmap2D {
        let mut known = self.global.costmap().same_geometry();
        if let Some(large) = &self.large {
            if let Ok(part) = known_part(&large.source, &self.config.map, &known) {
                return part;
            }
        } else if let Some(layer) = self.global.layer::<StaticLayer>() {
            known.data_mut().copy_from_slice(layer.costs());
        }
        known
    }

    /// Which cells of `map` are in a zone to keep out of.
    fn closed(&self, map: &Costmap2D) -> Vec<bool> {
        let cells = 0..map.data().len();
        if self.zones.is_empty() {
            return vec![false; cells.len()];
        }
        cells
            .map(|c| {
                let (x, y) = map.map_to_world(c % map.width(), c / map.width());
                self.zones.is_closed(Point2D::new(x, y))
            })
            .collect()
    }

    /// `seen` are the costs of what the scans have shown. Whether the robot itself
    /// stands too close to something is only said if it is `sure` where it is.
    fn look_at_map(
        &self,
        goal: Point2D,
        here: Point2D,
        seen: Option<&[u8]>,
        sure: bool,
        problems: &mut Vec<(Reason, Vec<Fix>)>,
    ) {
        let known = self.known();
        let blocks = |c: u8| {
            c == LETHAL_OBSTACLE || (c == NO_INFORMATION && !self.config.planner.allow_unknown)
        };
        let walls: Vec<bool> = known.data().iter().map(|&c| blocks(c)).collect();
        let zone = self.closed(&known);
        let with = |a: &[bool], b: &[bool]| -> Vec<bool> {
            a.iter().zip(b).map(|(a, b)| *a || *b).collect()
        };
        let mut things = walls.clone();
        for (b, &s) in things.iter_mut().zip(seen.unwrap_or_default()) {
            *b |= s == LETHAL_OBSTACLE;
        }
        // What nobody can clear away, and with what was seen.
        let fixed = with(&walls, &zone);
        let both = with(&things, &zone);
        let ways = Ways::new(&known, self.config.robot_radius);
        let room = ways.room(&both);
        let what = |cell: usize| match known.data()[cell] {
            _ if zone[cell] && !walls[cell] => Obstacle::Zone,
            NO_INFORMATION if !both[cell] || !seen.is_some_and(|s| s[cell] == LETHAL_OBSTACLE) => {
                Obstacle::Unknown
            }
            c if blocks(c) => Obstacle::OnMap,
            _ => Obstacle::Seen,
        };
        let Some(start) = ways.cell(here) else { return };
        // On a large map the way may also lead out of the part that is held.
        let mut exits = Vec::new();
        if let Some(large) = &self.large {
            match large.graph.routes_to(goal) {
                Ok(routes) => {
                    let margin = self.config.inflation.inflation_radius + 2.0 * known.resolution();
                    let mut all = large.graph.exits(&routes, &known, margin);
                    all.sort_by(|a, b| a.cost.total_cmp(&b.cost));
                    exits.extend(all.iter().filter_map(|e| ways.cell(e.position)));
                }
                Err(_) if ways.cell(goal).is_none() => {
                    problems.extend(self.goal_blocked_afar(large, goal));
                    return;
                }
                Err(_) => {}
            }
        }
        // If it cannot get to any of them, what is wrong with the best one?
        let Some(end) = ways.cell(goal).or(exits.first().copied()) else {
            return;
        };

        // Where the planner would begin.
        let planner = &self.config.planner;
        let first = ways.nearest(&room, start, planner.start_tolerance, |_| true);
        let first = match first {
            Some(first) => first,
            None if sure => {
                let blocked = self.robot_blocked(&ways, &room, &both, start, end, what);
                // On from where it is to be driven.
                let there = match blocked.1.first() {
                    Some(Fix::MoveRobot(p)) => ways.cell(*p),
                    _ => None,
                };
                problems.push(blocked);
                let Some(there) = there else { return };
                there
            }
            None => {
                let near = ways.nearest(&room, start, OPEN.1, |_| true);
                let Some(near) = near else { return };
                near
            }
        };
        let reached = ways.reachable(&room, first);
        if exits.iter().any(|&c| reached[c]) {
            return;
        }
        // The zones that have to go for a way to open.
        let opening = |ways: &Ways, last: usize| {
            if !zone.contains(&true) {
                return None;
            }
            match self.clearing(ways, &things, &both, first, last)? {
                Fix::Clear(places) if !places.is_empty() => Some(Fix::OpenZones(places)),
                _ => None,
            }
        };
        // The nearest goal with a way to it, and one much nearer without, if there
        // is such a one: then something else is in the way as well.
        let instead = || {
            let there = ways.roomy(&room, end, &reached);
            let near = ways.roomy(&room, end, &ways.open(&room));
            let near = near.filter(|&c| {
                let far = there.map_or(f64::INFINITY, |t| ways.away(end, t));
                !reached[c] && far > ways.away(end, c) + OPEN.1
            });
            let both = near.into_iter().chain(there);
            let fixes: Vec<Fix> = both.map(|c| Fix::MoveGoal(ways.point(c))).collect();
            (fixes, near)
        };
        let mut last = match ways.nearest(&room, end, planner.tolerance, |_| true) {
            Some(last) => last,
            None => {
                let (cell, distance) = ways.obstacle(&both, end);
                let (mut fixes, near) = instead();
                if what(cell) == Obstacle::Seen {
                    let after = fixes.len().min(1);
                    let clear = self.clearing(&ways, &fixed, &both, first, end);
                    fixes.splice(after..after, clear);
                }
                fixes.extend(opening(&ways, end));
                let (by, at) = (what(cell), ways.point(cell));
                problems.push((Reason::GoalBlocked { by, at, distance }, fixes));
                let Some(near) = near else { return };
                near
            }
        };
        let mut way = ways.widest(&room, first, last);
        if ways.fits(way.1) {
            // It may start from nearby, but if it does not get away from there
            // that is the reason.
            if sure && !ways.fits(room[start]) && self.standing_still() {
                let told = |p: &(Reason, Vec<Fix>)| matches!(p.0, Reason::RobotBlocked { .. });
                if !problems.iter().any(told) {
                    problems.push(self.robot_blocked(&ways, &room, &both, start, end, what));
                }
            }
            return;
        }
        let inside = ways.reachable(&room, last).iter().filter(|&&c| c).count();
        if (inside as f64) * known.resolution().powi(2) < ENCLOSED {
            let (cell, _) = ways.obstacle(&both, end);
            let (mut fixes, near) = instead();
            let after = fixes.len().min(1);
            let clear = self.clearing(&ways, &fixed, &both, first, last);
            fixes.splice(after..after, clear);
            fixes.extend(opening(&ways, last));
            let (by, at) = (what(cell), ways.point(cell));
            problems.push((Reason::GoalEnclosed { by, at }, fixes));
            let Some(near) = near else { return };
            last = near;
            way = ways.widest(&room, first, last);
        }
        // To the edge of the cells, with some room to drive, rounded down.
        let smaller = |room: u32| {
            let radius = (f64::from(room).sqrt() - 0.5) * known.resolution() - 0.02;
            let radius = (radius * 100.0 + 1e-6).floor() / 100.0;
            let round = self.config.footprint.is_none();
            (round && radius >= 0.5 * self.config.robot_radius).then_some(radius)
        };
        let on_map = ways.widest(&ways.room(&fixed), first, last);
        let mut fixes = Vec::new();
        let mut also = None;
        let (by, at, width);
        if ways.fits(on_map.1) {
            // Where the best way through the map alone is shut, or else where
            // the widest way is narrowest.
            let shut = on_map.2.iter().find(|&&c| !ways.fits(room[c]));
            let open = way.1 > 0;
            by = Obstacle::Seen;
            at = shut.copied().filter(|_| !open).unwrap_or(way.0);
            width = if open { ways.width(&both, at) } else { 0.0 };
            fixes.extend(self.clearing(&ways, &fixed, &both, first, last));
            fixes.extend(opening(&ways, last));
        } else if let Some(way) = zone
            .contains(&true)
            .then(|| ways.widest(&ways.room(&walls), first, last))
            .filter(|w| ways.fits(w.1))
        {
            // The map leaves a way, but a zone lies on it.
            let room = ways.room(&fixed);
            let shut = way.2.iter().find(|&&c| !ways.fits(room[c]));
            let open = on_map.1 > 0;
            by = Obstacle::Zone;
            let narrow = shut.copied().filter(|_| !open).unwrap_or(on_map.0);
            width = if open {
                ways.width(&fixed, narrow)
            } else {
                0.0
            };
            at = ways.obstacle(&zone, narrow).0;
            if let Some(open) = opening(&ways, last) {
                fixes.push(open);
            } else {
                // Something that was seen shuts it as well.
                let zones = self.clearing(&ways, &walls, &fixed, first, last);
                fixes.extend(zones.and_then(|fix| match fix {
                    Fix::Clear(places) => Some(Fix::OpenZones(places)),
                    _ => None,
                }));
                let room = ways.room(&things);
                let shut = way.2.iter().find(|&&c| !ways.fits(room[c]));
                let clear = self.clearing(&ways, &walls, &things, first, last);
                also = shut.zip(clear).map(|(&shut, clear)| {
                    let reason = Reason::TooNarrow {
                        by: Obstacle::Seen,
                        at: ways.point(shut),
                        width: 0.0,
                        needed: 2.0 * self.config.robot_radius,
                    };
                    (reason, vec![clear])
                });
            }
        } else {
            // It is the map, whatever else was seen. Walls are seen a little
            // beside where they are on it.
            let on_map = ways.widest(&ways.room(&walls), first, last);
            at = on_map.0;
            by = what_is_known(known.data()[ways.obstacle(&walls, at).0]);
            let open = on_map.1 > 0;
            width = if open { ways.width(&walls, at) } else { 0.0 };
            if let Some(radius) = smaller(way.1) {
                fixes.push(Fix::SmallerRadius(radius));
            } else if let Some(radius) = smaller(on_map.1) {
                // Something that is not on the map shuts it somewhere else.
                let small = Ways::new(&known, radius);
                let shut = on_map.2.iter().copied().find(|&c| !small.fits(room[c]));
                let shut = shut.filter(|&c| ways.away(c, at) > 0.5);
                if let Some(shut) = shut {
                    let clear = self.clearing(&small, &fixed, &both, first, last);
                    let by = if clear.is_none() && zone[ways.obstacle(&both, shut).0] {
                        Obstacle::Zone
                    } else {
                        Obstacle::Seen
                    };
                    let fixes = clear.or_else(|| opening(&small, last));
                    let reason = Reason::TooNarrow {
                        by,
                        at: ways.point(shut),
                        width: 0.0,
                        needed: 2.0 * radius,
                    };
                    also = Some((reason, fixes.into_iter().collect()));
                }
                fixes.push(Fix::SmallerRadius(radius));
            }
        }
        problems.push((
            Reason::TooNarrow {
                by,
                at: ways.point(at),
                width,
                needed: 2.0 * self.config.robot_radius,
            },
            fixes,
        ));
        problems.extend(also);
    }

    /// The goal is beyond the part of the map that is held.
    fn goal_blocked_afar(&self, large: &LargeMap, goal: Point2D) -> Option<(Reason, Vec<Fix>)> {
        let resolution = large.source.layout().resolution;
        let cells = (2.0 * NEARBY / resolution).ceil() as usize;
        let (x, y) = (goal.x - NEARBY, goal.y - NEARBY);
        let around = Costmap2D::new(cells, cells, resolution, x, y, 0).ok()?;
        let around = known_part(&large.source, &self.config.map, &around).ok()?;
        let ways = Ways::new(&around, self.config.robot_radius);
        let zone = self.closed(&around);
        let costs = around.data().iter().zip(&zone);
        let blocked: Vec<bool> = costs.map(|(&c, z)| c == LETHAL_OBSTACLE || *z).collect();
        let (cell, distance) = ways.obstacle(&blocked, ways.cell(goal)?);
        let by = match around.data()[cell] {
            LETHAL_OBSTACLE => Obstacle::OnMap,
            _ => Obstacle::Zone,
        };
        let at = ways.point(cell);
        Some((Reason::GoalBlocked { by, at, distance }, vec![]))
    }

    fn robot_blocked(
        &self,
        ways: &Ways,
        room: &[u32],
        both: &[bool],
        start: usize,
        end: usize,
        what: impl Fn(usize) -> Obstacle,
    ) -> (Reason, Vec<Fix>) {
        let free = ways.reachable(room, end);
        let out = ways.roomy(room, start, &free);
        let out = out.or_else(|| ways.roomy(room, start, &ways.open(room)));
        let (cell, distance) = ways.obstacle(both, start);
        let (by, at) = (what(cell), ways.point(cell));
        let fixes = out.map(|c| Fix::MoveRobot(ways.point(c)));
        (
            Reason::RobotBlocked { by, at, distance },
            fixes.into_iter().collect(),
        )
    }

    fn standing_still(&self) -> bool {
        self.goals.is_empty() || self.path.is_empty() || self.standing > HEMMED_IN.0
    }

    /// What has to go of the things seen for a way to open.
    fn clearing(
        &self,
        ways: &Ways,
        fixed: &[bool],
        both: &[bool],
        first: usize,
        last: usize,
    ) -> Option<Fix> {
        let alone = ways.room(fixed);
        let way = ways.widest(&alone, first, last);
        if !ways.fits(way.1) {
            return None;
        }
        let mut left = both.to_vec();
        let mut places = Vec::new();
        for _ in 0..5 {
            let room = ways.room(&left);
            if ways.fits(ways.widest(&room, first, last).1) {
                return Some(Fix::Clear(places));
            }
            let shut = *way.2.iter().find(|&&c| !ways.fits(room[c]))?;
            // Everything that hangs together with what is in the way there.
            let gone: Vec<bool> = left.iter().zip(fixed).map(|(l, f)| *l && !f).collect();
            let from = ways.obstacle(&gone, shut).0;
            let blob = ways.together(&gone, from);
            let (mut x, mut y) = (0.0, 0.0);
            for &c in &blob {
                left[c] = false;
                let p = ways.point(c);
                (x, y) = (x + p.x, y + p.y);
            }
            let n = blob.len() as f64;
            places.push(Point2D::new(x / n, y / n));
        }
        None
    }
}

fn what_is_known(cost: u8) -> Obstacle {
    match cost {
        NO_INFORMATION => Obstacle::Unknown,
        _ => Obstacle::OnMap,
    }
}

/// A scan that does not fit the map.
struct OffMap {
    reason: Reason,
    fixes: Vec<Fix>,
    /// Where the sensor is with the first fix, and whether its scans have to be
    /// mirrored.
    sensor: Option<(Pose2D, bool)>,
}

/// Room and ways on a grid. Room is the square of the distance to the nearest
/// obstacle, in cells.
pub(super) struct Ways {
    width: usize,
    height: usize,
    resolution: f64,
    origin: Point2D,
    /// The robot fits where there is more room than this.
    least: f64,
}

const FAR: u32 = u32::MAX / 4;

impl Ways {
    pub(super) fn new(map: &Costmap2D, radius: f64) -> Self {
        Self {
            width: map.width(),
            height: map.height(),
            resolution: map.resolution(),
            origin: Point2D::new(map.origin_x(), map.origin_y()),
            least: (radius / map.resolution()).powi(2) + 1e-9,
        }
    }

    fn fits(&self, room: u32) -> bool {
        f64::from(room) > self.least
    }

    fn cell(&self, p: Point2D) -> Option<usize> {
        let x = ((p.x - self.origin.x) / self.resolution).floor();
        let y = ((p.y - self.origin.y) / self.resolution).floor();
        let inside = x >= 0.0 && y >= 0.0 && x < self.width as f64 && y < self.height as f64;
        inside.then(|| y as usize * self.width + x as usize)
    }

    fn point(&self, cell: usize) -> Point2D {
        Point2D::new(
            self.origin.x + ((cell % self.width) as f64 + 0.5) * self.resolution,
            self.origin.y + ((cell / self.width) as f64 + 0.5) * self.resolution,
        )
    }

    /// Squares of the distances to the nearest obstacle (Felzenszwalb and
    /// Huttenlocher, 2012).
    pub(super) fn room(&self, blocked: &[bool]) -> Vec<u32> {
        let mut room: Vec<u32> = blocked.iter().map(|&b| if b { 0 } else { FAR }).collect();
        let mut line = Vec::new();
        for x in 0..self.width {
            line.clear();
            line.extend((0..self.height).map(|y| room[y * self.width + x]));
            for (y, d) in squares(&line).into_iter().enumerate() {
                room[y * self.width + x] = d;
            }
        }
        for row in room.chunks_exact_mut(self.width) {
            let done = squares(row);
            row.copy_from_slice(&done);
        }
        room
    }

    fn steps(&self, cell: usize) -> impl Iterator<Item = usize> + '_ {
        let (x, y) = ((cell % self.width) as i64, (cell / self.width) as i64);
        let around = (-1..=1).flat_map(|j| (-1..=1).map(move |i| (i, j)));
        around.filter_map(move |(i, j)| {
            let (x, y) = (x + i, y + j);
            let inside = x >= 0 && y >= 0 && x < self.width as i64 && y < self.height as i64;
            ((i, j) != (0, 0) && inside).then(|| y as usize * self.width + x as usize)
        })
    }

    fn away(&self, a: usize, b: usize) -> f64 {
        let (a, b) = (self.point(a), self.point(b));
        (a.x - b.x).hypot(a.y - b.y)
    }

    /// The nearest cell where the robot fits, within `reach` \[m\].
    fn nearest(
        &self,
        room: &[u32],
        cell: usize,
        reach: f64,
        good: impl Fn(usize) -> bool,
    ) -> Option<usize> {
        let fine = |c: &usize| self.fits(room[*c]) && good(*c) && self.away(*c, cell) <= reach;
        let n = (reach / self.resolution).ceil() as usize;
        let (x, y) = (cell % self.width, cell / self.width);
        let rows = y.saturating_sub(n)..(y + n + 1).min(self.height);
        let columns = x.saturating_sub(n)..(x + n + 1).min(self.width);
        rows.flat_map(|y| columns.clone().map(move |x| y * self.width + x))
            .filter(fine)
            .min_by(|a, b| self.away(*a, cell).total_cmp(&self.away(*b, cell)))
    }

    /// The nearest of the cells `free`, with some room to spare if there is
    /// such a one.
    fn roomy(&self, room: &[u32], cell: usize, free: &[bool]) -> Option<usize> {
        let least = (self.least.sqrt() + SPARE / self.resolution).powi(2);
        let good = |c| free[c] && f64::from(room[c]) > least;
        self.nearest(room, cell, NEARBY, good)
            .or_else(|| self.nearest(room, cell, NEARBY, |c| free[c]))
    }

    /// Where the robot can get to from the nearest free cell.
    fn reachable(&self, room: &[u32], from: usize) -> Vec<bool> {
        let mut seen = vec![false; room.len()];
        let mut queue: Vec<usize> = self
            .nearest(room, from, NEARBY, |_| true)
            .into_iter()
            .collect();
        while let Some(c) = queue.pop() {
            if !std::mem::replace(&mut seen[c], true) {
                queue.extend(self.steps(c).filter(|&n| !seen[n] && self.fits(room[n])));
            }
        }
        seen
    }

    /// All places that the robot can move about in, not just turn.
    fn open(&self, room: &[u32]) -> Vec<bool> {
        let least = OPEN.0 / self.resolution.powi(2);
        let (mut seen, mut open) = (vec![false; room.len()], vec![false; room.len()]);
        for from in 0..room.len() {
            if seen[from] || !self.fits(room[from]) {
                continue;
            }
            seen[from] = true;
            let (mut all, mut k) = (vec![from], 0);
            while k < all.len() {
                for n in self.steps(all[k]) {
                    if self.fits(room[n]) && !std::mem::replace(&mut seen[n], true) {
                        all.push(n);
                    }
                }
                k += 1;
            }
            if all.len() as f64 >= least {
                all.iter().for_each(|&c| open[c] = true);
            }
        }
        open
    }

    /// The way with the most room at its narrowest cell: that cell, the room
    /// there, and the way.
    fn widest(&self, room: &[u32], from: usize, to: usize) -> (usize, u32, Vec<usize>) {
        let mut back = vec![usize::MAX; room.len()];
        let mut queue = BinaryHeap::from([(room[from], 0i64, from, from)]);
        while let Some((least, steps, cell, before)) = queue.pop() {
            if back[cell] != usize::MAX {
                continue;
            }
            back[cell] = before;
            if cell == to {
                break;
            }
            let next = self.steps(cell).filter(|&n| back[n] == usize::MAX);
            queue.extend(next.map(|n| (least.min(room[n]), steps - 1, n, cell)));
        }
        let mut way = vec![to];
        while way[way.len() - 1] != from {
            way.push(back[way[way.len() - 1]]);
        }
        way.reverse();
        let narrowest = way.iter().copied().min_by_key(|&c| room[c]).unwrap_or(from);
        (narrowest, room[narrowest], way)
    }

    /// The nearest obstacle and its distance, from centre to centre \[m\].
    fn obstacle(&self, blocked: &[bool], cell: usize) -> (usize, f64) {
        let all = (0..blocked.len()).filter(|&c| blocked[c]);
        let near = all
            .map(|c| (c, self.away(c, cell)))
            .min_by(|a, b| a.1.total_cmp(&b.1));
        near.unwrap_or((cell, f64::INFINITY))
    }

    /// Free width across a cell, from edge to edge \[m\].
    fn width(&self, blocked: &[bool], cell: usize) -> f64 {
        let (side, distance) = self.obstacle(blocked, cell);
        let (at, from) = (self.point(cell), self.point(side));
        let way = ((at.x - from.x) / distance, (at.y - from.y) / distance);
        // Straight on to the other side, or as much room again if nothing is
        // near there.
        let mut far = 0.0;
        while far < distance + 2.0 * self.resolution {
            far += 0.5 * self.resolution;
            let p = Point2D::new(at.x + far * way.0, at.y + far * way.1);
            let Some(c) = self.cell(p) else { break };
            if blocked[c] {
                return self.away(side, c) - self.resolution;
            }
        }
        2.0 * distance - self.resolution
    }

    /// The cells set that hang together with this one, over gaps of one cell.
    fn together(&self, set: &[bool], from: usize) -> Vec<usize> {
        let mut seen = vec![false; set.len()];
        let (mut queue, mut found) = (vec![from], Vec::new());
        while let Some(c) = queue.pop() {
            if std::mem::replace(&mut seen[c], true) {
                continue;
            }
            found.push(c);
            for n in self.steps(c) {
                if set[n] {
                    queue.push(n);
                }
                queue.extend(self.steps(n).filter(|&m| set[m] && !seen[m]));
            }
        }
        found
    }
}

/// For each place the least of `line[k] + (place - k)^2`.
fn squares(line: &[u32]) -> Vec<u32> {
    let value = |k: usize| i64::from(line[k]) + (k * k) as i64;
    let mut hull: Vec<(usize, i64)> = Vec::new();
    for k in (0..line.len()).filter(|&k| line[k] < FAR) {
        // From where on this one is less than the one before.
        let mut from = 0;
        while let Some(&(j, since)) = hull.last() {
            from = (value(k) - value(j)).div_euclid(2 * (k - j) as i64) + 1;
            if from > since {
                break;
            }
            hull.pop();
            from = 0;
        }
        hull.push((k, from));
    }
    let mut at = 0;
    (0..line.len())
        .map(|x| {
            while at + 1 < hull.len() && hull[at + 1].1 <= x as i64 {
                at += 1;
            }
            hull.get(at).map_or(FAR, |&(k, _)| {
                let d = x.abs_diff(k) as u32;
                line[k] + d * d
            })
        })
        .collect()
}
