//! Somebody drives the robot with a stick, and the [`Navigator`] keeps it from running into
//! things, as `AssistedTeleop` of Nav2 does.
//!
//! [`Navigator::drive_by_hand`] begins it, in place of whatever the robot was doing, and
//! [`Navigator::steer`] says what the stick says. The robot turns as it is told and drives as fast
//! as there is room for, never of its own accord: pushed at a wall it stops in front of it and can
//! still be turned away. [`Navigator::by_hand`] says what holds it back. If nothing comes from the
//! stick any more, the robot stops. That needs no map: see [`Navigator::without_map`].
//!
//! ```
//! use rust_robotics::core::{Point2D, Pose2D};
//! use rust_robotics::navigation::{Navigator, NavigatorConfig, OccupancyMap, RobotState, Scan};
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let cells = vec![0; 10_000];
//! let map = OccupancyMap {
//!     width: 100,
//!     height: 100,
//!     resolution: 0.05,
//!     origin: Point2D::new(0.0, 0.0),
//!     cells: &cells,
//! };
//! let mut navigator = Navigator::new(NavigatorConfig::default(), &map)?;
//! // A wall 0.3 m ahead.
//! let pose = Pose2D::new(2.0, 2.0, 0.0);
//! let hits = (-20..=20).map(|k| Point2D::new(0.3, 0.02 * f64::from(k))).collect();
//! navigator.observe_scan(&Scan { sensor: pose, time: 0.0, hits, misses: Vec::new() });
//! navigator.drive_by_hand(None, 0.5)?;
//! navigator.steer(0.5, 0.0)?;
//! let state = RobotState { pose, linear: 0.0, angular: 0.0, time: 0.0 };
//! assert!(navigator.update(&state).linear < 0.1);
//! let hindrance = navigator.by_hand().and_then(|h| h.hindrance);
//! println!("{}", hindrance.unwrap()); // held back by something at (2.30, 2.00), 0.30 m from ...
//! # Ok(())
//! # }
//! ```

use std::fmt;

use rust_robotics_control::regulated_pure_pursuit::unicycle_step;

use super::*;

/// How far ahead it looks \[s\], and in which steps.
const AHEAD: (f64, f64) = (1.2, 0.1);
/// It is kept this far from what it sees \[m\], or as far as it is if that is less.
const MARGIN: f64 = 0.05;
/// The speed is tried in so many steps.
const STEPS: u32 = 20;
/// Slower than this part of what was asked for, something holds it back.
const HELD: f64 = 0.9;

/// What keeps a robot that is driven by hand from doing as it is told.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum Hindrance {
    /// It would run into this, which is so far from its centre \[m\].
    Something { at: Point2D, distance: f64 },
    /// Likewise, and that is on the move.
    SomethingMoving { at: Point2D, distance: f64 },
    /// It would get into a [zone](zones) that is closed to it here.
    Zone { at: Point2D },
}

impl Hindrance {
    /// Where it is on the map.
    pub fn at(&self) -> Point2D {
        match *self {
            Self::Something { at, .. } | Self::SomethingMoving { at, .. } | Self::Zone { at } => at,
        }
    }
}

impl fmt::Display for Hindrance {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (what, at, distance) = match self {
            Self::Something { at, distance } => ("something", at, distance),
            Self::SomethingMoving { at, distance } => ("something that moves", at, distance),
            Self::Zone { at } => {
                let Point2D { x, y } = at;
                return write!(f, "held back by a zone that is closed, at ({x:.2}, {y:.2})");
            }
        };
        write!(
            f,
            "held back by {what} at ({:.2}, {:.2}), {distance:.2} m from the robot's centre",
            at.x, at.y
        )
    }
}

/// How it goes while somebody [drives by hand](Navigator::drive_by_hand).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ByHand {
    /// What the stick says \[m/s\], \[rad/s\]: nothing if that is too old.
    pub wanted: (f64, f64),
    /// What keeps the robot from it.
    pub hindrance: Option<Hindrance>,
    /// For how long already, and for how long it may go on \[s\].
    pub time: f64,
    pub left: Option<f64>,
}

#[derive(Debug)]
pub(super) struct Hand {
    allowed: Option<f64>,
    good_for: f64,
    began: Option<f64>,
    now: f64,
    /// The last from the stick, and when that was first heeded.
    stick: ((f64, f64), Option<f64>),
    hindrance: Option<Hindrance>,
}

impl Hand {
    fn wanted(&self) -> (f64, f64) {
        match self.stick.1 {
            Some(since) if self.now - since > self.good_for => (0.0, 0.0),
            _ => self.stick.0,
        }
    }

    fn time(&self) -> f64 {
        self.began.map_or(0.0, |b| self.now - b)
    }
}

impl Navigator {
    /// Somebody takes over and [steers](Self::steer), in place of any goals. What the stick says is
    /// good for `good_for` seconds: the robot stops if nothing comes after that. After `time` \[s\],
    /// if there is one, the status is [`Failed`](NavigationStatus::Failed), and
    /// [`Reached`](NavigationStatus::Reached) after [`let_go`](Self::let_go).
    ///
    /// Like any drive this needs scans and a pose; without them the robot stands still.
    pub fn drive_by_hand(&mut self, time: Option<f64>, good_for: f64) -> RoboticsResult<()> {
        if !(good_for > 0.0 && time.map_or(true, |t| t.is_finite() && t > 0.0)) {
            return Err(invalid("driving by hand needs times above 0"));
        }
        self.finish(NavigationStatus::Driving);
        self.begin_goal();
        self.hand = Some(Hand {
            allowed: time,
            good_for,
            began: None,
            now: 0.0,
            stick: ((0.0, 0.0), None),
            hindrance: None,
        });
        Ok(())
    }

    /// What the stick says: speed \[m/s\], negative for backwards, and rate of turn \[rad/s\]. It is
    /// kept to the fastest that the [controller](NavigatorConfig::controller) drives, backwards
    /// too. Does nothing unless somebody [drives by hand](Self::drive_by_hand).
    pub fn steer(&mut self, linear: f64, angular: f64) -> RoboticsResult<()> {
        if !(linear.is_finite() && angular.is_finite()) {
            return Err(invalid("a speed has to be finite"));
        }
        let c = &self.config.controller;
        let (v, w) = (c.vx_max, c.wz_max);
        if let Some(hand) = &mut self.hand {
            hand.stick = ((linear.clamp(-v, v), angular.clamp(-w, w)), None);
        }
        Ok(())
    }

    /// Whoever drove by hand is done: the robot stops, and has
    /// [`Reached`](NavigationStatus::Reached) what it should.
    pub fn let_go(&mut self) {
        if self.hand.is_some() {
            self.finish(NavigationStatus::Reached);
        }
    }

    /// How it goes, as long as somebody [drives by hand](Self::drive_by_hand).
    pub fn by_hand(&self) -> Option<ByHand> {
        self.hand.as_ref().map(|h| ByHand {
            wanted: h.wanted(),
            hindrance: h.hindrance,
            time: h.time(),
            left: h.allowed.map(|a| (a - h.time()).max(0.0)),
        })
    }

    /// Whether the time is not over yet. That also passes without sensors.
    pub(super) fn may_go_on_by_hand(&mut self, time: f64) -> bool {
        let Some(hand) = self.hand.as_mut().filter(|_| time.is_finite()) else {
            return true;
        };
        hand.began.get_or_insert(time);
        hand.stick.1.get_or_insert(time);
        hand.now = time;
        hand.hindrance = None;
        if hand.allowed.map_or(true, |a| hand.time() < a) {
            return true;
        }
        self.finish(NavigationStatus::Failed);
        false
    }

    /// As the stick says, as far as there is room.
    pub(super) fn go_by_hand(&mut self, state: &RobotState) -> (f64, f64) {
        self.status = NavigationStatus::Driving;
        let wanted = self.hand.as_ref().map_or((0.0, 0.0), Hand::wanted);
        let (c, dt) = (&self.config.controller, self.period());
        let (dv, dw) = (c.ax_max * dt, c.az_max * dt);
        let command = self.keep_to_limit((
            wanted.0.clamp(self.last.0 - dv, self.last.0 + dv),
            wanted.1.clamp(self.last.1 - dw, self.last.1 + dw),
        ));
        let moving = self.moving_obstacles(state.time);
        let pending: Vec<(f64, f64)> = self.pending.iter().copied().collect();
        let motion = MotionState {
            pose: state.pose,
            linear: state.linear,
            angular: state.angular,
            pending: &pending,
        };
        // Where it is once this command takes effect.
        let step = |p: Pose2D, c: &(f64, f64)| unicycle_step(p, c.0, c.1, dt);
        let from = pending.iter().fold(state.pose, step);
        let (v, w) = command;
        let part = |k: u32| 1.0 - f64::from(k) / f64::from(STEPS);
        let slower = (0..=STEPS).map(|k| (part(k) * v, w));
        let turning = (1..=STEPS).map(|k| (0.0, part(k) * w));
        let found = slower.chain(turning).find(|&c| {
            self.first_blocked(from, c).is_none() && self.monitor.allows(&motion, c, &moving)
        });
        let found = found.unwrap_or((0.0, 0.0));
        let held = |wanted: f64, got: f64, still: f64| {
            wanted.abs() > still && got.abs() < HELD * wanted.abs()
        };
        if held(v, found.0, STILL.0) || held(w, found.1, STILL.1) {
            // As it would be if it did as it is told.
            let hindrance = self.hindrance(from, wanted, &moving);
            if let Some(hand) = &mut self.hand {
                hand.hindrance = hindrance;
            }
        }
        self.watch.command(command, found);
        found
    }

    /// Where it would first be in something, going on like this.
    fn first_blocked(&self, from: Pose2D, command: (f64, f64)) -> Option<Pose2D> {
        let map = self.local.costmap();
        let blocked = |p: &Pose2D, limit: u8| {
            let cost = map.cost_at_world(p.x, p.y);
            cost.is_some_and(|c| c >= limit && c != NO_INFORMATION)
        };
        // Out of a tight place any way is good that leads through nothing.
        let tight = blocked(&from, INSCRIBED_INFLATED_OBSTACLE) || !self.corners_fit(from);
        let limit = match tight {
            true => LETHAL_OBSTACLE,
            false => INSCRIBED_INFLATED_OBSTACLE,
        };
        let fixed = self.scan.as_ref().map_or(&[][..], |s| &s.fixed);
        let room = |p| self.monitor.clearance(p, fixed);
        // Not on the spot, where nothing changes but for rounding.
        let need = MARGIN.min(room(from) - 1e-6);
        let count = (AHEAD.0 / AHEAD.1).round() as usize;
        let way = std::iter::successors(Some(from), |p| {
            Some(unicycle_step(*p, command.0, command.1, AHEAD.1))
        });
        way.skip(1)
            .take(count)
            .find(|p| blocked(p, limit) || (!tight && !self.corners_fit(*p)) || room(*p) < need)
    }

    fn hindrance(
        &self,
        from: Pose2D,
        command: (f64, f64),
        moving: &[MovingObstacle],
    ) -> Option<Hindrance> {
        let here = self.pose.unwrap_or(from);
        let here = Point2D::new(here.x, here.y);
        // The same as above, and a little farther on.
        let there = self.first_blocked(from, command).unwrap_or_else(|| {
            let ahead = |p, _| unicycle_step(p, command.0, command.1, AHEAD.1);
            (0..4).fold(from, ahead)
        });
        let there = Point2D::new(there.x, there.y);
        let reach = self.reach() + 0.15;
        let nearest = |points: &mut dyn Iterator<Item = (Point2D, f64)>| {
            points
                .map(|(p, r)| (p, distance(p, there) - r))
                .filter(|(_, d)| *d < reach)
                .min_by(|a, b| a.1.total_cmp(&b.1))
        };
        let seen = nearest(&mut self.scan.iter().flat_map(|s| &s.fixed).map(|&p| (p, 0.0)));
        let moves = nearest(&mut moving.iter().map(|o| (o.position, o.radius)));
        // Paths are kept away from a zone as from a wall.
        let rings = (0..=8).map(|k| f64::from(k) / 8.0 * reach);
        let around = rings.flat_map(|r| {
            (0..16).map(move |k| {
                let (sin, cos) = (f64::from(k) * std::f64::consts::PI / 8.0).sin_cos();
                Point2D::new(there.x + r * cos, there.y + r * sin)
            })
        });
        let zone = || around.into_iter().find(|p| self.zones.is_closed(*p));
        let zone = (!self.zones.is_empty()).then(zone).flatten();
        match (seen, moves) {
            (s, Some((at, d))) if s.map_or(true, |s| d < s.1) => {
                let distance = distance(at, here);
                Some(Hindrance::SomethingMoving { at, distance })
            }
            (Some((at, _)), _) => {
                let distance = distance(at, here);
                Some(Hindrance::Something { at, distance })
            }
            _ if zone.is_some() => zone.map(|at| Hindrance::Zone { at }),
            // Seen before, and not any more.
            _ => self
                .first_blocked(from, command)
                .map(|_| Hindrance::Something {
                    at: there,
                    distance: distance(there, here),
                }),
        }
    }
}
