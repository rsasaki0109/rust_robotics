//! Collision monitor that knows where obstacles are going.
//!
//! [`CollisionMonitor`] takes every sensor point for a fixed one. For a
//! person walking towards the robot's side that is the wrong answer: it
//! stops the robot in their way. [`EvasiveMonitor`] leaves fixed points to
//! that monitor, but plays moving obstacles forward along with the robot. If
//! they would meet, it compares slowing down, stopping, and driving out of the
//! way, and picks what puts contact off longest.

use rust_robotics_core::{Point2D, Pose2D, RoboticsError, RoboticsResult};

use crate::collision_monitor::{CollisionMonitor, CollisionMonitorConfig};
use crate::moving_obstacle_tracker::MovingObstacle;
use crate::regulated_pure_pursuit::unicycle_step;

/// Yaw rate of the turning escapes, as a share of `wz_max`.
const TURNS: [f64; 3] = [0.0, 0.5, -0.5];

/// Parameters of [`EvasiveMonitor`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EvasiveMonitorConfig {
    /// Monitor for the points that do not move; its radius is used for the
    /// moving ones too.
    pub fixed: CollisionMonitorConfig,
    /// Look this far ahead for moving obstacles \[s\].
    pub horizon: f64,
    /// Control period \[s\].
    pub dt: f64,
    /// Forward speed of an escape \[m/s\].
    pub vx_max: f64,
    /// Reverse speed of an escape, negative or zero \[m/s\].
    pub vx_min: f64,
    /// Top yaw rate \[rad/s\].
    pub wz_max: f64,
    /// Linear acceleration limit \[m/s^2\].
    pub ax_max: f64,
    /// Angular acceleration limit \[rad/s^2\].
    pub az_max: f64,
}

impl Default for EvasiveMonitorConfig {
    /// The robot of [`DiffDriveMppiConfig`](crate::diff_drive_mppi::DiffDriveMppiConfig).
    fn default() -> Self {
        Self {
            fixed: CollisionMonitorConfig::default(),
            horizon: 1.2,
            dt: 0.05,
            vx_max: 0.5,
            vx_min: -0.35,
            wz_max: 1.9,
            ax_max: 2.5,
            az_max: 3.2,
        }
    }
}

/// What the robot knows about its own motion when it picks a command.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotionState<'a> {
    pub pose: Pose2D,
    /// Measured forward speed \[m/s\].
    pub linear: f64,
    /// Measured yaw rate \[rad/s\].
    pub angular: f64,
    /// Commands sent but not yet carried out, oldest first, one per period.
    pub pending: &'a [(f64, f64)],
}

/// Time of the first contact \[s\] (infinite if none) and smallest gap \[m\].
type Outcome = (f64, f64);

/// Keeps a command from running into fixed points and moving obstacles.
#[derive(Debug, Clone, PartialEq)]
pub struct EvasiveMonitor {
    config: EvasiveMonitorConfig,
    fixed: CollisionMonitor,
}

impl EvasiveMonitor {
    /// Fails if a parameter is out of range.
    pub fn new(config: EvasiveMonitorConfig) -> RoboticsResult<Self> {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if ![
            config.horizon,
            config.dt,
            config.vx_max,
            config.wz_max,
            config.ax_max,
            config.az_max,
        ]
        .into_iter()
        .all(positive)
            || !(config.vx_min.is_finite() && config.vx_min <= 0.0)
        {
            return Err(RoboticsError::InvalidParameter(
                "evasive monitor parameters are out of range".into(),
            ));
        }
        Ok(Self {
            config,
            fixed: CollisionMonitor::new(config.fixed)?,
        })
    }

    /// For a robot that is not round; see [`CollisionMonitor::with_outline`].
    pub fn with_outline(mut self, corners: &[Point2D]) -> RoboticsResult<Self> {
        self.fixed = self.fixed.with_outline(corners)?;
        Ok(self)
    }

    /// Whether at least one of `points` is within `margin` \[m\] of a robot at
    /// `pose`.
    pub fn is_near(&self, pose: Pose2D, points: &[Point2D], margin: f64) -> bool {
        let reach = self.config.fixed.robot_radius + margin;
        let points = to_robot(pose, points);
        points.iter().any(|&p| self.fixed.distance(p) < reach)
    }

    /// The configuration in use.
    pub fn config(&self) -> &EvasiveMonitorConfig {
        &self.config
    }

    /// Whether some of `points` are inside a robot at `pose` already. It can
    /// then only get away with [`limit_escape`](Self::limit_escape).
    pub fn is_touching(&self, pose: Pose2D, points: &[Point2D]) -> bool {
        self.fixed.depth(&to_robot(pose, points)).is_some()
    }

    /// The command to send instead of `command`. `points` are the sensor
    /// points that do not belong to `moving` (see [`fixed_points`]);
    /// everything is in the frame of `state.pose` and at the present time.
    pub fn limit(
        &self,
        state: &MotionState<'_>,
        command: (f64, f64),
        points: &[Point2D],
        moving: &[MovingObstacle],
    ) -> (f64, f64) {
        self.limit_with(state, command, points, moving, false)
    }

    /// Like [`limit`](Self::limit), for getting out of a tight place: see
    /// [`CollisionMonitor::limit_escape`].
    pub fn limit_escape(
        &self,
        state: &MotionState<'_>,
        command: (f64, f64),
        points: &[Point2D],
        moving: &[MovingObstacle],
    ) -> (f64, f64) {
        self.limit_with(state, command, points, moving, true)
    }

    /// From the robot to the nearest of `points` on the map \[m\]: negative if that is inside, and
    /// infinite without any.
    pub fn clearance(&self, pose: Pose2D, points: &[Point2D]) -> f64 {
        let away = points.iter().map(|&p| self.fixed.distance_from(pose, p));
        away.fold(f64::INFINITY, f64::min) - self.config.fixed.robot_radius
    }

    /// Whether `command` leads into nothing that moves any sooner than standing would. For a robot
    /// that somebody else steers, and that is not to step aside by itself.
    pub fn allows(
        &self,
        state: &MotionState<'_>,
        command: (f64, f64),
        moving: &[MovingObstacle],
    ) -> bool {
        let first = |command| self.outcome(state, command, moving).0;
        command.0 == 0.0 || first(command) >= first((0.0, command.1))
    }

    fn limit_with(
        &self,
        state: &MotionState<'_>,
        command: (f64, f64),
        points: &[Point2D],
        moving: &[MovingObstacle],
        escape: bool,
    ) -> (f64, f64) {
        let points = to_robot(state.pose, points);
        let command = if escape {
            self.fixed.limit_escape(command.0, command.1, &points)
        } else {
            self.fixed.limit(command.0, command.1, &points)
        };
        let mut best = (command, self.outcome(state, command, moving));
        if best.1 .0 == f64::INFINITY {
            return command;
        }
        let c = &self.config;
        let slower = [0.75, 0.5, 0.25, 0.0].map(|s| (s * command.0, s * command.1));
        let escapes = [c.vx_max, c.vx_min].into_iter().flat_map(|v| {
            std::iter::once(command.1)
                .chain(TURNS.map(|t| t * c.wz_max))
                .map(move |w| (v, w))
        });
        let free = |o: &(f64, f64)| self.fixed.time_to_collision(o.0, o.1, &points).is_none();
        for option in slower.into_iter().chain(escapes.filter(free)) {
            let outcome = self.outcome(state, option, moving);
            let later = outcome.0 > best.1 .0 + 1e-9;
            let wider =
                outcome.0.is_finite() && outcome.0 == best.1 .0 && outcome.1 > best.1 .1 + 0.01;
            if later || wider {
                best = (option, outcome);
            }
        }
        best.0
    }

    /// Plays the pending commands and then `command` against `moving`.
    fn outcome(
        &self,
        state: &MotionState<'_>,
        command: (f64, f64),
        moving: &[MovingObstacle],
    ) -> Outcome {
        let c = &self.config;
        let (mut pose, mut speeds) = (state.pose, (state.linear, state.angular));
        let (mut first, mut closest) = (f64::INFINITY, f64::INFINITY);
        for k in 0..(c.horizon / c.dt).round() as usize {
            let target = state.pending.get(k).copied().unwrap_or(command);
            (pose, speeds) = drive(pose, speeds, target, (c.ax_max, c.az_max), c.dt);
            let time = (k + 1) as f64 * c.dt;
            for o in moving {
                let there = o.at(time);
                let away = self.fixed.distance_from(pose, there);
                let gap = away - o.radius - c.fixed.robot_radius;
                closest = closest.min(gap);
                if gap < 0.0 {
                    first = first.min(time);
                }
            }
        }
        (first, closest)
    }
}

/// Pose and speeds after `dt` of approaching the `target` speeds within the
/// acceleration limits.
pub(crate) fn drive(
    pose: Pose2D,
    speeds: (f64, f64),
    target: (f64, f64),
    (ax_max, az_max): (f64, f64),
    dt: f64,
) -> (Pose2D, (f64, f64)) {
    let v = speeds.0 + (target.0 - speeds.0).clamp(-ax_max * dt, ax_max * dt);
    let w = speeds.1 + (target.1 - speeds.1).clamp(-az_max * dt, az_max * dt);
    (unicycle_step(pose, v, w, dt), (v, w))
}

/// The points that are not on one of the `moving` obstacles, which must be
/// given at the time of the scan. `margin` allows for tracking error \[m\].
pub fn fixed_points(points: &[Point2D], moving: &[MovingObstacle], margin: f64) -> Vec<Point2D> {
    let on_one = |p: &Point2D| {
        moving
            .iter()
            .any(|o| (o.position.x - p.x).hypot(o.position.y - p.y) < o.radius + margin)
    };
    points.iter().filter(|p| !on_one(p)).copied().collect()
}

fn to_robot(pose: Pose2D, points: &[Point2D]) -> Vec<Point2D> {
    let (s, c) = pose.yaw.sin_cos();
    points
        .iter()
        .map(|p| {
            let (dx, dy) = (p.x - pose.x, p.y - pose.y);
            Point2D::new(c * dx + s * dy, c * dy - s * dx)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn monitor() -> EvasiveMonitor {
        EvasiveMonitor::new(EvasiveMonitorConfig::default()).unwrap()
    }

    fn at(pose: Pose2D, linear: f64) -> MotionState<'static> {
        MotionState {
            pose,
            linear,
            angular: 0.0,
            pending: &[],
        }
    }

    fn walker(x: f64, y: f64, vx: f64, vy: f64) -> MovingObstacle {
        MovingObstacle {
            position: Point2D::new(x, y),
            velocity: (vx, vy),
            radius: 0.2,
            turns: None,
        }
    }

    #[test]
    fn tells_how_much_room_there_is() {
        let (m, r) = (monitor(), monitor().config().fixed.robot_radius);
        let points = [Point2D::new(1.0, 0.0), Point2D::new(0.0, -2.0)];
        assert!((m.clearance(Pose2D::origin(), &points) - (1.0 - r)).abs() < 1e-9);
        assert!(m.clearance(Pose2D::new(1.0, 0.1, 0.0), &points) < 0.0);
        assert_eq!(m.clearance(Pose2D::origin(), &[]), f64::INFINITY);
    }

    #[test]
    fn allows_what_is_no_worse_than_standing() {
        let (m, state) = (monitor(), at(Pose2D::origin(), 0.0));
        let ahead = [walker(0.9, 0.0, 0.0, 0.0)];
        assert!(!m.allows(&state, (0.5, 0.0), &ahead));
        assert!(m.allows(&state, (-0.5, 0.0), &ahead));
        assert!(m.allows(&state, (0.0, 1.0), &ahead));
        assert!(m.allows(&state, (0.5, 0.0), &[]));
    }

    /// Smallest gap when the monitor limits a constant command for 3 s.
    fn closest(command: (f64, f64), mut o: MovingObstacle, wall: &[Point2D]) -> f64 {
        let monitor = monitor();
        let c = *monitor.config();
        let (mut pose, mut speeds) = (Pose2D::origin(), command);
        let mut closest = f64::INFINITY;
        for _ in 0..60 {
            let state = MotionState {
                pose,
                linear: speeds.0,
                angular: speeds.1,
                pending: &[],
            };
            let sent = monitor.limit(&state, command, wall, &[o]);
            (pose, speeds) = drive(pose, speeds, sent, (c.ax_max, c.az_max), c.dt);
            o.position.x += o.velocity.0 * c.dt;
            o.position.y += o.velocity.1 * c.dt;
            let gap = (o.position.x - pose.x).hypot(o.position.y - pose.y);
            closest = closest.min(gap - o.radius - c.fixed.robot_radius);
        }
        closest
    }

    #[test]
    fn leaves_commands_alone_that_meet_nothing() {
        let state = at(Pose2D::origin(), 0.5);
        // Behind the robot by the time it crosses.
        let passing = [walker(-0.2, 0.9, 0.0, -0.4)];
        assert_eq!(
            monitor().limit(&state, (0.5, 0.2), &[], &passing),
            (0.5, 0.2)
        );
        assert_eq!(monitor().limit(&state, (0.5, 0.2), &[], &[]), (0.5, 0.2));
    }

    #[test]
    fn does_not_stop_in_the_way_of_someone_coming_from_the_side() {
        // A standing robot would be run over; both ways out are free.
        assert!(closest((0.0, 0.0), walker(0.0, 1.0, 0.0, -0.4), &[]) > -0.01);
        // Crossing in front: driving on would meet them.
        assert!(closest((0.5, 0.0), walker(0.7, 0.9, 0.0, -0.5), &[]) > -0.01);
    }

    #[test]
    fn does_not_escape_into_a_wall() {
        let wall: Vec<Point2D> = (-20..=20)
            .map(|i| Point2D::new(0.35, 0.02 * f64::from(i)))
            .collect();
        let state = at(Pose2D::origin(), 0.0);
        let someone = [walker(-0.1, 0.7, 0.0, -0.5)];
        let (v, _) = monitor().limit(&state, (0.0, 0.0), &wall, &someone);
        assert!(v <= 0.0, "{v}");
        // The frame does not matter.
        let turned = Pose2D::new(2.0, 1.0, std::f64::consts::FRAC_PI_2);
        let world = |p: &Point2D| Point2D::new(2.0 - p.y, 1.0 + p.x);
        let wall: Vec<Point2D> = wall.iter().map(world).collect();
        let someone = [walker(1.3, 0.9, 0.5, 0.0)];
        let again = monitor().limit(&at(turned, 0.0), (0.0, 0.0), &wall, &someone);
        assert!((again.0 - v).abs() < 1e-9);
    }

    #[test]
    fn separates_points_and_rejects_bad_parameters() {
        let points = [Point2D::new(1.0, 0.1), Point2D::new(2.0, 0.0)];
        let left = fixed_points(&points, &[walker(1.0, 0.0, 0.3, 0.0)], 0.1);
        assert_eq!(left, points[1..]);
        for bad in [
            EvasiveMonitorConfig {
                horizon: 0.0,
                ..Default::default()
            },
            EvasiveMonitorConfig {
                vx_min: 0.1,
                ..Default::default()
            },
        ] {
            assert!(EvasiveMonitor::new(bad).is_err());
        }
    }
}
