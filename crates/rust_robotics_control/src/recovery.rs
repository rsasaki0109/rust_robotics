//! What a mobile robot does when it is stuck: notice it, clear the costmaps,
//! turn, wait, back up. Counterpart of Nav2's progress checker, behavior
//! server and the recovery branch of its default behavior tree.
//!
//! - [`ProgressChecker`] tells when the robot has not got anywhere.
//! - [`RecoveryMotion`] carries out one movement, one command per call, and
//!   stops in front of obstacles.
//! - [`RecoverySequence`] picks what to try next.
//!
//! None of them knows about maps: collision checks are a closure, for
//! example over a `CostGrid` or a footprint checker.

use alloc::vec::Vec;

#[cfg(not(feature = "std"))]
use num_traits::Float;

use rust_robotics_core::{normalize_angle, Point2D, Pose2D, RoboticsError, RoboticsResult};

/// Distance between collision checks along a recovery motion \[m\].
const CHECK_SPACING: f64 = 0.05;
/// Angle between collision checks of a spin \[rad\].
const CHECK_ANGLE: f64 = 0.05;
/// Going back along a trail: close enough to a place on it and to its end,
/// and distance of the place to steer for \[m\].
const TRAIL_REACHED: f64 = 0.08;
const TRAIL_END: f64 = 0.12;
const TRAIL_AIM: f64 = 0.2;

/// Whether the robot is getting anywhere.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Progress {
    /// It has come far enough since the last time it had.
    Moved,
    /// Not yet, but there is time left.
    Waiting,
    /// It took too long.
    Stuck,
}

/// Expects the robot to come `radius` metres within `patience` seconds, over
/// and over.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProgressChecker {
    radius: f64,
    patience: f64,
    anchor: Option<(Pose2D, f64)>,
}

impl ProgressChecker {
    /// Nav2 uses 0.5 m and 10 s.
    pub fn new(radius: f64, patience: f64) -> RoboticsResult<Self> {
        if !(radius.is_finite() && radius > 0.0 && patience.is_finite() && patience > 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "progress radius and patience must be positive and finite".into(),
            ));
        }
        Ok(Self {
            radius,
            patience,
            anchor: None,
        })
    }

    /// Take in the pose at `time` \[s\].
    pub fn update(&mut self, pose: Pose2D, time: f64) -> Progress {
        let (at, since) = *self.anchor.get_or_insert((pose, time));
        if distance(at, pose) >= self.radius {
            self.anchor = Some((pose, time));
            Progress::Moved
        } else if time - since > self.patience {
            Progress::Stuck
        } else {
            Progress::Waiting
        }
    }

    /// Start counting afresh from here, as while a recovery is running.
    pub fn restart(&mut self, pose: Pose2D, time: f64) {
        self.anchor = Some((pose, time));
    }
}

/// A movement that may free the robot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Movement {
    /// Turn on the spot by this angle, positive to the left \[rad\].
    Spin(f64),
    /// Drive straight, backwards if negative \[m\].
    Drive(f64),
    /// Stand still \[s\].
    Wait(f64),
    /// Go back this far along the way the robot came \[m\]; straight back if
    /// that is not known. See [`RecoveryMotion::retrace`].
    Retrace(f64),
}

/// Parameters of [`RecoveryMotion`]. Defaults follow nav2_bringup.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecoveryMotionConfig {
    /// Speed of straight movements \[m/s\].
    pub drive_speed: f64,
    /// Slowest and fastest yaw rate of a spin \[rad/s\].
    pub spin_speed: (f64, f64),
    /// A spin slows down towards its end at this rate \[rad/s^2\].
    pub spin_decel: f64,
    /// Look this far ahead for obstacles \[s\].
    pub look_ahead: f64,
    /// Give up on a spin or drive after this long \[s\].
    pub time_allowance: f64,
}

impl Default for RecoveryMotionConfig {
    fn default() -> Self {
        Self {
            drive_speed: 0.15,
            spin_speed: (0.4, 1.0),
            spin_decel: 3.2,
            look_ahead: 2.0,
            time_allowance: 10.0,
        }
    }
}

/// How a [`RecoveryMotion`] is going.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MotionStatus {
    /// Drive at this forward speed and yaw rate until the next call.
    Running(f64, f64),
    /// Done; stop.
    Finished,
    /// Something is in the way; stop.
    Blocked,
    /// It took longer than allowed; stop.
    TimedOut,
}

/// One movement being carried out.
#[derive(Debug, Clone, PartialEq)]
pub struct RecoveryMotion {
    config: RecoveryMotionConfig,
    movement: Movement,
    start: Pose2D,
    last_yaw: f64,
    /// Angle left to turn or time left to wait.
    left: f64,
    elapsed: f64,
    /// Places still to go back through, the next one last.
    way_back: Vec<Point2D>,
}

impl RecoveryMotion {
    /// Fails if a parameter or the movement is out of range.
    pub fn new(
        config: RecoveryMotionConfig,
        movement: Movement,
        pose: Pose2D,
    ) -> RoboticsResult<Self> {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        let (slow, fast) = config.spin_speed;
        let size = match movement {
            Movement::Spin(v) | Movement::Drive(v) => v.abs(),
            Movement::Wait(v) | Movement::Retrace(v) => v,
        };
        if ![
            config.drive_speed,
            slow,
            fast,
            config.spin_decel,
            config.look_ahead,
            config.time_allowance,
        ]
        .into_iter()
        .all(positive)
            || slow > fast
            || !(size.is_finite() && size >= 0.0)
        {
            return Err(RoboticsError::InvalidParameter(
                "recovery motion parameters are out of range".into(),
            ));
        }
        Ok(Self {
            config,
            movement,
            start: pose,
            last_yaw: pose.yaw,
            left: size,
            elapsed: 0.0,
            way_back: Vec::new(),
        })
    }

    /// Go back `length` metres along `trail`, the places the robot came
    /// through, oldest first. It drives backwards where it came forwards.
    /// Without a trail it is a straight drive backwards.
    pub fn retrace(
        config: RecoveryMotionConfig,
        length: f64,
        trail: &[Point2D],
        pose: Pose2D,
    ) -> RoboticsResult<Self> {
        let mut motion = Self::new(config, Movement::Retrace(length), pose)?;
        let (mut last, mut way) = (Point2D::new(pose.x, pose.y), 0.0);
        for &p in trail.iter().rev() {
            way += (p.x - last.x).hypot(p.y - last.y);
            last = p;
            motion.way_back.push(p);
            if way >= length {
                break;
            }
        }
        motion.way_back.reverse();
        if !motion.way_back.is_empty() && way < TRAIL_END {
            motion.way_back.clear();
        }
        Ok(motion)
    }

    /// Whether it goes back the way that the robot came. Without a trail, a
    /// [`Movement::Retrace`] is straight back, where it may never have been.
    pub fn knows_the_way(&self) -> bool {
        !self.way_back.is_empty()
    }

    /// How much of it is done, with the robot at `pose`: the angle turned
    /// \[rad\], the distance from where it began \[m\], or for a wait the
    /// time \[s\].
    pub fn done(&self, pose: Pose2D) -> f64 {
        match self.movement {
            Movement::Spin(angle) => {
                let turned = angle.signum() * normalize_angle(pose.yaw - self.last_yaw);
                angle.abs() - self.left + turned
            }
            Movement::Wait(time) => time - self.left,
            Movement::Drive(_) | Movement::Retrace(_) => distance(self.start, pose),
        }
    }

    /// The next command, `dt` seconds after the last one. `is_free` tells
    /// whether the robot fits at a pose. The present pose is not checked: a
    /// robot that touches something may still drive away from it.
    pub fn update(
        &mut self,
        pose: Pose2D,
        dt: f64,
        is_free: impl Fn(Pose2D) -> bool,
    ) -> MotionStatus {
        self.elapsed += dt;
        let c = self.config;
        let late = self.elapsed > c.time_allowance;
        match self.movement {
            Movement::Wait(_) => {
                self.left -= dt;
                if self.left <= 0.0 {
                    MotionStatus::Finished
                } else {
                    MotionStatus::Running(0.0, 0.0)
                }
            }
            Movement::Spin(angle) => {
                self.left -= angle.signum() * normalize_angle(pose.yaw - self.last_yaw);
                self.last_yaw = pose.yaw;
                if self.left <= 0.0 {
                    return MotionStatus::Finished;
                }
                if late {
                    return MotionStatus::TimedOut;
                }
                let speed = (2.0 * c.spin_decel * self.left)
                    .sqrt()
                    .clamp(c.spin_speed.0, c.spin_speed.1);
                let ahead = self.left.min(speed * c.look_ahead);
                let turned = |a: f64| Pose2D::new(pose.x, pose.y, pose.yaw + angle.signum() * a);
                if clear(ahead, CHECK_ANGLE, |a| is_free(turned(a))) {
                    MotionStatus::Running(0.0, angle.signum() * speed)
                } else {
                    MotionStatus::Blocked
                }
            }
            Movement::Retrace(_) if !self.way_back.is_empty() => self.go_back(pose, late, is_free),
            Movement::Drive(_) | Movement::Retrace(_) => {
                let length = match self.movement {
                    Movement::Drive(length) => length,
                    _ => -self.left,
                };
                let left = length.abs() - distance(self.start, pose);
                if left <= 0.0 {
                    return MotionStatus::Finished;
                }
                if late {
                    return MotionStatus::TimedOut;
                }
                let (sin, cos) = pose.yaw.sin_cos();
                let along = |d: f64| {
                    let d = d * length.signum();
                    Pose2D::new(pose.x + d * cos, pose.y + d * sin, pose.yaw)
                };
                let ahead = left.min(c.drive_speed * c.look_ahead);
                if clear(ahead, CHECK_SPACING, |d| is_free(along(d))) {
                    MotionStatus::Running(length.signum() * c.drive_speed, 0.0)
                } else {
                    MotionStatus::Blocked
                }
            }
        }
    }
}

impl RecoveryMotion {
    /// One step of following the trail back.
    fn go_back(
        &mut self,
        pose: Pose2D,
        late: bool,
        is_free: impl Fn(Pose2D) -> bool,
    ) -> MotionStatus {
        let c = self.config;
        let away = |p: &Point2D| (p.x - pose.x).hypot(p.y - pose.y);
        let end = self.way_back[0];
        if away(&end) <= TRAIL_END {
            return MotionStatus::Finished;
        }
        if late {
            return MotionStatus::TimedOut;
        }
        // Drop what it is at or, a little to the side, has gone past.
        while let [.., next, last] = self.way_back[..] {
            if away(&last) > TRAIL_REACHED && away(&next) > away(&last) {
                break;
            }
            self.way_back.pop();
        }
        let reach = c.drive_speed * c.look_ahead;
        let blocked = |p: &&Point2D| !is_free(Pose2D::new(p.x, p.y, pose.yaw));
        let near = self.way_back.iter().rev().take_while(|p| away(p) <= reach);
        if near.into_iter().any(|p| blocked(&p)) {
            return MotionStatus::Blocked;
        }
        let target = self
            .way_back
            .iter()
            .rev()
            .find(|p| away(p) > TRAIL_AIM)
            .unwrap_or(&end);
        let (sin, cos) = pose.yaw.sin_cos();
        let (dx, dy) = (target.x - pose.x, target.y - pose.y);
        let (x, y) = (cos * dx + sin * dy, cos * dy - sin * dx);
        if y.abs() > 2.0 * x.abs() {
            // It turned on the spot here; line up, whichever way is shorter.
            return MotionStatus::Running(0.0, c.spin_speed.0 * (x * y).signum());
        }
        // Pure pursuit, in either direction.
        let speed = c.drive_speed * x.signum();
        let turn = (speed * 2.0 * y / (x * x + y * y)).clamp(-c.spin_speed.1, c.spin_speed.1);
        MotionStatus::Running(speed, turn)
    }
}

/// Checks from one `spacing` ahead up to `reach`, at least once.
fn clear(reach: f64, spacing: f64, is_free: impl Fn(f64) -> bool) -> bool {
    let steps = ((reach / spacing + 1e-9).floor() as usize).max(1);
    (1..=steps).all(|i| is_free(i as f64 * spacing))
}

/// Something to try when the robot is stuck.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RecoveryAction {
    /// Forget observed obstacles, then plan again.
    ClearCostmaps,
    /// Carry out a [`RecoveryMotion`], then plan again.
    Move(Movement),
}

/// Goes round a list of actions, one per failure.
///
/// As in Nav2's default tree the first failure after some progress only
/// clears the costmaps and is not counted.
#[derive(Debug, Clone, PartialEq)]
pub struct RecoverySequence {
    actions: Vec<RecoveryAction>,
    max_recoveries: usize,
    recoveries: usize,
    /// Index of the next action.
    next: usize,
    cleared: bool,
}

impl Default for RecoverySequence {
    /// Clear, spin a quarter turn, wait 5 s, go back 0.6 m; six in all.
    /// Nav2 backs up 0.3 m in a straight line instead.
    fn default() -> Self {
        Self {
            actions: vec![
                RecoveryAction::ClearCostmaps,
                RecoveryAction::Move(Movement::Spin(1.57)),
                RecoveryAction::Move(Movement::Wait(5.0)),
                RecoveryAction::Move(Movement::Retrace(0.6)),
            ],
            max_recoveries: 6,
            recoveries: 0,
            next: 0,
            cleared: false,
        }
    }
}

impl RecoverySequence {
    /// Fails if there are no actions.
    pub fn new(actions: Vec<RecoveryAction>, max_recoveries: usize) -> RoboticsResult<Self> {
        if actions.is_empty() {
            return Err(RoboticsError::InvalidParameter(
                "a recovery sequence needs an action".into(),
            ));
        }
        Ok(Self {
            actions,
            max_recoveries,
            recoveries: 0,
            next: 0,
            cleared: false,
        })
    }

    /// What to do about a failure; `None` when it is time to give up.
    pub fn next_action(&mut self) -> Option<RecoveryAction> {
        if !self.cleared {
            self.cleared = true;
            return Some(RecoveryAction::ClearCostmaps);
        }
        if self.recoveries >= self.max_recoveries {
            return None;
        }
        let action = self.actions[self.next % self.actions.len()];
        self.next = (self.next + 1) % self.actions.len();
        self.recoveries += 1;
        Some(action)
    }

    /// The next [`Movement::Retrace`], passing over what comes before it,
    /// for a robot with no room to do anything else; the next action if
    /// there is none. `None` when it is time to give up.
    pub fn next_retrace(&mut self) -> Option<RecoveryAction> {
        self.skip_to(|m| matches!(m, Movement::Retrace(_)))
    }

    /// The next [`Movement::Wait`] in the same way, for a robot that could
    /// not even go back: what holds it may move on.
    pub fn next_wait(&mut self) -> Option<RecoveryAction> {
        self.skip_to(|m| matches!(m, Movement::Wait(_)))
    }

    fn skip_to(&mut self, wanted: impl Fn(&Movement) -> bool) -> Option<RecoveryAction> {
        let fits = |a: &RecoveryAction| matches!(a, RecoveryAction::Move(m) if wanted(m));
        if self.recoveries >= self.max_recoveries || !self.actions.iter().any(fits) {
            return self.next_action();
        }
        self.cleared = true;
        // Passed over, they do not count.
        let n = self.actions.len();
        let start = self.next % n;
        let skip = (0..n).find(|i| fits(&self.actions[(start + i) % n]))?;
        self.next = start + skip;
        self.next_action()
    }

    /// The actions it goes through.
    pub fn actions(&self) -> &[RecoveryAction] {
        &self.actions
    }

    /// How many it takes before it gives up.
    pub fn max_recoveries(&self) -> usize {
        self.max_recoveries
    }

    /// The robot is moving again; the next failure starts with a clearing.
    pub fn progressed(&mut self) {
        self.cleared = false;
    }

    /// Actions taken so far, not counting the first clearings.
    pub fn recoveries(&self) -> usize {
        self.recoveries
    }

    /// Start over, for a new goal.
    pub fn reset(&mut self) {
        (self.recoveries, self.next, self.cleared) = (0, 0, false);
    }
}

fn distance(a: Pose2D, b: Pose2D) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regulated_pure_pursuit::unicycle_step;

    const DT: f64 = 0.05;

    fn motion(movement: Movement, pose: Pose2D) -> RecoveryMotion {
        RecoveryMotion::new(RecoveryMotionConfig::default(), movement, pose).unwrap()
    }

    /// Carries out a movement; returns the last pose, how it ended and when.
    fn carry_out(
        movement: Movement,
        mut pose: Pose2D,
        is_free: impl Fn(Pose2D) -> bool,
    ) -> (Pose2D, MotionStatus, f64) {
        let mut motion = motion(movement, pose);
        for k in 0..1000 {
            match motion.update(pose, DT, &is_free) {
                MotionStatus::Running(v, w) => {
                    pose = unicycle_step(pose, v, w, DT);
                    pose.yaw = normalize_angle(pose.yaw);
                }
                end => return (pose, end, f64::from(k) * DT),
            }
        }
        panic!("never ended");
    }

    #[test]
    fn spins_either_way_across_the_angle_wrap() {
        for angle in [1.57f64, -1.57] {
            let start = Pose2D::new(1.0, 2.0, 3.0 * angle.signum());
            let (pose, end, _) = carry_out(Movement::Spin(angle), start, |_| true);
            assert_eq!(end, MotionStatus::Finished);
            let turned = normalize_angle(pose.yaw - start.yaw);
            assert!((turned - angle).abs() < 0.03, "{turned}");
        }
        let (_, end, _) = carry_out(Movement::Spin(1.57), Pose2D::origin(), |p| p.yaw < 1.0);
        assert_eq!(end, MotionStatus::Blocked);
    }

    #[test]
    fn backs_up_and_stops_in_front_of_obstacles() {
        let start = Pose2D::new(0.0, 0.0, core::f64::consts::FRAC_PI_2);
        let (pose, end, _) = carry_out(Movement::Drive(-0.3), start, |_| true);
        assert_eq!(end, MotionStatus::Finished);
        assert!((pose.y + 0.3).abs() < 0.01 && pose.x.abs() < 1e-9);
        // Blocked from 0.6 m back; it may look 0.3 m ahead.
        let (pose, end, _) = carry_out(Movement::Drive(-1.0), start, |p| p.y > -0.6);
        assert_eq!(end, MotionStatus::Blocked);
        assert!((-0.6..-0.2).contains(&pose.y), "{pose:?}");
        // Touching something in front does not keep it from backing away.
        let (_, end, _) = carry_out(Movement::Drive(-0.3), start, |p| p.y < -0.01);
        assert_eq!(end, MotionStatus::Finished);
    }

    #[test]
    fn goes_back_the_way_it_came() {
        // Forward along a curve, then a turn on the spot, then forward.
        let mut pose = Pose2D::origin();
        let mut trail = vec![Point2D::new(0.0, 0.0)];
        for k in 0..160 {
            let (v, w) = match k {
                0..=79 => (0.2, 0.8),
                80..=110 => (0.0, 1.0),
                _ => (0.2, 0.0),
            };
            pose = unicycle_step(pose, v, w, DT);
            trail.push(Point2D::new(pose.x, pose.y));
        }
        let config = RecoveryMotionConfig {
            time_allowance: 30.0,
            ..Default::default()
        };
        let off = |p: Pose2D| {
            let away = |q: &Point2D| (q.x - p.x).hypot(q.y - p.y);
            trail.iter().map(away).fold(f64::INFINITY, f64::min)
        };
        let mut back = RecoveryMotion::retrace(config, 5.0, &trail, pose).unwrap();
        let end = loop {
            match back.update(pose, DT, |_| true) {
                MotionStatus::Running(v, w) => pose = unicycle_step(pose, v, w, DT),
                end => break end,
            }
            assert!(off(pose) < 0.05, "{pose:?}");
        };
        assert_eq!(end, MotionStatus::Finished);
        assert!(pose.x.hypot(pose.y) < 0.13, "{pose:?}");

        // Without a trail it backs straight up; with one it stops for obstacles.
        let mut back = RecoveryMotion::retrace(config, 0.6, &[], pose).unwrap();
        let first = back.update(pose, DT, |_| true);
        assert_eq!(first, MotionStatus::Running(-0.15, 0.0));
        let trail = [Point2D::new(0.0, 0.0), Point2D::new(0.2, 0.0)];
        let here = Pose2D::new(0.4, 0.0, 0.0);
        let mut back = RecoveryMotion::retrace(config, 0.6, &trail, here).unwrap();
        assert_eq!(back.update(here, DT, |p| p.x > 0.3), MotionStatus::Blocked);
    }

    #[test]
    fn waits_and_times_out() {
        let (pose, end, time) = carry_out(Movement::Wait(2.0), Pose2D::origin(), |_| false);
        assert_eq!((pose, end), (Pose2D::origin(), MotionStatus::Finished));
        assert!((time - 2.0).abs() < 0.11);
        // The wheels slip: the pose never changes.
        let mut stuck = motion(Movement::Drive(0.3), Pose2D::origin());
        let ends = (0..300)
            .map(|_| stuck.update(Pose2D::origin(), DT, |_| true))
            .find(|s| !matches!(s, MotionStatus::Running(..)));
        assert_eq!(ends, Some(MotionStatus::TimedOut));
    }

    #[test]
    fn goes_round_the_actions_and_gives_up() {
        let mut sequence = RecoverySequence::default();
        let clear = Some(RecoveryAction::ClearCostmaps);
        assert_eq!(sequence.next_action(), clear);
        assert_eq!(sequence.recoveries(), 0);
        assert_eq!(sequence.next_action(), clear);
        let spin = Some(RecoveryAction::Move(Movement::Spin(1.57)));
        assert_eq!(sequence.next_action(), spin);
        sequence.progressed();
        assert_eq!(sequence.next_action(), clear);
        assert_eq!(sequence.recoveries(), 2);
        for _ in 0..4 {
            assert!(sequence.next_action().is_some());
        }
        assert_eq!(sequence.next_action(), None);
        sequence.reset();
        assert_eq!(sequence.next_action(), clear);
        assert!(RecoverySequence::new(Vec::new(), 3).is_err());
    }

    #[test]
    fn goes_back_first_without_room_for_anything_else() {
        let mut sequence = RecoverySequence::default();
        let back = Some(RecoveryAction::Move(Movement::Retrace(0.6)));
        assert_eq!(sequence.next_retrace(), back);
        assert_eq!(sequence.recoveries(), 1);
        // The usual order goes on from there.
        assert_eq!(sequence.next_action(), Some(RecoveryAction::ClearCostmaps));
        for _ in 0..4 {
            assert_eq!(sequence.next_retrace(), back);
        }
        assert_eq!(sequence.next_retrace(), None);
        // Nothing goes back: whatever comes next.
        let wait = RecoveryAction::Move(Movement::Wait(1.0));
        let mut sequence = RecoverySequence::new(vec![wait], 1).unwrap();
        assert_eq!(sequence.next_retrace(), Some(RecoveryAction::ClearCostmaps));
        assert_eq!(sequence.next_retrace(), Some(wait));
        assert_eq!(sequence.next_retrace(), None);
    }

    #[test]
    fn notices_a_lack_of_progress() {
        let mut checker = ProgressChecker::new(0.5, 10.0).unwrap();
        let at = |x: f64| Pose2D::new(x, 0.0, 0.0);
        assert_eq!(checker.update(at(0.0), 0.0), Progress::Waiting);
        assert_eq!(checker.update(at(0.6), 9.0), Progress::Moved);
        assert_eq!(checker.update(at(0.8), 18.0), Progress::Waiting);
        assert_eq!(checker.update(at(0.8), 19.5), Progress::Stuck);
        checker.restart(at(0.8), 19.5);
        assert_eq!(checker.update(at(0.8), 29.0), Progress::Waiting);
        assert!(ProgressChecker::new(0.0, 1.0).is_err());
    }

    #[test]
    fn rejects_bad_parameters() {
        let config = RecoveryMotionConfig {
            spin_speed: (1.0, 0.5),
            ..Default::default()
        };
        assert!(RecoveryMotion::new(config, Movement::Wait(1.0), Pose2D::origin()).is_err());
        let config = RecoveryMotionConfig::default();
        assert!(RecoveryMotion::new(config, Movement::Wait(-1.0), Pose2D::origin()).is_err());
    }
}
