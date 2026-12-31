//! Where the robot is on the map at a given time: odometry, corrected by a
//! localizer such as AMCL that reports now and then.

// Each node uses a part of it.
#![allow(dead_code)]

use std::collections::VecDeque;

use rust_robotics::core::{normalize_angle, Pose2D};

/// Odometry kept \[s\].
const HISTORY: f64 = 5.0;
/// Odometry older than this is not extrapolated \[s\].
const MAX_AGE: f64 = 0.5;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Odometry {
    pub time: f64,
    pub pose: Pose2D,
    pub linear: f64,
    pub angular: f64,
}

#[derive(Debug, Default)]
pub struct Localizer {
    odometry: VecDeque<Odometry>,
    /// The odometry frame's origin on the map.
    map_to_odom: Option<Pose2D>,
    /// A pose on the map that came before any odometry.
    early: Option<Pose2D>,
}

impl Localizer {
    /// For odometry that is already in the map frame.
    pub fn with_odometry_on_map() -> Self {
        Self {
            map_to_odom: Some(Pose2D::origin()),
            ..Default::default()
        }
    }

    pub fn add_odometry(&mut self, new: Odometry) {
        if self
            .odometry
            .back()
            .is_some_and(|last| new.time < last.time)
        {
            // The clock went back: a restarted simulation or bag.
            self.odometry.clear();
        }
        self.odometry.push_back(new);
        if let Some(pose) = self.early.take() {
            self.correct(pose, new.time);
        }
        while self.odometry[0].time < new.time - HISTORY {
            self.odometry.pop_front();
        }
    }

    /// The robot was at `pose` on the map at `time`.
    ///
    /// AMCL reports only when the robot has moved a little (0.25 m or
    /// 0.2 rad), and a node started later gets its last report. That is
    /// older than any odometry here, but the robot is still about there.
    pub fn correct(&mut self, pose: Pose2D, time: f64) {
        let Some(first) = self.odometry.front() else {
            self.early = Some(pose);
            return;
        };
        if let Some(odom) = self.odometry_at(time.max(first.time)) {
            self.map_to_odom = Some(compose(pose, inverse(odom)));
        }
    }

    /// The robot is at `pose` on the map where the odometry says `odometry`.
    pub fn place(&mut self, pose: Pose2D, odometry: Pose2D) {
        self.map_to_odom = Some(compose(pose, inverse(odometry)));
    }

    /// All poses on the map are to be corrected by this.
    pub fn shift(&mut self, by: Pose2D) {
        self.map_to_odom = self.map_to_odom.map(|m| compose(by, m));
    }

    /// The odometry frame's origin on the map, `None` until it is known.
    pub fn map_to_odom(&self) -> Option<Pose2D> {
        self.map_to_odom
    }

    pub fn latest(&self) -> Option<&Odometry> {
        self.odometry.back()
    }

    /// Pose on the map, `None` until it is known.
    pub fn pose_at(&self, time: f64) -> Option<Pose2D> {
        Some(compose(self.map_to_odom?, self.odometry_at(time)?))
    }

    /// Pose by the odometry, `None` if there is none for that time.
    pub fn odometry_at(&self, time: f64) -> Option<Pose2D> {
        let after = self.odometry.partition_point(|o| o.time <= time);
        let before = self.odometry.get(after.checked_sub(1)?)?;
        let (a, dt) = (before.pose, time - before.time);
        if let Some(next) = self.odometry.get(after) {
            let (b, s) = (next.pose, dt / (next.time - before.time));
            return Some(Pose2D::new(
                a.x + s * (b.x - a.x),
                a.y + s * (b.y - a.y),
                normalize_angle(a.yaw + s * normalize_angle(b.yaw - a.yaw)),
            ));
        }
        (dt <= MAX_AGE).then(|| {
            let (turn, way) = (before.angular * dt, before.linear * dt);
            let (sin, cos) = (a.yaw + 0.5 * turn).sin_cos();
            Pose2D::new(
                a.x + way * cos,
                a.y + way * sin,
                normalize_angle(a.yaw + turn),
            )
        })
    }
}

/// `b`, given in the frame of `a`, in the frame `a` is given in.
pub fn compose(a: Pose2D, b: Pose2D) -> Pose2D {
    let (sin, cos) = a.yaw.sin_cos();
    Pose2D::new(
        a.x + cos * b.x - sin * b.y,
        a.y + sin * b.x + cos * b.y,
        normalize_angle(a.yaw + b.yaw),
    )
}

fn inverse(a: Pose2D) -> Pose2D {
    let (sin, cos) = a.yaw.sin_cos();
    Pose2D::new(
        -cos * a.x - sin * a.y,
        sin * a.x - cos * a.y,
        normalize_angle(-a.yaw),
    )
}

/// Yaw of a quaternion, `None` if it is not one (all zeros, NaN).
pub fn yaw_of(x: f64, y: f64, z: f64, w: f64) -> Option<f64> {
    let norm = x * x + y * y + z * z + w * w;
    (norm.is_finite() && norm > 0.5)
        .then(|| (2.0 * (w * z + x * y)).atan2(w * w + x * x - y * y - z * z))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: Pose2D, b: (f64, f64, f64)) {
        let yaw = normalize_angle(a.yaw - b.2);
        assert!(
            (a.x - b.0).hypot(a.y - b.1) < 1e-6 && yaw.abs() < 1e-6,
            "{a:?} is not {b:?}"
        );
    }

    fn odometry(time: f64, x: f64, yaw: f64) -> Odometry {
        Odometry {
            time,
            pose: Pose2D::new(x, 0.0, yaw),
            linear: 1.0,
            angular: 0.0,
        }
    }

    #[test]
    fn corrects_with_the_odometry_of_that_time() {
        let mut l = Localizer::default();
        for k in 0..=10 {
            l.add_odometry(odometry(0.1 * f64::from(k), 0.1 * f64::from(k), 0.0));
        }
        assert_eq!(l.pose_at(1.0), None);
        // It was at (5, 5) facing up at 0.45 s, 0.55 m ago.
        let up = std::f64::consts::FRAC_PI_2;
        l.correct(Pose2D::new(5.0, 5.0, up), 0.45);
        near(l.pose_at(0.45).unwrap(), (5.0, 5.0, up));
        near(l.pose_at(1.0).unwrap(), (5.0, 5.55, up));
        near(l.pose_at(1.2).unwrap(), (5.0, 5.75, up));
        // Too long without odometry, or before it began.
        assert_eq!(l.pose_at(1.6), None);
        assert_eq!(l.pose_at(-0.1), None);
    }

    #[test]
    fn is_shifted_and_placed() {
        let mut l = Localizer::with_odometry_on_map();
        l.add_odometry(odometry(1.0, 2.0, 0.0));
        let up = std::f64::consts::FRAC_PI_2;
        l.shift(Pose2D::new(0.0, 1.0, up));
        near(l.pose_at(1.0).unwrap(), (0.0, 3.0, up));
        l.shift(Pose2D::new(0.5, 0.0, 0.0));
        near(l.pose_at(1.0).unwrap(), (0.5, 3.0, up));
        l.place(Pose2D::new(4.0, 4.0, 0.0), Pose2D::new(2.0, 0.0, 0.0));
        near(l.pose_at(1.0).unwrap(), (4.0, 4.0, 0.0));
        near(l.map_to_odom().unwrap(), (2.0, 4.0, 0.0));
    }

    #[test]
    fn interpolates_across_the_angle_wrap_and_restarts() {
        let mut l = Localizer::with_odometry_on_map();
        l.add_odometry(odometry(1.0, 0.0, 3.1));
        l.add_odometry(odometry(2.0, 1.0, -3.1));
        near(l.pose_at(1.5).unwrap(), (0.5, 0.0, std::f64::consts::PI));
        l.add_odometry(odometry(0.0, 7.0, 0.0));
        near(l.pose_at(0.0).unwrap(), (7.0, 0.0, 0.0));
        assert_eq!(l.pose_at(1.5), None);
    }

    #[test]
    fn takes_a_report_from_before_it_started() {
        for odometry_first in [true, false] {
            let mut l = Localizer::default();
            if odometry_first {
                l.add_odometry(odometry(50.0, 3.0, 0.0));
            }
            l.correct(Pose2D::new(-2.0, 1.0, 0.0), 10.0);
            if !odometry_first {
                l.add_odometry(odometry(50.0, 3.0, 0.0));
            }
            near(l.pose_at(50.0).unwrap(), (-2.0, 1.0, 0.0));
        }
    }

    #[test]
    fn reads_quaternions() {
        let (sin, cos) = (-1.0f64).sin_cos();
        assert!((yaw_of(0.0, 0.0, sin, cos).unwrap() + 2.0).abs() < 1e-9);
        assert_eq!(yaw_of(0.0, 0.0, 0.0, 0.0), None);
        assert_eq!(yaw_of(0.0, 0.0, f64::NAN, 1.0), None);
    }
}
