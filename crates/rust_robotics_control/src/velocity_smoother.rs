//! Keeps velocity commands within speed and acceleration limits, the
//! counterpart of Nav2's `nav2_velocity_smoother`.
//!
//! A controller may ask for a jump in speed that the base cannot follow, or
//! stop sending. [`VelocitySmoother`] ramps from the last command (or the
//! measured speed) to the requested one, and to zero when requests cease.
//! A test compares it step by step with outputs recorded from Nav2's.

use rust_robotics_core::{RoboticsError, RoboticsResult};

/// Limits of one axis, forward speed or yaw rate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AxisLimits {
    /// Lowest speed, negative or zero.
    pub min: f64,
    /// Highest speed.
    pub max: f64,
    /// Limit when speeding up, per second.
    pub accel: f64,
    /// Limit when slowing down or changing direction, per second; positive.
    pub decel: f64,
    /// Slower commands come out as zero, for bases that cannot follow them.
    pub deadband: f64,
}

/// Parameters of [`VelocitySmoother`]. Defaults follow nav2_bringup.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VelocitySmootherConfig {
    /// \[m/s\] and \[m/s^2\].
    pub linear: AxisLimits,
    /// \[rad/s\] and \[rad/s^2\].
    pub angular: AxisLimits,
    /// Slow both axes by the same share when one is at its limit, so that
    /// the robot keeps to the curve it was asked to drive.
    pub keep_curvature: bool,
    /// Without a request for this long the robot is brought to a stop \[s\].
    pub timeout: f64,
}

impl Default for VelocitySmootherConfig {
    fn default() -> Self {
        Self {
            linear: AxisLimits {
                min: -0.5,
                max: 0.5,
                accel: 2.5,
                decel: 2.5,
                deadband: 0.0,
            },
            angular: AxisLimits {
                min: -2.0,
                max: 2.0,
                accel: 3.2,
                decel: 3.2,
                deadband: 0.0,
            },
            keep_curvature: false,
            timeout: 1.0,
        }
    }
}

impl AxisLimits {
    fn valid(&self) -> bool {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        positive(self.accel)
            && positive(self.decel)
            && self.min.is_finite()
            && self.max.is_finite()
            && self.min <= 0.0
            && self.max >= 0.0
            && self.deadband.is_finite()
            && self.deadband >= 0.0
    }

    /// Largest change of speed in `dt` on the way to `target`.
    fn step(&self, current: f64, target: f64, dt: f64) -> f64 {
        let speeding_up = target.abs() >= current.abs() && current * target >= 0.0;
        dt * if speeding_up { self.accel } else { self.decel }
    }

    /// Share of the requested change that the limits allow.
    fn share(&self, current: f64, target: f64, dt: f64) -> f64 {
        let (change, step) = ((target - current).abs(), self.step(current, target, dt));
        if change > step {
            step / change
        } else {
            1.0
        }
    }

    fn advance(&self, current: f64, target: f64, share: f64, dt: f64) -> f64 {
        let step = self.step(current, target, dt);
        current + (share * (target - current)).clamp(-step, step)
    }

    fn output(&self, speed: f64) -> f64 {
        if speed.abs() < self.deadband {
            0.0
        } else {
            speed
        }
    }
}

/// Smooths a stream of `(linear, angular)` commands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VelocitySmoother {
    config: VelocitySmootherConfig,
    request: (f64, f64),
    /// Time since the last request \[s\].
    age: f64,
    /// Last command, before the deadband.
    last: (f64, f64),
}

impl VelocitySmoother {
    /// Fails if a limit is out of range.
    pub fn new(config: VelocitySmootherConfig) -> RoboticsResult<Self> {
        let timeout = config.timeout.is_finite() && config.timeout > 0.0;
        if !(config.linear.valid() && config.angular.valid() && timeout) {
            return Err(RoboticsError::InvalidParameter(
                "velocity smoother limits are out of range".into(),
            ));
        }
        Ok(Self {
            config,
            request: (0.0, 0.0),
            age: 0.0,
            last: (0.0, 0.0),
        })
    }

    /// The configuration in use.
    pub fn config(&self) -> &VelocitySmootherConfig {
        &self.config
    }

    /// A new command to work towards. One that is not finite is ignored,
    /// so the robot stops after the timeout if nothing better comes.
    pub fn request(&mut self, linear: f64, angular: f64) {
        if linear.is_finite() && angular.is_finite() {
            self.request = (linear, angular);
            self.age = 0.0;
        }
    }

    /// The command for the next `dt` seconds, starting from the last one.
    pub fn update(&mut self, dt: f64) -> (f64, f64) {
        self.update_from(self.last, dt)
    }

    /// The same, starting from the `measured` speeds.
    pub fn update_from(&mut self, measured: (f64, f64), dt: f64) -> (f64, f64) {
        if self.age > self.config.timeout {
            self.request = (0.0, 0.0);
        }
        self.age += dt;
        let (linear, angular) = (&self.config.linear, &self.config.angular);
        let target = (
            self.request.0.clamp(linear.min, linear.max),
            self.request.1.clamp(angular.min, angular.max),
        );
        let share = if self.config.keep_curvature {
            let v = linear.share(measured.0, target.0, dt);
            v.min(angular.share(measured.1, target.1, dt))
        } else {
            1.0
        };
        self.last = (
            linear.advance(measured.0, target.0, share, dt),
            angular.advance(measured.1, target.1, share, dt),
        );
        (linear.output(self.last.0), angular.output(self.last.1))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;

    #[test]
    fn matches_nav2_step_by_step() {
        // Written by scripts/parity/nav2_harness/smoother.cpp: requests and
        // the outputs of Nav2 1.3.14's node, at 20 Hz.
        let data = include_str!("../tests/fixtures/nav2_velocity_smoother.csv");
        let limits = |max, accel, decel, deadband, min| AxisLimits {
            min,
            max,
            accel,
            decel,
            deadband,
        };
        let configs = [
            VelocitySmootherConfig::default(),
            VelocitySmootherConfig {
                linear: limits(0.5, 1.0, 2.5, 0.03, -0.2),
                angular: limits(1.5, 2.0, 4.0, 0.05, -1.5),
                keep_curvature: true,
                ..Default::default()
            },
        ];
        let mut smoothers = configs.map(|c| VelocitySmoother::new(c).unwrap());
        let mut rows = 0;
        for line in data.lines().filter(|l| !l.starts_with('#')) {
            let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
            let smoother = &mut smoothers[row[0] as usize];
            smoother.request(row[1], row[2]);
            let (v, w) = smoother.update(0.05);
            assert!(
                (v - row[3]).abs() < 1e-9 && (w - row[4]).abs() < 1e-9,
                "{line}: {v} {w}"
            );
            rows += 1;
        }
        assert_eq!(rows, 400);
    }

    #[test]
    fn stops_smoothly_when_requests_cease() {
        let mut smoother = VelocitySmoother::new(VelocitySmootherConfig::default()).unwrap();
        smoother.request(0.5, 0.0);
        smoother.request(f64::NAN, 0.0);
        let speeds: Vec<f64> = (0..30).map(|_| smoother.update(0.05).0).collect();
        assert!((speeds[3] - 0.5).abs() < 1e-12 && speeds[19] == speeds[3]);
        assert_eq!(speeds[29], 0.0);
        assert!(speeds
            .windows(2)
            .all(|s| (s[1] - s[0]).abs() <= 0.125 + 1e-12));
    }

    #[test]
    fn keeps_the_curvature() {
        let mut smoother = VelocitySmoother::new(VelocitySmootherConfig {
            keep_curvature: true,
            ..Default::default()
        })
        .unwrap();
        smoother.request(0.2, 1.6);
        for _ in 0..12 {
            let (v, w) = smoother.update(0.05);
            assert!((w - 8.0 * v).abs() < 1e-9, "{v} {w}");
        }
    }

    #[test]
    fn rejects_bad_limits() {
        let mut config = VelocitySmootherConfig::default();
        config.linear.decel = -2.5;
        assert!(VelocitySmoother::new(config).is_err());
        let config = VelocitySmootherConfig {
            timeout: 0.0,
            ..Default::default()
        };
        assert!(VelocitySmoother::new(config).is_err());
    }
}
