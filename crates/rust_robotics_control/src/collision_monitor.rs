//! Last check on a velocity command against raw sensor points.
//!
//! Works like the "approach" action of Nav2's collision monitor: the command
//! is played forward, and if sensor points would come inside the robot
//! sooner than `time_before_collision`, both speeds are scaled down so that
//! this time is kept. It uses no map, so it still acts when the costmap or
//! the controller is late.

#[cfg(not(feature = "std"))]
use num_traits::Float;

use rust_robotics_core::{Point2D, Pose2D, RoboticsError, RoboticsResult};

use crate::regulated_pure_pursuit::unicycle_step;

/// Parameters of [`CollisionMonitor`]. Defaults follow nav2_bringup, with a
/// circular robot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CollisionMonitorConfig {
    /// Radius of the robot \[m\].
    pub robot_radius: f64,
    /// Time to collision to keep \[s\].
    pub time_before_collision: f64,
    /// Step of the forward simulation \[s\].
    pub simulation_time_step: f64,
    /// This many points inside the robot count as a collision.
    pub min_points: usize,
}

impl Default for CollisionMonitorConfig {
    fn default() -> Self {
        Self {
            robot_radius: 0.22,
            time_before_collision: 1.2,
            simulation_time_step: 0.1,
            min_points: 6,
        }
    }
}

/// Slows the robot down in front of sensor points.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CollisionMonitor {
    config: CollisionMonitorConfig,
}

impl CollisionMonitor {
    /// Fails if a parameter is not positive and finite.
    pub fn new(config: CollisionMonitorConfig) -> RoboticsResult<Self> {
        let valid = |v: f64| v.is_finite() && v > 0.0;
        if !(valid(config.robot_radius)
            && valid(config.time_before_collision)
            && valid(config.simulation_time_step)
            && config.min_points > 0)
        {
            return Err(RoboticsError::InvalidParameter(
                "collision monitor parameters must be positive and finite".into(),
            ));
        }
        Ok(Self { config })
    }

    /// Seconds until `points` (robot frame) are inside the robot at these
    /// speeds, if that is within `time_before_collision`.
    pub fn time_to_collision(&self, linear: f64, angular: f64, points: &[Point2D]) -> Option<f64> {
        let c = &self.config;
        let r2 = c.robot_radius * c.robot_radius;
        let hit = |pose: Pose2D| {
            let inside = |p: &&Point2D| (p.x - pose.x).powi(2) + (p.y - pose.y).powi(2) <= r2;
            points.iter().filter(inside).take(c.min_points).count() == c.min_points
        };
        let mut pose = Pose2D::new(0.0, 0.0, 0.0);
        if hit(pose) {
            return Some(0.0);
        }
        let steps = (c.time_before_collision / c.simulation_time_step + 1e-9).floor() as usize;
        for k in 1..=steps {
            pose = unicycle_step(pose, linear, angular, c.simulation_time_step);
            if hit(pose) {
                return Some(k as f64 * c.simulation_time_step);
            }
        }
        None
    }

    /// The command, scaled down if needed.
    pub fn limit(&self, linear: f64, angular: f64, points: &[Point2D]) -> (f64, f64) {
        match self.time_to_collision(linear, angular, points) {
            Some(time) => {
                let scale = time / self.config.time_before_collision;
                (scale * linear, scale * angular)
            }
            None => (linear, angular),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wall(x: f64) -> [Point2D; 21] {
        core::array::from_fn(|i| Point2D::new(x, 0.02 * (i as f64 - 10.0)))
    }

    #[test]
    fn slows_down_in_front_of_a_wall_only() {
        let monitor = CollisionMonitor::new(CollisionMonitorConfig::default()).unwrap();
        // 0.18 m of room at 0.5 m/s: contact after 0.4 s of simulation.
        let (v, w) = monitor.limit(0.5, 0.3, &wall(0.4));
        assert!((0.1..0.25).contains(&v) && (w / v - 0.6).abs() < 1e-9);
        assert_eq!(monitor.limit(0.5, 0.0, &wall(1.5)), (0.5, 0.0));
        assert_eq!(monitor.limit(-0.2, 0.0, &wall(0.4)), (-0.2, 0.0));
        // Fewer than `min_points` are taken for noise.
        assert_eq!(monitor.limit(0.5, 0.0, &wall(0.4)[..5]), (0.5, 0.0));
    }

    #[test]
    fn rejects_bad_parameters() {
        for config in [
            CollisionMonitorConfig {
                min_points: 0,
                ..Default::default()
            },
            CollisionMonitorConfig {
                robot_radius: f64::NAN,
                ..Default::default()
            },
        ] {
            assert!(CollisionMonitor::new(config).is_err());
        }
    }
}
