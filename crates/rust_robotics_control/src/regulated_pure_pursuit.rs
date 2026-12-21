//! Regulated Pure Pursuit for differential-drive robots.
//!
//! Follows the controller of Macenski et al., "Regulated Pure Pursuit for
//! Robot Path Tracking" (Autonomous Robots, 2023), which is Nav2's
//! `nav2_regulated_pure_pursuit_controller`. Parameter names match Nav2 so
//! YAML tuning carries over.
//!
//! On top of plain pure pursuit it:
//!
//! - scales the lookahead distance with speed,
//! - slows down on tight curvature and near obstacles,
//! - slows down when approaching the end of the path,
//! - rotates in place when the path points far away from the heading,
//! - limits angular acceleration while rotating in place.
//!
//! The controller needs no map: proximity regulation takes the distance to
//! the nearest obstacle as an input, which a caller can read from a costmap
//! (see `rust_robotics_planning::costmap::InflationLayerConfig::distance_at_cost`).
//! It builds without `std`.

use alloc::vec::Vec;
#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// f64 math via libm on no_std targets; on std hosts the inherent methods win
use num_traits::Float;
use rust_robotics_core::{Point2D, Pose2D, RoboticsError, RoboticsResult};

/// Parameters of [`RegulatedPurePursuit`]. Defaults are Nav2's.
#[derive(Debug, Clone, PartialEq)]
pub struct RegulatedPurePursuitConfig {
    /// Cruise speed \[m/s\].
    pub desired_linear_vel: f64,
    /// Lookahead used when velocity scaling is off \[m\].
    pub lookahead_dist: f64,
    /// Lower clamp of the velocity-scaled lookahead \[m\].
    pub min_lookahead_dist: f64,
    /// Upper clamp of the velocity-scaled lookahead \[m\].
    pub max_lookahead_dist: f64,
    /// Lookahead = speed * this time when velocity scaling is on \[s\].
    pub lookahead_time: f64,
    pub use_velocity_scaled_lookahead_dist: bool,
    /// Slow down on curves tighter than `regulated_linear_scaling_min_radius`.
    pub use_regulated_linear_velocity_scaling: bool,
    /// Slow down closer than `cost_scaling_dist` to an obstacle.
    pub use_cost_regulated_linear_velocity_scaling: bool,
    /// Turning radius below which curvature regulation applies \[m\].
    pub regulated_linear_scaling_min_radius: f64,
    /// Floor for the curvature- and cost-regulated speed \[m/s\].
    pub regulated_linear_scaling_min_speed: f64,
    /// Obstacle distance below which proximity regulation applies \[m\].
    pub cost_scaling_dist: f64,
    /// Gain of proximity regulation (`<= 1`).
    pub cost_scaling_gain: f64,
    /// Remaining path length below which the robot slows for the goal \[m\].
    pub approach_velocity_scaling_dist: f64,
    /// Floor for the approach speed \[m/s\].
    pub min_approach_linear_velocity: f64,
    /// Rotate in place when the carrot is far off the heading.
    pub use_rotate_to_heading: bool,
    /// Heading error above which to rotate in place \[rad\].
    pub rotate_to_heading_min_angle: f64,
    /// Angular speed when rotating in place \[rad/s\].
    pub rotate_to_heading_angular_vel: f64,
    /// Angular acceleration limit while rotating in place \[rad/s^2\].
    pub max_angular_accel: f64,
    /// Distance to the final point at which the goal counts as reached \[m\].
    pub goal_dist_tolerance: f64,
    /// Search this far along the path for the closest point each cycle \[m\].
    pub max_robot_pose_search_dist: f64,
}

impl Default for RegulatedPurePursuitConfig {
    fn default() -> Self {
        Self {
            desired_linear_vel: 0.5,
            lookahead_dist: 0.6,
            min_lookahead_dist: 0.3,
            max_lookahead_dist: 0.9,
            lookahead_time: 1.5,
            use_velocity_scaled_lookahead_dist: false,
            use_regulated_linear_velocity_scaling: true,
            use_cost_regulated_linear_velocity_scaling: true,
            regulated_linear_scaling_min_radius: 0.9,
            regulated_linear_scaling_min_speed: 0.25,
            cost_scaling_dist: 0.3,
            cost_scaling_gain: 1.0,
            approach_velocity_scaling_dist: 0.6,
            min_approach_linear_velocity: 0.05,
            use_rotate_to_heading: true,
            rotate_to_heading_min_angle: 0.785,
            rotate_to_heading_angular_vel: 1.8,
            max_angular_accel: 3.2,
            goal_dist_tolerance: 0.25,
            max_robot_pose_search_dist: 10.0,
        }
    }
}

impl RegulatedPurePursuitConfig {
    pub fn validate(&self) -> RoboticsResult<()> {
        let positive = [
            ("desired_linear_vel", self.desired_linear_vel),
            ("lookahead_dist", self.lookahead_dist),
            ("min_lookahead_dist", self.min_lookahead_dist),
            ("max_lookahead_dist", self.max_lookahead_dist),
            ("lookahead_time", self.lookahead_time),
            (
                "regulated_linear_scaling_min_radius",
                self.regulated_linear_scaling_min_radius,
            ),
            ("cost_scaling_dist", self.cost_scaling_dist),
            (
                "rotate_to_heading_angular_vel",
                self.rotate_to_heading_angular_vel,
            ),
            ("max_angular_accel", self.max_angular_accel),
            (
                "max_robot_pose_search_dist",
                self.max_robot_pose_search_dist,
            ),
        ];
        for (name, value) in positive {
            if !(value.is_finite() && value > 0.0) {
                return Err(RoboticsError::InvalidParameter(format!(
                    "{name} must be positive and finite"
                )));
            }
        }
        let non_negative = [
            (
                "regulated_linear_scaling_min_speed",
                self.regulated_linear_scaling_min_speed,
            ),
            ("cost_scaling_gain", self.cost_scaling_gain),
            (
                "approach_velocity_scaling_dist",
                self.approach_velocity_scaling_dist,
            ),
            (
                "min_approach_linear_velocity",
                self.min_approach_linear_velocity,
            ),
            (
                "rotate_to_heading_min_angle",
                self.rotate_to_heading_min_angle,
            ),
            ("goal_dist_tolerance", self.goal_dist_tolerance),
        ];
        for (name, value) in non_negative {
            if !(value.is_finite() && value >= 0.0) {
                return Err(RoboticsError::InvalidParameter(format!(
                    "{name} must be non-negative and finite"
                )));
            }
        }
        if self.min_lookahead_dist > self.max_lookahead_dist {
            return Err(RoboticsError::InvalidParameter(
                "min_lookahead_dist must not exceed max_lookahead_dist".into(),
            ));
        }
        Ok(())
    }
}

/// What the controller decided this cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RppMode {
    /// Driving along the path.
    Tracking,
    /// Turning in place towards the carrot.
    RotatingToHeading,
    /// Within `goal_dist_tolerance` of the final point; command is zero.
    GoalReached,
}

/// Velocity command plus diagnostics.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RppCommand {
    /// Forward speed \[m/s\].
    pub linear: f64,
    /// Yaw rate \[rad/s\].
    pub angular: f64,
    pub mode: RppMode,
    /// Lookahead point in the world frame.
    pub carrot: Point2D,
    /// Lookahead distance used \[m\].
    pub lookahead: f64,
    /// Curvature of the arc through the carrot \[1/m\].
    pub curvature: f64,
    /// Path length left from the closest point to the end \[m\].
    pub remaining: f64,
}

/// Regulated Pure Pursuit controller. Keeps the index of the closest path
/// point between calls so progress along self-intersecting paths stays
/// monotone; call [`reset`](Self::reset) when the path changes.
#[derive(Debug, Clone)]
pub struct RegulatedPurePursuit {
    config: RegulatedPurePursuitConfig,
    closest_index: usize,
    last_angular: f64,
}

impl RegulatedPurePursuit {
    pub fn new(config: RegulatedPurePursuitConfig) -> RoboticsResult<Self> {
        config.validate()?;
        Ok(Self {
            config,
            closest_index: 0,
            last_angular: 0.0,
        })
    }

    pub fn config(&self) -> &RegulatedPurePursuitConfig {
        &self.config
    }

    /// Forget progress along the previous path.
    pub fn reset(&mut self) {
        self.closest_index = 0;
        self.last_angular = 0.0;
    }

    /// Lookahead distance at speed `speed`.
    pub fn lookahead_distance(&self, speed: f64) -> f64 {
        let c = &self.config;
        if c.use_velocity_scaled_lookahead_dist {
            (speed.abs() * c.lookahead_time).clamp(c.min_lookahead_dist, c.max_lookahead_dist)
        } else {
            c.lookahead_dist
        }
    }

    /// Compute the next command.
    ///
    /// - `pose`: robot pose in the path frame.
    /// - `speed`: current forward speed, for lookahead scaling \[m/s\].
    /// - `path`: points to follow, in order.
    /// - `dt`: control period, for the angular acceleration limit \[s\].
    /// - `obstacle_distance`: distance from the robot to the nearest obstacle
    ///   \[m\], when known. Disables proximity regulation when `None`.
    pub fn compute_velocity_commands(
        &mut self,
        pose: Pose2D,
        speed: f64,
        path: &[Point2D],
        dt: f64,
        obstacle_distance: Option<f64>,
    ) -> RoboticsResult<RppCommand> {
        if path.is_empty() {
            return Err(RoboticsError::ControlError("path is empty".into()));
        }
        if !(dt.is_finite() && dt > 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "dt must be positive and finite".into(),
            ));
        }
        let c = &self.config;
        let robot = Point2D::new(pose.x, pose.y);

        // Closest point, searched forward from the last one within a window.
        if self.closest_index >= path.len() {
            self.closest_index = 0;
        }
        let mut best = self.closest_index;
        let mut best_d = distance(robot, path[best]);
        let mut travelled = 0.0;
        for i in self.closest_index + 1..path.len() {
            travelled += distance(path[i - 1], path[i]);
            if travelled > c.max_robot_pose_search_dist {
                break;
            }
            let d = distance(robot, path[i]);
            if d < best_d {
                best = i;
                best_d = d;
            }
        }
        self.closest_index = best;

        let goal = path[path.len() - 1];
        let remaining = distance(robot, path[best])
            + path[best..]
                .windows(2)
                .map(|w| distance(w[0], w[1]))
                .sum::<f64>();
        let lookahead = self.lookahead_distance(speed);
        let carrot = find_carrot(robot, &path[best..], lookahead);

        // Carrot in the robot frame.
        let (s, co) = pose.yaw.sin_cos();
        let dx = carrot.x - pose.x;
        let dy = carrot.y - pose.y;
        let cx = co * dx + s * dy;
        let cy = -s * dx + co * dy;
        let carrot_dist_sq = cx * cx + cy * cy;
        let curvature = if carrot_dist_sq > 1e-9 {
            2.0 * cy / carrot_dist_sq
        } else {
            0.0
        };

        // Require the closest point to be near the end too, so a path that
        // passes by its own goal earlier is not cut short.
        let tail = remaining - distance(robot, path[best]);
        if distance(robot, goal) <= c.goal_dist_tolerance && tail <= c.goal_dist_tolerance {
            self.last_angular = 0.0;
            return Ok(RppCommand {
                linear: 0.0,
                angular: 0.0,
                mode: RppMode::GoalReached,
                carrot,
                lookahead,
                curvature,
                remaining,
            });
        }

        let heading_error = cy.atan2(cx);
        if c.use_rotate_to_heading && heading_error.abs() > c.rotate_to_heading_min_angle {
            let target = c.rotate_to_heading_angular_vel.copysign(heading_error);
            let step = c.max_angular_accel * dt;
            let angular = target.clamp(self.last_angular - step, self.last_angular + step);
            self.last_angular = angular;
            return Ok(RppCommand {
                linear: 0.0,
                angular,
                mode: RppMode::RotatingToHeading,
                carrot,
                lookahead,
                curvature,
                remaining,
            });
        }

        let linear = self.regulated_linear_velocity(curvature, remaining, obstacle_distance);
        let angular = linear * curvature;
        self.last_angular = angular;
        Ok(RppCommand {
            linear,
            angular,
            mode: RppMode::Tracking,
            carrot,
            lookahead,
            curvature,
            remaining,
        })
    }

    /// Speed after curvature, proximity and approach regulation.
    pub fn regulated_linear_velocity(
        &self,
        curvature: f64,
        remaining: f64,
        obstacle_distance: Option<f64>,
    ) -> f64 {
        let c = &self.config;
        let desired = c.desired_linear_vel;
        let mut curvature_vel = desired;
        let mut cost_vel = desired;
        if c.use_regulated_linear_velocity_scaling {
            let radius = if curvature.abs() > 1e-9 {
                1.0 / curvature.abs()
            } else {
                f64::INFINITY
            };
            if radius < c.regulated_linear_scaling_min_radius {
                curvature_vel *= radius / c.regulated_linear_scaling_min_radius;
            }
        }
        if c.use_cost_regulated_linear_velocity_scaling {
            if let Some(d) = obstacle_distance {
                if d < c.cost_scaling_dist {
                    cost_vel *= c.cost_scaling_gain * d.max(0.0) / c.cost_scaling_dist;
                }
            }
        }
        let mut linear = curvature_vel.min(cost_vel);
        if c.use_regulated_linear_velocity_scaling || c.use_cost_regulated_linear_velocity_scaling {
            linear = linear.max(c.regulated_linear_scaling_min_speed);
        }
        if c.approach_velocity_scaling_dist > 0.0 && remaining < c.approach_velocity_scaling_dist {
            let approach = (desired * remaining / c.approach_velocity_scaling_dist)
                .max(c.min_approach_linear_velocity);
            linear = linear.min(approach);
        }
        linear.min(desired)
    }
}

/// Simulate a constant `(linear, angular)` command from `pose` for
/// `horizon` seconds in steps of `dt` and return the first pose for which
/// `in_collision` holds. This is Nav2 RPP's collision look-ahead; pair it
/// with a costmap query.
pub fn first_collision_along_arc(
    pose: Pose2D,
    linear: f64,
    angular: f64,
    horizon: f64,
    dt: f64,
    mut in_collision: impl FnMut(Pose2D) -> bool,
) -> Option<Pose2D> {
    if !(dt > 0.0 && horizon > 0.0) {
        return None;
    }
    let steps = (horizon / dt).ceil() as usize;
    let mut p = pose;
    for _ in 0..steps {
        p = unicycle_step(p, linear, angular, dt);
        if in_collision(p) {
            return Some(p);
        }
    }
    None
}

/// Exact unicycle integration over `dt`.
pub fn unicycle_step(pose: Pose2D, linear: f64, angular: f64, dt: f64) -> Pose2D {
    if angular.abs() < 1e-9 {
        let (s, c) = pose.yaw.sin_cos();
        Pose2D::new(pose.x + linear * c * dt, pose.y + linear * s * dt, pose.yaw)
    } else {
        let yaw = pose.yaw + angular * dt;
        let r = linear / angular;
        Pose2D::new(
            pose.x + r * (yaw.sin() - pose.yaw.sin()),
            pose.y - r * (yaw.cos() - pose.yaw.cos()),
            yaw,
        )
    }
}

fn distance(a: Point2D, b: Point2D) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

/// First point at `lookahead` from `robot` along `path`, interpolated on the
/// segment that crosses the lookahead circle; the last point if none does.
fn find_carrot(robot: Point2D, path: &[Point2D], lookahead: f64) -> Point2D {
    for w in path.windows(2) {
        let (a, b) = (w[0], w[1]);
        if distance(robot, b) < lookahead {
            continue;
        }
        if distance(robot, a) >= lookahead {
            return a;
        }
        // |a + t (b - a) - robot| = lookahead, t in [0, 1].
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let (fx, fy) = (a.x - robot.x, a.y - robot.y);
        let qa = dx * dx + dy * dy;
        if qa < 1e-12 {
            return b;
        }
        let qb = 2.0 * (fx * dx + fy * dy);
        let qc = fx * fx + fy * fy - lookahead * lookahead;
        let disc = (qb * qb - 4.0 * qa * qc).max(0.0);
        let t = ((-qb + disc.sqrt()) / (2.0 * qa)).clamp(0.0, 1.0);
        return Point2D::new(a.x + t * dx, a.y + t * dy);
    }
    path[path.len() - 1]
}

/// Resample `path` so consecutive points are at most `spacing` apart, which
/// keeps closest-point search and carrot interpolation smooth on sparse
/// paths.
pub fn densify_path(path: &[Point2D], spacing: f64) -> Vec<Point2D> {
    if path.len() < 2 || spacing.is_nan() || spacing <= 0.0 {
        return path.to_vec();
    }
    let mut out = Vec::with_capacity(path.len());
    out.push(path[0]);
    for w in path.windows(2) {
        let d = distance(w[0], w[1]);
        let n = (d / spacing).ceil().max(1.0) as usize;
        for k in 1..=n {
            let t = k as f64 / n as f64;
            out.push(Point2D::new(
                w[0].x + t * (w[1].x - w[0].x),
                w[0].y + t * (w[1].y - w[0].y),
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::{FRAC_PI_2, PI};

    fn straight(length: f64) -> Vec<Point2D> {
        densify_path(&[Point2D::new(0.0, 0.0), Point2D::new(length, 0.0)], 0.05)
    }

    fn controller() -> RegulatedPurePursuit {
        RegulatedPurePursuit::new(RegulatedPurePursuitConfig::default()).unwrap()
    }

    #[test]
    fn rejects_invalid_config() {
        let mut config = RegulatedPurePursuitConfig {
            desired_linear_vel: 0.0,
            ..RegulatedPurePursuitConfig::default()
        };
        assert!(RegulatedPurePursuit::new(config.clone()).is_err());
        config.desired_linear_vel = 0.5;
        config.min_lookahead_dist = 2.0;
        assert!(RegulatedPurePursuit::new(config).is_err());
    }

    #[test]
    fn drives_straight_at_cruise_speed() {
        let mut rpp = controller();
        let cmd = rpp
            .compute_velocity_commands(Pose2D::origin(), 0.5, &straight(5.0), 0.05, None)
            .unwrap();
        assert_eq!(cmd.mode, RppMode::Tracking);
        assert!((cmd.linear - 0.5).abs() < 1e-12);
        assert!(cmd.angular.abs() < 1e-12);
        assert!((cmd.carrot.x - 0.6).abs() < 1e-9);
    }

    #[test]
    fn rotates_in_place_when_path_is_behind() {
        let mut rpp = controller();
        let cmd = rpp
            .compute_velocity_commands(Pose2D::new(0.0, 0.0, PI), 0.0, &straight(5.0), 0.05, None)
            .unwrap();
        assert_eq!(cmd.mode, RppMode::RotatingToHeading);
        assert_eq!(cmd.linear, 0.0);
        // Limited by max_angular_accel * dt from rest.
        assert!((cmd.angular.abs() - 3.2 * 0.05).abs() < 1e-12);
    }

    #[test]
    fn curvature_regulation_slows_on_tight_turns() {
        let rpp = controller();
        let fast = rpp.regulated_linear_velocity(0.5, 10.0, None);
        let slow = rpp.regulated_linear_velocity(1.0 / 0.45, 10.0, None);
        assert!((fast - 0.5).abs() < 1e-12);
        assert!((slow - 0.25).abs() < 1e-12);
        let tighter = rpp.regulated_linear_velocity(10.0, 10.0, None);
        assert!((tighter - 0.25).abs() < 1e-12, "floored at min speed");
    }

    #[test]
    fn proximity_regulation_slows_near_obstacles() {
        let config = RegulatedPurePursuitConfig {
            regulated_linear_scaling_min_speed: 0.1,
            ..RegulatedPurePursuitConfig::default()
        };
        let rpp = RegulatedPurePursuit::new(config).unwrap();
        let v = rpp.regulated_linear_velocity(0.0, 10.0, Some(0.15));
        assert!((v - 0.25).abs() < 1e-12);
        let v = rpp.regulated_linear_velocity(0.0, 10.0, Some(1.0));
        assert!((v - 0.5).abs() < 1e-12);
    }

    #[test]
    fn approach_regulation_slows_for_goal() {
        let rpp = controller();
        let v = rpp.regulated_linear_velocity(0.0, 0.3, None);
        assert!((v - 0.25).abs() < 1e-12);
        let v = rpp.regulated_linear_velocity(0.0, 0.0, None);
        assert!((v - 0.05).abs() < 1e-12);
    }

    #[test]
    fn velocity_scaled_lookahead_is_clamped() {
        let rpp = RegulatedPurePursuit::new(RegulatedPurePursuitConfig {
            use_velocity_scaled_lookahead_dist: true,
            ..RegulatedPurePursuitConfig::default()
        })
        .unwrap();
        assert!((rpp.lookahead_distance(0.0) - 0.3).abs() < 1e-12);
        assert!((rpp.lookahead_distance(0.4) - 0.6).abs() < 1e-12);
        assert!((rpp.lookahead_distance(2.0) - 0.9).abs() < 1e-12);
    }

    #[test]
    fn reports_goal_reached() {
        let mut rpp = controller();
        let path = straight(1.0);
        let cmd = rpp
            .compute_velocity_commands(Pose2D::new(0.9, 0.0, 0.0), 0.1, &path, 0.05, None)
            .unwrap();
        assert_eq!(cmd.mode, RppMode::GoalReached);
        assert_eq!((cmd.linear, cmd.angular), (0.0, 0.0));
    }

    #[test]
    fn closed_loop_tracks_an_l_shaped_path() {
        let path = densify_path(
            &[
                Point2D::new(0.0, 0.0),
                Point2D::new(3.0, 0.0),
                Point2D::new(3.0, 3.0),
            ],
            0.05,
        );
        let mut rpp = controller();
        let mut pose = Pose2D::origin();
        let mut speed = 0.0;
        let dt = 0.05;
        let mut max_deviation: f64 = 0.0;
        let mut reached = false;
        for _ in 0..2000 {
            let cmd = rpp
                .compute_velocity_commands(pose, speed, &path, dt, None)
                .unwrap();
            if cmd.mode == RppMode::GoalReached {
                reached = true;
                break;
            }
            pose = unicycle_step(pose, cmd.linear, cmd.angular, dt);
            speed = cmd.linear;
            let deviation = path
                .iter()
                .map(|p| distance(*p, Point2D::new(pose.x, pose.y)))
                .fold(f64::INFINITY, f64::min);
            max_deviation = max_deviation.max(deviation);
        }
        assert!(reached);
        assert!(max_deviation < 0.25, "deviation {max_deviation}");
        assert!((pose.x - 3.0).abs() < 0.3 && (pose.y - 3.0).abs() < 0.3);
    }

    #[test]
    fn collision_lookahead_finds_wall() {
        let hit = first_collision_along_arc(Pose2D::origin(), 0.5, 0.0, 3.0, 0.1, |p| p.x > 1.0);
        let hit = hit.unwrap();
        assert!(hit.x > 1.0 && hit.x < 1.1);
        assert!(
            first_collision_along_arc(Pose2D::origin(), 0.5, 0.0, 1.0, 0.1, |p| p.x > 1.0)
                .is_none()
        );
    }

    #[test]
    fn unicycle_quarter_turn() {
        let p = unicycle_step(Pose2D::origin(), FRAC_PI_2, FRAC_PI_2, 1.0);
        assert!((p.x - 1.0).abs() < 1e-12);
        assert!((p.y - 1.0).abs() < 1e-12);
        assert!((p.yaw - FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn densify_respects_spacing() {
        let dense = densify_path(&[Point2D::new(0.0, 0.0), Point2D::new(1.0, 0.0)], 0.3);
        assert_eq!(dense.len(), 5);
        assert!(dense
            .windows(2)
            .all(|w| distance(w[0], w[1]) <= 0.3 + 1e-12));
    }
}
