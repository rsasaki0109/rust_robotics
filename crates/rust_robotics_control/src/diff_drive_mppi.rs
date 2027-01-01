//! Model predictive path integral (MPPI) control for differential-drive
//! robots on a costmap, the counterpart of Nav2's `nav2_mppi_controller`.
//!
//! Every cycle samples velocity sequences around the previous solution,
//! rolls them out with the robot's velocity and acceleration limits, scores
//! them and blends them with softmax weights (Williams et al., "Information
//! Theoretic Model Predictive Control", 2018). A rollout is scored on
//!
//! - the cells it crosses (a blocked cell rules it out),
//! - how close it comes to where moving obstacles will be, if any are given
//!   (see [`moving_obstacle_tracker`](crate::moving_obstacle_tracker)),
//! - its distance from the path, except next to blocked stretches of the
//!   path, which it is free to leave,
//! - its progress along the path and its final heading,
//! - driving backwards and changes of yaw rate.
//!
//! The map is a borrowed [`CostGrid`], so any costmap with Nav2 cost
//! semantics works. The whole batch advances one step at a time and is scored
//! on the way, so only its velocities are stored, not its positions. It uses
//! no trigonometric calls, so the compiler can vectorize it.

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics_core::{Point2D, Pose2D, RoboticsError, RoboticsResult};

use crate::collision_monitor::distance_to_outline;
use crate::evasive_monitor::drive;
use crate::moving_obstacle_tracker::MovingObstacle;

/// Lowest cost at which the robot centre is in collision (Nav2's
/// `INSCRIBED_INFLATED_OBSTACLE`).
const BLOCKED_COST: u8 = 253;
/// Nav2's `NO_INFORMATION`.
const UNKNOWN_COST: u8 = 255;

/// Borrowed row-major cost grid with Nav2 cost values, row 0 at the lowest y.
#[derive(Debug, Clone, Copy)]
pub struct CostGrid<'a> {
    data: &'a [u8],
    width: usize,
    height: usize,
    resolution: f64,
    origin: Point2D,
    /// Headings with which the robot would touch something, and those with which
    /// it comes close, one bit for each of 64.
    headings: Option<(&'a [u64], &'a [u64])>,
    /// Added to the number of a heading.
    faces: u32,
}

impl<'a> CostGrid<'a> {
    /// `origin` is the world position of the grid's lower-left corner.
    pub fn new(
        data: &'a [u8],
        width: usize,
        height: usize,
        resolution: f64,
        origin: Point2D,
    ) -> RoboticsResult<Self> {
        if width == 0
            || height == 0
            || data.len() != width * height
            || i32::try_from(data.len()).is_err()
        {
            return Err(RoboticsError::InvalidParameter(
                "cost grid size does not match its data, or is too large".into(),
            ));
        }
        if !(resolution.is_finite() && resolution > 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "cost grid resolution must be positive".into(),
            ));
        }
        Ok(Self {
            data,
            width,
            height,
            resolution,
            origin,
            headings: None,
            faces: 0,
        })
    }

    /// For a robot that is not round: for each cell the headings with which it
    /// touches something there, and those with which it touches or comes close,
    /// as one bit for each of 64 headings from the x axis on to the left. Fails
    /// unless there are as many as cells.
    pub fn with_headings(mut self, blocked: &'a [u64], close: &'a [u64]) -> RoboticsResult<Self> {
        if blocked.len() != self.data.len() || close.len() != self.data.len() {
            return Err(RoboticsError::InvalidParameter(
                "headings must be given for every cell".into(),
            ));
        }
        self.headings = Some((blocked, close));
        Ok(self)
    }

    /// Add the cost of touching something and of coming close to it to rollouts
    /// in these cells, with these headings.
    fn add_heading_costs(
        &self,
        cells: &[i32],
        (cos, sin): (&[f32], &[f32]),
        (touching, near): (f32, f32),
        costs: &mut [f32],
    ) {
        let Some((blocked, close)) = self.headings else {
            return;
        };
        for (((cost, &cell), &cos), &sin) in costs.iter_mut().zip(cells).zip(cos).zip(sin) {
            let Some(&bits) = close.get(cell as usize) else {
                continue;
            };
            if bits == 0 || *cost == f32::INFINITY {
                continue;
            }
            let k = (heading_bit(cos, sin) + self.faces) & 63;
            if blocked[cell as usize] >> k & 1 == 1 {
                *cost += touching;
            } else if bits >> k & 1 == 1 {
                *cost += near;
            }
        }
    }

    /// Whether a robot at these grid coordinates touches something.
    fn touches(&self, gx: f32, gy: f32, cos: f32, sin: f32) -> bool {
        let inside = gx >= 0.0 && gy >= 0.0 && gx < self.width as f32 && gy < self.height as f32;
        let cell = gy as usize * self.width + gx as usize;
        let bits = self.headings.filter(|_| inside).map(|(b, _)| b[cell]);
        bits.is_some_and(|b| b >> ((heading_bit(cos, sin) + self.faces) & 63) & 1 == 1)
    }

    /// Cost values, row by row.
    pub fn data(&self) -> &'a [u8] {
        self.data
    }

    /// Cells per row.
    pub fn width(&self) -> usize {
        self.width
    }

    /// Cell size \[m\].
    pub fn resolution(&self) -> f64 {
        self.resolution
    }

    /// World position of the lower-left corner.
    pub fn origin(&self) -> Point2D {
        self.origin
    }

    /// Cost at grid coordinates (cells from the origin); outside the grid
    /// counts as blocked.
    #[inline]
    fn cost(&self, gx: f32, gy: f32) -> u8 {
        if gx >= 0.0 && gy >= 0.0 && gx < self.width as f32 && gy < self.height as f32 {
            let index = gy as usize * self.width + gx as usize;
            self.data.get(index).copied().unwrap_or(BLOCKED_COST)
        } else {
            BLOCKED_COST
        }
    }

    /// Add to each of `costs` what `cell_cost` says of the cell its rollout
    /// is in. `cells` is scratch space of the same length.
    fn add_costs(
        &self,
        x: &[f32],
        y: &[f32],
        cell_cost: &[f32; 256],
        cells: &mut [i32],
        costs: &mut [f32],
    ) {
        let (width, height) = (self.width as f32, self.height as f32);
        // Whole part of a number from 0 to 2^22: near 1.5 * 2^23 neighbouring
        // numbers are 1 apart, and the lowest bits count them. A checked cast
        // would keep this loop from being vectorized.
        let whole = |v: f32| ((v - 0.5 + 12_582_912.0).to_bits() & 0x3f_ffff) as i32;
        let columns = self.width as i32;
        for ((cell, &x), &y) in cells.iter_mut().zip(x).zip(y) {
            let inside = (x >= 0.0) & (y >= 0.0) & (x < width) & (y < height);
            let index = whole(y).wrapping_mul(columns).wrapping_add(whole(x));
            *cell = if inside { index } else { -1 };
        }
        for (cost, &cell) in costs.iter_mut().zip(&*cells) {
            let value = self.data.get(cell as usize).copied();
            *cost += cell_cost[usize::from(value.unwrap_or(BLOCKED_COST))];
        }
    }
}

/// Which of 64 headings this is, to within a hundredth of a radian.
#[inline]
fn heading_bit(cos: f32, sin: f32) -> u32 {
    let (a, b) = (cos.abs(), sin.abs());
    let t = a.min(b) / a.max(b).max(1e-9);
    let part = t * (std::f32::consts::FRAC_PI_4 + 0.273 * (1.0 - t));
    let angle = if b > a {
        std::f32::consts::FRAC_PI_2 - part
    } else {
        part
    };
    let angle = if cos < 0.0 {
        std::f32::consts::PI - angle
    } else {
        angle
    };
    let angle = if sin < 0.0 {
        std::f32::consts::TAU - angle
    } else {
        angle
    };
    (angle * (64.0 / std::f32::consts::TAU) + 0.5) as u32 & 63
}

/// Parameters of [`DiffDriveMppi`]. Limits, horizon and batch size
/// default to Nav2's MPPI configuration; the rest was tuned for this controller.
#[derive(Debug, Clone, PartialEq)]
pub struct DiffDriveMppiConfig {
    /// Steps per rollout.
    pub time_steps: usize,
    /// Step length \[s\]; call the controller at this period.
    pub model_dt: f64,
    /// Rollouts per cycle.
    pub batch_size: usize,
    /// Top forward speed \[m/s\].
    pub vx_max: f64,
    /// Top reverse speed, negative or zero \[m/s\].
    pub vx_min: f64,
    /// Top yaw rate \[rad/s\].
    pub wz_max: f64,
    /// Linear acceleration limit \[m/s^2\].
    pub ax_max: f64,
    /// Angular acceleration limit \[rad/s^2\].
    pub az_max: f64,
    /// Turn no more abruptly than this unless a moving obstacle comes
    /// near, see `moving_alert` \[rad/s^2\]. Only matters below `az_max`.
    pub calm_az_max: f64,
    /// Standard deviation of the forward speed noise \[m/s\].
    pub vx_std: f64,
    /// Standard deviation of the yaw rate noise \[rad/s\].
    pub wz_std: f64,
    /// Correlation of the noise between consecutive steps, in `[0, 1)`.
    /// Correlated noise reaches farther to the side with the same spread
    /// and leaves less chatter in the average than white noise (0).
    pub noise_correlation: f64,
    /// Softmax temperature: lower follows the best rollouts more closely.
    pub temperature: f64,
    /// The same while a moving obstacle comes near.
    pub moving_temperature: f64,
    /// Weight of the mean cell cost, scaled so the highest free cost is 1.
    pub obstacle_weight: f64,
    /// Cells that cost more than this lie in a tight place: `tight_weight`
    /// and `tight_speed` come in from here up to the highest free cost.
    pub tight_cost: u8,
    /// Weight of the mean square of how much further rollouts come above
    /// `tight_cost` than the path does there, from 0 to 1. Unlike
    /// `obstacle_weight` it does not hold the robot back from a narrow gap
    /// that the path leads through.
    pub tight_weight: f64,
    /// Top speed where the way only just fits; between `tight_cost` and there
    /// it falls off evenly. No effect at `vx_max` or above, and less the
    /// nearer a moving obstacle comes \[m/s\].
    pub tight_speed: f64,
    /// Radius of the robot, for its distance to moving obstacles \[m\]. The
    /// cost grid already accounts for it.
    pub robot_radius: f64,
    /// Weight of coming near a moving obstacle: the mean over the rollout of
    /// how deep it is inside `moving_margin`, squared.
    pub moving_weight: f64,
    /// Distance kept from moving obstacles \[m\].
    pub moving_margin: f64,
    /// The limits and weights for moving obstacles apply in full when the
    /// present plan would come inside `moving_margin`, not at all when it
    /// stays this much further away, and in part in between \[m\].
    pub moving_alert: f64,
    /// Weight of the mean squared distance from the path \[1/m^2\].
    pub path_weight: f64,
    /// Weight of path length not covered, as a fraction of what top speed
    /// would cover over the horizon.
    pub progress_weight: f64,
    /// Weight of `1 - cos` of the final heading error to the path.
    pub heading_weight: f64,
    /// Weight of the mean reverse speed \[s/m\].
    pub reverse_weight: f64,
    /// Weight of the mean squared angular acceleration \[s^4/rad^2\].
    pub smoothness_weight: f64,
    /// The same while a moving obstacle comes near and reacting fast matters
    /// more than driving smoothly.
    pub moving_smoothness_weight: f64,
    /// Path points within this distance of a blocked one do not attract
    /// rollouts \[m\].
    pub detour_margin: f64,
    /// Drive through unknown cells.
    pub allow_unknown: bool,
    /// Seed of the noise.
    pub seed: u64,
}

impl Default for DiffDriveMppiConfig {
    fn default() -> Self {
        Self {
            time_steps: 56,
            model_dt: 0.05,
            batch_size: 2000,
            vx_max: 0.5,
            vx_min: -0.35,
            wz_max: 1.9,
            ax_max: 2.5,
            az_max: 3.2,
            calm_az_max: 3.2,
            vx_std: 0.1,
            wz_std: 0.3,
            noise_correlation: 0.9,
            temperature: 5.0,
            moving_temperature: 5.0,
            obstacle_weight: 3.0,
            tight_cost: 127,
            tight_weight: 0.0,
            tight_speed: 0.5,
            robot_radius: 0.22,
            moving_weight: 500.0,
            moving_margin: 0.3,
            moving_alert: 0.6,
            path_weight: 600.0,
            progress_weight: 50.0,
            heading_weight: 10.0,
            reverse_weight: 300.0,
            smoothness_weight: 20.0,
            moving_smoothness_weight: 5.0,
            detour_margin: 0.6,
            allow_unknown: true,
            seed: 0,
        }
    }
}

impl DiffDriveMppiConfig {
    /// Check that every parameter is in range.
    pub fn validate(&self) -> RoboticsResult<()> {
        let invalid = |what: &str| Err(RoboticsError::InvalidParameter(what.to_string()));
        if self.time_steps < 2 || self.batch_size == 0 {
            return invalid("time_steps must be at least 2 and batch_size positive");
        }
        for (name, value) in [
            ("model_dt", self.model_dt),
            ("vx_max", self.vx_max),
            ("wz_max", self.wz_max),
            ("ax_max", self.ax_max),
            ("az_max", self.az_max),
            ("calm_az_max", self.calm_az_max),
            ("vx_std", self.vx_std),
            ("wz_std", self.wz_std),
            ("temperature", self.temperature),
            ("tight_speed", self.tight_speed),
            ("moving_temperature", self.moving_temperature),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return invalid(&format!("{name} must be positive and finite"));
            }
        }
        for (name, value) in [
            ("vx_min", -self.vx_min),
            ("obstacle_weight", self.obstacle_weight),
            ("tight_weight", self.tight_weight),
            ("robot_radius", self.robot_radius),
            ("moving_weight", self.moving_weight),
            ("moving_margin", self.moving_margin),
            ("moving_alert", self.moving_alert),
            ("path_weight", self.path_weight),
            ("progress_weight", self.progress_weight),
            ("heading_weight", self.heading_weight),
            ("reverse_weight", self.reverse_weight),
            ("smoothness_weight", self.smoothness_weight),
            ("moving_smoothness_weight", self.moving_smoothness_weight),
            ("detour_margin", self.detour_margin),
        ] {
            if !(value.is_finite() && value >= 0.0) {
                return invalid(&format!("{name} is out of range"));
            }
        }
        if !(0.0..1.0).contains(&self.noise_correlation) {
            return invalid("noise_correlation must be in [0, 1)");
        }
        // The rollout's heading update is a series in the turn per step.
        if self.wz_max * self.model_dt > 0.5 {
            return invalid("wz_max * model_dt must not exceed 0.5 rad");
        }
        Ok(())
    }
}

/// Velocity command and how the cycle went.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DiffDriveMppiCommand {
    /// Forward speed \[m/s\].
    pub linear: f64,
    /// Yaw rate \[rad/s\].
    pub angular: f64,
    /// Share of the rollouts that were free of collision.
    pub collision_free: f64,
    /// Path length left from the closest point to the end \[m\].
    pub remaining: f64,
}

/// Spacing the path is resampled to \[m\].
const PATH_SPACING: f64 = 0.05;
/// Cost of an inscribed cell while the robot is getting out of one, relative
/// to the most expensive free cell.
const ESCAPE_FACTOR: f32 = 20.0;
/// Likewise of a place where a robot that is not round comes close to something.
const CLOSE_FACTOR: f32 = 1.0;
/// Steps between path distance samples.
const PATH_STRIDE: usize = 4;
/// Time over which angular acceleration is measured \[s\]. Between single
/// steps the sampling noise would drown the turns it is meant to soften.
const SMOOTHNESS_SPAN: f64 = 0.5;
/// The end of the path is near when no more than this is left of it \[m\].
const NEAR_END: f64 = 0.5;
/// Deceleration before tight places \[m/s^2\].
const TIGHT_DECEL: f64 = 0.5;
/// Past commands the smoothing filter looks at.
const HISTORY: usize = 4;
/// Starting points in the table of noise.
const NOISE_STARTS: usize = 1 << 15;

/// One resampled path point, in grid-independent world coordinates.
#[derive(Debug, Clone, Copy)]
struct PathPoint {
    x: f64,
    y: f64,
    /// Unit direction of travel.
    tx: f64,
    ty: f64,
}

/// MPPI path-following controller for a differential drive.
#[derive(Debug, Clone)]
pub struct DiffDriveMppi {
    config: DiffDriveMppiConfig,
    path: Vec<PathPoint>,
    /// Real spacing of `path`.
    spacing: f64,
    closest: usize,
    moving: Vec<MovingObstacle>,
    /// Corners of a robot that is not round.
    outline: Vec<Point2D>,
    /// It follows the path backwards.
    backward: bool,
    /// Yaw acceleration limit of this cycle.
    az_now: f64,
    /// Top speed of this cycle.
    vx_now: f64,
    /// Top speed asked for where the robot is.
    speed_limit: f64,
    pending: Vec<(f64, f64)>,
    /// Current solution, one entry per step.
    v_plan: Vec<f32>,
    w_plan: Vec<f32>,
    history: [[f32; HISTORY]; 2],
    /// Standard normal samples, read from a random start at every step.
    noise: Vec<f32>,
    rng: StdRng,
    // Rollouts, `[step * batch + rollout]`.
    v: Vec<f32>,
    w: Vec<f32>,
    // Per rollout, at the step reached; positions in grid cells.
    x: Vec<f32>,
    y: Vec<f32>,
    drift_v: Vec<f32>,
    drift_w: Vec<f32>,
    /// Index of the cell it is in.
    cell: Vec<i32>,
    cos: Vec<f32>,
    sin: Vec<f32>,
    cost: Vec<f32>,
    reach: Vec<u32>,
}

impl DiffDriveMppi {
    /// Create a controller; fails if the configuration is invalid.
    pub fn new(config: DiffDriveMppiConfig) -> RoboticsResult<Self> {
        config.validate()?;
        let (steps, batch) = (config.time_steps, config.batch_size);
        let mut rng = StdRng::seed_from_u64(config.seed);
        let noise = (0..(NOISE_STARTS + batch).div_ceil(2))
            .flat_map(|_| {
                let radius = (-2.0 * (1.0 - rng.random::<f64>()).ln()).sqrt();
                let (s, c) = (std::f64::consts::TAU * rng.random::<f64>()).sin_cos();
                [(radius * c) as f32, (radius * s) as f32]
            })
            .collect();
        Ok(Self {
            path: Vec::new(),
            spacing: PATH_SPACING,
            closest: 0,
            moving: Vec::new(),
            outline: Vec::new(),
            backward: false,
            az_now: config.az_max,
            vx_now: config.vx_max,
            speed_limit: f64::INFINITY,
            pending: Vec::new(),
            v_plan: vec![0.0; steps],
            w_plan: vec![0.0; steps],
            history: [[0.0; HISTORY]; 2],
            noise,
            rng,
            v: vec![0.0; steps * batch],
            w: vec![0.0; steps * batch],
            x: vec![0.0; batch],
            y: vec![0.0; batch],
            drift_v: vec![0.0; batch],
            drift_w: vec![0.0; batch],
            cell: vec![0; batch],
            cos: vec![0.0; batch],
            sin: vec![0.0; batch],
            cost: vec![0.0; batch],
            reach: vec![0; batch],
            config,
        })
    }

    /// The configuration in use.
    pub fn config(&self) -> &DiffDriveMppiConfig {
        &self.config
    }

    /// Follow a new path. The current motion is kept, so replanning does
    /// not make the robot stutter; call [`reset`](Self::reset) after a stop.
    pub fn set_path(&mut self, path: &[Point2D]) -> RoboticsResult<()> {
        let mut length = vec![0.0];
        for w in path.windows(2) {
            length.push(length[length.len() - 1] + (w[1].x - w[0].x).hypot(w[1].y - w[0].y));
        }
        let total = length[length.len() - 1];
        if !(total.is_finite() && total > 0.0) {
            return Err(RoboticsError::ControlError(
                "path needs two distinct points".into(),
            ));
        }
        let n = (total / PATH_SPACING).ceil().max(1.0) as usize;
        self.spacing = total / n as f64;
        let mut segment = 0;
        let points: Vec<Point2D> = (0..=n)
            .map(|k| {
                let s = (k as f64 * self.spacing).min(total);
                while segment + 2 < path.len() && length[segment + 1] < s {
                    segment += 1;
                }
                let span = length[segment + 1] - length[segment];
                let t = if span > 0.0 {
                    ((s - length[segment]) / span).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let (a, b) = (path[segment], path[segment + 1]);
                Point2D::new(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y))
            })
            .collect();
        self.path = (0..=n)
            .map(|k| {
                // Central difference, so corners get a mean direction.
                let (a, b) = (points[k.saturating_sub(1)], points[(k + 1).min(n)]);
                let d = (b.x - a.x).hypot(b.y - a.y).max(1e-9);
                PathPoint {
                    x: points[k].x,
                    y: points[k].y,
                    tx: (b.x - a.x) / d,
                    ty: (b.y - a.y) / d,
                }
            })
            .collect();
        self.closest = 0;
        Ok(())
    }

    /// Follow the path backwards from now on, or forwards again. What was planned
    /// so far is forgotten if this is a change.
    pub fn set_backward(&mut self, backward: bool) {
        if std::mem::replace(&mut self.backward, backward) != backward {
            let closest = self.closest;
            self.reset();
            self.closest = closest;
        }
    }

    /// For a robot that is not round: its corners in order, in its own frame, to
    /// keep them away from moving obstacles. What stands still comes with
    /// [`CostGrid::with_headings`]. `robot_radius` should be that of the largest
    /// circle inside. None for a round one.
    pub fn set_outline(&mut self, corners: &[Point2D]) {
        self.outline = corners.to_vec();
    }

    /// Obstacles to avoid by prediction, at their positions now. They stay
    /// in force, and in place, until the next call.
    pub fn set_moving_obstacles(&mut self, obstacles: &[MovingObstacle]) {
        self.moving = obstacles.to_vec();
    }

    /// Change [`moving_margin`](DiffDriveMppiConfig::moving_margin), for a
    /// path that was timed to pass closer by. Fails unless it is positive.
    pub fn set_moving_margin(&mut self, margin: f64) -> RoboticsResult<()> {
        if !(margin.is_finite() && margin > 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "moving_margin must be positive and finite".into(),
            ));
        }
        self.config.moving_margin = margin;
        Ok(())
    }

    /// Go no faster than this for now \[m/s\], as in a zone where people work;
    /// `f64::INFINITY` lifts it. It stays in force until the next call. A robot
    /// that is faster brakes as hard as `ax_max` allows. Fails unless it is
    /// positive.
    pub fn set_speed_limit(&mut self, limit: f64) -> RoboticsResult<()> {
        if limit.is_nan() || limit <= 0.0 {
            return Err(RoboticsError::InvalidParameter(
                "a speed limit must be positive".into(),
            ));
        }
        self.speed_limit = limit;
        Ok(())
    }

    /// Commands sent to the base but not yet carried out, oldest first, one
    /// per `model_dt`. With a base that reacts late, the controller then
    /// plans from where the robot will be when its command takes effect.
    /// They stay in force until the next call; none by default.
    pub fn set_pending_commands(&mut self, commands: impl IntoIterator<Item = (f64, f64)>) {
        self.pending = commands.into_iter().collect();
    }

    /// Forget the current solution, as after a stop.
    pub fn reset(&mut self) {
        self.v_plan.fill(0.0);
        self.w_plan.fill(0.0);
        self.history = [[0.0; HISTORY]; 2];
        self.closest = 0;
    }

    /// Compute the next command from the robot's pose and measured speeds.
    /// Fails when no path is set or every rollout collides; the caller
    /// should then stop and replan.
    pub fn compute_velocity_commands(
        &mut self,
        pose: Pose2D,
        linear: f64,
        angular: f64,
        grid: &CostGrid<'_>,
    ) -> RoboticsResult<DiffDriveMppiCommand> {
        if !self.backward {
            return self.compute(pose, linear, angular, grid);
        }
        if self.config.vx_min >= 0.0 {
            return Err(RoboticsError::ControlError(
                "the robot cannot drive backwards".into(),
            ));
        }
        let grid = &CostGrid { faces: 32, ..*grid };
        // The same as a robot that faces the other way and drives forwards.
        let turn = |c: &mut DiffDriveMppiConfig| {
            (c.vx_max, c.vx_min) = (-c.vx_min, -c.vx_max);
        };
        turn(&mut self.config);
        self.pending.iter_mut().for_each(|c| c.0 = -c.0);
        self.outline
            .iter_mut()
            .for_each(|p| (p.x, p.y) = (-p.x, -p.y));
        let faced = Pose2D::new(pose.x, pose.y, pose.yaw + std::f64::consts::PI);
        let command = self.compute(faced, -linear, angular, grid);
        turn(&mut self.config);
        self.pending.iter_mut().for_each(|c| c.0 = -c.0);
        self.outline
            .iter_mut()
            .for_each(|p| (p.x, p.y) = (-p.x, -p.y));
        command.map(|c| DiffDriveMppiCommand {
            linear: -c.linear,
            ..c
        })
    }

    fn compute(
        &mut self,
        pose: Pose2D,
        linear: f64,
        angular: f64,
        grid: &CostGrid<'_>,
    ) -> RoboticsResult<DiffDriveMppiCommand> {
        if self.path.is_empty() {
            return Err(RoboticsError::ControlError("no path set".into()));
        }
        let c = &self.config;
        let (mut pose, mut speeds) = (pose, (linear, angular));
        for &command in &self.pending {
            (pose, speeds) = drive(pose, speeds, command, (c.ax_max, c.az_max), c.model_dt);
        }
        let (linear, angular) = speeds;
        self.advance_closest(pose);
        let near = self.moving_in_reach(pose);
        let alert = self.alert(pose, linear as f32, angular as f32, grid, &near);
        let limit = self.tight_limit(pose, linear, grid);
        let c = &self.config;
        let blend = |calm: f64, alarmed: f64| calm + alert * (alarmed - calm);
        self.az_now = blend(c.az_max.min(c.calm_az_max), c.az_max);
        let braked = linear - c.ax_max * c.model_dt;
        self.vx_now = blend(limit, c.vx_max).min(self.speed_limit.max(braked));
        let smoothness = blend(c.smoothness_weight, c.moving_smoothness_weight);
        let temperature = blend(c.temperature, c.moving_temperature);
        // An obstacle or a jump in localization may have put the robot inside
        // the inscribed margin. Let it drive out rather than wait for a hit.
        let (gx, gy) = (
            ((pose.x - grid.origin.x) / grid.resolution) as f32,
            ((pose.y - grid.origin.y) / grid.resolution) as f32,
        );
        let escaping = grid.cost(gx, gy) == BLOCKED_COST;
        let (sin, cos) = pose.yaw.sin_cos();
        let touching = grid.touches(gx, gy, cos as f32, sin as f32);
        let escaping = (escaping, touching);
        self.rollout(pose, (linear as f32, angular as f32), grid, escaping, &near);
        let escaping = escaping.0 || touching;
        self.score_controls(smoothness);

        let (best_rollout, best) = self
            .cost
            .iter()
            .copied()
            .enumerate()
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap_or((0, f32::INFINITY));
        if best == f32::INFINITY {
            self.v_plan.fill(0.0);
            self.w_plan.fill(0.0);
            return Err(RoboticsError::ControlError("every rollout collides".into()));
        }
        let free = self.cost.iter().filter(|c| c.is_finite()).count();
        let scale = -1.0 / temperature as f32;
        let mut sum = 0.0;
        for c in &mut self.cost {
            // Colliding rollouts have infinite cost, hence zero weight.
            *c = ((*c - best) * scale).exp();
            sum += *c;
        }
        let batch = self.config.batch_size;
        for (plan, samples) in [(&mut self.v_plan, &self.v), (&mut self.w_plan, &self.w)] {
            for (u, row) in plan.iter_mut().zip(samples.chunks_exact(batch)) {
                *u = weighted_sum(&self.cost, row) / sum;
            }
        }
        smooth(&mut self.v_plan, &self.history[0]);
        smooth(&mut self.w_plan, &self.history[1]);
        if !escaping && self.plan_collides(pose, linear as f32, angular as f32, grid) {
            // The mean of rollouts passing an obstacle on either side runs
            // into it; commit to the best single one instead.
            for t in 0..self.config.time_steps {
                self.v_plan[t] = self.v[t * batch + best_rollout];
                self.w_plan[t] = self.w[t * batch + best_rollout];
            }
        }

        let command = (self.v_plan[0], self.w_plan[0]);
        for (plan, history) in [&mut self.v_plan, &mut self.w_plan]
            .into_iter()
            .zip(&mut self.history)
        {
            history.rotate_left(1);
            history[HISTORY - 1] = plan[0];
            // Warm start for the next cycle: drop the step just taken.
            plan.copy_within(1.., 0);
        }
        Ok(DiffDriveMppiCommand {
            linear: f64::from(command.0),
            angular: f64::from(command.1),
            collision_free: free as f64 / batch as f64,
            remaining: (self.path.len() - 1 - self.closest) as f64 * self.spacing,
        })
    }

    /// Move the closest path point forward, within reach of one horizon.
    fn advance_closest(&mut self, pose: Pose2D) {
        let c = &self.config;
        let window = (c.vx_max * c.model_dt * c.time_steps as f64 / self.spacing).ceil() as usize;
        let end = (self.closest + window + 1).min(self.path.len());
        let d2 = |p: &PathPoint| (p.x - pose.x).powi(2) + (p.y - pose.y).powi(2);
        self.closest = (self.closest..end)
            .min_by(|&a, &b| d2(&self.path[a]).total_cmp(&d2(&self.path[b])))
            .unwrap_or(self.closest);
    }

    /// Sample controls, integrate them and fill `cost` with what depends on
    /// where they lead; colliding rollouts get infinity.
    fn rollout(
        &mut self,
        pose: Pose2D,
        (v0, w0): (f32, f32),
        grid: &CostGrid<'_>,
        (escaping, touching): (bool, bool),
        moving: &[MovingObstacle],
    ) {
        let c = &self.config;
        let batch = c.batch_size;
        let dt = c.model_dt as f32;
        let (std_v, std_w) = (c.vx_std as f32, c.wz_std as f32);
        let (step_v, step_w) = (c.ax_max as f32 * dt, self.az_now as f32 * dt);
        let v_lo = c.vx_min.max(-self.speed_limit) as f32;
        let (v_hi, w_hi) = (self.vx_now as f32, c.wz_max as f32);
        let keep = c.noise_correlation as f32;
        let fresh = (1.0 - keep * keep).sqrt();
        let to_cells = dt / grid.resolution as f32;
        let cell_cost = self.cell_costs(escaping, self.cost_of_end(grid));
        let gain = c.obstacle_weight as f32 / c.time_steps as f32;
        let heading_cost = match touching {
            true => (gain * ESCAPE_FACTOR, gain * CLOSE_FACTOR),
            false => (f32::INFINITY, gain * CLOSE_FACTOR),
        };
        let path = LocalPath::new(
            c,
            self.vx_now,
            &self.path[self.closest..],
            self.spacing,
            grid,
        );
        let tightness: [f32; 256] = std::array::from_fn(|cost| match cost as u8 {
            UNKNOWN_COST => 0.0,
            cost => self.tightness(cost) as f32,
        });
        let last_sample = (c.time_steps / PATH_STRIDE).max(1) * PATH_STRIDE - 1;

        let (sin, cos) = pose.yaw.sin_cos();
        self.cos.fill(cos as f32);
        self.sin.fill(sin as f32);
        self.x
            .fill(((pose.x - grid.origin.x) / grid.resolution) as f32);
        self.y
            .fill(((pose.y - grid.origin.y) / grid.resolution) as f32);
        self.cost.fill(0.0);
        self.reach.fill(0);

        let (table, rng) = (&self.noise, &mut self.rng);
        // Zero `keep` starts at full spread.
        let mut blend = |drift: &mut [f32], keep: f32, fresh: f32| {
            let start = rng.random_range(0..NOISE_STARTS);
            let noise = &table[start..start + batch];
            // The second half of the batch mirrors the first, so the noise
            // averages to zero and does not shake the blended command. An
            // odd one out has noise of its own.
            let (first, second) = drift.split_at_mut(batch / 2);
            for (d, n) in first.iter_mut().zip(noise) {
                *d = keep * *d + fresh * n;
            }
            if let (1, Some(d), Some(n)) = (batch % 2, second.last_mut(), noise.last()) {
                *d = keep * *d + fresh * n;
            }
            for (b, a) in second.iter_mut().zip(first) {
                *b = -*a;
            }
        };
        blend(&mut self.drift_v, 0.0, 1.0);
        blend(&mut self.drift_w, 0.0, 1.0);
        for t in 0..c.time_steps {
            blend(&mut self.drift_v, keep, fresh);
            blend(&mut self.drift_w, keep, fresh);
            let (before_v, now_v) = self.v.split_at_mut(t * batch);
            let (before_w, now_w) = self.w.split_at_mut(t * batch);
            let (v, w) = (&mut now_v[..batch], &mut now_w[..batch]);
            if t == 0 {
                v.fill(v0);
                w.fill(w0);
            } else {
                v.copy_from_slice(&before_v[(t - 1) * batch..]);
                w.copy_from_slice(&before_w[(t - 1) * batch..]);
            }
            let (drift_v, drift_w) = (&self.drift_v[..batch], &self.drift_w[..batch]);
            let (cos, sin) = (&mut self.cos[..batch], &mut self.sin[..batch]);
            let (x, y) = (&mut self.x[..batch], &mut self.y[..batch]);
            let (plan_v, plan_w) = (self.v_plan[t], self.w_plan[t]);
            for k in 0..batch {
                let vk = (plan_v + std_v * drift_v[k])
                    .max(v[k] - step_v)
                    .min(v[k] + step_v)
                    .max(v_lo)
                    .min(v_hi);
                let wk = (plan_w + std_w * drift_w[k])
                    .max(w[k] - step_w)
                    .min(w[k] + step_w)
                    .max(-w_hi)
                    .min(w_hi);
                // Rotate the heading by wk * dt and drive along the mean of
                // the old and new headings.
                let a = wk * dt;
                let a2 = a * a;
                let ca = 1.0 - a2 * (0.5 - a2 * (1.0 / 24.0));
                let sa = a * (1.0 - a2 * (1.0 / 6.0 - a2 * (1.0 / 120.0)));
                let new_cos = cos[k] * ca - sin[k] * sa;
                let new_sin = sin[k] * ca + cos[k] * sa;
                let reach = 0.5 * vk * to_cells;
                x[k] += reach * (cos[k] + new_cos);
                y[k] += reach * (sin[k] + new_sin);
                cos[k] = new_cos;
                sin[k] = new_sin;
                v[k] = vk;
                w[k] = wk;
            }
            // At 0.5 m/s and 0.05 s the steps are 2.5 cm apart, half a usual cell.
            grid.add_costs(x, y, &cell_cost, &mut self.cell, &mut self.cost);
            grid.add_heading_costs(&self.cell, (&*cos, &*sin), heading_cost, &mut self.cost);
            let ahead = c.model_dt * (t + 1 + self.pending.len()) as f64;
            for o in moving {
                if self.outline.is_empty() {
                    add_moving_cost(c, o, ahead, grid, (&*x, &*y), &mut self.cost);
                } else {
                    let poses = (&*x, &*y, &*cos, &*sin);
                    add_moving_cost_to(&self.outline, c, o, ahead, grid, poses, &mut self.cost);
                }
            }
            if (t + 1) % PATH_STRIDE == 0 {
                path.add_distances(x, y, &mut self.reach, &mut self.cost);
                if c.tight_weight > 0.0 {
                    path.add_tightness(grid, &tightness, &self.cell, &self.reach, &mut self.cost);
                }
            }
            if t == last_sample {
                path.add_progress(x, y, &self.reach, &mut self.cost);
            }
        }
        path.add_headings(&self.cos, &self.sin, &self.reach, &mut self.cost);
    }

    /// How far a cost is above `tight_cost`, 1 for the highest free one.
    fn tightness(&self, cost: u8) -> f64 {
        let above = f64::from(cost.min(BLOCKED_COST - 1)) - f64::from(self.config.tight_cost);
        let span = f64::from(BLOCKED_COST - 1) - f64::from(self.config.tight_cost);
        (above / span.max(1.0)).clamp(0.0, 1.0)
    }

    /// Top speed at `pose` that leaves room to brake for tight places on the
    /// way.
    fn tight_limit(&self, pose: Pose2D, speed: f64, grid: &CostGrid<'_>) -> f64 {
        let c = &self.config;
        if c.tight_speed >= c.vx_max {
            return c.vx_max;
        }
        let allowed = |x: f64, y: f64, away: f64| {
            let (x, y) = (
                ((x - grid.origin.x) / grid.resolution) as f32,
                ((y - grid.origin.y) / grid.resolution) as f32,
            );
            let cost = grid.cost(x, y);
            if cost == UNKNOWN_COST {
                return c.vx_max;
            }
            let there = c.vx_max - self.tightness(cost) * (c.vx_max - c.tight_speed);
            (there * there + 2.0 * TIGHT_DECEL * away).sqrt()
        };
        let reach = c.vx_max * c.vx_max / (2.0 * TIGHT_DECEL);
        let ahead = self.path[self.closest..].iter().enumerate();
        let limit = ahead
            .map(|(k, p)| (k as f64 * self.spacing, p))
            .take_while(|(away, _)| *away <= reach)
            .map(|(away, p)| allowed(p.x, p.y, away))
            .fold(allowed(pose.x, pose.y, 0.0), f64::min);
        // Brake no harder than that when it comes as a surprise.
        limit.max(speed - TIGHT_DECEL * c.model_dt).min(c.vx_max)
    }

    /// Cost of the cell the path ends in, once the robot is near it. It has to
    /// go there, so being in such a cell is not held against a rollout; where
    /// the end is close to something, stopping short of it would look best.
    fn cost_of_end(&self, grid: &CostGrid<'_>) -> u8 {
        let left = (self.path.len() - 1 - self.closest) as f64 * self.spacing;
        let end = &self.path[self.path.len() - 1];
        let cost = grid.cost(
            ((end.x - grid.origin.x) / grid.resolution) as f32,
            ((end.y - grid.origin.y) / grid.resolution) as f32,
        );
        match left <= NEAR_END && cost < BLOCKED_COST {
            true => cost,
            false => 0,
        }
    }

    /// What crossing a cell of each cost above `needed` adds to a rollout.
    fn cell_costs(&self, escaping: bool, needed: u8) -> [f32; 256] {
        let c = &self.config;
        let gain = c.obstacle_weight as f32 / c.time_steps as f32;
        let mut costs = [0.0; 256];
        for (value, cost) in costs.iter_mut().enumerate() {
            *cost = match value as u8 {
                UNKNOWN_COST if c.allow_unknown => gain,
                BLOCKED_COST if escaping => gain * ESCAPE_FACTOR,
                BLOCKED_COST..=u8::MAX => f32::INFINITY,
                free => gain * f32::from(free.saturating_sub(needed)) / f32::from(BLOCKED_COST - 1),
            };
        }
        costs
    }

    /// Where the present plan takes the robot, step by step, in grid cells, and
    /// its heading.
    fn planned(&self, pose: Pose2D, v0: f32, w0: f32, grid: &CostGrid<'_>) -> Vec<(f32, f32, f32)> {
        let c = &self.config;
        let dt = c.model_dt as f32;
        let (step_v, step_w) = (c.ax_max as f32 * dt, self.az_now as f32 * dt);
        let mut x = ((pose.x - grid.origin.x) / grid.resolution) as f32;
        let mut y = ((pose.y - grid.origin.y) / grid.resolution) as f32;
        let mut yaw = pose.yaw as f32;
        let (mut v, mut w) = (v0, w0);
        let plan = self.v_plan.iter().zip(&self.w_plan);
        plan.map(|(&pv, &pw)| {
            v = pv.clamp(v - step_v, v + step_v);
            w = pw.clamp(w - step_w, w + step_w);
            let (sin, cos) = (yaw + 0.5 * w * dt).sin_cos();
            x += v * dt / grid.resolution as f32 * cos;
            y += v * dt / grid.resolution as f32 * sin;
            yaw += w * dt;
            (x, y, yaw)
        })
        .collect()
    }

    /// Whether the blended plan runs into an obstacle.
    fn plan_collides(&self, pose: Pose2D, v0: f32, w0: f32, grid: &CostGrid<'_>) -> bool {
        self.planned(pose, v0, w0, grid).iter().any(|&(x, y, yaw)| {
            let cost = grid.cost(x, y);
            cost >= BLOCKED_COST && !(cost == UNKNOWN_COST && self.config.allow_unknown)
                || grid.touches(x, y, yaw.cos(), yaw.sin())
        })
    }

    /// How much the moving obstacles matter to the present plan, 0 to 1.
    fn alert(
        &self,
        pose: Pose2D,
        v0: f32,
        w0: f32,
        grid: &CostGrid<'_>,
        moving: &[MovingObstacle],
    ) -> f64 {
        if moving.is_empty() {
            return 0.0;
        }
        let c = &self.config;
        let planned = self.planned(pose, v0, w0, grid);
        let spare = moving.iter().flat_map(|o| {
            let keep = o.radius + self.reach() + c.moving_margin;
            planned.iter().enumerate().map(move |(t, &(x, y, _))| {
                let ahead = c.model_dt * (t + 1 + self.pending.len()) as f64;
                let there = o.at(ahead);
                let dx = f64::from(x) * grid.resolution + grid.origin.x - there.x;
                let dy = f64::from(y) * grid.resolution + grid.origin.y - there.y;
                dx.hypot(dy) - keep
            })
        });
        let spare = spare.fold(f64::INFINITY, f64::min);
        (1.0 - spare / c.moving_alert.max(1e-6)).clamp(0.0, 1.0)
    }

    /// Farthest that the robot reaches from its centre.
    fn reach(&self) -> f64 {
        let corners = self.outline.iter().map(|p| p.x.hypot(p.y));
        corners.fold(self.config.robot_radius, f64::max)
    }

    /// Moving obstacles the robot could come near within the horizon.
    fn moving_in_reach(&self, pose: Pose2D) -> Vec<MovingObstacle> {
        let c = &self.config;
        let horizon = c.model_dt * c.time_steps as f64;
        let in_reach = |o: &&MovingObstacle| {
            let speed = o.velocity.0.hypot(o.velocity.1);
            let keep = o.radius + self.reach() + c.moving_margin;
            let gap = (o.position.x - pose.x).hypot(o.position.y - pose.y);
            gap <= keep + (2.0 * c.vx_max + speed) * horizon
        };
        self.moving.iter().filter(in_reach).copied().collect()
    }

    /// Add the cost of driving backwards and of changing the yaw rate.
    fn score_controls(&mut self, smoothness: f64) {
        let c = &self.config;
        let (steps, batch) = (c.time_steps, c.batch_size);
        let reverse = c.reverse_weight as f32 / steps as f32;
        let dt = c.model_dt as f32;
        let lag = ((SMOOTHNESS_SPAN / c.model_dt).round() as usize).clamp(1, steps - 1);
        let turn = smoothness as f32 / ((steps - lag) as f32 * (lag as f32 * dt).powi(2));
        for t in 0..steps {
            let row = t * batch..(t + 1) * batch;
            for (cost, &v) in self.cost.iter_mut().zip(&self.v[row.clone()]) {
                *cost += reverse * (-v).max(0.0);
            }
            if t >= lag {
                let (before, now) = self.w[..row.end].split_at(row.start);
                let before = &before[(t - lag) * batch..];
                for ((cost, &a), &b) in self.cost.iter_mut().zip(before).zip(now) {
                    *cost += turn * (b - a) * (b - a);
                }
            }
        }
    }
}

/// Add the cost of being near a moving obstacle `ahead` seconds from now.
/// Contact is expensive but not ruled out: when it cannot be avoided, less is
/// still better.
fn add_moving_cost(
    c: &DiffDriveMppiConfig,
    o: &MovingObstacle,
    ahead: f64,
    grid: &CostGrid<'_>,
    (x, y): (&[f32], &[f32]),
    costs: &mut [f32],
) {
    let gain = c.moving_weight as f32 / c.time_steps as f32;
    let to_margin = (grid.resolution / c.moving_margin.max(1e-3)) as f32;
    let keep = ((o.radius + c.robot_radius + c.moving_margin) / grid.resolution) as f32;
    let there = o.at(ahead);
    let ox = ((there.x - grid.origin.x) / grid.resolution) as f32;
    let oy = ((there.y - grid.origin.y) / grid.resolution) as f32;
    for ((cost, &x), &y) in costs.iter_mut().zip(x).zip(y) {
        let d = ((x - ox) * (x - ox) + (y - oy) * (y - oy)).sqrt();
        let depth = ((keep - d) * to_margin).max(0.0);
        *cost += gain * depth * depth;
    }
}

/// The same for a robot with this outline, whose poses are positions, cosines
/// and sines.
fn add_moving_cost_to(
    outline: &[Point2D],
    c: &DiffDriveMppiConfig,
    o: &MovingObstacle,
    ahead: f64,
    grid: &CostGrid<'_>,
    (x, y, cos, sin): (&[f32], &[f32], &[f32], &[f32]),
    costs: &mut [f32],
) {
    let gain = c.moving_weight as f32 / c.time_steps as f32;
    let margin = c.moving_margin.max(1e-3);
    let reach = outline.iter().map(|p| p.x.hypot(p.y)).fold(0.0, f64::max);
    let there = o.at(ahead);
    let ox = (there.x - grid.origin.x) / grid.resolution;
    let oy = (there.y - grid.origin.y) / grid.resolution;
    let poses = x.iter().zip(y).zip(cos.iter().zip(sin));
    for (cost, ((&x, &y), (&cos, &sin))) in costs.iter_mut().zip(poses) {
        let dx = (ox - f64::from(x)) * grid.resolution;
        let dy = (oy - f64::from(y)) * grid.resolution;
        if *cost == f32::INFINITY || dx.hypot(dy) > reach + o.radius + margin {
            continue;
        }
        let (cos, sin) = (f64::from(cos), f64::from(sin));
        let p = Point2D::new(cos * dx + sin * dy, cos * dy - sin * dx);
        let gap = distance_to_outline(outline, p) - o.radius;
        let depth = ((margin - gap) / margin).max(0.0) as f32;
        *cost += gain * depth * depth;
    }
}

/// A point of the path and the direction there, in grid cells.
struct LocalPoint {
    x: f32,
    y: f32,
    tx: f32,
    ty: f32,
    /// Cost of the cell it is in.
    cost: u8,
    /// 0 near blocked stretches of the path, else 1.
    attracts: f32,
}

impl LocalPoint {
    fn distance2(&self, x: f32, y: f32) -> f32 {
        (self.x - x) * (self.x - x) + (self.y - y) * (self.y - y)
    }

    /// Offset from this point along the path.
    fn along(&self, x: f32, y: f32) -> f32 {
        (x - self.x) * self.tx + (y - self.y) * self.ty
    }
}

/// The stretch of path one horizon can reach, and what being off it costs.
struct LocalPath {
    points: Vec<LocalPoint>,
    /// Look this many points past a local minimum of the distance.
    look: usize,
    half_gap: f32,
    align: f32,
    tight: f32,
    /// Points covered at top speed, and the cost of each one missing.
    covered: f32,
    progress: f32,
    heading: f32,
}

impl LocalPath {
    fn new(
        c: &DiffDriveMppiConfig,
        vx_max: f64,
        path: &[PathPoint],
        spacing: f64,
        grid: &CostGrid<'_>,
    ) -> Self {
        let horizon = vx_max * c.model_dt * c.time_steps as f64;
        let ahead = (horizon / spacing).ceil() as usize;
        let mut points: Vec<LocalPoint> = path[..(ahead + 1).min(path.len())]
            .iter()
            .map(|p| {
                let x = ((p.x - grid.origin.x) / grid.resolution) as f32;
                let y = ((p.y - grid.origin.y) / grid.resolution) as f32;
                LocalPoint {
                    x,
                    y,
                    tx: p.tx as f32,
                    ty: p.ty as f32,
                    cost: grid.cost(x, y),
                    attracts: 1.0,
                }
            })
            .collect();
        // Blocked stretches, widened by the margin, stop attracting.
        let margin = (c.detour_margin / spacing).round() as usize;
        for k in 0..points.len() {
            let cost = points[k].cost;
            if cost >= BLOCKED_COST && !(cost == UNKNOWN_COST && c.allow_unknown) {
                let end = (k + margin + 1).min(points.len());
                for p in &mut points[k.saturating_sub(margin)..end] {
                    p.attracts = 0.0;
                }
            }
        }
        let samples = (c.time_steps / PATH_STRIDE).max(1);
        Self {
            look: (0.3 / spacing).ceil() as usize,
            half_gap: (0.5 * spacing / grid.resolution) as f32,
            align: (c.path_weight * grid.resolution * grid.resolution) as f32 / samples as f32,
            tight: c.tight_weight as f32 / samples as f32,
            covered: (horizon / spacing).min((points.len() - 1) as f64) as f32,
            progress: (c.progress_weight * spacing / horizon) as f32,
            heading: c.heading_weight as f32,
            points,
        }
    }

    /// Distance from the path: each rollout keeps the closest point it has
    /// reached and only searches on from there.
    fn add_distances(&self, x: &[f32], y: &[f32], reach: &mut [u32], costs: &mut [f32]) {
        for (((cost, reach), &x), &y) in costs.iter_mut().zip(reach).zip(x).zip(y) {
            if *cost == f32::INFINITY {
                continue;
            }
            let mut best = *reach as usize;
            let mut best_d2 = self.points[best].distance2(x, y);
            let mut k = best + 1;
            while k <= best + self.look {
                let Some(p) = self.points.get(k) else { break };
                let d2 = p.distance2(x, y);
                if d2 < best_d2 {
                    (best, best_d2) = (k, d2);
                }
                k += 1;
            }
            *reach = best as u32;
            // Measure from the path between points, not from the point,
            // or the 5 cm spacing shows up as noise in the cost.
            let point = &self.points[best];
            let along = point.along(x, y);
            let beyond = (along.abs() - self.half_gap).max(0.0);
            let d2 = (best_d2 - along * along).max(0.0) + beyond * beyond;
            *cost += self.align * point.attracts * d2;
        }
    }

    /// Being in a tighter place than the path is there.
    fn add_tightness(
        &self,
        grid: &CostGrid<'_>,
        tightness: &[f32; 256],
        cells: &[i32],
        reach: &[u32],
        costs: &mut [f32],
    ) {
        for ((cost, &cell), &reach) in costs.iter_mut().zip(cells).zip(reach) {
            let here = grid.data.get(cell as usize).copied();
            let more = tightness[usize::from(here.unwrap_or(BLOCKED_COST))]
                - tightness[usize::from(self.points[reach as usize].cost)];
            *cost += self.tight * more.max(0.0) * more.max(0.0);
        }
    }

    /// Path not covered at the last look at the distance.
    fn add_progress(&self, x: &[f32], y: &[f32], reach: &[u32], costs: &mut [f32]) {
        for (((cost, &reach), &x), &y) in costs.iter_mut().zip(reach).zip(x).zip(y) {
            let along = self.points[reach as usize].along(x, y);
            let part = along.max(-self.half_gap).min(self.half_gap) / (2.0 * self.half_gap);
            *cost += self.progress * (self.covered - reach as f32 - part).max(0.0);
        }
    }

    /// Final heading.
    fn add_headings(&self, cos: &[f32], sin: &[f32], reach: &[u32], costs: &mut [f32]) {
        for (((cost, &reach), &cos), &sin) in costs.iter_mut().zip(reach).zip(cos).zip(sin) {
            let point = &self.points[reach as usize];
            *cost += self.heading * point.attracts * (1.0 - cos * point.tx - sin * point.ty);
        }
    }
}

/// Dot product with eight running sums, which vectorizes.
fn weighted_sum(weights: &[f32], values: &[f32]) -> f32 {
    let mut lanes = [0.0f32; 8];
    let (a, b) = (weights.chunks_exact(8), values.chunks_exact(8));
    let tail: f32 = a
        .remainder()
        .iter()
        .zip(b.remainder())
        .map(|(x, y)| x * y)
        .sum();
    for (x, y) in a.zip(b) {
        for (lane, (x, y)) in lanes.iter_mut().zip(x.iter().zip(y)) {
            *lane += x * y;
        }
    }
    lanes.iter().sum::<f32>() + tail
}

/// Nine-point quadratic Savitzky-Golay filter; the last commands sent stand
/// in for the points before the plan and its last value for those after.
fn smooth(plan: &mut [f32], history: &[f32; HISTORY]) {
    const WEIGHTS: [f32; 9] = [-21.0, 14.0, 39.0, 54.0, 59.0, 54.0, 39.0, 14.0, -21.0];
    let last = plan[plan.len() - 1];
    let padded: Vec<f32> = history
        .iter()
        .copied()
        .chain(plan.iter().copied())
        .chain([last; HISTORY])
        .collect();
    for (u, window) in plan.iter_mut().zip(padded.windows(9)) {
        *u = window.iter().zip(&WEIGHTS).map(|(x, w)| x * w).sum::<f32>() / 231.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regulated_pure_pursuit::unicycle_step;

    const N: usize = 120;
    const RES: f64 = 0.05;

    /// Grid with a square obstacle and a linear cost ramp around it.
    fn grid_with_box(centre: Option<(f64, f64)>) -> Vec<u8> {
        let mut data = vec![0u8; N * N];
        if let Some((cx, cy)) = centre {
            for (i, cost) in data.iter_mut().enumerate() {
                let x = ((i % N) as f64 + 0.5) * RES - cx;
                let y = ((i / N) as f64 + 0.5) * RES - cy;
                let gap = (x.abs() - 0.1).max(0.0).hypot((y.abs() - 0.1).max(0.0));
                *cost = if gap <= 0.22 {
                    253
                } else {
                    (252.0 * (-3.0 * (gap - 0.22)).exp() * f64::from(gap < 0.7)) as u8
                };
            }
        }
        data
    }

    fn drive(data: &[u8], path: &[Point2D], start: Pose2D) -> (Vec<Pose2D>, bool) {
        let grid = CostGrid::new(data, N, N, RES, Point2D::new(0.0, 0.0)).unwrap();
        let mut mppi = DiffDriveMppi::new(DiffDriveMppiConfig {
            batch_size: 500,
            ..DiffDriveMppiConfig::default()
        })
        .unwrap();
        mppi.set_path(path).unwrap();
        let goal = path[path.len() - 1];
        let (mut pose, mut v, mut w) = (start, 0.0, 0.0);
        let mut poses = vec![pose];
        for _ in 0..500 {
            if (pose.x - goal.x).hypot(pose.y - goal.y) < 0.25 {
                return (poses, true);
            }
            let command = mppi.compute_velocity_commands(pose, v, w, &grid).unwrap();
            assert!((command.linear - v).abs() <= 0.35, "{command:?}");
            v += (command.linear - v).clamp(-0.125, 0.125);
            w += (command.angular - w).clamp(-0.16, 0.16);
            pose = unicycle_step(pose, v, w, 0.05);
            poses.push(pose);
        }
        (poses, false)
    }

    #[test]
    fn goes_to_an_end_beside_something() {
        // The end is as near to the wall as the robot may stand. From here a
        // rollout gains less by getting there than being so near it costs.
        let data: Vec<u8> = (0..N * N)
            .map(|i| match (2.8 - ((i % N) as f64 + 0.5) * RES).max(0.0) {
                room if room <= 0.0 => 253,
                room => (252.0 * (-6.0 * room).exp()) as u8,
            })
            .collect();
        let grid = CostGrid::new(&data, N, N, RES, Point2D::new(0.0, 0.0)).unwrap();
        for (y, yaw) in [(3.0, 0.0), (3.08, 0.8), (2.95, -0.8)] {
            let mut mppi = DiffDriveMppi::new(DiffDriveMppiConfig::default()).unwrap();
            let goal = Point2D::new(2.75, 3.0);
            let (mut pose, mut v, mut w) = (Pose2D::new(2.56, y, yaw), 0.0, 0.0);
            mppi.set_path(&[Point2D::new(pose.x, pose.y), goal])
                .unwrap();
            let away = |p: Pose2D| (p.x - goal.x).hypot(p.y - goal.y);
            let mut steps = 0;
            while away(pose) > 0.08 {
                let command = mppi.compute_velocity_commands(pose, v, w, &grid).unwrap();
                (v, w) = (command.linear, command.angular);
                pose = unicycle_step(pose, v, w, 0.05);
                steps += 1;
                assert!(steps < 100, "stays {:.2} m away", away(pose));
            }
        }
    }

    #[test]
    fn keeps_to_a_speed_limit() {
        let data = grid_with_box(None);
        let grid = CostGrid::new(&data, N, N, RES, Point2D::new(0.0, 0.0)).unwrap();
        let mut mppi = DiffDriveMppi::new(DiffDriveMppiConfig::default()).unwrap();
        for bad in [0.0, -0.2, f64::NAN] {
            assert!(mppi.set_speed_limit(bad).is_err());
        }
        let path = (0..90).map(|k| Point2D::new(0.5 + 0.05 * k as f64, 3.0));
        mppi.set_path(&path.collect::<Vec<_>>()).unwrap();
        let (mut pose, mut v, mut w) = (Pose2D::new(0.5, 3.0, 0.0), 0.0, 0.0);
        let mut fastest = [0.0f64; 3];
        for k in 0..180 {
            match k {
                60 => mppi.set_speed_limit(0.2).unwrap(),
                120 => mppi.set_speed_limit(f64::INFINITY).unwrap(),
                _ => {}
            }
            let command = mppi.compute_velocity_commands(pose, v, w, &grid).unwrap();
            (v, w) = (command.linear, command.angular);
            pose = unicycle_step(pose, v, w, 0.05);
            // Give it time to brake.
            if k % 60 >= 20 {
                fastest[k / 60] = fastest[k / 60].max(v.abs());
            }
        }
        assert!(fastest[0] > 0.4 && fastest[2] > 0.4, "{fastest:?}");
        assert!(fastest[1] <= 0.2 + 1e-9 && fastest[1] > 0.15, "{fastest:?}");
    }

    #[test]
    fn a_whole_batch_reads_the_same_cells() {
        // Every cell its own cost, looked up at its middle and edges, and
        // just outside the grid.
        let (width, height) = (15, 16);
        let data: Vec<u8> = (0..240).collect();
        let grid = CostGrid::new(&data, width, height, RES, Point2D::new(0.0, 0.0)).unwrap();
        let cell_cost = std::array::from_fn(|i| i as f32);
        let places = |cells: usize| -> Vec<f32> {
            let inside = (0..cells).flat_map(|i| [0.01, 0.3, 0.5, 0.99].map(|d| i as f32 + d));
            inside
                .chain([-3.0, -0.01, cells as f32 + 0.01, 1e9, f32::NAN])
                .collect()
        };
        for y in places(height) {
            let x = places(width);
            let y = vec![y; x.len()];
            let (mut cells, mut costs) = (vec![0; x.len()], vec![0.0; x.len()]);
            grid.add_costs(&x, &y, &cell_cost, &mut cells, &mut costs);
            for ((&x, &y), &cost) in x.iter().zip(&y).zip(&costs) {
                assert_eq!(cost, f32::from(grid.cost(x, y)), "at {x}, {y}");
            }
        }
    }

    #[test]
    fn follows_a_corner_closely() {
        let path = [
            Point2D::new(1.0, 1.0),
            Point2D::new(3.0, 1.0),
            Point2D::new(3.0, 4.0),
        ];
        let (poses, reached) = drive(&grid_with_box(None), &path, Pose2D::new(1.0, 1.0, 0.0));
        assert!(reached);
        for p in &poses {
            let first = (p.y - 1.0).abs().max((p.x - 3.0).max(0.0));
            let second = (p.x - 3.0).abs().max((1.0 - p.y).max(0.0));
            assert!(first.min(second) < 0.25, "off the path at {p:?}");
        }
        // Close to top speed: 5 m, minus the goal tolerance.
        assert!(poses.len() < 260, "{} steps", poses.len());
    }

    #[test]
    fn drives_around_a_box_on_the_path() {
        let data = grid_with_box(Some((3.0, 2.95)));
        let path = [Point2D::new(1.0, 3.0), Point2D::new(5.0, 3.0)];
        let (poses, reached) = drive(&data, &path, Pose2D::new(1.0, 3.0, 0.0));
        assert!(reached);
        for p in &poses {
            let cell = (p.y / RES) as usize * N + (p.x / RES) as usize;
            assert!(data[cell] < 253, "hit the box at {p:?}");
        }
    }

    #[test]
    fn turns_round_when_the_path_is_behind() {
        let path = [Point2D::new(3.0, 3.0), Point2D::new(1.0, 3.0)];
        let (poses, reached) = drive(&grid_with_box(None), &path, Pose2D::new(3.0, 3.0, 0.0));
        assert!(reached);
        let last = poses.last().unwrap().yaw;
        assert!(
            last.cos() < 0.0,
            "should arrive driving forwards, yaw {last}"
        );
    }

    #[test]
    fn reports_when_trapped_or_without_a_path() {
        let blocked = vec![254u8; N * N];
        let grid = CostGrid::new(&blocked, N, N, RES, Point2D::new(0.0, 0.0)).unwrap();
        let mut mppi = DiffDriveMppi::new(DiffDriveMppiConfig::default()).unwrap();
        let pose = Pose2D::new(3.0, 3.0, 0.0);
        assert!(mppi
            .compute_velocity_commands(pose, 0.0, 0.0, &grid)
            .is_err());
        mppi.set_path(&[Point2D::new(3.0, 3.0), Point2D::new(4.0, 3.0)])
            .unwrap();
        assert!(mppi
            .compute_velocity_commands(pose, 0.0, 0.0, &grid)
            .is_err());
        assert!(mppi.set_path(&[Point2D::new(1.0, 1.0)]).is_err());
        assert!(mppi.set_path(&[]).is_err());
    }

    #[test]
    fn slows_down_for_a_tight_place() {
        // A wall at x = 3 with an opening that only just fits: 248 of 252.
        let data: Vec<u8> = (0..N * N)
            .map(|i| match ((i % N) as f64 * RES - 3.0).abs() < 0.3 {
                true if ((i / N) as f64 * RES - 3.0).abs() < 0.1 => 248,
                true => 254,
                false => 0,
            })
            .collect();
        let grid = CostGrid::new(&data, N, N, RES, Point2D::new(0.0, 0.0)).unwrap();
        // Top speeds well before and in the opening, and the hardest braking.
        let speeds = |tight_speed: f64| {
            let mut mppi = DiffDriveMppi::new(DiffDriveMppiConfig {
                batch_size: 500,
                obstacle_weight: 20.0,
                tight_weight: 60.0,
                tight_speed,
                ..Default::default()
            })
            .unwrap();
            mppi.set_path(&[Point2D::new(1.0, 3.025), Point2D::new(5.0, 3.025)])
                .unwrap();
            let (mut pose, mut v, mut w) = (Pose2D::new(1.0, 3.025, 0.0), 0.0, 0.0);
            let (mut before, mut inside, mut braking) = (0.0f64, 0.0f64, 0.0f64);
            for _ in 0..400 {
                let c = mppi.compute_velocity_commands(pose, v, w, &grid).unwrap();
                braking = braking.max(v - c.linear);
                (v, w) = (c.linear, c.angular);
                pose = unicycle_step(pose, v, w, 0.05);
                if (pose.x - 3.0).abs() < 0.25 {
                    inside = inside.max(v);
                } else if pose.x < 2.0 {
                    before = before.max(v);
                } else if pose.x > 4.5 {
                    return (before, inside, braking);
                }
            }
            panic!("did not get through: {pose:?}");
        };
        let (off, on) = (speeds(0.5), speeds(0.2));
        assert!((on.0 - off.0).abs() < 0.02, "{on:?} {off:?}");
        assert!(off.1 > 0.4 && on.1 < 0.32, "{on:?} {off:?}");
        assert!(on.2 < 0.05, "{on:?} {off:?}");
    }

    #[test]
    fn smoothing_keeps_quadratics() {
        let f = |k: f32| 0.2 + 0.01 * k - 0.002 * k * k;
        let mut plan: Vec<f32> = (0..20).map(|k| f(k as f32)).collect();
        smooth(&mut plan, &[f(-4.0), f(-3.0), f(-2.0), f(-1.0)]);
        for (k, u) in plan.iter().enumerate().take(16) {
            assert!((u - f(k as f32)).abs() < 1e-5);
        }
    }

    #[test]
    fn stays_calm_about_an_obstacle_that_keeps_away() {
        let data = grid_with_box(None);
        let grid = CostGrid::new(&data, N, N, RES, Point2D::new(-3.0, -3.0)).unwrap();
        let path = [Point2D::new(-2.0, 0.0), Point2D::new(2.0, 0.0)];
        let mut mppi = DiffDriveMppi::new(DiffDriveMppiConfig {
            calm_az_max: 0.8,
            ..Default::default()
        })
        .unwrap();
        mppi.set_path(&path).unwrap();
        let mut limit = |y: f64, vy: f64| {
            mppi.reset();
            mppi.set_moving_obstacles(&[MovingObstacle {
                position: Point2D::new(-1.0, y),
                velocity: (0.0, vy),
                radius: 0.15,
                turns: None,
            }]);
            mppi.compute_velocity_commands(Pose2D::new(-2.0, 0.0, 0.0), 0.0, 0.0, &grid)
                .unwrap();
            mppi.az_now
        };
        assert_eq!(limit(2.0, 0.3), 0.8, "going away");
        assert!(limit(2.0, -0.7) > 0.8, "coming this way");
        let near = limit(0.6, -0.2);
        assert!(near > 0.8 && near < 3.2, "in part: {near}");
    }

    #[test]
    fn gives_way_to_a_crossing_obstacle() {
        let data = vec![0u8; 100 * 60];
        let grid = CostGrid::new(&data, 100, 60, 0.05, Point2D::new(0.0, 0.0)).unwrap();
        let path: Vec<_> = (0..81)
            .map(|i| Point2D::new(0.5 + 0.05 * f64::from(i), 1.5))
            .collect();
        // Meets the undisturbed robot at x = 2.
        let closest = |avoid: bool| {
            let mut mppi = DiffDriveMppi::new(DiffDriveMppiConfig::default()).unwrap();
            mppi.set_path(&path).unwrap();
            let (mut pose, mut v, mut w) = (Pose2D::new(0.5, 1.5, 0.0), 0.0, 0.0);
            let mut gap = f64::INFINITY;
            for k in 0..100 {
                let obstacle = MovingObstacle {
                    position: Point2D::new(2.0, 0.2 + 0.4 * 0.05 * f64::from(k)),
                    velocity: (0.0, 0.4),
                    radius: 0.2,
                    turns: None,
                };
                gap = gap
                    .min((obstacle.position.x - pose.x).hypot(obstacle.position.y - pose.y) - 0.42);
                if avoid {
                    mppi.set_moving_obstacles(&[obstacle]);
                }
                let c = mppi.compute_velocity_commands(pose, v, w, &grid).unwrap();
                (v, w) = (c.linear, c.angular);
                let yaw = pose.yaw + w * 0.05;
                pose = Pose2D::new(
                    pose.x + v * 0.05 * yaw.cos(),
                    pose.y + v * 0.05 * yaw.sin(),
                    yaw,
                );
            }
            gap
        };
        assert!(closest(false) < 0.0);
        assert!(closest(true) > 0.05);
    }

    #[test]
    fn drives_out_of_the_inscribed_margin() {
        // The robot starts one cell inside a wall's inscribed margin.
        let mut data = vec![0u8; 100 * 60];
        data[..100 * 10].fill(253);
        let grid = CostGrid::new(&data, 100, 60, 0.05, Point2D::new(0.0, 0.0)).unwrap();
        let path: Vec<_> = (0..61)
            .map(|i| Point2D::new(0.5 + 0.05 * f64::from(i), 0.7))
            .collect();
        let mut mppi = DiffDriveMppi::new(DiffDriveMppiConfig::default()).unwrap();
        mppi.set_path(&path).unwrap();
        let (mut pose, mut v, mut w) = (Pose2D::new(0.5, 0.47, 0.0), 0.0, 0.0);
        for _ in 0..80 {
            let c = mppi.compute_velocity_commands(pose, v, w, &grid).unwrap();
            (v, w) = (c.linear, c.angular);
            let yaw = pose.yaw + w * 0.05;
            pose = Pose2D::new(
                pose.x + v * 0.05 * yaw.cos(),
                pose.y + v * 0.05 * yaw.sin(),
                yaw,
            );
        }
        assert!(pose.y > 0.5 && pose.x > 1.0, "{pose:?}");
    }

    #[test]
    fn backs_along_a_path_like_it_drives_forwards() {
        let data = grid_with_box(None);
        let grid = CostGrid::new(&data, N, N, RES, Point2D::new(0.0, 0.0)).unwrap();
        let mut mppi = DiffDriveMppi::new(DiffDriveMppiConfig {
            batch_size: 500,
            ..DiffDriveMppiConfig::default()
        })
        .unwrap();
        let goal = Point2D::new(1.0, 3.6);
        mppi.set_path(&[Point2D::new(4.0, 3.0), goal]).unwrap();
        mppi.set_backward(true);
        let (mut pose, mut v, mut w) = (Pose2D::new(4.0, 3.0, 0.0), 0.0, 0.0);
        let mut steps = 0;
        while (pose.x - goal.x).hypot(pose.y - goal.y) > 0.2 {
            let command = mppi.compute_velocity_commands(pose, v, w, &grid).unwrap();
            assert!((-0.36..0.05).contains(&command.linear), "{command:?}");
            v += (command.linear - v).clamp(-0.125, 0.125);
            w += (command.angular - w).clamp(-0.16, 0.16);
            pose = unicycle_step(pose, v, w, 0.05);
            assert!(pose.yaw.abs() < 0.6);
            steps += 1;
            assert!(steps < 300, "{pose:?}");
        }
        assert_eq!(mppi.config().vx_max, 0.5);
        mppi.config.vx_min = 0.0;
        assert!(mppi.compute_velocity_commands(pose, v, w, &grid).is_err());
    }

    #[test]
    fn keeps_to_the_headings_that_are_free() {
        let data = vec![0u8; N * N];
        // Facing more than 45 degrees to the left is not possible anywhere.
        let left = (8..=24).fold(0u64, |bits, k| bits | 1 << k);
        let blocked = vec![left; N * N];
        let grid = CostGrid::new(&data, N, N, RES, Point2D::new(0.0, 0.0)).unwrap();
        assert!(grid.with_headings(&blocked[1..], &blocked).is_err());
        let grid = grid.with_headings(&blocked, &blocked).unwrap();
        let mut mppi = DiffDriveMppi::new(DiffDriveMppiConfig::default()).unwrap();
        mppi.set_path(&[Point2D::new(3.0, 3.0), Point2D::new(3.0, 5.0)])
            .unwrap();
        let (mut pose, mut v, mut w) = (Pose2D::new(3.0, 3.0, 0.0), 0.0, 0.0);
        for _ in 0..60 {
            let command = mppi.compute_velocity_commands(pose, v, w, &grid).unwrap();
            v += (command.linear - v).clamp(-0.125, 0.125);
            w += (command.angular - w).clamp(-0.16, 0.16);
            pose = unicycle_step(pose, v, w, 0.05);
            assert!(!(0.79..2.35).contains(&pose.yaw), "{pose:?}");
        }
        for k in 0..64 {
            let yaw = std::f32::consts::TAU / 64.0 * (k as f32 + 0.3);
            assert_eq!(heading_bit(yaw.cos(), yaw.sin()), k);
        }
    }

    #[test]
    fn a_long_robot_keeps_its_nose_out_of_the_way() {
        let outline = [(0.45, 0.25), (-0.45, 0.25), (-0.45, -0.25), (0.45, -0.25)];
        let outline = outline.map(|(x, y)| Point2D::new(x, y));
        let data = vec![0u8; N * N];
        let grid = CostGrid::new(&data, N, N, RES, Point2D::new(0.0, 0.0)).unwrap();
        let c = DiffDriveMppiConfig::default();
        let someone = MovingObstacle {
            position: Point2D::new(3.8, 3.0),
            velocity: (0.0, 0.0),
            radius: 0.2,
            turns: None,
        };
        let cost = |cos: f32, sin: f32| {
            let mut cost = [0.0];
            let at = ([60.0], [60.0], [cos], [sin]);
            let poses = (&at.0[..], &at.1[..], &at.2[..], &at.3[..]);
            add_moving_cost_to(&outline, &c, &someone, 0.0, &grid, poses, &mut cost);
            cost[0]
        };
        assert!(cost(1.0, 0.0) > 0.0);
        assert_eq!(cost(0.0, 1.0), 0.0);
    }
}
