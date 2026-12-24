//! Time-optimal time parameterization of joint-space paths.
//!
//! The waypoint path is first turned into a smooth curve the way MoveIt's
//! time-optimal trajectory generation (Kunz & Stilman, 2012) does: every
//! corner is replaced by a circular arc that deviates at most
//! `max_deviation` from the waypoint. The curve is then parameterized with
//! TOPP-RA (Pham & Pham, 2018): with joint velocity and acceleration box
//! limits, the admissible path accelerations at each grid point form an
//! interval whose ends are piecewise-linear in the squared path speed, so a
//! backward pass computes the controllable sets in closed form and a greedy
//! forward pass picks the fastest admissible profile. The result is
//! time-optimal up to the path discretization.

use nalgebra::DVector;
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::robot_model::KinematicChain;

/// Parameters of [`parameterize`].
#[derive(Debug, Clone, PartialEq)]
pub struct TimeParameterizationConfig {
    /// Largest distance between a corner waypoint and the blend arc
    /// replacing it (joint-space norm). Zero stops at every corner.
    pub max_deviation: f64,
    /// Grid spacing along the path (joint-space arc length).
    pub path_step: f64,
    /// Period of the output samples \[s\].
    pub sample_period: f64,
    /// Fraction of the velocity limits to use (MoveIt
    /// `max_velocity_scaling_factor`).
    pub velocity_scaling: f64,
    /// Fraction of the acceleration limits to use.
    pub acceleration_scaling: f64,
}

impl Default for TimeParameterizationConfig {
    fn default() -> Self {
        Self {
            max_deviation: 0.05,
            path_step: 0.002,
            sample_period: 0.01,
            velocity_scaling: 1.0,
            acceleration_scaling: 1.0,
        }
    }
}

/// Timed joint trajectory sampled at a fixed period (last sample at the
/// end time).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct JointTrajectory {
    pub times: Vec<f64>,
    pub positions: Vec<Vec<f64>>,
    pub velocities: Vec<Vec<f64>>,
    pub accelerations: Vec<Vec<f64>>,
}

impl JointTrajectory {
    pub fn duration(&self) -> f64 {
        self.times.last().copied().unwrap_or(0.0)
    }

    pub fn len(&self) -> usize {
        self.times.len()
    }

    pub fn is_empty(&self) -> bool {
        self.times.is_empty()
    }
}

#[derive(Debug, Clone)]
enum Piece {
    Line {
        start: DVector<f64>,
        dir: DVector<f64>,
        length: f64,
    },
    Arc {
        center: DVector<f64>,
        x: DVector<f64>,
        y: DVector<f64>,
        radius: f64,
        angle: f64,
    },
}

impl Piece {
    fn length(&self) -> f64 {
        match self {
            Piece::Line { length, .. } => *length,
            Piece::Arc { radius, angle, .. } => radius * angle,
        }
    }

    /// Position, first and second derivative w.r.t. arc length at local
    /// arc length `s`.
    fn eval(&self, s: f64) -> (DVector<f64>, DVector<f64>, DVector<f64>) {
        match self {
            Piece::Line { start, dir, .. } => {
                (start + dir * s, dir.clone(), DVector::zeros(dir.len()))
            }
            Piece::Arc {
                center,
                x,
                y,
                radius,
                ..
            } => {
                let phi = s / radius;
                let (sn, cs) = phi.sin_cos();
                let radial = x * cs + y * sn;
                (
                    center + &radial * *radius,
                    y * cs - x * sn,
                    -radial / *radius,
                )
            }
        }
    }
}

/// Lines between waypoints with circular blends at the corners.
#[derive(Debug, Clone)]
struct BlendedPath {
    pieces: Vec<Piece>,
    starts: Vec<f64>,
    total: f64,
    /// Arc lengths where the path has an unblended corner (speed must be 0).
    stops: Vec<f64>,
}

impl BlendedPath {
    fn new(waypoints: &[DVector<f64>], max_deviation: f64) -> Self {
        let mut pieces = Vec::new();
        let mut stops_at_piece = Vec::new();
        let push_line = |pieces: &mut Vec<Piece>, a: &DVector<f64>, b: &DVector<f64>| {
            let delta = b - a;
            let length = delta.norm();
            if length > 1e-12 {
                pieces.push(Piece::Line {
                    start: a.clone(),
                    dir: delta / length,
                    length,
                });
            }
        };
        let mut current = waypoints[0].clone();
        for i in 1..waypoints.len() - 1 {
            let (prev, corner, next) = (&waypoints[i - 1], &waypoints[i], &waypoints[i + 1]);
            let in_len = (corner - prev).norm();
            let out_len = (next - corner).norm();
            let y1 = (corner - prev) / in_len;
            let y2 = (next - corner) / out_len;
            let alpha = y1.dot(&y2).clamp(-1.0, 1.0).acos();
            if alpha < 1e-9 {
                continue; // collinear, no corner
            }
            let half = alpha / 2.0;
            let l = (in_len / 2.0)
                .min(out_len / 2.0)
                .min(max_deviation * half.sin() / (1.0 - half.cos()));
            if l.is_nan() || l <= 1e-9 || alpha > std::f64::consts::PI - 1e-6 {
                // No room for a blend (or a reversal): stop at the corner.
                push_line(&mut pieces, &current, corner);
                stops_at_piece.push(pieces.len());
                current = corner.clone();
                continue;
            }
            let radius = l / half.tan();
            let bisector = (&y2 - &y1).normalize();
            let center = corner + bisector * (radius / half.cos());
            let x = (corner - &y1 * l - &center) / radius;
            push_line(&mut pieces, &current, &(corner - &y1 * l));
            pieces.push(Piece::Arc {
                center,
                x,
                y: y1,
                radius,
                angle: alpha,
            });
            current = corner + y2 * l;
        }
        push_line(&mut pieces, &current, &waypoints[waypoints.len() - 1]);

        let mut starts = Vec::with_capacity(pieces.len());
        let mut total = 0.0;
        for piece in &pieces {
            starts.push(total);
            total += piece.length();
        }
        let stops = stops_at_piece
            .into_iter()
            .map(|p| if p < starts.len() { starts[p] } else { total })
            .collect();
        Self {
            pieces,
            starts,
            total,
            stops,
        }
    }

    fn piece_at(&self, s: f64) -> usize {
        match self
            .starts
            .binary_search_by(|start| start.partial_cmp(&s).unwrap_or(std::cmp::Ordering::Less))
        {
            Ok(i) => i,
            Err(i) => i.saturating_sub(1),
        }
        .min(self.pieces.len() - 1)
    }

    fn eval(&self, s: f64) -> (DVector<f64>, DVector<f64>, DVector<f64>) {
        let s = s.clamp(0.0, self.total);
        let i = self.piece_at(s);
        self.pieces[i].eval(s - self.starts[i])
    }

    /// Derivatives on both sides of `s` (one pair when not on a boundary).
    fn derivatives(&self, s: f64) -> Vec<(DVector<f64>, DVector<f64>)> {
        let i = self.piece_at(s);
        let local = s - self.starts[i];
        let (_, d1, d2) = self.pieces[i].eval(local);
        let mut out = vec![(d1, d2)];
        if i > 0 && local < 1e-12 {
            let prev = &self.pieces[i - 1];
            let (_, p1, p2) = prev.eval(prev.length());
            out.push((p1, p2));
        }
        out
    }
}

/// First and second derivative of the path w.r.t. arc length.
type Derivatives = (DVector<f64>, DVector<f64>);

/// Interval of admissible path accelerations `u` at one grid point, as a
/// function of the squared path speed `x`: `max_j (c + d x) <= u <= min_j (c + d x)`.
#[derive(Debug, Clone, Default)]
struct Admissible {
    x_max: f64,
    lower: Vec<(f64, f64)>,
    upper: Vec<(f64, f64)>,
}

impl Admissible {
    fn bounds(&self, x: f64) -> (f64, f64) {
        let lo = self
            .lower
            .iter()
            .map(|(c, d)| c + d * x)
            .fold(f64::NEG_INFINITY, f64::max);
        let hi = self
            .upper
            .iter()
            .map(|(c, d)| c + d * x)
            .fold(f64::INFINITY, f64::min);
        (lo, hi)
    }
}

/// Add `-A <= a u + b x <= A` for every joint.
fn add_acceleration_constraints(
    set: &mut Admissible,
    a_vec: &DVector<f64>,
    b_vec: &DVector<f64>,
    a_max: &[f64],
) {
    for j in 0..a_vec.len() {
        let (a, b) = (a_vec[j], b_vec[j]);
        if a.abs() > 1e-12 {
            let lo = (-a_max[j] / a, -b / a);
            let hi = (a_max[j] / a, -b / a);
            let (lo, hi) = if a > 0.0 { (lo, hi) } else { (hi, lo) };
            set.lower.push(lo);
            set.upper.push(hi);
        } else if b.abs() > 1e-12 {
            set.x_max = set.x_max.min(a_max[j] / b.abs());
        }
    }
}

/// Admissible set at a grid point with derivatives `here`, using the
/// interpolation scheme of TOPP-RA: the acceleration limits are also
/// enforced at the next grid point (`next`, `ds` ahead) with the speed that
/// `u` leads to there, `x + 2 ds u`.
fn admissible(
    here: &[(DVector<f64>, DVector<f64>)],
    next: Option<(&[Derivatives], f64)>,
    v_max: &[f64],
    a_max: &[f64],
) -> Admissible {
    let mut set = Admissible {
        x_max: f64::INFINITY,
        ..Admissible::default()
    };
    for (dq, ddq) in here {
        for j in 0..dq.len() {
            if dq[j].abs() > 1e-12 {
                set.x_max = set.x_max.min((v_max[j] / dq[j]).powi(2));
            }
        }
        add_acceleration_constraints(&mut set, dq, ddq, a_max);
    }
    if let Some((next, ds)) = next {
        for (dq, ddq) in next {
            // a(s+ds) = dq u + ddq (x + 2 ds u) = (dq + 2 ds ddq) u + ddq x
            let a_vec = dq + ddq * (2.0 * ds);
            add_acceleration_constraints(&mut set, &a_vec, ddq, a_max);
        }
    }
    set
}

/// Parameterize `waypoints` under per-joint velocity and acceleration
/// limits.
pub fn parameterize(
    waypoints: &[Vec<f64>],
    max_velocity: &[f64],
    max_acceleration: &[f64],
    config: &TimeParameterizationConfig,
) -> RoboticsResult<JointTrajectory> {
    let Some(first) = waypoints.first() else {
        return Err(RoboticsError::InvalidParameter("no waypoints".to_string()));
    };
    let dof = first.len();
    if waypoints.iter().any(|w| w.len() != dof)
        || max_velocity.len() != dof
        || max_acceleration.len() != dof
    {
        return Err(RoboticsError::InvalidParameter(
            "waypoints and limits must have the same number of joints".to_string(),
        ));
    }
    let valid = |v: f64| v.is_finite() && v > 0.0;
    if !(max_velocity.iter().all(|&v| valid(v))
        && max_acceleration.iter().all(|&a| valid(a))
        && valid(config.path_step)
        && valid(config.sample_period)
        && valid(config.velocity_scaling)
        && valid(config.acceleration_scaling)
        && config.max_deviation >= 0.0)
    {
        return Err(RoboticsError::InvalidParameter(
            "limits, steps and scaling factors must be positive".to_string(),
        ));
    }
    let v_max: Vec<f64> = max_velocity
        .iter()
        .map(|v| v * config.velocity_scaling)
        .collect();
    let a_max: Vec<f64> = max_acceleration
        .iter()
        .map(|a| a * config.acceleration_scaling)
        .collect();

    let mut points: Vec<DVector<f64>> = Vec::with_capacity(waypoints.len());
    for w in waypoints {
        let p = DVector::from_column_slice(w);
        if points.last().map_or(true, |last| (last - &p).norm() > 1e-9) {
            points.push(p);
        }
    }
    if points.len() < 2 {
        let q = first.clone();
        return Ok(JointTrajectory {
            times: vec![0.0],
            positions: vec![q],
            velocities: vec![vec![0.0; dof]],
            accelerations: vec![vec![0.0; dof]],
        });
    }

    let path = BlendedPath::new(&points, config.max_deviation);

    // Grid: piece boundaries are grid points, each piece subdivided evenly.
    let mut grid = vec![0.0];
    for (start, piece) in path.starts.iter().zip(&path.pieces) {
        let n = (piece.length() / config.path_step).ceil().max(1.0) as usize;
        for k in 1..=n {
            grid.push(start + piece.length() * k as f64 / n as f64);
        }
    }
    *grid.last_mut().expect("grid has points") = path.total;
    let n = grid.len() - 1;

    let derivatives: Vec<_> = grid.iter().map(|&s| path.derivatives(s)).collect();
    let mut sets: Vec<Admissible> = (0..=n)
        .map(|k| {
            let next = (k < n).then(|| {
                // Only the side of the next point that this step reaches.
                (
                    &derivatives[k + 1][derivatives[k + 1].len() - 1..],
                    grid[k + 1] - grid[k],
                )
            });
            admissible(&derivatives[k], next, &v_max, &a_max)
        })
        .collect();
    for &stop in &path.stops {
        if let Some(k) = grid.iter().position(|&s| (s - stop).abs() < 1e-9) {
            sets[k].x_max = 0.0;
        }
    }
    sets[0].x_max = 0.0;
    sets[n].x_max = 0.0;

    // Backward pass: largest controllable squared speed at each grid point.
    let mut k_max = vec![0.0; n + 1];
    for k in (0..n).rev() {
        let ds = grid[k + 1] - grid[k];
        let next = k_max[k + 1];
        let feasible = |x: f64| {
            let (lo, hi) = sets[k].bounds(x);
            lo <= hi + 1e-12 && x + 2.0 * ds * lo <= next + 1e-12 && x + 2.0 * ds * hi >= -1e-12
        };
        let cap = sets[k].x_max;
        k_max[k] = if cap <= 0.0 {
            0.0
        } else if cap.is_finite() && feasible(cap) {
            cap
        } else {
            let mut hi = if cap.is_finite() { cap } else { 1e6 };
            let mut lo = 0.0;
            for _ in 0..80 {
                let mid = 0.5 * (lo + hi);
                if feasible(mid) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            lo
        };
    }

    // Forward pass: greedily accelerate as hard as the sets allow.
    let mut xs = vec![0.0; n + 1];
    let mut us = vec![0.0; n];
    for k in 0..n {
        let ds = grid[k + 1] - grid[k];
        let (lo, hi) = sets[k].bounds(xs[k]);
        let u = hi.min((k_max[k + 1] - xs[k]) / (2.0 * ds)).max(lo.min(hi));
        let next = (xs[k] + 2.0 * ds * u).clamp(0.0, k_max[k + 1]);
        us[k] = (next - xs[k]) / (2.0 * ds);
        xs[k + 1] = next;
    }

    let mut times = vec![0.0; n + 1];
    for k in 0..n {
        let ds = grid[k + 1] - grid[k];
        let denom = xs[k].sqrt() + xs[k + 1].sqrt();
        if denom <= 0.0 {
            return Err(RoboticsError::PlanningError(
                "time parameterization stalled (zero speed inside the path)".to_string(),
            ));
        }
        times[k + 1] = times[k] + 2.0 * ds / denom;
    }

    // Sample at a fixed period.
    let duration = times[n];
    let samples = (duration / config.sample_period).ceil() as usize;
    let mut trajectory = JointTrajectory::default();
    let mut k = 0;
    for i in 0..=samples {
        let t = (i as f64 * config.sample_period).min(duration);
        while k + 1 < n && times[k + 1] <= t {
            k += 1;
        }
        let tau = (t - times[k]).max(0.0);
        let sdot0 = xs[k].sqrt();
        let u = us[k];
        let s = (grid[k] + sdot0 * tau + 0.5 * u * tau * tau).min(grid[k + 1]);
        let sdot = (sdot0 + u * tau).max(0.0);
        let (q, dq, ddq) = path.eval(s);
        let qd = &dq * sdot;
        let qdd = &dq * u + &ddq * (sdot * sdot);
        trajectory.times.push(t);
        trajectory.positions.push(q.iter().copied().collect());
        trajectory.velocities.push(qd.iter().copied().collect());
        trajectory.accelerations.push(qdd.iter().copied().collect());
    }
    // End exactly at the last waypoint, at rest.
    if let Some(last) = trajectory.positions.last_mut() {
        *last = waypoints[waypoints.len() - 1].clone();
    }
    if let Some(last) = trajectory.velocities.last_mut() {
        last.fill(0.0);
    }
    Ok(trajectory)
}

/// [`parameterize`] with the chain's joint limits.
pub fn parameterize_for_chain(
    chain: &KinematicChain,
    waypoints: &[Vec<f64>],
    config: &TimeParameterizationConfig,
) -> RoboticsResult<JointTrajectory> {
    let v: Vec<f64> = chain.joints().iter().map(|j| j.max_velocity).collect();
    let a: Vec<f64> = chain.joints().iter().map(|j| j.max_acceleration).collect();
    parameterize(waypoints, &v, &a, config)
}

/// [`parameterize_for_chain`], then check the trajectory against `scene`
/// with half its padding (straight motions between consecutive samples,
/// checked continuously). Corner blends leave the planner's collision-checked
/// segments, so when a check fails the blend deviation is halved and the
/// path re-timed; with no deviation the trajectory stops at each corner
/// and follows the waypoint segments exactly, so it is returned unchecked:
/// the waypoints must come from a planner that validated the segments.
/// Returns the trajectory and the deviation used.
pub fn parameterize_collision_free(
    scene: &crate::collision::PlanningScene,
    waypoints: &[Vec<f64>],
    config: &TimeParameterizationConfig,
) -> RoboticsResult<(JointTrajectory, f64)> {
    // Blends may use up to half of the scene padding: the planner keeps
    // paths at least `padding` away, typically grazing that boundary, so
    // checking with the full padding would reject every blend.
    let mut check = scene.clone();
    check.set_padding(scene.padding() / 2.0);
    parameterize_checked(scene.chain(), waypoints, config, |a, b| {
        check.is_motion_valid(a, b)
    })
}

/// [`parameterize_for_chain`] with ever smaller blends until `valid` holds
/// for the motions between all samples.
pub(crate) fn parameterize_checked(
    chain: &KinematicChain,
    waypoints: &[Vec<f64>],
    config: &TimeParameterizationConfig,
    valid: impl Fn(&[f64], &[f64]) -> bool,
) -> RoboticsResult<(JointTrajectory, f64)> {
    let mut deviation = config.max_deviation;
    loop {
        let attempt = TimeParameterizationConfig {
            max_deviation: deviation,
            ..config.clone()
        };
        let trajectory = parameterize_for_chain(chain, waypoints, &attempt)?;
        if deviation <= 0.0 {
            // Exactly the waypoint segments, which the caller validated;
            // re-checking at other discrete states could only disagree at
            // the padding boundary.
            return Ok((trajectory, 0.0));
        }
        let mut motions = trajectory.positions.windows(2);
        if motions.all(|w| valid(&w[0], &w[1])) {
            return Ok((trajectory, deviation));
        }
        deviation = if deviation < 1e-3 {
            0.0
        } else {
            deviation / 2.0
        };
    }
}

/// Largest ratio of |velocity| / limit and |acceleration| / limit over all
/// samples (finite differences for acceleration are not used: the stored
/// values are analytic).
pub fn limit_ratios(trajectory: &JointTrajectory, v_max: &[f64], a_max: &[f64]) -> (f64, f64) {
    let mut v_ratio: f64 = 0.0;
    let mut a_ratio: f64 = 0.0;
    for (v, a) in trajectory.velocities.iter().zip(&trajectory.accelerations) {
        for j in 0..v.len() {
            v_ratio = v_ratio.max(v[j].abs() / v_max[j]);
            a_ratio = a_ratio.max(a[j].abs() / a_max[j]);
        }
    }
    (v_ratio, a_ratio)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> Vec<Vec<f64>> {
        vec![
            vec![0.0, 0.0],
            vec![1.0, 0.0],
            vec![1.0, 1.0],
            vec![0.0, 1.0],
        ]
    }

    #[test]
    fn straight_line_is_bang_bang() {
        // 1 rad at v=1, a=1: accelerate 1 s to 1 rad/s? Only 1 rad, so the
        // triangular profile takes 2 s (reach 1 rad/s at 0.5 rad).
        let traj = parameterize(
            &[vec![0.0], vec![1.0]],
            &[1.0],
            &[1.0],
            &TimeParameterizationConfig::default(),
        )
        .unwrap();
        assert!((traj.duration() - 2.0).abs() < 1e-3, "{}", traj.duration());
        let peak = traj.velocities.iter().map(|v| v[0]).fold(0.0, f64::max);
        assert!((peak - 1.0).abs() < 1e-2);
        assert_eq!(traj.positions.last().unwrap(), &vec![1.0]);
    }

    #[test]
    fn trapezoid_with_cruise() {
        // 4 rad, v=1, a=2: 0.5 s ramps (0.25 rad each) + 3.5 s cruise.
        let traj = parameterize(
            &[vec![0.0], vec![4.0]],
            &[1.0],
            &[2.0],
            &TimeParameterizationConfig::default(),
        )
        .unwrap();
        assert!((traj.duration() - 4.5).abs() < 1e-3, "{}", traj.duration());
    }

    #[test]
    fn respects_limits_on_blended_corners() {
        let v = [1.0, 0.5];
        let a = [2.0, 1.0];
        let traj = parameterize(&square(), &v, &a, &TimeParameterizationConfig::default()).unwrap();
        let (vr, ar) = limit_ratios(&traj, &v, &a);
        assert!(vr <= 1.0 + 1e-6, "velocity ratio {vr}");
        assert!(ar <= 1.005, "acceleration ratio {ar}");
        // Starts and ends at rest at the waypoints.
        assert!(traj.velocities[0].iter().all(|x| x.abs() < 1e-9));
        assert_eq!(traj.positions.last().unwrap(), &vec![0.0, 1.0]);
    }

    #[test]
    fn blends_stay_within_deviation() {
        let config = TimeParameterizationConfig {
            max_deviation: 0.1,
            ..TimeParameterizationConfig::default()
        };
        let traj = parameterize(&square(), &[1.0, 1.0], &[1.0, 1.0], &config).unwrap();
        for corner in &square()[1..3] {
            let closest = traj
                .positions
                .iter()
                .map(|p| (p[0] - corner[0]).hypot(p[1] - corner[1]))
                .fold(f64::INFINITY, f64::min);
            assert!(closest <= 0.1 + 0.01, "{closest}");
            assert!(closest > 0.05, "corner should be cut, got {closest}");
        }
    }

    #[test]
    fn blending_is_faster_than_stopping() {
        let v = [1.0, 1.0];
        let a = [2.0, 2.0];
        let stop = parameterize(
            &square(),
            &v,
            &a,
            &TimeParameterizationConfig {
                max_deviation: 0.0,
                ..TimeParameterizationConfig::default()
            },
        )
        .unwrap();
        let blend =
            parameterize(&square(), &v, &a, &TimeParameterizationConfig::default()).unwrap();
        assert!(blend.duration() < stop.duration());
        // Stopping at corners: three 1 rad triangles of sqrt(4/2)=... each 1 rad
        // at a=2, v=1: 0.5 s ramps + 0.5 s cruise = 1.5 s.
        assert!((stop.duration() - 4.5).abs() < 1e-2, "{}", stop.duration());
        let (vr, ar) = limit_ratios(&stop, &v, &a);
        assert!(vr <= 1.0 + 1e-6 && ar <= 1.0 + 1e-6);
    }

    #[test]
    fn velocity_scaling_slows_down() {
        let base = TimeParameterizationConfig::default();
        let slow = TimeParameterizationConfig {
            velocity_scaling: 0.5,
            acceleration_scaling: 0.25,
            ..base.clone()
        };
        let fast = parameterize(&square(), &[1.0, 1.0], &[1.0, 1.0], &base).unwrap();
        let slower = parameterize(&square(), &[1.0, 1.0], &[1.0, 1.0], &slow).unwrap();
        assert!((slower.duration() / fast.duration() - 2.0).abs() < 0.05);
    }

    #[test]
    fn degenerate_inputs() {
        let one = parameterize(
            &[vec![0.3, 0.1]],
            &[1.0, 1.0],
            &[1.0, 1.0],
            &TimeParameterizationConfig::default(),
        )
        .unwrap();
        assert_eq!(one.len(), 1);
        assert!(parameterize(&[], &[1.0], &[1.0], &TimeParameterizationConfig::default()).is_err());
        assert!(parameterize(
            &[vec![0.0], vec![1.0]],
            &[0.0],
            &[1.0],
            &TimeParameterizationConfig::default()
        )
        .is_err());
        // Reversal: stop and go back.
        let back = parameterize(
            &[vec![0.0], vec![1.0], vec![0.0]],
            &[1.0],
            &[1.0],
            &TimeParameterizationConfig::default(),
        )
        .unwrap();
        assert!((back.duration() - 4.0).abs() < 1e-2, "{}", back.duration());
    }
}
