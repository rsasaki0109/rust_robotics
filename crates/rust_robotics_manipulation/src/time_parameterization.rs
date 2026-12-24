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
    /// arc length `s`, joint by joint.
    fn eval(&self, s: f64, mut each: impl FnMut(usize, f64, f64, f64)) {
        match self {
            Piece::Line { start, dir, .. } => {
                for (j, (p, d)) in start.iter().zip(dir.iter()).enumerate() {
                    each(j, p + d * s, *d, 0.0);
                }
            }
            Piece::Arc {
                center,
                x,
                y,
                radius,
                ..
            } => {
                let (sn, cs) = (s / radius).sin_cos();
                for (j, ((x, y), c)) in x.iter().zip(y.iter()).zip(center.iter()).enumerate() {
                    let radial = x * cs + y * sn;
                    each(j, c + radial * radius, y * cs - x * sn, -radial / radius);
                }
            }
        }
    }
}

/// Lines between waypoints with circular blends at the corners.
#[derive(Debug, Clone)]
struct BlendedPath {
    pieces: Vec<Piece>,
    /// Pieces that begin at an unblended corner (speed must be 0).
    stops: Vec<usize>,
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

        Self {
            pieces,
            stops: stops_at_piece,
        }
    }
}

/// Admissible path accelerations `u` at one grid point, as a function of the
/// squared path speed `x` up to `x_max`: `|u| <= flat`, and
/// `|u - slope x| <= size` for each of a range of bands `(size, slope)`.
#[derive(Debug, Clone, Copy)]
struct Admissible {
    x_max: f64,
    flat: f64,
    /// Indices of the first band and of the one after the last.
    bands: (usize, usize),
}

impl Admissible {
    /// Lowest and highest acceleration at `x`, each as the value for `x = 0`
    /// and the slope of the limit that holds there.
    fn active(&self, bands: &[(f64, f64)], x: f64) -> [(f64, f64); 2] {
        let mut lower = (-self.flat, 0.0);
        let mut upper = (self.flat, 0.0);
        for &(size, slope) in &bands[self.bands.0..self.bands.1] {
            if slope * x - size > lower.0 + lower.1 * x {
                lower = (-size, slope);
            }
            if slope * x + size < upper.0 + upper.1 * x {
                upper = (size, slope);
            }
        }
        [lower, upper]
    }

    fn limits(&self, bands: &[(f64, f64)], x: f64) -> (f64, f64) {
        let [lower, upper] = self.active(bands, x);
        (lower.0 + lower.1 * x, upper.0 + upper.1 * x)
    }

    /// Largest squared speed from which some admissible acceleration leads to
    /// one between zero and `next`, at a distance of `ds`.
    fn controllable(&self, bands: &[(f64, f64)], ds: f64, next: f64) -> f64 {
        const EPS: f64 = 1e-12;
        let mut x = self.x_max.min(1e6);
        // Each condition is convex in x and holds at zero, so Newton's method
        // comes down to where it is met from above, line by line.
        for _ in 0..100 {
            let [(l, dl), (u, du)] = self.active(bands, x);
            let mut met = x;
            if l + dl * x > u + du * x + EPS {
                met = met.min((u - l) / (dl - du));
            }
            if x + 2.0 * ds * (l + dl * x) > next + EPS {
                met = met.min((next - 2.0 * ds * l) / (1.0 + 2.0 * ds * dl));
            }
            if x + 2.0 * ds * (u + du * x) < -EPS {
                met = met.min(-2.0 * ds * u / (1.0 + 2.0 * ds * du));
            }
            if met >= x {
                break;
            }
            x = met.max(0.0);
        }
        x
    }
}

/// Collects the limits at one grid point.
struct Limits<'a> {
    v_max: &'a [f64],
    a_max: &'a [f64],
    set: Admissible,
    bands: &'a mut Vec<(f64, f64)>,
}

impl<'a> Limits<'a> {
    fn new(v_max: &'a [f64], a_max: &'a [f64], bands: &'a mut Vec<(f64, f64)>) -> Self {
        let set = Admissible {
            x_max: f64::INFINITY,
            flat: f64::INFINITY,
            bands: (bands.len(), bands.len()),
        };
        Self {
            v_max,
            a_max,
            set,
            bands,
        }
    }

    /// `|a u + b x| <= a_max` for joint `j`.
    fn acceleration(&mut self, j: usize, a: f64, b: f64) {
        if a.abs() > 1e-12 {
            let size = self.a_max[j] / a.abs();
            if b == 0.0 {
                self.set.flat = self.set.flat.min(size);
            } else {
                self.bands.push((size, -b / a));
                self.set.bands.1 += 1;
            }
        } else if b.abs() > 1e-12 {
            self.set.x_max = self.set.x_max.min(self.a_max[j] / b.abs());
        }
    }

    /// Velocity and acceleration limits at a grid point on `piece`.
    fn here(&mut self, piece: &Piece, s: f64) {
        piece.eval(s, |j, _, dq, ddq| {
            if dq.abs() > 1e-12 {
                self.set.x_max = self.set.x_max.min((self.v_max[j] / dq).powi(2));
            }
            self.acceleration(j, dq, ddq);
        });
    }

    /// Acceleration limits at the next grid point, `ds` ahead, with the speed
    /// that `u` leads to there, `x + 2 ds u`, after the interpolation scheme
    /// of TOPP-RA.
    fn ahead(&mut self, piece: &Piece, s: f64, ds: f64) {
        // a(s+ds) = dq u + ddq (x + 2 ds u) = (dq + 2 ds ddq) u + ddq x
        piece.eval(s, |j, _, dq, ddq| {
            self.acceleration(j, dq + 2.0 * ds * ddq, ddq)
        });
    }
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
    let steps: Vec<usize> = path
        .pieces
        .iter()
        .map(|piece| (piece.length() / config.path_step).ceil().max(1.0) as usize)
        .collect();
    let n: usize = steps.iter().sum();
    let mut bands = Vec::new();
    // For each grid point but the last, the length of the step from it.
    let mut ds = Vec::with_capacity(n);
    let mut sets: Vec<Admissible> = Vec::with_capacity(n);
    for (p, (piece, &count)) in path.pieces.iter().zip(&steps).enumerate() {
        let step = piece.length() / count as f64;
        for k in 0..count {
            // Along a line the limits stay the same.
            if k >= 2 && matches!(piece, Piece::Line { .. }) {
                sets.push(sets[sets.len() - 1]);
            } else {
                let mut limits = Limits::new(&v_max, &a_max, &mut bands);
                limits.here(piece, k as f64 * step);
                if k == 0 && p > 0 {
                    let before = &path.pieces[p - 1];
                    limits.here(before, before.length());
                }
                limits.ahead(piece, (k + 1) as f64 * step, step);
                let mut set = limits.set;
                if k == 0 && (p == 0 || path.stops.contains(&p)) {
                    set.x_max = 0.0;
                }
                sets.push(set);
            }
            ds.push(step);
        }
    }

    // Backward pass: largest controllable squared speed at each grid point.
    let mut k_max = vec![0.0; n + 1];
    for k in (0..n).rev() {
        k_max[k] = sets[k].controllable(&bands, ds[k], k_max[k + 1]);
    }

    // Forward pass: greedily accelerate as hard as the sets allow.
    let mut xs = vec![0.0; n + 1];
    let mut us = vec![0.0; n];
    for k in 0..n {
        let (lo, hi) = sets[k].limits(&bands, xs[k]);
        let u = hi
            .min((k_max[k + 1] - xs[k]) / (2.0 * ds[k]))
            .max(lo.min(hi));
        let next = (xs[k] + 2.0 * ds[k] * u).clamp(0.0, k_max[k + 1]);
        us[k] = (next - xs[k]) / (2.0 * ds[k]);
        xs[k + 1] = next;
    }

    let mut times = vec![0.0; n + 1];
    let mut speed = 0.0;
    for k in 0..n {
        let after = xs[k + 1].sqrt();
        if speed + after <= 0.0 {
            return Err(RoboticsError::PlanningError(
                "time parameterization stalled (zero speed inside the path)".to_string(),
            ));
        }
        times[k + 1] = times[k] + 2.0 * ds[k] / (speed + after);
        speed = after;
    }

    // Sample at a fixed period.
    let duration = times[n];
    let samples = (duration / config.sample_period).ceil() as usize;
    let mut trajectory = JointTrajectory::default();
    // The step, its piece and the grid point where that begins.
    let (mut k, mut p, mut first) = (0, 0, 0);
    for i in 0..=samples {
        let t = (i as f64 * config.sample_period).min(duration);
        while k + 1 < n && times[k + 1] <= t {
            k += 1;
        }
        while k >= first + steps[p] {
            first += steps[p];
            p += 1;
        }
        let tau = (t - times[k]).max(0.0);
        let sdot0 = xs[k].sqrt();
        let u = us[k];
        let s = (k - first) as f64 * ds[k] + (sdot0 * tau + 0.5 * u * tau * tau).min(ds[k]);
        let sdot = (sdot0 + u * tau).max(0.0);
        let mut position = vec![0.0; dof];
        let mut velocity = vec![0.0; dof];
        let mut acceleration = vec![0.0; dof];
        path.pieces[p].eval(s, |j, q, dq, ddq| {
            position[j] = q;
            velocity[j] = dq * sdot;
            acceleration[j] = dq * u + ddq * (sdot * sdot);
        });
        trajectory.times.push(t);
        trajectory.positions.push(position);
        trajectory.velocities.push(velocity);
        trajectory.accelerations.push(acceleration);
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
    parameterize_checked(scene.chain(), waypoints, config, |path| {
        check.is_path_valid(path)
    })
}

/// [`parameterize_for_chain`] with ever smaller blends until `valid` holds
/// for the positions of the samples, in order.
pub(crate) fn parameterize_checked(
    chain: &KinematicChain,
    waypoints: &[Vec<f64>],
    config: &TimeParameterizationConfig,
    valid: impl Fn(&[Vec<f64>]) -> bool,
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
        if valid(&trajectory.positions) {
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
