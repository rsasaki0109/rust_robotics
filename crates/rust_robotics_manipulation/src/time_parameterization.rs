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
//!
//! Where the jerk is limited too, see [`parameterize_smooth`].

use nalgebra::DVector;
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::load::Felt;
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
    /// one between zero and `next`, at a distance of `ds`. Not to zero itself unless `next`
    /// is, or it would stay there: the largest speed can be one that has to brake that hard.
    fn controllable(&self, bands: &[(f64, f64)], ds: f64, next: f64) -> f64 {
        const EPS: f64 = 1e-12;
        // No more than what it gets to from standing still.
        let [_, (from_rest, _)] = self.active(bands, 0.0);
        let least = (1e-2 * next).min(ds * from_rest);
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
            if x + 2.0 * ds * (u + du * x) < least - EPS.min(0.5 * least) {
                met = met.min((least - 2.0 * ds * u) / (1.0 + 2.0 * ds * du));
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
    /// The arm, if it carries something, and how much of that limit to use.
    loaded: Option<(&'a KinematicChain, f64)>,
    set: Admissible,
    bands: &'a mut Vec<(f64, f64)>,
}

/// A limit on the size of an acceleration is taken for one along so many lines
/// in the plane of the motion.
const LINES: usize = 8;

impl<'a> Limits<'a> {
    fn new(
        v_max: &'a [f64],
        a_max: &'a [f64],
        loaded: Option<(&'a KinematicChain, f64)>,
        bands: &'a mut Vec<(f64, f64)>,
    ) -> Self {
        let set = Admissible {
            x_max: f64::INFINITY,
            flat: f64::INFINITY,
            bands: (bands.len(), bands.len()),
        };
        Self {
            v_max,
            a_max,
            loaded,
            set,
            bands,
        }
    }

    /// `|a u + b x| <= most`.
    fn acceleration(&mut self, most: f64, a: f64, b: f64) {
        if a.abs() > 1e-12 {
            let size = most / a.abs();
            if b == 0.0 {
                self.set.flat = self.set.flat.min(size);
            } else {
                self.bands.push((size, -b / a));
                self.set.bands.1 += 1;
            }
        } else if b.abs() > 1e-12 {
            self.set.x_max = self.set.x_max.min(most / b.abs());
        }
    }

    /// Limits for what the tool carries at `s`, with the speed there that the
    /// acceleration leads to from `ds` before.
    fn load(&mut self, piece: &Piece, s: f64, ds: f64) {
        let Some((chain, share)) = self.loaded else {
            return;
        };
        let Some(load) = chain.load() else {
            return;
        };
        let dof = self.a_max.len();
        let (mut q, mut dq, mut ddq) = (vec![0.0; dof], vec![0.0; dof], vec![0.0; dof]);
        piece.eval(s, |j, p, first, second| {
            (q[j], dq[j], ddq[j]) = (p, first, second);
        });
        // How the load moves along the path, and how that changes.
        let felt = Felt::new(chain, load, &q, &dq);
        let second = felt.swing + felt.speed(&ddq);
        let first = felt.speed(&dq) + second * (2.0 * ds);
        let along = first.try_normalize(1e-9).unwrap_or_default();
        let across = (second - along * second.dot(&along)).try_normalize(1e-9);
        let across = across.unwrap_or_default();
        let step = std::f64::consts::PI / LINES as f64;
        let most = share * load.acceleration * (step / 2.0).cos();
        for k in 0..LINES {
            let (sin, cos) = (k as f64 * step).sin_cos();
            let line = along * cos + across * sin;
            self.acceleration(most, line.dot(&first), line.dot(&second));
        }
    }

    /// Velocity and acceleration limits at a grid point on `piece`.
    fn here(&mut self, piece: &Piece, s: f64) {
        piece.eval(s, |j, _, dq, ddq| {
            if dq.abs() > 1e-12 {
                self.set.x_max = self.set.x_max.min((self.v_max[j] / dq).powi(2));
            }
            self.acceleration(self.a_max[j], dq, ddq);
        });
        self.load(piece, s, 0.0);
    }

    /// Acceleration limits at the next grid point, `ds` ahead, with the speed
    /// that `u` leads to there, `x + 2 ds u`, after the interpolation scheme
    /// of TOPP-RA.
    fn ahead(&mut self, piece: &Piece, s: f64, ds: f64) {
        // a(s+ds) = dq u + ddq (x + 2 ds u) = (dq + 2 ds ddq) u + ddq x
        piece.eval(s, |j, _, dq, ddq| {
            self.acceleration(self.a_max[j], dq + 2.0 * ds * ddq, ddq)
        });
        self.load(piece, s, ds);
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
    time(
        waypoints,
        max_velocity,
        max_acceleration,
        None,
        config,
        false,
    )
}

/// [`parameterize`]. With `even`, it takes up to a sample longer so that the
/// last sample is a whole period after the one before.
fn time(
    waypoints: &[Vec<f64>],
    max_velocity: &[f64],
    max_acceleration: &[f64],
    loaded: Option<(&KinematicChain, f64)>,
    config: &TimeParameterizationConfig,
    even: bool,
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

    let loaded = loaded.filter(|(chain, _)| chain.load().is_some());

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
    // It rests at both ends of a piece between two stops, so it gets anywhere
    // on it only with grid points between, however short that is.
    let rests = |p: usize| p == 0 || p == path.pieces.len() || path.stops.contains(&p);
    let steps: Vec<usize> = path
        .pieces
        .iter()
        .enumerate()
        .map(|(p, piece)| {
            let least = if rests(p) && rests(p + 1) { 8 } else { 1 };
            ((piece.length() / config.path_step).ceil() as usize).max(least)
        })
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
            if k >= 2 && loaded.is_none() && matches!(piece, Piece::Line { .. }) {
                sets.push(sets[sets.len() - 1]);
            } else {
                let mut limits = Limits::new(&v_max, &a_max, loaded, &mut bands);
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
    let slower = match even {
        true => samples as f64 * config.sample_period / duration,
        false => 1.0,
    };
    let mut trajectory = JointTrajectory::default();
    // The step, its piece and the grid point where that begins.
    let (mut k, mut p, mut first) = (0, 0, 0);
    for i in 0..=samples {
        let t = (i as f64 * config.sample_period / slower).min(duration);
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
        let sdot = (sdot0 + u * tau).max(0.0) / slower;
        let u = u / (slower * slower);
        let mut position = vec![0.0; dof];
        let mut velocity = vec![0.0; dof];
        let mut acceleration = vec![0.0; dof];
        path.pieces[p].eval(s, |j, q, dq, ddq| {
            position[j] = q;
            velocity[j] = dq * sdot;
            acceleration[j] = dq * u + ddq * (sdot * sdot);
        });
        trajectory.times.push(t * slower);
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

/// The average of the last `count` samples at each moment, as if it had rested
/// before the first and after the last one. Neither velocities nor
/// accelerations get larger by that, and it ends where it did.
fn averaged(from: &JointTrajectory, count: usize, period: f64) -> JointTrajectory {
    let last = from.len() - 1;
    let samples = last + count;
    let average = |values: &[Vec<f64>], before: &[f64], after: &[f64]| {
        let mut sum: Vec<f64> = before.iter().map(|v| v * count as f64).collect();
        let at = |k: usize| values[..last].get(k).map_or(after, |v| v);
        let next = |k: usize| {
            let old = k.checked_sub(count).map_or(before, at);
            for ((sum, new), old) in sum.iter_mut().zip(at(k)).zip(old) {
                *sum += new - old;
            }
            sum.iter().map(|v| v / count as f64).collect()
        };
        (0..samples).map(next).collect::<Vec<Vec<f64>>>()
    };
    let rest = vec![0.0; from.positions[0].len()];
    let mut smooth = JointTrajectory {
        times: (0..samples).map(|k| k as f64 * period).collect(),
        positions: average(&from.positions, &from.positions[0], &from.positions[last]),
        velocities: average(&from.velocities, &rest, &rest),
        accelerations: average(&from.accelerations, &rest, &rest),
    };
    // Without what rounding adds up to.
    smooth.positions[samples - 1].clone_from(&from.positions[last]);
    smooth.velocities[samples - 1].clone_from(&rest);
    smooth.accelerations[samples - 1] = rest;
    smooth
}

/// Over how many samples [`averaged`] has to go to keep the limits, if that is
/// fewer than `below`.
fn window(from: &JointTrajectory, max_jerk: &[f64], period: f64, below: usize) -> Option<usize> {
    let accelerations = &from.accelerations;
    let last = from.len() - 1;
    let rest = vec![0.0; max_jerk.len()];
    let at = |k: usize| accelerations[..last].get(k).unwrap_or(&rest);
    (1..below).find(|&count| {
        let most = count as f64 * period;
        (0..last + count).all(|k| {
            let old = k.checked_sub(count).map_or(&rest, at);
            let change = at(k).iter().zip(old).zip(max_jerk);
            change.fold(true, |fits, ((new, old), jerk)| {
                fits & ((new - old).abs() <= jerk * most)
            })
        })
    })
}

/// [`parameterize`] with limits on the jerk as well, so that accelerations
/// change gradually: between two samples by no more than `max_jerk` times
/// their period, the start from and the return to rest included.
///
/// Averaging the fastest trajectory over a moving window does that, and keeps
/// the other limits as they are. The window makes it that much longer and may
/// be shorter if accelerations or speeds are lower, so those are varied to
/// find the shortest sum. The average cuts corners a little: a joint with
/// acceleration `a` is off by up to `a * w^2 / 24` for a window of `w` seconds.
/// With no `max_deviation` it stops at each corner and stays on the straight
/// lines between the waypoints.
pub fn parameterize_smooth(
    waypoints: &[Vec<f64>],
    max_velocity: &[f64],
    max_acceleration: &[f64],
    max_jerk: &[f64],
    config: &TimeParameterizationConfig,
) -> RoboticsResult<JointTrajectory> {
    smooth_all(
        waypoints,
        max_velocity,
        max_acceleration,
        max_jerk,
        None,
        config,
    )
}

/// [`parameterize_smooth`], for the load of this arm too.
fn smooth_all(
    waypoints: &[Vec<f64>],
    max_velocity: &[f64],
    max_acceleration: &[f64],
    max_jerk: &[f64],
    loaded: Option<(&KinematicChain, f64)>,
    config: &TimeParameterizationConfig,
) -> RoboticsResult<JointTrajectory> {
    if max_jerk.len() != max_velocity.len() || max_jerk.iter().any(|&j| j.is_nan() || j <= 0.0) {
        return Err(RoboticsError::InvalidParameter(
            "need one positive jerk limit per joint".to_string(),
        ));
    }
    if config.max_deviation > 0.0 || waypoints.len() < 3 {
        return smooth(
            waypoints,
            max_velocity,
            max_acceleration,
            max_jerk,
            loaded,
            config,
        );
    }
    let mut whole = JointTrajectory::default();
    for ends in waypoints.windows(2) {
        let part = smooth(
            ends,
            max_velocity,
            max_acceleration,
            max_jerk,
            loaded,
            config,
        )?;
        let start = whole.duration();
        // It begins as the one before has ended, except for the acceleration.
        for list in [
            &mut whole.positions,
            &mut whole.velocities,
            &mut whole.accelerations,
        ] {
            list.pop();
        }
        whole.times.pop();
        whole.times.extend(part.times.iter().map(|t| start + t));
        whole.positions.extend(part.positions);
        whole.velocities.extend(part.velocities);
        whole.accelerations.extend(part.accelerations);
    }
    Ok(whole)
}

fn smooth(
    waypoints: &[Vec<f64>],
    max_velocity: &[f64],
    max_acceleration: &[f64],
    max_jerk: &[f64],
    loaded: Option<(&KinematicChain, f64)>,
    config: &TimeParameterizationConfig,
) -> RoboticsResult<JointTrajectory> {
    let period = config.sample_period;
    let attempt = |speed: f64, push: f64| {
        let config = TimeParameterizationConfig {
            velocity_scaling: config.velocity_scaling * speed,
            acceleration_scaling: config.acceleration_scaling * push,
            ..config.clone()
        };
        time(
            waypoints,
            max_velocity,
            max_acceleration,
            loaded,
            &config,
            true,
        )
    };
    let fastest = attempt(1.0, 1.0)?;
    if fastest.len() < 2 {
        return Ok(fastest);
    }
    // Lowering the limit on speed changes nothing before it is reached.
    let limits: Vec<f64> = max_velocity
        .iter()
        .map(|v| v * config.velocity_scaling)
        .collect();
    let (reached, _) = limit_ratios(&fastest, &limits, max_acceleration);
    let count = window(&fastest, max_jerk, period, usize::MAX).expect("wide enough at some point");
    let mut best = (fastest.len() + count, fastest, count);
    let mut at = (reached.min(1.0), 1.0);
    let mut step = STEP;
    while step < 0.97 {
        let before = best.0;
        for (speed, push) in [
            (1.0, step),
            (step, 1.0),
            (1.0, 1.0 / step),
            (1.0 / step, 1.0),
        ] {
            loop {
                let next = (at.0 * speed, at.1 * push);
                if next.0 > 1.0 || next.1 > 1.0 {
                    break;
                }
                let timed = attempt(next.0, next.1)?;
                let below = best.0.saturating_sub(timed.len());
                let Some(count) = window(&timed, max_jerk, period, below) else {
                    break;
                };
                best = (timed.len() + count, timed, count);
                at = next;
            }
        }
        if best.0 == before {
            step = step.sqrt();
        }
    }
    Ok(averaged(&best.1, best.2, period))
}

/// By how much [`smooth`] varies the limits at first.
const STEP: f64 = 0.7;

/// [`parameterize`] with the chain's joint limits, or [`parameterize_smooth`]
/// if it has any on the jerk. What it [carries](KinematicChain::set_load) is
/// taken care of as well.
pub fn parameterize_for_chain(
    chain: &KinematicChain,
    waypoints: &[Vec<f64>],
    config: &TimeParameterizationConfig,
) -> RoboticsResult<JointTrajectory> {
    let v: Vec<f64> = chain.joints().iter().map(|j| j.max_velocity).collect();
    let a: Vec<f64> = chain.joints().iter().map(|j| j.max_acceleration).collect();
    let jerk: Vec<f64> = chain.joints().iter().map(|j| j.max_jerk).collect();
    let timed = |share: f64| match jerk.iter().any(|j| j.is_finite()) {
        true => smooth_all(waypoints, &v, &a, &jerk, Some((chain, share)), config),
        false => time(waypoints, &v, &a, Some((chain, share)), config, false),
    };
    let most = config.acceleration_scaling;
    if chain.load().is_none() {
        return timed(most);
    }
    // Between grid points, and by smoothing the joints, it may get a bit more.
    let mut share = 0.995 * most;
    for _ in 0..20 {
        let trajectory = timed(share)?;
        let over = load_ratio(&trajectory, chain) / most;
        if over <= 1.0 {
            return Ok(trajectory);
        }
        share *= (0.995 / over).max(0.5);
    }
    Err(RoboticsError::PlanningError(
        "found no timing that is gentle enough for the load".to_string(),
    ))
}

/// [`parameterize_for_chain`], then check the trajectory against `scene`
/// with half its padding (straight motions between consecutive samples,
/// checked continuously). Corner blends leave the planner's collision-checked
/// segments, so when a check fails the blend deviation is halved and the
/// path re-timed; with no deviation the trajectory stops at each corner
/// and follows the waypoint segments exactly, so it is returned unchecked:
/// the waypoints must come from a planner that validated the segments.
/// If the jerk is limited, accelerations are lowered along with the
/// deviation, as the average then stays closer to the path.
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
    let smooth = chain.joints().iter().any(|j| j.max_jerk.is_finite());
    let mut deviation = config.max_deviation;
    let mut acceleration_scaling = config.acceleration_scaling;
    loop {
        let attempt = TimeParameterizationConfig {
            max_deviation: deviation,
            acceleration_scaling,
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
        if smooth {
            // At the corners it stops anyway.
            acceleration_scaling = match deviation > 0.0 {
                true => 0.75 * acceleration_scaling,
                false => config.acceleration_scaling,
            };
        }
    }
}

/// Largest ratio of |jerk| / limit: the change of the acceleration from one
/// sample to the next, from and to rest at the ends, over the time between.
pub fn jerk_ratio(trajectory: &JointTrajectory, max_jerk: &[f64]) -> f64 {
    let mut worst: f64 = 0.0;
    let (times, all) = (&trajectory.times, &trajectory.accelerations);
    let mut check = |new: &[f64], old: Option<&[f64]>, dt: f64| {
        for (j, limit) in max_jerk.iter().enumerate() {
            let change = new[j] - old.map_or(0.0, |old| old[j]);
            worst = worst.max(change.abs() / dt / limit);
        }
    };
    for k in 1..times.len() {
        let dt = times[k] - times[k - 1];
        check(&all[k], Some(&all[k - 1]), dt);
        if k == 1 {
            check(&all[0], None, dt);
        }
        if k + 1 == times.len() {
            check(&all[k], None, dt);
        }
    }
    worst
}

/// Largest ratio of the acceleration of what the arm
/// [carries](KinematicChain::set_load) to its limit, 0 without a load.
pub fn load_ratio(trajectory: &JointTrajectory, chain: &KinematicChain) -> f64 {
    let Some(load) = chain.load() else {
        return 0.0;
    };
    let motion = trajectory.velocities.iter().zip(&trajectory.accelerations);
    let all = trajectory.positions.iter().zip(motion);
    let each = all.map(|(q, (v, a))| {
        let felt = Felt::new(chain, load, q, v);
        (felt.swing + felt.speed(a)).norm() / load.acceleration
    });
    each.fold(0.0, f64::max)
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
    fn does_not_stall_on_a_path_shorter_than_a_step() {
        let config = TimeParameterizationConfig::default();
        for far in [1e-6, 1e-4, 1e-3, 0.1 * config.path_step] {
            // There, and there with a stop on the way, as it turns back.
            let there = vec![vec![0.0, 1.0], vec![far, 1.0]];
            let back = vec![vec![0.0, 1.0], vec![far, 1.0], vec![0.0, 1.0]];
            // As fast as with half of the way speeding up, and half slowing down.
            let best = 2.0 * (far / 2.0_f64).sqrt();
            for (way, times) in [(there, 1.0), (back, 2.0)] {
                let time = parameterize(&way, &[1.0; 2], &[2.0; 2], &config).unwrap();
                let took = time.times[time.len() - 1];
                assert!(took > 0.99 * times * best, "{far}: {took} s");
                assert!(took < 1.2 * times * best, "{far}: {took} s");
                assert_eq!(time.positions[time.len() - 1], way[way.len() - 1]);
            }
        }
    }

    #[test]
    fn does_not_stall_before_a_short_last_segment() {
        let waypoints = [
            [
                14.345534735191848,
                9.218432017411509,
                -0.010901584393391062,
                0.0,
                -1.35,
                2.6,
                0.0,
                0.3,
                0.0,
            ],
            [
                14.825969911495104,
                9.752588663016484,
                0.7180477352997038,
                -1.709682821944403,
                0.3674800557767133,
                1.7088720824405204,
                0.17370165800375006,
                -0.5154861820345026,
                1.4091578535469362,
            ],
            [
                14.826199003345442,
                9.752583487912764,
                0.7183395827947648,
                -1.7098592871243488,
                0.36760929894033834,
                1.7087681964692623,
                0.17387535099046586,
                -0.5153518630317865,
                1.4092273649161924,
            ],
        ];
        let v = [0.3, 0.3, 0.6, 2.0, 2.0, 2.5, 3.0, 3.0, 3.0];
        let a = v.map(|v| 2.0 * v);
        // The first two alone take 2.3 s.
        for last in [1.0, 0.1, 0.3, 3.0, 10.0] {
            let mut way = waypoints.map(|w| w.to_vec());
            for k in 0..9 {
                way[2][k] = way[1][k] + last * (waypoints[2][k] - waypoints[1][k]);
            }
            for max_deviation in [0.05, 0.02, 0.005] {
                let config = TimeParameterizationConfig {
                    max_deviation,
                    ..Default::default()
                };
                let timed = parameterize(&way, &v, &a, &config).unwrap();
                assert!(
                    timed.duration() < 3.0,
                    "{last} {max_deviation}: {}",
                    timed.duration()
                );
            }
        }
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

    fn check_smooth(points: &[Vec<f64>], v: &[f64], a: &[f64], j: &[f64], deviation: f64) -> f64 {
        let config = TimeParameterizationConfig {
            max_deviation: deviation,
            ..TimeParameterizationConfig::default()
        };
        let traj = parameterize_smooth(points, v, a, j, &config).unwrap();
        let (vr, ar) = limit_ratios(&traj, v, a);
        let jr = jerk_ratio(&traj, j);
        assert!(vr <= 1.0 + 1e-6 && ar <= 1.005, "{vr} {ar}");
        assert!(jr <= 1.0 + 1e-6, "{jr}");
        assert_eq!(traj.positions[0], points[0]);
        assert_eq!(traj.positions.last(), points.last());
        // What it says about velocities and accelerations is what it does.
        for k in 1..traj.len() {
            let dt = traj.times[k] - traj.times[k - 1];
            assert!((dt - 0.01).abs() < 1e-9);
            for i in 0..v.len() {
                let mean = |of: &[Vec<f64>]| (of[k][i] + of[k - 1][i]) / 2.0 * dt;
                let moved = traj.positions[k][i] - traj.positions[k - 1][i];
                assert!((moved - mean(&traj.velocities)).abs() < 1e-4 * a[i]);
                let faster = traj.velocities[k][i] - traj.velocities[k - 1][i];
                let off = (faster - mean(&traj.accelerations)).abs();
                // Accelerations that jump within a sample count half too much.
                let most = (2.1 * j[i] * dt).min(1.1 * a[i]) * dt + 1e-6;
                assert!(off < most, "{k} of {}: {off} {most}", traj.len());
            }
        }
        traj.duration()
    }

    #[test]
    fn smooth_line_is_near_the_optimum() {
        let line = |to: f64| vec![vec![0.0], vec![to]];
        // Only the jerk matters: (32 d / j)^(1/3).
        let time = check_smooth(&line(0.5), &[10.0], &[100.0], &[16.0], 0.05);
        assert!((1.0..1.05).contains(&time), "{time}");
        // Acceleration and speed reach their limits: d / v + v / a + a / j.
        let time = check_smooth(&line(4.0), &[1.0], &[2.0], &[10.0], 0.05);
        assert!((4.69..4.75).contains(&time), "{time}");
        // Practically no limit.
        let time = check_smooth(&line(4.0), &[1.0], &[2.0], &[1e6], 0.05);
        assert!((4.5..4.52).contains(&time), "{time}");
    }

    #[test]
    fn smooth_path_keeps_its_limits() {
        let (v, a, j) = ([1.0, 0.5], [2.0, 1.0], [8.0, 20.0]);
        let blended = check_smooth(&square(), &v, &a, &j, 0.05);
        let rough = parameterize(&square(), &v, &a, &TimeParameterizationConfig::default());
        let rough = rough.unwrap().duration();
        assert!(
            blended > rough && blended < rough + 1.0,
            "{rough} {blended}"
        );
        assert!(blended < check_smooth(&square(), &v, &a, &j, 0.0));
        let nowhere = [vec![0.3, 0.1], vec![0.3, 0.1]];
        let config = TimeParameterizationConfig::default();
        let none = parameterize_smooth(&nowhere, &v, &a, &j, &config).unwrap();
        assert_eq!(none.len(), 1);
        assert!(parameterize_smooth(&square(), &v, &a, &[1.0, 0.0], &config).is_err());
        assert!(parameterize_smooth(&square(), &v, &a, &[1.0], &config).is_err());
    }

    #[test]
    fn stops_keep_a_smooth_path_on_its_lines() {
        let config = TimeParameterizationConfig {
            max_deviation: 0.0,
            ..TimeParameterizationConfig::default()
        };
        let limits = [1.0, 1.0];
        let traj = parameterize_smooth(&square(), &limits, &limits, &[5.0, 5.0], &config).unwrap();
        for q in &traj.positions {
            let off = [q[1].abs(), (q[0] - 1.0).abs(), (q[1] - 1.0).abs()];
            assert!(off.iter().any(|d| *d < 1e-9), "{q:?}");
        }
        for corner in square() {
            assert!(traj.positions.contains(&corner));
        }
        assert!(traj
            .times
            .windows(2)
            .all(|t| (t[1] - t[0] - 0.01).abs() < 1e-9));
    }
}
