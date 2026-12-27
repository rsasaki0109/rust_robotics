//! Planning with constraints on the tool along the whole motion, such as
//! carrying a cup without tilting it.
//!
//! Motions that keep a [`ToolConstraint`] fill a thin part of joint space, or
//! none of its volume at all, so random samples hardly ever fall into it.
//! [`ConstrainedRrtConnect`] therefore pulls every step of the search back to
//! where the constraints hold, by Newton steps on the Jacobian, as CBiRRT
//! does (Berenson et al., 2009). Between the states found this way the
//! straight joint-space motions are checked too, as continuously as for
//! collisions.

use std::time::Duration;

use nalgebra::{DMatrix, DVector, Isometry3, UnitQuaternion, Vector3, Vector6};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::collision::PlanningScene;
use crate::explain::{broken, listed, state_problems};
use crate::ik::IkConfig;
use crate::planner::{ik_goals, lerp, max_norm, path_length, Deadline, Gain, PlanStats, Tree};
use crate::robot_model::Frame;
use crate::time_parameterization::{
    parameterize_checked, JointTrajectory, TimeParameterizationConfig,
};

/// Between two checked states a constraint may be exceeded by no more than
/// this fraction of its tolerance.
const OVERSHOOT: f64 = 0.02;
/// Projection aims for this fraction of the tolerance, so that the straight
/// motions between projected states stay within all of it.
const INSIDE: f64 = 0.8;
/// Inverse kinematics solutions tried directly before searching.
const FIRST_GOALS: usize = 4;
/// Largest joint step of the projection (norm) \[rad\].
const PROJECTION_STEP: f64 = 0.3;

/// What the tool has to keep to during the whole motion, in the base frame.
#[derive(Debug, Clone, PartialEq)]
pub enum ToolConstraint {
    /// An axis of the tool points in a direction, give or take an angle; the
    /// tool may turn about that axis. Keeps a cup upright.
    Axis {
        /// In the tool frame.
        axis: Vector3<f64>,
        direction: Vector3<f64>,
        /// \[rad\]
        tolerance: f64,
    },
    /// The tool keeps an orientation, give or take a turn by this angle about
    /// any axis \[rad\].
    Orientation {
        target: UnitQuaternion<f64>,
        tolerance: f64,
    },
    /// The tool centre point stays in a box. Infinite extents leave a
    /// direction free, so a thin box is a plane or a line.
    Position {
        centre: Isometry3<f64>,
        half_extents: Vector3<f64>,
    },
}

/// One quantity that must not exceed its tolerance.
pub(crate) struct Bound {
    pub value: f64,
    pub tolerance: f64,
    /// Change of `value` with the tool's motion `[v; w]`.
    pub gradient: Vector6<f64>,
}

/// Memory for looking at one state after the other.
#[derive(Default)]
struct Workspace {
    frames: Vec<Frame>,
    bounds: Vec<Bound>,
    columns: Vec<Vector6<f64>>,
}

impl ToolConstraint {
    /// Hold the tool as it is at `pose` with respect to gravity: whatever
    /// pointed up stays up within `tolerance` \[rad\].
    pub fn keep_upright(pose: &Isometry3<f64>, tolerance: f64) -> Self {
        Self::Axis {
            axis: pose.rotation.inverse() * Vector3::z(),
            direction: Vector3::z(),
            tolerance,
        }
    }

    pub(crate) fn validate(&self) -> RoboticsResult<()> {
        let fine = |tolerance: f64| tolerance > 0.0 && !tolerance.is_nan();
        let unit = |v: &Vector3<f64>| (v.norm() - 1.0).abs() < 1e-6;
        let ok = match self {
            Self::Axis {
                axis,
                direction,
                tolerance,
            } => unit(axis) && unit(direction) && fine(*tolerance),
            Self::Orientation { tolerance, .. } => fine(*tolerance),
            Self::Position { half_extents, .. } => half_extents.iter().all(|&h| fine(h)),
        };
        if ok {
            Ok(())
        } else {
            Err(RoboticsError::InvalidParameter(format!(
                "constraints need unit axes and positive tolerances: {self:?}"
            )))
        }
    }

    pub(crate) fn add_bounds(&self, pose: &Isometry3<f64>, bounds: &mut Vec<Bound>) {
        let turning = |w: Vector3<f64>| Vector6::new(0.0, 0.0, 0.0, w.x, w.y, w.z);
        match self {
            Self::Axis {
                axis,
                direction,
                tolerance,
            } => {
                let now = pose.rotation * axis;
                let cross = now.cross(direction);
                let value = cross.norm().atan2(now.dot(direction));
                // Turning about it brings the axis nearer. Pointing the
                // opposite way, any axis at right angles will do.
                let about = cross
                    .try_normalize(1e-9)
                    .unwrap_or_else(|| any_normal(&now));
                bounds.push(Bound {
                    value,
                    tolerance: *tolerance,
                    gradient: turning(-about),
                });
            }
            Self::Orientation { target, tolerance } => {
                let left = (target * pose.rotation.inverse()).scaled_axis();
                let value = left.norm();
                let about = left.try_normalize(1e-9).unwrap_or_else(Vector3::zeros);
                bounds.push(Bound {
                    value,
                    tolerance: *tolerance,
                    gradient: turning(-about),
                });
            }
            Self::Position {
                centre,
                half_extents,
            } => {
                let p = centre.rotation.inverse()
                    * (pose.translation.vector - centre.translation.vector);
                let limited = (0..3).filter(|&i| half_extents[i].is_finite());
                bounds.extend(limited.map(|i| {
                    let axis = centre.rotation * Vector3::ith(i, p[i].signum());
                    Bound {
                        value: p[i].abs(),
                        tolerance: half_extents[i],
                        gradient: Vector6::new(axis.x, axis.y, axis.z, 0.0, 0.0, 0.0),
                    }
                }));
            }
        }
    }

    /// The same with this share of the tolerance.
    pub(crate) fn tightened(&self, share: f64) -> Self {
        let mut tight = self.clone();
        match &mut tight {
            Self::Axis { tolerance, .. } | Self::Orientation { tolerance, .. } => {
                *tolerance *= share;
            }
            Self::Position { half_extents, .. } => *half_extents *= share,
        }
        tight
    }

    /// Whether it lets the tool do as it likes.
    pub(crate) fn is_free(&self) -> bool {
        match self {
            Self::Axis { tolerance, .. } | Self::Orientation { tolerance, .. } => {
                *tolerance >= std::f64::consts::PI
            }
            Self::Position { half_extents, .. } => half_extents.iter().all(|h| h.is_infinite()),
        }
    }

    /// Whether it still means what it says: an axis that may be at right angles
    /// to its direction, or a box as large as an arm, does not.
    pub(crate) fn says_something(&self) -> bool {
        match self {
            Self::Axis { tolerance, .. } | Self::Orientation { tolerance, .. } => {
                *tolerance <= 0.5 * std::f64::consts::PI
            }
            Self::Position { half_extents, .. } => half_extents.iter().any(|&h| h < 1.0),
        }
    }

    /// The whole angle that the tool is off at `pose` \[rad\], or its distance to
    /// the box \[m\].
    pub(crate) fn off(&self, pose: &Isometry3<f64>) -> f64 {
        let mut bounds = Vec::new();
        self.add_bounds(pose, &mut bounds);
        match self {
            Self::Axis { .. } | Self::Orientation { .. } => bounds[0].value,
            Self::Position { .. } => {
                let each = bounds.iter().map(|b| (b.value - b.tolerance).max(0.0));
                each.map(|v| v * v).sum::<f64>().sqrt()
            }
        }
    }

    /// The same with the tolerance needed at `pose`, and some more.
    pub(crate) fn wide_enough(&self, pose: &Isometry3<f64>) -> Self {
        let more = |value: f64, unit: f64| (1.05 * value / unit).ceil() * unit;
        let off = self.off(pose);
        let mut wide = self.clone();
        match &mut wide {
            Self::Axis { tolerance, .. } | Self::Orientation { tolerance, .. } => {
                *tolerance = tolerance.max(more(off, 1f64.to_radians()));
            }
            Self::Position {
                centre,
                half_extents,
            } => {
                let p = centre.inverse() * nalgebra::Point3::from(pose.translation.vector);
                for (half, v) in half_extents.iter_mut().zip(p.iter()) {
                    if v.abs() > *half {
                        *half = more(v.abs(), 1e-3);
                    }
                }
            }
        }
        wide
    }

    /// The pose nearest to `pose` that keeps this, with some room to spare.
    pub(crate) fn pull(&self, pose: &Isometry3<f64>) -> Isometry3<f64> {
        if self.usage(pose) <= 1.0 {
            return *pose;
        }
        let mut bounds = Vec::new();
        self.add_bounds(pose, &mut bounds);
        let mut pulled = *pose;
        for bound in bounds {
            let moves = bound.gradient.fixed_rows::<3>(0).norm() > 0.0;
            // No further into a large box than it takes.
            let room = (1.0 - INSIDE) * bound.tolerance;
            let room = if moves { room.min(0.005) } else { room };
            let excess = bound.value - (bound.tolerance - room);
            if excess > 0.0 {
                let by = -excess * bound.gradient;
                pulled.translation.vector += by.fixed_rows::<3>(0);
                let turn = UnitQuaternion::new(by.fixed_rows::<3>(3).into_owned());
                pulled.rotation = turn * pulled.rotation;
            }
        }
        pulled
    }

    /// Boxes that are only wider along one axis, out of those that this one is
    /// wider along than `other`.
    pub(crate) fn one_by_one(&self, other: &Self) -> Vec<Self> {
        let (
            Self::Position {
                centre,
                half_extents,
            },
            Self::Position {
                half_extents: before,
                ..
            },
        ) = (self, other)
        else {
            return Vec::new();
        };
        let wider = (0..3).filter(|&k| half_extents[k] > before[k]);
        let each = wider.map(|k| {
            let mut one = *before;
            one[k] = half_extents[k];
            Self::Position {
                centre: *centre,
                half_extents: one,
            }
        });
        each.collect()
    }

    /// This one, but where `other` differs only by a larger tolerance, with that.
    pub(crate) fn or_looser(&self, other: &Self) -> Self {
        let mut both = self.clone();
        match (&mut both, other) {
            (
                Self::Axis {
                    axis,
                    direction,
                    tolerance,
                },
                Self::Axis {
                    axis: a,
                    direction: d,
                    tolerance: t,
                },
            ) if axis == a && direction == d => *tolerance = tolerance.max(*t),
            (
                Self::Orientation { target, tolerance },
                Self::Orientation {
                    target: o,
                    tolerance: t,
                },
            ) if target == o => *tolerance = tolerance.max(*t),
            (
                Self::Position {
                    centre,
                    half_extents,
                },
                Self::Position {
                    centre: c,
                    half_extents: h,
                },
            ) if centre == c => *half_extents = half_extents.sup(h),
            _ => {}
        }
        both
    }

    /// How much of the tolerance the tool uses at `pose`: up to 1 the
    /// constraint holds.
    pub fn usage(&self, pose: &Isometry3<f64>) -> f64 {
        let mut bounds = Vec::new();
        self.add_bounds(pose, &mut bounds);
        let used = bounds.iter().map(|b| b.value / b.tolerance);
        used.fold(0.0, f64::max)
    }
}

fn any_normal(v: &Vector3<f64>) -> Vector3<f64> {
    let other = if v.x.abs() < 0.9 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    v.cross(&other).normalize()
}

/// Parameters of [`ConstrainedRrtConnect`].
#[derive(Debug, Clone, PartialEq)]
pub struct ConstrainedRrtConnectConfig {
    /// Distance between projected states, max-norm over joints \[rad\].
    pub step: f64,
    /// Samples before giving up.
    pub max_iterations: usize,
    /// States of both trees before giving up.
    pub max_nodes: usize,
    /// Newton steps to get back to the constraints.
    pub projection_iterations: usize,
    /// Random shortcut attempts on the solution, at most: they end when they
    /// no longer make it notably shorter.
    pub shortcut_iterations: usize,
    /// Time for one plan, as in
    /// [`RrtConnectConfig`](crate::RrtConnectConfig::max_time).
    pub max_time: Option<Duration>,
    pub seed: u64,
}

impl Default for ConstrainedRrtConnectConfig {
    fn default() -> Self {
        Self {
            step: 0.15,
            max_iterations: 5_000,
            max_nodes: 50_000,
            projection_iterations: 20,
            shortcut_iterations: 100,
            max_time: None,
            seed: 0,
        }
    }
}

/// RRT-Connect among the motions that keep the constraints.
#[derive(Clone)]
pub struct ConstrainedRrtConnect<'a> {
    scene: &'a PlanningScene,
    constraints: Vec<ToolConstraint>,
    pub(crate) config: ConstrainedRrtConnectConfig,
    /// Per joint, bounds on how far one unit of it moves the tool centre
    /// point \[m\] and turns the tool \[rad\].
    levers: Vec<(f64, f64)>,
}

impl<'a> ConstrainedRrtConnect<'a> {
    pub fn new(
        scene: &'a PlanningScene,
        constraints: Vec<ToolConstraint>,
        config: ConstrainedRrtConnectConfig,
    ) -> RoboticsResult<Self> {
        for constraint in &constraints {
            constraint.validate()?;
        }
        if !(config.step > 0.0 && config.max_iterations > 0 && config.projection_iterations > 0) {
            return Err(RoboticsError::InvalidParameter(
                "step, max_iterations and projection_iterations must be positive".to_string(),
            ));
        }
        let chain = scene.chain();
        let reach = chain.tool_offset().translation.vector.norm();
        let levers = chain
            .motion_levers(chain.link_names().len() - 1, reach)
            .into_iter()
            .zip(chain.joints())
            .map(|(lever, joint)| (lever, if joint.prismatic { 0.0 } else { 1.0 }))
            .collect();
        Ok(Self {
            scene,
            constraints,
            config,
            levers,
        })
    }

    /// The bounds at `q`, in `space`. Returns the pose of the tool.
    fn bounds(&self, q: &[f64], space: &mut Workspace) -> Isometry3<f64> {
        let chain = self.scene.chain();
        chain.frames(q, &mut space.frames);
        let pose = chain.tool_pose(&space.frames);
        space.bounds.clear();
        for constraint in &self.constraints {
            constraint.add_bounds(&pose, &mut space.bounds);
        }
        pose
    }

    /// The largest share of any tolerance used at `q`; up to 1 all
    /// constraints hold.
    pub fn usage(&self, q: &[f64]) -> f64 {
        let pose = self.scene.chain().forward_kinematics(q);
        let each = self.constraints.iter();
        each.map(|c| c.usage(&pose)).fold(0.0, f64::max)
    }

    /// Whether `q` keeps the constraints and the joint limits and touches
    /// nothing.
    pub fn is_state_valid(&self, q: &[f64]) -> bool {
        self.usage(q) <= 1.0 && self.scene.is_state_valid(q)
    }

    /// Whether the straight joint-space motion keeps the constraints, up to
    /// 2 % of their tolerances, and touches nothing. It is checked without
    /// gaps: from each state on only as far as the tool cannot move out.
    pub fn is_motion_valid(&self, a: &[f64], b: &[f64]) -> bool {
        self.keeps_constraints(a, b) && self.scene.is_motion_valid(a, b)
    }

    pub(crate) fn keeps_constraints(&self, a: &[f64], b: &[f64]) -> bool {
        // Upper bounds on how far the tool moves and turns on the way.
        let (mut far, mut turn) = (0.0, 0.0);
        for ((x, y), lever) in a.iter().zip(b).zip(&self.levers) {
            far += lever.0 * (y - x).abs();
            turn += lever.1 * (y - x).abs();
        }
        let mut space = Workspace::default();
        let mut q = a.to_vec();
        let mut t = 0.0;
        loop {
            self.bounds(&q, &mut space);
            let mut advance = f64::INFINITY;
            for bound in &space.bounds {
                let slack = bound.tolerance - bound.value;
                if slack < 0.0 {
                    return false;
                }
                let moves = bound.gradient.fixed_rows::<3>(0).norm() > 0.0;
                let travel = if moves { far } else { turn };
                advance = advance.min((slack + OVERSHOOT * bound.tolerance) / travel.max(1e-12));
            }
            if t >= 1.0 {
                return true;
            }
            t = (t + advance).min(1.0);
            for (v, (x, y)) in q.iter_mut().zip(a.iter().zip(b)) {
                *v = x + t * (y - x);
            }
        }
    }

    /// What a small motion from `q` has to do for the constraints that do not
    /// hold there with room to spare: rows, and the least that the motion times
    /// each of them has to be.
    pub(crate) fn rows_inside(&self, q: &[f64]) -> Vec<(DVector<f64>, f64)> {
        let mut space = Workspace::default();
        self.bounds(q, &mut space);
        let excess = |b: &Bound| b.value - INSIDE * b.tolerance;
        space.bounds.retain(|b| excess(b) > 0.1 * b.tolerance);
        if space.bounds.is_empty() {
            return Vec::new();
        }
        let jacobian = self.scene.chain().jacobian(q);
        let rows = space.bounds.iter();
        rows.map(|b| (-jacobian.tr_mul(&b.gradient), excess(b)))
            .collect()
    }

    /// The nearest state found from `q` that keeps the constraints, with some
    /// room to spare, and the joint limits. Collisions are not looked at.
    pub fn project(&self, q: &[f64]) -> Option<Vec<f64>> {
        let chain = self.scene.chain();
        let mut q = q.to_vec();
        chain.clamp_to_limits(&mut q);
        let mut space = Workspace::default();
        let mut dq = vec![0.0; chain.dof()];
        for _ in 0..=self.config.projection_iterations {
            let tip = self.bounds(&q, &mut space).translation.vector;
            let excess = |b: &Bound| b.value - INSIDE * b.tolerance;
            space.bounds.retain(|b| excess(b) > 1e-3 * b.tolerance);
            if space.bounds.is_empty() {
                return Some(q);
            }
            // How each joint changes each bound that is not met.
            let count = space.bounds.len();
            let mut jacobian = Vec::with_capacity(count * chain.dof());
            chain.jacobian_columns(&space.frames, tip, &mut space.columns);
            for column in &space.columns {
                jacobian.extend(space.bounds.iter().map(|b| b.gradient.dot(column)));
            }
            let left = space.bounds.iter().map(excess);
            let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
            let solved: Vec<f64> = if count == 1 {
                let damped = dot(&jacobian, &jacobian) + 1e-6;
                left.map(|e| e / damped).collect()
            } else {
                let mut damped = DMatrix::identity(count, count) * 1e-6;
                for column in jacobian.chunks_exact(count) {
                    for (i, x) in column.iter().enumerate() {
                        for (k, y) in column.iter().enumerate() {
                            damped[(i, k)] += x * y;
                        }
                    }
                }
                let left = DVector::from_iterator(count, left);
                damped.cholesky()?.solve(&left).iter().copied().collect()
            };
            for (d, column) in dq.iter_mut().zip(jacobian.chunks_exact(count)) {
                *d = -dot(column, &solved);
            }
            let norm = dot(&dq, &dq).sqrt();
            if norm > PROJECTION_STEP {
                dq.iter_mut().for_each(|d| *d *= PROJECTION_STEP / norm);
            }
            for (v, d) in q.iter_mut().zip(dq.iter()) {
                *v += d;
            }
            chain.clamp_to_limits(&mut q);
        }
        None
    }

    /// One step from `from` towards `target`; true once it is there.
    fn step(&self, from: &[f64], target: &[f64]) -> Option<(Vec<f64>, bool)> {
        let away = max_norm(from, target);
        if away <= self.config.step {
            return self
                .is_motion_valid(from, target)
                .then(|| (target.to_vec(), true));
        }
        let q = self.project(&lerp(from, target, self.config.step / away))?;
        let progress = max_norm(&q, target) < away - 0.05 * self.config.step;
        let jump = max_norm(&q, from) > 2.0 * self.config.step;
        (progress && !jump && self.is_motion_valid(from, &q)).then_some((q, false))
    }

    /// Grow `tree` towards `target` as far as it gets. Returns the last state
    /// and whether it is the target.
    fn connect(&self, tree: &mut Tree, target: &[f64]) -> (usize, bool) {
        let mut at = tree.nearest(target);
        while tree.len() < self.config.max_nodes {
            let Some((q, there)) = self.step(tree.node(at), target) else {
                break;
            };
            at = tree.push(q, at);
            if there {
                return (at, true);
            }
        }
        (at, false)
    }

    /// Plan from `start` to `goal`, both of which must keep the constraints.
    /// Returns waypoints including both ends; the straight motions between
    /// them are valid.
    pub fn plan(&self, start: &[f64], goal: &[f64]) -> RoboticsResult<(Vec<Vec<f64>>, PlanStats)> {
        self.plan_to_any(start, &[goal.to_vec()])
    }

    /// [`plan`](Self::plan) to whichever of `goals` is reached first; those
    /// listed first are tried first. Constraints can cut joint space into
    /// parts, so that not every goal can be reached from `start`.
    pub fn plan_to_any(
        &self,
        start: &[f64],
        goals: &[Vec<f64>],
    ) -> RoboticsResult<(Vec<Vec<f64>>, PlanStats)> {
        self.plan_until(start, goals, Deadline::after(self.config.max_time))
    }

    fn plan_until(
        &self,
        start: &[f64],
        goals: &[Vec<f64>],
        deadline: Deadline,
    ) -> RoboticsResult<(Vec<Vec<f64>>, PlanStats)> {
        let dof = self.scene.chain().dof();
        if goals.is_empty() || start.len() != dof || goals.iter().any(|g| g.len() != dof) {
            return Err(RoboticsError::InvalidParameter(format!(
                "start and at least one goal need {dof} values"
            )));
        }
        let goal_states = goals.iter().map(|g| (&g[..], "goal"));
        for (q, name) in std::iter::once((start, "start")).chain(goal_states) {
            let broken = broken(&self.constraints, &self.scene.chain().forward_kinematics(q));
            if !broken.is_empty() {
                return Err(RoboticsError::PlanningError(format!(
                    "{name} state breaks a constraint: {}",
                    listed(broken)
                )));
            }
            if !self.scene.is_state_valid(q) {
                return Err(RoboticsError::PlanningError(format!(
                    "{name} state is invalid: {}",
                    state_problems(self.scene, q)
                )));
            }
        }
        let mut stats = PlanStats::default();
        let raw = match goals.iter().find_map(|goal| self.follow(start, goal)) {
            Some(path) => path,
            None => self.grow(start, goals, &mut stats, deadline)?,
        };
        Ok(self.finish(raw, stats, deadline))
    }

    fn finish(
        &self,
        raw: Vec<Vec<f64>>,
        mut stats: PlanStats,
        deadline: Deadline,
    ) -> (Vec<Vec<f64>>, PlanStats) {
        stats.raw_waypoints = raw.len();
        stats.raw_length = path_length(&raw);
        let smoothed = self.shortcut(raw, deadline);
        stats.smoothed_length = path_length(&smoothed);
        (smoothed, stats)
    }

    /// The way from `a` to `b` without a search, if it is free.
    fn follow(&self, a: &[f64], b: &[f64]) -> Option<Vec<Vec<f64>>> {
        if self.is_motion_valid(a, b) {
            return Some(vec![a.to_vec(), b.to_vec()]);
        }
        let mut path = vec![a.to_vec()];
        loop {
            let (q, there) = self.step(path.last()?, b)?;
            path.push(q);
            if there {
                return Some(path);
            }
        }
    }

    fn grow(
        &self,
        start: &[f64],
        goals: &[Vec<f64>],
        stats: &mut PlanStats,
        deadline: Deadline,
    ) -> RoboticsResult<Vec<Vec<f64>>> {
        let mut rng = StdRng::seed_from_u64(self.config.seed);
        let mut trees = [Tree::new(start.to_vec()), Tree::with_roots(goals.to_vec())];
        let mut from_start = true;
        for iteration in 0..self.config.max_iterations {
            if deadline.is_over() {
                break;
            }
            stats.iterations = iteration + 1;
            let sample = self.scene.chain().random_state(&mut rng);
            let [a, b] = &mut trees;
            let (reached, _) = self.connect(a, &sample);
            let meeting = a.node(reached).to_vec();
            let (other, met) = self.connect(b, &meeting);
            stats.tree_nodes = a.len() + b.len();
            if met {
                let mut path = a.path_to_root(reached);
                path.reverse();
                // The meeting point ends the one and starts the other.
                path.extend(b.path_to_root(other).into_iter().skip(1));
                if !from_start {
                    path.reverse();
                }
                return Ok(path);
            }
            if stats.tree_nodes >= self.config.max_nodes {
                break;
            }
            trees.swap(0, 1);
            from_start = !from_start;
        }
        Err(RoboticsError::PlanningError(format!(
            "no path that keeps the constraints found in {} iterations, {} states",
            stats.iterations, stats.tree_nodes
        )))
    }

    /// Replace stretches between random waypoints by the direct way along the
    /// constraints where that is shorter, then drop waypoints not needed.
    fn shortcut(&self, mut path: Vec<Vec<f64>>, deadline: Deadline) -> Vec<Vec<f64>> {
        let mut rng = StdRng::seed_from_u64(self.config.seed ^ 0x5eed);
        let mut gain = Gain::new(&path);
        for _ in 0..self.config.shortcut_iterations {
            if path.len() < 3 || deadline.is_over() || !gain.goes_on(&path) {
                break;
            }
            let (i, j) = (
                rng.random_range(0..path.len()),
                rng.random_range(0..path.len()),
            );
            let (i, j) = (i.min(j), i.max(j));
            if j < i + 2 {
                continue;
            }
            let Some(direct) = self.follow(&path[i], &path[j]) else {
                continue;
            };
            if path_length(&direct) < path_length(&path[i..=j]) - 1e-9 {
                path.splice(i..=j, direct);
            }
        }
        let mut k = 0;
        while k + 2 < path.len() && !deadline.is_over() {
            if self.is_motion_valid(&path[k], &path[k + 2]) {
                path.remove(k + 1);
            } else {
                k += 1;
            }
        }
        path
    }

    /// Plan to a tool pose, which must keep the constraints itself. Takes
    /// whichever solution of the inverse kinematics is reached first, trying
    /// the direct ways to the ones nearest to `start` first. As not all of
    /// them may be within reach, `goal_candidates` should be generous.
    pub fn plan_to_pose(
        &self,
        start: &[f64],
        target: &Isometry3<f64>,
        ik: &IkConfig,
        goal_candidates: usize,
    ) -> RoboticsResult<(Vec<Vec<f64>>, PlanStats)> {
        let deadline = Deadline::after(self.config.max_time);
        if !self.is_state_valid(start) {
            return self.plan_to_any(start, &[start.to_vec()]);
        }
        // Most often one of the first solutions can be reached directly.
        let some = FIRST_GOALS.min(goal_candidates.max(1));
        let mut goals = self.goals(start, target, ik, 0..some, |q| self.is_state_valid(q));
        if let Some(path) = goals.iter().find_map(|goal| self.follow(start, goal)) {
            return Ok(self.finish(path, PlanStats::default(), deadline));
        }
        let more = some..goal_candidates.max(some);
        goals.extend(self.goals(start, target, ik, more, |q| self.is_state_valid(q)));
        let mut different: Vec<Vec<f64>> = Vec::new();
        for goal in goals {
            if different.iter().all(|g| max_norm(g, &goal) > 1e-3) {
                different.push(goal);
            }
        }
        if different.is_empty() {
            return Err(RoboticsError::PlanningError(
                "no valid IK solution for the target keeps the constraints; `explain` says why"
                    .to_string(),
            ));
        }
        self.plan_until(start, &different, deadline)
    }

    /// States with the tool at `target`, from the IK seeds numbered `candidates`.
    /// `valid` is to say whether they keep the constraints, too.
    pub(crate) fn goals(
        &self,
        start: &[f64],
        target: &Isometry3<f64>,
        ik: &IkConfig,
        candidates: std::ops::Range<usize>,
        valid: impl Fn(&[f64]) -> bool,
    ) -> Vec<Vec<f64>> {
        let chain = self.scene.chain();
        let turns = |c: &ToolConstraint| !matches!(c, ToolConstraint::Position { .. });
        if !ik.position_only || !self.constraints.iter().any(turns) {
            return ik_goals(chain, start, target, ik, candidates, valid);
        }
        // Such solutions have the tool turned in any way. From there it is brought
        // to one that is allowed, without leaving the place.
        let mut held = self.clone();
        held.constraints.push(ToolConstraint::Position {
            centre: Isometry3::from(target.translation),
            half_extents: Vector3::repeat(ik.position_tolerance.max(5e-4)),
        });
        held.config.projection_iterations = held.config.projection_iterations.max(100);
        let found = ik_goals(chain, start, target, ik, candidates, |_| true);
        let fine = |q: &Vec<f64>| self.usage(q) <= 1.0;
        let each = found.into_iter();
        let mut goals: Vec<_> = each
            .filter_map(|q| if fine(&q) { Some(q) } else { held.project(&q) })
            .collect();
        goals.retain(|q| valid(q));
        goals
    }

    /// Time the waypoints of [`plan`](Self::plan). Rounded corners leave its
    /// motions, so they are checked again, constraints included, and made
    /// smaller until they hold. Returns the trajectory and the largest
    /// deviation from the corners.
    pub fn parameterize(
        &self,
        waypoints: &[Vec<f64>],
        config: &TimeParameterizationConfig,
    ) -> RoboticsResult<(JointTrajectory, f64)> {
        let mut scene = self.scene.clone();
        scene.set_padding(self.scene.padding() / 2.0);
        parameterize_checked(self.scene.chain(), waypoints, config, |path| {
            path.windows(2)
                .all(|w| self.keeps_constraints(&w[0], &w[1]))
                && scene.is_path_valid(path)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::{Shape, WorldObject};
    use crate::robot_model::RobotModel;
    use crate::sample_robots::ARM6_URDF;
    use crate::time_parameterization::jerk_ratio;
    use nalgebra::Translation3;
    use std::f64::consts::PI;

    const DOWN: [f64; 6] = [-0.8, 0.5, 1.4, 0.0, PI - 1.9, 0.0];

    /// An arm by a table with a wall across it that has to be lifted over.
    fn scene() -> PlanningScene {
        let chain = RobotModel::from_urdf_str(ARM6_URDF)
            .unwrap()
            .chain("base_link", "tool0")
            .unwrap();
        let mut scene = PlanningScene::new(chain);
        let half_extents = Vector3::new(0.3, 0.02, 0.2);
        let at = Isometry3::translation(0.5, 0.0, 0.2);
        scene.add_object(WorldObject::new("wall", Shape::Box { half_extents }, at));
        scene.generate_collision_matrix(2_000, 0.95, 1);
        scene
    }

    fn all_kinds() -> Vec<ToolConstraint> {
        let centre = Isometry3::from_parts(
            Translation3::new(0.4, 0.1, 0.4),
            UnitQuaternion::from_euler_angles(0.3, 0.2, 0.1),
        );
        vec![
            ToolConstraint::Axis {
                axis: Vector3::x(),
                direction: Vector3::new(0.6, 0.0, 0.8),
                tolerance: 0.1,
            },
            ToolConstraint::Orientation {
                target: UnitQuaternion::from_euler_angles(0.5, 0.4, 0.3),
                tolerance: 0.2,
            },
            ToolConstraint::Position {
                centre,
                half_extents: Vector3::new(0.05, f64::INFINITY, 0.01),
            },
        ]
    }

    #[test]
    fn gradients_match_finite_differences() {
        let scene = scene();
        let chain = scene.chain();
        let q = [0.3, 0.5, 1.0, 0.2, 0.9, -0.4];
        let jacobian = chain.jacobian(&q);
        for constraint in all_kinds() {
            let at = |q: &[f64]| {
                let mut bounds = Vec::new();
                constraint.add_bounds(&chain.forward_kinematics(q), &mut bounds);
                bounds
            };
            let here = at(&q);
            for joint in 0..6 {
                let mut moved = q;
                moved[joint] += 1e-6;
                let there = at(&moved);
                for (a, b) in here.iter().zip(&there) {
                    let expected = (b.value - a.value) / 1e-6;
                    let got = a.gradient.dot(&jacobian.column(joint));
                    assert!((got - expected).abs() < 1e-4, "{constraint:?} {joint}");
                }
            }
        }
    }

    #[test]
    fn projects_onto_each_constraint() {
        let scene = scene();
        let mut rng = StdRng::seed_from_u64(5);
        for constraint in all_kinds() {
            let config = ConstrainedRrtConnectConfig::default();
            let planner = ConstrainedRrtConnect::new(&scene, vec![constraint], config).unwrap();
            let mut found = 0;
            for _ in 0..100 {
                let q = scene.chain().random_state(&mut rng);
                if let Some(p) = planner.project(&q) {
                    assert!(planner.usage(&p) <= 1.0 && scene.chain().within_limits(&p));
                    found += 1;
                }
            }
            assert!(found > 50, "{:?}: {found}", planner.constraints);
        }
    }

    #[test]
    fn carries_a_cup_over_a_wall_without_tilting_it() {
        let mut scene = scene();
        let jerk = vec![20.0; scene.chain().dof()];
        let mut goal = DOWN;
        goal[0] = 0.8;
        assert!(scene.is_state_valid(&DOWN), "{:?}", scene.contacts(&DOWN));
        assert!(!scene.is_motion_valid(&DOWN, &goal));
        let cup = ToolConstraint::keep_upright(&scene.chain().forward_kinematics(&DOWN), 0.05);
        for seed in 0..6 {
            if seed == 3 {
                scene.set_jerk_limits(&jerk).unwrap();
            }
            let config = ConstrainedRrtConnectConfig {
                seed,
                ..Default::default()
            };
            let planner = ConstrainedRrtConnect::new(&scene, vec![cup.clone()], config).unwrap();
            let (path, stats) = planner.plan(&DOWN, &goal).unwrap();
            assert_eq!(
                (&path[0][..], &path[path.len() - 1][..]),
                (&DOWN[..], &goal[..])
            );
            assert!(stats.smoothed_length <= stats.raw_length + 1e-9);
            let (trajectory, _) = planner
                .parameterize(&path, &TimeParameterizationConfig::default())
                .unwrap();
            assert_eq!(jerk_ratio(&trajectory, &jerk) <= 1.0 + 1e-6, seed >= 3);
            for w in trajectory.positions.windows(2) {
                for t in [0.0, 0.5, 1.0] {
                    let q = lerp(&w[0], &w[1], t);
                    assert!(
                        planner.usage(&q) <= 1.0 + OVERSHOOT,
                        "{}",
                        planner.usage(&q)
                    );
                    assert!(scene.min_distance(&q) > 0.0);
                }
            }
        }
    }

    #[test]
    fn stays_in_a_plane() {
        let scene = scene();
        let start = DOWN;
        let mut goal = DOWN;
        goal[0] = -1.8;
        let pose = scene.chain().forward_kinematics(&start);
        let plane = ToolConstraint::Position {
            centre: pose,
            half_extents: Vector3::new(f64::INFINITY, f64::INFINITY, 0.005),
        };
        let config = ConstrainedRrtConnectConfig::default();
        let planner = ConstrainedRrtConnect::new(&scene, vec![plane], config).unwrap();
        let (path, _) = planner.plan(&start, &goal).unwrap();
        for w in path.windows(2) {
            for k in 0..=20 {
                let q = lerp(&w[0], &w[1], f64::from(k) / 20.0);
                let z = scene.chain().forward_kinematics(&q).translation.z;
                assert!((z - pose.translation.z).abs() < 0.0052);
            }
        }
    }

    #[test]
    fn says_why_it_cannot() {
        let scene = scene();
        let config = ConstrainedRrtConnectConfig::default();
        let pose = scene.chain().forward_kinematics(&DOWN);
        let cup = |tolerance| ToolConstraint::keep_upright(&pose, tolerance);
        assert!(ConstrainedRrtConnect::new(&scene, vec![cup(0.0)], config.clone()).is_err());
        let planner = ConstrainedRrtConnect::new(&scene, vec![cup(0.05)], config).unwrap();
        let mut tilted = DOWN;
        tilted[4] += 0.3;
        let error = planner.plan(&DOWN, &tilted).unwrap_err().to_string();
        assert!(error.contains("goal state breaks"), "{error}");
    }
}
