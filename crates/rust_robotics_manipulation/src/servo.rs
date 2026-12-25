//! Moving the tool or the joints as told moment by moment, by a joystick, a
//! camera or another program, like MoveIt Servo.
//!
//! [`Servo::step`] takes one command per period and answers with the next
//! state for the motors. Velocities, accelerations and, if set, the jerk stay
//! within the limits of the chain. After each step the arm can still brake
//! without touching anything or leaving its joint limits: the whole way
//! to a stop is checked without gaps before a step is taken. So it slows down
//! ahead of an obstacle as late as it can and as early as it must.
//!
//! Where the way of the tool is blocked, it slides: it goes on as far as that
//! brings it further, along the obstacle or around it with the elbow, and
//! keeps its orientation, see [`ServoConfig::slide`].
//!
//! If the arm carries a [`Load`](crate::Load), that feels no more than it may,
//! when the arm brakes for an obstacle too.
//!
//! That nothing is touched holds for a scene that stays as it is. If something
//! new appears on the way, the arm brakes at once.

use std::collections::VecDeque;
use std::time::Duration;
use web_time::Instant;

use nalgebra::{DMatrix, DVector, Isometry3, Matrix3, Point3, Vector3, Vector6};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::collision::PlanningScene;
use crate::constrained::{Bound, ToolConstraint};
use crate::ik::pose_error;
use crate::load::Felt;
use crate::robot_model::KinematicChain;

/// Parameters of [`Servo`].
#[derive(Debug, Clone, PartialEq)]
pub struct ServoConfig {
    /// Time between two steps \[s\].
    pub period: f64,
    /// Most that the tool moves towards a [`ServoCommand::Pose`] \[m/s\].
    pub linear_speed: f64,
    /// Most that it turns towards one \[rad/s\].
    pub angular_speed: f64,
    /// Near a singularity some motions of the tool take large ones of the
    /// joints. Where the tool moves by less than this per joint motion of
    /// length 1 in a direction that a command needs, it stops, and it brakes in
    /// time before. Commands that lead out of there are followed.
    pub singular: f64,
    /// Whether the tool slides along what is in its way, and joints that are
    /// not needed get out of the way of obstacles and limits. It leaves the line
    /// that it was told to follow then, but does not move against the command, so
    /// it stops where only a way back would lead around something. Without this
    /// it stops at once. [`ServoCommand::Joints`] never slide.
    pub slide: bool,
    /// What the tool keeps to, whatever the command, such as not to tilt or to
    /// stay in a box. Steps are checked for it as for obstacles, up to where
    /// the arm would stop, and it slides along these limits too. If the tool
    /// is beyond one already, it only gets closer to it.
    pub constraints: Vec<ToolConstraint>,
    /// Longest search for a safe velocity in a step \[s\]. What could not be
    /// checked by then does not count as safe, so that the arm goes on slower
    /// or brakes. One distance between large meshes can take 1 ms, and a step
    /// is over by some of those later. Infinite by default, as what the arm does
    /// depends on the speed of the computer otherwise.
    pub time_limit: f64,
}

impl Default for ServoConfig {
    fn default() -> Self {
        Self {
            period: 0.01,
            linear_speed: 0.25,
            angular_speed: 1.0,
            singular: 0.01,
            slide: true,
            constraints: Vec::new(),
            time_limit: f64::INFINITY,
        }
    }
}

/// What to do next.
#[derive(Debug, Clone, PartialEq)]
pub enum ServoCommand {
    /// Come to rest.
    Stop,
    /// A velocity for each joint. Joints near a limit stop there, the others
    /// go on.
    Joints(Vec<f64>),
    /// Velocity of the tool centre point \[m/s\] and its rotation \[rad/s\]
    /// along the axes of the base.
    Twist {
        linear: Vector3<f64>,
        angular: Vector3<f64>,
    },
    /// The same along the axes of the tool.
    ToolTwist {
        linear: Vector3<f64>,
        angular: Vector3<f64>,
    },
    /// Move the tool to a pose in the base frame, which may change with each
    /// step, in a straight line as far as the joints allow.
    Pose(Isometry3<f64>),
}

/// How well a command is being followed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServoStatus {
    /// As far as speeds and accelerations allow.
    Following,
    /// Slower than asked for, or at rest, because of a singularity.
    Singular,
    /// Slower than asked for, or at rest, because of an obstacle, a joint
    /// limit or a constraint ahead.
    Blocked,
    /// Something touches the arm already, so it does not move.
    Touching,
    /// On another way than asked for, along an obstacle, a joint limit or a
    /// constraint.
    Sliding,
}

/// Next state for the motors.
#[derive(Debug, Clone, PartialEq)]
pub struct ServoStep {
    pub positions: Vec<f64>,
    pub velocities: Vec<f64>,
    pub accelerations: Vec<f64>,
    pub status: ServoStatus,
}

/// Follows [`ServoCommand`]s, see the [module](self).
#[derive(Debug, Clone)]
pub struct Servo {
    config: ServoConfig,
    /// The last states before smoothing, the newest last. What the motors get
    /// is their average, which keeps the limit on the jerk.
    states: VecDeque<(Vec<f64>, Vec<f64>)>,
    /// What the motors got last.
    sent: (Vec<f64>, Vec<f64>),
    /// The velocities with which the arm comes to rest if nothing better
    /// turns up, checked together with the last step.
    brake: VecDeque<Vec<f64>>,
    /// Where it was sent before that.
    before: Vec<f64>,
    /// Whether there was nothing safe but braking in the last step.
    stuck: bool,
}

/// Share by which speeds are varied in search of the fastest safe one.
const HALVINGS: usize = 5;

/// If this share of a command is in a direction that is blocked by a
/// singularity, all of it is.
const NEEDED: f64 = 0.1;

/// How much further than the padding the arm stays away from everything \[m\]:
/// the closer it may get, the longer the checks take.
pub(crate) const MARGIN: f64 = 1e-3;

/// While the arm is closer to something than that, it moves only so
/// far that it could stop within this \[rad or m\].
const ESCAPE: f64 = 0.01;

/// How far from the closest that it may get the arm slides along something
/// \[m\], for the errors of a slope that is taken for a straight one.
const BESIDE: f64 = 1e-3;

/// Sliding, the tool rather moves this much elsewhere \[m\] than turn by 1 rad.
const UPRIGHT: f64 = 30.0;

/// The same for turning less far than told.
const SHORT: f64 = 1.0;

/// Share of the tolerance of a constraint to slide along.
const INSIDE: f64 = 0.95;

/// Share of the acceleration that a load may feel to go for, as it changes
/// within a step.
pub(crate) const EASY: f64 = 0.9;

/// Share of that for going around a bend at a steady speed: the rest is for
/// braking there.
const BEND: f64 = 0.7;

/// Below this share of the speed asked for the arm counts as stopped, not as
/// sliding.
const CREEPING: f64 = 0.02;

/// How often it is looked at where the arm would go instead.
const CUTS: usize = 4;

/// Where to be after each period, and how fast.
pub(crate) type Path = [(Vec<f64>, Vec<f64>)];

/// What a velocity is for.
#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Stop,
    Joints,
    Tool,
    Path,
}

fn invalid(what: &str) -> RoboticsError {
    RoboticsError::InvalidParameter(what.to_string())
}

fn scaled(v: &[f64], by: f64) -> Vec<f64> {
    v.iter().map(|v| v * by).collect()
}

fn between(a: &[f64], b: &[f64], share: f64) -> Vec<f64> {
    let both = a.iter().zip(b);
    both.map(|(a, b)| a + (b - a) * share).collect()
}

/// The lowest and the highest `s` with `|a + s b| <= most`, if there is one.
/// Any, if `b` is nothing.
fn within(a: &Vector3<f64>, b: &Vector3<f64>, most: f64) -> Option<(f64, f64)> {
    let (square, along) = (b.norm_squared(), a.dot(b));
    let over = a.norm_squared() - most * most;
    if square < 1e-18 {
        return (over <= 0.0).then_some((f64::NEG_INFINITY, f64::INFINITY));
    }
    let root = along * along - square * over;
    (root >= 0.0).then(|| {
        let root = root.sqrt();
        ((-along - root) / square, (-along + root) / square)
    })
}

/// Where `q` gets in some time in which the velocity goes from `v` to `next`.
fn moved(q: &[f64], v: &[f64], next: &[f64], time: f64) -> Vec<f64> {
    let mean = v.iter().zip(next).map(|(a, b)| (a + b) / 2.0);
    q.iter().zip(mean).map(|(q, v)| q + v * time).collect()
}

/// The part of `v` that is within the limits on the velocity, in the same
/// direction.
fn limited(chain: &KinematicChain, v: &[f64]) -> Vec<f64> {
    let over = v.iter().zip(chain.joints());
    let over = over.map(|(v, j)| v.abs() / j.max_velocity);
    scaled(v, 1.0 / over.fold(1.0, f64::max))
}

impl Servo {
    /// Starts at rest at `q`.
    pub fn new(chain: &KinematicChain, q: &[f64], config: ServoConfig) -> RoboticsResult<Self> {
        let positive = |v: f64| v.is_finite() && v > 0.0;
        if !(positive(config.period)
            && positive(config.linear_speed)
            && positive(config.angular_speed)
            && positive(config.singular)
            && config.time_limit > 0.0)
        {
            return Err(invalid("servo parameters must be positive"));
        }
        for constraint in &config.constraints {
            constraint.validate()?;
        }
        if q.len() != chain.dof() || !chain.within_limits(q) {
            return Err(invalid("the servo has to start within the joint limits"));
        }
        // The change of an average of n is that of the ends over n.
        let steps = chain.joints().iter().map(|j| {
            let steps = 2.0 * j.max_acceleration / (j.max_jerk * config.period);
            (steps - 1e-9).ceil().max(1.0) as usize
        });
        let steps = steps.max().unwrap_or(1);
        let rest = (q.to_vec(), vec![0.0; q.len()]);
        Ok(Self {
            config,
            states: std::iter::repeat(rest.clone()).take(steps).collect(),
            sent: rest,
            before: q.to_vec(),
            brake: VecDeque::new(),
            stuck: false,
        })
    }

    /// How long it takes from one pose to the other at full speed.
    pub(crate) fn time_to(&self, from: &Isometry3<f64>, to: &Isometry3<f64>) -> f64 {
        let error = pose_error(from, to);
        let linear = error.fixed_rows::<3>(0).norm() / self.config.linear_speed;
        linear.max(error.fixed_rows::<3>(3).norm() / self.config.angular_speed)
    }

    pub(crate) fn period(&self) -> f64 {
        self.config.period
    }

    /// Where the arm was sent last.
    pub fn positions(&self) -> &[f64] {
        &self.sent.0
    }

    pub fn velocities(&self) -> &[f64] {
        &self.sent.1
    }

    /// By how much the arm lags behind the commands, because of the limits on
    /// the jerk \[s\].
    pub fn delay(&self) -> f64 {
        (self.states.len() - 1) as f64 / 2.0 * self.config.period
    }

    fn now(&self) -> &(Vec<f64>, Vec<f64>) {
        self.states.back().expect("there is always one")
    }

    /// What a load feels at `q` when the joints move like this, and the
    /// acceleration to go for.
    fn felt(&self, chain: &KinematicChain, q: &[f64], v: &[f64]) -> Option<(Felt, f64)> {
        let load = chain.load()?;
        Some((Felt::new(chain, load, q, v), EASY * load.acceleration))
    }

    /// Number of steps to brake from `v` at `q`.
    fn braking(&self, chain: &KinematicChain, q: &[f64], v: &[f64]) -> f64 {
        let time = v.iter().zip(chain.joints());
        let time = time.map(|(v, j)| v.abs() / j.max_acceleration);
        let mut time = time.fold(0.0, f64::max);
        if let Some((felt, most)) = self.felt(chain, q, v) {
            let speed = felt.speed(v);
            if let Some((_, rate)) = within(&felt.swing, &-speed, most) {
                time = time.max(1.0 / rate.max(0.1 * most / speed.norm()));
            } else if speed != Vector3::zeros() {
                time = time.max(speed.norm() / (0.1 * most));
            }
        }
        let steps = time / self.config.period;
        (steps - 1e-6).ceil().max(0.0)
    }

    /// The velocity that comes next when braking. All joints come to rest at
    /// the same time, on a straight line.
    fn braked(&self, chain: &KinematicChain, q: &[f64], v: &[f64]) -> Vec<f64> {
        let steps = self.braking(chain, q, v);
        scaled(v, if steps > 1.0 { 1.0 - 1.0 / steps } else { 0.0 })
    }

    /// The state after a period in which the velocity becomes `v`.
    fn after(&self, v: &[f64]) -> Vec<f64> {
        let (q, before) = self.now();
        moved(q, before, v, self.config.period)
    }

    /// How to come to rest after a period in which the velocity becomes `v`:
    /// the tool stays on its way, if `straight`, as far as the accelerations
    /// allow it.
    fn plan(&self, chain: &KinematicChain, v: &[f64], straight: bool) -> Vec<Vec<f64>> {
        let period = self.config.period;
        let (mut q, mut v) = (self.after(v), v.to_vec());
        let mut plan = Vec::new();
        let mut twist = None;
        let most = 2 * self.braking(chain, &q, &v) as usize;
        while v.iter().any(|&v| v != 0.0) {
            let steps = self.braking(chain, &q, &v);
            let slower = (straight && steps > 1.0 && plan.len() < most).then(|| {
                let ahead = moved(&q, &v, &v, period / 2.0);
                let jacobian = chain.jacobian(&ahead);
                let twist = twist.get_or_insert_with(|| {
                    chain.jacobian(&q) * nalgebra::DVector::from_column_slice(&v)
                });
                let mut square = &jacobian * jacobian.transpose();
                for k in 0..6 {
                    square[(k, k)] += 1e-9;
                }
                let wanted = jacobian.transpose() * square.cholesky()?.solve(&*twist);
                let (slow, fast) = self.reachable(chain, &q, &v, wanted.as_slice())?;
                // No less than half as quickly as it could.
                let now = v.iter().zip(wanted.iter()).map(|(v, w)| v * w).sum::<f64>()
                    / wanted.norm_squared().max(f64::MIN_POSITIVE);
                (slow <= fast && slow <= now * (1.0 - 0.5 / steps))
                    .then(|| scaled(wanted.as_slice(), slow))
            });
            let next = slower
                .flatten()
                .unwrap_or_else(|| self.braked(chain, &q, &v));
            q = moved(&q, &v, &next, period);
            plan.push(next.clone());
            v = next;
        }
        plan
    }

    /// The same on a path, of which `at` is the place after that period. None if
    /// that is not a way to a stop.
    fn plan_along(
        &self,
        chain: &KinematicChain,
        v: &[f64],
        (path, at): (&Path, usize),
    ) -> Option<Vec<Vec<f64>>> {
        let period = self.config.period;
        let (mut q, mut v) = (self.after(v), v.to_vec());
        let speed = |place: f64| {
            let place = place.min((path.len() - 1) as f64);
            let k = (place as usize).min(path.len().saturating_sub(2));
            let next = &path[(k + 1).min(path.len() - 1)].1;
            between(&path[k].1, next, place - k as f64)
        };
        // How fast it goes, compared to the path.
        let now = speed(at as f64);
        let square = now.iter().map(|v| v * v).sum::<f64>();
        let along = now.iter().zip(&v).map(|(a, b)| a * b).sum::<f64>();
        let mut share = (along / square.max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
        let mut place = at as f64;
        let mut plan = Vec::new();
        while v.iter().any(|&v| v != 0.0) {
            if plan.len() > path.len() {
                return None;
            }
            let wanted = speed(place + share);
            let (slow, _) = self.reachable(chain, &q, &v, &wanted)?;
            let next = scaled(&wanted, slow);
            place += (share + slow) / 2.0;
            share = slow;
            q = moved(&q, &v, &next, period);
            plan.push(next.clone());
            v = next;
        }
        Some(plan)
    }

    /// Where the motors would be sent from now on, if the velocity became `v`
    /// and the arm would brake after that as planned.
    fn way(&self, v: &[f64], plan: &[Vec<f64>]) -> Vec<Vec<f64>> {
        let count = self.states.len();
        let mut all: Vec<Vec<f64>> = self.states.iter().skip(1).map(|s| s.0.clone()).collect();
        all.push(self.after(v));
        let mut before = v;
        for v in plan {
            all.push(moved(&all[all.len() - 1], before, v, self.config.period));
            before = v;
        }
        let end = all[all.len() - 1].clone();
        all.extend(std::iter::repeat(end).take(count - 1));
        let mut way = vec![self.sent.0.clone()];
        way.extend(all.windows(count).map(average));
        way
    }

    /// Joint velocities that move the tool as told, and whether a singularity
    /// is in the way of that.
    fn joints_for(
        &self,
        chain: &KinematicChain,
        q: &[f64],
        twist: &Vector6<f64>,
    ) -> (Vec<f64>, bool) {
        let svd = chain.jacobian(q).svd(true, true);
        let (Some(u), Some(v)) = (svd.u, svd.v_t) else {
            return (vec![0.0; q.len()], true);
        };
        let mut joints = vec![0.0; q.len()];
        for (k, size) in svd.singular_values.iter().enumerate() {
            let share = u.column(k).dot(twist) / size.max(1e-6);
            for (joint, v) in joints.iter_mut().zip(v.row(k).iter()) {
                *joint += share * v;
            }
        }
        // In one direction the tool moves the least, by this much per joint
        // motion. How much of the command is that?
        let (last, size) = svd.singular_values.argmin();
        let along = u.column(last).dot(twist).abs() / twist.norm().max(f64::MIN_POSITIVE);
        self.clear_of_singularity(chain, q, &joints, size, along)
    }

    /// These joint velocities, slowed down if a singularity is ahead, and
    /// whether they are. The tool moves by `size` in the direction in which it
    /// moves the least, and `along` is the share of the command in that.
    fn clear_of_singularity(
        &self,
        chain: &KinematicChain,
        q: &[f64],
        joints: &[f64],
        size: f64,
        along: f64,
    ) -> (Vec<f64>, bool) {
        let needed = (along / NEEDED).min(1.0);
        // How fast it gets less, and when it would be too little.
        let joints = limited(chain, joints);
        let most = joints.iter().fold(0.0_f64, |most, v| most.max(v.abs()));
        if most == 0.0 {
            return (joints, false);
        }
        let ahead = q.iter().zip(&joints).map(|(q, v)| q + v / most * 1e-3);
        let ahead = chain
            .jacobian(&ahead.collect::<Vec<f64>>())
            .singular_values()
            .min();
        let loss = (size - ahead) / 1e-3 * most;
        if loss <= 0.0 {
            return (joints, false);
        }
        let left = ((size - self.config.singular) / loss - self.config.period).max(0.0);
        let braking = self.braking(chain, q, &joints) * self.config.period;
        let speed = (2.0 * left / braking).sqrt().min(1.0);
        let speed = 1.0 - needed * (1.0 - speed);
        (scaled(&joints, speed), speed < 1.0)
    }

    /// Joint velocities towards a pose, such that the arm can stop there.
    fn towards(&self, chain: &KinematicChain, goal: &Isometry3<f64>) -> (Vec<f64>, bool) {
        let (q, v) = self.now();
        let period = self.config.period;
        // Half of the coming step is made with the velocity there is.
        let q = q.iter().zip(v).map(|(q, v)| q + v * period / 2.0);
        let q: &[f64] = &q.collect::<Vec<f64>>();
        let error = pose_error(&chain.forward_kinematics(q), goal);
        let (joints, singular) = self.joints_for(chain, q, &error);
        let linear = error.fixed_rows::<3>(0).norm() / self.config.linear_speed;
        let angular = error.fixed_rows::<3>(3).norm() / self.config.angular_speed;
        // The time that it takes at the speeds allowed, one step at least.
        let mut time = linear.max(angular).max(period);
        for (far, joint) in joints.iter().zip(chain.joints()) {
            // Braking at the limit from v takes v^2 / 2a and up to a step more.
            let push = joint.max_acceleration;
            let step = push * period;
            let speed = (step * step + 2.0 * push * far.abs()).sqrt() - step;
            if speed > 0.0 {
                time = time.max(far.abs() / speed);
            }
        }
        if let Some((felt, most)) = self.felt(chain, q, v) {
            let step = most * period;
            let far = felt.speed(&joints).norm();
            let speed = (step * step + 2.0 * most * far).sqrt() - step;
            if speed > 0.0 {
                time = time.max(far / speed);
            }
        }
        (scaled(&joints, 1.0 / time), singular)
    }

    pub(crate) fn constraints(&self) -> &[ToolConstraint] {
        &self.config.constraints
    }

    fn bounds(&self, chain: &KinematicChain, q: &[f64]) -> Vec<Bound> {
        let mut bounds = Vec::new();
        if !self.config.constraints.is_empty() {
            let pose = chain.forward_kinematics(q);
            for constraint in &self.config.constraints {
                constraint.add_bounds(&pose, &mut bounds);
            }
        }
        bounds
    }

    /// Whether the constraints hold on all of `way`, or no less than where it
    /// starts.
    fn keeps_constraints(&self, chain: &KinematicChain, way: &[Vec<f64>]) -> bool {
        if self.config.constraints.is_empty() {
            return true;
        }
        let used = |b: Bound| b.value / b.tolerance;
        let usage = |q: &[f64]| {
            self.bounds(chain, q)
                .into_iter()
                .map(used)
                .fold(0.0, f64::max)
        };
        let most = usage(&way[0]).max(1.0 - 1e-9) + 1e-9;
        way[1..].iter().all(|q| usage(q) <= most)
    }

    /// Whether a load feels no more than it may on `way`, from the last step
    /// that was made to the rest at the end.
    fn keeps_load(&self, chain: &KinematicChain, way: &[Vec<f64>]) -> bool {
        let Some(load) = chain.load() else {
            return true;
        };
        let place = |q: &Vec<f64>| (chain.forward_kinematics(q) * Point3::from(load.at)).coords;
        let most = load.acceleration * self.config.period.powi(2);
        let mut two = (place(&self.before), place(&way[0]));
        let rest = way.last();
        way[1..].iter().chain(rest).all(|q| {
            let next = place(q);
            let change = next - two.1 * 2.0 + two.0;
            two = (two.1, next);
            change.norm() <= most
        })
    }

    /// What the velocity of the joints has to be for the tool not to break a
    /// constraint, as [`nearest`] takes it, for those that it breaks at `end`,
    /// where `v` leads in this time.
    fn kept(
        &self,
        chain: &KinematicChain,
        end: &[f64],
        v: &DVector<f64>,
        time: f64,
    ) -> Vec<(DVector<f64>, f64)> {
        let now = self.bounds(chain, &self.now().0);
        let there = self.bounds(chain, end);
        if there.is_empty() {
            return Vec::new();
        }
        let jacobian = chain.jacobian(end);
        let both = there.iter().zip(&now);
        let over = both.filter_map(|(there, now)| {
            let most = (INSIDE * there.tolerance).max(now.value);
            (there.value > most + 1e-3 * there.tolerance).then(|| {
                let row = -jacobian.tr_mul(&there.gradient);
                let least = (there.value - most) / time + row.dot(v);
                (row, least)
            })
        });
        over.collect()
    }

    /// Joint velocities close to `wanted` that lead along what is in the way,
    /// if something is. They make the least of a difference to the motion of the
    /// tool of all that keep the distance to everything near and the joint
    /// limits, as far as those change evenly.
    fn slid(
        &self,
        scene: &PlanningScene,
        wanted: &[f64],
        until: Option<Instant>,
    ) -> Option<(Vec<f64>, bool)> {
        let chain = scene.chain();
        let dof = wanted.len();
        if wanted.iter().all(|&v| v == 0.0) {
            return None;
        }
        let (q, before) = self.now();
        // The way to a stop is as long as that at full speed for this time.
        let time = (1.0 + self.braking(chain, q, wanted) / 2.0) * self.config.period;
        let least = scene.padding() + MARGIN + BESIDE;
        // Rows and least values of what the velocity times them has to be.
        let mut rows: Vec<(DVector<f64>, f64)> = Vec::new();
        for (k, joint) in chain.joints().iter().enumerate() {
            for (sign, room) in [(1.0, q[k] - joint.lower), (-1.0, joint.upper - q[k])] {
                if !joint.continuous && room < wanted[k].abs().max(before[k].abs()) * 2.0 * time {
                    let mut row = DVector::zeros(dof);
                    row[k] = sign;
                    rows.push((row, -(room - 1e-6).max(0.0) / time));
                }
            }
        }
        let end = |v: &[f64]| moved(q, v, v, time);
        let mut close = scene.closer(&end(wanted), least, until)?;
        let first = DVector::from_column_slice(wanted);
        let mut broken = self.kept(chain, &end(wanted), &first, time);
        if rows.is_empty() && close.is_empty() && broken.is_empty() {
            return None;
        }

        let jacobian = chain.jacobian(&moved(q, before, wanted, self.config.period / 2.0));
        let twist = &jacobian * &first;
        let (linear, angular) = (twist.rows(0, 3).norm(), twist.rows(3, 3).norm());
        // To turn on the spot is not to go elsewhere.
        let still = (0.05 * angular / linear.max(1e-9)).clamp(1.0, UPRIGHT);
        let mut weighted = jacobian.clone();
        weighted.rows_mut(0, 3).scale_mut(still);
        // The tool may turn less far than told, but not another way.
        let axis = twist.fixed_rows::<3>(3).try_normalize(1e-6);
        let axis = axis.unwrap_or_default();
        let turning = jacobian.fixed_rows::<3>(3).tr_mul(&axis);
        let kept = Matrix3::identity() * UPRIGHT - axis * axis.transpose() * (UPRIGHT - SHORT);
        weighted
            .fixed_rows_mut::<3>(3)
            .copy_from(&(kept * jacobian.fixed_rows::<3>(3)));
        // And it never goes back.
        let towards = twist.fixed_rows::<3>(0).into_owned();
        rows.push((jacobian.fixed_rows::<3>(0).tr_mul(&towards), 0.0));
        rows.push((turning, 0.0));
        // Little enough to matter only between motions that the tool does not feel.
        let square = weighted.transpose() * &weighted + DMatrix::identity(dof, dof) * 1e-4;
        let inverse = square.cholesky()?.inverse();
        // Those that would come too close are kept apart. Where that does not
        // do, as the way is not that straight, seen from where it leads to.
        let mut v = first.clone();
        let mut known: Vec<usize> = Vec::new();
        for _ in 0..CUTS {
            let (mut again, new): (Vec<_>, Vec<_>) = close.iter().partition(|&k| known.contains(k));
            for (distance, slope) in scene.slopes(q, &new, MARGIN, until)? {
                rows.push((slope.into(), (least - distance).min(BESIDE) / time));
            }
            // Without a distance there is no slope: from halfway there then.
            let mut share = 1.0;
            while !again.is_empty() && share > 0.2 {
                let there = end(&scaled(v.as_slice(), share));
                let slopes = scene.slopes(&there, &again, MARGIN, until)?;
                let mut inside = Vec::new();
                for (&pair, (distance, slope)) in again.iter().zip(slopes) {
                    let slope = DVector::from(slope);
                    let now = slope.dot(&v) * share;
                    match distance > 0.0 {
                        true => rows.push((slope, (least - distance) / time + now)),
                        false => inside.push(pair),
                    }
                }
                again = inside;
                share /= 2.0;
            }
            known.extend(new);
            rows.append(&mut broken);
            v = nearest(&inverse, &first, &rows);
            broken = self.kept(chain, &end(v.as_slice()), &v, time);
            close = scene.closer(&end(v.as_slice()), least - BESIDE / 4.0, until)?;
            if close.is_empty() && broken.is_empty() {
                break;
            }
        }
        if (&v - &first).amax() <= 1e-9 || !v.iter().all(|v| v.is_finite()) {
            return None;
        }
        let svd = jacobian.svd(true, false);
        let (last, size) = svd.singular_values.argmin();
        let twist = chain.jacobian(q) * &v;
        let along = svd.u?.column(last).dot(&twist).abs() / twist.norm().max(f64::MIN_POSITIVE);
        let (v, _) = self.clear_of_singularity(chain, q, v.as_slice(), size, along);
        let speed = |v: &[f64]| {
            let twist = chain.jacobian(q) * DVector::from_column_slice(v);
            twist.rows(0, 3).norm() + 0.1 * twist.rows(3, 3).norm()
        };
        let creeping = speed(&v) < CREEPING * speed(wanted);
        Some((v, creeping))
    }

    /// By how many times too much the velocity would have to change in one
    /// period to become `next`.
    fn effort(&self, chain: &KinematicChain, q: &[f64], v: &[f64], next: &[f64]) -> f64 {
        let felt = self.felt(chain, q, v).map_or(0.0, |(felt, most)| {
            let change: Vec<f64> = next.iter().zip(v).map(|(w, v)| w - v).collect();
            felt.speed(&change).norm() / (most - felt.swing.norm()).max(0.1 * most)
        });
        let change = v.iter().zip(next).zip(chain.joints());
        let change = change.map(|((v, w), j)| (w - v).abs() / j.max_acceleration);
        change.fold(felt, f64::max) / self.config.period
    }

    /// The lowest and the highest share of `wanted` that can be reached from
    /// `v` in one period, if there is one: the way of the tool comes first,
    /// then its speed.
    fn reachable(
        &self,
        chain: &KinematicChain,
        q: &[f64],
        v: &[f64],
        wanted: &[f64],
    ) -> Option<(f64, f64)> {
        let (mut low, mut high) = (0.0_f64, 1.0_f64);
        for ((v, w), joint) in v.iter().zip(wanted).zip(chain.joints()) {
            let most = joint.max_acceleration * self.config.period;
            if w.abs() > 1e-12 {
                let ends = ((v - most) / w, (v + most) / w);
                low = low.max(ends.0.min(ends.1));
                high = high.min(ends.0.max(ends.1));
            } else if v.abs() > most {
                return None;
            }
        }
        if let Some((felt, most)) = self.felt(chain, q, v) {
            let period = self.config.period;
            let left = felt.swing - felt.speed(v) / period;
            let ends = within(&left, &(felt.speed(wanted) / period), most)?;
            (low, high) = (low.max(ends.0), high.min(ends.1));
        }
        (low <= high).then_some((low, high))
    }

    /// The share of `wanted` that is closest to being reached.
    fn closest(&self, chain: &KinematicChain, q: &[f64], v: &[f64], wanted: &[f64]) -> f64 {
        let effort = |share: f64| self.effort(chain, q, v, &scaled(wanted, share));
        // Falls and then rises.
        let (mut low, mut high) = (0.0, 1.0);
        for _ in 0..30 {
            let (a, b) = (low + (high - low) / 3.0, high - (high - low) / 3.0);
            if effort(a) <= effort(b) {
                high = b;
            } else {
                low = a;
            }
        }
        (low + high) / 2.0
    }

    /// Slows down the joints that would run into a limit.
    fn stopped_at_limits(&self, chain: &KinematicChain, v: &[f64]) -> Vec<f64> {
        let time = (self.braking(chain, &self.now().0, v) + 2.0) * self.config.period;
        let q = self.now().0.iter().zip(chain.joints());
        let v = v.iter().zip(q);
        v.map(|(v, (q, joint))| match joint.continuous {
            true => *v,
            false => v.clamp(
                (2.0 * (joint.lower - q) / time).min(0.0),
                (2.0 * (joint.upper - q) / time).max(0.0),
            ),
        })
        .collect()
    }

    /// Take a command and move on by one period in `scene`, whose objects may
    /// have changed since the last one.
    pub fn step(
        &mut self,
        scene: &PlanningScene,
        command: &ServoCommand,
    ) -> RoboticsResult<ServoStep> {
        let chain = scene.chain();
        let dof = self.sent.0.len();
        if chain.dof() != dof {
            return Err(invalid("the scene has another arm"));
        }
        let (q, v) = self.now().clone();
        let rest = vec![0.0; dof];
        let mut at_limit = false;
        let (wanted, singular) = match command {
            ServoCommand::Stop => (self.brake.front().unwrap_or(&rest).clone(), false),
            ServoCommand::Joints(joints) => {
                if joints.len() != dof {
                    return Err(invalid("need one velocity per joint"));
                }
                let asked = limited(chain, joints);
                let wanted = self.stopped_at_limits(chain, &asked);
                at_limit = wanted != asked;
                (wanted, false)
            }
            ServoCommand::Twist { linear, angular }
            | ServoCommand::ToolTwist { linear, angular } => {
                let turn = match command {
                    ServoCommand::ToolTwist { .. } => chain.forward_kinematics(&q).rotation,
                    _ => nalgebra::UnitQuaternion::identity(),
                };
                let (linear, angular) = (turn * linear, turn * angular);
                let twist = Vector6::new(
                    linear.x, linear.y, linear.z, angular.x, angular.y, angular.z,
                );
                // Halfway through the step, or the tool drifts to a side.
                let ahead = moved(&q, &v, &v, self.config.period / 2.0);
                self.joints_for(chain, &ahead, &twist)
            }
            ServoCommand::Pose(goal) => self.towards(chain, goal),
        };
        if !wanted.iter().all(|v| v.is_finite()) {
            return Err(invalid("the command has to be finite"));
        }
        let kind = match command {
            ServoCommand::Stop => Kind::Stop,
            ServoCommand::Joints(_) => Kind::Joints,
            _ => Kind::Tool,
        };
        self.go(scene, &wanted, kind, None, [at_limit, singular])
    }

    /// Take a step along a path, given by where the arm should be after each
    /// period and how fast, from the place on it at or after `at` that is the
    /// closest. Checked like any other. `at` becomes that place.
    pub(crate) fn step_along(
        &mut self,
        scene: &PlanningScene,
        path: &Path,
        at: &mut usize,
    ) -> RoboticsResult<ServoStep> {
        /// Share of what it is off the path that is made up for in each step.
        const BACK: f64 = 0.2;
        /// Closer than that is there \[rad or m\].
        const THERE: f64 = 1e-4;
        /// How far ahead the closest place may be.
        const AHEAD: usize = 10;
        let (q, v) = self.now();
        let far = |p: &[f64]| -> f64 { p.iter().zip(q).map(|(a, b)| (a - b).powi(2)).sum() };
        let places = *at..path.len().min(*at + AHEAD);
        let closest = places.min_by(|&a, &b| far(&path[a].0).total_cmp(&far(&path[b].0)));
        *at = closest.unwrap_or(*at);
        // Some places all but coincide, as where one path follows another.
        while *at + 1 < path.len() && far(&path[*at + 1].0) < THERE * THERE {
            *at += 1;
        }
        let (place, speed) = &path[(*at + 1).min(path.len() - 1)];
        let period = self.config.period;
        let off = place.iter().zip(moved(q, v, speed, period));
        let wanted = speed.iter().zip(off);
        let wanted: Vec<f64> = wanted
            .map(|(v, (to, there))| v + BACK * (to - there) / period)
            .collect();
        let next = (*at + 1).min(path.len() - 1);
        self.go(scene, &wanted, Kind::Path, Some((path, next)), [false; 2])
    }

    /// Move on by one period with a velocity as close to `wanted` as it can be.
    fn go(
        &mut self,
        scene: &PlanningScene,
        wanted: &[f64],
        kind: Kind,
        path: Option<(&Path, usize)>,
        [at_limit, singular]: [bool; 2],
    ) -> RoboticsResult<ServoStep> {
        let chain = scene.chain();
        let dof = wanted.len();
        let (q, v) = self.now().clone();
        let mut wanted = limited(chain, wanted);
        // What a bend makes a load feel goes with the square of the speed. Paths
        // are timed for that.
        let felt = self.felt(chain, &q, &wanted);
        if let Some((felt, most)) = felt.filter(|_| kind != Kind::Path) {
            let much = felt.swing.norm() / (BEND * most);
            wanted = scaled(&wanted, 1.0 / much.max(1.0).sqrt());
        }
        // A part of the time is for this, the rest for checking.
        let start = Instant::now();
        let time = Duration::try_from_secs_f64(self.config.time_limit).ok();
        let until = |share: f64| time.map(|time| start + time.mul_f64(share));
        let mut slid = None;
        if self.config.slide && kind == Kind::Tool {
            if let Some((along, creeping)) = self.slid(scene, &wanted, until(0.4)) {
                wanted = along;
                slid = Some(if creeping {
                    ServoStatus::Blocked
                } else {
                    ServoStatus::Sliding
                });
            }
        }
        // As far towards that as the accelerations allow.
        let target = match kind {
            Kind::Stop => wanted,
            Kind::Joints => {
                let most = chain.joints().iter();
                let most = most.map(|j| j.max_acceleration * self.config.period);
                let both = v.iter().zip(&wanted).zip(most);
                let next = both.map(|((v, w), most)| v + (w - v).clamp(-most, most));
                let next: Vec<f64> = next.collect();
                between(&v, &next, 1.0 / self.effort(chain, &q, &v, &next).max(1.0))
            }
            _ => match self.reachable(chain, &q, &v, &wanted) {
                Some((_, fast)) => scaled(&wanted, fast),
                None => {
                    // As far as possible towards the closest.
                    let near = scaled(&wanted, self.closest(chain, &q, &v, &wanted));
                    let share = 1.0 / self.effort(chain, &q, &v, &near).max(1.0);
                    let both = v.iter().zip(&near);
                    both.map(|(v, w)| v + (w - v) * share).collect()
                }
            },
        };
        let straight = matches!(kind, Kind::Tool | Kind::Stop);
        let (next, status) = self.safe(scene, &target, straight, path, [until(0.7), until(1.0)]);
        let status = match status {
            ServoStatus::Following if at_limit => ServoStatus::Blocked,
            ServoStatus::Following if slid.is_some() => slid.unwrap_or(status),
            ServoStatus::Following if singular => ServoStatus::Singular,
            status => status,
        };
        let state = (self.after(&next), next);
        self.states.pop_front();
        self.states.push_back(state);
        let count = self.states.len() as f64;
        let mut positions = vec![0.0; dof];
        let mut velocities = vec![0.0; dof];
        for (q, v) in &self.states {
            for j in 0..dof {
                positions[j] += q[j] / count;
                velocities[j] += v[j] / count;
            }
        }
        let change = velocities.iter().zip(&self.sent.1);
        let accelerations = change.map(|(a, b)| (a - b) / self.config.period);
        let step = ServoStep {
            accelerations: accelerations.collect(),
            positions,
            velocities,
            status,
        };
        let sent = (step.positions.clone(), step.velocities.clone());
        self.before = std::mem::replace(&mut self.sent, sent).0;
        Ok(step)
    }

    /// The velocity closest to `target`, on the way there from braking as
    /// planned, after which the arm can still stop in time.
    fn safe(
        &mut self,
        scene: &PlanningScene,
        target: &[f64],
        straight: bool,
        path: Option<(&Path, usize)>,
        [first, last]: [Option<Instant>; 2],
    ) -> (Vec<f64>, ServoStatus) {
        let chain = scene.chain();
        let braked = self.brake.pop_front();
        let braked = braked.unwrap_or_else(|| vec![0.0; target.len()]);
        if target == braked {
            return (braked, ServoStatus::Following);
        }
        let safe = |servo: &Self, v: &[f64], until: Option<Instant>| {
            let along = path.and_then(|path| servo.plan_along(chain, v, path));
            let plan = along.unwrap_or_else(|| servo.plan(chain, v, straight));
            let way = servo.way(v, &plan);
            (servo.keeps_constraints(chain, &way)
                && servo.keeps_load(chain, &way)
                && scene.is_way_clear(&way, MARGIN, until))
            .then_some(plan)
        };
        if let Some(plan) = safe(self, target, first) {
            self.brake = plan.into();
            self.stuck = false;
            return (target.to_vec(), ServoStatus::Following);
        }
        let (mut best, mut low, mut high) = (None, 0.0, 1.0);
        for k in 0..HALVINGS {
            // It is likely to be stuck still: is there anything at all?
            let share = match self.stuck && k == 0 {
                true => 0.5_f64.powi(HALVINGS as i32),
                false => (low + high) / 2.0,
            };
            let v = between(&braked, target, share);
            if let Some(plan) = safe(self, &v, last) {
                (best, low) = (Some((v, plan)), share);
            } else {
                high = share;
                if self.stuck {
                    break;
                }
            }
        }
        self.stuck = best.is_none();
        if let Some((v, plan)) = best {
            self.brake = plan.into();
            return (v, ServoStatus::Blocked);
        }
        // At rest, but too close to something: only away from that.
        if self.states.iter().all(|(_, v)| v.iter().all(|&v| v == 0.0)) {
            let near = scene.too_close(&self.sent.0, MARGIN);
            if near.iter().any(|(_, distance)| *distance <= 0.0) {
                return (braked, ServoStatus::Touching);
            }
        }
        if let Some((v, plan)) = self.escape(scene, &braked, target) {
            self.brake = plan.into();
            return (v, ServoStatus::Blocked);
        }
        (braked, ServoStatus::Blocked)
    }

    /// The velocity closest to `target`, on the way there from `braked`, with
    /// which the arm hardly moves, if it leads away from everything that is
    /// closer than the padding.
    fn escape(
        &self,
        scene: &PlanningScene,
        braked: &[f64],
        target: &[f64],
    ) -> Option<(Vec<f64>, Vec<Vec<f64>>)> {
        let chain = scene.chain();
        let near = scene.too_close(&self.sent.0, MARGIN);
        if near.is_empty() {
            return None;
        }
        let short = (0..12).find_map(|halvings| {
            let v = between(braked, target, 0.5_f64.powi(halvings));
            let plan = self.plan(chain, &v, false);
            let way = self.way(&v, &plan);
            let ends = way[0].iter().zip(&way[way.len() - 1]);
            let far = ends.map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
            (far <= ESCAPE).then_some((v, plan, way))
        });
        let (v, plan, way) = short?;
        if !(self.keeps_constraints(chain, &way) && self.keeps_load(chain, &way)) {
            return None;
        }
        let away = way.iter().skip(1).all(|q| {
            chain.within_limits(q)
                && scene.too_close(q, MARGIN).iter().all(|(pair, distance)| {
                    let before = near.iter().find(|(other, _)| other == pair);
                    before.is_some_and(|(_, before)| *distance > 0.0 && distance >= before)
                })
        });
        away.then_some((v, plan))
    }
}

/// The `v` closest to `first`, for the metric with this inverse, whose product
/// with each row is no less than the number that comes with it, or one that is
/// too little for some if there is none.
pub(crate) fn nearest(
    inverse: &DMatrix<f64>,
    first: &DVector<f64>,
    rows: &[(DVector<f64>, f64)],
) -> DVector<f64> {
    // How hard each row pushes, none less than 0, by an active set method (Lawson
    // and Hanson, 1974).
    let count = rows.len();
    let pushes: Vec<DVector<f64>> = rows.iter().map(|(row, _)| inverse * row).collect();
    let square = DMatrix::from_fn(count, count, |i, j| rows[i].0.dot(&pushes[j]));
    let missing = DVector::from_fn(count, |i, _| rows[i].1 - rows[i].0.dot(first));
    let mut force = DVector::<f64>::zeros(count);
    let mut active: Vec<usize> = Vec::new();
    for _ in 0..4 * count {
        let left = &missing - &square * &force;
        let free = (0..count).filter(|i| !active.contains(i) && left[*i] > 1e-9);
        let Some(worst) = free.max_by(|&a, &b| left[a].total_cmp(&left[b])) else {
            break;
        };
        active.push(worst);
        while !active.is_empty() {
            let n = active.len();
            let mut part = DMatrix::from_fn(n, n, |i, j| square[(active[i], active[j])]);
            for i in 0..n {
                // Rows that say the same share the push.
                part[(i, i)] *= 1.0 + 1e-9;
                part[(i, i)] += 1e-12;
            }
            let Some(solver) = part.cholesky() else {
                active.pop();
                break;
            };
            let next = solver.solve(&DVector::from_fn(n, |i, _| missing[active[i]]));
            // As far there as nothing pulls.
            let pulls = (0..n).filter(|&i| next[i] <= 0.0);
            let first = pulls
                .map(|i| (i, force[active[i]] / (force[active[i]] - next[i])))
                .map(|(i, share)| (i, if share.is_finite() { share } else { 0.0 }))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            let share = first.map_or(1.0, |(_, share)| share);
            for (i, &k) in active.iter().enumerate() {
                force[k] += share * (next[i] - force[k]);
            }
            let Some((out, _)) = first else {
                break;
            };
            force[active.remove(out)] = 0.0;
        }
    }
    let mut v = first.clone();
    for (push, force) in pushes.iter().zip(force.iter()) {
        v.axpy(*force, push, 1.0);
    }
    v
}

fn average(states: &[Vec<f64>]) -> Vec<f64> {
    let mut sum = vec![0.0; states[0].len()];
    for state in states {
        for (sum, q) in sum.iter_mut().zip(state) {
            *sum += q / states.len() as f64;
        }
    }
    sum
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::collision::{Shape, WorldObject};
    use crate::load::Load;
    use crate::robot_model::RobotModel;
    use crate::sample_robots::ARM6_URDF;
    use rand::rngs::StdRng;
    use rand::{Rng, SeedableRng};
    use std::f64::consts::PI;

    pub(crate) const DOWN: [f64; 6] = [-0.8, 0.5, 1.4, 0.0, PI - 1.9, 0.0];

    pub(crate) fn block(name: &str, half: [f64; 3], at: [f64; 3]) -> WorldObject {
        let half_extents = Vector3::from(half);
        let at = Isometry3::translation(at[0], at[1], at[2]);
        WorldObject::new(name, Shape::Box { half_extents }, at)
    }

    pub(crate) fn scene(jerk: f64) -> PlanningScene {
        let model = RobotModel::from_urdf_str(ARM6_URDF).unwrap();
        let mut scene = PlanningScene::new(model.chain("base_link", "tool0").unwrap());
        scene.generate_collision_matrix(2000, 0.95, 1);
        scene.add_object(block("table", [0.2, 0.6, 0.1], [0.55, 0.0, 0.1]));
        scene.add_object(block("divider", [0.2, 0.02, 0.2], [0.55, 0.0, 0.4]));
        scene.set_jerk_limits(&[jerk; 6]).unwrap();
        scene
    }

    fn start(scene: &PlanningScene) -> Servo {
        Servo::new(scene.chain(), &DOWN, ServoConfig::default()).unwrap()
    }

    fn twist(x: f64, y: f64, z: f64) -> ServoCommand {
        ServoCommand::Twist {
            linear: Vector3::new(x, y, z),
            angular: Vector3::zeros(),
        }
    }

    fn largest(v: &[f64]) -> f64 {
        v.iter().fold(0.0, |most, v| v.abs().max(most))
    }

    /// Takes a step and checks that it keeps the limits and touches nothing.
    fn step(
        servo: &mut Servo,
        scene: &PlanningScene,
        command: &ServoCommand,
        last: &mut Vec<f64>,
    ) -> ServoStep {
        let before = servo.clone();
        let next = servo.step(scene, command).unwrap();
        check(&before, scene, &next, last);
        next
    }

    /// Checks a step after `before`, whose accelerations were `last`.
    pub(crate) fn check(
        before: &Servo,
        scene: &PlanningScene,
        next: &ServoStep,
        last: &mut Vec<f64>,
    ) {
        if let Some(load) = scene.chain().load() {
            let place =
                |q: &[f64]| (scene.chain().forward_kinematics(q) * Point3::from(load.at)).coords;
            let change = place(&next.positions) - place(before.positions()) * 2.0;
            let felt = (change + place(&before.before)).norm() / 1e-4;
            assert!(felt <= load.acceleration * (1.0 + 1e-6), "{felt}");
        }
        let before = (before.positions().to_vec(), before.velocities().to_vec());
        for (j, joint) in scene.chain().joints().iter().enumerate() {
            let moved = next.positions[j] - before.0[j];
            let mean = (before.1[j] + next.velocities[j]) / 2.0;
            assert!((moved - mean * 0.01).abs() < 1e-9);
            assert!(next.velocities[j].abs() <= joint.max_velocity * (1.0 + 1e-9));
            assert!(next.accelerations[j].abs() <= joint.max_acceleration * (1.0 + 1e-6));
            let jerk = (next.accelerations[j] - last[j]).abs() / 0.01;
            assert!(jerk <= joint.max_jerk * (1.0 + 1e-6), "{jerk}");
        }
        assert!(scene.chain().within_limits(&next.positions));
        assert!(scene.min_distance(&next.positions) > scene.padding());
        last.clone_from(&next.accelerations);
    }

    #[test]
    fn any_commands_are_safe() {
        for (seed, jerk) in [(0, f64::INFINITY), (1, 40.0), (2, f64::INFINITY), (3, 15.0)] {
            let mut scene = scene(jerk);
            scene.set_padding(0.005 * seed as f64);
            let mut servo = start(&scene);
            let mut rng = StdRng::seed_from_u64(seed);
            let mut last = vec![0.0; 6];
            let mut seen = [0; 5];
            for _ in 0..60 {
                let mut draw = |most: f64| Vector3::from_fn(|_, _| rng.random_range(-most..most));
                let (linear, angular, more) = (draw(1.0), draw(2.0), draw(3.0));
                let command = match rng.random_range(0..5) {
                    0 => ServoCommand::Twist { linear, angular },
                    1 => ServoCommand::ToolTwist { linear, angular },
                    2 => ServoCommand::Joints(more.iter().chain(&angular).copied().collect()),
                    3 => {
                        let q = scene.chain().random_state(&mut rng);
                        ServoCommand::Pose(scene.chain().forward_kinematics(&q))
                    }
                    _ => ServoCommand::Stop,
                };
                for _ in 0..rng.random_range(1..80) {
                    seen[step(&mut servo, &scene, &command, &mut last).status as usize] += 1;
                }
            }
            assert!(seen[0] > 100 && seen[2] > 100 && seen[3] == 0, "{seen:?}");
        }
    }

    #[test]
    fn brakes_if_there_is_no_time_to_check() {
        let scene = scene(f64::INFINITY);
        let mut servo = start(&scene);
        let mut last = vec![0.0; 6];
        let command = twist(0.0, 0.3, 0.0);
        for _ in 0..30 {
            step(&mut servo, &scene, &command, &mut last);
        }
        assert!(largest(servo.velocities()) > 0.1);
        servo.config.time_limit = 1e-9;
        for _ in 0..60 {
            step(&mut servo, &scene, &command, &mut last);
        }
        assert_eq!(largest(servo.velocities()), 0.0);
    }

    #[test]
    fn the_tool_moves_as_told() {
        let scene = scene(f64::INFINITY);
        let mut servo = start(&scene);
        let tool = |servo: &Servo| scene.chain().forward_kinematics(servo.positions());
        let from = tool(&servo);
        let mut last = vec![0.0; 6];
        for _ in 0..80 {
            let next = step(&mut servo, &scene, &twist(0.0, -0.2, 0.1), &mut last);
            assert_eq!(next.status, ServoStatus::Following);
        }
        let to = tool(&servo);
        let moved = to.translation.vector - from.translation.vector;
        assert!(moved.y < -0.13 && moved.y > -0.16, "{moved}");
        assert!(
            (moved.z + 0.5 * moved.y).abs() < 1e-3 && moved.x.abs() < 1e-3,
            "{moved}"
        );
        assert!(to.rotation.angle_to(&from.rotation) < 1e-3);
        for _ in 0..100 {
            step(&mut servo, &scene, &ServoCommand::Stop, &mut last);
        }
        assert_eq!(largest(servo.velocities()), 0.0);
    }

    #[test]
    fn arrives_at_a_pose_without_overshooting() {
        for jerk in [f64::INFINITY, 40.0] {
            let scene = scene(jerk);
            let mut servo = start(&scene);
            let from = scene.chain().forward_kinematics(&DOWN);
            let goal = Isometry3::translation(0.05, -0.15, 0.1) * from;
            let away = |servo: &Servo| {
                let at = scene.chain().forward_kinematics(servo.positions());
                pose_error(&at, &goal).norm()
            };
            let mut last = vec![0.0; 6];
            let mut before = away(&servo);
            for _ in 0..300 {
                step(&mut servo, &scene, &ServoCommand::Pose(goal), &mut last);
                assert!(away(&servo) <= before + 1e-6);
                before = away(&servo);
            }
            assert!(before < 1e-6, "{before}");
            assert!(
                largest(servo.velocities()) < 1e-6,
                "{:?}",
                servo.velocities()
            );
        }
    }

    #[test]
    fn stops_just_before_an_obstacle_and_comes_back() {
        for jerk in [f64::INFINITY, 40.0] {
            let mut scene = scene(jerk);
            scene.set_padding(0.01);
            let mut servo = start(&scene);
            let mut last = vec![0.0; 6];
            for _ in 0..500 {
                step(&mut servo, &scene, &twist(0.0, 0.3, 0.0), &mut last);
            }
            let there = scene.min_distance(servo.positions());
            assert!(there < 0.0121, "{there}");
            assert!(largest(servo.velocities()) < 1e-3);
            for _ in 0..50 {
                step(&mut servo, &scene, &twist(0.0, -0.3, 0.0), &mut last);
            }
            assert!(scene.min_distance(servo.positions()) > 0.03);
        }
    }

    #[test]
    fn slides_along_a_wall_without_turning_or_going_back() {
        for jerk in [f64::INFINITY, 40.0] {
            for slide in [true, false] {
                let mut scene = scene(jerk);
                scene.set_padding(0.01);
                let mut servo = start(&scene);
                servo.config.slide = slide;
                let tool = |servo: &Servo| scene.chain().forward_kinematics(servo.positions());
                let from = tool(&servo);
                let mut last = vec![0.0; 6];
                // Into the divider, and up along it.
                let command = Vector3::new(0.0, 0.2, 0.08);
                let mut before = 0.0;
                let mut status = ServoStatus::Following;
                for _ in 0..300 {
                    status = step(
                        &mut servo,
                        &scene,
                        &twist(command.x, command.y, command.z),
                        &mut last,
                    )
                    .status;
                    let along =
                        (tool(&servo).translation.vector - from.translation.vector).dot(&command);
                    assert!(along >= before - 1e-5, "{along} {before}");
                    before = along;
                    assert!(tool(&servo).rotation.angle_to(&from.rotation) < 0.02);
                }
                let up = tool(&servo).translation.z - from.translation.z;
                match slide {
                    true => assert!(
                        up > 0.2 && status != ServoStatus::Blocked,
                        "{up} {status:?}"
                    ),
                    false => assert!(up < 0.15 && status == ServoStatus::Blocked, "{up}"),
                }
            }
        }
    }

    #[test]
    fn a_load_feels_no_more_than_it_may() {
        let at = Vector3::new(0.05, 0.0, 0.1);
        for (jerk, acceleration) in [(f64::INFINITY, 0.5), (f64::INFINITY, 2.0), (40.0, 1.0)] {
            let mut scene = scene(jerk);
            scene.set_load(Some(Load { at, acceleration })).unwrap();
            let mut servo = start(&scene);
            let mut last = vec![0.0; 6];
            // To the divider and back, as fast as it goes.
            let mut pose = scene.chain().forward_kinematics(&DOWN);
            for y in [0.15, -0.15] {
                pose.translation.vector.y += y;
                let command = ServoCommand::Pose(pose);
                for _ in 0..400 {
                    step(&mut servo, &scene, &command, &mut last);
                }
                let there = scene.chain().forward_kinematics(servo.positions());
                let off = (there.translation.vector - pose.translation.vector).norm();
                assert!(y > 0.0 || off < 1e-3, "{off}");
            }
            // Whatever it is told.
            let mut rng = StdRng::seed_from_u64(8);
            for _ in 0..60 {
                let joints = (0..6).map(|_| rng.random_range(-3.0..3.0)).collect();
                let turn = Vector3::from_fn(|_, _| rng.random_range(-3.0..3.0));
                let commands = [
                    ServoCommand::Joints(joints),
                    ServoCommand::ToolTwist {
                        linear: turn * 0.3,
                        angular: turn,
                    },
                    ServoCommand::Stop,
                ];
                for command in &commands {
                    for _ in 0..12 {
                        step(&mut servo, &scene, command, &mut last);
                    }
                }
            }
        }
    }

    #[test]
    fn a_load_costs_no_more_time_than_it_has_to() {
        let mut scene = scene(f64::INFINITY);
        let acceleration = 0.5;
        let at = Vector3::zeros();
        scene.set_load(Some(Load { at, acceleration })).unwrap();
        let mut servo = start(&scene);
        let mut goal = scene.chain().forward_kinematics(&DOWN);
        goal.translation.vector.x -= 0.1;
        let steps = (1..1000).find(|_| {
            servo.step(&scene, &ServoCommand::Pose(goal)).unwrap();
            let there = scene.chain().forward_kinematics(servo.positions());
            (there.translation.vector - goal.translation.vector).norm() < 1e-3
        });
        // As fast as possible it takes 2 sqrt(0.1 / 0.5) s.
        let time = steps.unwrap() as f64 * 0.01;
        assert!(time < 1.2 * 0.894, "{time}");
    }

    #[test]
    fn does_not_tilt_whatever_it_is_told() {
        const TILT: f64 = 0.05;
        for (jerk, slide) in [(f64::INFINITY, true), (40.0, true), (40.0, false)] {
            let scene = scene(jerk);
            let from = scene.chain().forward_kinematics(&DOWN);
            let config = ServoConfig {
                slide,
                constraints: vec![ToolConstraint::keep_upright(&from, TILT)],
                ..Default::default()
            };
            let upright = config.constraints[0].clone();
            let mut servo = Servo::new(scene.chain(), &DOWN, config).unwrap();
            let mut last = vec![0.0; 6];
            let mut rng = StdRng::seed_from_u64(6);
            // Along the divider, and turning over meanwhile.
            let command = ServoCommand::Twist {
                linear: Vector3::new(0.1, 0.0, 0.05),
                angular: Vector3::new(0.5, 0.3, 0.2),
            };
            for _ in 0..100 {
                let next = step(&mut servo, &scene, &command, &mut last);
                let pose = scene.chain().forward_kinematics(&next.positions);
                assert!(upright.usage(&pose) <= 1.0 + 1e-6);
            }
            let to = scene.chain().forward_kinematics(servo.positions());
            let moved = to.translation.vector - from.translation.vector;
            assert_eq!(moved.x > 0.05, slide, "{moved}");
            for _ in 0..40 {
                let joints = (0..6).map(|_| rng.random_range(-2.0..2.0)).collect();
                let turn = Vector3::from_fn(|_, _| rng.random_range(-2.0..2.0));
                let commands = [
                    ServoCommand::Joints(joints),
                    ServoCommand::ToolTwist {
                        linear: turn * 0.1,
                        angular: turn,
                    },
                ];
                for command in &commands {
                    for _ in 0..15 {
                        let next = step(&mut servo, &scene, command, &mut last);
                        let pose = scene.chain().forward_kinematics(&next.positions);
                        assert!(upright.usage(&pose) <= 1.0 + 1e-6);
                    }
                }
            }
        }
    }

    #[test]
    fn slides_along_the_sides_of_a_box_for_the_tool() {
        let scene = scene(f64::INFINITY);
        let from = scene.chain().forward_kinematics(&DOWN);
        let config = ServoConfig {
            constraints: vec![ToolConstraint::Position {
                centre: from,
                half_extents: Vector3::repeat(0.05),
            }],
            ..Default::default()
        };
        let mut servo = Servo::new(scene.chain(), &DOWN, config).unwrap();
        let sides = from.rotation.inverse();
        let mut last = vec![0.0; 6];
        let command = sides.inverse() * Vector3::new(0.2, 0.05, 0.0);
        for k in 0..90 {
            let command = twist(command.x, command.y, command.z);
            let next = step(&mut servo, &scene, &command, &mut last);
            let at = scene.chain().forward_kinematics(&next.positions);
            let at = sides * (at.translation.vector - from.translation.vector);
            assert!(at.amax() < 0.05 + 1e-6, "{at}");
            if k > 80 {
                assert_eq!(next.status, ServoStatus::Sliding);
                assert!(at.x > 0.045 && at.y > 0.03, "{at}");
            }
        }
    }

    #[test]
    fn gets_to_a_pose_behind_an_edge() {
        let mut scene = scene(f64::INFINITY);
        scene.remove_object("divider");
        let from = scene.chain().forward_kinematics(&DOWN);
        let goal = Isometry3::translation(0.0, 0.3, 0.05) * from;
        // Something small in the way, not quite in the middle.
        let tool = from.translation.vector;
        scene.add_object(block(
            "box",
            [0.03; 3],
            [tool.x, tool.y + 0.15, tool.z + 0.02],
        ));
        let arrives = |slide: bool| {
            let mut servo = start(&scene);
            servo.config.slide = slide;
            let mut last = vec![0.0; 6];
            let mut slid = 0;
            for _ in 0..500 {
                let next = step(&mut servo, &scene, &ServoCommand::Pose(goal), &mut last);
                slid += usize::from(next.status == ServoStatus::Sliding);
            }
            let at = scene.chain().forward_kinematics(servo.positions());
            (pose_error(&at, &goal).norm() < 1e-3, slid > 0)
        };
        assert_eq!(arrives(false), (false, false));
        assert_eq!(arrives(true), (true, true));
    }

    #[test]
    fn the_nearest_velocity_keeps_every_side() {
        let mut rng = StdRng::seed_from_u64(4);
        for _ in 0..300 {
            let mut draw = |n: usize| DVector::from_fn(n, |_, _| rng.random_range(-1.0..1.0));
            let first = draw(6);
            let rows: Vec<_> = (0..8).map(|_| (draw(6), 0.0)).collect();
            let v = nearest(&DMatrix::identity(6, 6), &first, &rows);
            for (row, _) in &rows {
                assert!(row.dot(&v) > -1e-6, "{}", row.dot(&v));
            }
            // It is the nearest: what is missing is square to it.
            let left = (&first - &v).dot(&v);
            assert!(left.abs() < 1e-5, "{left} {v}");
        }
    }

    #[test]
    fn brakes_for_what_appears_and_gets_away_from_it() {
        let mut scene = scene(f64::INFINITY);
        scene.set_padding(0.02);
        let mut servo = start(&scene);
        for _ in 0..40 {
            servo.step(&scene, &twist(0.0, -0.3, 0.0)).unwrap();
        }
        let tool = scene
            .chain()
            .forward_kinematics(servo.positions())
            .translation;
        // Closer than the padding to where it is.
        let post = block("post", [0.05, 0.05, 1.0], [tool.x, tool.y - 0.15, 0.5]);
        scene.add_object(post);
        let mut steps = 0;
        while largest(servo.velocities()) > 1e-9 {
            assert_eq!(
                servo.step(&scene, &twist(0.0, -0.3, 0.0)).unwrap().status,
                ServoStatus::Blocked
            );
            steps += 1;
            assert!(steps < 60);
        }
        let near = scene.min_distance(servo.positions());
        assert!(near > 0.0, "{near}");
        scene.set_padding(near + 0.005);
        for _ in 0..20 {
            servo.step(&scene, &twist(0.0, -0.3, 0.0)).unwrap();
        }
        assert!(scene.min_distance(servo.positions()) > near - 1e-6);
        for _ in 0..100 {
            servo.step(&scene, &twist(0.0, 0.1, 0.0)).unwrap();
        }
        assert!(scene.min_distance(servo.positions()) > near + 0.005);
        let tool = scene
            .chain()
            .forward_kinematics(servo.positions())
            .translation;
        scene.add_object(block("post", [0.05; 3], [tool.x, tool.y, tool.z]));
        for _ in 0..100 {
            servo.step(&scene, &ServoCommand::Stop).unwrap();
        }
        let stuck = servo.step(&scene, &twist(0.0, 0.1, 0.0)).unwrap();
        assert_eq!(stuck.status, ServoStatus::Touching);
        assert_eq!(largest(&stuck.velocities), 0.0);
    }

    #[test]
    fn stops_before_it_is_stretched_out_and_comes_back() {
        let scene = scene(f64::INFINITY);
        let mut servo = start(&scene);
        let mut last = vec![0.0; 6];
        let tool = |servo: &Servo| scene.chain().forward_kinematics(servo.positions());
        let from = tool(&servo);
        let out = Vector3::new(0.2, -0.2, 0.1);
        let mut check = |servo: &mut Servo, way: Vector3<f64>, steps: usize| {
            for _ in 0..steps {
                let command = twist(way.x, way.y, way.z);
                step(servo, &scene, &command, &mut last);
            }
            let moved = tool(servo).translation.vector - from.translation.vector;
            let off = moved - out * (moved.dot(&out) / out.norm_squared());
            assert!(off.norm() < 0.005, "{off}");
            assert!(tool(servo).rotation.angle_to(&from.rotation) < 0.02);
            moved.norm()
        };
        let far = check(&mut servo, out, 600);
        assert!(
            largest(servo.velocities()) < 1e-3,
            "{:?}",
            servo.velocities()
        );
        assert!(check(&mut servo, -out, 80) < far - 0.1);
    }

    #[test]
    fn joints_stop_at_their_limits_one_by_one() {
        let scene = scene(f64::INFINITY);
        let mut servo = start(&scene);
        let mut last = vec![0.0; 6];
        let up = scene.chain().joints()[5].upper;
        for _ in 0..800 {
            step(
                &mut servo,
                &scene,
                &ServoCommand::Joints(vec![-0.2, 0.0, 0.0, 0.0, 0.0, 2.0]),
                &mut last,
            );
        }
        assert!(
            servo.positions()[5] > up - 1e-3,
            "{:?} {up}",
            servo.positions()
        );
        assert!(
            (servo.positions()[0] - DOWN[0] + 1.6).abs() < 0.02,
            "{:?}",
            servo.positions()
        );
    }

    #[test]
    fn refuses_what_makes_no_sense() {
        let scene = scene(f64::INFINITY);
        let config = ServoConfig::default;
        assert!(Servo::new(scene.chain(), &[0.0; 5], config()).is_err());
        assert!(Servo::new(scene.chain(), &[9.0; 6], config()).is_err());
        let none = ServoConfig {
            period: 0.0,
            ..config()
        };
        assert!(Servo::new(scene.chain(), &DOWN, none).is_err());
        let mut servo = start(&scene);
        assert!(servo
            .step(&scene, &ServoCommand::Joints(vec![0.0]))
            .is_err());
        assert!(servo.step(&scene, &twist(f64::NAN, 0.0, 0.0)).is_err());
        assert_eq!(servo.positions(), DOWN);
    }
}
