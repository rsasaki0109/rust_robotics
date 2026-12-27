//! Plans to look at again: a [`PlanRecord`] is all that a plan depends on, the
//! robot, the scene, the start, the goal and the parameters, and goes into a
//! file. Whoever opens that needs neither the URDF nor its meshes.
//!
//! ```
//! # use nalgebra::{Isometry3, UnitQuaternion, Vector3};
//! # use rust_robotics_manipulation::{sample_robots::ARM6_URDF, *};
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let model = RobotModel::from_urdf_str(ARM6_URDF)?;
//! # let mut scene = PlanningScene::new(model.chain("base_link", "tool0")?);
//! # let half_extents = Vector3::new(0.2, 0.6, 0.1);
//! # let at = Isometry3::translation(0.55, 0.0, 0.1);
//! # scene.add_object(WorldObject::new("table", Shape::Box { half_extents }, at));
//! # scene.generate_collision_matrix(2000, 0.95, 1);
//! # let down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
//! # let goal = Isometry3::from_parts([0.45, 0.25, 0.17].into(), down);
//! # let start = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];
//! // When a plan has failed:
//! let record = PlanRecord::new(&scene, &start, Goal::Tool(&goal), ExplainConfig::default());
//! let mut file = Vec::new(); // or a std::fs::File
//! record.explained()?.write(&mut file)?;
//!
//! // On another day, on another computer:
//! let record = PlanRecord::read(&file[..])?;
//! assert!(record.plan().is_err());
//! let why = record.why.as_ref().expect("it was asked before");
//! println!("{why}");
//! // With the first suggestion for the first problem there is a path.
//! assert!(record.fixed(why, 0, 0)?.plan().is_ok());
//! # Ok(())
//! # }
//! ```

use std::io::{self, Read, Write};
use std::sync::Arc;
use std::time::Duration;

use nalgebra::{Isometry3, Matrix3, Quaternion, Translation3, Unit, UnitQuaternion, Vector3};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::cartesian::CartesianConfig;
use crate::collision::{Contact, DisableReason, Held, Parts, PlanningScene, Shape, WorldObject};
use crate::constrained::{ConstrainedRrtConnect, ConstrainedRrtConnectConfig, ToolConstraint};
use crate::explain::{
    allow, change, explain, BeyondLimit, BrokenConstraint, ExplainConfig, Explanation, Fix, Goal,
    Problem, Reason,
};
use crate::ik::{nearest_state, IkConfig};
use crate::load::Load;
use crate::mesh::Mesh;
use crate::planner::{ik_goals, PlanStats, RrtConnect, RrtConnectConfig};
use crate::robot_model::{
    ChainJoint, CollisionGeometry, Follows, Frame, Geometry, Joint, JointLimits, JointType,
    KinematicChain, Link, Mimic, RobotModel, Segment,
};
use crate::task::{Action, Direction, Gripper, Step, Straight, Target, Task, TaskConfig, TaskPlan};
use crate::task_explain::{
    follow, move_fingers, Cause, Change, Obstacle, Seen, Sight, TaskExplanation, TaskFix,
    TaskProblem,
};
use crate::time_parameterization::TimeParameterizationConfig;
use crate::voxels::Voxels;

const MAGIC: &[u8; 8] = b"RRARM\x00\x00\x01";
const TASK_MAGIC: &[u8; 8] = b"RRTASK\x00\x01";

/// A [`Goal`] that holds what it is.
#[derive(Debug, Clone, PartialEq)]
pub enum RecordedGoal {
    Joints(Vec<f64>),
    Tool(Isometry3<f64>),
}

impl RecordedGoal {
    pub fn as_goal(&self) -> Goal<'_> {
        match self {
            Self::Joints(q) => Goal::Joints(q),
            Self::Tool(pose) => Goal::Tool(pose),
        }
    }
}

/// A plan as it was asked for.
#[derive(Debug, Clone)]
pub struct PlanRecord {
    pub scene: PlanningScene,
    pub start: Vec<f64>,
    pub goal: RecordedGoal,
    pub config: ExplainConfig,
    /// What [`explain`] said, if it was asked before writing.
    pub why: Option<Explanation>,
}

impl PlanRecord {
    /// `config` should have the parameters of the plan.
    pub fn new(
        scene: &PlanningScene,
        start: &[f64],
        goal: Goal<'_>,
        config: ExplainConfig,
    ) -> Self {
        Self {
            scene: scene.clone(),
            start: start.to_vec(),
            goal: match goal {
                Goal::Joints(q) => RecordedGoal::Joints(q.to_vec()),
                Goal::Tool(pose) => RecordedGoal::Tool(*pose),
            },
            config,
            why: None,
        }
    }

    /// The same with the reasons, for whoever opens it. See [`explain`].
    pub fn explained(mut self) -> RoboticsResult<Self> {
        let config = self.untimed();
        self.why = Some(explain(
            &self.scene,
            &self.start,
            self.goal.as_goal(),
            &config,
        )?);
        Ok(self)
    }

    /// Plan it, without the limit of time: that means something else on another
    /// computer, while iterations are the same everywhere.
    pub fn plan(&self) -> RoboticsResult<(Vec<Vec<f64>>, PlanStats)> {
        let config = self.untimed();
        if !config.constraints.is_empty() {
            let (keep, settings) = (config.constraints, config.constrained);
            let planner = ConstrainedRrtConnect::new(&self.scene, keep, settings)?;
            return match &self.goal {
                RecordedGoal::Joints(q) => planner.plan(&self.start, q),
                RecordedGoal::Tool(pose) => {
                    planner.plan_to_pose(&self.start, pose, &config.ik, config.postures)
                }
            };
        }
        let planner = RrtConnect::new(&self.scene, config.rrt)?;
        match &self.goal {
            RecordedGoal::Joints(q) => planner.plan(&self.start, q),
            RecordedGoal::Tool(pose) => {
                planner.plan_to_pose(&self.start, pose, &config.ik, config.postures)
            }
        }
    }

    fn untimed(&self) -> ExplainConfig {
        let mut config = self.config.clone();
        config.rrt.max_time = None;
        config.constrained.max_time = None;
        config
    }

    /// The plan with one suggestion followed, `why.problems[problem].fixes[fix]`,
    /// and the first ones for the other problems, as they were tried. Fails if
    /// there is no such one.
    pub fn fixed(&self, why: &Explanation, problem: usize, fix: usize) -> RoboticsResult<Self> {
        let mut record = Self {
            why: None,
            ..self.clone()
        };
        for (k, problem_k) in why.problems.iter().enumerate() {
            let one = if k == problem { fix } else { 0 };
            match problem_k.fixes.get(one) {
                Some(fix) => record.follow(&problem_k.reason, fix),
                None if k != problem => {}
                None => return Err(invalid("there is no such suggestion")),
            }
        }
        match problem < why.problems.len() {
            true => Ok(record),
            false => Err(invalid("there is no such problem")),
        }
    }

    fn follow(&mut self, reason: &Reason, fix: &Fix) {
        match fix {
            Fix::Degrees => {
                let of_start = matches!(
                    reason,
                    Reason::StartBeyondLimits(_) | Reason::StartTouches(_)
                );
                let q = match &mut self.goal {
                    RecordedGoal::Joints(q) if !of_start => q,
                    _ => &mut self.start,
                };
                q.iter_mut().for_each(|v| *v = v.to_radians());
            }
            Fix::Millimetres => {
                if let RecordedGoal::Tool(pose) = &mut self.goal {
                    pose.translation.vector *= 1e-3;
                }
            }
            Fix::Start(q) => self.start.clone_from(q),
            Fix::GoalState(q) => self.goal = RecordedGoal::Joints(q.clone()),
            Fix::GoalPose { pose, .. } => self.goal = RecordedGoal::Tool(*pose),
            Fix::AllowPairs(pairs) => {
                for (first, second) in pairs {
                    allow(&mut self.scene, first, second);
                }
            }
            Fix::AllowContact(first, second) => allow(&mut self.scene, first, second),
            Fix::Remove(objects) => {
                for name in objects {
                    self.scene.remove_object(name);
                }
            }
            Fix::MoreIterations(n) => {
                let most = match self.config.constraints.is_empty() {
                    true => &mut self.config.rrt.max_iterations,
                    false => &mut self.config.constrained.max_iterations,
                };
                *most = (*most).max(*n);
            }
            Fix::MorePostures(n) => self.config.postures = self.config.postures.max(*n),
            Fix::Constraint { .. } => change(&mut self.config.constraints, fix),
            Fix::Together(all) => all.iter().for_each(|fix| self.follow(reason, fix)),
        }
    }

    /// The constraints that the tool does not keep at `q`.
    pub fn broken_at(&self, q: &[f64]) -> Vec<BrokenConstraint> {
        crate::explain::broken(
            &self.config.constraints,
            &self.scene.chain().forward_kinematics(q),
        )
    }

    /// States to look at the goal in: the one asked for, or the postures found
    /// for the tool pose, touching or not. If there are none, the one in which
    /// the tool comes nearest to it.
    pub fn goal_states(&self) -> Vec<Vec<f64>> {
        let pose = match &self.goal {
            RecordedGoal::Joints(q) => return vec![q.clone()],
            RecordedGoal::Tool(pose) => pose,
        };
        let (chain, ik) = (self.scene.chain(), &self.config.ik);
        let all = 0..self.config.postures;
        let keep = &self.config.constraints;
        if ik.position_only && !keep.is_empty() {
            let settings = self.config.constrained.clone();
            let planner = ConstrainedRrtConnect::new(&self.scene, keep.clone(), settings);
            let kept = |q: &[f64]| self.broken_at(q).is_empty();
            let found = planner.map(|p| p.goals(&self.start, pose, ik, all.clone(), kept));
            if let Some(found) = found.ok().filter(|f| !f.is_empty()) {
                return found;
            }
        }
        let found = ik_goals(chain, &self.start, pose, ik, all, |_| true);
        if !found.is_empty() {
            return found;
        }
        let nearest = |position_only| {
            let config = IkConfig {
                position_only,
                ..ik.clone()
            };
            nearest_state(chain, pose, &self.start, &config)
        };
        vec![nearest(true)]
    }

    pub fn write(&self, to: impl Write) -> RoboticsResult<()> {
        let mut bytes = Vec::new();
        self.scene.parts().put(&mut bytes);
        self.start.put(&mut bytes);
        self.goal.put(&mut bytes);
        self.config.put(&mut bytes);
        self.why.put(&mut bytes);
        let config = &self.config;
        // Comes last, and only if there is something, as files from before have none.
        let kept = !config.constraints.is_empty();
        put_more(&self.scene, kept, &mut bytes);
        if kept {
            config.constraints.put(&mut bytes);
            config.constrained.put(&mut bytes);
        }
        seal(MAGIC, bytes, to)
    }

    /// Fails if this is not a record of this version, or not a whole one.
    pub fn read(from: impl Read) -> RoboticsResult<Self> {
        let record = unseal(MAGIC, from, |from| {
            let mut record = Self {
                scene: scene_from(from)?,
                start: Code::get(from)?,
                goal: Code::get(from)?,
                config: Code::get(from)?,
                why: Code::get(from)?,
            };
            get_more(&mut record.scene, from)?;
            record.config.constrained = ExplainConfig::default().constrained;
            if !from.is_empty() {
                record.config.constraints = Code::get(from)?;
                record.config.constrained = Code::get(from)?;
            }
            Ok(record)
        })?;
        let dof = record.scene.chain().dof();
        let goal = match &record.goal {
            RecordedGoal::Joints(q) => q.len(),
            RecordedGoal::Tool(_) => dof,
        };
        if record.start.len() != dof || goal != dof {
            return Err(invalid("the states are not of this robot"));
        }
        Ok(record)
    }
}

/// A [`Task`] as it was asked for, with all that it depends on: for tasks what
/// a [`PlanRecord`] is for single motions.
#[derive(Debug, Clone)]
pub struct TaskRecord {
    /// Before the first step.
    pub scene: PlanningScene,
    pub start: Vec<f64>,
    pub gripper: Gripper,
    pub steps: Vec<Step>,
    pub config: TaskConfig,
    /// What [`Task::explain`] said, if it was asked before writing.
    pub why: Option<TaskExplanation>,
}

impl TaskRecord {
    pub fn new(task: &Task<'_>, start: &[f64]) -> Self {
        Self {
            scene: task.scene.clone(),
            start: start.to_vec(),
            gripper: task.gripper.clone(),
            steps: task.steps.clone(),
            config: task.config.clone(),
            why: None,
        }
    }

    /// The task, without the limits of time: these mean something else on
    /// another computer, while iterations are the same everywhere.
    pub fn task(&self) -> RoboticsResult<Task<'_>> {
        let mut config = self.config.clone();
        config.rrt.max_time = None;
        config.constrained.max_time = None;
        Task::new(
            &self.scene,
            self.gripper.clone(),
            self.steps.clone(),
            config,
        )
    }

    /// The same with the reasons, for whoever opens it. See [`Task::explain`].
    pub fn explained(mut self) -> RoboticsResult<Self> {
        let why = self.task()?.explain(&self.start)?;
        self.why = Some(why);
        Ok(self)
    }

    /// Changes the scene as an action of a plan does with the arm at `q`: moves
    /// the fingers this share of their way, or takes or leaves an object. For
    /// looking at a plan; what may touch is not changed.
    pub fn act(
        &self,
        scene: &mut PlanningScene,
        action: &Action,
        share: f64,
        q: &[f64],
    ) -> RoboticsResult<()> {
        match (action, &self.gripper.model) {
            (Action::Fingers { from, to, .. }, Some(model)) => {
                let each = from.iter().zip(to);
                let there = each.map(|((name, a), (_, b))| (name.clone(), a + share * (b - a)));
                move_fingers(scene, model, &there.collect())
            }
            (Action::Attach(object), _) => {
                let hand = scene.chain().link_names().last().cloned();
                scene.attach_object(object, &hand.unwrap_or_default(), q)
            }
            (Action::Detach(object), _) => scene.detach_object(object, q),
            _ => Ok(()),
        }
    }

    pub fn plan(&self) -> RoboticsResult<TaskPlan> {
        self.task()?.plan(&self.start)
    }

    /// The task with one suggestion followed, `why.problems[problem].fixes[fix]`,
    /// and the first ones for the start and the other problems, as they were
    /// tried. Fails if there is no such one.
    pub fn fixed(&self, why: &TaskExplanation, problem: usize, fix: usize) -> RoboticsResult<Self> {
        let chosen = why.problems.get(problem);
        if chosen.and_then(|p| p.fixes.get(fix)).is_none() {
            return Err(invalid("there is no such suggestion"));
        }
        let mut record = self.started(why);
        for (k, problem_k) in why.problems.iter().enumerate() {
            let one = if k == problem { fix } else { 0 };
            if let Some(fix) = problem_k.fixes.get(one) {
                follow(&mut record, fix);
            }
        }
        Ok(record)
    }

    /// The task from a start that is fine, with the first suggestion for each
    /// problem of the one it has.
    pub fn started(&self, why: &TaskExplanation) -> Self {
        let mut record = Self {
            why: None,
            ..self.clone()
        };
        record.follow_start(&why.start);
        record
    }

    pub(crate) fn follow_start(&mut self, problems: &[Problem]) {
        let goal = Goal::Joints(&self.start);
        let config = ExplainConfig::default();
        let mut plan = PlanRecord::new(&self.scene, &self.start, goal, config);
        for problem in problems {
            if let Some(fix) = problem.fixes.first() {
                plan.follow(&problem.reason, fix);
            }
        }
        (self.scene, self.start) = (plan.scene, plan.start);
    }

    pub fn write(&self, to: impl Write) -> RoboticsResult<()> {
        let mut bytes = Vec::new();
        self.scene.parts().put(&mut bytes);
        self.start.put(&mut bytes);
        self.gripper.put(&mut bytes);
        self.steps.put(&mut bytes);
        self.config.put(&mut bytes);
        self.why.put(&mut bytes);
        put_more(&self.scene, false, &mut bytes);
        seal(TASK_MAGIC, bytes, to)
    }

    /// Whether a file starts like one of these.
    pub fn is_one(file: &[u8]) -> bool {
        file.starts_with(TASK_MAGIC)
    }

    /// Fails if this is not a record of this version, or not a whole one.
    pub fn read(from: impl Read) -> RoboticsResult<Self> {
        let record = unseal(TASK_MAGIC, from, |from| {
            let mut record = Self {
                scene: scene_from(from)?,
                start: Code::get(from)?,
                gripper: Code::get(from)?,
                steps: Code::get(from)?,
                config: Code::get(from)?,
                why: Code::get(from)?,
            };
            get_more(&mut record.scene, from)?;
            Ok(record)
        })?;
        if record.start.len() != record.scene.chain().dof() {
            return Err(invalid("the states are not of this robot"));
        }
        // The steps make sense.
        record.task()?;
        Ok(record)
    }
}

/// What came to be stored later: what the arm carries, and joints that follow
/// others. Comes last, and only if there is something: files from before that
/// end there.
fn put_more(scene: &PlanningScene, always: bool, to: &mut Vec<u8>) {
    let chain = scene.chain();
    let segments = chain.segments.iter().enumerate();
    let follows: Vec<(usize, Follows)> = segments
        .filter_map(|(k, segment)| Some((k, segment.follows?)))
        .collect();
    if always || chain.load().is_some() || !follows.is_empty() {
        chain.load().copied().put(to);
        follows.put(to);
    }
}

fn get_more(scene: &mut PlanningScene, from: &mut &[u8]) -> io::Result<()> {
    if from.is_empty() {
        return Ok(());
    }
    let (load, follows): (Option<Load>, Vec<(usize, Follows)>) = Code::get(from)?;
    if !follows.is_empty() && !scene.set_follows(follows) {
        return Err(broken());
    }
    scene.set_load(load).map_err(|_| broken())
}

fn scene_from(from: &mut &[u8]) -> io::Result<PlanningScene> {
    let parts = Parts::get(from)?;
    match makes_sense(&parts) {
        true => Ok(PlanningScene::from_parts(parts)),
        false => Err(broken()),
    }
}

fn seal(magic: &[u8; 8], bytes: Vec<u8>, mut to: impl Write) -> RoboticsResult<()> {
    let mut all = magic.to_vec();
    checksum(&bytes).put(&mut all);
    all.extend(bytes);
    to.write_all(&all).map_err(RoboticsError::IoError)
}

fn unseal<T>(
    magic: &[u8; 8],
    mut from: impl Read,
    read: impl FnOnce(&mut &[u8]) -> io::Result<T>,
) -> RoboticsResult<T> {
    let mut all = Vec::new();
    from.read_to_end(&mut all).map_err(RoboticsError::IoError)?;
    let Some(mut bytes) = all.strip_prefix(magic) else {
        return Err(invalid("not such a record, or one of another version"));
    };
    let sum = u64::get(&mut bytes).map_err(RoboticsError::IoError)?;
    if sum != checksum(bytes) {
        return Err(RoboticsError::IoError(broken()));
    }
    read(&mut bytes).map_err(RoboticsError::IoError)
}

/// Whether everything that is counted is there.
fn makes_sense(parts: &Parts) -> bool {
    let chain = &parts.chain;
    let links = chain.link_names.len();
    let within = |k: usize| k < links;
    let joints = |s: &Segment| s.joint.map_or(true, |j| j < chain.joints.len()) && s.along.0 < 3;
    let mut owned = chain.link_geometry.iter().zip(&chain.owners);
    links == chain.segments.len() + 1
        && chain.segments.iter().all(joints)
        && [
            chain.link_geometry.len(),
            chain.shaped.len(),
            chain.owners.len(),
        ] == [links; 3]
        && owned.all(|(shapes, owners)| shapes.len() == owners.len())
        && chain.carried.iter().all(|c| within(c.1))
        && parts.held.iter().all(|h| within(h.link))
        && (parts.allowed_links.iter()).all(|((a, b), _)| within(*a) && within(*b))
        && parts.allowed_objects.iter().all(|a| within(a.0))
}

fn invalid(what: &str) -> RoboticsError {
    RoboticsError::InvalidParameter(what.to_string())
}

fn broken() -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, "broken record")
}

/// FNV-1a: tells accidents, not intent.
fn checksum(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |sum, &b| {
        (sum ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

/// To bytes and back.
trait Code: Sized {
    fn put(&self, to: &mut Vec<u8>);
    fn get(from: &mut &[u8]) -> io::Result<Self>;
}

macro_rules! numbers {
    ($($t:ty),*) => {$(
        impl Code for $t {
            fn put(&self, to: &mut Vec<u8>) {
                to.extend(self.to_le_bytes());
            }

            fn get(from: &mut &[u8]) -> io::Result<Self> {
                let mut bytes = [0; std::mem::size_of::<$t>()];
                from.read_exact(&mut bytes)?;
                Ok(Self::from_le_bytes(bytes))
            }
        }
    )*};
}

/// Structs field by field. All have to be listed, or it does not compile, after a
/// semicolon those that are written elsewhere.
macro_rules! structs {
    ($($t:ident { $($field:ident),* $(,)? $(; $($later:ident),* $(,)?)? })*) => {$(
        impl Code for $t {
            fn put(&self, to: &mut Vec<u8>) {
                let Self { $($field,)* $($($later: _,)*)? } = self;
                $($field.put(to);)*
            }

            fn get(from: &mut &[u8]) -> io::Result<Self> {
                Ok(Self {
                    $($field: Code::get(from)?,)*
                    $($($later: Default::default(),)*)?
                })
            }
        }
    )*};
}

macro_rules! read {
    ($from:ident) => {
        Code::get($from)?
    };
    ($from:ident $by:ident) => {
        $by($from)?
    };
}

/// Enums likewise, each variant with its number. A field can be read `by` a
/// function of its own.
macro_rules! enums {
    ($($t:ident { $($n:literal $variant:ident { $($field:tt: $name:ident $(by $by:ident)?),* })* })*) => {$(
        impl Code for $t {
            fn put(&self, to: &mut Vec<u8>) {
                match self {
                    $(Self::$variant { $($field: $name),* } => {
                        to.push($n);
                        $($name.put(to);)*
                    })*
                }
            }

            fn get(from: &mut &[u8]) -> io::Result<Self> {
                Ok(match u8::get(from)? {
                    $($n => Self::$variant { $($field: read!(from $($by)?)),* },)*
                    _ => return Err(broken()),
                })
            }
        }
    )*};
}

/// None of them is itself several, or a broken file could go on like that until
/// the stack is full.
fn single_fixes(from: &mut &[u8]) -> io::Result<Vec<Fix>> {
    let several = 11;
    let one = |from: &mut &[u8]| match from.first() == Some(&several) {
        true => Err(broken()),
        false => Fix::get(from),
    };
    (0..usize::get(from)?).map(|_| one(from)).collect()
}

/// Likewise.
fn single_changes(from: &mut &[u8]) -> io::Result<Vec<TaskFix>> {
    let several = 11;
    let one = |from: &mut &[u8]| {
        let at = Vec::get(from)?;
        match from.first() == Some(&several) {
            true => Err(broken()),
            false => Change::get(from).map(|change| TaskFix { at, change }),
        }
    };
    (0..usize::get(from)?).map(|_| one(from)).collect()
}

numbers!(u8, i16, u32, u64, f64);

impl Code for usize {
    fn put(&self, to: &mut Vec<u8>) {
        (*self as u64).put(to);
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        u64::get(from)?.try_into().map_err(|_| broken())
    }
}

impl Code for bool {
    fn put(&self, to: &mut Vec<u8>) {
        to.push(u8::from(*self));
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        Ok(u8::get(from)? != 0)
    }
}

impl Code for String {
    fn put(&self, to: &mut Vec<u8>) {
        self.len().put(to);
        to.extend(self.as_bytes());
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        Self::from_utf8(Code::get(from)?).map_err(|_| broken())
    }
}

impl<T: Code> Code for Option<T> {
    fn put(&self, to: &mut Vec<u8>) {
        self.is_some().put(to);
        if let Some(v) = self {
            v.put(to);
        }
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        Ok(match bool::get(from)? {
            true => Some(T::get(from)?),
            false => None,
        })
    }
}

impl<T: Code> Code for Vec<T> {
    fn put(&self, to: &mut Vec<u8>) {
        self.len().put(to);
        self.iter().for_each(|v| v.put(to));
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        (0..usize::get(from)?).map(|_| T::get(from)).collect()
    }
}

impl<T: Code> Code for [T; 3] {
    fn put(&self, to: &mut Vec<u8>) {
        self.iter().for_each(|v| v.put(to));
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        Ok([T::get(from)?, T::get(from)?, T::get(from)?])
    }
}

impl<A: Code, B: Code> Code for (A, B) {
    fn put(&self, to: &mut Vec<u8>) {
        self.0.put(to);
        self.1.put(to);
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        Ok((A::get(from)?, B::get(from)?))
    }
}

impl<A: Code, B: Code, C: Code> Code for (A, B, C) {
    fn put(&self, to: &mut Vec<u8>) {
        self.0.put(to);
        self.1.put(to);
        self.2.put(to);
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        Ok((A::get(from)?, B::get(from)?, C::get(from)?))
    }
}

impl Code for Vector3<f64> {
    fn put(&self, to: &mut Vec<u8>) {
        [self.x, self.y, self.z].put(to);
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        <[f64; 3]>::get(from).map(Self::from)
    }
}

impl Code for Unit<Vector3<f64>> {
    fn put(&self, to: &mut Vec<u8>) {
        self.into_inner().put(to);
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        <Vector3<f64> as Code>::get(from).map(Self::new_unchecked)
    }
}

impl Code for Matrix3<f64> {
    fn put(&self, to: &mut Vec<u8>) {
        self.iter().for_each(|v| v.put(to));
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        <[Vector3<f64>; 3]>::get(from).map(|columns| Self::from_columns(&columns))
    }
}

impl Code for UnitQuaternion<f64> {
    fn put(&self, to: &mut Vec<u8>) {
        self.coords.iter().for_each(|v| v.put(to));
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        let ([i, j, k], w) = Code::get(from)?;
        // As it was, bit for bit.
        Ok(Self::new_unchecked(Quaternion::new(w, i, j, k)))
    }
}

impl Code for Isometry3<f64> {
    fn put(&self, to: &mut Vec<u8>) {
        self.translation.vector.put(to);
        self.rotation.put(to);
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        let place = Translation3::from(<Vector3<f64> as Code>::get(from)?);
        Ok(Self::from_parts(place, Code::get(from)?))
    }
}

impl Code for Duration {
    fn put(&self, to: &mut Vec<u8>) {
        (self.as_secs(), self.subsec_nanos()).put(to);
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        let (seconds, nanos) = <(u64, u32)>::get(from)?;
        match nanos < 1_000_000_000 {
            true => Ok(Self::new(seconds, nanos)),
            false => Err(broken()),
        }
    }
}

impl Code for Arc<Mesh> {
    fn put(&self, to: &mut Vec<u8>) {
        let triangles = self.triangles();
        triangles.len().put(to);
        triangles.iter().for_each(|t| t.put(to));
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        let made = Mesh::new(Code::get(from)?);
        made.map(Self::new).map_err(|_| broken())
    }
}

impl Code for Arc<RobotModel> {
    fn put(&self, to: &mut Vec<u8>) {
        let RobotModel {
            name,
            links,
            joints,
        } = &**self;
        name.put(to);
        links.put(to);
        joints.put(to);
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        Ok(Self::new(RobotModel {
            name: Code::get(from)?,
            links: Code::get(from)?,
            joints: Code::get(from)?,
        }))
    }
}

impl Code for Arc<Voxels> {
    fn put(&self, to: &mut Vec<u8>) {
        self.size().put(to);
        self.cells.put(to);
    }

    fn get(from: &mut &[u8]) -> io::Result<Self> {
        let (size, cells) = <(f64, Vec<[i16; 3]>)>::get(from)?;
        Ok(Self::new(Voxels::new(cells, size)))
    }
}

structs! {
    Parts {
        chain, objects, held, allowed_links, allowed_objects, allowed_between, padding,
    }
    KinematicChain {
        link_names, segments, joints, link_geometry, carried, shaped, owners, others, tool_offset;
        load,
    }
    Load { at, acceleration }
    Segment {
        origin, joint, fixed, straight, along, align;
        follows,
    }
    Follows { prismatic, multiplier, offset }
    Frame { axes, origin }
    ChainJoint {
        name, prismatic, continuous, lower, upper, max_velocity, max_acceleration, max_jerk,
    }
    CollisionGeometry { origin, geometry }
    WorldObject { name, shape, pose }
    Held { name, shape, link, grip }
    ExplainConfig { ik, rrt, postures, furthest; constraints, constrained }
    BrokenConstraint { index, constraint, off }
    IkConfig {
        position_tolerance, orientation_tolerance, position_only, max_iterations, max_restarts,
        max_step, seed,
    }
    RrtConnectConfig { range, max_iterations, shortcut_iterations, max_time, seed }
    Explanation { problems }
    Problem { reason, fixes }
    BeyondLimit { joint, position, lower, upper }
    Contact { first, second, distance }
    Gripper { model, links, open, closed, fingers }
    Link { name, collisions }
    Joint { name, joint_type, parent, child, origin, axis, limits, mimic }
    JointLimits { lower, upper, velocity, effort }
    Mimic { joint, multiplier, offset }
    Straight { direction, length }
    TaskConfig { postures, max_combinations, ik, cartesian, rrt, constrained, timing }
    CartesianConfig {
        eef_step, max_rotation_step, jump_threshold, relative_jump_threshold, ik,
    }
    ConstrainedRrtConnectConfig {
        step, max_iterations, max_nodes, projection_iterations, shortcut_iterations, max_time,
        seed,
    }
    TimeParameterizationConfig {
        max_deviation, path_step, sample_period, velocity_scaling, acceleration_scaling,
    }
    TaskExplanation { start, problems, enough }
    TaskProblem { causes, fixes }
    Cause { at, name, obstacles }
    Seen { obstacle, ways, sight }
    Sight { q, fingers, placed, held, goal, touching }
    TaskFix { at, change }
}

enums! {
    RecordedGoal {
        0 Joints { 0: q }
        1 Tool { 0: pose }
    }
    Geometry {
        0 Sphere { radius: radius }
        1 Box { size: size }
        2 Cylinder { radius: radius, length: length }
        3 Capsule { radius: radius, length: length }
        4 Mesh { filename: filename, scale: scale, mesh: mesh }
    }
    Shape {
        0 Sphere { radius: radius }
        1 Capsule { half_length: half_length, radius: radius }
        2 Box { half_extents: half_extents }
        3 Mesh { 0: mesh }
        4 Voxels { 0: voxels }
    }
    DisableReason {
        0 Adjacent {}
        1 Default {}
        2 Never {}
        3 User {}
    }
    Reason {
        0 AlwaysTouch { 0: pairs }
        1 StartBeyondLimits { 0: joints }
        2 StartTouches { 0: contacts }
        3 GoalBeyondLimits { 0: joints }
        4 GoalStateTouches { 0: contacts }
        5 OutOfReach { short: short, away: away }
        6 CannotTurnThatWay { angle: angle }
        7 GoalTouches { postures: postures, pairs: pairs }
        8 NoWay { iterations: iterations }
        9 StartBreaks { 0: broken }
        10 GoalBreaks { 0: broken }
        11 NoWayKeeping { iterations: iterations }
    }
    Fix {
        0 Degrees {}
        1 Millimetres {}
        2 Start { 0: q }
        3 GoalState { 0: q }
        4 GoalPose { pose: pose, moved: moved, turned: turned }
        5 AllowPairs { 0: pairs }
        6 AllowContact { 0: first, 1: second }
        7 Remove { 0: objects }
        8 MoreIterations { 0: iterations }
        9 MorePostures { 0: postures }
        10 Constraint { index: index, was: was, now: now }
        11 Together { 0: all by single_fixes }
    }
    ToolConstraint {
        0 Axis { axis: axis, direction: direction, tolerance: tolerance }
        1 Orientation { target: target, tolerance: tolerance }
        2 Position { centre: centre, half_extents: half_extents }
    }
    JointType {
        0 Revolute {}
        1 Continuous {}
        2 Prismatic {}
        3 Fixed {}
        4 Floating {}
        5 Planar {}
    }
    Direction {
        0 Tool { 0: way }
        1 Base { 0: way }
    }
    Target {
        0 Joints { 0: states }
        1 Tool { 0: poses }
        2 Grasp { object: object, grasps: grasps }
        3 Place { poses: poses, on: on }
    }
    Step {
        0 Move { to: target, arrive: arrive, keep_upright: keep_upright }
        1 Straight { 0: way }
        2 Fingers { 0: joints }
        3 Grasp { 0: object }
        4 Release {}
        5 AnyOf { 0: lists }
    }
    Obstacle {
        0 StillTouches { 0: pairs }
        1 BeyondLimits { 0: joints }
        2 Inside { 0: object, 1: others }
        3 OutOfReach { short: short }
        4 CannotTurnThatWay {}
        5 Touches { 0: pairs }
        6 StopsShort { reached: reached, least: least, pairs: pairs }
        7 NotClear { 0: pairs }
        8 FingersTouch { 0: pairs }
        9 NoGrip { touching: touching, needed: needed }
        10 NotUpright {}
        11 NoWay {}
        12 NoTargets {}
    }
    Change {
        0 OpenFingers {}
        1 BackOff { 0: way }
        2 Length { 0: least, 1: most }
        3 MoveTargets { 0: by }
        4 TurnTargets { 0: by }
        5 MoveGrasps { 0: by }
        6 MoveObject { 0: object, 1: by }
        7 Tilt { 0: by }
        8 Allow { 0: first, 1: second }
        9 Remove { 0: objects }
        10 TryHarder { postures: postures, iterations: iterations }
        11 Together { 0: all by single_changes }
    }
}

#[cfg(test)]
mod tests {
    use nalgebra::Point3;

    use super::*;
    use crate::sample_robots::ARM6_URDF;

    const HOME: [f64; 6] = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];

    fn boxed(name: &str, half: [f64; 3], at: [f64; 3]) -> WorldObject {
        let half_extents = half.into();
        let at = Isometry3::translation(at[0], at[1], at[2]);
        WorldObject::new(name, Shape::Box { half_extents }, at)
    }

    fn scene() -> PlanningScene {
        let model = RobotModel::from_urdf_str(ARM6_URDF).unwrap();
        let mut scene = PlanningScene::new(model.chain("base_link", "tool0").unwrap());
        scene.generate_collision_matrix(2_000, 0.95, 1);
        scene.add_object(boxed("table", [0.2, 0.6, 0.1], [0.55, 0.0, 0.1]));
        scene
    }

    fn down(x: f64, y: f64, z: f64) -> Isometry3<f64> {
        let turn = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
        Isometry3::from_parts([x, y, z].into(), turn)
    }

    fn again(record: &PlanRecord) -> PlanRecord {
        let mut file = Vec::new();
        record.write(&mut file).unwrap();
        PlanRecord::read(&file[..]).unwrap()
    }

    #[test]
    fn several_at_once_come_back_but_not_in_each_other() {
        let remove = Fix::Remove(vec!["table".into()]);
        let both = Fix::Together(vec![remove.clone(), Fix::MorePostures(32)]);
        let read = |fix: &Fix| {
            let mut bytes = Vec::new();
            fix.put(&mut bytes);
            Fix::get(&mut &bytes[..])
        };
        assert_eq!(read(&both).unwrap(), both);
        assert!(read(&Fix::Together(vec![both.clone()])).is_err());

        let fix = |change| TaskFix {
            at: vec![2],
            change,
        };
        let read = |change: &Change| {
            let mut bytes = Vec::new();
            change.put(&mut bytes);
            Change::get(&mut &bytes[..])
        };
        let changes = [Change::OpenFingers, Change::Tilt(None)].map(fix).to_vec();
        let changes = Change::Together(changes);
        assert_eq!(read(&changes).unwrap(), changes);
        assert!(read(&Change::Together(vec![fix(changes)])).is_err());

        let mut record = PlanRecord::new(&scene(), &HOME, Goal::Joints(&HOME), Default::default());
        record.why = Some(Explanation {
            problems: vec![Problem {
                reason: Reason::NoWay { iterations: 1 },
                fixes: vec![both],
            }],
        });
        let record = again(&record);
        let why = record.why.as_ref().unwrap();
        let fixed = record.fixed(why, 0, 0).unwrap();
        assert!(fixed.scene.objects().is_empty() && fixed.config.postures == 32);
    }

    #[test]
    fn everything_comes_back() {
        let mut scene = scene();
        // One of each kind, and something in the hand.
        let corner = |x, y, z| Vector3::new(x, y, z);
        let (a, b, c) = (
            corner(0.0, 0.0, 0.0),
            corner(0.1, 0.0, 0.0),
            corner(0.0, 0.1, 0.0),
        );
        let d = corner(0.0, 0.0, 0.1);
        let mesh = Mesh::new(vec![[a, c, b], [a, b, d], [b, c, d], [c, a, d]]).unwrap();
        let points: Vec<_> = (0..50)
            .map(|k| Point3::new(-0.5, 0.01 * f64::from(k), 0.5))
            .collect();
        let voxels = Voxels::from_points(&points, 0.02).unwrap();
        let at = Isometry3::translation(-0.4, -0.4, 0.3);
        let capsule = Shape::Capsule {
            half_length: 0.1,
            radius: 0.03,
        };
        for (name, shape, at) in [
            ("mesh", Shape::Mesh(mesh.into()), at),
            ("seen", Shape::Voxels(voxels.into()), Isometry3::identity()),
            ("pipe", capsule, Isometry3::translation(0.0, -0.7, 0.6)),
            (
                "ball",
                Shape::Sphere { radius: 0.05 },
                Isometry3::translation(0.0, 0.7, 0.9),
            ),
        ] {
            scene.add_object(WorldObject::new(name, shape, at));
        }
        let tool = scene.chain().forward_kinematics(&HOME);
        let part = Shape::Box {
            half_extents: Vector3::repeat(0.01),
        };
        scene.add_object(WorldObject::new("part", part, tool));
        scene.allow_object_collision("tool0", "part").unwrap();
        scene.allow_objects_touching("part", "table");
        scene.attach_object("part", "tool0", &HOME).unwrap();
        scene.set_padding(0.002);
        let config = ExplainConfig {
            rrt: RrtConnectConfig {
                max_time: Some(Duration::from_millis(1500)),
                ..Default::default()
            },
            ..Default::default()
        };
        let record = PlanRecord::new(&scene, &HOME, Goal::Tool(&down(0.45, 0.25, 0.3)), config);
        let read = again(&record);
        assert_eq!(read.scene.parts(), scene.parts());
        assert_eq!(
            (&read.start, &read.goal, &read.config, &read.why),
            (&record.start, &record.goal, &record.config, &None)
        );
        let held = read.scene.held_objects(&HOME);
        assert_eq!((held.len(), &held[0].name[..]), (1, "part"));
        assert!((held[0].pose.translation.vector - tool.translation.vector).norm() < 1e-12);
        // The same distances and the same plan, bit for bit.
        let mut q = HOME;
        for _ in 0..20 {
            q[1] += 0.07;
            assert_eq!(
                read.scene.min_distance(&q).to_bits(),
                scene.min_distance(&q).to_bits()
            );
            assert_eq!(read.scene.contacts(&q), scene.contacts(&q));
        }
        assert_eq!(read.plan().ok(), record.plan().ok());
    }

    #[test]
    fn failures_can_be_looked_into() {
        let scene = scene();
        let beyond = {
            let mut q = HOME;
            q[2] = 2.7;
            q
        };
        let degrees = HOME.map(f64::to_degrees);
        let far = down(1.4, 0.2, 0.5);
        for (start, goal) in [
            (HOME, Goal::Tool(&down(0.45, 0.25, 0.17))),
            (HOME, Goal::Tool(&far)),
            (HOME, Goal::Tool(&down(450.0, 250.0, 300.0))),
            (beyond, Goal::Tool(&down(0.45, 0.25, 0.17))),
            (HOME, Goal::Joints(&degrees)),
            (degrees, Goal::Joints(&HOME)),
        ] {
            let record = PlanRecord::new(&scene, &start, goal, ExplainConfig::default());
            let record = again(&record.explained().unwrap());
            assert!(record.plan().is_err());
            assert!(!record.goal_states().is_empty());
            let why = record.why.as_ref().unwrap();
            assert!(!why.problems.is_empty());
            for (k, problem) in why.problems.iter().enumerate() {
                for (n, fix) in problem.fixes.iter().enumerate() {
                    let fixed = record.fixed(why, k, n).unwrap();
                    let (path, _) = fixed.plan().unwrap_or_else(|e| panic!("{fix}: {e}"));
                    assert!(fixed.scene.is_path_valid(&path), "{fix}");
                }
                assert!(record.fixed(why, k, problem.fixes.len()).is_err());
            }
            assert!(record.fixed(why, why.problems.len(), 0).is_err());
        }
    }

    /// A table with a wall across it, and a cup that must not tilt by more than
    /// this \[rad\].
    fn with_a_cup(tilt: f64) -> (PlanningScene, ExplainConfig) {
        let mut scene = scene();
        scene.add_object(boxed("wall", [0.3, 0.02, 0.15], [0.55, 0.0, 0.35]));
        let config = ExplainConfig {
            constraints: vec![ToolConstraint::keep_upright(&down(0.0, 0.0, 0.0), tilt)],
            ..Default::default()
        };
        (scene, config)
    }

    const LEFT: [f64; 6] = [-0.7, 0.55, 1.35, 0.0, std::f64::consts::PI - 1.9, 0.0];

    #[test]
    fn failures_with_constraints_can_be_looked_into() {
        let (scene, config) = with_a_cup(0.05);
        let mut higher = scene.clone();
        higher.add_object(boxed("top", [0.3, 0.02, 0.05], [0.55, 0.0, 0.55]));
        let there = down(0.4, 0.25, 0.36);
        let turned = |by: f64| there * UnitQuaternion::new(Vector3::x() * by);
        let mut tilted = LEFT;
        tilted[4] += 0.2;
        let mut across = LEFT;
        across[0] = 0.7;
        let mut leaning = across;
        leaning[4] -= 0.15;
        let mut around = config.clone();
        let ToolConstraint::Axis { direction, .. } = &mut around.constraints[0] else {
            unreachable!()
        };
        *direction = -*direction;
        let place = |centre, half: [f64; 3]| ExplainConfig {
            constraints: vec![ToolConstraint::Position {
                centre: Isometry3::translation(0.4, centre, 0.4),
                half_extents: half.into(),
            }],
            ..config.clone()
        };
        let still = ExplainConfig {
            constraints: vec![ToolConstraint::Orientation {
                target: scene.chain().forward_kinematics(&LEFT).rotation,
                tolerance: 0.05,
            }],
            ..config.clone()
        };
        type Is = fn(&Reason) -> bool;
        type Case<'a> = (&'a str, [f64; 6], Goal<'a>, &'a ExplainConfig, Is, usize);
        let start: Is = |r| matches!(r, Reason::StartBreaks(_));
        let goal: Is = |r| matches!(r, Reason::GoalBreaks(_));
        let way: Is = |r| matches!(r, Reason::NoWayKeeping { .. });
        let cases: [Case; 9] = [
            (
                "tilted start",
                tilted,
                Goal::Tool(&there),
                &config,
                start,
                1,
            ),
            (
                "tilted goal",
                LEFT,
                Goal::Tool(&turned(0.4)),
                &config,
                goal,
                1,
            ),
            (
                "tilted goal state",
                LEFT,
                Goal::Joints(&leaning),
                &config,
                goal,
                1,
            ),
            ("upside down", LEFT, Goal::Tool(&there), &around, start, 1),
            (
                "start outside",
                LEFT,
                Goal::Tool(&there),
                &place(0.5, [0.5, 0.7, 0.5]),
                start,
                1,
            ),
            (
                "goal outside",
                LEFT,
                Goal::Tool(&there),
                &place(-0.3, [0.5, 0.5, 0.6]),
                goal,
                1,
            ),
            (
                "below the wall",
                LEFT,
                Goal::Tool(&there),
                &place(0.0, [0.15, 0.9, 0.125]),
                way,
                1,
            ),
            ("turned goal", LEFT, Goal::Tool(&there), &still, goal, 1),
            ("fine", LEFT, Goal::Tool(&there), &config, start, 0),
        ];
        for (name, q, to, config, is, problems) in cases {
            let clock = std::time::Instant::now();
            let scene = if name == "below the wall" {
                &higher
            } else {
                &scene
            };
            let record = PlanRecord::new(scene, &q, to, config.clone());
            let record = again(&record.explained().unwrap());
            let why = record.why.as_ref().unwrap();
            println!("== {name} {:?}\n{why}\n", clock.elapsed());
            assert_eq!(record.plan().is_err(), problems > 0, "{name}");
            assert_eq!(why.problems.len(), problems, "{name}");
            for (k, problem) in why.problems.iter().enumerate() {
                assert!(is(&problem.reason) && !problem.fixes.is_empty(), "{name}");
                for (n, fix) in problem.fixes.iter().enumerate() {
                    let fixed = record.fixed(why, k, n).unwrap();
                    let (path, _) = fixed
                        .plan()
                        .unwrap_or_else(|e| panic!("{name}, {fix}: {e}"));
                    assert!(fixed.scene.is_path_valid(&path), "{name}, {fix}");
                }
            }
        }
    }

    /// Four joints: the place of the tool is asked for, and how it is turned
    /// only by the constraint.
    #[test]
    fn arms_with_few_joints_keep_constraints() {
        let model = RobotModel::from_urdf_str(ARM6_URDF).unwrap();
        let mut scene = PlanningScene::new(model.chain("base_link", "link4").unwrap());
        scene.generate_collision_matrix(2_000, 0.95, 1);
        let start = &LEFT[..4];
        let from = scene.chain().forward_kinematics(start);
        let mut config = ExplainConfig {
            constraints: vec![ToolConstraint::keep_upright(&from, 0.05)],
            ..Default::default()
        };
        config.ik.position_only = true;
        let to = nalgebra::UnitQuaternion::new(Vector3::z() * 1.4) * from;
        let plan = |goal: &Isometry3<f64>| {
            let goal = Goal::Tool(goal);
            PlanRecord::new(&scene, start, goal, config.clone())
        };
        let record = plan(&to);
        let (path, _) = record.plan().unwrap();
        assert!(path.iter().all(|q| record.broken_at(q).is_empty()));
        let kept = |q: &Vec<f64>| record.broken_at(q).is_empty();
        assert!(record.goal_states().iter().all(kept));
        assert!(record.explained().unwrap().why.unwrap().problems.is_empty());

        // It gets there as well, but not upright.
        let mut far = to;
        far.translation.vector.z -= 0.15;
        let record = plan(&far).explained().unwrap();
        let why = record.why.as_ref().unwrap();
        println!("{why}");
        assert!(matches!(
            why.problems[..],
            [Problem {
                reason: Reason::GoalBreaks(_),
                ..
            }]
        ));
        assert!(!why.problems[0].fixes.is_empty());
        for n in 0..why.problems[0].fixes.len() {
            assert!(record.fixed(why, 0, n).unwrap().plan().is_ok(), "{n}");
        }
    }

    #[test]
    fn joints_that_follow_others_come_back() {
        let model = RobotModel::from_urdf_str(crate::robot_model::tests::LINKAGE).unwrap();
        let chain = model.chain("base", "d").unwrap();
        let scene = PlanningScene::new(chain.clone());
        let goal = Goal::Joints(&[0.5, 0.0]);
        let record = PlanRecord::new(&scene, &[0.0, 0.0], goal, ExplainConfig::default());
        let mut file = Vec::new();
        record.write(&mut file).unwrap();
        let back = PlanRecord::read(&file[..]).unwrap();
        assert_eq!(back.scene.chain(), &chain);
    }

    #[test]
    fn a_load_comes_back_and_files_without_stay_the_same() {
        let goal = down(0.45, 0.25, 0.3);
        let record = |scene: &PlanningScene| {
            PlanRecord::new(scene, &HOME, Goal::Tool(&goal), Default::default())
        };
        let mut scene = scene();
        let bytes = |record: &PlanRecord| {
            let mut file = Vec::new();
            record.write(&mut file).unwrap();
            file.len()
        };
        let before = bytes(&record(&scene));
        assert_eq!(again(&record(&scene)).scene.chain().load(), None);
        let load = Load::resting(Vector3::new(0.0, 0.1, 0.2), 0.3, 0.05).unwrap();
        scene.set_load(Some(load)).unwrap();
        // That there is one, four numbers, and that no joint follows another.
        assert_eq!(bytes(&record(&scene)), before + 1 + 32 + 8);
        assert_eq!(again(&record(&scene)).scene.chain().load(), Some(&load));
    }

    #[test]
    fn broken_files_are_told() {
        let goal = down(0.45, 0.25, 0.3);
        let record = PlanRecord::new(&scene(), &HOME, Goal::Tool(&goal), Default::default());
        let mut file = Vec::new();
        record.write(&mut file).unwrap();
        assert!(PlanRecord::read(&b"something else"[..]).is_err());
        assert!(PlanRecord::read(&file[..file.len() - 1]).is_err());
        for k in (0..file.len()).step_by(97) {
            let mut spoiled = file.clone();
            spoiled[k] ^= 4;
            assert!(PlanRecord::read(&spoiled[..]).is_err());
        }
    }
}
