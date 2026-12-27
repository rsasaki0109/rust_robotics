//! Tasks of several steps in any order, like the MoveIt Task Constructor.
//!
//! A [`Task`] is a list of [`Step`]s: moving the arm or the fingers, grasping
//! and releasing objects, and choices between lists of further steps. Most of
//! them can be done in many ways: with other grasps, arm postures or places.
//! [`Task::plan`] looks for ways that fit together.
//!
//! What a step does limits those after it, e.g. the grasp decides how an object
//! can be put down. So the ends of all motions are worked out first, with the
//! straight motions there, which takes little time. The long free motions
//! between them come last. If there is none, only the choices that it depends
//! on are taken back, and the motions before them are kept.
//!
//! ```
//! # use nalgebra::{Isometry3, Vector3};
//! # use rust_robotics_manipulation::{sample_robots::ARM6_URDF, *};
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let model = RobotModel::from_urdf_str(ARM6_URDF)?;
//! # let mut scene = PlanningScene::new(model.chain("base_link", "tool0")?);
//! let half_extents = Vector3::new(0.02, 0.03, 0.05);
//! let mut add = |name: &str, half_extents, at: [f64; 3]| {
//!     let at = Isometry3::translation(at[0], at[1], at[2]);
//!     scene.add_object(WorldObject::new(name, Shape::Box { half_extents }, at));
//! };
//! add("table", Vector3::new(0.2, 0.6, 0.1), [0.55, 0.0, 0.1]);
//! add("part", half_extents, [0.5, -0.3, 0.25]);
//! add("other", half_extents, [0.5, 0.1, 0.25]);
//! # scene.generate_collision_matrix(2000, 0.95, 1);
//! let grasps = box_grasps(&half_extents, 0.08, 0.02);
//! // Onto the other part.
//! let place = Isometry3::translation(0.0, 0.0, 0.1);
//! let mut steps = pick("part", grasps, (0.03, 0.1), (0.02, 0.05));
//! steps.extend(put(vec![place], Some("other"), (0.02, 0.05), (0.03, 0.1)));
//! // This hand has no fingers that move.
//! let gripper = Gripper::fixed(&["gripper", "link6"]);
//! let task = Task::new(&scene, gripper, steps, TaskConfig::default())?;
//! let plan = task.plan(&[-1.0, 0.3, 1.2, 0.0, 1.0, 0.0])?;
//! assert!(plan.duration() < 10.0);
//! # Ok(())
//! # }
//! ```

use std::cell::RefCell;
use std::sync::Arc;

use nalgebra::{Isometry3, Translation3, Vector3};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::cartesian::{compute_cartesian_path, CartesianConfig};
use crate::collision::{PlanningScene, Shape, WorldObject, MOTION_MARGIN};
use crate::constrained::{ConstrainedRrtConnect, ConstrainedRrtConnectConfig, ToolConstraint};
use crate::explain::beyond_limits;
use crate::ik::{nearest_state, solve_ik, IkConfig};
use crate::planner::{ik_goals, max_norm, RrtConnect, RrtConnectConfig};
use crate::robot_model::{JointType, RobotModel};
use crate::task_explain::{Attempt, Obstacle, Sight};
use crate::time_parameterization::{
    parameterize_collision_free, JointTrajectory, TimeParameterizationConfig,
};

/// Things closer to an object than the padding and this \[m\] count as what it
/// stands on; it may reach as deep into them.
pub(crate) const REST: f64 = 0.002;

/// Share of the iterations that the first try of each free motion gets.
pub(crate) const FIRST_TRY: usize = 20;

/// Most states from which a step that cannot be done is looked at again.
const STATES: usize = 16;

/// Fingers stop when they are this close to what they grasp \[m\].
const TOUCH: f64 = 1e-4;

/// Fingers that are this close to an object when the first one touches it
/// touch it as well \[m\].
const GRIP: f64 = 0.002;

/// Things that are this close to each other are at the same place \[m\]: what
/// inverse kinematics may leave, and well below [`MOTION_MARGIN`].
const SAME: f64 = 3e-5;

/// Likewise for turns \[rad\].
const SAME_TURN: f64 = 2e-4;

pub(crate) type Path = Vec<Vec<f64>>;
pub(crate) type Joints = Vec<(String, f64)>;

fn invalid(what: impl Into<String>) -> RoboticsError {
    RoboticsError::InvalidParameter(what.into())
}

fn is_same_pose(a: &Isometry3<f64>, b: &Isometry3<f64>) -> bool {
    (a.translation.vector - b.translation.vector).norm() < SAME
        && a.rotation.angle_to(&b.rotation) < SAME_TURN
}

fn named(joints: &[(&str, f64)]) -> Joints {
    let each = joints.iter();
    each.map(|&(name, at)| (name.to_string(), at)).collect()
}

fn borrowed(joints: &Joints) -> Vec<(&str, f64)> {
    joints.iter().map(|(name, at)| (&name[..], *at)).collect()
}

/// The hand at the end of the arm.
#[derive(Debug, Clone)]
pub struct Gripper {
    pub(crate) model: Option<Arc<RobotModel>>,
    pub(crate) links: Vec<String>,
    pub(crate) open: Joints,
    pub(crate) closed: Joints,
    /// Fingers that have to touch an object to hold it.
    pub(crate) fingers: usize,
}

impl Gripper {
    /// A hand whose fingers are moved by joints that are not on the chain:
    /// `open` and `closed` are their positions at both ends. Joints that mimic
    /// others follow those. The `links` may touch what is grasped, and two of
    /// those that move have to for a grasp to hold.
    pub fn new(
        model: &RobotModel,
        links: &[&str],
        open: &[(&str, f64)],
        closed: &[(&str, f64)],
    ) -> RoboticsResult<Self> {
        let known = |joints: &[(&str, f64)]| {
            joints.iter().all(|(name, at)| {
                let limits = model.joint(name).map(|j| (j.joint_type, j.limits));
                limits.is_some_and(|(kind, limits)| match (kind, limits) {
                    (JointType::Continuous, _) | (_, None) => at.is_finite(),
                    (_, Some(l)) => *at >= l.lower - 1e-9 && *at <= l.upper + 1e-9,
                })
            })
        };
        let same = open.len() == closed.len()
            && open.iter().zip(closed).all(|((a, _), (b, _))| a == b)
            && !open.is_empty();
        if !same || !known(open) || !known(closed) {
            return Err(invalid(
                "a gripper needs the same joints open and closed, within their limits",
            ));
        }
        Ok(Self {
            model: Some(Arc::new(model.clone())),
            open: named(open),
            closed: named(closed),
            fingers: 2,
            ..Self::fixed(links)
        })
    }

    /// A hand of which no fingers are known to move, such as a suction cup:
    /// objects are attached and let go where they are.
    pub fn fixed(links: &[&str]) -> Self {
        Self {
            model: None,
            links: links.iter().map(|l| l.to_string()).collect(),
            open: Vec::new(),
            closed: Vec::new(),
            fingers: 0,
        }
    }

    /// How many links that move have to touch an object to hold it.
    pub fn with_fingers(mut self, fingers: usize) -> Self {
        self.fingers = fingers;
        self
    }
}

/// Which way to go straight; the length does not matter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Direction {
    /// Along the axes of the tool.
    Tool(Vector3<f64>),
    /// Along those of the base.
    Base(Vector3<f64>),
}

impl Direction {
    /// Where the tool gets from `tool` after `by` \[m\].
    fn from(&self, tool: &Isometry3<f64>, by: f64) -> Isometry3<f64> {
        let along = |way: &Vector3<f64>| Translation3::from(way.normalize() * by);
        match self {
            Self::Tool(way) => tool * along(way),
            Self::Base(way) => along(way) * tool,
        }
    }
}

/// A straight motion: at least and if there is room as long as this \[m\].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Straight {
    pub direction: Direction,
    pub length: (f64, f64),
}

impl Straight {
    pub fn tool(way: [f64; 3], length: (f64, f64)) -> Self {
        let direction = Direction::Tool(way.into());
        Self { direction, length }
    }

    pub fn base(way: [f64; 3], length: (f64, f64)) -> Self {
        let direction = Direction::Base(way.into());
        Self { direction, length }
    }

    fn is_valid(&self) -> bool {
        let (Direction::Tool(way) | Direction::Base(way)) = self.direction;
        let (least, most) = self.length;
        way.norm().is_normal() && 0.0 < least && least <= most && most.is_finite()
    }
}

/// Where a [`Step::Move`] ends. Any of those given will do.
#[derive(Debug, Clone, PartialEq)]
pub enum Target {
    /// States of the arm.
    Joints(Vec<Vec<f64>>),
    /// Poses of the tool.
    Tool(Vec<Isometry3<f64>>),
    /// Poses of the tool relative to an object, wherever it is by then. The
    /// hand may touch that from there on, until the next step of this kind.
    Grasp {
        object: String,
        grasps: Vec<Isometry3<f64>>,
    },
    /// Poses of the object that is held, in the base frame or relative to
    /// another object. It may touch what it stands on there.
    Place {
        poses: Vec<Isometry3<f64>>,
        on: Option<String>,
    },
}

/// Part of a [`Task`].
#[derive(Debug, Clone, PartialEq)]
pub enum Step {
    /// Any motion of the arm to a target.
    Move {
        to: Target,
        /// The last part of the way is straight.
        arrive: Option<Straight>,
        /// Keep the z axis of the object that is held within this angle of
        /// straight up until then \[rad\].
        keep_upright: Option<f64>,
    },
    /// A straight motion from wherever the arm is. The object that is held may
    /// touch what it stood on at first.
    Straight(Straight),
    /// Move the fingers, or other joints that are not on the chain.
    Fingers(Vec<(String, f64)>),
    /// Close the fingers until they touch the object, and hold it.
    Grasp(String),
    /// Let go of the object that is held and open the fingers.
    Release,
    /// Go on with one of these lists of steps.
    AnyOf(Vec<Vec<Step>>),
}

impl Step {
    /// Any motion to a target.
    pub fn go(to: Target) -> Self {
        Self::Move {
            to,
            arrive: None,
            keep_upright: None,
        }
    }

    /// What it does, in a few words.
    pub fn name(&self) -> String {
        match self {
            Self::Move { to, .. } => match to {
                Target::Joints(_) => "move to a state".to_string(),
                Target::Tool(_) => "move the tool".to_string(),
                Target::Grasp { object, .. } => format!("reach a grasp of '{object}'"),
                Target::Place { on: Some(on), .. } => format!("put the object on '{on}'"),
                Target::Place { .. } => "put the object down".to_string(),
            },
            Self::Straight(_) => "move straight".to_string(),
            Self::Fingers(_) => "move the fingers".to_string(),
            Self::Grasp(object) => format!("grasp '{object}'"),
            Self::Release => "release".to_string(),
            Self::AnyOf(_) => "choose".to_string(),
        }
    }
}

/// Steps to pick up an object: reach it along the tool's z axis, grasp it and
/// lift it straight up. `grasps` are poses of the tool relative to it. The
/// fingers have to be open before.
pub fn pick(
    object: &str,
    grasps: Vec<Isometry3<f64>>,
    approach: (f64, f64),
    lift: (f64, f64),
) -> Vec<Step> {
    vec![
        Step::Move {
            to: Target::Grasp {
                object: object.to_string(),
                grasps,
            },
            arrive: Some(Straight::tool([0.0, 0.0, 1.0], approach)),
            keep_upright: None,
        },
        Step::Grasp(object.to_string()),
        Step::Straight(Straight::base([0.0, 0.0, 1.0], lift)),
    ]
}

/// Steps to put down what is held: lower it straight to one of the `poses`,
/// relative to the object `on` if there is one, release it and draw the hand
/// back.
pub fn put(
    poses: Vec<Isometry3<f64>>,
    on: Option<&str>,
    lower: (f64, f64),
    retreat: (f64, f64),
) -> Vec<Step> {
    let on = on.map(str::to_string);
    vec![
        Step::Move {
            to: Target::Place { poses, on },
            arrive: Some(Straight::base([0.0, 0.0, -1.0], lower)),
            keep_upright: None,
        },
        Step::Release,
        Step::Straight(Straight::tool([0.0, 0.0, -1.0], retreat)),
    ]
}

/// Parameters of [`Task`].
#[derive(Debug, Clone, PartialEq)]
pub struct TaskConfig {
    /// Attempts at the inverse kinematics of each pose, which may lead to as
    /// many different arm postures.
    pub postures: usize,
    /// Combinations of choices for which the free motions are tried shortly,
    /// and then as many motions for which it is tried hard.
    pub max_combinations: usize,
    pub ik: IkConfig,
    pub cartesian: CartesianConfig,
    /// For the free motions.
    pub rrt: RrtConnectConfig,
    /// For those that keep an object upright.
    pub constrained: ConstrainedRrtConnectConfig,
    pub timing: TimeParameterizationConfig,
}

impl Default for TaskConfig {
    fn default() -> Self {
        Self {
            postures: 6,
            max_combinations: 50,
            ik: IkConfig {
                max_restarts: 3,
                ..IkConfig::default()
            },
            cartesian: CartesianConfig::default(),
            rrt: RrtConnectConfig::default(),
            constrained: ConstrainedRrtConnectConfig::default(),
            timing: TimeParameterizationConfig::default(),
        }
    }
}

/// What happens next in a [`TaskPlan`].
#[derive(Debug, Clone, PartialEq)]
pub enum Action {
    /// A free motion of the arm, from rest to rest.
    Free(JointTrajectory),
    /// A straight motion of the tool, likewise.
    Straight(JointTrajectory),
    /// The fingers move from `from` to `to`, all at the same share of the way.
    Fingers {
        from: Vec<(String, f64)>,
        to: Vec<(String, f64)>,
        /// \[s\]
        duration: f64,
    },
    /// From here on the hand holds the object.
    Attach(String),
    /// From here on it does not.
    Detach(String),
}

impl Action {
    pub fn duration(&self) -> f64 {
        match self {
            Self::Free(trajectory) | Self::Straight(trajectory) => trajectory.duration(),
            Self::Fingers { duration, .. } => *duration,
            _ => 0.0,
        }
    }
}

/// Result of [`Task::plan`].
#[derive(Debug, Clone, PartialEq)]
pub struct TaskPlan {
    /// What to do, one after the other, each with the step that it is from,
    /// counted in the list given to [`Task::new`].
    pub actions: Vec<(usize, Action)>,
    /// For each step of the list and those chosen from, in order, which of the
    /// possible targets or lists it takes. `None` for steps with only one way.
    pub choices: Vec<(usize, Option<usize>)>,
}

impl TaskPlan {
    /// \[s\]
    pub fn duration(&self) -> f64 {
        self.actions.iter().map(|(_, a)| a.duration()).sum()
    }
}

/// Planner for a list of steps in a planning scene.
pub struct Task<'a> {
    pub(crate) scene: &'a PlanningScene,
    pub(crate) gripper: Gripper,
    pub(crate) steps: Vec<Step>,
    pub(crate) config: TaskConfig,
}

impl<'a> Task<'a> {
    /// The scene is that before the first step. Its fingers are where the chain
    /// has them, see [`RobotModel::chain_with`].
    pub fn new(
        scene: &'a PlanningScene,
        gripper: Gripper,
        steps: Vec<Step>,
        config: TaskConfig,
    ) -> RoboticsResult<Self> {
        if config.postures == 0 || config.max_combinations == 0 {
            return Err(invalid("postures and combinations must be positive"));
        }
        let task = Self {
            scene,
            gripper,
            steps,
            config,
        };
        let held: Vec<_> = scene.attached_objects().collect();
        if held.len() > 1 {
            return Err(invalid("the hand holds more than one object"));
        }
        let held = held.first().map(|(name, _)| name.to_string());
        task.check(&task.steps, &[], held)?;
        Ok(task)
    }

    /// Whether the steps make sense in this order. `held` is what the hand
    /// holds before them, and `rest` comes after them.
    fn check(&self, steps: &[Step], rest: &[&[Step]], held: Option<String>) -> RoboticsResult<()> {
        let Some((step, next)) = steps.split_first() else {
            return match rest.split_first() {
                Some((steps, rest)) => self.check(steps, rest, held),
                None => Ok(()),
            };
        };
        let known = |name: &String| {
            let carried = self.scene.attached_objects();
            let there = self.scene.objects().iter().any(|o| o.name == *name)
                || carried.into_iter().any(|(n, _)| n == name);
            match there {
                true => Ok(()),
                false => Err(invalid(format!("no object '{name}' in the scene"))),
            }
        };
        let wrong = |why: &str| Err(invalid(format!("cannot {}: {why}", step.name())));
        let mut now = held.clone();
        match step {
            Step::Move {
                to,
                arrive,
                keep_upright,
            } => {
                if !arrive.map_or(true, |a| a.is_valid()) {
                    return wrong("lengths must be positive and in order");
                }
                if keep_upright.is_some() && held.is_none() {
                    return wrong("there is nothing to keep upright");
                }
                match to {
                    Target::Joints(states) => {
                        let dof = self.scene.chain().dof();
                        if states.iter().any(|q| q.len() != dof) {
                            return wrong("a state needs one value per joint");
                        }
                    }
                    Target::Tool(_) => {}
                    Target::Grasp { object, .. } => {
                        known(object)?;
                        if held.is_some() {
                            return wrong("the hand is not free");
                        }
                    }
                    Target::Place { on, .. } => {
                        if let Some(on) = on {
                            known(on)?;
                        }
                        if held.is_none() || held == *on {
                            return wrong("there is nothing to put there");
                        }
                    }
                }
            }
            Step::Straight(straight) => {
                if !straight.is_valid() {
                    return wrong("lengths must be positive and in order");
                }
            }
            Step::Fingers(joints) => {
                let Some(model) = &self.gripper.model else {
                    return wrong("this gripper has none");
                };
                if held.is_some() {
                    return wrong("they hold something");
                }
                let mut scene = self.scene.clone();
                scene.move_others(model, &borrowed(joints))?;
            }
            Step::Grasp(object) => {
                known(object)?;
                if held.is_some() {
                    return wrong("the hand is not free");
                }
                now = Some(object.clone());
            }
            Step::Release => {
                if held.is_none() {
                    return wrong("there is nothing to release");
                }
                now = None;
            }
            Step::AnyOf(lists) => {
                let mut after = vec![next];
                after.extend(rest);
                for list in lists {
                    self.check(list, &after, held.clone())?;
                }
                return Ok(());
            }
        }
        self.check(next, rest, now)
    }

    /// The first plan that is found.
    pub fn plan(&self, start: &[f64]) -> RoboticsResult<TaskPlan> {
        Ok(self.plan_several(start, 1)?.remove(0))
    }

    /// Up to `count` different plans, the quickest first. They differ in the
    /// first choice that there is, or in later ones once those are used up.
    pub fn plan_several(&self, start: &[f64], count: usize) -> RoboticsResult<Vec<TaskPlan>> {
        if !self.scene.is_state_valid(start) {
            return Err(RoboticsError::PlanningError(
                "start state is invalid".to_string(),
            ));
        }
        let search = Search::new(self, start)?;
        let mut plans = search.plans(count, &[FIRST_TRY, 1])?;
        if plans.is_empty() {
            return Err(RoboticsError::PlanningError(search.why()));
        }
        plans.sort_by(|a, b| a.duration().total_cmp(&b.duration()));
        Ok(plans)
    }
}

/// The object in the hand.
#[derive(Clone)]
pub(crate) struct Held {
    pub(crate) item: WorldObject,
    /// Pose of the object relative to the tool.
    grip: Isometry3<f64>,
}

/// How things are after some steps.
#[derive(Clone)]
pub(crate) struct State {
    /// As seen by free motions with an empty hand.
    pub(crate) clear: Arc<PlanningScene>,
    /// With what the hand holds, and with what it may touch.
    pub(crate) now: Arc<PlanningScene>,
    pub(crate) held: Option<Held>,
    pub(crate) q: Vec<f64>,
}

impl State {
    /// The scene of free motions from here on.
    pub(crate) fn free_scene(&self) -> &Arc<PlanningScene> {
        match self.held {
            Some(_) => &self.now,
            None => &self.clear,
        }
    }
}

/// A motion for which the ends are known. It starts wherever the arm is after
/// the node before.
struct Free {
    scene: Arc<PlanningScene>,
    to: Vec<f64>,
    upright: Option<ToolConstraint>,
}

/// What became of a [`Free`] motion.
enum Tried {
    /// With this part of the iterations.
    Failed(usize),
    Found(JointTrajectory),
}

enum Part {
    Straight(Arc<PlanningScene>, Path),
    Done(Action),
}

/// One way to do a step, after others. A [`Step::Move`] leads to the same nodes
/// from all nodes that differ only in how the arm stands.
struct Node<'a> {
    /// The step in the list of the task, and which way it is.
    step: usize,
    choice: Option<usize>,
    /// What comes after, with the step in the list that it belongs to.
    rest: Vec<(usize, &'a Step)>,
    state: State,
    free: Option<Free>,
    /// From each node before it that was tried.
    tried: Vec<(usize, Tried)>,
    parts: Vec<Part>,
    children: Option<Vec<usize>>,
    /// Nothing is left to find here.
    barren: bool,
    /// A plan went through here, so look elsewhere first.
    used: bool,
}

enum Outcome {
    Done(TaskPlan),
    /// The way that this node stands for does not work, which rules out all
    /// that comes after it; or, if it is the node that was asked about,
    /// everything there is after it has been tried.
    Failed(usize),
    /// Enough has been tried.
    Over,
}

/// All that decides what can come next, besides how the arm stands.
struct Situation<'a> {
    /// The first of the steps to come; the others follow from it.
    step: &'a Step,
    clear: Arc<PlanningScene>,
    fingers: Vec<(String, f64)>,
    held: Option<Held>,
}

impl Situation<'_> {
    /// The poses come from inverse kinematics, which leave a little error.
    fn is_same(&self, other: &Self) -> bool {
        let (here, there) = (self.clear.objects(), other.clear.objects());
        let object = |object: &WorldObject| {
            let mut there = there.iter();
            there.any(|o| o.name == object.name && is_same_pose(&o.pose, &object.pose))
        };
        let fingers = self.fingers.iter().zip(&other.fingers);
        let held = match (&self.held, &other.held) {
            (Some(a), Some(b)) => a.item.name == b.item.name && is_same_pose(&a.grip, &b.grip),
            (None, None) => true,
            _ => false,
        };
        std::ptr::eq(self.step, other.step)
            && held
            && self.fingers.len() == other.fingers.len()
            && fingers
                .into_iter()
                .all(|(a, b)| a.0 == b.0 && (a.1 - b.1).abs() < SAME)
            && here.len() == there.len()
            && here.iter().all(object)
    }
}

pub(crate) struct Search<'a> {
    task: &'a Task<'a>,
    nodes: RefCell<Vec<Node<'a>>>,
    /// What there is after a [`Step::Move`] and all that comes after it, from
    /// each situation that it was reached in.
    known: RefCell<Vec<(Situation<'a>, Vec<usize>)>>,
    /// The lines of nodes that plans were found for.
    found: RefCell<Vec<Vec<usize>>>,
    /// The furthest step for which there was no way, and what it is.
    stuck: RefCell<(usize, String)>,
    /// Why each way to do a step does not work, if that was asked for.
    notes: RefCell<Option<Vec<Attempt>>>,
}

/// A straight motion that is not long enough.
struct Cut {
    states: Path,
    /// How far it gets, if there is no contact on the way \[m\].
    reached: f64,
    /// The scene that it was looked at in, if that is another one.
    scene: Option<Box<PlanningScene>>,
}

/// A step that cannot be done, with what is known about it.
pub(crate) struct Stuck<'a> {
    pub(crate) step: &'a Step,
    /// States before it.
    pub(crate) states: Vec<State>,
    pub(crate) attempts: Vec<Attempt>,
}

/// What a step can lead to: the state, the free motion before, the parts after.
pub(crate) struct Way {
    choice: Option<usize>,
    state: State,
    free: Option<Free>,
    parts: Vec<Part>,
}

/// Which target, the scene there, the arm state, and where that puts the object
/// in the hand if it is to be put down.
type End = (usize, Arc<PlanningScene>, Vec<f64>, Option<WorldObject>);

impl Way {
    fn sure(state: State, parts: Vec<Part>) -> Vec<Self> {
        vec![Self {
            choice: None,
            state,
            free: None,
            parts,
        }]
    }
}

impl<'a> Search<'a> {
    pub(crate) fn new(task: &'a Task<'a>, start: &[f64]) -> RoboticsResult<Self> {
        let scene = Arc::new(task.scene.clone());
        let held = match scene.attached_objects().next() {
            Some((name, _)) => {
                let mut put_down = task.scene.clone();
                put_down.detach_object(name, start)?;
                let item = put_down.objects().last().expect("just put there").clone();
                let tool = scene.chain().forward_kinematics(start);
                let grip = tool.inverse() * item.pose;
                Some(Held { item, grip })
            }
            None => None,
        };
        let root = Node {
            step: 0,
            choice: None,
            rest: task.steps.iter().enumerate().collect(),
            state: State {
                clear: scene.clone(),
                now: scene,
                held,
                q: start.to_vec(),
            },
            free: None,
            tried: Vec::new(),
            parts: Vec::new(),
            children: None,
            barren: false,
            used: false,
        };
        Ok(Self {
            task,
            nodes: RefCell::new(vec![root]),
            known: RefCell::default(),
            found: RefCell::default(),
            stuck: RefCell::new((0, "nothing to do".to_string())),
            notes: RefCell::default(),
        })
    }

    /// The furthest step that it got stuck at.
    pub(crate) fn furthest(&self) -> usize {
        self.stuck.borrow().0
    }

    /// Up to `count` plans, in the order in which they are found, with these
    /// parts of the iterations of each free motion, one after the other.
    pub(crate) fn plans(&self, count: usize, parts: &[usize]) -> RoboticsResult<Vec<TaskPlan>> {
        let mut plans: Vec<TaskPlan> = Vec::new();
        for &part in parts {
            let mut tries = self.task.config.max_combinations;
            while plans.len() < count {
                match self.descend(&mut vec![0], part, &mut tries)? {
                    Outcome::Done(plan) => plans.push(plan),
                    // Take back the plans that were found, and look for more.
                    Outcome::Failed(_) if self.take_back() => {}
                    _ => break,
                }
            }
        }
        Ok(plans)
    }

    fn why(&self) -> String {
        let (step, what) = &*self.stuck.borrow();
        format!("step {}: {what}", step + 1)
    }

    fn blame(&self, step: usize, what: String) {
        let mut stuck = self.stuck.borrow_mut();
        if step >= stuck.0 {
            *stuck = (step, what);
        }
    }

    /// Lets ways that plans went through be used again. Whether there were any.
    fn take_back(&self) -> bool {
        let mut any = false;
        for node in self.nodes.borrow_mut().iter_mut() {
            any |= node.used && !node.barren;
            node.used = false;
        }
        any
    }

    fn is_out(&self, before: usize, node: usize, part: usize) -> bool {
        let node = &self.nodes.borrow()[node];
        let failed = |(from, tried): &(usize, Tried)| {
            *from == before && matches!(tried, Tried::Failed(tried) if *tried <= part)
        };
        node.barren || node.used || node.tried.iter().any(failed)
    }

    /// Looks for a plan through a line of nodes from the first one on. Free
    /// motions get one `part` of the iterations, and `tries` is how many
    /// combinations may still be tried.
    fn descend(
        &self,
        line: &mut Vec<usize>,
        part: usize,
        tries: &mut usize,
    ) -> RoboticsResult<Outcome> {
        let node = line[line.len() - 1];
        if self.nodes.borrow()[node].rest.is_empty() {
            return self.connect(line, part, tries);
        }
        let known = self.nodes.borrow()[node].children.clone();
        let children = match known {
            Some(children) => children,
            None => self.expand(node)?,
        };
        for &child in &children {
            if self.is_out(node, child, part) {
                continue;
            }
            line.push(child);
            let outcome = self.descend(line, part, tries)?;
            line.pop();
            match outcome {
                Outcome::Failed(at) if at == child => {}
                Outcome::Done(plan) => {
                    // The next one should differ in the first choice.
                    if children.len() > 1 {
                        self.nodes.borrow_mut()[child].used = true;
                    }
                    return Ok(Outcome::Done(plan));
                }
                outcome => return Ok(outcome),
            }
        }
        let mut nodes = self.nodes.borrow_mut();
        nodes[node].barren = children.iter().all(|&c| nodes[c].barren);
        Ok(Outcome::Failed(node))
    }

    /// Works out the free motions along a combination.
    fn connect(&self, line: &[usize], part: usize, tries: &mut usize) -> RoboticsResult<Outcome> {
        if self.found.borrow().iter().any(|found| found == line) {
            return Ok(Outcome::Failed(line[line.len() - 1]));
        }
        if *tries == 0 {
            return Ok(Outcome::Over);
        }
        *tries -= 1;
        for pair in line.windows(2) {
            let (before, k) = (pair[0], pair[1]);
            let tried = {
                let nodes = self.nodes.borrow();
                let found = |(from, tried): &(usize, Tried)| {
                    *from == before && matches!(tried, Tried::Found(_))
                };
                match &nodes[k].free {
                    Some(free) if !nodes[k].tried.iter().any(found) => {
                        Some(self.free(&nodes[before].state.q, free, part))
                    }
                    _ => None,
                }
            };
            if let Some(found) = tried {
                let failed = found.is_none();
                let tried = found.map_or(Tried::Failed(part), Tried::Found);
                let mut nodes = self.nodes.borrow_mut();
                nodes[k].tried.retain(|(from, _)| *from != before);
                nodes[k].tried.push((before, tried));
                if failed {
                    let step = nodes[k].step;
                    let name = self.task.steps[step].name();
                    self.blame(step, format!("found no way to {name}"));
                    return Ok(Outcome::Failed(k));
                }
            }
        }
        let mut nodes = self.nodes.borrow_mut();
        let mut plan = TaskPlan {
            actions: Vec::new(),
            choices: Vec::new(),
        };
        let timing = &self.task.config.timing;
        for (at, &k) in line.iter().enumerate() {
            let node = &nodes[k];
            for (from, tried) in &node.tried {
                if let Tried::Found(trajectory) = tried {
                    if at > 0 && *from == line[at - 1] {
                        let action = Action::Free(trajectory.clone());
                        plan.actions.push((node.step, action));
                    }
                }
            }
            for action in &node.parts {
                let action = match action {
                    Part::Done(action) => action.clone(),
                    Part::Straight(scene, path) => {
                        match parameterize_collision_free(scene, path, timing) {
                            Ok((trajectory, _)) => Action::Straight(trajectory),
                            Err(_) => {
                                nodes[k].barren = true;
                                return Ok(Outcome::Failed(k));
                            }
                        }
                    }
                };
                plan.actions.push((node.step, action));
            }
            if k != 0 {
                plan.choices.push((node.step, node.choice));
            }
        }
        self.found.borrow_mut().push(line.to_vec());
        Ok(Outcome::Done(plan))
    }

    fn free(&self, from: &[f64], free: &Free, part: usize) -> Option<JointTrajectory> {
        let config = &self.task.config;
        if let Some(upright) = &free.upright {
            let settings = ConstrainedRrtConnectConfig {
                max_iterations: (config.constrained.max_iterations / part).max(1),
                ..config.constrained.clone()
            };
            let planner =
                ConstrainedRrtConnect::new(&free.scene, vec![upright.clone()], settings).ok()?;
            let (path, _) = planner.plan(from, &free.to).ok()?;
            return Some(planner.parameterize(&path, &config.timing).ok()?.0);
        }
        let settings = RrtConnectConfig {
            max_iterations: (config.rrt.max_iterations / part).max(1),
            ..config.rrt.clone()
        };
        let planner = RrtConnect::new(&free.scene, settings).ok()?;
        let (path, _) = planner.plan(from, &free.to).ok()?;
        let timed = parameterize_collision_free(&free.scene, &path, &config.timing);
        Some(timed.ok()?.0)
    }

    /// Finds the ways to do the next step after a node.
    fn expand(&self, node: usize) -> RoboticsResult<Vec<usize>> {
        let (step, (index, rest), state) = {
            let nodes = self.nodes.borrow();
            let (first, rest) = nodes[node].rest.split_first().expect("there is a step");
            (first.1, (first.0, rest.to_vec()), nodes[node].state.clone())
        };
        // The arm may touch what it was allowed to before, but not in a free
        // motion with an empty hand.
        let mut situation = None;
        if matches!(step, Step::Move { .. }) {
            let scene = state.free_scene();
            // Without the room for a motion none leads away from here.
            if !scene.is_motion_valid(&state.q, &state.q) {
                self.blame(index, format!("in contact before: {}", step.name()));
                self.nodes.borrow_mut()[node].children = Some(Vec::new());
                return Ok(Vec::new());
            }
            let here = Situation {
                step,
                clear: state.clear.clone(),
                fingers: scene.chain().other_joints().to_vec(),
                held: state.held.clone(),
            };
            let known = self.known.borrow();
            let same = known.iter().find(|(there, _)| there.is_same(&here));
            if let Some((_, children)) = same {
                let children = self.nearest(&state.q, children.clone());
                self.nodes.borrow_mut()[node].children = Some(children.clone());
                return Ok(children);
            }
            situation = Some(here);
        }
        let mut nodes = Vec::new();
        let new = |way: Way, rest: Vec<(usize, &'a Step)>| Node {
            step: index,
            choice: way.choice,
            rest,
            state: way.state,
            free: way.free,
            tried: Vec::new(),
            parts: way.parts,
            children: None,
            barren: false,
            used: false,
        };
        if let Step::AnyOf(lists) = step {
            for (choice, list) in lists.iter().enumerate() {
                let mut all: Vec<_> = list.iter().map(|s| (index, s)).collect();
                all.extend(&rest);
                let mut way = Way::sure(state.clone(), Vec::new()).remove(0);
                way.choice = Some(choice);
                nodes.push(new(way, all));
            }
        } else {
            let ways = self.ways(step, &state)?;
            if ways.is_empty() {
                self.blame(index, format!("no way to {}", step.name()));
            }
            nodes.extend(ways.into_iter().map(|way| new(way, rest.clone())));
        }
        let mut all = self.nodes.borrow_mut();
        let children: Vec<usize> = (all.len()..all.len() + nodes.len()).collect();
        all.extend(nodes);
        drop(all);
        let mut children = children;
        if let Some(situation) = situation {
            self.known.borrow_mut().push((situation, children.clone()));
            children = self.nearest(&state.q, children);
        }
        self.nodes.borrow_mut()[node].children = Some(children.clone());
        Ok(children)
    }

    /// Those that the arm gets to with the least motion first.
    fn nearest(&self, q: &[f64], mut children: Vec<usize>) -> Vec<usize> {
        let nodes = self.nodes.borrow();
        let away = |child: &usize| {
            let free = nodes[*child].free.as_ref();
            free.map_or(0.0, |free| max_norm(q, &free.to))
        };
        children.sort_by(|a, b| away(a).total_cmp(&away(b)));
        children
    }

    pub(crate) fn ways(&self, step: &Step, state: &State) -> RoboticsResult<Vec<Way>> {
        match step {
            Step::Move {
                to,
                arrive,
                keep_upright,
            } => self.moves(to, arrive.as_ref(), *keep_upright, state),
            Step::Straight(straight) => Ok(self.straight_on(straight, state)),
            Step::Fingers(joints) => {
                let hand = &self.task.gripper;
                let moved = hand.moved(&state.now, &state.q, joints)?;
                let (now, action) = match moved {
                    Ok(moved) => moved,
                    Err(there) => return Ok(self.fingers_touch(&there, &state.q)),
                };
                let state = State {
                    clear: Arc::new(hand.with(&state.clear, joints)?),
                    now: Arc::new(now),
                    ..state.clone()
                };
                Ok(Way::sure(state, vec![Part::Done(action)]))
            }
            Step::Grasp(object) => self.grasp(object, state),
            Step::Release => self.release(state),
            Step::AnyOf(_) => unreachable!("a choice is not one step"),
        }
    }

    /// Different arm postures with the tool at `target`.
    fn postures(&self, scene: &PlanningScene, near: &[f64], target: &Isometry3<f64>) -> Path {
        let config = &self.task.config;
        let found = ik_goals(
            scene.chain(),
            near,
            target,
            &config.ik,
            0..config.postures,
            |q| scene.is_state_valid(q),
        );
        let mut different: Path = Vec::new();
        for q in found {
            if different.iter().all(|d| max_norm(d, &q) > 1e-2) {
                different.push(q);
            }
        }
        different
    }

    /// A straight motion from `q`, `sign` times that way, if it gets far
    /// enough.
    fn straight(
        &self,
        scene: &PlanningScene,
        q: &[f64],
        straight: &Straight,
        sign: f64,
    ) -> Result<Path, Cut> {
        let (least, most) = straight.length;
        let tool = scene.chain().forward_kinematics(q);
        let target = straight.direction.from(&tool, sign * most);
        let config = &self.task.config.cartesian;
        let cut = |states, reached| Cut {
            states,
            reached,
            scene: None,
        };
        let path = compute_cartesian_path(scene, q, &[target], config)
            .map_err(|_| cut(vec![q.to_vec()], 0.0))?;
        match path.fraction >= least / most && scene.is_path_valid(&path.states) {
            true => Ok(path.states),
            false => Err(cut(path.states, path.fraction * most)),
        }
    }

    /// The same with an object in the hand at `item.pose` that may stand on
    /// something there, and the scene in which it may touch that. A straight
    /// motion away from there only gets further out of it if both are convex.
    /// If either has a hollow, such as a bin with the object in it, the object
    /// made a little smaller also has to stay clear of that on the way.
    fn off(
        &self,
        holding: &PlanningScene,
        item: &WorldObject,
        q: &[f64],
        straight: &Straight,
        sign: f64,
    ) -> Result<(PlanningScene, Path), Cut> {
        let below = holding.objects_near(item, holding.padding() + REST);
        let mut resting = holding.clone();
        for other in &below {
            resting.allow_objects_touching(&item.name, other);
        }
        let path = self
            .straight(&resting, q, straight, sign)
            .map_err(|cut| Cut {
                scene: self.is_asked().then(|| Box::new(resting.clone())),
                ..cut
            })?;
        let around = holding.objects().iter();
        let mut around = around.filter(|o| below.contains(&o.name));
        if item.shape.is_convex() && around.all(|o| o.shape.is_convex()) {
            return Ok((resting, path));
        }
        let mut strict = holding.clone();
        let hand = strict.chain().link_names().last().cloned();
        let taken = strict.detach_object(&item.name, q);
        strict.add_object(WorldObject {
            shape: smaller(&item.shape),
            ..item.clone()
        });
        let hand = hand.unwrap_or_default();
        let held = taken.and_then(|()| strict.attach_object(&item.name, &hand, q));
        strict.set_padding(strict.padding().min(REST / 2.0));
        match held.is_ok() && strict.is_path_valid(&path) {
            true => Ok((resting, path)),
            false => {
                let (_, most) = straight.length;
                Err(Cut {
                    states: path,
                    reached: most,
                    scene: Some(Box::new(strict)),
                })
            }
        }
    }

    fn is_asked(&self) -> bool {
        self.notes.borrow().is_some()
    }

    /// Writes down why something does not work and in which state that shows,
    /// if that was asked for.
    fn note(
        &self,
        choice: Option<usize>,
        scene: &PlanningScene,
        goal: Option<&Isometry3<f64>>,
        why: impl FnOnce() -> (Obstacle, Vec<f64>),
    ) {
        if self.is_asked() {
            let (obstacle, q) = why();
            let sight = Sight::new(scene, q, goal, &obstacle);
            let attempt = Attempt {
                choice,
                obstacle,
                sight,
            };
            self.notes
                .borrow_mut()
                .iter_mut()
                .for_each(|n| n.push(attempt.clone()));
        }
    }

    /// Why a pose of the tool cannot be had without contact.
    fn out_of_reach(
        &self,
        scene: &PlanningScene,
        near: &[f64],
        target: &Isometry3<f64>,
    ) -> (Obstacle, Vec<f64>) {
        let config = &self.task.config;
        let chain = scene.chain();
        let all = ik_goals(chain, near, target, &config.ik, 0..config.postures, |_| {
            true
        });
        let touching = all.into_iter().map(|q| (contact_pairs(scene, &q), q));
        if let Some((pairs, q)) = touching.min_by_key(|(pairs, _)| pairs.len()) {
            return (Obstacle::Touches(pairs), q);
        }
        let ik = IkConfig {
            position_only: true,
            ..config.ik.clone()
        };
        let q = nearest_state(chain, target, near, &ik);
        let tool = chain.forward_kinematics(&q).translation.vector;
        let short = (tool - target.translation.vector).norm();
        let obstacle = match short > 10.0 * ik.position_tolerance {
            true => Obstacle::OutOfReach { short },
            false => Obstacle::CannotTurnThatWay,
        };
        (obstacle, q)
    }

    /// What ends a straight motion from `q` too early.
    fn cut_short(
        &self,
        scene: &PlanningScene,
        q: &[f64],
        straight: &Straight,
        sign: f64,
        cut: &Cut,
    ) -> (Obstacle, Vec<f64>) {
        let scene = cut.scene.as_deref().unwrap_or(scene);
        let chain = scene.chain();
        let tool = chain.forward_kinematics(q);
        let motions = cut.states.windows(2);
        let clear = motions.take_while(|m| scene.is_motion_valid(&m[0], &m[1]));
        let clear = clear.count();
        let of = cut.states.len().saturating_sub(1).max(1);
        let reached = cut.reached * clear as f64 / of as f64;
        let last = &cut.states[clear];
        // What is just ahead.
        let ahead = [0.001, 0.002, 0.005, 0.01].into_iter().find_map(|more| {
            let target = straight.direction.from(&tool, sign * (reached + more));
            let ik = &self.task.config.cartesian.ik;
            let q = solve_ik(chain, &target, last, ik).ok()?.q;
            let pairs = contact_pairs(scene, &q);
            (!pairs.is_empty()).then_some((pairs, q))
        });
        let (pairs, there) = ahead.unwrap_or_else(|| (Vec::new(), last.clone()));
        let least = straight.length.0;
        let obstacle = Obstacle::StopsShort {
            reached,
            least,
            pairs,
        };
        (obstacle, there)
    }

    /// The steps where it went no further, those of the furthest one in the
    /// list, looked at again. With the number of that.
    pub(crate) fn stuck(&self) -> RoboticsResult<(usize, Vec<Stuck<'a>>)> {
        let furthest = self.stuck.borrow().0;
        // Those that nothing was found after, and motions between two states.
        let mut before: Vec<(&'a Step, State)> = Vec::new();
        let mut motions = Vec::new();
        {
            let nodes = self.nodes.borrow();
            for node in nodes.iter() {
                let empty = node.children.as_ref().is_some_and(Vec::is_empty);
                match node.rest.first() {
                    Some((step, first)) if empty && *step == furthest => {
                        before.push((first, node.state.clone()));
                    }
                    _ => {}
                }
                let Some(free) = node.free.as_ref().filter(|_| node.step == furthest) else {
                    continue;
                };
                for (from, tried) in &node.tried {
                    let step = nodes[*from].rest.first().map(|r| r.1);
                    if let (Tried::Failed(_), Some(step)) = (tried, step) {
                        let state = nodes[*from].state.clone();
                        let scene = free.scene.clone();
                        let to = (node.choice, scene, free.to.clone(), free.upright.clone());
                        motions.push((step, state, to));
                    }
                }
            }
        }
        let mut all: Vec<Stuck<'a>> = Vec::new();
        fn of<'s, 'a>(all: &'s mut Vec<Stuck<'a>>, step: &'a Step) -> &'s mut Stuck<'a> {
            let there = all.iter().position(|s| std::ptr::eq(s.step, step));
            let there = there.unwrap_or_else(|| {
                all.push(Stuck {
                    step,
                    states: Vec::new(),
                    attempts: Vec::new(),
                });
                all.len() - 1
            });
            &mut all[there]
        }
        // Some of the states before each of the steps.
        let mut some: Vec<(&'a Step, State)> = Vec::new();
        while let Some(&(step, _)) = before.first() {
            let (these, others): (Vec<_>, Vec<_>) =
                before.into_iter().partition(|b| std::ptr::eq(b.0, step));
            let every = these.len().div_ceil(STATES).max(1);
            some.extend(these.into_iter().step_by(every));
            before = others;
        }
        for (step, state) in some {
            *self.notes.borrow_mut() = Some(Vec::new());
            let scene = state.free_scene();
            if matches!(step, Step::Move { .. }) && !scene.is_motion_valid(&state.q, &state.q) {
                self.note(None, scene, None, || {
                    let pairs = contact_pairs(scene, &state.q);
                    (Obstacle::StillTouches(pairs), state.q.clone())
                });
            } else {
                self.ways(step, &state)?;
            }
            let notes = self.notes.borrow_mut().take().unwrap_or_default();
            let stuck = of(&mut all, step);
            stuck.attempts.extend(furthest_of_each(notes));
            stuck.states.push(state);
        }
        for (step, state, (choice, scene, to, upright)) in motions {
            let chain = scene.chain();
            let tilts = upright.as_ref().is_some_and(|upright| {
                let ends = [&state.q, &to].map(|q| upright.usage(&chain.forward_kinematics(q)));
                ends.into_iter().any(|used| used > 1.0)
            });
            let obstacle = if tilts {
                Obstacle::NotUpright
            } else {
                Obstacle::NoWay
            };
            let goal = chain.forward_kinematics(&to);
            let sight = Sight::new(&scene, to, Some(&goal), &obstacle);
            let stuck = of(&mut all, step);
            stuck.attempts.push(Attempt {
                choice,
                obstacle,
                sight,
            });
            if stuck.states.len() < STATES {
                stuck.states.push(state);
            }
        }
        Ok((furthest, all))
    }

    fn moves(
        &self,
        to: &Target,
        arrive: Option<&Straight>,
        keep_upright: Option<f64>,
        state: &State,
    ) -> RoboticsResult<Vec<Way>> {
        let scene = state.free_scene();
        let upright = match (&state.held, keep_upright) {
            (Some(held), Some(tolerance)) => Some(ToolConstraint::Axis {
                axis: held.grip.rotation * Vector3::z(),
                direction: Vector3::z(),
                tolerance,
            }),
            _ => None,
        };
        let given = match to {
            Target::Joints(states) => states.len(),
            Target::Tool(poses) | Target::Place { poses, .. } => poses.len(),
            Target::Grasp { grasps, .. } => grasps.len(),
        };
        if given == 0 {
            self.note(None, scene, None, || (Obstacle::NoTargets, state.q.clone()));
        }
        let mut ends: Vec<End> = Vec::new();
        match to {
            Target::Joints(states) => {
                for (k, q) in states.iter().enumerate() {
                    if scene.is_state_valid(q) {
                        ends.push((k, scene.clone(), q.clone(), None));
                        continue;
                    }
                    self.note(Some(k), scene, None, || {
                        let limits = beyond_limits(scene, q);
                        let obstacle = match limits.is_empty() {
                            true => Obstacle::Touches(contact_pairs(scene, q)),
                            false => Obstacle::BeyondLimits(limits),
                        };
                        (obstacle, q.clone())
                    });
                }
            }
            Target::Tool(poses) => {
                for (k, pose) in poses.iter().enumerate() {
                    let found = self.postures(scene, &state.q, pose);
                    if found.is_empty() {
                        self.note(Some(k), scene, Some(pose), || {
                            self.out_of_reach(scene, &state.q, pose)
                        });
                    }
                    ends.extend(found.into_iter().map(|q| (k, scene.clone(), q, None)));
                }
            }
            Target::Grasp { object, grasps } => {
                let item = scene.objects().iter().find(|o| o.name == *object);
                let Some(item) = item else {
                    return Ok(Vec::new());
                };
                let mut near = (**scene).clone();
                for link in &self.task.gripper.links {
                    near.allow_object_collision(link, object)?;
                }
                let near = Arc::new(near);
                for (k, tool) in grasps.iter().enumerate() {
                    let pose = item.pose * tool;
                    let found = self.postures(&near, &state.q, &pose);
                    if found.is_empty() {
                        self.note(Some(k), &near, Some(&pose), || {
                            self.out_of_reach(&near, &state.q, &pose)
                        });
                    }
                    ends.extend(found.into_iter().map(|q| (k, near.clone(), q, None)));
                }
            }
            Target::Place { poses, on } => {
                let held = state.held.as_ref().expect("checked before");
                let on = on.as_ref().map(|on| {
                    let there = scene.objects().iter().find(|o| o.name == *on);
                    there.map(|o| o.pose)
                });
                let from = match on {
                    None => Isometry3::identity(),
                    Some(Some(pose)) => pose,
                    Some(None) => return Ok(Vec::new()),
                };
                for (k, pose) in poses.iter().enumerate() {
                    let goal = WorldObject {
                        pose: from * pose,
                        ..held.item.clone()
                    };
                    // It may rest on things but not be inside them.
                    let inside = WorldObject {
                        shape: smaller(&goal.shape),
                        ..goal.clone()
                    };
                    let within = scene.objects_near(&inside, 1e-9);
                    if !within.is_empty() {
                        let tool = goal.pose * held.grip.inverse();
                        self.note(Some(k), scene, Some(&tool), || {
                            let (_, q) = self.out_of_reach(scene, &state.q, &tool);
                            (Obstacle::Inside(goal.name.clone(), within), q)
                        });
                        continue;
                    }
                    let mut there = (**scene).clone();
                    for other in scene.objects_near(&goal, scene.padding() + REST) {
                        there.allow_objects_touching(&goal.name, &other);
                    }
                    let there = Arc::new(there);
                    let tool = goal.pose * held.grip.inverse();
                    let found = self.postures(&there, &state.q, &tool);
                    if found.is_empty() {
                        self.note(Some(k), &there, Some(&tool), || {
                            self.out_of_reach(&there, &state.q, &tool)
                        });
                    }
                    for q in found {
                        ends.push((k, there.clone(), q, Some(goal.clone())));
                    }
                }
            }
        }
        let mut ways = Vec::new();
        for (choice, there, q, goal) in ends {
            let (path_scene, mut path) = match (arrive, &goal) {
                (None, _) => (there.clone(), vec![q.clone()]),
                (Some(straight), Some(goal)) => match self.off(scene, goal, &q, straight, -1.0) {
                    Ok((resting, path)) => (Arc::new(resting), path),
                    Err(cut) => {
                        let end = scene.chain().forward_kinematics(&q);
                        self.note(Some(choice), scene, Some(&end), || {
                            self.cut_short(scene, &q, straight, -1.0, &cut)
                        });
                        continue;
                    }
                },
                (Some(straight), None) => match self.straight(&there, &q, straight, -1.0) {
                    Ok(path) => (there.clone(), path),
                    Err(cut) => {
                        let end = scene.chain().forward_kinematics(&q);
                        self.note(Some(choice), &there, Some(&end), || {
                            self.cut_short(&there, &q, straight, -1.0, &cut)
                        });
                        continue;
                    }
                },
            };
            path.reverse();
            if !scene.is_state_valid(&path[0]) {
                self.note(Some(choice), scene, None, || {
                    let pairs = contact_pairs(scene, &path[0]);
                    (Obstacle::NotClear(pairs), path[0].clone())
                });
                continue;
            }
            let free = Free {
                scene: scene.clone(),
                to: path[0].clone(),
                upright: upright.clone(),
            };
            let mut after = State {
                now: there,
                q,
                ..state.clone()
            };
            if let (Some(held), Some(goal)) = (&mut after.held, goal) {
                held.item = goal;
                // What it may touch there it may not for good.
                after.now = scene.clone();
            }
            let parts = match arrive {
                Some(_) => vec![Part::Straight(path_scene, path)],
                None => Vec::new(),
            };
            ways.push(Way {
                choice: Some(choice),
                state: after,
                free: Some(free),
                parts,
            });
        }
        Ok(ways)
    }

    fn straight_on(&self, straight: &Straight, state: &State) -> Vec<Way> {
        let found = match &state.held {
            Some(held) => {
                let tool = state.now.chain().forward_kinematics(&state.q);
                let item = WorldObject {
                    pose: tool * held.grip,
                    ..held.item.clone()
                };
                self.off(&state.now, &item, &state.q, straight, 1.0)
                    .map(|(scene, path)| (Arc::new(scene), path))
            }
            None => {
                let path = self.straight(&state.now, &state.q, straight, 1.0);
                path.map(|path| (state.now.clone(), path))
            }
        };
        let (scene, path) = match found {
            Ok(found) => found,
            Err(cut) => {
                self.note(None, &state.now, None, || {
                    self.cut_short(&state.now, &state.q, straight, 1.0, &cut)
                });
                return Vec::new();
            }
        };
        let q = path[path.len() - 1].clone();
        // Then it is off what it stood on.
        if state.held.is_some() && !state.now.is_state_valid(&q) {
            self.note(None, &state.now, None, || {
                let pairs = contact_pairs(&state.now, &q);
                (Obstacle::NotClear(pairs), q.clone())
            });
            return Vec::new();
        }
        let state = State { q, ..state.clone() };
        Way::sure(state, vec![Part::Straight(scene, path)])
    }

    /// Notes what is in the way of the fingers.
    fn fingers_touch(&self, there: &PlanningScene, q: &[f64]) -> Vec<Way> {
        self.note(None, there, None, || {
            let pairs = contact_pairs(there, q);
            (Obstacle::FingersTouch(pairs), q.to_vec())
        });
        Vec::new()
    }

    fn grasp(&self, object: &str, state: &State) -> RoboticsResult<Vec<Way>> {
        let hand = &self.task.gripper;
        let Some(item) = state.now.objects().iter().find(|o| o.name == object) else {
            return Ok(Vec::new());
        };
        let item = item.clone();
        let mut now = (*state.now).clone();
        for link in &hand.links {
            now.allow_object_collision(link, object)?;
        }
        let mut parts = Vec::new();
        let mut clear = state.clear.clone();
        if hand.model.is_some() {
            let at = match hand.until_touching(&now, &state.q, object)? {
                Ok(at) => at,
                Err(touching) => {
                    let closed = hand.with(&now, &hand.closed)?;
                    let needed = hand.fingers;
                    let obstacle = Obstacle::NoGrip { touching, needed };
                    self.note(None, &closed, None, || (obstacle, state.q.clone()));
                    return Ok(Vec::new());
                }
            };
            let (closed, action) = match hand.moved(&now, &state.q, &at)? {
                Ok(moved) => moved,
                Err(there) => return Ok(self.fingers_touch(&there, &state.q)),
            };
            clear = Arc::new(hand.with(&clear, &at)?);
            now = closed;
            parts.push(Part::Done(action));
        }
        let link = now.chain().link_names().last();
        let link = link.expect("a chain has links").clone();
        now.attach_object(object, &link, &state.q)?;
        parts.push(Part::Done(Action::Attach(object.to_string())));
        let tool = now.chain().forward_kinematics(&state.q);
        let grip = tool.inverse() * item.pose;
        let state = State {
            clear,
            now: Arc::new(now),
            held: Some(Held { item, grip }),
            q: state.q.clone(),
        };
        Ok(Way::sure(state, parts))
    }

    fn release(&self, state: &State) -> RoboticsResult<Vec<Way>> {
        let hand = &self.task.gripper;
        let held = state.held.as_ref().expect("checked before");
        let tool = state.now.chain().forward_kinematics(&state.q);
        let mut item = held.item.clone();
        let mut now = (*state.now).clone();
        now.detach_object(&item.name, &state.q)?;
        // If it is where it was meant to be but for the error of the inverse
        // kinematics, then it does not depend on the posture of the arm.
        let pose = tool * held.grip;
        if !is_same_pose(&pose, &item.pose) {
            item.pose = pose;
        }
        // It is held by the hand no longer, but may have been from the start.
        for link in &hand.links {
            now.allow_object_collision(link, &item.name)?;
        }
        let mut parts = vec![Part::Done(Action::Detach(item.name.clone()))];
        let mut clear = (*state.clear).clone();
        clear.add_object(item);
        if hand.model.is_some() {
            let (opened, action) = match hand.moved(&now, &state.q, &hand.open)? {
                Ok(moved) => moved,
                Err(there) => return Ok(self.fingers_touch(&there, &state.q)),
            };
            clear = hand.with(&clear, &hand.open)?;
            now = opened;
            parts.push(Part::Done(action));
        }
        let state = State {
            clear: Arc::new(clear),
            now: Arc::new(now),
            held: None,
            q: state.q.clone(),
        };
        Ok(Way::sure(state, parts))
    }
}

impl Gripper {
    fn with(&self, scene: &PlanningScene, joints: &Joints) -> RoboticsResult<PlanningScene> {
        let mut scene = scene.clone();
        if let Some(model) = &self.model {
            scene.move_others(model, &borrowed(joints))?;
        }
        Ok(scene)
    }

    /// Where these joints are in a scene.
    fn there(&self, scene: &PlanningScene, joints: &Joints) -> Joints {
        let model = self.model.as_ref();
        let each = joints.iter().map(|(name, _)| {
            let rest = || model.map_or(0.0, |m| m.rest_position(name));
            let at = scene.chain().other_joint(name);
            (name.clone(), at.unwrap_or_else(rest))
        });
        each.collect()
    }

    /// The scene with the joints moved to `to` and that motion, if nothing is
    /// in the way of it with the arm at `q`. Otherwise the scene with them
    /// where something is.
    fn moved(
        &self,
        scene: &PlanningScene,
        q: &[f64],
        to: &Joints,
    ) -> RoboticsResult<Result<(PlanningScene, Action), PlanningScene>> {
        let from = self.there(scene, to);
        let end = self.with(scene, to)?;
        // Halved until nothing can cover its clearance in between.
        let clearance = |scene: &PlanningScene, travel: f64| scene.has_clearance(q, travel);
        let mut parts = vec![(0.0, 1.0, scene.clone(), end.clone())];
        if !clearance(&end, MOTION_MARGIN) {
            return Ok(Err(end));
        }
        while let Some((low, high, first, last)) = parts.pop() {
            let share = (low + high) / 2.0;
            let middle = self.with(scene, &mix(&from, to, share))?;
            let travel = middle.moved_from(&first).max(middle.moved_from(&last));
            // Turning joints go further than straight there, by less than half.
            if clearance(&middle, (1.5 * travel).max(MOTION_MARGIN)) {
                continue;
            }
            if !clearance(&middle, MOTION_MARGIN) {
                return Ok(Err(middle));
            }
            parts.push((low, share, first, middle.clone()));
            parts.push((share, high, middle, last));
        }
        let action = Action::Fingers {
            duration: self.time(&from, to),
            from,
            to: to.clone(),
        };
        Ok(Ok((end, action)))
    }

    pub(crate) fn is_open(&self, scene: &PlanningScene) -> bool {
        let fingers = scene.chain().other_joints();
        self.open.iter().all(|(name, at)| {
            let there = fingers.iter().find(|f| f.0 == *name);
            there.is_some_and(|f| (f.1 - at).abs() < 1e-6)
        })
    }

    /// Where the fingers are once closing makes them touch the object, if
    /// enough of them do. Otherwise how many do.
    pub(crate) fn until_touching(
        &self,
        scene: &PlanningScene,
        q: &[f64],
        object: &str,
    ) -> RoboticsResult<Result<Joints, usize>> {
        let from = self.there(scene, &self.closed);
        let closed = self.with(scene, &self.closed)?;
        let gaps = |share: f64, within: f64| -> RoboticsResult<(PlanningScene, Vec<f64>)> {
            let there = self.with(scene, &mix(&from, &self.closed, share))?;
            // Those that move, compared with where they do not.
            let other = if share < 0.5 { &closed } else { scene };
            let near = there.moved_links_near(other, object, q, within);
            let gaps = near.into_iter().map(|(_, gap)| gap).collect();
            Ok((there, gaps))
        };
        // No step is longer than the fingers are away.
        let (mut share, whole) = (0.0, closed.moved_from(scene));
        if whole == 0.0 {
            return Ok(Err(0));
        }
        loop {
            let (_, all) = gaps(share, whole + TOUCH)?;
            let nearest = all.iter().copied().fold(f64::INFINITY, f64::min);
            if nearest <= TOUCH {
                let touching = all.iter().filter(|gap| **gap <= GRIP).count();
                let holds = nearest > 0.0 && touching >= self.fingers;
                return Ok(match holds {
                    true => Ok(mix(&from, &self.closed, share)),
                    false => Err(touching),
                });
            }
            if share >= 1.0 {
                return Ok(Err(0));
            }
            let step = (nearest - TOUCH / 2.0) / (1.5 * whole);
            share = (share + step).min(1.0);
        }
    }

    /// Time to move the joints, at their highest speed and twice that in
    /// acceleration \[s\].
    fn time(&self, from: &Joints, to: &Joints) -> f64 {
        let each = from.iter().zip(to).map(|((name, a), (_, b))| {
            let joint = self.model.as_ref().and_then(|m| m.joint(name));
            let speed = joint.and_then(|j| j.limits).map_or(1.0, |l| l.velocity);
            let far = (b - a).abs() / speed.max(1e-6);
            if far > 0.5 {
                far + 0.5
            } else {
                (2.0 * far).sqrt()
            }
        });
        each.fold(0.0, f64::max)
    }
}

/// Names of what touches in a state, or is so near that a motion through it is
/// not valid.
fn contact_pairs(scene: &PlanningScene, q: &[f64]) -> Vec<(String, String)> {
    let mut wider = scene.clone();
    wider.set_padding(wider.padding() + 1.5 * MOTION_MARGIN);
    let contacts = wider.contacts(q).into_iter();
    let mut pairs: Vec<_> = contacts.map(|c| (c.first, c.second)).collect();
    pairs.sort_unstable();
    pairs.dedup();
    pairs
}

/// Of the attempts at each target only the one that got furthest.
fn furthest_of_each(attempts: Vec<Attempt>) -> Vec<Attempt> {
    let mut best: Vec<Attempt> = Vec::new();
    for attempt in attempts {
        match best.iter_mut().find(|b| b.choice == attempt.choice) {
            Some(there) if attempt.obstacle.progress() > there.obstacle.progress() => {
                *there = attempt;
            }
            Some(_) => {}
            None => best.push(attempt),
        }
    }
    best
}

fn mix(from: &Joints, to: &Joints, share: f64) -> Joints {
    let each = from.iter().zip(to);
    each.map(|((name, a), (_, b))| (name.clone(), a + (b - a) * share))
        .collect()
}

/// The shape without its outermost [`REST`].
pub(crate) fn smaller(shape: &Shape) -> Shape {
    let less = |v: f64| (v - REST).max(0.0);
    match shape {
        Shape::Sphere { radius } => Shape::Sphere {
            radius: less(*radius),
        },
        Shape::Capsule {
            half_length,
            radius,
        } => Shape::Capsule {
            half_length: *half_length,
            radius: less(*radius),
        },
        Shape::Box { half_extents } => Shape::Box {
            half_extents: half_extents.map(less),
        },
        // Made of cubes that are larger than what is in them already.
        Shape::Voxels(_) => shape.clone(),
        Shape::Mesh(mesh) => {
            let smaller = mesh.shrunk(REST);
            smaller.map_or_else(|_| shape.clone(), |mesh| Shape::Mesh(Arc::new(mesh)))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pick_place::box_grasps;
    use crate::sample_robots::arm6_with_fingers;

    const HOME: [f64; 6] = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];
    const PART: Vector3<f64> = Vector3::new(0.02, 0.03, 0.05);
    const SHORT: (f64, f64) = (0.03, 0.08);

    fn model() -> RobotModel {
        RobotModel::from_urdf_str(&arm6_with_fingers()).unwrap()
    }

    fn at(x: f64, y: f64, z: f64) -> Isometry3<f64> {
        Isometry3::translation(x, y, z)
    }

    fn boxed(name: &str, half_extents: Vector3<f64>, pose: Isometry3<f64>) -> WorldObject {
        WorldObject::new(name, Shape::Box { half_extents }, pose)
    }

    /// A table with parts on it. The fingers are closed.
    fn scene(parts: &[(&str, f64, f64)]) -> PlanningScene {
        let mut scene = PlanningScene::new(model().chain("base_link", "tool0").unwrap());
        let table = Vector3::new(0.2, 0.6, 0.1);
        scene.add_object(boxed("table", table, at(0.55, 0.0, 0.1)));
        for &(name, x, y) in parts {
            scene.add_object(boxed(name, PART, at(x, y, 0.25)));
        }
        scene.generate_collision_matrix(2_000, 0.95, 1);
        scene
    }

    fn gripper() -> Gripper {
        let links = ["gripper", "left_finger", "right_finger"];
        Gripper::new(&model(), &links, &[("finger", 0.045)], &[("finger", 0.0)]).unwrap()
    }

    fn open() -> Step {
        Step::Fingers(vec![("finger".to_string(), 0.045)])
    }

    fn take(part: &str) -> Vec<Step> {
        pick(part, box_grasps(&PART, 0.08, 0.02), SHORT, SHORT)
    }

    fn give(pose: Isometry3<f64>, on: Option<&str>) -> Vec<Step> {
        put(vec![pose], on, SHORT, SHORT)
    }

    fn plan(scene: &PlanningScene, steps: Vec<Step>) -> RoboticsResult<TaskPlan> {
        Task::new(scene, gripper(), steps, TaskConfig::default())?.plan(&HOME)
    }

    /// Plays a plan back, looks at each state from outside, and gives the
    /// scene at the end. What may touch the hand or the table has to be moving
    /// there: `parts` are the names of what is moved around.
    fn play(scene: &PlanningScene, plan: &TaskPlan, parts: &[&str]) -> PlanningScene {
        let model = model();
        let mut now = scene.clone();
        let mut q = HOME.to_vec();
        let mut fingers = 0.0;
        for (step, action) in &plan.actions {
            let ours = |name: &str| parts.contains(&name);
            let hits = |now: &PlanningScene, q: &[f64], straight: bool| {
                let hits = now.contacts(q).into_iter().filter(|c| {
                    let hand = c.first == "gripper" || c.first == "tool0";
                    // A little of the resting place or the closed fingers.
                    let slight = c.distance > -1e-3;
                    !(straight && slight && (ours(&c.first) || (hand && ours(&c.second))))
                });
                hits.collect::<Vec<_>>()
            };
            match action {
                Action::Free(way) | Action::Straight(way) => {
                    let straight = matches!(action, Action::Straight(_));
                    assert!(max_norm(&q, &way.positions[0]) < 1e-9, "step {step} jumps");
                    for q in &way.positions {
                        assert_eq!(hits(&now, q, straight), [], "step {step}");
                    }
                    q = way.positions[way.positions.len() - 1].clone();
                }
                Action::Fingers { from, to, duration } => {
                    assert_eq!(from[0], ("finger".to_string(), fingers), "step {step}");
                    assert!(*duration > 0.0);
                    for k in 0..=20 {
                        let there = fingers + (to[0].1 - fingers) * f64::from(k) / 20.0;
                        now.move_others(&model, &[("finger", there)]).unwrap();
                        assert_eq!(hits(&now, &q, true), [], "step {step}");
                    }
                    fingers = to[0].1;
                }
                Action::Attach(part) => {
                    // Both fingers are at it, and only just.
                    let mut wide = now.clone();
                    wide.move_others(&model, &[("finger", 0.045)]).unwrap();
                    let near = now.moved_links_near(&wide, part, &q, 1.0);
                    assert_eq!(near.len(), 2);
                    assert!(
                        near.iter().all(|(_, d)| (0.0..2e-3).contains(d)),
                        "{near:?}"
                    );
                    for link in ["gripper", "tool0"] {
                        now.allow_object_collision(link, part).unwrap();
                    }
                    now.attach_object(part, "tool0", &q).unwrap();
                }
                Action::Detach(part) => {
                    now.detach_object(part, &q).unwrap();
                    // From here on seen as before it was held.
                    let mut fresh = scene.clone();
                    fresh.move_others(&model, &[("finger", fingers)]).unwrap();
                    for object in now.objects() {
                        fresh.add_object(object.clone());
                    }
                    now = fresh;
                }
            }
        }
        now
    }

    fn is_at(scene: &PlanningScene, name: &str, pose: &Isometry3<f64>) -> bool {
        let object = scene.objects().iter().find(|o| o.name == name).unwrap();
        (object.pose.translation.vector - pose.translation.vector).norm() < 1e-4
            && object.pose.rotation.angle_to(&pose.rotation) < 1e-3
    }

    #[test]
    fn fingers_close_on_a_part_and_let_it_go() {
        let scene = scene(&[("part", 0.5, -0.3)]);
        let mut steps = vec![open()];
        steps.extend(take("part"));
        steps.extend(give(at(0.5, 0.3, 0.25), None));
        steps.push(Step::go(Target::Joints(vec![HOME.to_vec()])));
        let plan = plan(&scene, steps).unwrap();
        let end = play(&scene, &plan, &["part"]);
        assert!(is_at(&end, "part", &at(0.5, 0.3, 0.25)));
        let fingers = plan.actions.iter().filter_map(|(_, action)| match action {
            Action::Fingers { to, .. } => Some(to[0].1),
            _ => None,
        });
        let fingers: Vec<f64> = fingers.collect();
        assert_eq!((fingers.len(), fingers[0], fingers[2]), (3, 0.045, 0.045));
        // Half as wide as the part, one way or the other.
        let half = fingers[1];
        assert!(PART.iter().any(|w| (half - w).abs() < 2e-4), "{half}");
        assert!(plan.duration() > 1.0);
    }

    #[test]
    fn two_parts_change_places_and_are_stacked() {
        let scene = scene(&[("a", 0.5, -0.25), ("b", 0.5, 0.25)]);
        let (left, right) = (at(0.5, -0.25, 0.25), at(0.5, 0.25, 0.25));
        let mut steps = vec![open()];
        for (part, to) in [("a", at(0.5, 0.0, 0.25)), ("b", left), ("a", right)] {
            steps.extend(take(part));
            steps.extend(give(to, None));
        }
        let end = play(&scene, &plan(&scene, steps.clone()).unwrap(), &["a", "b"]);
        assert!(is_at(&end, "a", &right) && is_at(&end, "b", &left));
        // The place is relative to where the other part is by then.
        steps.extend(take("b"));
        steps.extend(give(at(0.0, 0.0, 0.1), Some("a")));
        let end = play(&scene, &plan(&scene, steps).unwrap(), &["a", "b"]);
        assert!(is_at(&end, "b", &at(0.5, 0.25, 0.35)));
    }

    #[test]
    fn takes_the_choice_that_works() {
        let scene = scene(&[("part", 0.5, -0.3)]);
        let far = give(at(1.5, 0.0, 0.25), None);
        let near = give(at(0.5, 0.3, 0.25), None);
        let mut steps = vec![open()];
        steps.extend(take("part"));
        steps.push(Step::AnyOf(vec![far.clone(), near]));
        steps.push(Step::go(Target::Joints(vec![HOME.to_vec()])));
        let found = plan(&scene, steps.clone()).unwrap();
        assert!(found.choices.contains(&(4, Some(1))), "{:?}", found.choices);
        play(&scene, &found, &["part"]);
        steps[4] = Step::AnyOf(vec![far]);
        let error = plan(&scene, steps).unwrap_err().to_string();
        assert!(error.contains("step 5"), "{error}");
    }

    #[test]
    fn several_plans_differ_and_the_best_is_first() {
        let scene = scene(&[("part", 0.5, -0.3)]);
        let mut steps = vec![open()];
        steps.extend(take("part"));
        steps.extend(give(at(0.5, 0.3, 0.25), None));
        let task = Task::new(&scene, gripper(), steps, TaskConfig::default()).unwrap();
        let plans = task.plan_several(&HOME, 5).unwrap();
        assert_eq!(plans.len(), 5);
        for (k, plan) in plans.iter().enumerate() {
            play(&scene, plan, &["part"]);
            assert!(k == 0 || plans[k - 1].duration() <= plan.duration());
            assert!(plans[..k].iter().all(|other| other != plan));
        }
        assert!(plans[0].duration() <= task.plan(&HOME).unwrap().duration());
    }

    #[test]
    fn nothing_between_the_fingers_is_no_grasp() {
        let scene = scene(&[("part", 0.5, -0.3)]);
        // Next to the part, on the side where the fingers do not close on it.
        let beside: Vec<_> = box_grasps(&PART, 0.08, 0.02)
            .into_iter()
            .map(|g| g * at(0.0, 0.08, 0.0))
            .collect();
        let mut steps = vec![open()];
        steps.extend(pick("part", beside, SHORT, SHORT));
        let error = plan(&scene, steps).unwrap_err().to_string();
        assert!(
            error.contains("step 3") && error.contains("grasp"),
            "{error}"
        );
        // Fingers that start closed do not fit over it.
        assert!(plan(&scene, take("part")).is_err());
    }

    #[test]
    fn fingers_do_not_go_through_things() {
        let mut scene = scene(&[]);
        let tool = scene.chain().forward_kinematics(&HOME);
        // A thin plate between a closed and an open finger.
        let plate = Vector3::new(0.0005, 0.03, 0.03);
        scene.add_object(boxed("plate", plate, tool * at(0.03, 0.0, 0.0)));
        assert!(scene.is_state_valid(&HOME));
        assert!(plan(&scene, vec![open()]).is_err());
        let little = Step::Fingers(vec![("finger".to_string(), 0.015)]);
        plan(&scene, vec![little]).unwrap();
    }

    #[test]
    fn refuses_steps_that_make_no_sense() {
        let scene = scene(&[("part", 0.5, -0.3)]);
        let new = |steps: Vec<Step>| {
            Task::new(&scene, gripper(), steps, TaskConfig::default()).map(|_| ())
        };
        let home = || Step::go(Target::Joints(vec![HOME.to_vec()]));
        assert!(new(vec![home(), Step::Release]).is_err());
        assert!(new(give(at(0.5, 0.0, 0.25), None)).is_err());
        assert!(new(take("cup")).is_err());
        assert!(new([take("part"), take("part")].concat()).is_err());
        assert!(new(vec![Step::Fingers(vec![("elbow".to_string(), 0.0)])]).is_err());
        assert!(new(vec![Step::go(Target::Joints(vec![vec![0.0; 5]]))]).is_err());
        // Also after a choice, if one of the lists leads to it.
        let choice = Step::AnyOf(vec![vec![], take("part")]);
        assert!(new(vec![choice.clone(), home()]).is_ok());
        assert!(new(vec![choice, Step::Release]).is_err());
        let closed = [("finger", 0.0)];
        assert!(Gripper::new(&model(), &[], &[("finger", 0.2)], &closed).is_err());
        assert!(Gripper::new(&model(), &[], &[("thumb", 0.0)], &closed).is_err());
    }
}
