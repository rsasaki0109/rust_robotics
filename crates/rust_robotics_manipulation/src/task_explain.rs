//! Why a [`Task`] cannot be planned, and what helps.
//!
//! [`Task::explain`] names the step that the search got no further than, and
//! looks at every way to do it again: a grasp or a place out of reach, one
//! where something touches, a straight motion without enough room, fingers that
//! do not get hold of the object. Then it changes the task a little at a time.
//! What it suggests was tried on the whole task, not just on that step. If one
//! change is not enough for that, it tries two, and if the first suggestion leads
//! nowhere later on, it goes back and takes another.
//!
//! ```
//! # use nalgebra::{Isometry3, Vector3};
//! # use rust_robotics_manipulation::{sample_robots::ARM6_URDF, *};
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let model = RobotModel::from_urdf_str(ARM6_URDF)?;
//! # let mut scene = PlanningScene::new(model.chain("base_link", "tool0")?);
//! # let half_extents = Vector3::new(0.02, 0.03, 0.05);
//! # let mut add = |name: &str, half_extents, at: [f64; 3]| {
//! #     let at = Isometry3::translation(at[0], at[1], at[2]);
//! #     scene.add_object(WorldObject::new(name, Shape::Box { half_extents }, at));
//! # };
//! # add("table", Vector3::new(0.6, 0.6, 0.1), [0.95, 0.0, 0.1]);
//! # add("part", half_extents, [0.5, -0.3, 0.25]);
//! # scene.generate_collision_matrix(2000, 0.95, 1);
//! # let mut steps = pick("part", box_grasps(&half_extents, 0.08, 0.02), (0.03, 0.1), (0.02, 0.05));
//! // Too far away for this arm.
//! let place = Isometry3::translation(1.1, 0.0, 0.25);
//! steps.extend(put(vec![place], None, (0.02, 0.05), (0.03, 0.1)));
//! # let gripper = Gripper::fixed(&["gripper", "link6"]);
//! # let start = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];
//! let task = Task::new(&scene, gripper, steps, TaskConfig::default())?;
//! assert!(task.plan(&start).is_err());
//! let why = task.explain(&start)?;
//! println!("{why}");
//! // Move the place towards the robot, for example.
//! assert!(why.enough && !why.problems[0].fixes.is_empty());
//! # Ok(())
//! # }
//! ```

use std::fmt;
use std::sync::Arc;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rust_robotics_core::RoboticsResult;

use crate::collision::{PlanningScene, WorldObject};
use crate::explain::{allow, explain, listed, BeyondLimit, ExplainConfig, Goal, Problem};
use crate::record::TaskRecord;
use crate::robot_model::RobotModel;
use crate::task::{
    smaller, Joints, Search, State, Step, Straight, Stuck, Target, Task, FIRST_TRY, REST,
};

/// Problems that are looked for one after the other.
const ROUNDS: usize = 4;

/// Distances that a place, a grasp or an object is moved by, at first \[m\].
const FAR: [f64; 10] = [0.005, 0.01, 0.02, 0.04, 0.08, 0.15, 0.25, 0.4, 0.6, 0.9];

/// Whole tasks that are planned for one kind of change.
const PLANS: usize = 6;

/// States from which a changed step is tried before the whole task is.
const QUICK: usize = 4;

/// Suggestions that are followed further after the first one has led nowhere.
const OTHERS: usize = 4;

/// Steps of 5 mm for which a grasp is moved.
const GRIP: i32 = 24;

/// A straight motion that is longer than those near objects \[m\].
const LONG_WAY: f64 = 0.1;

/// Longest search that is worth a try with four times as many iterations.
const LONG: usize = 20_000;

/// Why one way to do a step does not work.
#[derive(Debug, Clone, PartialEq)]
pub enum Obstacle {
    /// There is no target at all, such as for an object that is too wide for
    /// any grasp.
    NoTargets,
    /// The arm or what it holds touches something already before the step: a
    /// free motion cannot start like that.
    StillTouches(Vec<(String, String)>),
    /// A state is beyond the limits of the joints.
    BeyondLimits(Vec<BeyondLimit>),
    /// The object would be inside these others.
    Inside(String, Vec<String>),
    /// The tool gets no closer than this \[m\].
    OutOfReach { short: f64 },
    /// It gets there, but not turned that way.
    CannotTurnThatWay,
    /// These pairs touch, whichever posture the arm takes.
    Touches(Vec<(String, String)>),
    /// The straight motion there or from there ends after `reached`, but
    /// `least` is asked for \[m\]. Because these pairs touch, or if there are
    /// none because the arm cannot follow any further.
    StopsShort {
        reached: f64,
        least: f64,
        pairs: Vec<(String, String)>,
    },
    /// These pairs still touch where the straight motion meets the free one.
    NotClear(Vec<(String, String)>),
    /// Something is in the way of the fingers.
    FingersTouch(Vec<(String, String)>),
    /// Only so many fingers touch the object when they close.
    NoGrip { touching: usize, needed: usize },
    /// The object is not upright at both ends, but should stay so between.
    NotUpright,
    /// Both ends are fine, but no motion between them was found.
    NoWay,
}

impl Obstacle {
    /// How far one got before it: the furthest one tells most about a target.
    pub(crate) fn progress(&self) -> f64 {
        match self {
            Self::NoTargets | Self::StillTouches(_) => 0.0,
            Self::BeyondLimits(_) | Self::Inside(..) => 1.0,
            Self::OutOfReach { short } => 3.0 - short.min(1.0),
            Self::CannotTurnThatWay => 3.0,
            Self::Touches(_) => 4.0,
            Self::StopsShort { reached, .. } => 5.0 + reached.min(1.0),
            Self::NotClear(_) => 7.0,
            Self::FingersTouch(_) | Self::NoGrip { .. } => 8.0,
            Self::NotUpright | Self::NoWay => 9.0,
        }
    }

    /// What touches.
    pub fn pairs(&self) -> &[(String, String)] {
        match self {
            Self::StillTouches(pairs)
            | Self::Touches(pairs)
            | Self::NotClear(pairs)
            | Self::FingersTouch(pairs)
            | Self::StopsShort { pairs, .. } => pairs,
            _ => &[],
        }
    }

    /// Whether both are the same but for how far they get.
    fn is_like(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::OutOfReach { .. }, Self::OutOfReach { .. }) => true,
            (Self::StopsShort { pairs: a, .. }, Self::StopsShort { pairs: b, .. }) => a == b,
            _ => self == other,
        }
    }
}

fn touching(pairs: &[(String, String)]) -> String {
    listed(pairs.iter().map(|(a, b)| format!("'{a}' touches '{b}'")))
}

impl fmt::Display for Obstacle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoTargets => write!(f, "the list of what to try is empty"),
            Self::StillTouches(pairs) => {
                write!(f, "{} already before the step", touching(pairs))
            }
            Self::BeyondLimits(joints) => write!(f, "{}", listed(joints)),
            Self::Inside(object, others) => {
                let others = listed(others.iter().map(|o| format!("'{o}'")));
                write!(f, "'{object}' would be inside {others}")
            }
            Self::OutOfReach { short } => {
                write!(
                    f,
                    "out of reach, the tool gets no closer than {:.1} mm",
                    1e3 * short
                )
            }
            Self::CannotTurnThatWay => {
                write!(f, "the tool gets there but cannot be turned that way")
            }
            Self::Touches(pairs) => write!(f, "{} there", touching(pairs)),
            Self::StopsShort {
                reached,
                least,
                pairs,
            } => {
                let because = match pairs.is_empty() {
                    true => "the arm cannot follow further".to_string(),
                    false => format!("then {}", touching(pairs)),
                };
                write!(
                    f,
                    "there is room for {:.1} mm of a straight motion of at least {:.1} mm, {because}",
                    1e3 * reached,
                    1e3 * least
                )
            }
            Self::NotClear(pairs) => {
                write!(
                    f,
                    "{} at the other end of the straight motion",
                    touching(pairs)
                )
            }
            Self::FingersTouch(pairs) if pairs.is_empty() => {
                write!(f, "something is in the way of the fingers")
            }
            Self::FingersTouch(pairs) => {
                write!(f, "{} when the fingers move", touching(pairs))
            }
            Self::NoGrip { touching, needed } => write!(
                f,
                "the fingers do not hold it: {touching} of {needed} touch it when they close"
            ),
            Self::NotUpright => write!(f, "the object is tilted at one end of the motion"),
            Self::NoWay => write!(f, "no way there was found, though both ends are fine"),
        }
    }
}

/// How things are when a step does not work, to look at.
#[derive(Debug, Clone, PartialEq)]
pub struct Sight {
    /// State of the arm.
    pub q: Vec<f64>,
    /// Joints that are not on the chain.
    pub(crate) fingers: Vec<(String, f64)>,
    pub(crate) placed: Vec<(String, Isometry3<f64>)>,
    /// The object that is held, and its pose relative to the last link.
    pub(crate) held: Option<(String, Isometry3<f64>)>,
    /// Where the tool was to get, if that is known.
    pub goal: Option<Isometry3<f64>>,
    /// What is in the way of each other.
    pub touching: Vec<(String, String)>,
}

impl Sight {
    pub(crate) fn new(
        scene: &PlanningScene,
        q: Vec<f64>,
        goal: Option<&Isometry3<f64>>,
        obstacle: &Obstacle,
    ) -> Self {
        let chain = scene.chain();
        let placed = scene.objects().iter().map(|o| (o.name.clone(), o.pose));
        let hand = chain.link_poses(&q).last().copied().unwrap_or_default();
        let held = scene.held_objects(&q).into_iter().next();
        let mut touching = obstacle.pairs().to_vec();
        if let Obstacle::Inside(object, others) = obstacle {
            touching.extend(others.iter().map(|o| (object.clone(), o.clone())));
        }
        Self {
            fingers: chain.other_joints().to_vec(),
            placed: placed.collect(),
            held: held.map(|o| (o.name, hand.inverse() * o.pose)),
            goal: goal.copied(),
            touching,
            q,
        }
    }

    /// The scene of the task with everything where it is by then.
    pub fn scene(&self, task: &TaskRecord) -> RoboticsResult<PlanningScene> {
        let mut scene = task.scene.clone();
        if let Some(model) = &task.gripper.model {
            move_fingers(&mut scene, model, &self.fingers)?;
        }
        let taken: Vec<String> = scene.attached_objects().map(|h| h.0.to_string()).collect();
        for name in taken {
            scene.detach_object(&name, &self.q)?;
        }
        // Some may have been taken away by then.
        let known = |name: &String| {
            let placed = self.placed.iter().any(|p| p.0 == *name);
            placed || self.held.as_ref().is_some_and(|h| h.0 == *name)
        };
        let gone = scene.objects().iter().map(|o| o.name.clone());
        for name in gone.filter(|name| !known(name)).collect::<Vec<_>>() {
            scene.remove_object(&name);
        }
        let hand = scene.chain().link_poses(&self.q).last().copied();
        let held = self.held.iter();
        let held = held.map(|(name, grip)| (name, hand.unwrap_or_default() * grip));
        let placed = self.placed.iter().map(|(name, pose)| (name, *pose));
        for (name, pose) in placed.chain(held) {
            if let Some(object) = scene.remove_object(name) {
                scene.add_object(WorldObject { pose, ..object });
            }
        }
        if let Some((name, _)) = &self.held {
            let link = scene.chain().link_names().last().cloned();
            scene.attach_object(name, &link.unwrap_or_default(), &self.q)?;
        }
        Ok(scene)
    }
}

pub(crate) fn move_fingers(
    scene: &mut PlanningScene,
    model: &RobotModel,
    joints: &Joints,
) -> RoboticsResult<()> {
    let joints: Vec<(&str, f64)> = joints.iter().map(|(name, at)| (&name[..], *at)).collect();
    scene.move_others(model, &joints)
}

/// One way to do a step, seen from one state before it.
#[derive(Debug, Clone)]
pub(crate) struct Attempt {
    /// Which target.
    pub(crate) choice: Option<usize>,
    pub(crate) obstacle: Obstacle,
    pub(crate) sight: Sight,
}

/// An [`Obstacle`] with how many ways it stops, and what that looks like in the
/// one that gets furthest.
#[derive(Debug, Clone, PartialEq)]
pub struct Seen {
    pub obstacle: Obstacle,
    pub ways: usize,
    pub sight: Sight,
}

/// A step that cannot be done after any of those before it.
#[derive(Debug, Clone, PartialEq)]
pub struct Cause {
    /// Where the step is: its number in the list of the task, and if that is a
    /// choice also the number of the list and that in there, and so on. All
    /// count from 0.
    pub at: Vec<usize>,
    pub name: String,
    /// The most frequent one first. Empty if each step can be done, but no
    /// combination of all of them was found.
    pub obstacles: Vec<Seen>,
}

/// A change to a task.
#[derive(Debug, Clone, PartialEq)]
pub struct TaskFix {
    /// The step that it is for, see [`Cause::at`].
    pub at: Vec<usize>,
    pub change: Change,
}

/// What to change.
#[derive(Debug, Clone, PartialEq)]
pub enum Change {
    /// Open the fingers before the step.
    OpenFingers,
    /// Move straight away before the step: this step is to come before it.
    BackOff(Straight),
    /// Ask for a straight motion between these lengths \[m\].
    Length(f64, f64),
    /// Move all targets by this, in the frame that they are given in \[m\].
    MoveTargets(Vector3<f64>),
    /// Turn all targets about their own z axis \[rad\].
    TurnTargets(f64),
    /// Move the tool in all grasps of the object, along its own axes \[m\].
    MoveGrasps(Vector3<f64>),
    /// Have this object somewhere else before the task \[m\].
    MoveObject(String, Vector3<f64>),
    /// Let the object tilt by this angle, or as it likes \[rad\].
    Tilt(Option<f64>),
    /// Allow these two to touch, but only if they are meant to.
    Allow(String, String),
    /// Take these objects away.
    Remove(Vec<String>),
    /// Try more arm postures for each target, and longer for each way.
    TryHarder { postures: usize, iterations: usize },
    /// All of these, one after the other. None of them is enough.
    Together(Vec<TaskFix>),
}

/// A step that cannot be done, and what gets past it.
#[derive(Debug, Clone, PartialEq)]
pub struct TaskProblem {
    /// More than one if there is a choice of steps.
    pub causes: Vec<Cause>,
    /// The least changes first. Empty if nothing that was tried helped.
    pub fixes: Vec<TaskFix>,
}

/// Result of [`Task::explain`].
#[derive(Debug, Clone, PartialEq)]
pub struct TaskExplanation {
    /// What is wrong with the state that the task starts from.
    pub start: Vec<Problem>,
    /// The steps that cannot be done, each with the first fixes of those before
    /// it. Empty if a plan was found.
    pub problems: Vec<TaskProblem>,
    /// Whether there is a plan with the first fix of each problem. If there is
    /// only one problem, any of its fixes is enough then.
    pub enough: bool,
}

/// Numbers from 1, as in the errors of [`Task::plan`].
fn place_of(at: &[usize]) -> String {
    let mut text = format!("step {}", at[0] + 1);
    for part in at[1..].chunks(2) {
        text += &format!(", choice {}", part[0] + 1);
        text += &part
            .get(1)
            .map_or(String::new(), |j| format!(", step {}", j + 1));
    }
    text
}

fn along(by: &Vector3<f64>) -> String {
    let (far, k) = (by.norm(), by.iamax());
    if by[k].abs() > 0.999 * far {
        let sign = if by[k] > 0.0 { '+' } else { '-' };
        return format!("{:.1} mm along {sign}{}", 1e3 * far, ["x", "y", "z"][k]);
    }
    let [x, y, z] = [by.x, by.y, by.z].map(|v| 1e3 * v);
    format!("({x:.1}, {y:.1}, {z:.1}) mm")
}

impl fmt::Display for TaskFix {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let step = place_of(&self.at);
        match &self.change {
            Change::Together(all) => {
                let all: Vec<String> = all.iter().map(ToString::to_string).collect();
                write!(f, "{}", all.join(", and "))
            }
            Change::OpenFingers => write!(f, "open the fingers before {step}"),
            Change::BackOff(way) => write!(
                f,
                "move straight away for {:.0} to {:.0} mm before {step}",
                1e3 * way.length.0,
                1e3 * way.length.1
            ),
            Change::Length(least, most) => write!(
                f,
                "ask for a straight motion of {:.1} to {:.1} mm in {step}",
                1e3 * least,
                1e3 * most
            ),
            Change::MoveTargets(by) => write!(f, "move where {step} leads to by {}", along(by)),
            Change::TurnTargets(by) => write!(
                f,
                "turn where {step} leads to by {:.0} deg about its z axis",
                by.to_degrees()
            ),
            Change::MoveGrasps(by) => {
                write!(f, "grasp elsewhere, with the tool {} of its own", along(by))
            }
            Change::MoveObject(object, by) => {
                write!(
                    f,
                    "have '{object}' elsewhere at first, {} from there",
                    along(by)
                )
            }
            Change::Tilt(Some(by)) => {
                write!(
                    f,
                    "let the object tilt by {:.0} deg in {step}",
                    by.to_degrees()
                )
            }
            Change::Tilt(None) => write!(f, "do not keep the object upright in {step}"),
            Change::Allow(a, b) => {
                write!(f, "allow '{a}' and '{b}' to touch, if they are meant to")
            }
            Change::Remove(objects) => {
                let objects = listed(objects.iter().map(|o| format!("'{o}'")));
                write!(f, "take away {objects}")
            }
            Change::TryHarder {
                postures,
                iterations,
            } => write!(
                f,
                "try harder: {postures} postures and {iterations} iterations"
            ),
        }
    }
}

impl fmt::Display for Cause {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut place = place_of(&self.at);
        place.replace_range(..1, "S");
        write!(f, "{place} fails: {}.", self.name)?;
        if self.obstacles.is_empty() {
            return writeln!(f, " It can be done, but not together with the others.");
        }
        let ways: usize = self.obstacles.iter().map(|o| o.ways).sum();
        match ways {
            1 => writeln!(f)?,
            _ => writeln!(f, " Of {ways} ways")?,
        }
        for seen in &self.obstacles {
            match ways {
                1 => writeln!(f, "  {}", seen.obstacle)?,
                _ => writeln!(f, "  {:>3}: {}", seen.ways, seen.obstacle)?,
            }
        }
        Ok(())
    }
}

impl fmt::Display for TaskExplanation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.start.is_empty() && self.problems.is_empty() {
            return write!(f, "Nothing is wrong: a plan was found.");
        }
        let several = self.start.len() + self.problems.len() > 1;
        for problem in &self.start {
            writeln!(f, "{}", problem.reason)?;
            for fix in &problem.fixes {
                writeln!(f, "  - {fix}")?;
            }
        }
        for problem in &self.problems {
            for cause in &problem.causes {
                write!(f, "{cause}")?;
            }
            writeln!(
                f,
                "  {}",
                match (problem.fixes.len(), several || !self.enough) {
                    (0, _) => "Nothing that was tried helped.",
                    (1, false) => "This helps, as was tried:",
                    (_, false) => "Any of these helps, as was tried:",
                    (1, true) => "This gets past it, as was tried:",
                    (_, true) => "Any of these gets past it, as was tried:",
                }
            )?;
            for fix in &problem.fixes {
                writeln!(f, "  - {fix}")?;
            }
        }
        match (self.enough, several) {
            (true, true) => write!(f, "With the first one for each there is a plan."),
            (true, false) => write!(f, "With that there is a plan."),
            (false, _) => write!(f, "No plan was found yet."),
        }
    }
}

fn locate(steps: &[Step], step: &Step) -> Option<Vec<usize>> {
    steps.iter().enumerate().find_map(|(k, there)| {
        if std::ptr::eq(there, step) {
            return Some(vec![k]);
        }
        let Step::AnyOf(lists) = there else {
            return None;
        };
        lists.iter().enumerate().find_map(|(n, list)| {
            let rest = locate(list, step)?;
            Some([vec![k, n], rest].concat())
        })
    })
}

/// The list that a step is in, with its number there.
fn list_of<'s>(steps: &'s mut Vec<Step>, at: &[usize]) -> Option<(&'s mut Vec<Step>, usize)> {
    match at {
        [k] => (*k < steps.len()).then_some((steps, *k)),
        [k, n, rest @ ..] => match steps.get_mut(*k)? {
            Step::AnyOf(lists) => list_of(lists.get_mut(*n)?, rest),
            _ => None,
        },
        [] => None,
    }
}

/// Where the grasp is that the object is held with in a step, if that is in
/// this list or the one of the task.
fn grasp_before(steps: &mut Vec<Step>, at: &[usize]) -> Option<Vec<usize>> {
    let is_grasp = |step: &Step| {
        matches!(
            step,
            Step::Move {
                to: Target::Grasp { .. },
                ..
            }
        )
    };
    for keep in [at.len(), 1] {
        let at = &at[..keep];
        let (list, k) = list_of(steps, at)?;
        if let Some(k) = (0..=k).rev().find(|&k| is_grasp(&list[k])) {
            return Some([&at[..keep - 1], &[k]].concat());
        }
    }
    None
}

/// Follows a suggestion. Nothing is changed that does not exist.
pub(crate) fn follow(task: &mut TaskRecord, fix: &TaskFix) {
    let turn = |by: f64| UnitQuaternion::from_axis_angle(&Vector3::z_axis(), by);
    match &fix.change {
        Change::Allow(a, b) => return allow(&mut task.scene, a, b),
        Change::Remove(objects) => {
            for object in objects {
                task.scene.remove_object(object);
            }
            return;
        }
        Change::MoveObject(object, by) => return move_object(&mut task.scene, object, by),
        Change::Together(all) => return all.iter().for_each(|fix| follow(task, fix)),
        Change::TryHarder {
            postures,
            iterations,
        } => {
            let config = &mut task.config;
            config.postures = config.postures.max(*postures);
            for most in [
                &mut config.rrt.max_iterations,
                &mut config.constrained.max_iterations,
            ] {
                *most = (*most).max(*iterations);
            }
            return;
        }
        _ => {}
    }
    let at = match &fix.change {
        Change::MoveGrasps(_) => grasp_before(&mut task.steps, &fix.at),
        _ => Some(fix.at.clone()),
    };
    let Some((list, k)) = at.and_then(|at| list_of(&mut task.steps, &at)) else {
        return;
    };
    let each = |poses: &mut Vec<Isometry3<f64>>| match &fix.change {
        Change::MoveTargets(by) => {
            poses
                .iter_mut()
                .for_each(|p| *p = Translation3::from(*by) * *p);
        }
        Change::TurnTargets(by) => poses.iter_mut().for_each(|p| *p *= turn(*by)),
        Change::MoveGrasps(by) => poses.iter_mut().for_each(|p| *p *= Translation3::from(*by)),
        _ => {}
    };
    match (&fix.change, &mut list[k]) {
        (Change::OpenFingers, _) => list.insert(k, Step::Fingers(task.gripper.open.clone())),
        (Change::BackOff(way), _) => list.insert(k, Step::Straight(*way)),
        (
            Change::Length(least, most),
            Step::Straight(way)
            | Step::Move {
                arrive: Some(way), ..
            },
        ) => way.length = (*least, *most),
        (Change::Tilt(by), Step::Move { keep_upright, .. }) => *keep_upright = *by,
        (_, Step::Move { to, .. }) => match to {
            Target::Tool(poses) | Target::Place { poses, .. } => each(poses),
            Target::Grasp { grasps, .. } => each(grasps),
            Target::Joints(_) => {}
        },
        _ => {}
    }
}

fn move_object(scene: &mut PlanningScene, name: &str, by: &Vector3<f64>) {
    let there = scene.objects().iter().find(|o| o.name == name).cloned();
    if let Some(mut object) = there {
        object.pose.translation.vector += by;
        scene.add_object(object);
    }
}

/// All objects that the steps are about.
fn named(steps: &[Step], names: &mut Vec<String>) {
    for step in steps {
        match step {
            Step::Grasp(object) => names.push(object.clone()),
            Step::Move { to, .. } => match to {
                Target::Grasp { object, .. } => names.push(object.clone()),
                Target::Place { on: Some(on), .. } => names.push(on.clone()),
                _ => {}
            },
            Step::AnyOf(lists) => lists.iter().for_each(|list| named(list, names)),
            _ => {}
        }
    }
}

/// Puts the same obstacles together.
fn summed_up(attempts: Vec<Attempt>) -> Vec<Seen> {
    let mut all: Vec<Seen> = Vec::new();
    for Attempt {
        obstacle, sight, ..
    } in attempts
    {
        match all.iter_mut().find(|s| s.obstacle.is_like(&obstacle)) {
            Some(seen) => {
                seen.ways += 1;
                if obstacle.progress() > seen.obstacle.progress() {
                    (seen.obstacle, seen.sight) = (obstacle, sight);
                }
            }
            None => all.push(Seen {
                obstacle,
                ways: 1,
                sight,
            }),
        }
    }
    all.sort_by_key(|seen| std::cmp::Reverse(seen.ways));
    all
}

/// Steps that were still to be done when it got stuck. 0 if there is a plan.
fn left(task: &TaskRecord, parts: &[usize]) -> Option<usize> {
    let whole = task.task().ok()?;
    if !task.scene.is_state_valid(&task.start) {
        return None;
    }
    let search = Search::new(&whole, &task.start).ok()?;
    let plans = search.plans(1, parts).ok()?;
    match plans.is_empty() {
        true => Some(task.steps.len() - search.furthest()),
        false => Some(0),
    }
}

impl Task<'_> {
    /// Looks for the steps that keep this task from being planned, and for
    /// changes that help. This plans many times over, so it is for when a plan
    /// has failed. It takes some seconds then.
    pub fn explain(&self, start: &[f64]) -> RoboticsResult<TaskExplanation> {
        let mut task = TaskRecord::new(self, start);
        let mut why = TaskExplanation {
            start: Vec::new(),
            problems: Vec::new(),
            enough: false,
        };
        if !task.scene.is_state_valid(start) {
            let config = ExplainConfig {
                rrt: task.config.rrt.clone(),
                ..ExplainConfig::default()
            };
            why.start = explain(&task.scene, start, Goal::Joints(start), &config)?.problems;
            // The goal has the same problems as the start.
            let of_goal = |p: &Problem| {
                use crate::explain::Reason::{GoalBeyondLimits, GoalStateTouches};
                matches!(p.reason, GoalBeyondLimits(_) | GoalStateTouches(_))
            };
            why.start.retain(|p| !of_goal(p));
            task.follow_start(&why.start);
            if !task.scene.is_state_valid(&task.start) {
                return Ok(why);
            }
        }
        if left(&task, &[FIRST_TRY, 1]) == Some(0) {
            why.enough = true;
            return Ok(why);
        }
        let mut others = OTHERS;
        let (problems, end) = look(&task, ROUNDS, &mut others)?;
        why.problems = problems;
        why.enough = end != End::Stuck;
        Ok(why)
    }
}

/// How a task ends with the first fix of each problem.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum End {
    Stuck,
    /// There is a plan, but it takes luck.
    Lucky,
    Planned,
}

/// Whether a plan is found with other random numbers too.
fn end_of(task: &TaskRecord) -> End {
    let mut task = task.clone();
    for seed in [
        &mut task.config.rrt.seed,
        &mut task.config.constrained.seed,
        &mut task.config.ik.seed,
    ] {
        *seed = seed.wrapping_add(1);
    }
    match left(&task, &[FIRST_TRY, 1]) {
        Some(0) => End::Planned,
        _ => End::Lucky,
    }
}

/// What is wrong with a task that has no plan, one step after the other.
fn look(
    task: &TaskRecord,
    rounds: usize,
    others: &mut usize,
) -> RoboticsResult<(Vec<TaskProblem>, End)> {
    let (causes, mut found) = stuck_at(task, None)?;
    // Those that are enough, if any are.
    let least = found.iter().map(|f| f.0).min();
    found.retain(|f| Some(f.0) == least);
    let fixes = found.into_iter().map(|f| f.1).collect();
    let mut problem = TaskProblem { causes, fixes };
    let mut best: Option<(usize, Vec<TaskProblem>, End)> = None;
    for (n, fix) in problem.fixes.iter().enumerate() {
        if n > 0 {
            if *others == 0 {
                break;
            }
            *others -= 1;
        }
        let mut changed = task.clone();
        follow(&mut changed, fix);
        let (rest, end) = match least {
            Some(0) => (Vec::new(), end_of(&changed)),
            _ if rounds > 1 => look(&changed, rounds - 1, others)?,
            _ => (Vec::new(), End::Stuck),
        };
        if best.as_ref().map_or(true, |best| end > best.2) {
            best = Some((n, rest, end));
        }
        if end == End::Planned {
            break;
        }
    }
    let Some((n, rest, end)) = best else {
        return Ok((vec![problem], End::Stuck));
    };
    problem.fixes[..=n].rotate_right(1);
    let mut problems = vec![problem];
    problems.extend(rest);
    Ok((problems, end))
}

/// The steps that a task gets no further than, and what gets past them, or leaves
/// fewer steps than this.
fn stuck_at(task: &TaskRecord, fewer: Option<usize>) -> RoboticsResult<(Vec<Cause>, Vec<Found>)> {
    let whole = task.task()?;
    let search = Search::new(&whole, &task.start)?;
    // It goes on from what was planned before.
    if !search.plans(1, &[FIRST_TRY, 1])?.is_empty() {
        return Ok((Vec::new(), Vec::new()));
    }
    let (furthest, stuck) = search.stuck()?;
    let left = fewer.unwrap_or(task.steps.len() - furthest);
    let mut causes = Vec::new();
    let mut found: Vec<Found> = Vec::new();
    let mut grips = Vec::new();
    for stuck in stuck {
        let Some(at) = locate(&whole.steps, stuck.step) else {
            continue;
        };
        let obstacles = summed_up(stuck.attempts.clone());
        let tries = Tries {
            task,
            left,
            at: &at,
            stuck: &stuck,
        };
        for fix in tries.fixes(&obstacles) {
            if !found.iter().any(|(_, f)| f.change == fix.1.change) {
                found.push(fix);
            }
        }
        if fewer.is_none() && found.is_empty() {
            grips.extend(tries.grip(&obstacles)?);
        }
        causes.push(Cause {
            name: stuck.step.name(),
            obstacles,
            at,
        });
    }
    if causes.is_empty() {
        causes.push(Cause {
            at: vec![furthest],
            name: whole.steps[furthest].name(),
            obstacles: Vec::new(),
        });
    }
    if found.is_empty() {
        for first in grips {
            found.extend(two_at_once(task, &first, left)?);
        }
    }
    Ok((causes, found))
}

/// Changes that get past a step together with this one, which does not alone.
fn two_at_once(task: &TaskRecord, first: &TaskFix, fewer: usize) -> RoboticsResult<Vec<Found>> {
    let mut changed = task.clone();
    follow(&mut changed, first);
    let mut found = Vec::new();
    for (_, mut second) in stuck_at(&changed, Some(fewer))?.1 {
        let all = match first.change {
            Change::OpenFingers => {
                // The steps have the numbers of before then.
                let last = first.at.len() - 1;
                let is_after = second.at.get(last) > first.at.get(last);
                if is_after && second.at[..last] == first.at[..last] {
                    second.at[last] -= 1;
                }
                vec![second, first.clone()]
            }
            _ => vec![first.clone(), second],
        };
        let fix = TaskFix {
            at: first.at.clone(),
            change: Change::Together(all),
        };
        let mut both = task.clone();
        follow(&mut both, &fix);
        if let Some(now) = left(&both, &[FIRST_TRY]).filter(|now| *now < fewer) {
            found.push((now, fix));
        }
    }
    Ok(found)
}

/// Changes to try because of one step.
struct Tries<'t> {
    task: &'t TaskRecord,
    /// See [`left`].
    left: usize,
    at: &'t [usize],
    stuck: &'t Stuck<'t>,
}

/// The steps that are left with a change, and that.
type Found = (usize, TaskFix);

impl Tries<'_> {
    fn fix(&self, change: Change) -> TaskFix {
        TaskFix {
            at: self.at.to_vec(),
            change,
        }
    }

    /// Whether the step alone can be done with a change that leaves the ones
    /// before as they are.
    fn is_quick(&self, change: &Change) -> bool {
        let fix = self.fix(change.clone());
        let mut changed = self.task.clone();
        follow(&mut changed, &fix);
        let Ok(whole) = changed.task() else {
            return false;
        };
        let Ok(search) = Search::new(&whole, &changed.start) else {
            return false;
        };
        let mut steps = whole.steps.clone();
        let Some((list, k)) = list_of(&mut steps, self.at) else {
            return false;
        };
        let step = &list[k];
        let every = self.stuck.states.len().div_ceil(QUICK).max(1);
        self.stuck.states.iter().step_by(every).any(|state| {
            let mut state: State = state.clone();
            for scene in [&mut state.clear, &mut state.now] {
                match change {
                    Change::Allow(a, b) => allow(Arc::make_mut(scene), a, b),
                    Change::Remove(objects) => {
                        for object in objects {
                            Arc::make_mut(scene).remove_object(object);
                        }
                    }
                    Change::MoveObject(object, by) => {
                        move_object(Arc::make_mut(scene), object, by);
                    }
                    _ => {}
                }
            }
            let is_move = matches!(step, Step::Move { .. });
            (!is_move || state.free_scene().is_motion_valid(&state.q, &state.q))
                && search.ways(step, &state).is_ok_and(|ways| !ways.is_empty())
        })
    }

    /// The change with the steps that are left with it, if these are fewer.
    fn whole(&self, change: Change, parts: &[usize]) -> Option<Found> {
        self.tried(self.fix(change), parts)
    }

    fn tried(&self, fix: TaskFix, parts: &[usize]) -> Option<Found> {
        let mut changed = self.task.clone();
        follow(&mut changed, &fix);
        let left = left(&changed, parts)?;
        (left < self.left).then_some((left, fix))
    }

    /// The smallest change of a kind that is enough, or gets furthest: each of
    /// these sizes in several ways.
    fn smallest(
        &self,
        sizes: &[f64],
        ways: usize,
        unit: f64,
        quick: bool,
        make: impl Fn(usize, f64) -> Option<Change>,
    ) -> Option<Found> {
        let mut plans = PLANS;
        let mut best: Option<Found> = None;
        let mut done = vec![false; ways];
        let mut before = 0.0;
        for &size in sizes {
            for (way, done) in done.iter_mut().enumerate() {
                let Some(change) = make(way, size).filter(|_| !*done) else {
                    continue;
                };
                if quick && !self.is_quick(&change) {
                    continue;
                }
                if plans == 0 {
                    return best;
                }
                let Some(mut found) = self.whole(change, &[FIRST_TRY]) else {
                    plans -= usize::from(quick);
                    continue;
                };
                *done = true;
                // As little of it as will do.
                let (mut low, mut high) = (before, size);
                for _ in 0..4 {
                    let middle = (low + high) / 2.0;
                    let less = make(way, middle).filter(|c| !quick || self.is_quick(c));
                    let less = less.and_then(|c| self.whole(c, &[FIRST_TRY]));
                    match less.filter(|less| less.0 <= found.0) {
                        Some(less) => (found, high) = (less, middle),
                        None => low = middle,
                    }
                }
                // Not just at the edge, and in round numbers.
                let unit = if high > 100.0 * unit {
                    10.0 * unit
                } else {
                    unit
                };
                let more = make(way, ((high / unit).ceil() + 1.0) * unit);
                let more = more.filter(|c| !quick || self.is_quick(c));
                let more = more.and_then(|c| self.whole(c, &[FIRST_TRY]));
                if let Some(more) = more.filter(|more| more.0 <= found.0) {
                    found = more;
                }
                if found.0 == 0 {
                    return Some(found);
                }
                if best.as_ref().map_or(true, |best| found.0 < best.0) {
                    best = Some(found);
                }
            }
            before = size;
        }
        best
    }

    /// What helps, the least change first.
    fn fixes(&self, obstacles: &[Seen]) -> Vec<Found> {
        let mut found = Vec::new();
        let any = |is: fn(&Obstacle) -> bool| obstacles.iter().any(|s| is(&s.obstacle));
        let step = self.stuck.step;
        let Some(state) = self.stuck.states.first() else {
            return found;
        };
        let whole = |change| self.whole(change, &[FIRST_TRY]);

        // Things that are easily forgotten.
        let hand = &self.task.gripper;
        if hand.model.is_some() && !hand.is_open(&state.now) && state.held.is_none() {
            let is_grasp = matches!(
                step,
                Step::Grasp(_)
                    | Step::Move {
                        to: Target::Grasp { .. },
                        ..
                    }
            );
            // Before the hand is at the object.
            let there = grasp_before(&mut self.task.steps.clone(), self.at);
            if let Some(at) = there.filter(|_| is_grasp) {
                let change = Change::OpenFingers;
                found.extend(self.tried(TaskFix { at, change }, &[FIRST_TRY]));
            }
        }
        if any(|o| matches!(o, Obstacle::StillTouches(_) | Obstacle::FingersTouch(_))) {
            let length = (0.02, 0.1);
            let way = match state.held {
                Some(_) => Straight::base([0.0, 0.0, 1.0], length),
                None => Straight::tool([0.0, 0.0, -1.0], length),
            };
            let helps = whole(Change::BackOff(way));
            if helps.as_ref().is_some_and(|found| found.0 == 0) {
                // It is not about where the step leads.
                found.extend(helps);
                self.freed(obstacles, state, &mut found);
                return found;
            }
            found.extend(helps);
        }
        if let Step::Move {
            keep_upright: Some(angle),
            ..
        } = step
        {
            let wider = [2.0, 4.0].iter().map(|k| Some(angle * k));
            let wider = wider.filter(|w| w.is_some_and(|w| w < 1.6)).chain([None]);
            found.extend(wider.map(Change::Tilt).find_map(whole));
        }

        self.lengths(obstacles, &mut found);
        self.moved(obstacles, state, &mut found);

        // The search itself.
        let config = &self.task.config;
        let iterations = match step {
            Step::Move {
                keep_upright: Some(_),
                ..
            } => config.constrained.max_iterations,
            _ => config.rrt.max_iterations,
        };
        let harder = Change::TryHarder {
            postures: 4 * config.postures,
            iterations: 4 * iterations,
        };
        if any(|o| matches!(o, Obstacle::NoWay)) || obstacles.is_empty() {
            if iterations < LONG {
                found.extend(self.whole(harder, &[FIRST_TRY, 1]));
            }
        } else if any(|o| {
            matches!(
                o,
                Obstacle::Touches(_) | Obstacle::StopsShort { .. } | Obstacle::NotClear(_)
            )
        }) && self.is_quick(&harder)
        {
            found.extend(whole(harder));
        }

        self.freed(obstacles, state, &mut found);
        found
    }

    /// What makes the fingers hold the object, if it does not matter how the arm
    /// gets there and what else is in the way.
    fn grip(&self, obstacles: &[Seen]) -> RoboticsResult<Option<TaskFix>> {
        let hand = &self.task.gripper;
        let none = |s: &Seen| matches!(s.obstacle, Obstacle::NoGrip { .. });
        let (Step::Grasp(object), Some(_)) = (self.stuck.step, &hand.model) else {
            return Ok(None);
        };
        if !obstacles.iter().any(none) {
            return Ok(None);
        }
        let mut best: Option<(f64, Vector3<f64>)> = None;
        for state in self.stuck.states.iter().take(QUICK) {
            if !hand.is_open(&state.now) {
                let at = grasp_before(&mut self.task.steps.clone(), self.at);
                let change = Change::OpenFingers;
                return Ok(at.map(|at| TaskFix { at, change }));
            }
            let mut scene = (*state.now).clone();
            let Some(item) = scene.remove_object(object) else {
                continue;
            };
            let others: Vec<String> = scene.objects().iter().map(|o| o.name.clone()).collect();
            for other in others {
                scene.remove_object(&other);
            }
            let tool = scene.chain().forward_kinematics(&state.q);
            let mut holds = |by: Vector3<f64>| -> RoboticsResult<bool> {
                let pose = Translation3::from(tool.rotation * -by) * item.pose;
                scene.add_object(WorldObject {
                    pose,
                    ..item.clone()
                });
                for link in &hand.links {
                    scene.allow_object_collision(link, object)?;
                }
                Ok(hand.until_touching(&scene, &state.q, object)?.is_ok())
            };
            for k in 0..6 {
                let axis = Vector3::ith(k / 2, if k % 2 == 0 { 1.0 } else { -1.0 });
                for far in (1..=GRIP).map(|n| 0.005 * f64::from(n)) {
                    if best.is_some_and(|best| far >= best.0) {
                        break;
                    }
                    if holds(axis * far)? {
                        // Not just at the edge.
                        let more = far + 0.01;
                        let by = if holds(axis * more)? { more } else { far };
                        best = Some((far, axis * by));
                    }
                }
            }
        }
        Ok(best.map(|(_, by)| self.fix(Change::MoveGrasps(by))))
    }

    /// Other lengths of the straight motion.
    fn lengths(&self, obstacles: &[Seen], found: &mut Vec<Found>) {
        let (Step::Straight(way)
        | Step::Move {
            arrive: Some(way), ..
        }) = self.stuck.step
        else {
            return;
        };
        let (least, most) = way.length;
        let reached = self.stuck.attempts.iter().map(|a| match a.obstacle {
            Obstacle::StopsShort { reached, .. } => reached,
            _ => 0.0,
        });
        // A little less, in tenths of a millimetre. How far the arm gets on a long
        // way depends on its posture.
        let mut reached: Vec<f64> = reached
            .map(|r| if r > LONG_WAY { 0.9 * r } else { r })
            .map(|r| (1e4 * r - 0.5).floor() * 1e-4)
            .filter(|r| *r >= 1e-3 && *r < least)
            .collect();
        reached.sort_by(|a, b| b.total_cmp(a));
        reached.dedup();
        let shorter = reached.into_iter().take(4);
        // Or not all the way, if there is no room to go on from there.
        let shorter = shorter.flat_map(|r| {
            let tenths = |v: f64| (1e4 * v).ceil() * 1e-4;
            let part = (tenths(0.5 * r), tenths(0.8 * r));
            [Change::Length(r, most), Change::Length(part.0, part.1)]
        });
        let not_clear = |s: &Seen| matches!(s.obstacle, Obstacle::NotClear(_));
        let longer = obstacles.iter().any(not_clear);
        let longer = [1.5, 2.0, 3.0, 5.0].into_iter().filter(move |_| longer);
        let longer = longer.map(|k| Change::Length(least, most * k));
        let fits = shorter
            .chain(longer)
            .filter(|change| self.is_quick(change))
            .find_map(|change| self.whole(change, &[FIRST_TRY]));
        found.extend(fits);
    }

    /// Other places for the targets, the grasps and the object.
    fn moved(&self, obstacles: &[Seen], state: &State, found: &mut Vec<Found>) {
        let short = obstacles.iter().map(|s| match s.obstacle {
            Obstacle::OutOfReach { short } => short,
            _ => 0.0,
        });
        // Less is not worth a try.
        let short = short.fold(f64::INFINITY, f64::min);
        let sizes: Vec<f64> = FAR.into_iter().filter(|far| *far > short).collect();
        let axes = |k: usize| Vector3::ith(k / 2, if k % 2 == 0 { 1.0 } else { -1.0 });
        let towards = |at: &Vector3<f64>| {
            let flat = Vector3::new(-at.x, -at.y, 0.0);
            flat.try_normalize(1e-6)
        };
        let scene = state.free_scene();
        let near = scene.padding() + REST;
        let rests = |object: &WorldObject| !scene.objects_near(object, near).is_empty();

        let step = self.stuck.step;
        if let Step::Move { to, .. } = step {
            match to {
                Target::Tool(poses) if !poses.is_empty() => {
                    let back = towards(&poses[0].translation.vector);
                    let make = |way: usize, far: f64| {
                        let by = if way == 6 { back? } else { axes(way) };
                        Some(Change::MoveTargets(by * far))
                    };
                    found.extend(self.smallest(&sizes, 7, 1e-3, true, make));
                }
                Target::Place { poses, on } if !poses.is_empty() => {
                    let there = |name: &String| scene.objects().iter().find(|o| o.name == *name);
                    let from = on.as_ref().and_then(there);
                    let from = from.map_or_else(Isometry3::identity, |o| o.pose);
                    let back = towards(&poses[0].translation.vector).filter(|_| on.is_none());
                    // What stands on something still has to. If it is inside,
                    // the least way up ends on top.
                    let stands = |way: usize, by: Vector3<f64>| {
                        state.held.iter().any(|held| {
                            let at = |pose: &Isometry3<f64>, by: Vector3<f64>| WorldObject {
                                pose: from * (Translation3::from(by) * pose),
                                ..held.item.clone()
                            };
                            let is_inside = |mut object: WorldObject| {
                                object.shape = smaller(&object.shape);
                                !scene.objects_near(&object, 1e-9).is_empty()
                            };
                            poses.iter().any(|p| {
                                let now = at(p, Vector3::zeros());
                                !rests(&now) || rests(&at(p, by)) || (way == 4 && is_inside(now))
                            })
                        })
                    };
                    let make = |way: usize, far: f64| {
                        let by = if way == 6 { back? } else { axes(way) } * far;
                        stands(way, by).then_some(Change::MoveTargets(by))
                    };
                    found.extend(self.smallest(&sizes, 7, 1e-3, true, make));
                }
                _ => {}
            }
            if !matches!(to, Target::Joints(_)) {
                let make = |way: usize, by: f64| {
                    let by = if way == 0 { by } else { -by };
                    Some(Change::TurnTargets(by))
                };
                let turns = [15.0, 30.0, 60.0, 90.0, 180.0].map(f64::to_radians);
                found.extend(self.smallest(&turns, 2, 1f64.to_radians(), true, make));
            }
        }

        // The object in the hand or to be grasped, if it has not been moved.
        let object = match (&state.held, step) {
            (Some(held), _) => &held.item.name,
            (
                None,
                Step::Grasp(object)
                | Step::Move {
                    to: Target::Grasp { object, .. },
                    ..
                },
            ) => object,
            _ => return,
        };
        let is_first = matches!(
            step,
            Step::Move {
                to: Target::Grasp { .. },
                ..
            }
        );
        if matches!(step, Step::Move { .. }) && !is_first {
            return;
        }
        let hand = |way: usize, far: f64| Some(Change::MoveGrasps(axes(way) * far));
        let near: Vec<f64> = FAR.into_iter().filter(|far| *far <= 0.08).collect();
        if short <= 0.08 {
            found.extend(self.smallest(&near, 6, 1e-3, is_first, hand));
        }
        let first = self.task.scene.objects().iter().find(|o| o.name == *object);
        let Some(first) = first else { return };
        let later = state.clear.objects().iter().find(|o| o.name == *object);
        let is_there = |o: &WorldObject| {
            (o.pose.translation.vector - first.pose.translation.vector).norm() < 1e-6
        };
        if !later.is_some_and(is_there) {
            return;
        }
        let scene = &self.task.scene;
        let back = towards(&first.pose.translation.vector);
        let make = |way: usize, far: f64| {
            let by = match way {
                4 => back?,
                5 => -back?,
                way => axes(way),
            } * far;
            let mut object = first.clone();
            object.pose.translation.vector += by;
            let inside = WorldObject {
                shape: smaller(&object.shape),
                ..object.clone()
            };
            let stands = |o: &WorldObject| !scene.objects_near(o, near_enough(scene)).is_empty();
            let fits =
                scene.objects_near(&inside, 1e-9).is_empty() && (!stands(first) || stands(&object));
            fits.then(|| Change::MoveObject(object.name.clone(), by))
        };
        found.extend(self.smallest(&sizes, 6, 1e-3, is_first, make));
    }

    /// Contacts that may be meant, and objects that are in the way.
    fn freed(&self, obstacles: &[Seen], state: &State, found: &mut Vec<Found>) {
        let mut used = Vec::new();
        named(&self.task.steps, &mut used);
        used.extend(state.held.iter().map(|h| h.item.name.clone()));
        let mut pairs: Vec<(String, String)> = Vec::new();
        for seen in obstacles {
            for pair in &seen.sight.touching {
                if !pairs.contains(pair) {
                    pairs.push(pair.clone());
                }
            }
        }
        let is_hand = |name: &String| used.contains(name) || self.task.gripper.links.contains(name);
        let meant = pairs.iter().filter(|(a, b)| is_hand(a) || is_hand(b));
        for (a, b) in meant.take(PLANS) {
            let change = Change::Allow(a.clone(), b.clone());
            if self.is_quick(&change) {
                found.extend(self.whole(change, &[FIRST_TRY]));
            }
        }
        // What nothing stands on.
        let scene = &self.task.scene;
        let stands_on = |object: &WorldObject| {
            let mut lower = object.clone();
            lower.pose.translation.vector.z -= 2.0 * near_enough(scene);
            lower.shape = smaller(&lower.shape);
            scene.objects_near(&lower, 1e-9)
        };
        let moved = scene.objects().iter().filter(|o| used.contains(&o.name));
        let under: Vec<String> = moved.flat_map(stands_on).collect();
        let is_free = |name: &String| {
            let known = scene.objects().iter().any(|o| o.name == *name);
            known && !used.contains(name) && !under.contains(name)
        };
        let mut sets: Vec<Vec<String>> = Vec::new();
        for seen in obstacles {
            let both = seen.sight.touching.iter().flat_map(|(a, b)| [a, b]);
            let mut set: Vec<String> = both.filter(|name| is_free(name)).cloned().collect();
            set.sort_unstable();
            set.dedup();
            sets.extend(set.iter().map(|one| vec![one.clone()]));
            sets.push(set);
        }
        let no_way = obstacles.is_empty()
            || obstacles
                .iter()
                .any(|s| matches!(s.obstacle, Obstacle::NoWay));
        if no_way {
            let all = scene.objects().iter().map(|o| &o.name);
            sets.extend(all.filter(|o| is_free(o)).map(|o| vec![o.clone()]));
        }
        sets.sort_by_key(Vec::len);
        let mut done: Vec<Vec<String>> = vec![Vec::new()];
        for set in sets {
            // Neither again nor more than needed.
            let known = |d: &Vec<String>| match d.is_empty() {
                true => set.is_empty(),
                false => d.iter().all(|o| set.contains(o)),
            };
            if done.iter().any(known) {
                continue;
            }
            let change = Change::Remove(set.clone());
            if no_way || self.is_quick(&change) {
                let helps = self.whole(change, &[FIRST_TRY]);
                done.extend(helps.is_some().then_some(set));
                found.extend(helps);
            }
        }
    }
}

fn near_enough(scene: &PlanningScene) -> f64 {
    scene.padding() + REST
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pick_place::box_grasps;
    use crate::sample_robots::arm6_with_fingers;
    use crate::{pick, put, Gripper, Shape, TaskConfig};

    const HOME: [f64; 6] = [-1.0, 0.3, 1.2, 0.0, 1.0, 0.0];
    const PART: [f64; 3] = [0.02, 0.03, 0.05];

    fn add(scene: &mut PlanningScene, name: &str, half: [f64; 3], at: [f64; 3]) {
        let shape = Shape::Box {
            half_extents: half.into(),
        };
        let at = Isometry3::translation(at[0], at[1], at[2]);
        scene.add_object(WorldObject::new(name, shape, at));
    }

    fn opened() -> Step {
        Step::Fingers(vec![("finger".to_string(), 0.045)])
    }

    /// Carries a part across a table and works until it is spoiled.
    fn record(spoil: impl FnOnce(&mut TaskRecord)) -> TaskRecord {
        let model = RobotModel::from_urdf_str(&arm6_with_fingers()).unwrap();
        let mut scene = PlanningScene::new(model.chain("base_link", "tool0").unwrap());
        add(&mut scene, "table", [0.2, 0.6, 0.1], [0.55, 0.0, 0.1]);
        add(&mut scene, "part", PART, [0.5, -0.3, 0.25]);
        scene.generate_collision_matrix(2_000, 0.95, 1);
        let (far, near) = ((0.03, 0.08), (0.02, 0.05));
        let mut steps = vec![opened()];
        steps.extend(pick(
            "part",
            box_grasps(&PART.into(), 0.08, 0.02),
            far,
            near,
        ));
        let place = Isometry3::translation(0.5, 0.3, 0.25);
        steps.extend(put(vec![place], None, near, far));
        let links = ["gripper", "left_finger", "right_finger"];
        let (open, closed) = ([("finger", 0.045)], [("finger", 0.0)]);
        let gripper = Gripper::new(&model, &links, &open, &closed).unwrap();
        let task = Task::new(&scene, gripper, steps, TaskConfig::default()).unwrap();
        let mut record = TaskRecord::new(&task, &HOME);
        spoil(&mut record);
        record
    }

    fn places(record: &mut TaskRecord, change: impl Fn(&mut Isometry3<f64>)) {
        for step in &mut record.steps {
            if let Step::Move {
                to: Target::Place { poses, .. },
                ..
            } = step
            {
                poses.iter_mut().for_each(&change);
            }
        }
    }

    fn grasps(record: &mut TaskRecord, change: impl Fn(&mut Vec<Isometry3<f64>>)) {
        for step in &mut record.steps {
            if let Step::Move {
                to: Target::Grasp { grasps, .. },
                ..
            } = step
            {
                change(grasps);
            }
        }
    }

    /// The reasons, once it was seen that each suggestion helps, also after a
    /// way through a file, and that what is shown can be put together.
    fn explained(record: TaskRecord) -> TaskExplanation {
        assert!(record.plan().is_err());
        let mut file = Vec::new();
        record.explained().unwrap().write(&mut file).unwrap();
        let record = TaskRecord::read(&file[..]).unwrap();
        let why = record.why.clone().unwrap();
        assert!(why.enough, "{why}");
        for (k, problem) in why.problems.iter().enumerate() {
            assert!(!problem.fixes.is_empty() && !problem.causes.is_empty());
            for (n, fix) in problem.fixes.iter().enumerate() {
                // With several problems only the first ones were tried together.
                if n == 0 || why.problems.len() == 1 {
                    let fixed = record.fixed(&why, k, n).unwrap();
                    assert!(fixed.plan().is_ok(), "{fix}");
                }
            }
            assert!(record.fixed(&why, k, problem.fixes.len()).is_err());
            for seen in problem.causes.iter().flat_map(|c| &c.obstacles) {
                let scene = seen.sight.scene(&record).unwrap();
                let held = scene.held_objects(&seen.sight.q).len();
                assert_eq!(held, usize::from(seen.sight.held.is_some()));
                assert_eq!(held + scene.objects().len(), seen.sight.placed.len() + held);
            }
        }
        assert!(record.fixed(&why, why.problems.len(), 0).is_err());
        why
    }

    fn only(why: &TaskExplanation) -> (&Cause, Vec<&Change>) {
        let [problem] = &why.problems[..] else {
            panic!("{why}")
        };
        let changes = problem.fixes.iter().map(|f| &f.change).collect();
        (&problem.causes[0], changes)
    }

    #[test]
    fn nothing_is_wrong_with_a_task_that_works() {
        let mut why = record(|_| {}).explained().unwrap().why.unwrap();
        assert!(why.enough && why.start.is_empty() && why.problems.is_empty());
        why.enough = false;
        assert!(why.to_string().starts_with("Nothing is wrong"));
    }

    #[test]
    fn fingers_that_are_left_closed_are_to_be_opened() {
        let why = explained(record(|r| {
            r.steps.remove(0);
        }));
        let (cause, changes) = only(&why);
        assert_eq!(cause.at, [1]);
        let none = Obstacle::NoGrip {
            touching: 0,
            needed: 2,
        };
        assert_eq!(cause.obstacles[0].obstacle, none);
        assert_eq!(changes[0], &Change::OpenFingers);
        // Before the hand gets there.
        assert_eq!(why.problems[0].fixes[0].at, [0]);
    }

    #[test]
    fn a_place_that_is_taken_is_named() {
        let why = explained(record(|r| {
            add(&mut r.scene, "other", PART, [0.51, 0.32, 0.25]);
        }));
        let (cause, changes) = only(&why);
        assert_eq!(cause.at, [4]);
        let inside = Obstacle::Inside("part".into(), vec!["other".into()]);
        assert_eq!(cause.obstacles[0].obstacle, inside);
        assert!(matches!(changes[0], Change::MoveTargets(by) if by.norm() < 0.05 && by.z == 0.0));
        assert!(changes.contains(&&Change::Remove(vec!["other".into()])));
    }

    #[test]
    fn a_place_inside_the_table_is_lifted_out_of_it() {
        let why = explained(record(|r| places(r, |p| p.translation.z -= 0.013)));
        let (_, changes) = only(&why);
        // Not by taking away what the part stands on.
        assert!(changes.iter().all(|c| !matches!(c, Change::Remove(_))));
        let up =
            |c: &&Change| matches!(c, Change::MoveTargets(by) if (0.013..0.018).contains(&by.z));
        assert!(changes.iter().any(up), "{changes:?}");
    }

    #[test]
    fn what_is_out_of_reach_is_brought_nearer() {
        let why = explained(record(|r| {
            add(&mut r.scene, "table", [0.6, 0.6, 0.1], [0.95, 0.0, 0.1]);
            places(r, |p| p.translation.x = 1.2);
        }));
        let (cause, changes) = only(&why);
        let Obstacle::OutOfReach { short } = cause.obstacles[0].obstacle else {
            panic!("{why}")
        };
        assert!((0.1..0.5).contains(&short));
        assert!(matches!(changes[0], Change::MoveTargets(by) if by.x < -0.9 * short));

        let why = explained(record(|r| {
            add(&mut r.scene, "table", [0.6, 0.6, 0.1], [0.95, 0.0, 0.1]);
            add(&mut r.scene, "part", PART, [1.15, -0.3, 0.25]);
        }));
        let (cause, changes) = only(&why);
        assert_eq!(cause.at, [1]);
        assert!(matches!(changes[0], Change::MoveObject(name, _) if name == "part"));
    }

    #[test]
    fn a_grasp_beside_the_object_is_moved_onto_it() {
        let off = Translation3::new(0.0, 0.0, -0.05);
        let why = explained(record(|r| {
            grasps(r, |g| g.iter_mut().for_each(|g| *g *= off));
        }));
        let (cause, changes) = only(&why);
        assert_eq!(cause.at, [2]);
        assert!(matches!(changes[0], Change::MoveGrasps(by) if by.z > 0.01));
    }

    #[test]
    fn two_things_wrong_with_one_grasp_are_changed_together() {
        let off = Translation3::new(0.0, 0.0, -0.05);
        // Closed fingers beside the object.
        let why = explained(record(|r| {
            r.steps.remove(0);
            grasps(r, |g| g.iter_mut().for_each(|g| *g *= off));
        }));
        println!("{why}");
        let Change::Together(all) = &why.problems[0].fixes[0].change else {
            panic!("{why}")
        };
        let has = |is: fn(&Change) -> bool| all.iter().any(|f| is(&f.change));
        assert!(has(|c| matches!(c, Change::OpenFingers)), "{why}");
        assert!(has(|c| matches!(c, Change::MoveGrasps(by) if by.z > 0.01)));
        assert!(why.to_string().contains(", and "));

        // The right grasp is blocked.
        let why = explained(record(|r| {
            grasps(r, |g| g.iter_mut().for_each(|g| *g *= off));
            for (name, x, y) in [
                ("left", 0.0, 0.06),
                ("right", 0.0, -0.06),
                ("front", -0.05, 0.0),
                ("back", 0.05, 0.0),
            ] {
                let half = match y == 0.0 {
                    true => [0.01, 0.07, 0.09],
                    false => [0.03, 0.01, 0.09],
                };
                add(&mut r.scene, name, half, [0.5 + x, -0.3 + y, 0.29]);
            }
        }));
        println!("{why}");
        let last = why.problems.last().unwrap();
        assert!(matches!(last.fixes[0].change, Change::Together(_)));
    }

    #[test]
    fn another_suggestion_is_taken_if_the_first_leads_nowhere() {
        // Without the shelf the fingers still have to be opened; a grasp that is
        // only held back from the shelf never gets hold of the part.
        let why = explained(record(|r| {
            r.steps.remove(0);
            add(&mut r.scene, "shelf", [0.1, 0.1, 0.01], [0.5, -0.3, 0.325]);
            let above = |g: &Isometry3<f64>| (g.rotation * Vector3::z()).z.abs() > 0.9;
            grasps(r, |g| g.retain(above));
        }));
        println!("{why}");
        assert_eq!(why.problems.len(), 2);
        // The one that led on is the first now.
        let fixes = &why.problems[0].fixes;
        assert!(!matches!(fixes[0].change, Change::MoveGrasps(_)));
        assert!(fixes
            .iter()
            .any(|f| matches!(f.change, Change::MoveGrasps(_))));
        assert_eq!(why.problems[1].fixes[0].change, Change::OpenFingers);
    }

    #[test]
    fn straight_motions_are_made_as_long_as_there_is_room() {
        let why = explained(record(|r| {
            add(&mut r.scene, "shelf", [0.1, 0.1, 0.01], [0.62, -0.3, 0.325]);
            let level = |g: &Isometry3<f64>| (g.rotation * Vector3::z()).z.abs() < 0.1;
            grasps(r, |g| g.retain(level));
        }));
        let (cause, changes) = only(&why);
        let Obstacle::StopsShort { reached, pairs, .. } = &cause.obstacles[0].obstacle else {
            panic!("{why}")
        };
        // 15 mm of air, less what motions need.
        assert!((0.012..0.015).contains(reached), "{reached}");
        assert_eq!(pairs[..], [("part".into(), "shelf".into())]);
        assert!(matches!(changes[0], Change::Length(least, _) if least < reached));
    }

    #[test]
    fn a_forgotten_lift_is_put_in() {
        let why = explained(record(|r| {
            r.steps.remove(3);
        }));
        let (cause, changes) = only(&why);
        let pairs = vec![("part".into(), "table".into())];
        assert_eq!(cause.obstacles[0].obstacle, Obstacle::StillTouches(pairs));
        assert!(matches!(changes[0], Change::BackOff(_)));
    }

    #[test]
    fn a_tilted_place_is_not_reached_upright() {
        let why = explained(record(|r| {
            let lying = Isometry3::rotation(Vector3::x() * std::f64::consts::FRAC_PI_2);
            places(r, |p| {
                *p *= lying;
                p.translation.z = 0.23;
            });
            for step in &mut r.steps {
                if let Step::Move {
                    to: Target::Place { .. },
                    keep_upright,
                    ..
                } = step
                {
                    *keep_upright = Some(0.1);
                }
            }
        }));
        let (cause, changes) = only(&why);
        assert_eq!(cause.obstacles[0].obstacle, Obstacle::NotUpright);
        assert!(changes.contains(&&Change::Tilt(None)));
    }

    #[test]
    fn a_wrong_start_comes_before_the_steps() {
        let why = record(|r| r.start[0] = -r.scene.chain().joints()[0].upper - 0.1)
            .explained()
            .unwrap();
        let start = why.why.as_ref().unwrap();
        assert_eq!(start.start.len(), 1);
        assert!(start.enough && start.problems.is_empty(), "{start}");
        assert!(why.started(start).plan().is_ok());
    }

    #[test]
    fn without_a_target_or_a_way_out_nothing_is_made_up() {
        let why = record(|r| grasps(r, Vec::clear)).explained().unwrap().why;
        let why = why.unwrap();
        assert!(!why.enough && why.problems[0].fixes.is_empty());
        let obstacles = &why.problems[0].causes[0].obstacles;
        assert_eq!(obstacles[0].obstacle, Obstacle::NoTargets);
        assert!(why.to_string().contains("Nothing that was tried helped"));
    }

    #[test]
    fn steps_within_a_choice_are_found_and_changed() {
        let why = explained(record(|r| {
            // Two places, both taken.
            add(&mut r.scene, "a", PART, [0.5, 0.3, 0.25]);
            add(&mut r.scene, "b", PART, [0.5, 0.1, 0.25]);
            let place = r.steps.split_off(4);
            let mut other = place.clone();
            if let Step::Move {
                to: Target::Place { poses, .. },
                ..
            } = &mut other[0]
            {
                poses[0].translation.y = 0.1;
            }
            r.steps.push(Step::AnyOf(vec![place, other]));
        }));
        let causes = &why.problems[0].causes;
        let mut at: Vec<_> = causes.iter().map(|c| c.at.clone()).collect();
        at.sort();
        assert_eq!(at, [[4, 0, 0], [4, 1, 0]], "{why}");
        assert!(why.to_string().contains("Step 5, choice 2, step 1 fails"));
    }
}
