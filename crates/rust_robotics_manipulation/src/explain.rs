//! Why a motion cannot be planned, and what would help.
//!
//! "No path found" can mean a dozen things: a joint a hair beyond its limit, a
//! hand that touches what it stands next to, a goal in millimetres, a wall in
//! the way. [`explain`] looks for all of them at once and says which it is, in
//! numbers and with the names of the links and objects.
//!
//! Its suggestions are not guesses. Each [`Fix`] was tried together with the
//! first ones for the problems before it: those for a start or a goal state make
//! it valid, one for the unit brings the goal within reach, and with all others
//! a path was found.
//!
//! Several things can be wrong at once, such as a goal in contact behind a wall.
//! Then there is a problem for each, and following the first fix of all of them
//! gives a path ([`PlanRecord::fixed`](crate::PlanRecord::fixed)). Where only
//! several changes together help with one problem, it is a [`Fix::Together`].
//!
//! ```
//! # use nalgebra::{Isometry3, UnitQuaternion, Vector3};
//! # use rust_robotics_manipulation::{sample_robots::ARM6_URDF, *};
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let model = RobotModel::from_urdf_str(ARM6_URDF)?;
//! # let mut scene = PlanningScene::new(model.chain("base_link", "tool0")?);
//! let half_extents = Vector3::new(0.2, 0.6, 0.1);
//! let at = Isometry3::translation(0.55, 0.0, 0.1);
//! scene.add_object(WorldObject::new("table", Shape::Box { half_extents }, at));
//! # scene.generate_collision_matrix(2000, 0.95, 1);
//! // Pointing down, but the fingers go 1 cm into the table.
//! let down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
//! let goal = Isometry3::from_parts([0.45, 0.25, 0.17].into(), down);
//! let start = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];
//! let why = explain(&scene, &start, Goal::Tool(&goal), &ExplainConfig::default())?;
//! assert!(matches!(why.problems[0].reason, Reason::GoalTouches { .. }));
//! println!("{why}");
//! // The goal cannot be reached without touching something. ...
//! //   - move the goal by 11.3 mm along +z
//! # Ok(())
//! # }
//! ```
//!
//! With [`ExplainConfig::constraints`] it does so for motions of
//! [`ConstrainedRrtConnect`], such as those that keep a cup upright.

use std::collections::BTreeMap;
use std::fmt;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::collision::{Contact, PlanningScene, MOTION_MARGIN};
use crate::constrained::{ConstrainedRrtConnect, ConstrainedRrtConnectConfig, ToolConstraint};
use crate::ik::{nearest_state, pose_error, IkConfig};
use crate::planner::{ik_goals, max_norm, RrtConnect, RrtConnectConfig};

/// Two things that touch in all but a few of so many states of the arm are taken
/// for ones that are not meant to be checked.
const STATES: usize = 100;
const APART: usize = 5;

/// How much longer to look for a way that was not found.
const MORE: usize = 5;

/// A goal that has to be moved this much more likely has something else in the
/// way \[m\].
const FAR: f64 = 0.05;

/// Room that suggested states and goals have around them, if there is any \[m\].
const ROOM: f64 = 1e-3;

/// Where a motion should lead.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Goal<'a> {
    Joints(&'a [f64]),
    Tool(&'a Isometry3<f64>),
}

/// Parameters of [`explain`]. Best those of the plan that failed; but it plans
/// many times, so if that had very many iterations, fewer save much time.
#[derive(Debug, Clone, PartialEq)]
pub struct ExplainConfig {
    pub ik: IkConfig,
    pub rrt: RrtConnectConfig,
    /// Arm postures looked for at a tool pose.
    pub postures: usize,
    /// How far from the goal to look for one that works \[m\].
    pub furthest: f64,
    /// What the tool has to keep to on the way. If there is something, it is about
    /// a plan of [`ConstrainedRrtConnect`] with the parameters below, not `rrt`.
    pub constraints: Vec<ToolConstraint>,
    pub constrained: ConstrainedRrtConnectConfig,
}

impl Default for ExplainConfig {
    fn default() -> Self {
        Self {
            ik: IkConfig::default(),
            rrt: RrtConnectConfig {
                max_iterations: 5_000,
                ..RrtConnectConfig::default()
            },
            postures: 8,
            furthest: 0.2,
            constraints: Vec::new(),
            constrained: ConstrainedRrtConnectConfig {
                max_iterations: 1_000,
                ..ConstrainedRrtConnectConfig::default()
            },
        }
    }
}

/// A joint beyond its limits.
#[derive(Debug, Clone, PartialEq)]
pub struct BeyondLimit {
    pub joint: String,
    pub position: f64,
    pub lower: f64,
    pub upper: f64,
}

/// A constraint that the tool does not keep.
#[derive(Debug, Clone, PartialEq)]
pub struct BrokenConstraint {
    /// Which one of [`ExplainConfig::constraints`].
    pub index: usize,
    pub constraint: ToolConstraint,
    /// The whole angle that the tool is off \[rad\], or how far it is outside of
    /// the box \[m\].
    pub off: f64,
}

/// What is wrong.
#[derive(Debug, Clone, PartialEq)]
pub enum Reason {
    /// These pairs touch in nearly every state of the arm, such as links whose
    /// shapes overlap by design: the collision matrix lacks them.
    AlwaysTouch(Vec<(String, String)>),
    StartBeyondLimits(Vec<BeyondLimit>),
    StartTouches(Vec<Contact>),
    GoalBeyondLimits(Vec<BeyondLimit>),
    /// The state of a [`Goal::Joints`] is in contact.
    GoalStateTouches(Vec<Contact>),
    /// The tool gets no closer than `short` \[m\] to a point as far as `away`
    /// from the base, whatever its orientation.
    OutOfReach {
        short: f64,
        away: f64,
    },
    /// It gets to that point, but no closer to the orientation than this, as
    /// far as was found \[rad\].
    CannotTurnThatWay {
        angle: f64,
    },
    /// Every posture that was found for the goal touches something: which
    /// pairs, and in how many of the postures.
    GoalTouches {
        postures: usize,
        pairs: Vec<(String, String, usize)>,
    },
    /// Both ends are fine, but no way between them was found. What is in it
    /// is told by [`Fix::Remove`].
    NoWay {
        iterations: usize,
    },
    /// The tool does not keep the constraints at the start.
    StartBreaks(Vec<BrokenConstraint>),
    GoalBreaks(Vec<BrokenConstraint>),
    /// There is a way between start and goal, but none was found that keeps
    /// the constraints.
    NoWayKeeping {
        iterations: usize,
    },
}

/// Something that helps, as was tried.
#[derive(Debug, Clone, PartialEq)]
pub enum Fix {
    /// These joint values work if they are meant in degrees.
    Degrees,
    /// The goal is within reach if it is meant in millimetres.
    Millimetres,
    /// Start from this state, the nearest that was found.
    Start(Vec<f64>),
    /// Use this goal state, likewise.
    GoalState(Vec<f64>),
    /// Use this pose: the goal moved by this much in the base frame \[m\] and
    /// turned by this much \[rad\].
    GoalPose {
        pose: Isometry3<f64>,
        moved: Vector3<f64>,
        turned: f64,
    },
    /// Generate the collision matrix, or allow just these pairs to touch.
    AllowPairs(Vec<(String, String)>),
    /// Allow these two to touch, but only if they are meant to, as a hand and
    /// what it grasps.
    AllowContact(String, String),
    /// Take these objects away: they are in the way, together if there are
    /// several.
    Remove(Vec<String>),
    /// Search longer: a way was found after this many iterations.
    MoreIterations(usize),
    /// Look for this many postures at the goal: one of them can be reached.
    MorePostures(usize),
    /// Use `now` in place of `was`: with more tolerance, with any (infinite), or
    /// with an axis that points the other way.
    Constraint {
        index: usize,
        was: ToolConstraint,
        now: ToolConstraint,
    },
    /// All of these at once. With any of them left out it does not work.
    Together(Vec<Fix>),
}

/// One thing that is wrong, and what helps, the least change first. Nothing is
/// listed if nothing that was tried helped.
#[derive(Debug, Clone, PartialEq)]
pub struct Problem {
    pub reason: Reason,
    pub fixes: Vec<Fix>,
}

/// Result of [`explain`].
#[derive(Debug, Clone, PartialEq)]
pub struct Explanation {
    /// All that is wrong, from the start to the goal and the way between them.
    /// Empty if a path was found.
    pub problems: Vec<Problem>,
}

impl fmt::Display for BeyondLimit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            joint,
            position,
            lower,
            upper,
        } = self;
        let (over, limit, which) = if position > upper {
            (position - upper, upper, "above its upper")
        } else {
            (lower - position, lower, "below its lower")
        };
        write!(
            f,
            "joint '{joint}' at {position:.4} is {over:.4} {which} limit {limit:.4}"
        )
    }
}

impl fmt::Display for BrokenConstraint {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let off = self.off.to_degrees();
        match &self.constraint {
            ToolConstraint::Axis { tolerance, .. } => write!(
                f,
                "the tool is tilted by {off:.1} deg, {:.1} deg are allowed",
                tolerance.to_degrees()
            ),
            ToolConstraint::Orientation { tolerance, .. } => write!(
                f,
                "the tool is turned {off:.1} deg away from its orientation, {:.1} deg are allowed",
                tolerance.to_degrees()
            ),
            ToolConstraint::Position { .. } => write!(
                f,
                "the tool is {:.1} mm outside of the box that it has to stay in",
                1e3 * self.off
            ),
        }
    }
}

/// What the tool does not keep to at `pose`.
pub(crate) fn broken(
    constraints: &[ToolConstraint],
    pose: &Isometry3<f64>,
) -> Vec<BrokenConstraint> {
    let each = constraints.iter().enumerate();
    each.filter(|(_, c)| c.usage(pose) > 1.0)
        .map(|(index, constraint)| BrokenConstraint {
            index,
            constraint: constraint.clone(),
            off: constraint.off(pose),
        })
        .collect()
}

pub(crate) fn listed<T: fmt::Display>(items: impl IntoIterator<Item = T>) -> String {
    let items: Vec<String> = items.into_iter().map(|i| i.to_string()).collect();
    items.join(", ")
}

fn touching(contacts: &[Contact]) -> String {
    let each = contacts.iter().map(|c| match c.distance > 0.0 {
        true => format!(
            "'{}' is {:.2} mm from '{}', which is too close",
            c.first,
            1e3 * c.distance,
            c.second
        ),
        false => format!("'{}' touches '{}'", c.first, c.second),
    });
    // A link can have several shapes.
    let mut texts: Vec<String> = Vec::new();
    for text in each {
        if !texts.contains(&text) {
            texts.push(text);
        }
    }
    listed(texts)
}

impl fmt::Display for Reason {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::AlwaysTouch(pairs) => write!(
                f,
                "The collision matrix is not complete: {} in nearly every state.",
                listed(pairs.iter().map(|(a, b)| format!("'{a}' touches '{b}'")))
            ),
            Self::StartBeyondLimits(joints) => write!(f, "The start is invalid: {}.", listed(joints)),
            Self::StartTouches(contacts) => {
                write!(f, "The start is invalid: {}.", touching(contacts))
            }
            Self::GoalBeyondLimits(joints) => write!(f, "The goal is invalid: {}.", listed(joints)),
            Self::GoalStateTouches(contacts) => {
                write!(f, "The goal is invalid: {}.", touching(contacts))
            }
            Self::OutOfReach { short, away } => write!(
                f,
                "The goal is out of reach: the tool gets no closer than {:.1} mm to it. It is {away:.3} m from the base.",
                1e3 * short
            ),
            Self::CannotTurnThatWay { angle } => write!(
                f,
                "The tool gets to the goal but cannot be turned that way there: {:.1} deg are missing.",
                angle.to_degrees()
            ),
            Self::GoalTouches { postures, pairs } => {
                let pairs = pairs
                    .iter()
                    .map(|(a, b, n)| format!("'{a}' and '{b}' ({n})"));
                write!(
                    f,
                    "The goal cannot be reached without touching something. In all {postures} postures found there is contact, between {}.",
                    listed(pairs)
                )
            }
            Self::NoWay { iterations } => write!(
                f,
                "Start and goal are fine, but no way between them was found in {iterations} iterations."
            ),
            Self::StartBreaks(broken) => {
                write!(f, "The start breaks a constraint: {}.", listed(broken))
            }
            Self::GoalBreaks(broken) => {
                write!(f, "The goal breaks a constraint: {}.", listed(broken))
            }
            Self::NoWayKeeping { iterations } => write!(
                f,
                "There is a way between start and goal, but none that keeps the constraints was found in {iterations} iterations."
            ),
        }
    }
}

impl fmt::Display for Fix {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let state = |q: &[f64]| listed(q.iter().map(|v| format!("{v:.4}")));
        match self {
            Self::Degrees => write!(
                f,
                "give the joint values in radians, these look like degrees"
            ),
            Self::Millimetres => write!(f, "give the goal in metres, this looks like millimetres"),
            Self::Start(q) => write!(f, "start from [{}]", state(q)),
            Self::GoalState(q) => write!(f, "use the goal [{}]", state(q)),
            Self::GoalPose {
                pose,
                moved,
                turned,
            } => {
                let far = moved.norm();
                if far > 1e-6 {
                    let k = moved.iamax();
                    write!(f, "move the goal by {:.1} mm ", 1e3 * far)?;
                    if moved[k].abs() > 0.999 * far {
                        let sign = if moved[k] > 0.0 { '+' } else { '-' };
                        write!(f, "along {sign}{}", ["x", "y", "z"][k])?;
                    } else {
                        let p = pose.translation.vector;
                        write!(f, "to ({:.4}, {:.4}, {:.4})", p.x, p.y, p.z)?;
                    }
                }
                if *turned > 1e-6 {
                    let (roll, pitch, yaw) = pose.rotation.euler_angles();
                    let and = if far > 1e-6 { " and " } else { "" };
                    write!(
                        f,
                        "{and}turn the goal by {:.1} deg to roll {roll:.3}, pitch {pitch:.3}, yaw {yaw:.3}",
                        turned.to_degrees()
                    )?;
                }
                Ok(())
            }
            Self::AllowPairs(_) => write!(
                f,
                "generate the collision matrix, or allow these pairs to touch"
            ),
            Self::AllowContact(first, second) => write!(
                f,
                "allow '{first}' and '{second}' to touch, if they are meant to"
            ),
            Self::Remove(objects) => write!(
                f,
                "take away {}, without which there is a path",
                listed(objects.iter().map(|o| format!("'{o}'")))
            ),
            Self::Together(all) => {
                for (k, fix) in all.iter().enumerate() {
                    if k > 0 {
                        write!(f, ", and ")?;
                    }
                    match fix {
                        // Not without the others.
                        Self::Remove(objects) => {
                            let names = objects.iter().map(|o| format!("'{o}'"));
                            write!(f, "take away {}", listed(names))?;
                        }
                        _ => write!(f, "{fix}")?,
                    }
                }
                Ok(())
            }
            Self::MoreIterations(n) => write!(f, "allow {n} iterations"),
            Self::MorePostures(n) => write!(f, "look for {n} postures at the goal"),
            Self::Constraint { was, now, .. } => match (was, now) {
                _ if now.is_free() => {
                    let what = match now {
                        ToolConstraint::Axis { .. } => "tilt",
                        ToolConstraint::Orientation { .. } => "orientation",
                        ToolConstraint::Position { .. } => "place",
                    };
                    write!(f, "do without the constraint on the {what} of the tool")
                }
                (
                    ToolConstraint::Axis {
                        direction: before,
                        tolerance,
                        ..
                    },
                    ToolConstraint::Axis {
                        direction,
                        tolerance: wider,
                        ..
                    },
                ) => match before == direction {
                    true => write!(
                        f,
                        "let the tool tilt by {:.1} deg, not {:.1}",
                        wider.to_degrees(),
                        tolerance.to_degrees()
                    ),
                    false => write!(
                        f,
                        "turn the direction of the constraint around, to ({:.2}, {:.2}, {:.2})",
                        direction.x, direction.y, direction.z
                    ),
                },
                (
                    ToolConstraint::Orientation { tolerance, .. },
                    ToolConstraint::Orientation {
                        tolerance: wider, ..
                    },
                ) => write!(
                    f,
                    "let the tool turn by {:.1} deg, not {:.1}",
                    wider.to_degrees(),
                    tolerance.to_degrees()
                ),
                (
                    ToolConstraint::Position { half_extents, .. },
                    ToolConstraint::Position {
                        half_extents: wider,
                        ..
                    },
                ) => {
                    let each = half_extents.iter().zip(wider).zip(["x", "y", "z"]);
                    let more = each.filter(|((a, b), _)| b > a);
                    let more = more
                        .map(|((a, b), axis)| format!("{:.0} mm along its {axis}", 1e3 * (b - a)));
                    write!(
                        f,
                        "make the box of the constraint wider, on either side by {}",
                        listed(more)
                    )
                }
                _ => write!(f, "use the constraint {now:?}"),
            },
        }
    }
}

impl fmt::Display for Explanation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.problems.is_empty() {
            return write!(f, "Nothing is wrong: a path was found.");
        }
        for (k, problem) in self.problems.iter().enumerate() {
            if k > 0 {
                writeln!(f)?;
            }
            write!(f, "{}", problem.reason)?;
            let enough = self.problems.iter().all(|p| !p.fixes.is_empty());
            let says = match (problem.fixes.is_empty(), self.problems.len(), enough) {
                (true, ..) => "Nothing that was tried helped.",
                (_, 1, _) => "Any of these helps, as was tried:",
                (_, _, true) => {
                    "Any of these helps, together with the first one for all the rest, as was tried:"
                }
                (_, _, false) => "Any of these helps with this, but is not enough:",
            };
            write!(f, "\n  {says}")?;
            for fix in &problem.fixes {
                write!(f, "\n  - {fix}")?;
            }
        }
        Ok(())
    }
}

/// What makes a state invalid, in a few words. Empty if nothing does.
pub(crate) fn state_problems(scene: &PlanningScene, q: &[f64]) -> String {
    let limits = beyond_limits(scene, q);
    match limits.is_empty() {
        true => touching(&scene.contacts(q)),
        false => listed(limits),
    }
}

pub(crate) fn beyond_limits(scene: &PlanningScene, q: &[f64]) -> Vec<BeyondLimit> {
    let each = q.iter().zip(scene.chain().joints());
    each.filter(|(&v, j)| !(v >= j.lower - 1e-9 && v <= j.upper + 1e-9))
        .map(|(&position, j)| BeyondLimit {
            joint: j.name.clone(),
            position,
            lower: j.lower,
            upper: j.upper,
        })
        .collect()
}

/// Looks for all that keeps a path from `start` to `goal` from being found, and
/// for changes that help. This plans many times over, so it is for when a plan
/// has failed, not for every cycle.
pub fn explain(
    scene: &PlanningScene,
    start: &[f64],
    goal: Goal<'_>,
    config: &ExplainConfig,
) -> RoboticsResult<Explanation> {
    let dof = scene.chain().dof();
    let finite = |q: &[f64]| q.iter().all(|v| v.is_finite());
    let numbers = match goal {
        Goal::Joints(q) => q.len() == dof && finite(q),
        Goal::Tool(pose) => {
            let turned = pose.rotation.coords.iter();
            pose.translation
                .vector
                .iter()
                .chain(turned)
                .all(|v| v.is_finite())
        }
    };
    if start.len() != dof || !finite(start) || !numbers {
        return Err(RoboticsError::InvalidParameter(format!(
            "start and goal need finite numbers, {dof} for a state"
        )));
    }
    // Checks the planner's settings too.
    RrtConnect::new(scene, config.rrt.clone())?;
    let (constraints, constrained) = (&config.constraints, &config.constrained);
    ConstrainedRrtConnect::new(scene, constraints.clone(), constrained.clone())?;
    let mut search = Search {
        scene: scene.clone(),
        config: config.clone(),
        constraints: constraints.clone(),
        target: None,
        start: start.to_vec(),
        problems: Vec::new(),
    };
    search.always();
    if !search.start() {
        return Ok(Explanation {
            problems: search.problems,
        });
    }
    let goals = match goal {
        Goal::Joints(q) => search.goal_state(q),
        Goal::Tool(pose) => search.goal_pose(pose),
    };
    if let Some(goals) = goals {
        search.way(goals);
    }
    Ok(Explanation {
        problems: search.problems,
    })
}

/// Allow two links or objects to touch.
pub(crate) fn allow(scene: &mut PlanningScene, first: &str, second: &str) {
    let names = scene.chain().link_names();
    let is_link = |name: &str| names.iter().any(|n| n == name);
    let allowed = match (is_link(first), is_link(second)) {
        (true, true) => scene.allow_link_collision(first, second),
        (true, false) => scene.allow_object_collision(first, second),
        (false, true) => scene.allow_object_collision(second, first),
        (false, false) => {
            scene.allow_objects_touching(first, second);
            Ok(())
        }
    };
    debug_assert!(allowed.is_ok(), "the names come from the scene");
}

#[derive(Clone)]
struct Search {
    /// With the first fix of each problem so far.
    scene: PlanningScene,
    config: ExplainConfig,
    /// Likewise.
    constraints: Vec<ToolConstraint>,
    start: Vec<f64>,
    /// Where the tool should go, if that is the goal.
    target: Option<Isometry3<f64>>,
    problems: Vec<Problem>,
}

type States = Vec<Vec<f64>>;

impl Search {
    /// The same with one thing changed.
    fn with(&self, fix: &Fix) -> Self {
        let mut other = self.clone();
        other.problems.clear();
        other.follow(fix);
        other
    }

    /// Follows a suggestion other than for the start or a goal state.
    fn follow(&mut self, fix: &Fix) {
        match fix {
            Fix::GoalPose { pose, .. } => self.target = Some(*pose),
            Fix::AllowContact(first, second) => allow(&mut self.scene, first, second),
            Fix::Remove(objects) => {
                for name in objects {
                    self.scene.remove_object(name);
                }
            }
            Fix::MoreIterations(n) => {
                self.config.rrt.max_iterations = *n;
                self.config.constrained.max_iterations = *n;
            }
            Fix::MorePostures(n) => self.config.postures = *n,
            Fix::Constraint { .. } => change(&mut self.constraints, fix),
            Fix::Together(all) => all.iter().for_each(|fix| self.follow(fix)),
            _ => {}
        }
    }

    /// Postures at the pose that is the goal now.
    fn at_target(&self) -> States {
        let there = |pose| self.postures(&self.scene, &pose, self.config.postures);
        self.target.map(there).unwrap_or_default()
    }

    /// The least of `changes` with which it is `fine`, if it is with all of them.
    /// Those that come first are done without if possible.
    fn together(&self, mut changes: Vec<Fix>, fine: impl Fn(&Self) -> bool) -> Option<Fix> {
        let with = |all: &[Fix]| {
            let mut other = self.with(&Fix::Together(all.to_vec()));
            // Each says what it was before, not after the others.
            other.problems.clear();
            other
        };
        if !fine(&with(&changes)) {
            return None;
        }
        let mut k = 0;
        while k < changes.len() {
            let change = changes.remove(k);
            if !fine(&with(&changes)) {
                changes.insert(k, change);
                k += 1;
            }
        }
        // More tolerance may do instead of none at all.
        for k in 0..changes.len() {
            let Fix::Constraint { index, was, .. } = changes[k].clone() else {
                continue;
            };
            let wider = [2.0, 4.0, 8.0].map(|share| was.tightened(share));
            for now in wider.into_iter().filter(|c| c.says_something()) {
                let was = was.clone();
                let mut less = changes.clone();
                less[k] = Fix::Constraint { index, was, now };
                if fine(&with(&less)) {
                    changes = less;
                    break;
                }
            }
        }
        match changes.len() {
            0 | 1 => changes.pop(),
            _ => Some(Fix::Together(changes)),
        }
    }

    /// Doing without each of the constraints.
    fn freed(&self) -> impl Iterator<Item = Fix> + '_ {
        let bound = self.constraints.iter().enumerate();
        let bound = bound.filter(|(_, c)| !c.is_free());
        bound.map(|(index, was)| Fix::Constraint {
            index,
            was: was.clone(),
            now: was.tightened(f64::INFINITY),
        })
    }

    /// Whether the tool is where the constraints want it.
    fn keeps(&self, q: &[f64]) -> bool {
        let pose = || self.scene.chain().forward_kinematics(q);
        self.constraints.is_empty() || broken(&self.constraints, &pose()).is_empty()
    }

    fn keeps_at(&self, pose: &Isometry3<f64>) -> bool {
        self.broken_by(pose).is_empty()
    }

    /// Postures without contact at a tool pose.
    fn postures(&self, scene: &PlanningScene, pose: &Isometry3<f64>, most: usize) -> States {
        let valid = |q: &[f64]| self.keeps(q) && scene.is_motion_valid(q, q);
        self.states_at(scene, pose, &self.config.ik, 0..most, valid)
    }

    fn states_at(
        &self,
        scene: &PlanningScene,
        pose: &Isometry3<f64>,
        ik: &IkConfig,
        candidates: std::ops::Range<usize>,
        valid: impl Fn(&[f64]) -> bool,
    ) -> States {
        if self.constraints.is_empty() {
            return ik_goals(scene.chain(), &self.start, pose, ik, candidates, valid);
        }
        let config = self.config.constrained.clone();
        let planner = ConstrainedRrtConnect::new(scene, self.constraints.clone(), config);
        let goals = planner.map(|p| p.goals(&self.start, pose, ik, candidates, valid));
        goals.unwrap_or_default()
    }

    /// The constraints that do not hold at a pose asked for, as far as it says
    /// something: how the tool is turned there may be left open.
    fn broken_by(&self, goal: &Isometry3<f64>) -> Vec<BrokenConstraint> {
        let mut broken = broken(&self.constraints, goal);
        if self.config.ik.position_only {
            broken.retain(|b| matches!(b.constraint, ToolConstraint::Position { .. }));
        }
        broken
    }

    /// Whether there is a way to one of these states, and after how many
    /// iterations it was found.
    fn way_to(
        &self,
        scene: &PlanningScene,
        goals: &States,
        more: usize,
        reseed: u64,
    ) -> Option<usize> {
        if !self.constraints.is_empty() {
            let config = ConstrainedRrtConnectConfig {
                max_iterations: self.config.constrained.max_iterations * more,
                shortcut_iterations: 0,
                seed: self.config.constrained.seed.wrapping_add(reseed),
                ..self.config.constrained.clone()
            };
            let planner = ConstrainedRrtConnect::new(scene, self.constraints.clone(), config);
            let way = planner.ok()?.plan_to_any(&self.start, goals).ok()?;
            return Some(way.1.iterations);
        }
        let rrt = RrtConnectConfig {
            max_iterations: self.config.rrt.max_iterations * more,
            shortcut_iterations: 0,
            ..self.config.rrt.clone()
        };
        let planner = RrtConnect::new(scene, rrt).ok()?;
        let ways = planner.plan_to_states(&self.start, goals.clone());
        Some(ways.ok()?.1.iterations)
    }

    fn works(&self, scene: &PlanningScene, goals: &States) -> bool {
        !goals.is_empty() && self.way_to(scene, goals, 1, 0).is_some()
    }

    /// Whether it also does with other random numbers. Ways that keep constraints
    /// can be so narrow that it is a matter of luck.
    fn surely(&self, scene: &PlanningScene, goals: &States) -> bool {
        self.works(scene, goals)
            && (self.constraints.is_empty() || self.way_to(scene, goals, 1, 1).is_some())
    }

    /// Allows what touches in nearly every state.
    fn always(&mut self) {
        let mut rng = StdRng::seed_from_u64(1);
        let mut pairs: BTreeMap<(String, String), usize> = BTreeMap::new();
        for seen in 1..=STATES {
            let q = self.scene.chain().random_state(&mut rng);
            for c in self.scene.contacts(&q) {
                *pairs.entry((c.first, c.second)).or_default() += 1;
            }
            // Those that were apart too often already are out.
            pairs.retain(|_, n| seen - *n <= APART);
            if pairs.is_empty() && seen > APART {
                return;
            }
        }
        let pairs: Vec<_> = pairs.into_keys().collect();
        let mut scene = self.scene.clone();
        for (first, second) in &pairs {
            allow(&mut scene, first, second);
        }
        self.scene = scene;
        self.problems.push(Problem {
            reason: Reason::AlwaysTouch(pairs.clone()),
            fixes: vec![Fix::AllowPairs(pairs)],
        });
    }

    /// The nearest valid state to `q` that was found, by trying further and
    /// further away. If `keep`, it keeps the constraints.
    fn nearest_valid(&self, scene: &PlanningScene, q: &[f64], keep: bool) -> Option<Vec<f64>> {
        let (constraints, config) = (&self.constraints, &self.config.constrained);
        let planner = ConstrainedRrtConnect::new(scene, constraints.clone(), config.clone());
        let planner = planner.ok().filter(|_| keep && !constraints.is_empty());
        let fine = |q: &[f64]| {
            (planner.is_none() || self.keeps(q))
                && scene.is_state_valid(q)
                && scene.has_clearance(q, ROOM)
        };
        let mut centre = q.to_vec();
        scene.chain().clamp_to_limits(&mut centre);
        if let Some(planner) = planner.as_ref().filter(|_| !self.keeps(&centre)) {
            centre = planner.project(&centre)?;
        }
        if fine(&centre) {
            return Some(centre);
        }
        let mut rng = StdRng::seed_from_u64(self.config.rrt.seed);
        let mut away = 0.005;
        while away < 1.0 {
            // Joints one by one, then several.
            let one = (0..2 * q.len()).map(|k| {
                let mut there = centre.clone();
                there[k / 2] += if k % 2 == 0 { away } else { -away };
                there
            });
            let mut tries: States = one.collect();
            tries.extend((0..100).map(|_| {
                let each = centre.iter();
                each.map(|v| v + rng.random_range(-away..=away)).collect()
            }));
            tries
                .iter_mut()
                .for_each(|q| scene.chain().clamp_to_limits(q));
            if let Some(planner) = &planner {
                tries = tries.iter().filter_map(|q| planner.project(q)).collect();
            }
            tries.retain(|q| fine(q));
            tries.sort_by(|a, b| max_norm(a, &centre).total_cmp(&max_norm(b, &centre)));
            if let Some(there) = tries.into_iter().next() {
                // As near as it gets on the way there.
                let mix = |t: f64| -> Vec<f64> {
                    let each = centre.iter().zip(&there);
                    each.map(|(a, b)| a + t * (b - a)).collect()
                };
                let (mut low, mut high) = (0.0, 1.0);
                for _ in 0..8 {
                    let middle = (low + high) / 2.0;
                    match fine(&mix(middle)) {
                        true => high = middle,
                        false => low = middle,
                    }
                }
                return Some(mix(high));
            }
            away *= 1.5;
        }
        None
    }

    /// What is too close at a state for motions through it.
    fn contacts(&self, q: &[f64]) -> Vec<Contact> {
        let mut wider = self.scene.clone();
        wider.set_padding(wider.padding() + 1.5 * MOTION_MARGIN);
        wider.contacts(q)
    }

    /// What is wrong with a state, and what helps.
    fn state(
        &self,
        q: &[f64],
        fix: fn(Vec<f64>) -> Fix,
    ) -> Option<(Vec<BeyondLimit>, Vec<Contact>, Vec<Fix>)> {
        // Motions need a little more room than states.
        if self.scene.is_motion_valid(q, q) {
            return None;
        }
        let limits = beyond_limits(&self.scene, q);
        let mut fixes = Vec::new();
        // What it did not do before is another problem.
        let keep = self.keeps(q);
        if !limits.is_empty() {
            let radians: Vec<f64> = q.iter().map(|v| v.to_radians()).collect();
            let far = limits.iter().any(|l| l.position.abs() > 7.0);
            if far && self.scene.is_state_valid(&radians) {
                fixes.push(Fix::Degrees);
            }
            fixes.extend(self.nearest_valid(&self.scene, q, keep).map(fix));
            return Some((limits, Vec::new(), fixes));
        }
        let contacts = self.contacts(q);
        fixes.extend(self.nearest_valid(&self.scene, q, keep).map(fix));
        Some((limits, contacts, fixes))
    }

    /// The state that a fix leads to.
    fn fixed(q: &[f64], fixes: &[Fix]) -> Vec<f64> {
        match fixes.first() {
            Some(Fix::Degrees) => q.iter().map(|v| v.to_radians()).collect(),
            Some(Fix::Start(q) | Fix::GoalState(q)) => q.clone(),
            _ => q.to_vec(),
        }
    }

    /// Which constraints do not hold at a state that is fine otherwise, and what
    /// helps.
    fn unkept(
        &self,
        q: &[f64],
        fix: fn(Vec<f64>) -> Fix,
    ) -> Option<(Vec<BrokenConstraint>, Vec<Fix>)> {
        let pose = self.scene.chain().forward_kinematics(q);
        let broken = broken(&self.constraints, &pose);
        if broken.is_empty() {
            return None;
        }
        let around = match &broken[..] {
            [one] if q == self.start => one.turned_around(&pose),
            _ => None,
        };
        let mut fixes: Vec<Fix> = around.into_iter().collect();
        if fixes.is_empty() {
            fixes.extend(self.nearest_valid(&self.scene, q, true).map(fix));
        }
        if let [one] = &broken[..] {
            if !matches!(fixes.first(), Some(Fix::Constraint { .. })) {
                fixes.extend(one.widened(&pose));
            }
            fixes.push(one.dropped());
        }
        Some((broken, fixes))
    }

    /// Whether there is a start to go on from.
    fn start(&mut self) -> bool {
        self.start_state() && self.start_keeps()
    }

    fn start_keeps(&mut self) -> bool {
        let Some((broken, fixes)) = self.unkept(&self.start, Fix::Start) else {
            return true;
        };
        self.start = Self::fixed(&self.start, &fixes);
        if let Some(fix) = fixes.first() {
            change(&mut self.constraints, fix);
        }
        self.problems.push(Problem {
            reason: Reason::StartBreaks(broken),
            fixes,
        });
        self.keeps(&self.start)
    }

    fn start_state(&mut self) -> bool {
        let Some((limits, contacts, fixes)) = self.state(&self.start, Fix::Start) else {
            return true;
        };
        self.start = Self::fixed(&self.start, &fixes);
        self.problems.push(Problem {
            reason: match limits.is_empty() {
                true => Reason::StartTouches(contacts),
                false => Reason::StartBeyondLimits(limits),
            },
            fixes,
        });
        self.scene.is_motion_valid(&self.start, &self.start)
    }

    fn goal_state(&mut self, goal: &[f64]) -> Option<States> {
        let goal = &self.free_goal(goal)?[..];
        let Some((broken, mut fixes)) = self.unkept(goal, Fix::GoalState) else {
            return Some(vec![goal.to_vec()]);
        };
        // Those after which something else would be wrong are no use if others are
        // enough.
        let is_enough = |fix: &Fix| {
            let there = Self::fixed(goal, std::slice::from_ref(fix));
            self.with(fix).surely(&self.scene, &vec![there])
        };
        let enough: Vec<Fix> = fixes.iter().filter(|f| is_enough(f)).cloned().collect();
        if !enough.is_empty() {
            fixes = enough;
        }
        let there = Self::fixed(goal, &fixes);
        if let Some(fix) = fixes.first() {
            change(&mut self.constraints, fix);
        }
        self.problems.push(Problem {
            reason: Reason::GoalBreaks(broken),
            fixes,
        });
        self.keeps(&there).then(|| vec![there])
    }

    /// The goal, or one near by within the limits that touches nothing.
    fn free_goal(&mut self, goal: &[f64]) -> Option<Vec<f64>> {
        let Some((limits, contacts, fixes)) = self.state(goal, Fix::GoalState) else {
            return Some(goal.to_vec());
        };
        let there = Self::fixed(goal, &fixes);
        self.problems.push(Problem {
            reason: match limits.is_empty() {
                true => Reason::GoalStateTouches(contacts),
                false => Reason::GoalBeyondLimits(limits),
            },
            fixes,
        });
        self.scene.is_motion_valid(&there, &there).then_some(there)
    }

    /// The nearest pose that keeps the constraints, if they can all be kept.
    fn pulled(&self, goal: &Isometry3<f64>) -> Option<Isometry3<f64>> {
        let mut pose = *goal;
        for _ in 0..20 {
            if self.keeps_at(&pose) {
                return Some(pose);
            }
            for constraint in &self.constraints {
                pose = constraint.pull(&pose);
            }
        }
        None
    }

    /// Looks for the way to a pose that breaks constraints from one near by that
    /// does not.
    fn goal_breaks(
        &mut self,
        goal: &Isometry3<f64>,
        broken: Vec<BrokenConstraint>,
    ) -> Option<States> {
        let mut fixes = Vec::new();
        let mut pulled = self.pulled(goal);
        let mut is_enough = pulled.is_some();
        // Another thing that is wrong, if the goal is in contact as it is.
        let free = self.with(&Fix::Together(self.freed().collect()));
        let touches = || {
            let all = free.states_at(&free.scene, goal, &self.config.ik, 0..4, |_| true);
            !all.is_empty()
                && free
                    .postures(&free.scene, goal, self.config.postures)
                    .is_empty()
        };
        if let Some(pose) = pulled.filter(|_| !touches()) {
            let there = self.postures(&self.scene, &pose, self.config.postures);
            if !self.surely(&self.scene, &there) {
                // What is wrong with that one is of no interest if another will do.
                let near = self.goals_near(&pose, None, true).into_iter();
                let mut near = near.filter_map(|fix| match fix {
                    Fix::GoalPose { pose, .. } => Some(pose),
                    _ => None,
                });
                let near = near.next();
                is_enough = near.is_some();
                pulled = near.or(pulled);
            }
        }
        fixes.extend(pulled.map(|pose| Fix::GoalPose {
            pose,
            moved: pose.translation.vector - goal.translation.vector,
            turned: pose.rotation.angle_to(&goal.rotation),
        }));
        if let [one] = &broken[..] {
            for fix in one.widened(goal).into_iter().chain([one.dropped()]) {
                let other = self.with(&fix);
                if other.surely(
                    &self.scene,
                    &other.postures(&self.scene, goal, self.config.postures),
                ) {
                    fixes.push(fix);
                }
            }
        }
        if !is_enough && pulled.is_some() && fixes.len() > 1 {
            fixes.remove(0);
        }
        if fixes.is_empty() {
            // They cannot all be kept there, nor near by.
            let each = broken
                .iter()
                .map(|one| one.widened(goal).unwrap_or(one.dropped()));
            let mut each: Vec<Fix> = each.collect();
            fixes.extend(match each.len() {
                1 => each.pop(),
                _ => Some(Fix::Together(each)),
            });
        }
        let first = fixes.first().cloned();
        self.problems.push(Problem {
            reason: Reason::GoalBreaks(broken),
            fixes,
        });
        match first? {
            Fix::GoalPose { pose, .. } => self.goal_pose(&pose),
            fix => {
                self.follow(&fix);
                self.goal_pose(goal)
            }
        }
    }

    fn goal_pose(&mut self, goal: &Isometry3<f64>) -> Option<States> {
        // Those in another unit are told apart below.
        if goal.translation.vector.norm() < 10.0 {
            let broken = self.broken_by(goal);
            if !broken.is_empty() {
                return self.goal_breaks(goal, broken);
            }
        }
        self.target = Some(*goal);
        let scene = &self.scene;
        let chain = scene.chain();
        let ik = &self.config.ik;
        let any = |target: &Isometry3<f64>, config: &IkConfig| {
            ik_goals(
                chain,
                &self.start,
                target,
                config,
                0..self.config.postures,
                |_| true,
            )
        };
        let all = any(goal, ik);
        if !all.is_empty() {
            let clear: States = all
                .iter()
                .filter(|q| self.keeps(q) && scene.is_motion_valid(q, q))
                .cloned()
                .collect();
            if !clear.is_empty() {
                return Some(clear);
            }
            // Other postures may be clear.
            let more = self.postures(scene, goal, 4 * self.config.postures);
            if !more.is_empty() {
                return Some(more);
            }
            let kept = |q: &[f64]| self.keeps(q);
            let kept = self.states_at(scene, goal, ik, 0..4 * self.config.postures, kept);
            if kept.is_empty() {
                self.goal_leans(goal, &all);
                return None;
            }
            let all = match self.constraints.is_empty() {
                true => all,
                false => kept,
            };
            self.goal_touches(goal, &all);
            return None;
        }

        // Can the tool get there at all?
        let position_only = IkConfig {
            position_only: true,
            ..ik.clone()
        };
        let away = goal.translation.vector.norm();
        let mut metres = *goal;
        metres.translation.vector *= 1e-3;
        if away > 10.0 && !any(&metres, &position_only).is_empty() {
            let nearest = nearest_state(chain, goal, &self.start, &position_only);
            let tool = chain.forward_kinematics(&nearest);
            let short = (tool.translation.vector - goal.translation.vector).norm();
            self.problems.push(Problem {
                reason: Reason::OutOfReach { short, away },
                fixes: vec![Fix::Millimetres],
            });
            return self.goal_pose(&metres);
        }
        let nearest = nearest_state(chain, goal, &self.start, &position_only);
        let short = pose_error(&chain.forward_kinematics(&nearest), goal)
            .fixed_rows::<3>(0)
            .norm();
        let mut reason = if short > 10.0 * ik.position_tolerance {
            Reason::OutOfReach { short, away }
        } else {
            let angle = self.turned(goal, any(goal, &position_only));
            Reason::CannotTurnThatWay { angle }
        };
        let fixes = self.goals_near(goal, Some(&nearest), true);
        if let Reason::CannotTurnThatWay { angle } = &mut reason {
            for fix in &fixes {
                match fix {
                    Fix::GoalPose { moved, turned, .. } if moved.norm() < 1e-9 => {
                        *angle = angle.min(*turned);
                    }
                    _ => {}
                }
            }
        }
        self.settle(reason, fixes, |search| {
            search.goals_near(goal, Some(&nearest), false)
        });
        None
    }

    /// Adds a problem of the goal. If nothing helps, or only a goal far away,
    /// there may be something else in the way: then it is one of the `others`,
    /// which are good for the goal itself, and what helps after that.
    fn settle(&mut self, reason: Reason, mut fixes: Vec<Fix>, others: impl Fn(&Self) -> Vec<Fix>) {
        let far = |fix: &Fix| match fix {
            Fix::GoalPose { moved, .. } => moved.norm(),
            _ => 0.0,
        };
        let one_is_near = fixes.iter().any(|fix| far(fix) < FAR);
        let others = match one_is_near {
            true => Vec::new(),
            false => others(self),
        };
        let after = |fix: &Fix| {
            let mut then = self.with(fix);
            let goals = then.at_target();
            if goals.is_empty() {
                return None;
            }
            then.way(goals);
            Some(then.problems)
        };
        let mut nearer = others.iter().filter(|_| !one_is_near);
        // The least is good enough for the goal, but not all can be tried.
        let tried: Vec<_> = nearer
            .by_ref()
            .take(3)
            .filter_map(|fix| Some((fix.clone(), after(fix)?)))
            .collect();
        let solved = |problems: &[Problem]| problems.iter().all(|p| !p.fixes.is_empty());
        let found = tried.iter().find(|(_, then)| solved(then));
        let found = match fixes.is_empty() {
            true => found.or(tried.first()),
            // What is less than the way there with one change only.
            false => found.filter(|(fix, _)| fixes.iter().all(|f| 2.0 * far(fix) < far(f))),
        };
        let Some((first, then)) = found.cloned() else {
            self.problems.push(Problem { reason, fixes });
            return;
        };
        // The rest has to work with what is said after this.
        let also = |fix: &&Fix| {
            let mut all = self.with(fix);
            then.iter()
                .filter_map(|p| p.fixes.first())
                .for_each(|f| all.follow(f));
            **fix != first && (!solved(&then) || all.surely(&all.scene, &all.at_target()))
        };
        let rest = others.iter().chain(&fixes).filter(also).cloned();
        fixes = [first.clone()].into_iter().chain(rest).collect();
        self.problems.push(Problem { reason, fixes });
        self.problems.extend(then);
    }

    /// The smallest angle to the goal among the orientations that the tool can
    /// have there, when turned towards it from each of these states.
    fn turned(&self, goal: &Isometry3<f64>, from: States) -> f64 {
        let chain = self.scene.chain();
        let mut best = std::f64::consts::PI;
        for q in from {
            let first = chain.forward_kinematics(&q).rotation;
            let (mut q, mut low, mut high) = (q, 0.0, 1.0);
            let angle = first.angle_to(&goal.rotation);
            best = best.min(angle);
            for _ in 0..12 {
                let middle = (low + high) / 2.0;
                let Some(turn) = first.try_slerp(&goal.rotation, middle, 1e-9) else {
                    break;
                };
                let pose = Isometry3::from_parts(goal.translation, turn);
                let config = IkConfig {
                    max_restarts: 0,
                    ..self.config.ik.clone()
                };
                match crate::ik::solve_ik(chain, &pose, &q, &config) {
                    Ok(solution) => (q, low) = (solution.q, middle),
                    Err(_) => high = middle,
                }
            }
            best = best.min(angle * (1.0 - low));
        }
        best
    }

    /// The tool gets there, but in no way that keeps the constraints. Only if it
    /// may be turned as it likes: otherwise the pose itself breaks them.
    fn goal_leans(&mut self, goal: &Isometry3<f64>, all: &States) {
        let chain = self.scene.chain();
        let each = all.iter().map(|q| {
            let pose = chain.forward_kinematics(q);
            broken(&self.constraints, &pose)
        });
        let worst = |b: &[BrokenConstraint]| b.iter().map(|b| b.off).fold(0.0, f64::max);
        let least = each.min_by(|a, b| worst(a).total_cmp(&worst(b)));
        let broken = least.unwrap_or_default();
        let mut fixes = self.goals_near(goal, None, true);
        let mut others = Vec::new();
        if let [one] = &broken[..] {
            let near = all.iter().map(|q| chain.forward_kinematics(q));
            let near = near.min_by(|a, b| one.constraint.off(a).total_cmp(&one.constraint.off(b)));
            let wide = near.and_then(|pose| one.widened(&pose));
            for fix in wide.into_iter().chain([one.dropped()]) {
                let other = self.with(&fix);
                let there = other.postures(&self.scene, goal, self.config.postures);
                if other.surely(&self.scene, &there) {
                    fixes.push(fix);
                } else if !there.is_empty() {
                    others.push(fix);
                }
            }
        }
        self.settle(Reason::GoalBreaks(broken), fixes, |search| {
            let mut near = search.goals_near(goal, None, false);
            near.extend(others.iter().cloned());
            if near.is_empty() {
                let changes = search.freed().collect();
                near.extend(search.together(changes, |other| !other.at_target().is_empty()));
            }
            near
        });
    }

    fn goal_touches(&mut self, goal: &Isometry3<f64>, all: &States) {
        let mut pairs: BTreeMap<(String, String), usize> = BTreeMap::new();
        for q in all {
            for c in self.contacts(q) {
                *pairs.entry((c.first, c.second)).or_default() += 1;
            }
        }
        let mut pairs: Vec<_> = pairs.into_iter().map(|((a, b), n)| (a, b, n)).collect();
        pairs.sort_by_key(|p| std::cmp::Reverse(p.2));
        let mut fixes = self.goals_near(goal, None, true);
        let pair = |p: &(String, String, usize)| Fix::AllowContact(p.0.clone(), p.1.clone());
        let mut changes: Vec<Fix> = pairs.iter().map(pair).collect();
        for object in self.scene.objects() {
            if pairs.iter().any(|p| p.1 == object.name) {
                changes.push(Fix::Remove(vec![object.name.clone()]));
            }
        }
        let mut others = Vec::new();
        for fix in &changes {
            let other = self.with(fix);
            let there = other.at_target();
            if other.surely(&other.scene, &there) {
                fixes.push(fix.clone());
            } else if !there.is_empty() {
                others.push(fix.clone());
            }
        }
        let postures = all.len();
        self.settle(Reason::GoalTouches { postures, pairs }, fixes, |search| {
            let mut near = search.goals_near(goal, None, false);
            near.extend(others.iter().cloned());
            if near.is_empty() {
                // Contacts between links come last: they are rarely meant to be.
                let object = |fix: &Fix| matches!(fix, Fix::Remove(_));
                let links = |fix: &Fix| match fix {
                    Fix::AllowContact(_, second) => {
                        !search.scene.objects().iter().any(|o| o.name == *second)
                    }
                    _ => false,
                };
                let all = changes.iter().filter(|f| links(f));
                let all = all.chain(changes.iter().filter(|f| object(f)));
                let all = search.freed().chain(all.cloned()).collect();
                near.extend(search.together(all, |other| !other.at_target().is_empty()));
            }
            near
        });
    }

    /// The nearest goals that work: moved along an axis, or towards where the
    /// tool is in the state `reached`, and turned. If not `with_way`, it is enough
    /// that the arm can stand there.
    fn goals_near(
        &self,
        goal: &Isometry3<f64>,
        reached: Option<&Vec<f64>>,
        with_way: bool,
    ) -> Vec<Fix> {
        // Moved in the base frame, or turned about an axis of the tool.
        enum Way {
            Move(Vector3<f64>, f64),
            Turn(Vector3<f64>),
            /// Both at once, to where the tool is at the start.
            Back(Isometry3<f64>),
        }
        let furthest = self.config.furthest;
        let mut ways = Vec::new();
        if let Some(q) = reached {
            // Towards that and where the tool is now, orientation kept.
            let tool = |q| self.scene.chain().forward_kinematics(q).translation.vector;
            let mut places = vec![(tool(q), furthest), (tool(&self.start), 0.0)];
            if (tool(q) - goal.translation.vector).norm() > 1e-3 {
                // Few orientations can be had at the edge, more further in.
                for (inwards, up) in [0.75, 0.5]
                    .into_iter()
                    .flat_map(|k| [0.0, -0.2, 0.2].map(|up| (k, up)))
                {
                    let (edge, height) = (tool(q), tool(q).norm());
                    let place = Vector3::new(inwards * edge.x, inwards * edge.y, edge.z);
                    places.push((place + Vector3::z() * (up * height), 0.0));
                }
            }
            for (there, beyond) in places {
                let way = there - goal.translation.vector;
                if way.norm() > 1e-4 {
                    ways.push(Way::Move(way.normalize(), way.norm() + beyond));
                }
            }
        }
        for k in 0..3 {
            for sign in [1.0, -1.0] {
                let axis = Vector3::ith(k, sign);
                ways.push(Way::Move(axis, furthest));
                let along = goal.rotation * axis;
                if along.amax() < 0.999 {
                    ways.push(Way::Move(along, furthest));
                }
                ways.push(Way::Turn(axis));
            }
        }
        if let Some(q) = reached {
            for q in [q, &self.start] {
                ways.push(Way::Back(self.scene.chain().forward_kinematics(q)));
            }
        }
        let at = |way: &Way, share: f64| match way {
            Way::Back(pose) => goal.try_lerp_slerp(pose, share, 1e-9).unwrap_or(*pose),
            Way::Move(axis, far) => Translation3::from(axis * (share * far)) * goal,
            Way::Turn(axis) => goal * UnitQuaternion::new(axis * (share * std::f64::consts::PI)),
        };
        // First whether the arm can stand there, which is quick.
        let config = IkConfig {
            max_restarts: 3,
            ..self.config.ik.clone()
        };
        let stands = |pose: &Isometry3<f64>| {
            if !self.keeps_at(pose) {
                return States::new();
            }
            let valid = |q: &[f64]| {
                self.keeps(q) && self.scene.is_state_valid(q) && self.scene.has_clearance(q, ROOM)
            };
            self.states_at(&self.scene, pose, &config, 0..4, valid)
        };
        type Found = Vec<(f64, Fix)>;
        let (mut moved, mut turned) = (Found::new(), Found::new());
        for way in &ways {
            let kept = match way {
                // Only if nothing less will do.
                Way::Back(_) if !moved.is_empty() || !turned.is_empty() => continue,
                Way::Move(..) | Way::Back(_) => &mut moved,
                Way::Turn(_) => &mut turned,
            };
            let length = match way {
                Way::Move(_, far) => *far,
                Way::Turn(_) => 1.0,
                Way::Back(pose) => (pose.translation.vector - goal.translation.vector).norm(),
            };
            let nearest = kept.iter().map(|k| k.0).fold(f64::INFINITY, f64::min);
            let shares = [
                0.005, 0.01, 0.02, 0.05, 0.1, 0.15, 0.25, 0.35, 0.5, 0.7, 1.0,
            ];
            let mut before = 0.0;
            for share in shares {
                if before * length >= nearest {
                    break;
                }
                if stands(&at(way, share)).is_empty() {
                    before = share;
                    continue;
                }
                let (mut low, mut high) = (before, share);
                for _ in 0..5 {
                    let middle = (low + high) / 2.0;
                    match stands(&at(way, middle)).is_empty() {
                        true => low = middle,
                        false => high = middle,
                    }
                }
                let pose = at(way, high);
                let works = || !with_way || self.surely(&self.scene, &stands(&pose));
                if high * length < nearest && works() {
                    let fix = Fix::GoalPose {
                        pose,
                        moved: pose.translation.vector - goal.translation.vector,
                        turned: pose.rotation.angle_to(&goal.rotation),
                    };
                    kept.push((high * length, fix));
                }
                break;
            }
        }
        let best = |mut found: Found| {
            found.sort_by(|a, b| a.0.total_cmp(&b.0));
            found.into_iter().next().map(|(_, fix)| fix)
        };
        best(moved).into_iter().chain(best(turned)).collect()
    }

    /// Whether there is a way to one of the goals, and what is in it if not.
    fn way(&mut self, goals: States) {
        if self.works(&self.scene, &goals) {
            return;
        }
        let mut fixes = Vec::new();
        let names: Vec<String> = self
            .scene
            .objects()
            .iter()
            .map(|o| o.name.clone())
            .collect();
        let without = |gone: &[String]| {
            let mut scene = self.scene.clone();
            for name in gone {
                scene.remove_object(name);
            }
            self.surely(&scene, &goals)
        };
        for name in &names {
            let gone = [name.clone()];
            if without(&gone) {
                fixes.push(Fix::Remove(gone.to_vec()));
            }
        }
        if fixes.is_empty() && names.len() > 1 && without(&names) {
            // Put back what is not in the way.
            let mut gone = names;
            let mut k = 0;
            while k < gone.len() {
                let name = gone.remove(k);
                if !without(&gone) {
                    gone.insert(k, name);
                    k += 1;
                }
            }
            fixes.push(Fix::Remove(gone));
        }
        let mut reason = Reason::NoWay {
            iterations: match self.constraints.is_empty() {
                true => self.config.rrt.max_iterations,
                false => self.config.constrained.max_iterations,
            },
        };
        if !self.constraints.is_empty() {
            let mut found = self.loosened(&goals);
            if let (Reason::NoWay { iterations }, true) = (&reason, self.is_free_way(&goals)) {
                reason = Reason::NoWayKeeping {
                    iterations: *iterations,
                };
            }
            // Other postures may be on this side of what the constraints cut off.
            let most = 4 * self.config.postures;
            let others = self
                .target
                .map(|goal| self.postures(&self.scene, &goal, most));
            if others.is_some_and(|others| self.surely(&self.scene, &others)) {
                found.insert(0, Fix::MorePostures(most));
            }
            fixes.splice(0..0, found);
        }
        // It may just take longer.
        if let Some(iterations) = self.way_to(&self.scene, &goals, MORE, 0) {
            // With other random numbers it may take some more.
            let most = MORE * self.config.constrained.max_iterations;
            let iterations = match self.constraints.is_empty() {
                true => iterations,
                false => (2 * iterations).min(most),
            };
            fixes.insert(0, Fix::MoreIterations(iterations));
        }
        if fixes.is_empty() {
            fixes = self.ways_together(&goals);
        }
        self.problems.push(Problem { reason, fixes });
    }

    /// Objects and constraints that only together keep it from getting there:
    /// as few constraints as possible, then as few objects.
    fn ways_together(&self, goals: &States) -> Vec<Fix> {
        let objects = self.scene.objects().iter();
        let objects: Vec<Fix> = objects.map(|o| Fix::Remove(vec![o.name.clone()])).collect();
        let bound: Vec<Fix> = self.freed().collect();
        if objects.is_empty() && bound.is_empty() {
            return Vec::new();
        }
        let fine = |other: &Self| match other.target {
            Some(_) => other.surely(&other.scene, &other.at_target()),
            None => other.surely(&other.scene, goals),
        };
        let mut fixes: Vec<Fix> = Vec::new();
        for (first, then) in [(&bound, &objects), (&objects, &bound)] {
            let changes = first.iter().chain(then).cloned().collect();
            let found = self.together(changes, fine);
            fixes.extend(found.filter(|fix| !fixes.contains(fix)));
        }
        fixes
    }

    /// Whether there is a way if the tool may do as it likes.
    fn is_free_way(&self, goals: &States) -> bool {
        let mut free = self.with(&Fix::MorePostures(0));
        free.constraints.clear();
        free.works(&self.scene, goals)
    }

    /// Constraints without which there is a way, each with the least more
    /// tolerance found that will do.
    fn loosened(&self, goals: &States) -> Vec<Fix> {
        let mut fixes = Vec::new();
        for (index, was) in self.constraints.iter().enumerate() {
            let to = |now: ToolConstraint| Fix::Constraint {
                index,
                was: was.clone(),
                now,
            };
            // Once more, as what comes first here is only just enough.
            let helps = |fix: &Fix| {
                let other = self.with(fix);
                other.surely(&self.scene, goals) && other.way_to(&self.scene, goals, 1, 2).is_some()
            };
            let without = to(was.tightened(f64::INFINITY));
            if was.is_free() || !helps(&without) {
                continue;
            }
            let wider = [1.5, 2.0, 3.0, 5.0, 8.0].map(|share| was.tightened(share));
            let mut wider = wider.into_iter().filter(|c| c.says_something());
            if let Some(wide) = wider.find(|c| helps(&to(c.clone()))) {
                let mut along_one = wide.one_by_one(was).into_iter().map(to);
                fixes.push(along_one.find(helps).unwrap_or_else(|| to(wide)));
            }
            fixes.push(without);
        }
        fixes
    }
}

/// Follows a suggestion for a constraint, if it is one.
pub(crate) fn change(constraints: &mut [ToolConstraint], fix: &Fix) {
    if let Fix::Constraint { index, now, .. } = fix {
        if let Some(constraint) = constraints.get_mut(*index) {
            // What another one needed stays.
            *constraint = now.or_looser(constraint);
        }
    }
}

impl BrokenConstraint {
    fn to(&self, now: ToolConstraint) -> Fix {
        Fix::Constraint {
            index: self.index,
            was: self.constraint.clone(),
            now,
        }
    }

    fn dropped(&self) -> Fix {
        self.to(self.constraint.tightened(f64::INFINITY))
    }

    /// With the tolerance that this pose needs, unless nothing is left of the
    /// constraint then.
    fn widened(&self, pose: &Isometry3<f64>) -> Option<Fix> {
        let wide = self.constraint.wide_enough(pose);
        wide.says_something().then(|| self.to(wide))
    }

    /// With the axis the other way, if that is what is wrong.
    fn turned_around(&self, pose: &Isometry3<f64>) -> Option<Fix> {
        let mut around = self.constraint.clone();
        if let ToolConstraint::Axis { direction, .. } = &mut around {
            *direction = -*direction;
        }
        (around.usage(pose) <= 1.0).then(|| self.to(around))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::{Shape, WorldObject};
    use crate::robot_model::RobotModel;
    use crate::sample_robots::ARM6_URDF;

    const HOME: [f64; 6] = [0.0, 0.3, 1.2, 0.0, 1.0, 0.0];

    fn bare() -> PlanningScene {
        let model = RobotModel::from_urdf_str(ARM6_URDF).unwrap();
        PlanningScene::new(model.chain("base_link", "tool0").unwrap())
    }

    fn add(scene: &mut PlanningScene, name: &str, half: [f64; 3], at: [f64; 3]) {
        let half_extents = half.into();
        let at = Isometry3::translation(at[0], at[1], at[2]);
        scene.add_object(WorldObject::new(name, Shape::Box { half_extents }, at));
    }

    fn scene() -> PlanningScene {
        let mut scene = bare();
        scene.generate_collision_matrix(2_000, 0.95, 1);
        add(&mut scene, "table", [0.2, 0.6, 0.1], [0.55, 0.0, 0.1]);
        scene
    }

    fn down(x: f64, y: f64, z: f64) -> Isometry3<f64> {
        let turn = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
        Isometry3::from_parts([x, y, z].into(), turn)
    }

    fn why(scene: &PlanningScene, start: &[f64], goal: Goal<'_>) -> Vec<Problem> {
        let why = explain(scene, start, goal, &ExplainConfig::default()).unwrap();
        println!("{why}\n");
        why.problems
    }

    /// Whether a fix for a tool pose works when it is tried from outside.
    fn helps(scene: &PlanningScene, goal: &Isometry3<f64>, fix: &Fix) -> bool {
        let mut scene = scene.clone();
        let mut goal = *goal;
        match fix {
            Fix::GoalPose { pose, .. } => goal = *pose,
            Fix::AllowContact(link, object) => {
                scene.allow_object_collision(link, object).unwrap();
            }
            Fix::Remove(objects) => {
                for name in objects {
                    scene.remove_object(name).unwrap();
                }
            }
            Fix::Millimetres => goal.translation.vector *= 1e-3,
            other => panic!("{other:?}"),
        }
        let planner = RrtConnect::new(&scene, RrtConnectConfig::default()).unwrap();
        let planned = planner.plan_to_pose(&HOME, &goal, &IkConfig::default(), 8);
        planned.is_ok_and(|(path, _)| scene.is_path_valid(&path))
    }

    #[test]
    fn nothing_is_wrong() {
        let scene = scene();
        assert_eq!(why(&scene, &HOME, Goal::Tool(&down(0.45, 0.25, 0.3))), []);
        let goal = [0.5, 0.3, 1.2, 0.0, 1.0, 0.0];
        assert_eq!(why(&scene, &HOME, Goal::Joints(&goal)), []);
        assert!(explain(&scene, &HOME[..5], Goal::Joints(&goal), &Default::default()).is_err());
    }

    #[test]
    fn a_goal_in_the_table() {
        let scene = scene();
        let goal = down(0.45, 0.25, 0.17);
        let problems = why(&scene, &HOME, Goal::Tool(&goal));
        assert_eq!(problems.len(), 1);
        let Reason::GoalTouches { pairs, .. } = &problems[0].reason else {
            panic!("{problems:?}");
        };
        assert!(pairs.iter().any(|p| p.1 == "table"));
        let Fix::GoalPose { moved, turned, .. } = &problems[0].fixes[0] else {
            panic!("{problems:?}");
        };
        // Up by the depth, and hardly more.
        assert!(
            moved.z > 0.01 && moved.z < 0.015 && *turned < 1e-9,
            "{moved}"
        );
        assert!(problems[0]
            .fixes
            .contains(&Fix::Remove(vec!["table".into()])));
        for fix in &problems[0].fixes {
            assert!(helps(&scene, &goal, fix), "{fix}");
        }
    }

    #[test]
    fn a_goal_too_far_away() {
        let scene = scene();
        let goal = down(1.4, 0.2, 0.5);
        let problems = why(&scene, &HOME, Goal::Tool(&goal));
        let Reason::OutOfReach { short, .. } = problems[0].reason else {
            panic!("{problems:?}");
        };
        let Fix::GoalPose { moved, .. } = &problems[0].fixes[0] else {
            panic!("{problems:?}");
        };
        // It cannot be less than what is missing for any orientation.
        assert!(
            short > 0.1 && moved.norm() >= short - 1e-3,
            "{short} {moved}"
        );
        assert!(helps(&scene, &goal, &problems[0].fixes[0]));
        let goal = down(450.0, 250.0, 300.0);
        let problems = why(&scene, &HOME, Goal::Tool(&goal));
        assert_eq!(
            (problems.len(), &problems[0].fixes[..]),
            (1, &[Fix::Millimetres][..])
        );
        assert!(helps(&scene, &goal, &Fix::Millimetres));
    }

    #[test]
    fn states_that_are_not_allowed() {
        let scene = scene();
        let mut start = HOME;
        start[2] = scene.chain().joints()[2].upper + 0.01;
        let problems = why(&scene, &start, Goal::Joints(&HOME));
        let Reason::StartBeyondLimits(joints) = &problems[0].reason else {
            panic!("{problems:?}");
        };
        assert_eq!(joints[0].joint, scene.chain().joints()[2].name);
        let Fix::Start(q) = &problems[0].fixes[0] else {
            panic!("{problems:?}");
        };
        assert!(scene.is_state_valid(q) && max_norm(q, &start) < 0.1);

        let degrees = HOME.map(f64::to_degrees);
        let problems = why(&scene, &HOME, Goal::Joints(&degrees));
        assert_eq!(problems[0].fixes[0], Fix::Degrees);

        // Reaching down into the table.
        let low = [0.0, 1.2, 1.2, 0.0, 0.5, 0.0];
        let problems = why(&scene, &HOME, Goal::Joints(&low));
        assert!(matches!(&problems[0].reason, Reason::GoalStateTouches(c)
            if c.iter().any(|c| c.second == "table")));
        let Fix::GoalState(q) = &problems[0].fixes[0] else {
            panic!("{problems:?}");
        };
        assert!(scene.is_state_valid(q));
        // The planner itself says so too.
        let planner = RrtConnect::new(&scene, RrtConnectConfig::default()).unwrap();
        let error = planner.plan(&HOME, &low).unwrap_err().to_string();
        assert!(
            error.contains("goal state is invalid") && error.contains("'table'"),
            "{error}"
        );
    }

    #[test]
    fn a_wall_in_the_way() {
        let mut scene = scene();
        // Beside the arm and above it; the goal is on the other side.
        let half_extents = [0.4, 0.005, 1.0].into();
        let turn = Isometry3::rotation(Vector3::z() * 0.6);
        let wall = turn * Isometry3::translation(0.52, 0.0, 1.0);
        scene.add_object(WorldObject::new("wall", Shape::Box { half_extents }, wall));
        add(&mut scene, "lid", [1.0, 1.0, 0.01], [0.0, 0.0, 0.95]);
        add(&mut scene, "far", [0.1, 0.1, 0.1], [3.0, 0.0, 0.0]);
        let mut goal = HOME;
        goal[0] = 1.2;
        assert!(scene.is_state_valid(&HOME) && scene.is_state_valid(&goal));
        let config = ExplainConfig {
            rrt: RrtConnectConfig {
                max_iterations: 300,
                ..Default::default()
            },
            ..Default::default()
        };
        let why = explain(&scene, &HOME, Goal::Joints(&goal), &config).unwrap();
        println!("{why}");
        assert_eq!(why.problems[0].reason, Reason::NoWay { iterations: 300 });
        let fixes = &why.problems[0].fixes;
        assert!(fixes.contains(&Fix::Remove(vec!["wall".into()])));
        assert!(!fixes.contains(&Fix::Remove(vec!["far".into()])));
    }

    #[test]
    fn a_missing_collision_matrix_and_more() {
        let mut scene = bare();
        // The base stands in it.
        add(&mut scene, "floor", [1.0, 1.0, 0.01], [0.0, 0.0, 0.0]);
        add(&mut scene, "table", [0.2, 0.6, 0.1], [0.55, 0.0, 0.1]);
        let mut start = HOME;
        start[4] = 9.0;
        let problems = why(&scene, &start, Goal::Tool(&down(0.45, 0.25, 0.17)));
        let kinds = problems.iter().map(|p| &p.reason).collect::<Vec<_>>();
        assert!(matches!(
            kinds[..],
            [
                Reason::AlwaysTouch(_),
                Reason::StartBeyondLimits(_),
                Reason::GoalTouches { .. }
            ]
        ));
        assert!(problems.iter().all(|p| !p.fixes.is_empty()));
    }

    /// A wall beside the arm and a lid above it.
    fn shut(scene: &mut PlanningScene) {
        let half_extents = [0.4, 0.005, 1.0].into();
        let turn = Isometry3::rotation(Vector3::z() * 0.6);
        let wall = turn * Isometry3::translation(0.52, 0.0, 1.0);
        scene.add_object(WorldObject::new("wall", Shape::Box { half_extents }, wall));
        add(scene, "lid", [1.0, 1.0, 0.01], [0.0, 0.0, 0.85]);
    }

    #[test]
    fn a_goal_in_contact_behind_a_wall() {
        let mut scene = scene();
        shut(&mut scene);
        // Nor round the other side.
        let half_extents = [0.4, 0.005, 1.0].into();
        let back =
            Isometry3::rotation(Vector3::z() * 0.6) * Isometry3::translation(-0.52, 0.0, 1.0);
        scene.add_object(WorldObject::new("back", Shape::Box { half_extents }, back));
        add(&mut scene, "part", [0.04; 3], [0.2, 0.45, 0.42]);
        let config = ExplainConfig {
            rrt: RrtConnectConfig {
                max_iterations: 300,
                ..Default::default()
            },
            ..Default::default()
        };
        let goal = down(0.2, 0.45, 0.44);
        let record = crate::PlanRecord::new(&scene, &HOME, Goal::Tool(&goal), config);
        let record = record.explained().unwrap();
        let why = record.why.as_ref().unwrap();
        println!("{why}");
        assert!(matches!(
            why.problems[..],
            [
                Problem {
                    reason: Reason::GoalTouches { .. },
                    ..
                },
                Problem {
                    reason: Reason::NoWay { .. },
                    ..
                }
            ]
        ));
        for (k, problem) in why.problems.iter().enumerate() {
            assert!(!problem.fixes.is_empty());
            for n in 0..problem.fixes.len() {
                let fixed = record.fixed(why, k, n).unwrap();
                assert!(fixed.plan().is_ok(), "{k} {n}");
            }
        }
        assert!(why.to_string().contains("together with the first one"));
    }

    #[test]
    fn only_what_is_needed_together() {
        let mut scene = scene();
        shut(&mut scene);
        let pose = scene.chain().forward_kinematics(&HOME);
        let search = Search {
            scene,
            config: ExplainConfig::default(),
            constraints: vec![ToolConstraint::keep_upright(&pose, 0.1)],
            start: HOME.to_vec(),
            target: None,
            problems: Vec::new(),
        };
        let remove = |name: &str| Fix::Remove(vec![name.into()]);
        let mut all: Vec<Fix> = search.freed().collect();
        all.extend(["table", "wall", "lid"].map(remove));
        let tilt = |s: &Search| match s.constraints[0] {
            ToolConstraint::Axis { tolerance, .. } => tolerance,
            _ => 0.0,
        };
        let without_wall = |s: &Search| s.scene.objects().iter().all(|o| o.name != "wall");
        let found = search.together(all.clone(), |s| without_wall(s) && tilt(s) > 0.3);
        let Some(Fix::Together(both)) = &found else {
            panic!("{found:?}")
        };
        assert!(both.len() == 2 && both[1] == remove("wall"));
        let text = found.as_ref().unwrap().to_string();
        assert_eq!(
            text,
            "let the tool tilt by 22.9 deg, not 5.7, and take away 'wall'"
        );
        // One is no longer several, and nothing helps with what is not among them.
        let one = search.together(all.clone(), without_wall);
        assert_eq!(one, Some(remove("wall")));
        assert_eq!(search.together(all, |_| false), None);
    }
}
