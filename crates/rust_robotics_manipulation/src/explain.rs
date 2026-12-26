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

use std::collections::BTreeMap;
use std::fmt;

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::collision::{Contact, PlanningScene, MOTION_MARGIN};
use crate::ik::{nearest_state, pose_error, IkConfig};
use crate::planner::{ik_goals, max_norm, RrtConnect, RrtConnectConfig};

/// Two things that touch in all but a few of so many states of the arm are taken
/// for ones that are not meant to be checked.
const STATES: usize = 100;
const APART: usize = 5;

/// How much longer to look for a way that was not found.
const MORE: usize = 5;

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
            Self::MoreIterations(n) => write!(f, "allow {n} iterations"),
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
            if problem.fixes.is_empty() {
                write!(f, "\n  Nothing that was tried helped.")?;
            } else {
                write!(f, "\n  Any of these helps, as was tried:")?;
            }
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
    let mut search = Search {
        scene: scene.clone(),
        config,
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

struct Search<'a> {
    /// With the first fix of each problem so far.
    scene: PlanningScene,
    config: &'a ExplainConfig,
    start: Vec<f64>,
    problems: Vec<Problem>,
}

type States = Vec<Vec<f64>>;

impl Search<'_> {
    /// Postures without contact at a tool pose.
    fn postures(&self, scene: &PlanningScene, pose: &Isometry3<f64>, most: usize) -> States {
        let valid = |q: &[f64]| scene.is_motion_valid(q, q);
        ik_goals(
            scene.chain(),
            &self.start,
            pose,
            &self.config.ik,
            0..most,
            valid,
        )
    }

    /// Whether there is a way to one of these states, and after how many
    /// iterations it was found.
    fn way_to(&self, scene: &PlanningScene, goals: &States, more: usize) -> Option<usize> {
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
        !goals.is_empty() && self.way_to(scene, goals, 1).is_some()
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
    /// further away.
    fn nearest_valid(&self, scene: &PlanningScene, q: &[f64]) -> Option<Vec<f64>> {
        let fine = |q: &[f64]| scene.is_state_valid(q) && scene.has_clearance(q, ROOM);
        let mut centre = q.to_vec();
        scene.chain().clamp_to_limits(&mut centre);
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
        if !limits.is_empty() {
            let radians: Vec<f64> = q.iter().map(|v| v.to_radians()).collect();
            let far = limits.iter().any(|l| l.position.abs() > 7.0);
            if far && self.scene.is_state_valid(&radians) {
                fixes.push(Fix::Degrees);
            }
            fixes.extend(self.nearest_valid(&self.scene, q).map(fix));
            return Some((limits, Vec::new(), fixes));
        }
        let contacts = self.contacts(q);
        fixes.extend(self.nearest_valid(&self.scene, q).map(fix));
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

    /// Whether there is a start to go on from.
    fn start(&mut self) -> bool {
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
        let Some((limits, contacts, fixes)) = self.state(goal, Fix::GoalState) else {
            return Some(vec![goal.to_vec()]);
        };
        let there = Self::fixed(goal, &fixes);
        self.problems.push(Problem {
            reason: match limits.is_empty() {
                true => Reason::GoalStateTouches(contacts),
                false => Reason::GoalBeyondLimits(limits),
            },
            fixes,
        });
        self.scene
            .is_motion_valid(&there, &there)
            .then(|| vec![there])
    }

    fn goal_pose(&mut self, goal: &Isometry3<f64>) -> Option<States> {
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
                .filter(|q| scene.is_motion_valid(q, q))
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
        let fixes = self.goals_near(goal, Some(&nearest));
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
        self.problems.push(Problem { reason, fixes });
        None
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

    fn goal_touches(&mut self, goal: &Isometry3<f64>, all: &States) {
        let mut pairs: BTreeMap<(String, String), usize> = BTreeMap::new();
        for q in all {
            for c in self.contacts(q) {
                *pairs.entry((c.first, c.second)).or_default() += 1;
            }
        }
        let mut pairs: Vec<_> = pairs.into_iter().map(|((a, b), n)| (a, b, n)).collect();
        pairs.sort_by_key(|p| std::cmp::Reverse(p.2));
        let mut fixes = self.goals_near(goal, None);
        for (first, second, _) in &pairs {
            let mut scene = self.scene.clone();
            allow(&mut scene, first, second);
            if self.works(&scene, &self.postures(&scene, goal, self.config.postures)) {
                fixes.push(Fix::AllowContact(first.clone(), second.clone()));
            }
        }
        for object in self.scene.objects() {
            if pairs.iter().any(|p| p.1 == object.name) {
                let mut scene = self.scene.clone();
                scene.remove_object(&object.name);
                if self.works(&scene, &self.postures(&scene, goal, self.config.postures)) {
                    fixes.push(Fix::Remove(vec![object.name.clone()]));
                }
            }
        }
        self.problems.push(Problem {
            reason: Reason::GoalTouches {
                postures: all.len(),
                pairs,
            },
            fixes,
        });
    }

    /// The nearest goals that work: moved along an axis, or towards where the
    /// tool is in the state `reached`, and turned.
    fn goals_near(&self, goal: &Isometry3<f64>, reached: Option<&Vec<f64>>) -> Vec<Fix> {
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
            let valid =
                |q: &[f64]| self.scene.is_state_valid(q) && self.scene.has_clearance(q, ROOM);
            ik_goals(self.scene.chain(), &self.start, pose, &config, 0..4, valid)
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
                if high * length < nearest && self.works(&self.scene, &stands(&pose)) {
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
            self.works(&scene, &goals)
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
        // It may just take longer.
        if let Some(iterations) = self.way_to(&self.scene, &goals, MORE) {
            fixes.insert(0, Fix::MoreIterations(iterations));
        }
        self.problems.push(Problem {
            reason: Reason::NoWay {
                iterations: self.config.rrt.max_iterations,
            },
            fixes,
        });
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
}
