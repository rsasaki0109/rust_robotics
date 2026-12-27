//! What there is to see of a record: states of the arm, each in the scene as
//! it is by then, the reasons, and the motion if there is one.

use std::cell::RefCell;
use std::sync::atomic::{AtomicU64, Ordering};

use nalgebra::{Isometry3, Translation3};
use rust_robotics::manipulation::explain::{Explanation, Fix, Reason};
use rust_robotics::manipulation::task_explain::{Cause, Change, TaskExplanation, TaskFix};
use rust_robotics::manipulation::{
    Action, PlanRecord, PlanningScene, RecordedGoal, Step, Target, TaskRecord,
};

use super::view::{Bodies, ROOM};
use super::Show;

/// Pace of the arm along a path, for the joint that moves most \[rad/s\].
const PACE: f64 = 0.8;
/// Pictures of fingers that open or close.
const FINGER_STEPS: usize = 8;

/// A single motion, or a task of many steps.
#[derive(Clone)]
#[allow(clippy::large_enum_variant)] // There are only a few of them.
pub enum Record {
    Plan(PlanRecord),
    Task(TaskRecord),
}

impl Record {
    /// Whether a file starts like one of these, of whatever version.
    pub fn is_one(file: &[u8]) -> bool {
        file.starts_with(b"RRARM") || file.starts_with(b"RRTASK")
    }

    pub fn read(file: &[u8]) -> Result<Self, String> {
        let read = match TaskRecord::is_one(file) {
            true => TaskRecord::read(file).map(Self::Task),
            false => PlanRecord::read(file).map(Self::Plan),
        };
        read.map_err(|e| e.to_string())
    }
}

/// The answer for each kind of record.
#[derive(Clone)]
enum Why {
    Plan(Explanation),
    Task(TaskExplanation),
}

/// The scene from some time on.
pub struct Stage {
    pub scene: PlanningScene,
    pub bodies: Bodies,
}

/// A state to look at.
#[derive(Clone)]
pub struct Still {
    pub stage: usize,
    pub q: Vec<f64>,
    /// Where the tool was to get, and where it would work.
    pub goal: Option<Isometry3<f64>>,
    pub better: Option<Isometry3<f64>>,
    pub text: String,
    /// What touches, if that is not to be looked for.
    pub touching: Option<Vec<(String, String)>>,
}

/// One thing that is wrong.
pub struct Trouble {
    pub text: String,
    /// What helps, and whether it can be tried here.
    pub fixes: Vec<(String, Option<Attempt>)>,
}

/// A suggestion to follow.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Attempt {
    /// Start as suggested.
    Start,
    /// Which one of which problem.
    Fix(usize, usize),
}

/// What is known about a record once it was looked into.
pub struct Case {
    /// Tells one from another.
    pub id: u64,
    pub record: Record,
    why: Option<Why>,
    pub stages: Vec<Stage>,
    pub start: Still,
    /// Postures at the goal, or ways to do the step that fails. Never empty.
    pub goals: Vec<Still>,
    pub path: Option<Path>,
    /// What touches in the state asked for last.
    touched: RefCell<Option<Touched>>,
}

/// Stage and state, and the names of what touches.
type Touched = (usize, Vec<f64>, Vec<(String, String)>);

/// States with the time at each, and the stage from then on.
pub struct Path {
    pub states: Vec<(f64, usize, Vec<f64>)>,
    /// What goes on from which time on.
    texts: Vec<(f64, String)>,
}

impl Path {
    fn new(states: Vec<Vec<f64>>) -> Self {
        let mut timed: Vec<(f64, usize, Vec<f64>)> = Vec::with_capacity(states.len());
        for q in states {
            let time = timed.last().map_or(0.0, |(t, _, before)| {
                let each = before.iter().zip(&q).map(|(a, b)| (a - b).abs());
                t + each.fold(0.0, f64::max) / PACE
            });
            timed.push((time, 0, q));
        }
        let texts = vec![(0.0, format!("path of {} waypoints", timed.len()))];
        Self {
            states: timed,
            texts,
        }
    }

    pub fn end(&self) -> f64 {
        self.states.last().map_or(0.0, |s| s.0)
    }

    pub fn at(&self, time: f64) -> (usize, Vec<f64>) {
        let next = self.states.partition_point(|s| s.0 <= time);
        let last = self.states.len() - 1;
        if next == 0 || next > last {
            let (_, stage, q) = &self.states[next.min(last)];
            return (*stage, q.clone());
        }
        let ((t0, stage, a), (t1, _, b)) = (&self.states[next - 1], &self.states[next]);
        let share = (time - t0) / (t1 - t0);
        let each = a.iter().zip(b);
        (*stage, each.map(|(a, b)| a + share * (b - a)).collect())
    }

    fn text(&self, time: f64) -> &str {
        let next = self.texts.partition_point(|t| t.0 <= time);
        &self.texts[next.saturating_sub(1)].1
    }
}

impl Case {
    #[cfg(test)]
    pub fn new(record: Record) -> Result<Self, String> {
        Self::after(record, None)
    }

    /// Takes what is the same from the one shown before.
    pub fn after(record: Record, before: Option<&Self>) -> Result<Self, String> {
        match record {
            Record::Plan(record) => Self::of_plan(record, before),
            Record::Task(record) => Self::of_task(record),
        }
    }

    /// Only the goal, in a state that reaches it, before there is a plan.
    pub fn preview(record: PlanRecord, before: Option<&Self>) -> Self {
        let still = |q: Vec<f64>, text: &str| Still {
            stage: 0,
            q,
            goal: None,
            better: None,
            text: text.to_owned(),
            touching: None,
        };
        let goal = still(record.start.clone(), "goal");
        Self {
            id: next_id(),
            touched: RefCell::default(),
            goals: vec![goal],
            start: still(record.start.clone(), "start"),
            stages: vec![Stage {
                bodies: Bodies::new(&record.scene, before.map(|b| &b.stages[0])),
                scene: record.scene.clone(),
            }],
            why: None,
            path: None,
            record: Record::Plan(record),
        }
    }

    /// Whether nothing was planned yet.
    pub fn is_preview(&self) -> bool {
        self.why.is_none() && self.path.is_none()
    }

    /// Shows another goal of a preview.
    pub fn show_goal(&mut self, q: Vec<f64>, goal: Isometry3<f64>, text: String) {
        self.id = next_id();
        let still = &mut self.goals[0];
        (still.q, still.goal, still.text) = (q, Some(goal), text);
    }

    fn of_plan(record: PlanRecord, before: Option<&Self>) -> Result<Self, String> {
        let known = record.why.clone().filter(|why| !why.problems.is_empty());
        let (why, path) = match known {
            Some(why) => (Some(why), None),
            None => match record.plan() {
                Ok((path, _)) => (None, Some(Path::new(path))),
                Err(_) => {
                    let asked = record.clone().explained().map_err(|e| e.to_string())?;
                    (asked.why, None)
                }
            },
        };
        let goal = match &record.goal {
            RecordedGoal::Tool(pose) => Some(*pose),
            RecordedGoal::Joints(_) => None,
        };
        let problems = why.iter().flat_map(|w| &w.problems);
        let better = problems.flat_map(|p| &p.fixes).find_map(|f| match f {
            Fix::GoalPose { pose, .. } => Some(*pose),
            _ => None,
        });
        let still = |q: Vec<f64>, text: String| Still {
            stage: 0,
            q,
            goal,
            better,
            text,
            touching: None,
        };
        let states = record.goal_states();
        let count = states.len();
        let goals = states.into_iter().enumerate().map(|(k, q)| {
            let tool = record.scene.chain().forward_kinematics(&q);
            let away = goal.map(|g| (g.translation.vector - tool.translation.vector).norm());
            let text = match away {
                Some(away) if away > 1e-3 && away < 10.0 => {
                    format!("as near to the goal as it gets, {:.0} mm away", 1e3 * away)
                }
                Some(away) if away > 1e-3 => {
                    format!("as near to the goal as it gets, {away:.0} m away")
                }
                _ if count > 1 => format!("goal, posture {} of {count}", k + 1),
                _ => "goal".to_owned(),
            };
            still(q, text)
        });
        Ok(Self {
            id: next_id(),
            touched: RefCell::default(),
            goals: goals.collect(),
            start: still(record.start.clone(), "start".to_owned()),
            stages: vec![Stage {
                bodies: Bodies::new(&record.scene, before.map(|b| &b.stages[0])),
                scene: record.scene.clone(),
            }],
            why: why.map(Why::Plan),
            path,
            record: Record::Plan(record),
        })
    }

    fn of_task(record: TaskRecord) -> Result<Self, String> {
        let is_wrong = |w: &TaskExplanation| !w.start.is_empty() || !w.problems.is_empty();
        let known = record.why.clone().filter(is_wrong);
        let (why, plan) = match known {
            Some(why) => (Some(why), None),
            None => match record.plan() {
                Ok(plan) => (None, Some(plan)),
                Err(_) => {
                    let asked = record.clone().explained().map_err(|e| e.to_string())?;
                    (asked.why, None)
                }
            },
        };
        let mut stages = Vec::new();
        add_stage(&mut stages, record.scene.clone());
        let start = Still {
            stage: 0,
            q: record.start.clone(),
            goal: None,
            better: None,
            text: "start".to_owned(),
            touching: None,
        };
        let mut goals = Vec::new();
        for problem in why.iter().flat_map(|w| &w.problems) {
            for cause in &problem.causes {
                for seen in &cause.obstacles {
                    let sight = &seen.sight;
                    let scene = sight.scene(&record).map_err(|e| e.to_string())?;
                    let fixes = problem.fixes.iter();
                    let better = |goal| fixes.clone().find_map(|fix| moved(&record, fix, goal));
                    goals.push(Still {
                        stage: add_stage(&mut stages, scene),
                        q: sight.q.clone(),
                        goal: sight.goal,
                        better: sight.goal.and_then(better),
                        text: format!("{}: {}", title_of(cause), seen.obstacle),
                        touching: Some(sight.touching.clone()),
                    });
                }
            }
        }
        let path = match &plan {
            Some(plan) => Some(film(&record, &plan.actions, &mut stages)?),
            None => None,
        };
        if goals.is_empty() {
            let end = path.as_ref().map(|p| p.at(f64::INFINITY));
            let (stage, q) = end.unwrap_or_else(|| (0, record.start.clone()));
            goals.push(Still {
                stage,
                q,
                text: "end".to_owned(),
                touching: path.is_some().then(Vec::new),
                ..start.clone()
            });
        }
        Ok(Self {
            id: next_id(),
            touched: RefCell::default(),
            goals,
            start,
            stages,
            why: why.map(Why::Task),
            path,
            record: Record::Task(record),
        })
    }

    /// Which state shows best what is wrong.
    pub fn first_view(&self) -> Show {
        let of_start = match &self.why {
            Some(Why::Plan(why)) => why.problems.first(),
            Some(Why::Task(why)) => why.start.first(),
            None => None,
        };
        match of_start.map(|p| &p.reason) {
            Some(
                Reason::StartBeyondLimits(_)
                | Reason::StartTouches(_)
                | Reason::StartBreaks(_)
                | Reason::AlwaysTouch(_),
            ) => Show::Start,
            None if self.path.is_some() => Show::Path,
            _ => Show::Goal(0),
        }
    }

    pub fn state(&self, show: Show, clock: f64) -> Still {
        match (show, &self.path) {
            (Show::Goal(k), _) => self.goals[k].clone(),
            (Show::Path, Some(path)) => {
                let (stage, q) = path.at(clock);
                let clock = clock.min(path.end());
                Still {
                    stage,
                    q,
                    text: format!("{}, {clock:.1} of {:.1} s", path.text(clock), path.end()),
                    // The hand touches what it holds.
                    touching: self.is_task().then(Vec::new),
                    ..self.start.clone()
                }
            }
            _ => self.start.clone(),
        }
    }

    /// Whether the constraints on the tool hold in a state, if there are any.
    pub fn kept(&self, still: &Still) -> Option<String> {
        let Record::Plan(record) = &self.record else {
            return None;
        };
        if record.config.constraints.is_empty() {
            return None;
        }
        let broken: Vec<String> = record
            .broken_at(&still.q)
            .iter()
            .map(|b| b.to_string())
            .collect();
        Some(match broken.is_empty() {
            true => "constraints kept".to_owned(),
            false => broken.join(", "),
        })
    }

    /// Names of what touches in a state, and of what it touches.
    pub fn touching(&self, still: &Still) -> Vec<(String, String)> {
        if let Some(known) = &still.touching {
            return known.clone();
        }
        // The same is asked for several times in each picture.
        let mut last = self.touched.borrow_mut();
        if let Some((stage, q, pairs)) = &*last {
            if (*stage, q) == (still.stage, &still.q) {
                return pairs.clone();
            }
        }
        let mut scene = self.stages[still.stage].scene.clone();
        scene.set_padding(scene.padding() + ROOM);
        let contacts = scene.contacts(&still.q).into_iter();
        let mut pairs: Vec<_> = contacts.map(|c| (c.first, c.second)).collect();
        // A link can have several shapes.
        let mut seen = std::collections::HashSet::new();
        pairs.retain(|p| seen.insert(p.clone()));
        *last = Some((still.stage, still.q.clone(), pairs.clone()));
        pairs
    }

    pub fn is_task(&self) -> bool {
        matches!(self.record, Record::Task(_))
    }

    pub fn fails(&self) -> bool {
        self.why.is_some()
    }

    /// All that is said about it.
    #[cfg(target_arch = "wasm32")]
    pub fn text(&self) -> String {
        match &self.why {
            Some(Why::Plan(why)) => why.to_string(),
            Some(Why::Task(why)) => why.to_string(),
            None => String::new(),
        }
    }

    pub fn troubles(&self) -> Vec<Trouble> {
        match &self.why {
            Some(Why::Plan(why)) => {
                let each = why.problems.iter().enumerate();
                each.map(|(k, p)| Trouble {
                    text: p.reason.to_string(),
                    fixes: numbered(&p.fixes, |n| Some(Attempt::Fix(k, n))),
                })
                .collect()
            }
            Some(Why::Task(why)) => {
                let start = why.start.iter().map(|p| Trouble {
                    text: p.reason.to_string(),
                    fixes: numbered(&p.fixes, |n| (n == 0).then_some(Attempt::Start)),
                });
                let steps = why.problems.iter().enumerate().map(|(k, p)| {
                    let causes: Vec<String> = p.causes.iter().map(Cause::to_string).collect();
                    Trouble {
                        text: causes.concat().trim_end().to_owned(),
                        fixes: numbered(&p.fixes, |n| Some(Attempt::Fix(k, n))),
                    }
                });
                start.chain(steps).collect()
            }
            None => Vec::new(),
        }
    }

    /// The record with a suggestion followed.
    pub fn followed(&self, attempt: Attempt) -> Result<Record, String> {
        let fixed = match (&self.record, &self.why, attempt) {
            (Record::Plan(record), Some(Why::Plan(why)), Attempt::Fix(k, n)) => {
                record.fixed(why, k, n).map(Record::Plan)
            }
            (Record::Task(record), Some(Why::Task(why)), Attempt::Fix(k, n)) => {
                record.fixed(why, k, n).map(Record::Task)
            }
            (Record::Task(record), Some(Why::Task(why)), Attempt::Start) => {
                Ok(Record::Task(record.started(why)))
            }
            _ => return Err("there is no such suggestion".to_owned()),
        };
        fixed.map_err(|e| e.to_string())
    }

    /// The record with the reasons, so that they are not looked for again.
    pub fn explained(&self) -> Record {
        let mut record = self.record.clone();
        match (&mut record, &self.why) {
            (Record::Plan(record), Some(Why::Plan(why))) => record.why = Some(why.clone()),
            (Record::Task(record), Some(Why::Task(why))) => record.why = Some(why.clone()),
            _ => {}
        }
        record
    }
}

fn next_id() -> u64 {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    NEXT.fetch_add(1, Ordering::Relaxed)
}

fn numbered<T: ToString>(
    fixes: &[T],
    attempt: impl Fn(usize) -> Option<Attempt>,
) -> Vec<(String, Option<Attempt>)> {
    let each = fixes.iter().enumerate();
    each.map(|(n, fix)| (fix.to_string(), attempt(n))).collect()
}

fn title_of(cause: &Cause) -> String {
    format!("step {}, {}", cause.at[0] + 1, cause.name)
}

/// The next stage; whatever stays as it is, is not made again.
fn add_stage(stages: &mut Vec<Stage>, scene: PlanningScene) -> usize {
    let bodies = Bodies::new(&scene, stages.last());
    stages.push(Stage { scene, bodies });
    stages.len() - 1
}

/// Where a suggestion puts the goal of the tool, if it moves that.
fn moved(record: &TaskRecord, fix: &TaskFix, goal: Isometry3<f64>) -> Option<Isometry3<f64>> {
    match &fix.change {
        Change::MoveTargets(by) => {
            // Those on another object are in its frame.
            let step = match &fix.at[..] {
                [k] => record.steps.get(*k)?,
                _ => return None,
            };
            let in_base = matches!(
                step,
                Step::Move {
                    to: Target::Tool(_) | Target::Place { on: None, .. },
                    ..
                }
            );
            in_base.then(|| Translation3::from(*by) * goal)
        }
        Change::MoveObject(_, by) => Some(Translation3::from(*by) * goal),
        Change::MoveGrasps(by) => Some(goal * Translation3::from(*by)),
        Change::Together(all) => {
            let all = all.iter();
            all.fold(None, |there, fix| {
                moved(record, fix, there.unwrap_or(goal)).or(there)
            })
        }
        _ => None,
    }
}

/// All motions of a plan one after the other.
fn film(
    record: &TaskRecord,
    actions: &[(usize, Action)],
    stages: &mut Vec<Stage>,
) -> Result<Path, String> {
    let mut stage = 0;
    let mut path = Path {
        states: vec![(0.0, stage, record.start.clone())],
        texts: Vec::new(),
    };
    for (step, action) in actions {
        let begin = path.end();
        let q = path.at(f64::INFINITY).1;
        let name = record.steps.get(*step).map_or(String::new(), Step::name);
        let text = format!("step {} of {}, {name}", step + 1, record.steps.len());
        path.texts.push((begin, text));
        let mut next = |share: f64| {
            let mut scene = stages[stages.len() - 1].scene.clone();
            let done = record.act(&mut scene, action, share, &q);
            done.map_err(|e| e.to_string())?;
            Ok::<usize, String>(add_stage(stages, scene))
        };
        match action {
            Action::Free(way) | Action::Straight(way) => {
                let each = way.times.iter().zip(&way.positions);
                let each = each.map(|(t, q)| (begin + t, stage, q.clone()));
                path.states.extend(each);
            }
            Action::Fingers { duration, .. } => {
                for k in 1..=FINGER_STEPS {
                    let share = k as f64 / FINGER_STEPS as f64;
                    stage = next(share)?;
                    path.states
                        .push((begin + share * duration, stage, q.clone()));
                }
            }
            Action::Attach(_) | Action::Detach(_) => {
                stage = next(1.0)?;
                path.states.push((begin, stage, q.clone()));
            }
        }
    }
    if path.texts.is_empty() {
        path.texts.push((0.0, "nothing to do".to_owned()));
    }
    Ok(path)
}
