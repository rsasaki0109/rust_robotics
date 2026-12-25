//! Gets the tool to a pose that may move, also where the direct way ends in
//! front of an obstacle.
//!
//! [`Servo`] never moves the tool away from a target, so it can end with a link
//! behind an edge or in front of a flat side. MoveIt Servo stops there too, and
//! leaves it to the program around it to notice that, to plan and to go back.
//! [`PoseServo`] does all of that: it notices that the arm no longer gets
//! anywhere, plans a motion around what is in the way, in a thread of its own,
//! follows that and goes on as before.
//!
//! On the way around each step is checked like any other, so what turns up there
//! is not run into. If it is blocked, there is another plan from where the arm is.
//!
//! The tool may turn any way on a detour, unless the servo has
//! [`constraints`](crate::ServoConfig::constraints), such as to keep a cup
//! upright: these hold on detours as on the direct way.

use std::collections::VecDeque;
use std::sync::mpsc::{channel, Receiver, TryRecvError};
use std::thread;
use std::time::Duration;
use web_time::Instant;

use nalgebra::{DMatrix, DVector, Isometry3};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rust_robotics_core::{RoboticsError, RoboticsResult};

use crate::collision::PlanningScene;
use crate::constrained::{ConstrainedRrtConnect, ConstrainedRrtConnectConfig, ToolConstraint};
use crate::ik::{pose_error, IkConfig};
use crate::load::Load;
use crate::planner::{RrtConnect, RrtConnectConfig};
use crate::servo::{nearest, Servo, ServoCommand, ServoStatus, ServoStep, EASY, MARGIN};
use crate::time_parameterization::{
    parameterize_checked, parameterize_for_chain, TimeParameterizationConfig,
};

/// Parameters of [`PoseServo`].
#[derive(Debug, Clone, PartialEq)]
pub struct DetourConfig {
    /// How long the arm has to stand still, or all but that, before it looks for
    /// another way \[s\].
    pub patience: f64,
    /// Nothing is planned if the tool is this close already \[m\] and turned by
    /// no more than that \[rad\].
    pub tolerance: (f64, f64),
    /// If the target moves further than that \[m, rad\] from where it was when
    /// a detour was planned, there is a new one.
    pub moved: (f64, f64),
    /// Time until the next try if there was no way \[s\].
    pub retry: f64,
    pub planner: RrtConnectConfig,
    /// The planner if the servo has constraints.
    pub constrained: ConstrainedRrtConnectConfig,
    pub ik: IkConfig,
    /// Goal postures for the pose. With constraints there are three times as
    /// many, as not all of them can be reached.
    pub goal_candidates: usize,
    /// Share of the limits on speeds and accelerations to use on a detour, which
    /// leaves some for getting back onto it.
    pub scaling: f64,
    /// Once there is a way, others are looked for as long as this share of the
    /// time that the quickest one takes, which then is taken. 0 for the first
    /// one.
    pub search: f64,
    /// Plan in a thread of its own while the arm waits. Turn it off where there
    /// are no threads, as in a browser: [`PoseServo::step`] takes as long as
    /// the plan then.
    pub background: bool,
}

impl Default for DetourConfig {
    fn default() -> Self {
        Self {
            patience: 0.1,
            tolerance: (2e-3, 0.01),
            moved: (0.05, 0.3),
            retry: 1.0,
            planner: RrtConnectConfig {
                max_time: Some(Duration::from_millis(500)),
                ..Default::default()
            },
            constrained: ConstrainedRrtConnectConfig {
                max_time: Some(Duration::from_millis(500)),
                ..Default::default()
            },
            ik: IkConfig::default(),
            goal_candidates: 4,
            scaling: 0.95,
            search: 0.05,
            background: true,
        }
    }
}

/// What a [`PoseServo`] is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Progress {
    /// Going straight to the target, or along obstacles.
    Direct,
    /// Standing still and looking for a way around.
    Planning,
    /// On the way around.
    Detour,
    /// There is none that was found. It tries again now and then, and goes as
    /// close as [`Servo`] does until then.
    NoWay,
}

/// Where to be after each period, and how fast.
type Way = Vec<(Vec<f64>, Vec<f64>)>;

enum State {
    Direct,
    /// Comes to rest first.
    Braking,
    Planning(Isometry3<f64>, Receiver<Option<Way>>),
    Detour {
        goal: Isometry3<f64>,
        way: Way,
        at: usize,
    },
    /// For so many steps.
    NoWay(Isometry3<f64>, usize),
}

/// [`Servo`] for a target pose that finds a way around obstacles, see the
/// [module](self).
pub struct PoseServo {
    servo: Servo,
    config: DetourConfig,
    state: State,
    /// Where the arm was in the last steps.
    trail: VecDeque<Vec<f64>>,
    plans: u64,
}

/// A step no longer than this is none \[rad or m\], for all steps that
/// `patience` takes.
const STILL: f64 = 1e-3;

/// An arm that gets closer to the target at less than this share of its speed
/// looks for another way.
const LEAST: f64 = 0.1;

/// How much more than it has to a detour stays away from everything \[m\], and
/// the share of the tolerances of constraints that it uses, if there is a way
/// like that: the first one that works.
const ROOM: [(f64, f64); 3] = [(4e-3, 0.85), (1e-3, 0.95), (2e-4, 0.975)];

fn is_near(a: &Isometry3<f64>, b: &Isometry3<f64>, (far, turn): (f64, f64)) -> bool {
    let error = pose_error(a, b);
    error.fixed_rows::<3>(0).norm() <= far && error.fixed_rows::<3>(3).norm() <= turn
}

/// How much further than wanted it backs off, so that it gets there in the end
/// \[m\].
const SLACK: f64 = 1e-4;

/// Longest way to back off \[rad or m\].
const FAR: f64 = 0.2;

/// Tries to back off somewhere where no direction is known to help.
const TRIES: u32 = 200;

/// A state close to `q` where everything is `room` further away than `least`,
/// with a straight way there for the joints.
fn backed_off(
    scene: &PlanningScene,
    q: &[f64],
    least: f64,
    room: f64,
    keeping: &ConstrainedRrtConnect,
    seed: u64,
) -> Option<Vec<f64>> {
    // With a little less, as it may start as close as it can be.
    let margin = 0.9 * (least - scene.padding());
    let clear = |to: &Vec<f64>| scene.is_way_clear(&[q, to], margin, None);
    if let Some(to) = shortest_off(scene, q, least + room, keeping).filter(clear) {
        return Some(to);
    }
    let mut rng = StdRng::seed_from_u64(seed);
    (1..=TRIES).find_map(|k| {
        let most = FAR * f64::from(k) / f64::from(TRIES);
        let to = q.iter().map(|q| q + rng.random_range(-most..most));
        let to = keeping.project(&to.collect::<Vec<f64>>())?;
        let has_room = scene.closer(&to, least + room, None)?.is_empty();
        (has_room && clear(&to)).then_some(to)
    })
}

/// The state close to `q` where nothing is closer than `wanted`, found by
/// following how the distances change.
fn shortest_off(
    scene: &PlanningScene,
    q: &[f64],
    wanted: f64,
    keeping: &ConstrainedRrtConnect,
) -> Option<Vec<f64>> {
    let dof = q.len();
    let from = DVector::from_column_slice(q);
    let mut to = from.clone();
    for _ in 0..10 {
        let close = scene.closer(to.as_slice(), wanted, None)?;
        let over = keeping.rows_inside(to.as_slice());
        if close.is_empty() && over.is_empty() {
            return Some(to.as_slice().to_vec());
        }
        // From here again, with what is close here.
        let slopes = scene.slopes(to.as_slice(), &close, wanted - scene.padding(), None)?;
        let slopes = slopes.into_iter();
        let mut rows: Vec<_> = slopes
            .map(|(distance, slope)| (DVector::from(slope), wanted + SLACK - distance))
            .collect();
        rows.extend(over);
        for (k, joint) in scene.chain().joints().iter().enumerate() {
            for (sign, left) in [(1.0, to[k] - joint.lower), (-1.0, joint.upper - to[k])] {
                if !joint.continuous && left < FAR {
                    let mut row = DVector::zeros(dof);
                    row[k] = sign;
                    rows.push((row, -(left - 1e-6).max(0.0)));
                }
            }
        }
        to += nearest(&DMatrix::identity(dof, dof), &DVector::zeros(dof), &rows);
        let far = (&to - &from).amax();
        if far.is_nan() || far > FAR {
            return None;
        }
    }
    None
}

/// How many others are looked for at most.
const MOST: u64 = 100;

/// A way around for an arm at rest at `q`.
fn find(
    scene: &PlanningScene,
    q: &[f64],
    goal: &Isometry3<f64>,
    constraints: &[ToolConstraint],
    config: &DetourConfig,
    period: f64,
) -> Option<Way> {
    let mut scene = scene.clone();
    // The servo takes care of the jerk.
    scene.set_jerk_limits(&vec![f64::INFINITY; q.len()]).ok()?;
    // Nor would it follow a path that takes all that the load may feel.
    let load = scene.chain().load().map(|load| Load {
        acceleration: EASY * load.acceleration,
        ..*load
    });
    scene.set_load(load).ok()?;
    // It takes no step closer than this.
    let padding = scene.padding();
    let least = padding + MARGIN;
    let timing = TimeParameterizationConfig {
        sample_period: period,
        velocity_scaling: config.scaling,
        acceleration_scaling: config.scaling,
        ..Default::default()
    };
    let mut near = scene.clone();
    ROOM.iter().find_map(|(room, share)| {
        near.set_padding(padding);
        scene.set_padding(least + 0.9 * room);
        let tight = constraints.iter().map(|c| c.tightened(*share)).collect();
        let keeping = config.constrained.clone();
        let mut keeping = ConstrainedRrtConnect::new(&scene, tight, keeping).ok()?;
        // An arm that cannot go on is as close as it may be: back off first.
        let start = backed_off(&near, q, least, *room, &keeping, config.planner.seed)?;
        let first = [q.to_vec(), start.clone()];
        let first = parameterize_for_chain(scene.chain(), &first, &timing).ok()?;
        near.set_padding(least + 0.2 * room);
        let mut planner = config.planner.clone();
        let mut plan = |again: u64, left: Option<Duration>| {
            let time = |most: Option<Duration>| match (most, left) {
                (Some(most), Some(left)) => Some(most.min(left)),
                (most, left) => most.or(left),
            };
            let path = if constraints.is_empty() {
                planner.seed = config.planner.seed.wrapping_add(again);
                planner.max_time = time(config.planner.max_time);
                let planner = RrtConnect::new(&scene, planner.clone()).ok()?;
                planner.plan_to_pose(&start, goal, &config.ik, config.goal_candidates)
            } else {
                keeping.config.seed = config.constrained.seed.wrapping_add(again);
                keeping.config.max_time = time(config.constrained.max_time);
                keeping.plan_to_pose(&start, goal, &config.ik, 3 * config.goal_candidates)
            };
            let (path, _) = path.ok()?;
            let valid = |path: &[Vec<f64>]| {
                let mut ways = path.windows(2);
                ways.all(|w| keeping.keeps_constraints(&w[0], &w[1])) && near.is_path_valid(path)
            };
            let timed = parameterize_checked(scene.chain(), &path, &timing, valid);
            Some(timed.ok()?.0)
        };
        let mut then = plan(0, None)?;
        let begin = Instant::now();
        for again in 1..=MOST {
            let time = Duration::try_from_secs_f64(config.search * then.duration());
            let left = time.ok()?.saturating_sub(begin.elapsed());
            if left.is_zero() {
                break;
            }
            if let Some(other) = plan(again, Some(left)) {
                if other.duration() < then.duration() {
                    then = other;
                }
            }
        }
        // The second one starts where the first one ends.
        let positions = first
            .positions
            .into_iter()
            .chain(then.positions.into_iter().skip(1));
        let velocities = first
            .velocities
            .into_iter()
            .chain(then.velocities.into_iter().skip(1));
        Some(positions.zip(velocities).collect())
    })
}

impl PoseServo {
    pub fn new(servo: Servo, config: DetourConfig) -> RoboticsResult<Self> {
        let positive = [config.patience, config.retry, config.scaling];
        if !positive.iter().all(|v| v.is_finite() && *v > 0.0)
            || config.scaling > 1.0
            || !(0.0..=1.0).contains(&config.search)
        {
            return Err(RoboticsError::InvalidParameter(
                "detours need positive times and a scaling of 1 or less".to_string(),
            ));
        }
        Ok(Self {
            servo,
            config,
            state: State::Direct,
            trail: VecDeque::new(),
            plans: 0,
        })
    }

    pub fn servo(&self) -> &Servo {
        &self.servo
    }

    pub fn into_servo(self) -> Servo {
        self.servo
    }

    pub fn progress(&self) -> Progress {
        match self.state {
            State::Direct => Progress::Direct,
            State::Braking | State::Planning(..) => Progress::Planning,
            State::Detour { .. } => Progress::Detour,
            State::NoWay(..) => Progress::NoWay,
        }
    }

    /// Detours planned so far, with those that were not found.
    pub fn plans(&self) -> u64 {
        self.plans
    }

    fn steps(&self, time: f64) -> usize {
        (time / self.servo.period()).ceil().max(1.0) as usize
    }

    /// Starts to look for a way around.
    fn plan(&mut self, scene: &PlanningScene, goal: &Isometry3<f64>) {
        let (send, receive) = channel();
        let (scene, q, goal) = (scene.clone(), self.servo.positions().to_vec(), *goal);
        let period = self.servo.period();
        let mut config = self.config.clone();
        // Another try where the last one did not find anything.
        config.planner.seed = config.planner.seed.wrapping_add(self.plans);
        config.constrained.seed = config.constrained.seed.wrapping_add(self.plans);
        config.ik.seed = config.ik.seed.wrapping_add(self.plans);
        self.plans += 1;
        let constraints = self.servo.constraints().to_vec();
        self.state = State::Planning(goal, receive);
        let work = move || {
            // Nobody waits for it if the servo is gone.
            let _ = send.send(find(&scene, &q, &goal, &constraints, &config, period));
        };
        if self.config.background {
            // Without a thread there is no way, as the sender is gone.
            let _ = thread::Builder::new().spawn(work);
        } else {
            work();
        }
    }

    /// Whether the arm has not got anywhere for a while.
    fn stands(&mut self) -> bool {
        let count = self.steps(self.config.patience);
        let now = self.servo.positions();
        let far = |old: &Vec<f64>| {
            let both = old.iter().zip(now);
            both.map(|(a, b)| (a - b).abs()).fold(0.0, f64::max)
        };
        let stands = self.trail.len() >= count && self.trail.iter().all(|old| far(old) < STILL);
        self.trail.push_back(now.to_vec());
        while self.trail.len() > count {
            self.trail.pop_front();
        }
        stands
    }

    /// Whether the arm is not there yet and hardly got closer for a while.
    fn is_late(&self, scene: &PlanningScene, goal: &Isometry3<f64>) -> bool {
        let count = self.steps(self.config.patience);
        let (Some(old), true) = (self.trail.front(), self.trail.len() >= count) else {
            return false;
        };
        let now = scene.chain().forward_kinematics(self.servo.positions());
        let left = |at| self.servo.time_to(at, goal);
        let old = scene.chain().forward_kinematics(old);
        let time = count as f64 * self.servo.period();
        !is_near(&now, goal, self.config.tolerance) && left(&old) - left(&now) < LEAST * time
    }

    fn turn_to(&mut self, state: State) {
        self.state = state;
        self.trail.clear();
    }

    /// Move on by one period to or towards `goal`. The scene and the target
    /// may have changed since the last one.
    pub fn step(
        &mut self,
        scene: &PlanningScene,
        goal: &Isometry3<f64>,
    ) -> RoboticsResult<ServoStep> {
        let stands = self.stands();
        if let State::Braking = self.state {
            if self.servo.velocities().iter().all(|&v| v == 0.0) {
                self.plan(scene, goal);
            }
        }
        let found = match &self.state {
            State::Planning(_, found) => match found.try_recv() {
                Ok(found) => Some(found),
                Err(TryRecvError::Empty) => None,
                Err(TryRecvError::Disconnected) => Some(None),
            },
            _ => None,
        };
        let moved = self.config.moved;
        match (&self.state, found) {
            (State::Planning(to, _), Some(found)) => {
                let to = *to;
                let next = match found {
                    _ if !is_near(&to, goal, moved) => State::Braking,
                    Some(way) => State::Detour {
                        goal: to,
                        way,
                        at: 0,
                    },
                    None => State::NoWay(to, self.steps(self.config.retry)),
                };
                self.turn_to(next);
            }
            (State::Detour { goal: to, way, at }, _) => {
                if *at + 1 >= way.len() {
                    self.turn_to(State::Direct);
                } else if stands || !is_near(to, goal, moved) {
                    self.turn_to(State::Braking);
                }
            }
            (State::NoWay(to, left), _)
                if *left == 0 || !is_near(to, goal, self.config.tolerance) =>
            {
                self.turn_to(State::Direct);
            }
            _ => {}
        }
        let command = match &mut self.state {
            State::Braking | State::Planning(..) => ServoCommand::Stop,
            State::Detour { way, at, .. } => return self.servo.step_along(scene, way, at),
            State::NoWay(_, left) => {
                *left -= 1;
                ServoCommand::Pose(*goal)
            }
            State::Direct => ServoCommand::Pose(*goal),
        };
        let step = self.servo.step(scene, &command)?;
        let held_up = !matches!(step.status, ServoStatus::Following | ServoStatus::Touching);
        if held_up && matches!(self.state, State::Direct) && self.is_late(scene, goal) {
            self.turn_to(State::Braking);
        }
        Ok(step)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::servo::tests::{block, check, scene, DOWN};
    use crate::servo::ServoConfig;

    fn start(scene: &PlanningScene, background: bool) -> PoseServo {
        let servo = Servo::new(scene.chain(), &DOWN, ServoConfig::default()).unwrap();
        let mut config = DetourConfig {
            background,
            ..Default::default()
        };
        if !background {
            // The same each time.
            config.planner.max_time = None;
        }
        PoseServo::new(servo, config).unwrap()
    }

    /// A pose on the other side of the divider.
    fn behind(scene: &PlanningScene) -> Isometry3<f64> {
        Isometry3::translation(0.0, 0.7, 0.0) * scene.chain().forward_kinematics(&DOWN)
    }

    /// The steps it takes to get there, each of them checked.
    fn go(
        servo: &mut PoseServo,
        scene: &mut PlanningScene,
        mut goal: impl FnMut(usize, &mut PlanningScene, &PoseServo) -> Isometry3<f64>,
        most: usize,
    ) -> Option<usize> {
        let mut last = vec![0.0; 6];
        (0..most).find(|&k| {
            let goal = goal(k, scene, servo);
            let before = servo.servo().clone();
            let next = servo.step(scene, &goal).unwrap();
            check(&before, scene, &next, &mut last);
            let at = scene.chain().forward_kinematics(&next.positions);
            servo.progress() == Progress::Direct && is_near(&at, &goal, (1e-4, 1e-3))
        })
    }

    #[test]
    fn gets_to_the_other_side_of_a_wall() {
        for jerk in [f64::INFINITY, 40.0] {
            let mut scene = scene(jerk);
            let goal = behind(&scene);
            let mut plain = start(&scene, false).into_servo();
            for _ in 0..600 {
                plain.step(&scene, &ServoCommand::Pose(goal)).unwrap();
            }
            let at = scene.chain().forward_kinematics(plain.positions());
            assert!(!is_near(&at, &goal, (0.2, 1.0)));

            let mut servo = start(&scene, false);
            let steps = go(&mut servo, &mut scene, |_, _, _| goal, 1000);
            assert!(steps.is_some(), "{:?}", servo.progress());
            assert_eq!(servo.plans(), 1);
        }
    }

    #[test]
    fn carries_a_cup_to_the_other_side_of_a_wall() {
        const TILT: f64 = 0.05;
        for jerk in [f64::INFINITY, 40.0] {
            let mut scene = scene(jerk);
            let cup = Load::resting(nalgebra::Vector3::z() * 0.1, 0.25, TILT).unwrap();
            scene.set_load(Some(cup)).unwrap();
            let from = scene.chain().forward_kinematics(&DOWN);
            let upright = ToolConstraint::keep_upright(&from, TILT);
            let goal = behind(&scene);
            let mut servo = start(&scene, false);
            servo.config.constrained.max_time = None;
            let config = ServoConfig {
                constraints: vec![upright.clone()],
                ..Default::default()
            };
            servo.servo = Servo::new(scene.chain(), &DOWN, config).unwrap();
            let keeps = |_: usize, scene: &mut PlanningScene, servo: &PoseServo| {
                let pose = scene.chain().forward_kinematics(servo.servo().positions());
                assert!(upright.usage(&pose) <= 1.0 + 1e-6);
                goal
            };
            let steps = go(&mut servo, &mut scene, keeps, 1500);
            assert!(steps.is_some(), "{:?}", servo.progress());
            assert_eq!(servo.plans(), 1);
        }
    }

    #[test]
    fn plans_while_it_waits() {
        let mut scene = scene(f64::INFINITY);
        let goal = behind(&scene);
        let mut servo = start(&scene, true);
        let goal = |_: usize, _: &mut PlanningScene, servo: &PoseServo| {
            if servo.progress() == Progress::Planning {
                std::thread::sleep(Duration::from_millis(5));
            }
            goal
        };
        assert!(go(&mut servo, &mut scene, goal, 2000).is_some());
    }

    #[test]
    fn plans_again_if_the_way_around_is_blocked() {
        let mut scene = scene(f64::INFINITY);
        let goal = behind(&scene);
        let mut servo = start(&scene, false);
        let mut put = false;
        let goal = |_: usize, scene: &mut PlanningScene, servo: &PoseServo| {
            if let (false, State::Detour { way, at, .. }) = (put, &servo.state) {
                // Where the tool is going to be, but not close to the arm yet.
                let place = &way[(*at + 60).min(way.len() - 1)].0;
                let place = scene.chain().forward_kinematics(place).translation.vector;
                let thing = block("thing", [0.02; 3], place.into());
                let mut with = scene.clone();
                with.add_object(thing.clone());
                if with.min_distance(servo.servo().positions()) > 0.08 {
                    scene.add_object(thing);
                    put = true;
                }
            }
            goal
        };
        let steps = go(&mut servo, &mut scene, goal, 3000);
        assert!(steps.is_some(), "{:?}", servo.progress());
        assert!(put && servo.plans() > 1);
    }

    #[test]
    fn keeps_after_a_target_that_goes_on_moving() {
        let mut scene = scene(f64::INFINITY);
        let to = behind(&scene);
        let mut servo = start(&scene, false);
        // Slides sideways by 0.1 m while the arm is on its way.
        let goal = |k: usize, _: &mut PlanningScene, _: &PoseServo| {
            Isometry3::translation(0.0, -1e-4 * k.min(1000) as f64, 0.0) * to
        };
        assert!(go(&mut servo, &mut scene, goal, 2500).is_some());
    }

    #[test]
    fn says_if_there_is_no_way() {
        let mut scene = scene(f64::INFINITY);
        // In the table.
        let goal = Isometry3::translation(0.0, 0.0, -0.25) * behind(&scene);
        let mut servo = start(&scene, false);
        assert!(go(&mut servo, &mut scene, |_, _, _| goal, 500).is_none());
        assert_eq!(servo.progress(), Progress::NoWay);
        // And goes on as soon as there is one.
        let goal = behind(&scene);
        assert!(go(&mut servo, &mut scene, |_, _, _| goal, 1000).is_some());
    }

    #[test]
    fn backs_off_no_further_than_it_has_to() {
        let mut scene = scene(f64::INFINITY);
        let goal = behind(&scene);
        let mut plain = start(&scene, false).into_servo();
        for _ in 0..600 {
            plain.step(&scene, &ServoCommand::Pose(goal)).unwrap();
        }
        let q = plain.positions();
        assert!(scene.min_distance(q) < 0.0025);
        let other = scene.clone();
        let free = ConstrainedRrtConnect::new(&other, Vec::new(), Default::default()).unwrap();
        let to = shortest_off(&scene, q, 0.005, &free).unwrap();
        assert!((0.005..0.0055).contains(&scene.min_distance(&to)));
        let far = q.iter().zip(&to).map(|(a, b)| (a - b).abs());
        assert!(far.fold(0.0, f64::max) < 0.03);
        // Also where no direction is known to help.
        scene.set_padding(0.0);
        let to = backed_off(&scene, q, MARGIN, 4e-3, &free, 1).unwrap();
        assert!(scene.min_distance(&to) >= MARGIN + 4e-3);
    }
}
