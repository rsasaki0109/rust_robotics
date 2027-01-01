//! What a program may ask of a [`Navigator`] besides going to a goal, as it can of Nav2's
//! planner, controller and behavior servers:
//!
//! - [`Navigator::way`]: is there a way, and how long is it? The robot does not move. If there is
//!   none, [`NoWay`] says why.
//! - [`Navigator::follow_path`]: drive along this path, and no other.
//! - [`Navigator::make_movement`]: back up, go straight on or turn, as far as there is room.
//! - [`Navigator::smoothed`]: the same path with its corners rounded.
//!
//! To let somebody steer, see [`by_hand`].
//!
//! Like a goal, the second and third replace whatever the robot was doing.
//!
//! ```
//! use rust_robotics::core::{Point2D, Pose2D};
//! use rust_robotics::navigation::{Goal, Navigator, NavigatorConfig, OccupancyMap};
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! // 5 m x 5 m, with a wall across.
//! let cells: Vec<i8> = (0..10_000).map(|i| if i / 100 == 50 { 100 } else { 0 }).collect();
//! let map = OccupancyMap {
//!     width: 100,
//!     height: 100,
//!     resolution: 0.05,
//!     origin: Point2D::new(0.0, 0.0),
//!     cells: &cells,
//! };
//! let mut navigator = Navigator::new(NavigatorConfig::default(), &map)?;
//! let from = Pose2D::new(1.0, 1.0, 0.0);
//! let way = navigator.way(Some(from), &[Goal::position(4.0, 1.0)])?;
//! let length: f64 = way.windows(2).map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y)).sum();
//! assert!((length - 3.0).abs() < 0.2);
//! let none = navigator.way(Some(from), &[Goal::position(1.0, 4.0)]).unwrap_err();
//! println!("{none}"); // ... There is no way to the goal: it is closed by something on the map ...
//! # Ok(())
//! # }
//! ```

use std::fmt;

use super::explain::{Explanation, Fix, Reason};
use super::*;

/// Distance between the points of a given path \[m\].
const SPACING: f64 = 0.05;
/// How far along the path the robot is looked for from where it was \[m\].
const ALONG: f64 = 1.5;
/// Of the path, the controller gets the next so many metres, or what it can drive in so many
/// seconds: one that crosses itself is not to be cut short.
const NEXT: (f64, f64) = (3.0, 6.0);
/// The path begins at the first point that is this close, or hardly farther than the nearest \[m\].
const BEGINS: f64 = 0.3;
/// Held back for this long, the robot gives up a movement \[s\].
const PATIENCE: f64 = 3.0;
/// A movement looks as far ahead as it takes to stop, and this much longer \[s\].
const BRAKING: f64 = 0.5;
/// Slowest speed at the end of a movement \[m/s\].
const CREEP: f64 = 0.05;

/// What kind of thing is wrong with a [`NoWay`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum NoWayKind {
    /// It is not known where the robot is, and no start was given.
    NoPose,
    /// There are no goals.
    NoGoals,
    StartOffMap,
    GoalOffMap,
    /// The robot could not stand there.
    StartBlocked,
    GoalBlocked,
    /// It could, but there is none from one to the other.
    Shut,
}

/// Why there is no [`way`](Navigator::way).
#[derive(Debug, Clone, PartialEq)]
pub struct NoWay {
    pub kind: NoWayKind,
    /// Which of the goals cannot be reached from the one before, beginning with 0.
    pub goal: usize,
    /// From there and to there, if it is known.
    pub between: Option<(Pose2D, Goal)>,
    /// What is in the way, and what would help. It may be empty.
    pub explanation: Explanation,
    /// By the map and the zones alone there is none either, so that waiting or going to look does
    /// not help. Otherwise something that was seen is in the way, and may be gone by then.
    pub for_good: bool,
}

impl fmt::Display for NoWay {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some((a, b)) = &self.between {
            let b = b.position;
            write!(
                f,
                "From ({:.2}, {:.2}) to ({:.2}, {:.2}): ",
                a.x, a.y, b.x, b.y
            )?;
        }
        match self.kind {
            NoWayKind::NoPose => write!(f, "It is not known where the robot is."),
            NoWayKind::NoGoals => write!(f, "There is no goal."),
            NoWayKind::StartOffMap => write!(f, "The start is not on the map."),
            NoWayKind::GoalOffMap => write!(f, "The goal is not on the map."),
            _ if self.explanation.problems.is_empty() => write!(f, "There is no way."),
            _ => write!(f, "{}", self.explanation),
        }
    }
}

impl std::error::Error for NoWay {}

/// A path that the robot was given.
#[derive(Debug)]
struct Given {
    poses: Vec<Pose2D>,
    /// Where the robot is on it, once that is known, and what is left from there \[m\].
    at: Option<usize>,
    left: f64,
    /// The controller has got the end.
    last_stretch: bool,
    /// The least that was left so far, with the way to the path \[m\], and when \[s\].
    least: Option<(f64, f64)>,
}

/// A movement that it was told to make.
#[derive(Debug)]
struct Told {
    movement: Movement,
    /// It begins where the robot is then.
    motion: Option<RecoveryMotion>,
    config: RecoveryMotionConfig,
    /// How long it has been held back \[s\].
    held: f64,
}

/// What the robot was asked to do besides going to goals.
#[derive(Debug, Default)]
pub(super) struct Orders {
    given: Option<Given>,
    told: Option<Told>,
    /// How the last movement goes or went, and how much is done.
    moved: Option<(MotionStatus, f64)>,
    /// What kept the robot from going on, and how far that was.
    held_back: Option<(Point2D, f64)>,
}

impl Orders {
    /// It is over, but not forgotten how.
    pub(super) fn drop_all(&mut self) {
        (self.given, self.told) = (None, None);
    }
}

fn between(a: &Pose2D, b: &Pose2D) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

fn is_finite(p: &Pose2D) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.yaw.is_finite()
}

/// Headings along the points, and `yaw` at the end.
fn along(points: &[Point2D], start: f64, yaw: Option<f64>) -> Vec<Pose2D> {
    let mut before = start;
    let heading = |k: usize| {
        let (a, b) = (points.get(k)?, points.get(k + 1)?);
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        (dx.hypot(dy) > 1e-9).then(|| dy.atan2(dx))
    };
    let mut poses: Vec<Pose2D> = points
        .iter()
        .enumerate()
        .map(|(k, p)| {
            before = heading(k).unwrap_or(before);
            Pose2D::new(p.x, p.y, before)
        })
        .collect();
    if let (Some(last), Some(yaw)) = (poses.last_mut(), yaw) {
        last.yaw = yaw;
    }
    poses
}

/// Points close together, each with the heading that the robot has on the way there. Many programs
/// leave all orientations as they are, which then says nothing; otherwise one that looks against the
/// way means to drive backwards.
fn dense(path: &[Pose2D]) -> Vec<Pose2D> {
    let (Some(first), Some((last, others))) = (path.first(), path.split_last()) else {
        return Vec::new();
    };
    let says_nothing = others.iter().all(|p| p.yaw == 0.0);
    let mut poses = vec![*first];
    for w in path.windows(2) {
        let (a, b) = (w[0], w[1]);
        let way = between(&a, &b);
        if way < 1e-6 {
            continue;
        }
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let ahead = dy.atan2(dx);
        // That of the end is for when the robot is there.
        let backward = !says_nothing && normalize_angle(a.yaw - ahead).cos() < -0.5;
        let yaw = match backward {
            true => normalize_angle(ahead + std::f64::consts::PI),
            false => ahead,
        };
        let steps = (way / SPACING).ceil().max(1.0);
        poses.extend((1..=steps as usize).map(|k| {
            let t = k as f64 / steps;
            Pose2D::new(a.x + t * dx, a.y + t * dy, yaw)
        }));
    }
    if let [first, next, ..] = poses.as_mut_slice() {
        first.yaw = next.yaw;
    } else {
        poses[0].yaw = last.yaw;
    }
    poses
}

/// See [`Navigator::unreachable`]. `way` finds one; on a map of tiles only from near the robot.
pub(super) fn unreachable_by(
    from: Option<Pose2D>,
    goals: &[Goal],
    in_parts: bool,
    mut way: impl FnMut(Option<Pose2D>, Goal) -> Result<Vec<Pose2D>, NoWay>,
) -> Vec<NoWay> {
    let (mut at, mut none, mut gone) = (from, Vec::new(), false);
    for (k, goal) in goals.iter().enumerate() {
        match way(at, *goal) {
            Ok(poses) if !in_parts => {
                at = poses.last().copied().or(at);
                gone = true;
            }
            Ok(_) => {}
            Err(no) => {
                use NoWayKind::{NoPose, StartBlocked, StartOffMap};
                let stuck = !gone && matches!(no.kind, NoPose | StartBlocked | StartOffMap);
                none.push(NoWay { goal: k, ..no });
                if stuck {
                    break;
                }
            }
        }
    }
    none
}

impl Navigator {
    /// The way from `from`, or from where the robot is, through `goals`. Nothing moves, and what the
    /// robot is doing goes on. It takes the map, the zones and what was seen into account, which
    /// takes some milliseconds.
    ///
    /// On a map [of tiles](Self::with_tiles) each start has to be within the part round the robot, and
    /// beyond that part the way is only roughly right.
    pub fn way(&mut self, from: Option<Pose2D>, goals: &[Goal]) -> Result<Vec<Pose2D>, NoWay> {
        let no = |kind, goal, between| NoWay {
            kind,
            goal,
            between,
            explanation: Explanation {
                problems: Vec::new(),
            },
            for_good: kind == NoWayKind::GoalOffMap,
        };
        self.look_around(from);
        if goals.is_empty() {
            return Err(no(NoWayKind::NoGoals, 0, None));
        }
        let Some(mut start) = from.or(self.pose).filter(is_finite) else {
            return Err(no(NoWayKind::NoPose, 0, None));
        };
        let mut way: Vec<Pose2D> = Vec::new();
        for (k, goal) in goals.iter().enumerate() {
            let why = |kind| no(kind, k, Some((start, *goal)));
            let map = self.global.costmap();
            if map.cost_at_world(start.x, start.y).is_none() {
                return Err(why(NoWayKind::StartOffMap));
            }
            if !self.is_on_map(goal) {
                return Err(why(NoWayKind::GoalOffMap));
            }
            let Some(poses) = self.leg(start, *goal) else {
                let explanation = self.explain_way(start, *goal);
                let has =
                    |f: fn(&Reason) -> bool| explanation.problems.iter().any(|p| f(&p.reason));
                let kind = if has(|r| {
                    matches!(
                        r,
                        Reason::RobotBlocked { .. } | Reason::CornerBlocked { .. }
                    )
                }) {
                    NoWayKind::StartBlocked
                } else if has(|r| {
                    matches!(
                        r,
                        Reason::GoalBlocked { .. } | Reason::HeadingBlocked { .. }
                    )
                }) {
                    NoWayKind::GoalBlocked
                } else {
                    NoWayKind::Shut
                };
                let for_good =
                    kind != NoWayKind::StartBlocked && self.is_shut_for_good(start, *goal);
                return Err(NoWay {
                    explanation,
                    for_good,
                    ..why(kind)
                });
            };
            start = poses.last().copied().unwrap_or(start);
            // Each begins where the one before ends.
            let again = usize::from(!way.is_empty() && poses.len() > 1);
            way.extend(&poses[again..]);
        }
        Ok(way)
    }

    /// Where the way to `goal` ends, or `None` if there is none. Without saying why this takes a few
    /// milliseconds on a map of a hall, and [`way`](Self::way) a quarter of a second: for a robot
    /// that is driving.
    pub fn end_of_way(&mut self, from: Option<Pose2D>, goal: Goal) -> Option<Pose2D> {
        self.look_around(from);
        let start = from.or(self.pose).filter(is_finite)?;
        let on_map = self.global.costmap().cost_at_world(start.x, start.y);
        on_map.filter(|_| self.is_on_map(&goal))?;
        self.leg(start, goal)?.last().copied()
    }

    /// Which of `goals` cannot be reached, each from the one before that can, to find that out before
    /// the robot sets off and not half way round. [`set_goals`](Self::set_goals) does not ask: it
    /// drives to one after the other and gives up at the first that it cannot reach. What to do is
    /// up to you; [`for_good`](NoWay::for_good) tells those that are not worth a try.
    ///
    /// Otherwise it is as [`way`](Self::way), with about the same time for each goal. If the robot
    /// itself is stuck, or nobody knows where it is, that is the only answer.
    pub fn unreachable(&mut self, from: Option<Pose2D>, goals: &[Goal]) -> Vec<NoWay> {
        let in_parts = self.large.is_some();
        unreachable_by(from, goals, in_parts, |from, goal| self.way(from, &[goal]))
    }

    /// Enter what was seen last into the costmap.
    fn look_around(&mut self, from: Option<Pose2D>) {
        let Some(at) = self.pose.filter(is_finite).or(from.filter(is_finite)) else {
            return;
        };
        // While it drives that is done all the time.
        if !self.goals.is_empty() {
            return;
        }
        match self.scan {
            Some(_) => self.mark_global(at),
            None => drop(self.global.update_map(at)),
        }
    }

    /// From one place to the next.
    fn leg(&mut self, start: Pose2D, goal: Goal) -> Option<Vec<Pose2D>> {
        let here = Point2D::new(start.x, start.y);
        // Out of a zone first.
        let out = self.way_out(here);
        let begin = out.unwrap_or(here);
        if self.shape.is_some() {
            self.see_corners_afar(start);
            let begin = match out {
                Some(p) => Pose2D::new(p.x, p.y, (p.y - start.y).atan2(p.x - start.x)),
                None => start,
            };
            let mut poses = self
                .poses_with_corners(begin, goal.position, goal.yaw, false)
                .ok()?;
            if out.is_some() {
                poses.insert(0, start);
            }
            if let (Some(last), Some(yaw)) = (poses.last_mut(), goal.yaw) {
                last.yaw = yaw;
            }
            return Some(poses);
        }
        let map = self.global.costmap();
        let mut planner = CostmapPlanner::new(self.config.planner.clone()).ok()?;
        let path = match &self.large {
            None => planner.plan(map, begin, goal.position),
            Some(large) => {
                let routes = large.graph.routes_to(goal.position).ok()?;
                let margin = self.config.inflation.inflation_radius + 2.0 * map.resolution();
                let exits = large.graph.exits(&routes, map, margin);
                let plan = planner.plan_beyond(map, begin, goal.position, &exits);
                plan.map(|(mut path, _, exit)| {
                    if let Some(exit) = exit {
                        path.points
                            .extend(large.graph.beyond(&routes, &exits[exit]));
                    }
                    path
                })
            }
        };
        let mut points = path.ok()?.points;
        if out.is_some() || points.is_empty() {
            points.insert(0, here);
        }
        // Not only to the middle of the cells.
        let cell = map.resolution();
        if let [first, .., last] = points.as_mut_slice() {
            for (p, exact) in [(first, here), (last, goal.position)] {
                if distance(*p, exact) < cell {
                    *p = exact;
                }
            }
        }
        Some(along(&points, start.yaw, goal.yaw))
    }

    /// The path with its corners rounded, as far as there is room. Its ends and the places where it
    /// turns back stay where they are. Fails if it leads through something, or off the map.
    pub fn smoothed(&mut self, path: &[Pose2D]) -> RoboticsResult<Vec<Pose2D>> {
        /// Pull towards where the point was and to the middle of its neighbours.
        const PULL: (f64, f64) = (0.2, 0.3);
        const ROUNDS: usize = 300;
        if path.is_empty() || !path.iter().all(is_finite) {
            return Err(invalid("a path needs poses, and all have to be finite"));
        }
        if self.no_map {
            return Err(invalid("there is no map to smooth the path on"));
        }
        self.look_around(path.first().copied());
        let map = self.global.costmap();
        let free = |p: Point2D| {
            map.cost_at_world(p.x, p.y).is_some_and(|c| {
                c < INSCRIBED_INFLATED_OBSTACLE
                    || (c == NO_INFORMATION && self.config.planner.allow_unknown)
            })
        };
        let was: Vec<Point2D> = path.iter().map(|p| Point2D::new(p.x, p.y)).collect();
        let turns_back = |k: usize| {
            let (a, b, c) = (was[k - 1], was[k], was[k + 1]);
            (b.x - a.x) * (c.x - b.x) + (b.y - a.y) * (c.y - b.y) < 0.0
        };
        let last = was.len() - 1;
        let fixed: Vec<bool> = (0..=last)
            .map(|k| k == 0 || k == last || turns_back(k))
            .collect();
        let mut now = was.clone();
        for _ in 0..ROUNDS {
            let mut most = 0.0_f64;
            for k in (1..last).filter(|&k| !fixed[k]) {
                let (a, p, b) = (now[k - 1], now[k], now[k + 1]);
                let step = |was: f64, a: f64, p: f64, b: f64| {
                    PULL.0 * (was - p) + PULL.1 * (a + b - 2.0 * p)
                };
                let (dx, dy) = (step(was[k].x, a.x, p.x, b.x), step(was[k].y, a.y, p.y, b.y));
                let to = Point2D::new(p.x + dx, p.y + dy);
                if free(to) {
                    now[k] = to;
                    most = most.max(dx.hypot(dy));
                }
            }
            if most < 1e-4 {
                break;
            }
        }
        if let Some(p) = now.iter().find(|p| !free(**p)) {
            return Err(RoboticsError::PlanningError(format!(
                "the path leads through something, or off the map, at ({:.2}, {:.2})",
                p.x, p.y
            )));
        }
        let backward = |k: usize| {
            let (a, b) = (path[k], path[(k + 1).min(last)]);
            (b.x - a.x) * a.yaw.cos() + (b.y - a.y) * a.yaw.sin() < 0.0
        };
        let says_nothing = path[..last].iter().all(|p| p.yaw == 0.0);
        let mut poses = along(&now, path[0].yaw, Some(path[last].yaw));
        for (k, p) in poses[..last].iter_mut().enumerate() {
            if !says_nothing && backward(k) {
                p.yaw = normalize_angle(p.yaw + std::f64::consts::PI);
            }
        }
        Ok(poses)
    }

    /// Drive along `path` to its end and turn to the heading there, in place of any goals. The robot
    /// makes way for what is on the path as far as the controller can, but does not look for another
    /// way: if it gets no farther it gives up, and [`explain`](Self::explain) says where. A path may
    /// cross itself or end where it begins.
    ///
    /// Headings on the way only matter for a robot that is not round, which goes backwards where they
    /// look against the way. Fails, leaving everything as it was, if the path is not on the map.
    pub fn follow_path(&mut self, path: &[Pose2D]) -> RoboticsResult<()> {
        let Some(last) = path.last() else {
            return Err(invalid("the path is empty"));
        };
        if let Some(p) = path
            .iter()
            .find(|p| !is_finite(p) || !self.is_on_map(&Goal::pose(Pose2D::new(p.x, p.y, 0.0))))
        {
            return Err(invalid(&format!(
                "the path leads off the map at ({:.2}, {:.2})",
                p.x, p.y
            )));
        }
        self.set_goal(Goal::pose(*last))?;
        self.orders.given = Some(Given {
            poses: dense(path),
            at: None,
            left: f64::INFINITY,
            last_stretch: false,
            least: None,
        });
        Ok(())
    }

    /// Make this movement, in place of any goals: back up by half a metre with
    /// `Movement::Drive(-0.5)`. The robot stops for what is in the way, also if it stands close to
    /// something already, and gives up if that stays there or if it takes longer than `time` \[s\];
    /// without one it may take as long as it likes. `speed` \[m/s\] is for going straight; without
    /// one it is that of [`recovery_motion`](NavigatorConfig::recovery_motion).
    ///
    /// Afterwards the status is [`Reached`](NavigationStatus::Reached) or
    /// [`Failed`](NavigationStatus::Failed); [`movement`](Self::movement) says more.
    pub fn make_movement(
        &mut self,
        movement: Movement,
        speed: Option<f64>,
        time: Option<f64>,
    ) -> RoboticsResult<()> {
        let usual = self.config.recovery_motion;
        let drive_speed = speed.unwrap_or(usual.drive_speed);
        let config = RecoveryMotionConfig {
            drive_speed,
            // As far as there is room, with enough left to stop.
            look_ahead: BRAKING + 0.5 * drive_speed / STOP_DECEL,
            time_allowance: time.unwrap_or(1e9),
            ..usual
        };
        // Only to see whether it can be made.
        RecoveryMotion::new(config, movement, Pose2D::origin())?;
        self.finish(NavigationStatus::Idle);
        self.begin_goal();
        self.status = NavigationStatus::Recovering(movement);
        self.orders.told = Some(Told {
            movement,
            motion: None,
            config,
            held: 0.0,
        });
        self.orders.moved = Some((MotionStatus::Running(0.0, 0.0), 0.0));
        Ok(())
    }

    /// How the movement of [`make_movement`](Self::make_movement) goes, or how it went, and how
    /// much of it is done: metres, radians or seconds. `None` if there was something else since.
    pub fn movement(&self) -> Option<(MotionStatus, f64)> {
        self.orders.moved
    }

    /// What is left of the path of [`follow_path`](Self::follow_path), empty if it is not on one.
    pub fn path_left(&self) -> &[Pose2D] {
        let given = self.orders.given.as_ref();
        given.map_or(&[], |g| &g.poses[g.at.unwrap_or(0)..])
    }

    pub(super) fn is_moving_as_told(&self) -> bool {
        self.orders.told.is_some()
    }

    pub(super) fn is_following(&self) -> bool {
        self.orders.given.is_some()
    }

    /// Whether the controller drives to the goal itself, not to somewhere on the given path.
    pub(super) fn is_last_stretch(&self) -> bool {
        self.orders.given.as_ref().map_or(true, |g| g.last_stretch)
    }

    /// Finds the robot on the path that it was given. Whether the end of that is near enough
    /// for the robot to be there: one that leads in a circle passes its end at the start.
    pub(super) fn is_on_last_stretch(&mut self, pose: Pose2D) -> bool {
        let tolerance = self.config.goal_tolerance;
        let Some(given) = &mut self.orders.given else {
            return true;
        };
        let away = |k: &usize| between(&given.poses[*k], &pose);
        let nearest = |to: usize, from: usize| {
            (from..to)
                .min_by(|a, b| away(a).total_cmp(&away(b)))
                .unwrap_or(from)
        };
        let count = given.poses.len();
        let at = match given.at {
            None => {
                let least = away(&nearest(count, 0));
                let first = (0..count).find(|k| away(k) <= least + BEGINS).unwrap_or(0);
                // On from there to where it is nearest.
                let near = (ALONG / SPACING) as usize;
                let on = (first..count.min(first + near)).take_while(|k| away(k) <= least + BEGINS);
                on.min_by(|a, b| away(a).total_cmp(&away(b)))
                    .unwrap_or(first)
            }
            Some(at) => {
                let mut way = 0.0;
                let mut to = at + 1;
                while to < count && way < ALONG {
                    way += between(&given.poses[to - 1], &given.poses[to]);
                    to += 1;
                }
                nearest(to, at)
            }
        };
        if given.at != Some(at) {
            given.at = Some(at);
            let rest = given.poses[at..].windows(2);
            given.left = rest.map(|w| between(&w[0], &w[1])).sum();
        }
        given.left <= tolerance.max(0.5)
    }

    /// Give the controller the next stretch of the path.
    pub(super) fn follow_given(&mut self, pose: Pose2D) -> bool {
        self.is_on_last_stretch(pose);
        let fastest = self.config.controller.vx_max;
        let Some(given) = &mut self.orders.given else {
            return false;
        };
        let most = NEXT.0.max(NEXT.1 * fastest);
        let at = given.at.unwrap_or(0).min(given.poses.len() - 1);
        let rest = &given.poses[at..];
        let mut way = 0.0;
        let mut to = 1;
        while to < rest.len() && way < most {
            way += between(&rest[to - 1], &rest[to]);
            to += 1;
        }
        given.last_stretch = to == rest.len();
        let (near, rest) = (rest[..to].to_vec(), rest.to_vec());
        let (points, whole) = self.along_given(&near, &rest, pose);
        if let Some(given) = &mut self.orders.given {
            given.last_stretch |= whole;
        }
        self.path = points;
        if let [only] = self.path[..] {
            // Two are needed for a path.
            self.path.insert(0, Point2D::new(pose.x, pose.y));
            if distance(self.path[0], only) < 1e-6 {
                self.path[0].x -= 1e-3;
            }
        }
        self.follow_stretch();
        true
    }

    /// Whether it still gets on along the path. To and fro in front of something does not count.
    pub(super) fn gets_on(&mut self, pose: Pose2D, time: f64) -> bool {
        let time = time - self.slowed;
        let waits = self.holding.is_some() && self.held_for < LONGEST_WAIT;
        let (enough, patience) = (self.config.progress_radius, self.config.progress_time);
        let Some(given) = &mut self.orders.given else {
            return true;
        };
        let to_path = between(&given.poses[given.at.unwrap_or(0)], &pose);
        let left = given.left + to_path;
        match given.least {
            Some((least, since)) if !waits && left > least - enough => time - since <= patience,
            _ => {
                given.least = Some((left, time));
                true
            }
        }
    }

    /// It gets no farther.
    pub(super) fn give_up_path(&mut self, pose: Pose2D) {
        let map = self.local.costmap();
        let blocked = |p: &&Point2D| {
            let cost = map.cost_at_world(p.x, p.y);
            cost.is_some_and(|c| c >= INSCRIBED_INFLATED_OBSTACLE && c != NO_INFORMATION)
        };
        let here = Point2D::new(pose.x, pose.y);
        let at = self.path.iter().find(blocked).map(|&p| self.hit_near(p));
        self.finish(NavigationStatus::Failed);
        self.orders.held_back = at.map(|p| (p, distance(p, here)));
    }

    /// What was seen nearest to `p`, or `p` itself.
    fn hit_near(&self, p: Point2D) -> Point2D {
        let hits = self.scan.iter().flat_map(|s| &s.hits);
        let nearest = hits.min_by(|a, b| distance(**a, p).total_cmp(&distance(**b, p)));
        let near = self.reach() + 0.1;
        nearest
            .copied()
            .filter(|&h| distance(h, p) < near)
            .unwrap_or(p)
    }

    pub(super) fn held_back_at(&self) -> Option<(Reason, Vec<Fix>)> {
        let (at, distance) = self.orders.held_back?;
        Some((
            Reason::HeldBack { at, distance },
            vec![Fix::Clear(vec![at])],
        ))
    }

    /// The command for the movement that it was told to make.
    pub(super) fn move_as_told(&mut self, state: &RobotState) -> (f64, f64) {
        let (pose, dt) = (state.pose, self.period());
        let Some(told) = &mut self.orders.told else {
            return (0.0, 0.0);
        };
        let movement = told.movement;
        let motion = told.motion.take();
        let motion = motion.or_else(|| match movement {
            Movement::Retrace(length) => {
                let trail = self.trail.make_contiguous();
                RecoveryMotion::retrace(told.config, length, trail, pose).ok()
            }
            _ => RecoveryMotion::new(told.config, movement, pose).ok(),
        });
        // Making it again with the same numbers cannot fail.
        let Some(mut motion) = motion else {
            self.finish(NavigationStatus::Failed);
            return (0.0, 0.0);
        };
        let before = self.orders.moved.map(|m| m.0);
        let mut status = self.step_motion(movement, &mut motion, pose);
        let still = |c: (f64, f64)| c.0.abs() < STILL.0 && c.1.abs() < STILL.1;
        let held = matches!(before, Some(MotionStatus::Running(v, w)) if !still((v, w)));
        let held = held && still(self.last) && still((state.linear, state.angular));
        let blocked = status == MotionStatus::Blocked;
        if let Some(told) = &mut self.orders.told {
            told.held = if held || blocked { told.held + dt } else { 0.0 };
            // Somebody in the way may go on.
            if blocked && told.held <= PATIENCE {
                status = MotionStatus::Running(0.0, 0.0);
            } else if told.held > PATIENCE && matches!(status, MotionStatus::Running(..)) {
                status = MotionStatus::Blocked;
            }
        }
        let done = motion.done(pose);
        self.orders.moved = Some((status, done));
        match status {
            MotionStatus::Running(v, w) => {
                self.status = NavigationStatus::Recovering(movement);
                let command = match movement {
                    Movement::Drive(length) => {
                        // Within what the base can do, and not past the end.
                        let coming: f64 = self.pending.iter().map(|c| c.0.abs() * dt).sum();
                        let left = (length.abs() - done - coming).max(0.0);
                        let most = (2.0 * STOP_DECEL * left).sqrt().max(CREEP);
                        let step = self.config.controller.ax_max * dt;
                        let wanted = v.clamp(-most, most);
                        (wanted.clamp(self.last.0 - step, self.last.0 + step), w)
                    }
                    _ => (v, w),
                };
                if let Some(told) = &mut self.orders.told {
                    told.motion = Some(motion);
                }
                command
            }
            MotionStatus::Finished => {
                self.finish(NavigationStatus::Reached);
                (0.0, 0.0)
            }
            MotionStatus::Blocked | MotionStatus::TimedOut => {
                self.finish(NavigationStatus::Failed);
                if status == MotionStatus::Blocked {
                    let ahead = match movement {
                        Movement::Drive(length) => length.signum() * self.reach(),
                        Movement::Retrace(_) => -self.reach(),
                        _ => 0.0,
                    };
                    let (sin, cos) = pose.yaw.sin_cos();
                    let ahead = Point2D::new(pose.x + ahead * cos, pose.y + ahead * sin);
                    let hits = self.scan.iter().flat_map(|s| &s.hits);
                    let hit =
                        hits.min_by(|a, b| distance(**a, ahead).total_cmp(&distance(**b, ahead)));
                    let here = Point2D::new(pose.x, pose.y);
                    self.orders.held_back = hit.map(|&h| (h, distance(h, here)));
                }
                (0.0, 0.0)
            }
        }
    }
}
