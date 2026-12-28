//! What happened in a drive, step by step, to go back and forth in.

use std::io::Cursor;

use rust_robotics::navigation::explain::{Explanation, Fix, Reason};
use rust_robotics::navigation::record::Replay;
use rust_robotics::navigation::zones::Zones;
use rust_robotics::navigation::{
    Footprint, Goal, NavigationStatus, NavigationUpdate, Navigator, NavigatorConfig, OccupancyMap,
    RobotState,
};
use rust_robotics_core::{Point2D, Pose2D, RoboticsResult};

use super::world::{Case, World};

/// Asking for reasons can take half a second, so that is done when the status
/// changes, when the robot stayed in one place for as long as this \[s\], and
/// at the end; and after a bad answer not before this has passed again.
const ASK_AGAIN: f64 = 5.0;
/// The wait doubles while the answer stays the same, up to this \[s\].
const LONGEST_WAIT: f64 = 40.0;
/// One place is all within this distance \[m\].
const NOWHERE: f64 = 0.3;

pub struct Frame {
    pub state: RobotState,
    /// The last pose that was a number.
    pub pose: Option<Pose2D>,
    pub status: NavigationStatus,
    /// The command, as it was recorded.
    pub sent: (f64, f64),
    pub path: usize,
    pub scan: usize,
    pub goals: usize,
    pub zones: usize,
    pub recoveries: usize,
}

pub struct Map {
    pub width: usize,
    pub height: usize,
    pub resolution: f64,
    pub origin: Point2D,
    pub cells: Vec<i8>,
}

impl Map {
    fn of(map: &OccupancyMap<'_>) -> Self {
        Self {
            width: map.width,
            height: map.height,
            resolution: map.resolution,
            origin: map.origin,
            cells: map.cells.to_vec(),
        }
    }
}

enum Source {
    Made(Box<World>),
    File(Box<Replay<Cursor<Vec<u8>>>>),
}

pub struct Timeline {
    source: Option<Source>,
    /// For drives made here.
    pub case: Option<Case>,
    pub map: Map,
    pub radius: f64,
    /// Of a robot that is not round.
    pub corners: Vec<Point2D>,
    pub frames: Vec<Frame>,
    /// The first of each is empty.
    pub paths: Vec<Vec<[f32; 2]>>,
    /// Points hit, in map coordinates by the pose that came with them.
    pub scans: Vec<Vec<[f32; 2]>>,
    pub goals: Vec<Vec<Goal>>,
    pub zones: Vec<Zones>,
    pub top_speed: f64,
    /// What [`Navigator::explain`] said after a frame.
    pub answers: Vec<(usize, Explanation)>,
    /// Frames with another command than was recorded.
    pub differ: usize,
    /// The most that they differ \[m/s\], \[rad/s\].
    pub off: (f64, f64),
    /// What ended the file before its end.
    pub error: Option<String>,
    last_scan: (f64, Pose2D),
    /// Where and when it last got somewhere.
    moved: (Point2D, f64),
    /// When it was last asked, and how long to wait after that.
    asked: (f64, f64),
}

impl Timeline {
    pub fn made(case: Case) -> RoboticsResult<Self> {
        let world = World::new(case.clone())?;
        let map = Map::of(&world.map());
        let shape = shape(world.navigator.config());
        let mut timeline = Self::new(Source::Made(Box::new(world)), map, shape);
        timeline.case = Some(case);
        Ok(timeline)
    }

    pub fn open(bytes: Vec<u8>) -> RoboticsResult<Self> {
        let replay = Replay::new(Cursor::new(bytes))?;
        let map = Map::of(&replay.map());
        let shape = shape(replay.navigator().config());
        Ok(Self::new(Source::File(Box::new(replay)), map, shape))
    }

    fn new(source: Source, map: Map, (radius, corners): (f64, Vec<Point2D>)) -> Self {
        Self {
            source: Some(source),
            case: None,
            map,
            radius,
            corners,
            frames: vec![],
            paths: vec![vec![]],
            scans: vec![vec![]],
            goals: vec![vec![]],
            zones: vec![Zones::new()],
            top_speed: 0.0,
            answers: vec![],
            differ: 0,
            off: (0.0, 0.0),
            error: None,
            last_scan: (f64::NAN, Pose2D::new(0.0, 0.0, 0.0)),
            moved: (Point2D::new(f64::NAN, f64::NAN), 0.0),
            asked: (f64::NEG_INFINITY, 0.0),
        }
    }

    /// All steps are in.
    pub fn complete(&self) -> bool {
        self.source.is_none()
    }

    /// Take in the next step. False if there is none.
    pub fn advance(&mut self) -> bool {
        let Some(mut source) = self.source.take() else {
            return false;
        };
        let step = match &mut source {
            Source::Made(world) => world.step().map(|(state, update)| {
                let sent = (update.linear, update.angular);
                (state, update, sent, true)
            }),
            Source::File(replay) => match replay.step() {
                Ok(step) => step.map(|s| (s.state, s.update, s.recorded, s.same)),
                Err(e) => {
                    self.error = Some(e.to_string());
                    None
                }
            },
        };
        let navigator = match &source {
            Source::Made(world) => &world.navigator,
            Source::File(replay) => replay.navigator(),
        };
        let Some((state, update, recorded, same)) = step else {
            self.ask(navigator);
            return false;
        };
        self.push(navigator, state, update, recorded, same);
        self.source = Some(source);
        true
    }

    fn push(
        &mut self,
        navigator: &Navigator,
        state: RobotState,
        update: NavigationUpdate,
        recorded: (f64, f64),
        same: bool,
    ) {
        let small = |p: &Point2D| [p.x as f32, p.y as f32];
        let path = navigator.path();
        let kept = self.paths.last().is_some_and(|last| {
            last.len() == path.len() && last.iter().zip(path).all(|(a, b)| *a == small(b))
        });
        if !kept {
            self.paths.push(path.iter().map(small).collect());
        }
        if let Some(scan) = navigator.last_scan() {
            let s = scan.sensor;
            if self.last_scan != (scan.time, s) {
                self.last_scan = (scan.time, s);
                let (sin, cos) = s.yaw.sin_cos();
                let place = |p: &Point2D| {
                    let (x, y) = (cos * p.x - sin * p.y, sin * p.x + cos * p.y);
                    small(&Point2D::new(s.x + x, s.y + y))
                };
                let points = scan.hits.iter().map(place);
                self.scans
                    .push(points.filter(|p| p.iter().all(|v| v.is_finite())).collect());
            }
        }
        // They are gone after the end, and still of interest.
        let goals: Vec<Goal> = navigator.goals().copied().collect();
        if !goals.is_empty() && self.goals.last() != Some(&goals) {
            self.goals.push(goals);
        }
        if self.zones.last() != Some(navigator.zones()) {
            self.zones.push(navigator.zones().clone());
        }
        self.top_speed = navigator.config().controller.vx_max;
        let p = state.pose;
        let known = [p.x, p.y, p.yaw].iter().all(|v| v.is_finite());
        let before = self.frames.last();
        let changed = before.map_or(true, |f| kind(f.status) != kind(update.status));
        let pose = known.then_some(p).or(before.and_then(|f| f.pose));
        self.differ += usize::from(!same);
        self.off.0 = self.off.0.max((update.linear - recorded.0).abs());
        self.off.1 = self.off.1.max((update.angular - recorded.1).abs());
        self.frames.push(Frame {
            state,
            pose,
            status: update.status,
            sent: recorded,
            path: self.paths.len() - 1,
            scan: self.scans.len() - 1,
            goals: self.goals.len() - 1,
            zones: self.zones.len() - 1,
            recoveries: navigator.recoveries(),
        });

        let away = (p.x - self.moved.0.x).hypot(p.y - self.moved.0.y);
        let going = away.is_nan() || away > NOWHERE;
        if going {
            self.moved = (Point2D::new(p.x, p.y), state.time);
        }
        let was_wrong = self
            .answers
            .last()
            .is_some_and(|a| !a.1.problems.is_empty());
        let stuck = state.time - self.moved.1 >= ASK_AGAIN;
        let news = changed || stuck || (going && was_wrong);
        if news && self.frames.len() > 1 && state.time - self.asked.0 >= self.asked.1 {
            self.ask(navigator);
        }
    }

    fn ask(&mut self, navigator: &Navigator) {
        let Some(frame) = self.frames.last() else {
            return;
        };
        let answer = navigator.explain();
        let reason = |a: &Explanation| {
            let first = a.problems.first();
            first.map(|p| std::mem::discriminant(&p.reason))
        };
        let before = self.answers.last().map(|(_, a)| a);
        let wait = match reason(&answer) {
            None => 0.0,
            now if now == before.and_then(reason) => (2.0 * self.asked.1).min(LONGEST_WAIT),
            _ => ASK_AGAIN,
        };
        self.asked = (frame.state.time, wait);
        // Good news is news only after bad.
        if before.map_or(!answer.problems.is_empty(), |b| *b != answer) {
            self.answers.push((self.frames.len() - 1, answer));
        }
    }

    /// The last answer up to this frame, if something was wrong.
    pub fn answer(&self, frame: usize) -> Option<(usize, &Explanation)> {
        let n = self.answers.partition_point(|(k, _)| *k <= frame);
        let (at, answer) = self.answers.get(n.checked_sub(1)?)?;
        (!answer.problems.is_empty()).then_some((*at, answer))
    }

    /// Since the start \[s\].
    pub fn time(&self, frame: usize) -> f64 {
        match (self.frames.first(), self.frames.get(frame)) {
            (Some(a), Some(b)) => b.state.time - a.state.time,
            _ => 0.0,
        }
    }

    /// The last frame up to this time \[s\].
    pub fn frame_at(&self, time: f64) -> usize {
        let Some(first) = self.frames.first() else {
            return 0;
        };
        let after = |f: &Frame| f.state.time - first.state.time <= time + 1e-6;
        self.frames.partition_point(after).saturating_sub(1)
    }
}

/// To draw and compare.
pub fn kind(status: NavigationStatus) -> &'static str {
    match status {
        NavigationStatus::Idle => "no goal",
        NavigationStatus::WaitingForSensors => "waiting for sensors",
        NavigationStatus::Driving => "driving",
        NavigationStatus::Turning => "turning at the goal",
        NavigationStatus::Recovering(_) => "recovering",
        NavigationStatus::Reached => "reached",
        NavigationStatus::Failed => "gave up",
    }
}

/// Radius and corners of the robot.
fn shape(config: &NavigatorConfig) -> (f64, Vec<Point2D>) {
    let corners = match &config.footprint {
        Some(Footprint::Polygon(corners)) => corners.clone(),
        _ => vec![],
    };
    (config.robot_radius, corners)
}

/// Where it is wrong, and where something would help.
pub fn places(answer: &Explanation) -> (Vec<Point2D>, Vec<Point2D>) {
    let (mut wrong, mut better) = (vec![], vec![]);
    for problem in &answer.problems {
        match &problem.reason {
            Reason::RobotBlocked { at, .. }
            | Reason::GoalBlocked { at, .. }
            | Reason::GoalEnclosed { at, .. }
            | Reason::TooNarrow { at, .. }
            | Reason::CornerBlocked { at, .. }
            | Reason::HeadingBlocked { at, .. }
            | Reason::NoRoomToTurn { at, .. }
            | Reason::HeldBack { at, .. } => wrong.push(*at),
            _ => {}
        }
        for fix in &problem.fixes {
            match fix {
                Fix::MoveRobot(p) | Fix::MoveGoal(p) => better.push(*p),
                Fix::Clear(places) | Fix::OpenZones(places) => better.extend(places),
                Fix::MoveEstimate { pose, .. } => better.push(Point2D::new(pose.x, pose.y)),
                _ => {}
            }
        }
    }
    (wrong, better)
}
