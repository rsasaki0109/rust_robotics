//! A recorded drive in 3D, to go back and forth in.

use std::io::Cursor;

use rust_robotics::navigation::terrain::record::{TerrainRecorder, TerrainReplay};
use rust_robotics::navigation::terrain::{
    SurfaceMap, TerrainConfig, TerrainExplanation, TerrainGoal, TerrainNavigator, TerrainState,
};
use rust_robotics::navigation::{NavigationStatus, NavigationUpdate};
use rust_robotics_core::Point3D;

use super::building::{self, Solid, Trip};

/// The way of the example \[m\].
pub const FROM: [f64; 3] = [22.8, 8.0, 0.0];
pub const TO: [f64; 3] = [6.5, 10.0, building::STOREY];
/// So often it is asked why the robot gave up. That can take a while.
const ASKED: usize = 5;

pub struct Frame {
    pub state: TerrainState,
    pub status: NavigationStatus,
    /// The command, as it was recorded.
    pub sent: (f64, f64),
    /// Which of the ways, goals and scans.
    pub way: usize,
    pub goal: usize,
    pub seen: usize,
    pub detours: usize,
}

enum Source {
    File(Box<TerrainReplay<Cursor<Vec<u8>>>>),
    Made(Box<Made>),
}

/// Both ramps turn out to be shut.
struct Made {
    navigator: TerrainRecorder<std::io::Sink>,
    trip: Trip,
    known: Vec<Solid>,
}

pub fn boards() -> Vec<Solid> {
    let board = |[low, high]: [f64; 2]| {
        let x = building::EDGE + 11.5;
        Solid::block([x, low, 0.0], [x + 0.4, high, 1.8])
    };
    building::RAMPS.map(board).to_vec()
}

pub struct Recorded {
    source: Source,
    complete: bool,
    pub frames: Vec<Frame>,
    /// The first of each is empty.
    pub ways: Vec<Vec<Point3D>>,
    pub goals: Vec<Option<Point3D>>,
    pub seen: Vec<Vec<Point3D>>,
    /// What was said after which frame.
    pub answers: Vec<(usize, TerrainExplanation)>,
    asks: bool,
    /// Frames with another command than was recorded.
    pub differ: usize,
    /// The most that they differ \[m/s\], \[rad/s\].
    pub off: (f64, f64),
    /// What ended the file before its end.
    pub error: Option<String>,
    /// Time in the drive, between frames too \[s\].
    pub clock: f64,
    pub cursor: usize,
    pub speed: f64,
}

impl Recorded {
    pub fn open(bytes: Vec<u8>) -> Result<Self, String> {
        let replay = TerrainReplay::new(Cursor::new(bytes)).map_err(|e| e.to_string())?;
        Ok(Self::new(Source::File(Box::new(replay))))
    }

    /// One that is driven here.
    pub fn made(points: Vec<Point3D>) -> Result<Self, String> {
        let make = || {
            let mut navigator = TerrainNavigator::new(TerrainConfig::default(), points)?;
            navigator.set_goal(TerrainGoal::position(TO[0], TO[1], TO[2]))?;
            Ok(Made {
                navigator: TerrainRecorder::off(navigator),
                trip: Trip::from(Point3D::new(FROM[0], FROM[1], FROM[2])),
                known: building::building(),
            })
        };
        let made: rust_robotics_core::RoboticsResult<Made> = make();
        let made = made.map_err(|e| e.to_string())?;
        Ok(Self::new(Source::Made(Box::new(made))))
    }

    fn new(source: Source) -> Self {
        Self {
            source,
            complete: false,
            frames: vec![],
            ways: vec![vec![]],
            goals: vec![None],
            seen: vec![vec![]],
            answers: vec![],
            asks: false,
            differ: 0,
            off: (0.0, 0.0),
            error: None,
            clock: 0.0,
            cursor: 0,
            speed: 5.0,
        }
    }

    fn navigator(&self) -> &TerrainNavigator {
        match &self.source {
            Source::File(replay) => replay.navigator(),
            Source::Made(made) => &made.navigator,
        }
    }

    pub fn map(&self) -> &SurfaceMap {
        self.navigator().map()
    }

    /// All steps are in.
    pub fn complete(&self) -> bool {
        self.complete && !self.asks
    }

    /// The robot gave up just now, or nothing comes any more, and nobody has asked why.
    pub fn asks_why(&self) -> bool {
        self.asks
    }

    /// Take in the next step. False if there is none, or if it is to ask before.
    pub fn advance(&mut self) -> bool {
        if self.complete || self.asks {
            return false;
        }
        let next = match &mut self.source {
            Source::File(replay) => match replay.step() {
                Ok(step) => step.map(|s| (s.state, s.update, s.recorded, s.same)),
                Err(e) => {
                    self.error = Some(e.to_string());
                    None
                }
            },
            Source::Made(made) => {
                let Made {
                    navigator,
                    trip,
                    known,
                } = &mut **made;
                match trip.step(known, navigator, |_| boards()) {
                    Ok(step) => step.map(|s| {
                        let state = TerrainState {
                            position: s.position,
                            yaw: s.yaw,
                            linear: s.speed,
                            angular: 0.0,
                            time: s.time,
                        };
                        let update = NavigationUpdate {
                            linear: s.sent.0,
                            angular: s.sent.1,
                            status: s.status,
                            planned: false,
                        };
                        (state, update, s.sent, true)
                    }),
                    Err(e) => {
                        self.error = Some(e);
                        None
                    }
                }
            }
        };
        let Some((state, update, sent, same)) = next else {
            self.complete = true;
            // Where it broke off, on the way.
            let last = self.frames.last().map(|f| f.status);
            let fine = [
                None,
                Some(NavigationStatus::Idle),
                Some(NavigationStatus::Reached),
            ];
            self.asks = !fine.contains(&last) && !self.asked_here();
            return false;
        };
        let status = update.status;
        self.differ += usize::from(!same);
        self.off.0 = self.off.0.max((update.linear - sent.0).abs());
        self.off.1 = self.off.1.max((update.angular - sent.1).abs());
        let navigator = self.navigator();
        let (way, seen) = (navigator.way(), navigator.obstacles());
        let (goal, detours) = (navigator.goal(), navigator.detours());
        // After giving up the last one is still of interest.
        if !way.is_empty() && self.ways[self.ways.len() - 1] != way {
            self.ways.push(way);
        }
        if self.seen[self.seen.len() - 1] != seen {
            self.seen.push(seen);
        }
        let goal = goal.map(|g| g.position);
        if goal.is_some() && self.goals[self.goals.len() - 1] != goal {
            self.goals.push(goal);
        }
        let before = self.frames.last().map(|f| f.status);
        self.frames.push(Frame {
            state,
            status,
            sent,
            way: self.ways.len() - 1,
            goal: self.goals.len() - 1,
            seen: self.seen.len() - 1,
            detours,
        });
        let failed = status == NavigationStatus::Failed && before != Some(status);
        self.asks = failed && self.answers.len() < ASKED;
        !self.asks
    }

    fn asked_here(&self) -> bool {
        let last = self.frames.len().saturating_sub(1);
        self.answers.last().is_some_and(|a| a.0 == last)
    }

    /// This can take seconds.
    pub fn ask(&mut self) {
        self.asks = false;
        let answer = self.navigator().explain();
        self.answers
            .push((self.frames.len().saturating_sub(1), answer));
    }

    pub fn frame(&self) -> Option<&Frame> {
        self.frames.get(self.cursor)
    }

    /// Seconds from the beginning.
    pub fn time(&self, frame: usize) -> f64 {
        let at = |k: usize| self.frames.get(k).map_or(0.0, |f| f.state.time);
        at(frame) - at(0)
    }

    pub fn frame_at(&self, time: f64) -> usize {
        let from = self.frames.first().map_or(0.0, |f| f.state.time);
        let after = |f: &Frame| f.state.time - from <= time;
        self.frames.partition_point(after).saturating_sub(1)
    }

    pub fn last(&self) -> usize {
        self.frames.len().saturating_sub(1)
    }

    /// The robot went on after that, or not: what was said while it stood there.
    pub fn answer(&self) -> Option<&TerrainExplanation> {
        let status = self.frame()?.status;
        let at = self
            .answers
            .iter()
            .rev()
            .find(|(at, _)| *at <= self.cursor)?;
        let still = at.0 == self.cursor || self.frames[at.0].status == status;
        still.then_some(&at.1)
    }

    /// Goes on with the playback. False at the end.
    pub fn play(&mut self, dt: f64) -> bool {
        self.clock = (self.clock + dt * self.speed).min(self.time(self.last()));
        self.cursor = self.frame_at(self.clock);
        self.cursor < self.last() || !self.complete()
    }
}
