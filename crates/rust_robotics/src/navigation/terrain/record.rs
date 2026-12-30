//! Drives in 3D to look at again: a [`TerrainRecorder`] writes down what a
//! [`TerrainNavigator`] gets, and a [`TerrainReplay`] gives it to another one, which
//! does the same again, bit for bit, and can be asked why.
//!
//! ```
//! # use rust_robotics::navigation::terrain::{*, record::*};
//! # use rust_robotics::prelude::*;
//! # fn main() -> RoboticsResult<()> {
//! # let points = (0..200 * 60).map(|i| Point3D::new(0.05 * (i % 200) as f64, 0.05 * (i / 200) as f64, 0.0));
//! # let state = TerrainState { position: Point3D::new(1.0, 1.5, 0.0), yaw: 0.0, linear: 0.0, angular: 0.0, time: 0.0 };
//! let navigator = TerrainNavigator::new(TerrainConfig::default(), points)?;
//! let mut file = Vec::new(); // or a std::fs::File, best in a BufWriter
//! let mut navigator = TerrainRecorder::new(navigator, &mut file)?;
//! navigator.set_goal(TerrainGoal::position(8.0, 1.5, 0.0))?;
//! navigator.update(&state); // and so on, as with a TerrainNavigator
//! drop(navigator);
//!
//! let mut replay = TerrainReplay::new(&file[..])?;
//! while let Some(step) = replay.step()? {
//!     assert!(step.same);
//! }
//! println!("{}", replay.navigator().explain()); // No scan has come yet.
//! # Ok(())
//! # }
//! ```
//!
//! The ground of the map goes into the recording, but not the points that it was
//! found in. Of a 3D scan only that is kept which the robot goes by: in each of 360
//! directions the nearest obstacle, or the furthest ground. So the other points
//! cannot be looked at again.
//!
//! The same holds for the same build of this library on the same kind of
//! computer; others may round differently, which `same` tells.

use std::io::{self, Read, Write};
use std::ops::Deref;

use super::super::record::{broken, checksum, Code, Outcome, Tee};
use super::*;

const MAGIC: &[u8; 8] = b"RRNAV3D\x01";

/// Whether a file that begins with this is a recorded drive in 3D, of whatever version.
pub fn is_terrain(file: &[u8]) -> bool {
    file.starts_with(&MAGIC[..7])
}

/// A [`TerrainNavigator`] that writes down what it gets. Read from it as from a
/// `TerrainNavigator`.
///
/// After the map, a drive takes up to 10 bytes for each of the 360 directions of a
/// scan, however many points that has, and 80 for each update: at most 70 MB an hour
/// for 5 scans and 20 updates a second.
#[derive(Debug)]
pub struct TerrainRecorder<W: Write> {
    navigator: TerrainNavigator,
    /// `None` once it has failed.
    sink: Option<W>,
    error: Option<io::Error>,
}

impl<W: Write> TerrainRecorder<W> {
    /// Fails if it is on its way to a goal, or if nothing can be written.
    pub fn new(mut navigator: TerrainNavigator, mut sink: W) -> RoboticsResult<Self> {
        if navigator.goal.is_some() {
            return Err(invalid("a recording cannot begin on the way to a goal"));
        }
        let mut head = Vec::new();
        let config = &navigator.config.navigator;
        config.corners().to_vec().put(&mut head);
        config.put(&mut head);
        checksum(&head).put(&mut head);
        let mut write = || {
            sink.write_all(MAGIC)?;
            sink.write_all(&head)?;
            navigator.map.save(&mut sink)
        };
        write().map_err(RoboticsError::IoError)?;
        navigator.tape = Tape::Keep(vec![]);
        Ok(Self {
            navigator,
            sink: Some(sink),
            error: None,
        })
    }

    /// Only passes everything on, for programs that record on demand.
    pub fn off(navigator: TerrainNavigator) -> Self {
        Self {
            navigator,
            sink: None,
            error: None,
        }
    }

    /// See [`TerrainNavigator::set_goal`].
    pub fn set_goal(&mut self, goal: TerrainGoal) -> RoboticsResult<()> {
        self.navigator.set_goal(goal)?;
        self.write(&Event::Goal(goal));
        Ok(())
    }

    /// See [`TerrainNavigator::cancel`].
    pub fn cancel(&mut self) {
        self.navigator.cancel();
        self.write(&Event::Cancel);
    }

    /// See [`TerrainNavigator::set_ground`].
    pub fn set_ground(&mut self, ground: SurfaceConfig) -> RoboticsResult<()> {
        self.navigator.set_ground(ground)?;
        self.write(&Event::Ground(ground));
        Ok(())
    }

    /// See [`TerrainNavigator::observe_points`].
    pub fn observe_points(&mut self, scan: &PointScan) {
        self.navigator.observe_points(scan);
        for sight in self.seen() {
            self.write(&Event::Seen(sight));
        }
    }

    /// See [`TerrainNavigator::update`].
    pub fn update(&mut self, state: &TerrainState) -> NavigationUpdate {
        let update = self.navigator.update(state);
        // On ground that it went on to; the replay needs that before.
        for sight in self.seen() {
            self.write(&Event::Next(sight));
        }
        self.write(&Event::Update(*state, Outcome::of(&update)));
        update
    }

    /// Pass on what the sink holds back, as before looking at a file.
    pub fn flush(&mut self) {
        if let Some(Err(e)) = self.sink.as_mut().map(Write::flush) {
            self.fail(e);
        }
    }

    /// What kept it from writing on. The robot goes on driving then.
    pub fn error(&self) -> Option<&io::Error> {
        self.error.as_ref()
    }

    fn seen(&mut self) -> Vec<Sight> {
        match &mut self.navigator.tape {
            Tape::Keep(all) => std::mem::take(all),
            _ => vec![],
        }
    }

    fn write(&mut self, event: &Event) {
        let Some(sink) = &mut self.sink else { return };
        let mut bytes = Vec::new();
        event.put(&mut bytes);
        if let Err(e) = sink.write_all(&bytes) {
            self.fail(e);
        }
    }

    fn fail(&mut self, error: io::Error) {
        (self.sink, self.error) = (None, Some(error));
        self.navigator.tape = Tape::Off;
    }
}

impl<W: Write> Deref for TerrainRecorder<W> {
    type Target = TerrainNavigator;

    fn deref(&self) -> &TerrainNavigator {
        &self.navigator
    }
}

/// One call of [`TerrainNavigator::update`] in a [`TerrainReplay`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerrainReplayStep {
    pub state: TerrainState,
    pub update: NavigationUpdate,
    /// The command that was sent when it was recorded \[m/s\], \[rad/s\].
    pub recorded: (f64, f64),
    /// Command and status are what they were, bit for bit.
    pub same: bool,
}

/// Goes through what a [`TerrainRecorder`] has written.
#[derive(Debug)]
pub struct TerrainReplay<R: Read> {
    navigator: TerrainNavigator,
    source: R,
}

impl<R: Read> TerrainReplay<R> {
    /// Fails if this is not a recording of this version, or `source` cannot be
    /// read. Reads little at once: give it a `BufReader`.
    pub fn new(mut source: R) -> RoboticsResult<Self> {
        let mut magic = [0; 8];
        source
            .read_exact(&mut magic)
            .map_err(RoboticsError::IoError)?;
        if &magic != MAGIC {
            return Err(invalid(
                "not a recording of a drive in 3D, or of another version",
            ));
        }
        let head = |source: &mut R| -> io::Result<_> {
            // Also as it was read, for the checksum.
            let mut read = Vec::new();
            let corners: Vec<Point2D> = Code::get(&mut Tee(source, &mut read))?;
            let mut config = NavigatorConfig::get(&mut Tee(source, &mut read))?;
            if u64::get(source)? != checksum(&read) {
                return Err(broken());
            }
            if !corners.is_empty() {
                config.footprint = Some(Footprint::polygon(corners).map_err(|_| broken())?);
            }
            Ok(config)
        };
        let navigator = head(&mut source).map_err(RoboticsError::IoError)?;
        let map = SurfaceMap::load(&mut source)?;
        let mut navigator = TerrainNavigator::on(navigator, map)?;
        navigator.tape = Tape::Give(VecDeque::new());
        Ok(Self { navigator, source })
    }

    /// Go on to the next update. `None` at the end, or where the recording
    /// breaks off.
    pub fn step(&mut self) -> RoboticsResult<Option<TerrainReplayStep>> {
        loop {
            let event = match Event::get(&mut self.source) {
                Ok(event) => event,
                Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => return Ok(None),
                Err(e) => return Err(RoboticsError::IoError(e)),
            };
            match event {
                Event::Goal(goal) => self.navigator.set_goal(goal)?,
                Event::Cancel => self.navigator.cancel(),
                Event::Ground(ground) => self.navigator.set_ground(ground)?,
                Event::Seen(sight) => self.navigator.see(sight),
                Event::Next(sight) => {
                    if let Tape::Give(all) = &mut self.navigator.tape {
                        all.push_back(sight);
                    }
                }
                Event::Update(state, recorded) => {
                    let update = self.navigator.update(&state);
                    if let Tape::Give(all) = &mut self.navigator.tape {
                        all.clear();
                    }
                    return Ok(Some(TerrainReplayStep {
                        state,
                        update,
                        recorded: (recorded.linear, recorded.angular),
                        same: Outcome::of(&update).bits() == recorded.bits(),
                    }));
                }
            }
        }
    }

    /// As it is after the last step.
    pub fn navigator(&self) -> &TerrainNavigator {
        &self.navigator
    }
}

enum Event {
    Goal(TerrainGoal),
    Cancel,
    Seen(Sight),
    Update(TerrainState, Outcome),
    Ground(SurfaceConfig),
    Next(Sight),
}

impl Code for Sight {
    fn put(&self, to: &mut Vec<u8>) {
        self.sensor.put(to);
        self.time.put(to);
        // One for each direction at most.
        (self.hits.len() as u16).put(to);
        (self.misses.len() as u16).put(to);
        for ([x, y], z) in &self.hits {
            ((*x, *y), *z).put(to);
        }
        for [x, y] in &self.misses {
            (*x, *y).put(to);
        }
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        let (sensor, time) = Code::get(from)?;
        let (hits, misses) = <(u16, u16)>::get(from)?;
        let hit = |_| {
            let ((x, y), z) = Code::get(from)?;
            Ok(([x, y], z))
        };
        let hits = (0..hits).map(hit).collect::<io::Result<_>>()?;
        let miss = |_| Code::get(from).map(|(x, y)| [x, y]);
        let misses = (0..misses).map(miss).collect::<io::Result<_>>()?;
        Ok(Self {
            sensor,
            time,
            hits,
            misses,
        })
    }
}

impl Code for Event {
    fn put(&self, to: &mut Vec<u8>) {
        match self {
            Self::Goal(goal) => {
                to.push(1);
                goal.put(to);
            }
            Self::Cancel => to.push(2),
            Self::Seen(sight) => {
                to.push(3);
                sight.put(to);
            }
            Self::Update(state, outcome) => {
                to.push(4);
                state.put(to);
                outcome.put(to);
            }
            Self::Ground(ground) => {
                to.push(5);
                ground.put(to);
            }
            Self::Next(sight) => {
                to.push(6);
                sight.put(to);
            }
        }
    }

    fn get(from: &mut impl Read) -> io::Result<Self> {
        Ok(match u8::get(from)? {
            1 => Self::Goal(Code::get(from)?),
            2 => Self::Cancel,
            3 => Self::Seen(Code::get(from)?),
            4 => Self::Update(Code::get(from)?, Code::get(from)?),
            5 => Self::Ground(Code::get(from)?),
            6 => Self::Next(Code::get(from)?),
            _ => return Err(broken()),
        })
    }
}
