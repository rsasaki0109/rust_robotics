//! Tells where a robot is on a map, for whoever drives it: Nav2, a person or a
//! program of yours. Takes the place of AMCL.
//!
//! It begins without being told where the robot is. If several places look alike it
//! follows all of them until the robot has seen enough to tell them apart.
//!
//! ```
//! use rust_robotics::core::{Point2D, Pose2D};
//! use rust_robotics::navigation::locate::{Locator, LocatorStatus};
//! use rust_robotics::navigation::{OccupancyMap, Scan};
//!
//! # fn main() -> rust_robotics::core::RoboticsResult<()> {
//! # let cells = vec![0; 6400];
//! let map = OccupancyMap { width: 80, height: 80, resolution: 0.05, origin: Point2D::new(0.0, 0.0), cells: &cells };
//! let mut locator = Locator::new(&map)?;
//! // Where the robot is by its odometry, and a scan with its sensor given by that as well.
//! let odometry = Pose2D::new(3.0, 1.0, 0.0);
//! let scan = Scan::from_ranges(odometry, 0.0, -1.57, 0.01, &[1.5; 314], (0.1, 8.0));
//! locator.observe(&scan, odometry);
//! match locator.pose(odometry) {
//!     Some(pose) => println!("at {pose:?}"),
//!     None => assert!(matches!(locator.status(), LocatorStatus::Searching { .. })),
//! }
//! # Ok(())
//! # }
//! ```

use super::alignment::{thinned, MapAligner};
use super::{OccupancyMap, Scan};
use rust_robotics_control::diff_drive_mppi::CostGrid;
use rust_robotics_core::{normalize_angle, Point2D, Pose2D, RoboticsError, RoboticsResult};
use rust_robotics_planning::costmap::{FREE_SPACE, LETHAL_OBSTACLE, NO_INFORMATION};
use std::f64::consts::TAU;

/// Cells from this occupancy on are walls \[%\], as `map_server` has it.
const WALL: i8 = 65;
/// Places and headings tried first: so far apart \[m\], so many, with so many points.
const GRID: (f64, usize, usize) = (0.2, 90, 60);
/// Then a wall may be this far from a point \[m\].
const ROUGH: f64 = 0.2;
/// So many of the best are looked at closely.
const CLOSER: usize = 400;
/// Two places are one if they are this close \[m\], \[rad\].
const SAME: (f64, f64) = (0.4, 0.35);
/// A place may be it if this share of the points is on walls that can be seen from there.
const MAY_BE: f64 = 0.45;
/// It is not if it fits so much worse than the best.
const WORSE: f64 = 0.15;
/// The best is taken on the spot if it fits this well, and so much better than all others.
const CLEAR: (f64, f64) = (0.75, 0.25);
/// Otherwise once the robot has gone so far \[m\], nothing else is left, and it has fitted
/// this well. In a building that is not on the map something always fits a little.
const GONE: (f64, f64) = (1.0, 0.7);
/// While searching a scan counts if the robot has moved so far since the last \[m\], \[rad\].
const MOVED: (f64, f64) = (0.15, 0.2);
/// Weight of the latest scan.
const LATEST: f64 = 0.25;
/// It no longer knows where it is after scans have not fitted for so long \[s\], and
/// searches again every so often.
const LOST: f64 = 5.0;
/// Time with scans that fit makes up for so much of the time with others. In a wrong place
/// that looks a little like the right one about half of them fit.
const TRUST: f64 = 0.5;
/// Longest time between scans that counts \[s\].
const PAUSE: f64 = 1.0;

/// How sure a [`Locator`] is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LocatorStatus {
    /// It does not know yet. The robot may be at so many places; 0 if nothing fits or
    /// there was no scan. Driving about helps.
    Searching { places: usize },
    /// It knows, and the scans fit the map.
    Found,
    /// Too many scans have not fitted for a while: the surroundings have changed much, there
    /// are people all round, or the robot was carried away. The pose is by the odometry
    /// alone. If the robot turns out to be elsewhere it goes there.
    Unsure,
}

impl std::fmt::Display for LocatorStatus {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Searching { places: 0 } => write!(f, "Searching"),
            Self::Searching { places } => write!(f, "Searching, {places} places look alike"),
            Self::Found => write!(f, "Found"),
            Self::Unsure => write!(f, "Unsure"),
        }
    }
}

/// A place where the robot may be.
#[derive(Debug, Clone, Copy)]
struct Guess {
    /// Origin of the odometry on the map.
    origin: Pose2D,
    fits: f64,
}

/// See the [module](self).
#[derive(Debug, Clone)]
pub struct Locator {
    aligner: MapAligner,
    /// One bit for each cell with a wall within [`ROUGH`], and how many a row has.
    rough: (Vec<u64>, usize),
    /// Middles of free places.
    places: Vec<Point2D>,
    /// First cell and size of the map.
    corner: (Point2D, f64, usize),
    origin: Option<Pose2D>,
    guesses: Vec<Guess>,
    /// Odometry at the last scan that counted, and the way since the search began.
    last: Option<Pose2D>,
    way: f64,
    /// How long the scans have not fitted, less what those that did make up for.
    doubt: f64,
    /// Time of the last scan, and of the last search.
    heard: f64,
    searched: f64,
    unsure: bool,
}

impl Locator {
    /// Fails if the map is empty, or its size does not match its cells.
    pub fn new(map: &OccupancyMap<'_>) -> RoboticsResult<Self> {
        let OccupancyMap { width, height, .. } = *map;
        if width == 0 || height == 0 || map.cells.len() != width * height {
            return Err(RoboticsError::InvalidParameter(format!(
                "a map of {width} x {height} cells has {} of them",
                map.cells.len()
            )));
        }
        let cost = |c: &i8| match *c {
            c if c < 0 => NO_INFORMATION,
            c if c >= WALL => LETHAL_OBSTACLE,
            _ => FREE_SPACE,
        };
        let costs: Vec<u8> = map.cells.iter().map(cost).collect();
        let grid = CostGrid::new(&costs, width, height, map.resolution, map.origin)?;
        // Walls made thicker, so that one look tells whether one is near.
        let reach = (ROUGH / map.resolution).ceil() as i64;
        let around: Vec<(i64, i64)> = (-reach..=reach)
            .flat_map(|j| (-reach..=reach).map(move |i| (i, j)))
            .filter(|(i, j)| (*i as f64).hypot(*j as f64) * map.resolution <= ROUGH + 1e-9)
            .collect();
        let is_wall = |x: i64, y: i64| {
            let inside = x >= 0 && y >= 0 && x < width as i64 && y < height as i64;
            inside && costs[y as usize * width + x as usize] == LETHAL_OBSTACLE
        };
        let mut rough = vec![0u64; costs.len().div_ceil(64)];
        for k in (0..costs.len()).filter(|k| costs[*k] == LETHAL_OBSTACLE) {
            let (x, y) = ((k % width) as i64, (k / width) as i64);
            // Inside a wall there is nothing to add.
            if [(1, 0), (-1, 0), (0, 1), (0, -1)]
                .iter()
                .all(|(i, j)| is_wall(x + i, y + j))
            {
                rough[k / 64] |= 1 << (k % 64);
                continue;
            }
            for (i, j) in &around {
                let (x, y) = (x + i, y + j);
                if x >= 0 && y >= 0 && x < width as i64 && y < height as i64 {
                    let k = y as usize * width + x as usize;
                    rough[k / 64] |= 1 << (k % 64);
                }
            }
        }
        let step = ((GRID.0 / map.resolution).round() as usize).max(1);
        let places = (0..height)
            .step_by(step)
            .flat_map(|j| (0..width).step_by(step).map(move |i| (i, j)))
            .filter_map(|(i, j)| {
                // A free cell of the block, as thin ways have none in its middle.
                let block = (j..(j + step).min(height))
                    .flat_map(|y| (i..(i + step).min(width)).map(move |x| (x, y)));
                let free = block.filter(|(x, y)| costs[y * width + x] == FREE_SPACE);
                let middle = (i as f64 + 0.5 * step as f64, j as f64 + 0.5 * step as f64);
                let away = |c: &(usize, usize)| {
                    (c.0 as f64 + 0.5 - middle.0).hypot(c.1 as f64 + 0.5 - middle.1)
                };
                let (x, y) = free.min_by(|a, b| away(a).total_cmp(&away(b)))?;
                Some(Point2D::new(
                    map.origin.x + (x as f64 + 0.5) * map.resolution,
                    map.origin.y + (y as f64 + 0.5) * map.resolution,
                ))
            })
            .collect();
        Ok(Self {
            aligner: MapAligner::new(&grid),
            rough: (rough, width),
            places,
            corner: (map.origin, map.resolution, height),
            origin: None,
            guesses: Vec::new(),
            last: None,
            way: 0.0,
            doubt: 0.0,
            heard: f64::NEG_INFINITY,
            searched: f64::NEG_INFINITY,
            unsure: false,
        })
    }

    /// Somebody knows better: the robot is about at `pose` on the map where its odometry
    /// says `odometry`. The next scans correct that by up to half a metre each.
    pub fn place(&mut self, pose: Pose2D, odometry: Pose2D) {
        let sound = |p: Pose2D| p.x.is_finite() && p.y.is_finite() && p.yaw.is_finite();
        if sound(pose) && sound(odometry) {
            self.settle_on(compose(pose, inverse(odometry)));
        }
    }

    /// Take in a scan whose sensor pose is by the odometry, and where the robot was by
    /// the odometry then. What is not finite is ignored. `true` if the scan fits the map
    /// there; if not, the pose goes on by the odometry.
    pub fn observe(&mut self, scan: &Scan, odometry: Pose2D) -> bool {
        let s = scan.sensor;
        let numbers = [
            s.x,
            s.y,
            s.yaw,
            scan.time,
            odometry.x,
            odometry.y,
            odometry.yaw,
        ];
        if !numbers.iter().all(|v| v.is_finite()) {
            return false;
        }
        if scan.time < self.heard || self.heard == f64::NEG_INFINITY {
            // The clock went back, or it is the first.
            self.heard = scan.time;
            self.searched = self.searched.min(scan.time - LOST);
        }
        let passed = (scan.time - self.heard).min(PAUSE);
        self.heard = scan.time;
        if let Some(origin) = self.origin {
            let _ = self.aligner.observe(compose(origin, s), &scan.hits);
            let fits = self.aligner.fits();
            let more = if fits { -TRUST * passed } else { passed };
            self.doubt = (self.doubt + more).clamp(0.0, LOST);
            if fits {
                self.origin = Some(compose(self.aligner.take(), origin));
            }
            // Once in doubt, one scan that fits is not enough.
            if self.doubt < if self.unsure { 0.5 * LOST } else { LOST } {
                self.unsure = false;
                self.guesses.clear();
                return fits;
            }
            self.unsure = true;
            self.search(scan, odometry);
            return fits || !self.unsure;
        }
        self.search(scan, odometry);
        self.status() == LocatorStatus::Found
    }

    fn settle_on(&mut self, origin: Pose2D) {
        self.origin = Some(origin);
        // What it had corrected was for another place.
        let _ = self.aligner.take();
        self.guesses.clear();
        self.last = None;
        self.doubt = 0.0;
        self.unsure = false;
    }

    fn search(&mut self, scan: &Scan, odometry: Pose2D) {
        let points = thinned(&scan.hits);
        if points.len() < 30 {
            return;
        }
        if self.guesses.is_empty() {
            // Once in a while, as it takes a moment.
            if scan.time - self.searched < LOST {
                return;
            }
            self.searched = scan.time;
            let back = inverse(scan.sensor);
            self.guesses = self
                .everywhere(&points)
                .into_iter()
                .map(|(at, fits)| Guess {
                    origin: compose(at, back),
                    fits,
                })
                .collect();
            (self.last, self.way) = (Some(odometry), 0.0);
            let rest = self.guesses.get(1).map_or(0.0, |g| g.fits);
            if let Some(best) = self.guesses.first().copied() {
                if best.fits >= CLEAR.0 && best.fits - rest >= CLEAR.1 {
                    self.settle_on(best.origin);
                    return;
                }
            }
            self.guesses.retain(|g| g.fits >= MAY_BE);
            self.drop_the_worse();
            return;
        }
        let last = self.last.unwrap_or(odometry);
        let gone = (odometry.x - last.x).hypot(odometry.y - last.y);
        if gone < MOVED.0 && normalize_angle(odometry.yaw - last.yaw).abs() < MOVED.1 {
            return;
        }
        self.last = Some(odometry);
        self.way += gone;
        for g in &mut self.guesses {
            let from = compose(g.origin, scan.sensor);
            let (at, _) = self.aligner.settle(from, &points);
            let fits = self.aligner.clear_share(at, &points);
            if self.aligner.may_correct(from, at) && fits >= MAY_BE {
                g.origin = compose(at, inverse(scan.sensor));
            }
            g.fits += LATEST * (fits - g.fits);
        }
        self.guesses.sort_by(|a, b| b.fits.total_cmp(&a.fits));
        self.guesses.retain(|g| g.fits >= MAY_BE);
        self.drop_the_worse();
        if let ([Guess { origin, fits }], true) = (&self.guesses[..], self.way >= GONE.0) {
            if *fits < GONE.1 {
                return;
            }
            let origin = *origin;
            self.settle_on(origin);
        }
    }

    /// Also those that have come to the same place as a better one.
    fn drop_the_worse(&mut self) {
        let most = self.guesses.first().map_or(0.0, |g| g.fits);
        let mut kept: Vec<Guess> = Vec::new();
        for g in &self.guesses {
            let here = self.last.map(|o| compose(g.origin, o));
            let twin = kept.iter().any(|k| {
                let there = self.last.map(|o| compose(k.origin, o));
                matches!((here, there), (Some(a), Some(b)) if is_same(a, b))
            });
            if g.fits >= most - WORSE && !twin {
                kept.push(*g);
            }
        }
        self.guesses = kept;
    }

    /// Where a sensor may be that sees these, each place once, the best first.
    fn everywhere(&self, points: &[Point2D]) -> Vec<(Pose2D, f64)> {
        let step = points.len().div_ceil(GRID.2).max(1);
        let few: Vec<Point2D> = points.iter().step_by(step).copied().collect();
        let (bits, width) = (&self.rough.0, self.rough.1 as i64);
        let (corner, resolution, height) = (self.corner.0, self.corner.1, self.corner.2 as i64);
        let turned: Vec<(f64, Vec<(i32, i32)>)> = (0..GRID.1)
            .map(|k| {
                let yaw = k as f64 * TAU / GRID.1 as f64;
                let (sin, cos) = yaw.sin_cos();
                let cell = |v: f64| (v / resolution).round() as i32;
                let all = few.iter();
                let all = all.map(|p| (cell(cos * p.x - sin * p.y), cell(sin * p.x + cos * p.y)));
                (normalize_angle(yaw), all.collect())
            })
            .collect();
        let mut found: Vec<(u16, u32, u8)> = Vec::new();
        for (n, at) in self.places.iter().enumerate() {
            let i = ((at.x - corner.x) / resolution) as i64;
            let j = ((at.y - corner.y) / resolution) as i64;
            for (h, (_, cells)) in turned.iter().enumerate() {
                let near = |(x, y): &&(i32, i32)| {
                    let (x, y) = (i + i64::from(*x), j + i64::from(*y));
                    if x < 0 || y < 0 || x >= width || y >= height {
                        return false;
                    }
                    let k = (y * width + x) as usize;
                    bits[k / 64] >> (k % 64) & 1 == 1
                };
                let count = cells.iter().filter(near).count();
                if 2 * count >= cells.len() {
                    found.push((count as u16, n as u32, h as u8));
                }
            }
        }
        found.sort_unstable_by(|a, b| b.cmp(a));
        // Of neighbours a few are enough.
        let mut closer: Vec<Pose2D> = Vec::new();
        for (_, n, h) in found {
            let (at, yaw) = (self.places[n as usize], turned[h as usize].0);
            let at = Pose2D::new(at.x, at.y, yaw);
            let near = |p: &Pose2D| {
                (p.x - at.x).hypot(p.y - at.y) < 1.6 * GRID.0
                    && normalize_angle(p.yaw - at.yaw).abs() < 0.15
            };
            if !closer.iter().any(near) {
                closer.push(at);
            }
            if closer.len() == CLOSER {
                break;
            }
        }
        let mut settled: Vec<(Pose2D, f64)> = closer
            .into_iter()
            .map(|p| {
                let (at, _) = self.aligner.settle(p, points);
                (at, self.aligner.clear_share(at, points))
            })
            .collect();
        settled.sort_by(|a, b| b.1.total_cmp(&a.1));
        let mut apart: Vec<(Pose2D, f64)> = Vec::new();
        for s in settled {
            if !apart.iter().any(|a| is_same(a.0, s.0)) {
                apart.push(s);
            }
        }
        apart
    }

    /// Where the origin of the odometry is on the map: ROS's `map -> odom`. `None` while
    /// it does not know.
    pub fn map_to_odometry(&self) -> Option<Pose2D> {
        self.origin
    }

    /// Where the robot is on the map if its odometry says `odometry`.
    pub fn pose(&self, odometry: Pose2D) -> Option<Pose2D> {
        self.origin.map(|o| compose(o, odometry))
    }

    /// Where it may be while it does not know, the likeliest first.
    pub fn places(&self, odometry: Pose2D) -> Vec<Pose2D> {
        let guesses = self.guesses.iter();
        guesses.map(|g| compose(g.origin, odometry)).collect()
    }

    /// How firmly the walls of the map hold this scan where the robot is taken to be:
    /// see [`MapAligner::hold`].
    #[cfg(feature = "slam")]
    pub(super) fn hold(&self, scan: &Scan) -> nalgebra::Matrix2<f64> {
        let origin = self.origin.unwrap_or(Pose2D::origin());
        let sensor = compose(origin, scan.sensor);
        self.aligner.hold(sensor, &thinned(&scan.hits))
    }

    pub fn status(&self) -> LocatorStatus {
        match self.origin {
            None => LocatorStatus::Searching {
                places: self.guesses.len(),
            },
            Some(_) if self.unsure => LocatorStatus::Unsure,
            Some(_) => LocatorStatus::Found,
        }
    }
}

fn is_same(a: Pose2D, b: Pose2D) -> bool {
    (a.x - b.x).hypot(a.y - b.y) < SAME.0 && normalize_angle(a.yaw - b.yaw).abs() < SAME.1
}

/// `b`, given in the frame of `a`, in the frame `a` is given in.
fn compose(a: Pose2D, b: Pose2D) -> Pose2D {
    let (sin, cos) = a.yaw.sin_cos();
    Pose2D::new(
        a.x + cos * b.x - sin * b.y,
        a.y + sin * b.x + cos * b.y,
        normalize_angle(a.yaw + b.yaw),
    )
}

fn inverse(a: Pose2D) -> Pose2D {
    let (sin, cos) = a.yaw.sin_cos();
    Pose2D::new(
        -cos * a.x - sin * a.y,
        sin * a.x - cos * a.y,
        normalize_angle(-a.yaw),
    )
}
