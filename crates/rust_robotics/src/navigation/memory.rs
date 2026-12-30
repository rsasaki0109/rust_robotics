//! What a robot remembers of a place from one drive to the next: where things were,
//! and which ways were shut.
//!
//! A map says where the walls are. A [`SpatialMemory`] keeps what changes. For each
//! thing and each place where the way was shut, it counts how often it was there and
//! how often not, and when that was. From this it says how likely it is there now:
//! what was seen a minute ago is still there, and what was seen last week is there as
//! likely as it usually is.
//!
//! ```
//! use rust_robotics::core::{Point2D, Pose2D};
//! use rust_robotics::navigation::memory::{MemoryConfig, Sighting, SpatialMemory, View};
//!
//! # fn main() -> rust_robotics::core::RoboticsResult<()> {
//! let mut memory = SpatialMemory::new(MemoryConfig::default())?;
//! let hour = 3600.0;
//! let kitchen = Point2D::new(2.0, 1.0);
//! let desk = Point2D::new(8.0, 1.0);
//! for day in 0..5 {
//!     memory.see(&Sighting::new("cup", kitchen), f64::from(day) * 24.0 * hour);
//! }
//! memory.see(&Sighting::new("cup", desk), 5.0 * 24.0 * hour);
//!
//! // An hour later the desk is the place to look, a month later the kitchen.
//! assert_eq!(memory.find("cup", 121.0 * hour)[0].at, desk);
//! assert_eq!(memory.find("cup", 900.0 * hour)[0].at, kitchen);
//!
//! // Looking there without seeing it counts, too.
//! let view = View::new(Pose2D::new(7.0, 1.0, 0.0), 1.5, 3.0);
//! memory.look(&view, &[], 121.0 * hour);
//! assert_eq!(memory.find("cup", 121.0 * hour)[0].at, kitchen);
//! # Ok(())
//! # }
//! ```
//!
//! With a [`Navigator`], [`SpatialMemory::observe`] after each scan remembers what
//! stands in the way that is not on the map, and [`Navigator::set_doubts`] with
//! [`SpatialMemory::doubts`] before a drive lets it take another way if that is
//! likely to be quicker.
//!
//! Times are seconds of a clock that goes on between drives, like the time since 1970.

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::fs;
use std::path::Path;

use super::*;

/// Side of the cells in which shut places are kept \[m\].
const CELL: f64 = 0.2;
/// What stands in a cell has to be seen this many times and for this long \[s\]
/// before it is remembered. Time without seeing it after which that starts again.
const STANDS: (u32, f64, f64) = (5, 2.0, 5.0);
/// Range that a scan has to go beyond a cell to show that it is empty \[m\].
const BEYOND: f64 = 0.3;
/// To say that a thing is gone, it has to be in this share of the view, and at most this
/// far behind what is in front of it \[m\].
const CLEARLY: (f64, f64) = (0.85, 0.15);
/// Directions in which a scan is sorted.
const DIRECTIONS: usize = 720;
/// As many directions next to one may lie between two beams.
const BETWEEN: usize = 2;
/// Places that a search is planned over. It takes the likeliest.
const MOST_PLACES: usize = 10;
const HEADER: &str = "rust_robotics spatial memory 1";

/// Parameters of a [`SpatialMemory`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemoryConfig {
    /// After this time what was seen counts for about a third of what it did, against
    /// what is usual there \[s\].
    pub lasting: f64,
    /// Seeing something again within this time is the same as seeing it once \[s\].
    pub visit: f64,
    /// Things of the same name within this distance are the same \[m\].
    pub same_place: f64,
    /// A way that was shut once is tried again when nobody has looked for this long; if
    /// it was shut more often than open, that many times as long. Otherwise the robot
    /// would never learn that it is open again \[s\].
    pub look_again: f64,
    /// Shut ways are remembered within this distance of the sensor \[m\].
    pub range: f64,
}

impl Default for MemoryConfig {
    fn default() -> Self {
        Self {
            lasting: 86_400.0,
            visit: 600.0,
            same_place: 0.7,
            look_again: 259_200.0,
            range: 6.0,
        }
    }
}

/// How often something was there, and when.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Trace {
    /// Visits on which it was there, and on which it was not.
    pub seen: u32,
    pub missed: u32,
    pub last_seen: Option<f64>,
    pub last_missed: Option<f64>,
}

impl Trace {
    fn note(&mut self, there: bool, time: f64, visit: f64) {
        let was_there = self.is_there();
        let (count, last) = match there {
            true => (&mut self.seen, &mut self.last_seen),
            false => (&mut self.missed, &mut self.last_missed),
        };
        // It counts again on another visit, or once it has changed.
        if last.map_or(true, |t| time - t > visit) || was_there != Some(there) {
            *count = count.saturating_add(1);
        }
        *last = Some(last.map_or(time, |t| t.max(time)));
    }

    /// Whether it was there the last time.
    pub fn is_there(&self) -> Option<bool> {
        match (self.last_seen, self.last_missed) {
            (None, None) => None,
            (seen, missed) => Some(seen >= missed),
        }
    }

    /// When it was last looked at.
    fn last(&self) -> Option<f64> {
        let both = [self.last_seen, self.last_missed].into_iter().flatten();
        both.reduce(f64::max)
    }

    /// How likely it is there at `time`. `before` is what it was taken to have been
    /// seen and missed before anything was known.
    fn chance(&self, time: f64, lasting: f64, before: (f64, f64)) -> f64 {
        let (seen, missed) = (f64::from(self.seen), f64::from(self.missed));
        let usual = (seen + before.0) / (seen + missed + before.0 + before.1);
        let last = self.last().unwrap_or(time);
        let still = (-(time - last).max(0.0) / lasting).exp();
        let was = match self.is_there() {
            Some(true) => 1.0,
            Some(false) => 0.0,
            None => usual,
        };
        usual + (was - usual) * still
    }
}

/// Taken for granted of things that somebody has a name for, and of what shuts a
/// way: most of what stands about is gone the next day.
const THING: (f64, f64) = (1.0, 1.0);
const SHUT_WAY: (f64, f64) = (0.5, 2.0);

/// Something that was recognized.
#[derive(Debug, Clone, PartialEq)]
pub struct Sighting {
    pub name: String,
    /// On the map.
    pub at: Point2D,
    /// What it looks like, as numbers from a network that puts pictures and words
    /// next to each other if they mean the same. May be empty.
    pub features: Vec<f32>,
}

impl Sighting {
    pub fn new(name: &str, at: Point2D) -> Self {
        Self {
            name: name.into(),
            at,
            features: Vec::new(),
        }
    }
}

/// A thing that is remembered at a place. One that is carried about is remembered at
/// each of its places.
#[derive(Debug, Clone, PartialEq)]
pub struct Thing {
    pub name: String,
    pub at: Point2D,
    pub features: Vec<f32>,
    pub trace: Trace,
}

/// A place where a thing may be.
#[derive(Debug, Clone, PartialEq)]
pub struct Place {
    pub name: String,
    pub at: Point2D,
    /// How likely it is there.
    pub chance: f64,
    /// How much it is like what was asked for, from -1 to 1.
    pub likeness: f64,
}

/// What a camera could see.
#[derive(Debug, Clone)]
pub struct View {
    from: Pose2D,
    angle: f64,
    range: f64,
    /// How far it sees in each direction on the map, if known.
    sight: Option<Vec<f64>>,
}

impl View {
    /// A camera at `from` that looks along its heading, with this angle of view
    /// \[rad\] and as far as it recognizes things \[m\].
    pub fn new(from: Pose2D, angle: f64, range: f64) -> Self {
        Self {
            from,
            angle,
            range,
            sight: None,
        }
    }

    /// Nothing is seen behind what this scan has hit. Its `sensor` is on the map.
    pub fn behind(mut self, scan: &Scan) -> Self {
        let (sin, cos) = scan.sensor.yaw.sin_cos();
        let s = scan.sensor;
        let hits = scan
            .hits
            .iter()
            .map(|p| Point2D::new(s.x + cos * p.x - sin * p.y, s.y + sin * p.x + cos * p.y));
        self.sight = Some(nearest(self.from, hits, f64::INFINITY));
        self
    }

    /// Whether something there would be seen.
    pub fn shows(&self, p: Point2D) -> bool {
        self.shows_with(p, 1.0, BEYOND)
    }

    /// In this share of the view, and no further than this behind what the scan hit.
    fn shows_with(&self, p: Point2D, share: f64, behind: f64) -> bool {
        let (dx, dy) = (p.x - self.from.x, p.y - self.from.y);
        let far = dx.hypot(dy);
        let aside = normalize_angle(dy.atan2(dx) - self.from.yaw).abs();
        // Between two beams of the scan there is what they hit.
        let sight = |s: &[f64]| {
            let k = direction(dx, dy) + DIRECTIONS;
            let near = (k - BETWEEN..=k + BETWEEN).map(|k| s[k % DIRECTIONS]);
            near.fold(f64::INFINITY, f64::min)
        };
        // The scan may hit the thing itself.
        far <= share * self.range
            && aside <= share * 0.5 * self.angle
            && self
                .sight
                .as_ref()
                .map_or(true, |s| sight(s) + behind >= far)
    }
}

/// How something in a cell came to be remembered.
#[derive(Debug, Clone, Copy)]
struct Fresh {
    since: f64,
    last: f64,
    times: u32,
}

/// See the [module](self).
#[derive(Debug, Clone)]
pub struct SpatialMemory {
    config: MemoryConfig,
    things: Vec<Thing>,
    shut: BTreeMap<(i32, i32), Trace>,
    fresh: BTreeMap<(i32, i32), Fresh>,
}

impl SpatialMemory {
    /// Fails if a parameter is out of range.
    pub fn new(config: MemoryConfig) -> RoboticsResult<Self> {
        for (name, value) in [
            ("lasting", config.lasting),
            ("visit", config.visit),
            ("same_place", config.same_place),
            ("look_again", config.look_again),
            ("range", config.range),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(invalid(&format!("{name} must be positive and finite")));
            }
        }
        Ok(Self {
            config,
            things: Vec::new(),
            shut: BTreeMap::new(),
            fresh: BTreeMap::new(),
        })
    }

    /// Something was recognized at `time`.
    pub fn see(&mut self, sighting: &Sighting, time: f64) {
        self.note(sighting, time);
    }

    /// Everything that was recognized in a view. What is remembered there and was not
    /// recognized is gone.
    pub fn look(&mut self, view: &View, seen: &[Sighting], time: f64) {
        let there: Vec<usize> = seen.iter().filter_map(|s| self.note(s, time)).collect();
        for (k, thing) in self.things.iter_mut().enumerate() {
            // At the edge it may have been missed because the pose is a little off.
            let shown = || view.shows_with(thing.at, CLEARLY.0, CLEARLY.1);
            if !there.contains(&k) && shown() {
                thing.trace.note(false, time, self.config.visit);
            }
        }
    }

    fn note(&mut self, s: &Sighting, time: f64) -> Option<usize> {
        if ![s.at.x, s.at.y, time].iter().all(|v| v.is_finite()) {
            return None;
        }
        let away = |t: &Thing| (t.at.x - s.at.x).hypot(t.at.y - s.at.y);
        let same = self.things.iter().enumerate();
        let same = same.filter(|(_, t)| t.name == s.name && away(t) <= self.config.same_place);
        let k = match same.min_by(|a, b| away(a.1).total_cmp(&away(b.1))) {
            Some((k, _)) => k,
            None => {
                self.things.push(Thing {
                    name: s.name.clone(),
                    at: s.at,
                    features: Vec::new(),
                    trace: Trace::default(),
                });
                self.things.len() - 1
            }
        };
        let thing = &mut self.things[k];
        // Seen from close by it is known better, but which sighting was is not known.
        let share = 1.0 / (f64::from(thing.trace.seen) + 1.0).min(5.0);
        thing.at.x += share * (s.at.x - thing.at.x);
        thing.at.y += share * (s.at.y - thing.at.y);
        if !s.features.is_empty() {
            thing.features.clone_from(&s.features);
        }
        thing.trace.note(true, time, self.config.visit);
        Some(k)
    }

    /// Where something of this name may be at `time`, the likeliest first.
    pub fn find(&self, name: &str, time: f64) -> Vec<Place> {
        let things = self.things.iter().filter(|t| t.name == name);
        let mut places: Vec<Place> = things.map(|t| self.place(t, 1.0, time)).collect();
        places.sort_by(|a, b| b.chance.total_cmp(&a.chance));
        places
    }

    /// What looks like this and where, the likest first, as asking for "something to
    /// drink from" with the numbers for these words. Those that are less alike than
    /// `least` are left out.
    pub fn find_like(&self, features: &[f32], least: f64, time: f64) -> Vec<Place> {
        let like = |t: &Thing| likeness(&t.features, features);
        let things = self.things.iter().filter_map(|t| Some((t, like(t)?)));
        let mut places: Vec<Place> = things
            .filter(|(_, l)| *l >= least)
            .map(|(t, l)| self.place(t, l, time))
            .collect();
        places.sort_by(|a, b| (b.likeness * b.chance).total_cmp(&(a.likeness * a.chance)));
        places
    }

    fn place(&self, thing: &Thing, likeness: f64, time: f64) -> Place {
        Place {
            name: thing.name.clone(),
            at: thing.at,
            chance: thing.trace.chance(time, self.config.lasting, THING),
            likeness,
        }
    }

    /// All things that are remembered.
    pub fn things(&self) -> &[Thing] {
        &self.things
    }

    /// Remember what stands in the way that is not on the navigator's map, and what
    /// is gone, by its last scan. What moves is left out.
    pub fn observe(&mut self, navigator: &Navigator, time: f64) {
        if let Some(seen) = &navigator.scan {
            let on_map = |p: &Point2D| navigator.tracker.is_on_map(*p);
            self.observe_points(seen.sensor, &seen.fixed, &seen.misses, on_map, time);
        }
    }

    /// The same for scans in map coordinates of any other kind of navigation.
    /// `on_map` tells whether the map shows something there.
    pub fn observe_points(
        &mut self,
        sensor: Pose2D,
        hits: &[Point2D],
        misses: &[Point2D],
        on_map: impl Fn(&Point2D) -> bool,
        time: f64,
    ) {
        let far = |p: &Point2D| (p.x - sensor.x).hypot(p.y - sensor.y);
        let mut cells: Vec<(i32, i32)> = hits
            .iter()
            .filter(|p| far(p) <= self.config.range && !on_map(p))
            .map(cell_of)
            .collect();
        cells.sort_unstable();
        cells.dedup();
        for cell in cells {
            let fresh = self.fresh.entry(cell).or_insert(Fresh {
                since: time,
                last: time,
                times: 0,
            });
            if time - fresh.last > STANDS.2 {
                (fresh.since, fresh.times) = (time, 0);
            }
            fresh.last = time;
            fresh.times += 1;
            if fresh.times >= STANDS.0 && time - fresh.since >= STANDS.1 {
                let trace = self.shut.entry(cell).or_default();
                trace.note(true, time, self.config.visit);
            }
        }
        self.fresh.retain(|_, f| (time - f.last).abs() <= STANDS.2);

        let mut sight = nearest(sensor, hits.iter().copied(), f64::NAN);
        for p in misses {
            let k = direction(p.x - sensor.x, p.y - sensor.y);
            if sight[k].is_nan() {
                sight[k] = far(p);
            }
        }
        for (cell, trace) in &mut self.shut {
            let p = middle_of(*cell);
            let d = far(&p);
            if d > self.config.range || d < CELL {
                continue;
            }
            // All that is seen across it goes beyond.
            let half = (0.5 * CELL / d).atan() / (2.0 * PI) * DIRECTIONS as f64;
            let middle = direction(p.x - sensor.x, p.y - sensor.y) as i64;
            let reach = half.ceil() as i64;
            let across = (-reach..=reach)
                .map(|k| sight[(middle + k).rem_euclid(DIRECTIONS as i64) as usize])
                .filter(|r| !r.is_nan());
            let (mut count, mut least) = (0, f64::INFINITY);
            for r in across {
                count += 1;
                least = least.min(r);
            }
            if count > 0 && least > d + BEYOND {
                trace.note(false, time, self.config.visit);
            }
        }
    }

    /// Where the way may be shut at `time`, for [`Navigator::set_doubts`]. That is where
    /// it was shut the last time, unless that is [long ago](MemoryConfig::look_again),
    /// and where it is shut more often than not.
    pub fn doubts(&self, time: f64) -> Vec<Doubt> {
        let chance = |t: &Trace| t.chance(time, self.config.lasting, SHUT_WAY);
        let is_known = |t: &Trace| {
            let more = t.seen.saturating_sub(t.missed).max(1);
            let since = t.last().map_or(0.0, |last| time - last);
            let lately = since < self.config.look_again * f64::from(more);
            lately && (t.is_there() == Some(true) || chance(t) > 0.5)
        };
        let shut = self.shut.iter().filter(|(_, trace)| is_known(trace));
        let doubts = shut.map(|(cell, trace)| Doubt {
            at: middle_of(*cell),
            chance: chance(trace),
        });
        doubts.collect()
    }

    /// In which order to look at these places, so that the way until it is found is
    /// as short as can be expected. `way` is how far it is from one point to another
    /// \[m\]; the distance as the crow flies will do if there is nothing better. Of
    /// more than ten places the likeliest are taken.
    pub fn search(
        &self,
        places: &[Place],
        from: Point2D,
        way: impl Fn(Point2D, Point2D) -> f64,
    ) -> Vec<Place> {
        let mut places = places.to_vec();
        places.sort_by(|a, b| b.chance.total_cmp(&a.chance));
        let rest = places.split_off(places.len().min(MOST_PLACES));
        let n = places.len();
        if n == 0 {
            return places;
        }
        let first: Vec<f64> = places.iter().map(|p| way(from, p.at)).collect();
        let between: Vec<Vec<f64>> = places
            .iter()
            .map(|p| places.iter().map(|q| way(p.at, q.at)).collect())
            .collect();
        // Chance that it is at none of the places of a set.
        let sets = 1usize << n;
        let nowhere: Vec<f64> = (0..sets)
            .map(|set| {
                let of = (0..n).filter(|k| set >> k & 1 == 1);
                of.map(|k| 1.0 - places[k].chance).product()
            })
            .collect();
        // Shortest way expected from here on, having looked at a set and being at the
        // last of it. Larger sets first.
        let mut best = vec![(0.0, usize::MAX); sets * n];
        for set in (1..sets - 1).rev() {
            for last in (0..n).filter(|k| set >> k & 1 == 1) {
                let next = (0..n).filter(|k| set >> k & 1 == 0).map(|k| {
                    let on = best[(set | 1 << k) * n + k].0;
                    (nowhere[set] * between[last][k] + on, k)
                });
                let next = next.min_by(|a, b| a.0.total_cmp(&b.0));
                best[set * n + last] = next.unwrap_or((0.0, usize::MAX));
            }
        }
        let start = |k: &usize| first[*k] + best[(1 << k) * n + k].0;
        let mut next = (0..n).min_by(|a, b| start(a).total_cmp(&start(b)));
        let (mut set, mut order) = (0, Vec::new());
        while let Some(k) = next.filter(|k| *k < n) {
            order.push(places[k].clone());
            set |= 1 << k;
            next = Some(best[set * n + k].1);
        }
        order.extend(rest);
        order
    }

    /// Write it to a file of lines that can be read and compared.
    pub fn save(&self, path: impl AsRef<Path>) -> RoboticsResult<()> {
        Ok(fs::write(path, self.to_text())?)
    }

    /// Read what [`save`](Self::save) has written.
    pub fn load(config: MemoryConfig, path: impl AsRef<Path>) -> RoboticsResult<Self> {
        let path = path.as_ref();
        let text = fs::read_to_string(path)?;
        Self::from_text(config, &text).map_err(|e| invalid(&format!("{}: {e}", path.display())))
    }

    /// The text of the file.
    pub fn to_text(&self) -> String {
        let time = |t: Option<f64>| t.map_or("-".into(), |t| t.to_string());
        let trace = |t: &Trace| {
            let (seen, missed) = (time(t.last_seen), time(t.last_missed));
            format!("{}\t{}\t{seen}\t{missed}", t.seen, t.missed)
        };
        let mut text = format!("{HEADER}\n");
        for t in &self.things {
            let name = t.name.replace(['\t', '\n', '\r'], " ");
            let features: Vec<String> = t.features.iter().map(f32::to_string).collect();
            let Point2D { x, y } = t.at;
            let trace = trace(&t.trace);
            text += &format!("thing\t{x}\t{y}\t{trace}\t{name}\t{}\n", features.join(" "));
        }
        for ((x, y), t) in &self.shut {
            text += &format!("shut\t{x}\t{y}\t{}\n", trace(t));
        }
        text
    }

    /// From the text of the file.
    pub fn from_text(config: MemoryConfig, text: &str) -> RoboticsResult<Self> {
        let mut memory = Self::new(config)?;
        let mut lines = text.lines();
        if lines.next() != Some(HEADER) {
            return Err(invalid(&format!("the first line is not {HEADER:?}")));
        }
        for (k, line) in lines.enumerate().filter(|(_, l)| !l.is_empty()) {
            let parts: Vec<&str> = line.split('\t').collect();
            memory
                .read_line(&parts)
                .ok_or_else(|| invalid(&format!("line {} cannot be read", k + 2)))?;
        }
        Ok(memory)
    }

    fn read_line(&mut self, parts: &[&str]) -> Option<()> {
        let finite = |s: &str| s.parse::<f64>().ok().filter(|v| v.is_finite());
        let time = |s: &str| match s {
            "-" => Some(None),
            s => finite(s).map(Some),
        };
        let (kind, x, y) = (parts.first()?, parts.get(1)?, parts.get(2)?);
        let trace = Trace {
            seen: parts.get(3)?.parse().ok()?,
            missed: parts.get(4)?.parse().ok()?,
            last_seen: time(parts.get(5)?)?,
            last_missed: time(parts.get(6)?)?,
        };
        match (*kind, parts.len()) {
            ("thing", 9) => {
                let features = parts[8].split_whitespace().map(|v| v.parse().ok());
                self.things.push(Thing {
                    name: parts[7].into(),
                    at: Point2D::new(finite(x)?, finite(y)?),
                    features: features.collect::<Option<_>>()?,
                    trace,
                });
            }
            ("shut", 7) => {
                let cell = (x.parse().ok()?, y.parse().ok()?);
                self.shut.insert(cell, trace);
            }
            _ => return None,
        }
        Some(())
    }
}

/// Cosine of the angle between two lists of numbers; `None` if they do not go
/// together.
fn likeness(a: &[f32], b: &[f32]) -> Option<f64> {
    if a.is_empty() || a.len() != b.len() {
        return None;
    }
    let dot = |a: &[f32], b: &[f32]| -> f64 {
        a.iter()
            .zip(b)
            .map(|(x, y)| f64::from(*x) * f64::from(*y))
            .sum()
    };
    let cosine = dot(a, b) / (dot(a, a) * dot(b, b)).sqrt();
    cosine.is_finite().then_some(cosine)
}

fn cell_of(p: &Point2D) -> (i32, i32) {
    ((p.x / CELL).floor() as i32, (p.y / CELL).floor() as i32)
}

fn middle_of(cell: (i32, i32)) -> Point2D {
    let middle = |k: i32| (f64::from(k) + 0.5) * CELL;
    Point2D::new(middle(cell.0), middle(cell.1))
}

fn direction(dx: f64, dy: f64) -> usize {
    let turn = (dy.atan2(dx) + PI) / (2.0 * PI);
    (turn * DIRECTIONS as f64) as usize % DIRECTIONS
}

/// How far the nearest of these points is in each direction, or `otherwise`.
fn nearest(from: Pose2D, points: impl Iterator<Item = Point2D>, otherwise: f64) -> Vec<f64> {
    let mut sight = vec![otherwise; DIRECTIONS];
    for p in points {
        let (dx, dy) = (p.x - from.x, p.y - from.y);
        let range = &mut sight[direction(dx, dy)];
        // Also if there was none.
        *range = dx.hypot(dy).min(*range);
    }
    sight
}

#[cfg(test)]
mod tests {
    use super::*;

    const DAY: f64 = 86_400.0;

    fn memory() -> SpatialMemory {
        SpatialMemory::new(MemoryConfig::default()).unwrap()
    }

    fn at(x: f64, y: f64) -> Point2D {
        Point2D::new(x, y)
    }

    #[test]
    fn what_is_usual_comes_back_with_time() {
        let mut trace = Trace::default();
        for day in 0..9 {
            trace.note(true, f64::from(day) * DAY, 600.0);
        }
        trace.note(false, 9.0 * DAY, 600.0);
        trace.note(false, 9.0 * DAY + 60.0, 600.0);
        assert_eq!((trace.seen, trace.missed), (9, 1));
        let chance = |days: f64| trace.chance(9.0 * DAY + 60.0 + days * DAY, DAY, THING);
        assert!(chance(0.0) < 1e-9);
        assert!(chance(0.5) < chance(1.0));
        assert!((chance(30.0) - 10.0 / 12.0).abs() < 1e-3);
    }

    #[test]
    fn what_is_behind_something_is_not_missed() {
        let mut m = memory();
        m.see(&Sighting::new("cup", at(3.0, 0.0)), 0.0);
        let view = View::new(Pose2D::origin(), 1.0, 5.0);
        // Beams 2 degrees apart.
        let beam = |k: i32| at(1.5, 1.5 * (f64::from(k) + 0.5).to_radians().tan());
        let wall: Vec<Point2D> = (-21..=21).step_by(2).map(beam).collect();
        let scan = Scan {
            sensor: Pose2D::origin(),
            time: 0.0,
            hits: wall,
            misses: vec![],
        };
        m.look(&view.clone().behind(&scan), &[], 10.0);
        assert_eq!(m.things()[0].trace.missed, 0);
        m.look(&view, &[Sighting::new("plate", at(2.0, 0.0))], 20.0);
        assert_eq!(m.things()[0].trace.missed, 1);
        assert!(m.find("cup", 20.0)[0].chance < 1e-9);
        // Turned away.
        let view = View::new(Pose2D::new(0.0, 0.0, PI), 1.0, 5.0);
        m.look(&view, &[], 30.0);
        assert_eq!(m.things()[1].trace.missed, 0);
    }

    #[test]
    fn finds_what_is_meant() {
        let mut m = memory();
        for (name, x, features) in [
            ("mug", 1.0, vec![0.9, 0.1, 0.0]),
            ("chair", 2.0, vec![0.0, 0.2, 0.9]),
            ("glass", 3.0, vec![0.8, 0.4, 0.0]),
        ] {
            let sighting = Sighting {
                features,
                ..Sighting::new(name, at(x, 0.0))
            };
            m.see(&sighting, 0.0);
        }
        m.see(&Sighting::new("box", at(4.0, 0.0)), 0.0);
        let found = m.find_like(&[1.0, 0.1, 0.0], 0.5, 0.0);
        let names: Vec<&str> = found.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, ["mug", "glass"]);
    }

    #[test]
    fn the_search_is_the_shortest_that_can_be_expected() {
        let m = memory();
        let place = |x: f64, y: f64, chance: f64| Place {
            name: "cup".into(),
            at: at(x, y),
            chance,
            likeness: 1.0,
        };
        let far = |a: Point2D, b: Point2D| (a.x - b.x).hypot(a.y - b.y);
        let expected = |order: &[Place]| {
            let (mut here, mut left, mut sum) = (at(0.0, 0.0), 1.0, 0.0);
            for p in order {
                sum += left * far(here, p.at);
                left *= 1.0 - p.chance;
                here = p.at;
            }
            sum
        };
        let places = [
            place(5.0, 0.0, 0.8),
            place(-1.0, 0.0, 0.1),
            place(4.0, 1.0, 0.3),
            place(0.0, -6.0, 0.5),
        ];
        let order = m.search(&places, at(0.0, 0.0), far);
        assert_eq!(order.len(), 4);
        // Against all other orders.
        let mut all: Vec<Vec<Place>> = vec![vec![]];
        for p in &places {
            let into = |o: &Vec<Place>| -> Vec<Vec<Place>> {
                let at = |k: usize| {
                    let mut o = o.clone();
                    o.insert(k, p.clone());
                    o
                };
                (0..=o.len()).map(at).collect()
            };
            all = all.iter().flat_map(into).collect();
        }
        assert_eq!(all.len(), 24);
        let best = all
            .iter()
            .map(|o| expected(o))
            .fold(f64::INFINITY, f64::min);
        assert!((expected(&order) - best).abs() < 1e-9);
        assert!(m.search(&[], at(0.0, 0.0), far).is_empty());
        let many: Vec<Place> = (0..30).map(|k| place(f64::from(k), 0.0, 0.5)).collect();
        assert_eq!(m.search(&many, at(0.0, 0.0), far).len(), 30);
    }

    #[test]
    fn remembers_what_stands_but_not_what_goes_by() {
        let mut m = memory();
        let none = |_: &Point2D| false;
        let robot = Pose2D::origin();
        let beyond: Vec<Point2D> = (-30..=30).map(|k| at(5.0, 0.05 * f64::from(k))).collect();
        let boxed: Vec<Point2D> = (-30..=30).map(|k| at(2.05, 0.02 * f64::from(k))).collect();
        // For half a second.
        for k in 0..5 {
            m.observe_points(robot, &boxed, &beyond, none, 0.1 * f64::from(k));
        }
        assert!(m.doubts(1.0).is_empty());
        for k in 0..30 {
            m.observe_points(robot, &boxed, &beyond, none, 100.0 + 0.1 * f64::from(k));
        }
        let doubts = m.doubts(103.0);
        assert!(doubts.len() >= 6 && doubts.iter().all(|d| d.chance > 0.99));
        // Worth another try after some days.
        assert!(m.doubts(DAY * 4.0).is_empty());
        // Less likely the next day, and not at all once it is seen to be gone.
        assert!(m.doubts(DAY * 2.5).iter().all(|d| d.chance < 0.5));
        m.observe_points(robot, &[], &beyond, none, 200.0);
        assert!(m.doubts(200.0).len() <= 1, "{:?}", m.doubts(200.0));
        // What is on the map is none of its business.
        let mut m = memory();
        for k in 0..30 {
            m.observe_points(robot, &boxed, &beyond, |_| true, 0.1 * f64::from(k));
        }
        assert!(m.doubts(3.0).is_empty());
    }

    #[test]
    fn is_the_same_after_reading_it_back() {
        let mut m = memory();
        let sighting = Sighting {
            features: vec![0.1, -2.5e-7],
            ..Sighting::new("coffee cup", at(0.1, -7.3))
        };
        m.see(&sighting, 1.7e9);
        m.shut.insert((-3, 8), m.things[0].trace);
        m.look(
            &View::new(Pose2D::new(0.0, -7.3, 0.0), 1.0, 2.0),
            &[],
            1.7e9 + 0.1,
        );
        let text = m.to_text();
        let same = SpatialMemory::from_text(MemoryConfig::default(), &text).unwrap();
        assert_eq!(same.things, m.things);
        assert_eq!(same.shut, m.shut);
        let broken = text.replace("shut\t-3", "shut\tx");
        let error = SpatialMemory::from_text(MemoryConfig::default(), &broken).unwrap_err();
        assert!(error.to_string().contains("line 3"), "{error}");
        assert!(SpatialMemory::from_text(MemoryConfig::default(), "hello").is_err());
    }
}
