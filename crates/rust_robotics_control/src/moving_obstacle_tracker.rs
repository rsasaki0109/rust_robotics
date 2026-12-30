//! Finds moving obstacles in a sequence of cost grids.
//!
//! A costmap shows where obstacles are, not where they are going. This
//! tracker compares each new laser scan or cost grid with the known static
//! map, groups the remaining obstacle cells, follows the groups over time and
//! fits their velocity, so that [`DiffDriveMppi`](crate::diff_drive_mppi::DiffDriveMppi)
//! can avoid where an obstacle will be.

use std::collections::VecDeque;

use rust_robotics_core::{Point2D, RoboticsError, RoboticsResult};

use crate::diff_drive_mppi::CostGrid;

/// Nav2's `LETHAL_OBSTACLE`.
const LETHAL_COST: u8 = 254;

/// A turn counts once the obstacle has come back this far \[m\], which is
/// more than its centre jumps when another side of it comes into view.
const TURNED: f64 = 0.15;
/// Shortest line an obstacle goes up and down \[m\].
const MIN_BEAT: f64 = 0.5;
/// An obstacle further from its line than this for so long has left it \[m\],
/// \[s\]; for a moment it may only look so when the robot's pose is off.
const OFF_BEAT: (f64, f64) = (0.25, 1.0);
/// This far from it, it has left at once \[m\].
const FAR_OFF: f64 = 0.5;
/// Largest root mean square error of a fit to the way up and down \[m\].
const BEAT_ERROR: f64 = 0.08;
/// One that goes up and down is assumed to go on, out of sight, for this
/// long \[s\].
const BEAT_COAST: f64 = 8.0;
/// Turning this far from the end of its line \[m\], or resting for longer than
/// `coast`, an obstacle is not to be relied on until it has turned where
/// expected so many times.
const DOUBT: (f64, u32) = (0.25, 3);
/// One that rests this close to the robot waits for it to get out of the way
/// \[m\].
const AWAITED: f64 = 0.2;
/// Lines of obstacles out of sight are remembered this long \[s\].
const REMEMBER: f64 = 600.0;

/// A disc moving at constant velocity, or up and down a line.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MovingObstacle {
    pub position: Point2D,
    /// Velocity along x and y \[m/s\].
    pub velocity: (f64, f64),
    pub radius: f64,
    /// For one that has been seen going up and down a line: the time until
    /// it turns back, and from then on between turns \[s\].
    pub turns: Option<(f64, f64)>,
}

impl MovingObstacle {
    /// Where it is expected `ahead` seconds from now.
    pub fn at(&self, ahead: f64) -> Point2D {
        let along = match self.turns {
            Some((first, between)) if ahead > first => first - fold(ahead - first, between),
            _ => ahead,
        };
        Point2D::new(
            self.position.x + self.velocity.0 * along,
            self.position.y + self.velocity.1 * along,
        )
    }
}

/// Where something is on a line of this `length` that has gone `way` up and
/// down it.
fn fold(way: f64, length: f64) -> f64 {
    let back = way.rem_euclid(2.0 * length.max(1e-6));
    back.min(2.0 * length - back)
}

/// The line an obstacle goes up and down.
#[derive(Debug, Clone, Copy)]
struct Beat {
    from: Point2D,
    to: Point2D,
    speed: f64,
    radius: f64,
    /// Turns to go until it is relied on.
    doubt: u32,
    /// How much longer the line has become since its last turn \[m\].
    grown: f64,
}

impl Beat {
    fn length(&self) -> f64 {
        (self.to.x - self.from.x).hypot(self.to.y - self.from.y)
    }

    fn direction(&self) -> (f64, f64) {
        let length = self.length().max(1e-6);
        (
            (self.to.x - self.from.x) / length,
            (self.to.y - self.from.y) / length,
        )
    }

    /// How far along the line and to its left `p` is.
    fn offset(&self, p: Point2D) -> (f64, f64) {
        let (ux, uy) = self.direction();
        let (dx, dy) = (p.x - self.from.x, p.y - self.from.y);
        (dx * ux + dy * uy, dy * ux - dx * uy)
    }

    fn is_near(&self, p: Point2D, distance: f64) -> bool {
        let (along, aside) = self.offset(p);
        aside.abs() <= distance && (-distance..=self.length() + distance).contains(&along)
    }
}

/// Parameters of [`MovingObstacleTracker`].
#[derive(Debug, Clone, PartialEq)]
pub struct MovingObstacleTrackerConfig {
    /// Largest distance a group may jump between grids and still be taken
    /// for the same obstacle \[m\].
    pub gate: f64,
    /// Velocity is fitted over this much history \[s\].
    pub window: f64,
    /// Slower obstacles are left to the costmap \[m/s\].
    pub min_speed: f64,
    /// An obstacle counts as moving once it has come this far \[m\].
    /// The visible part of a standing one changes as the robot drives by,
    /// which looks like motion over up to half its width.
    pub min_travel: f64,
    /// Groups wider than this are taken for unmapped structure \[m\].
    pub max_size: f64,
    /// Obstacle cells this close to a mapped one belong to the map \[m\];
    /// covers localization error.
    pub map_margin: f64,
    /// A moving obstacle that disappears, behind another one for example, is
    /// assumed to keep its course for this long \[s\].
    pub coast: f64,
}

impl Default for MovingObstacleTrackerConfig {
    fn default() -> Self {
        Self {
            gate: 0.5,
            window: 0.8,
            min_speed: 0.1,
            min_travel: 0.2,
            max_size: 1.2,
            map_margin: 0.05,
            coast: 1.0,
        }
    }
}

#[derive(Debug, Clone)]
struct Track {
    /// Time, centre and radius, oldest first.
    history: VecDeque<(f64, Point2D, f64)>,
    /// Where it was last known to stand, and since when it has not.
    start: Point2D,
    /// It has come `min_travel` from `start`.
    travelled: bool,
    /// Last time it was faster than `min_speed` or not yet on the move.
    fast: f64,
    /// Where it set out, whether it had turned there, and the furthest it
    /// has come from there.
    leg: (Point2D, bool, Point2D),
    /// Its speed on straight stretches \[m/s\].
    speed: Option<f64>,
    beat: Option<Beat>,
    /// When it was last near that line.
    near: f64,
    /// Turns to go until the next line it is seen on is relied on.
    doubt: u32,
}

impl Track {
    /// Least-squares line through the history: centre and velocity at `time`.
    fn state(&self, time: f64) -> Option<(Point2D, (f64, f64))> {
        if self.history.len() < 3 {
            return None;
        }
        let n = self.history.len() as f64;
        let mean =
            |f: &dyn Fn(&(f64, Point2D, f64)) -> f64| self.history.iter().map(f).sum::<f64>() / n;
        let (t, x, y) = (mean(&|h| h.0), mean(&|h| h.1.x), mean(&|h| h.1.y));
        let spread = mean(&|h| (h.0 - t).powi(2));
        if spread <= 0.0 {
            return None;
        }
        let vx = mean(&|h| (h.0 - t) * (h.1.x - x)) / spread;
        let vy = mean(&|h| (h.0 - t) * (h.1.y - y)) / spread;
        let at = Point2D::new(x + vx * (time - t), y + vy * (time - t));
        Some((at, (vx, vy)))
    }

    /// Look for the ends of the line it goes up and down.
    /// `held_up`: the robot was in its way where it was furthest.
    fn note_turn(&mut self, held_up: bool) {
        let here = self.history[self.history.len() - 1].1;
        let apart = |a: Point2D, b: Point2D| (a.x - b.x).hypot(a.y - b.y);
        if let Some((_, (vx, vy))) = self.state(0.0) {
            // Not across a turn, where the fit is off.
            let (t0, first, _) = self.history[0];
            let (t1, last, _) = self.history[self.history.len() - 1];
            let direct = apart(first, last) / (t1 - t0).max(1e-6);
            let fitted = vx.hypot(vy);
            if self.travelled && (direct - fitted).abs() < 0.15 * fitted {
                let old = self.speed.unwrap_or(fitted);
                // Slower across a turn.
                let share = if fitted < 0.8 * old { 0.0 } else { 0.2 };
                self.speed = Some(old + share * (fitted - old));
            }
        }
        let time = self.history[self.history.len() - 1].0;
        if self.beat.map_or(true, |b| b.is_near(here, OFF_BEAT.0)) {
            self.near = time;
        }
        let left = time - self.near > OFF_BEAT.1;
        if self.beat.is_some_and(|b| left || !b.is_near(here, FAR_OFF)) {
            self.beat = None;
            self.doubt = DOUBT.1;
            self.leg = (here, false, here);
        }
        if let Some(beat) = &mut self.beat {
            // It goes further than was seen before.
            let along = beat.offset(here).0;
            if along < 0.0 || along > beat.length() {
                let (ux, uy) = beat.direction();
                beat.grown += (-along).max(along - beat.length());
                if beat.grown > DOUBT.0 {
                    beat.doubt = DOUBT.1;
                }
                let end = Point2D::new(beat.from.x + along * ux, beat.from.y + along * uy);
                if along < 0.0 {
                    beat.from = end;
                } else {
                    beat.to = end;
                }
            }
        }
        let (start, turned, far) = self.leg;
        let (gone, furthest) = (apart(start, here), apart(start, far));
        if gone > furthest {
            self.leg.2 = here;
        } else if furthest - gone > TURNED {
            let long = furthest >= MIN_BEAT;
            if held_up && self.beat.is_some() {
                // Not a turn of its own: its line is still the same.
                self.leg = (far, false, here);
                return;
            }
            if long && turned {
                let doubt = self.beat.map_or(self.doubt, |b| {
                    if apart(far, b.from).min(apart(far, b.to)) > DOUBT.0 {
                        DOUBT.1
                    } else {
                        b.doubt.saturating_sub(1)
                    }
                });
                self.beat = Some(Beat {
                    from: start,
                    to: far,
                    speed: 0.0,
                    radius: 0.0,
                    doubt,
                    grown: 0.0,
                });
            } else if let Some(beat) = self.beat.as_mut().filter(|_| long) {
                // Back in sight on a line known from before.
                let missed = apart(far, beat.from).min(apart(far, beat.to));
                beat.doubt = if missed > DOUBT.0 {
                    DOUBT.1
                } else {
                    beat.doubt.saturating_sub(1)
                };
            }
            self.leg = (far, long, here);
        }
        if let (Some(beat), Some(speed)) = (&mut self.beat, self.speed) {
            beat.speed = speed;
            beat.radius = self.history.iter().map(|h| h.2).fold(beat.radius, f64::max);
        }
    }

    /// The fit of its way up and down to the history: centre and velocity at
    /// `time`, how long until it turns back and between turns. `None` if it
    /// does not move that way, or no longer.
    fn on_beat(&self, time: f64) -> Option<MovingObstacle> {
        let beat = self.beat.filter(|b| b.speed > 0.0 && b.doubt == 0)?;
        let (length, n) = (beat.length(), self.history.len() as f64);
        let (last, _, _) = self.history[self.history.len() - 1];
        let seen: Vec<(f64, (f64, f64))> = self
            .history
            .iter()
            .map(|h| (last - h.0, beat.offset(h.1)))
            .collect();
        let aside = seen.iter().map(|s| s.1 .1).sum::<f64>() / n;
        let now = seen[seen.len() - 1].1 .0.clamp(0.0, length);
        // Unfolded: on the way back it is beyond the end.
        let mut best = (f64::INFINITY, 0.0);
        for middle in [now, 2.0 * length - now] {
            for k in -8..=8 {
                let way = middle + 0.02 * f64::from(k);
                let error = seen
                    .iter()
                    .map(|(ago, (along, _))| (fold(way - beat.speed * ago, length) - along).powi(2))
                    .sum::<f64>();
                if error < best.0 {
                    best = (error, way);
                }
            }
        }
        if (best.0 / n).sqrt() > BEAT_ERROR {
            return None;
        }
        let way = (best.1 + beat.speed * (time - last)).rem_euclid(2.0 * length);
        let (ux, uy) = beat.direction();
        let along = fold(way, length);
        let (sign, left) = if way < length {
            (1.0, length - way)
        } else {
            (-1.0, 2.0 * length - way)
        };
        Some(MovingObstacle {
            position: Point2D::new(
                beat.from.x + along * ux - aside * uy,
                beat.from.y + along * uy + aside * ux,
            ),
            velocity: (sign * beat.speed * ux, sign * beat.speed * uy),
            radius: 0.0,
            turns: Some((left / beat.speed, length / beat.speed)),
        })
    }
}

/// Tracks obstacles that are not on the static map.
#[derive(Debug, Clone)]
pub struct MovingObstacleTracker {
    config: MovingObstacleTrackerConfig,
    /// Static obstacle cells, grown by `map_margin`.
    known: Vec<bool>,
    width: usize,
    resolution: f64,
    origin: Point2D,
    tracks: Vec<Track>,
    /// Lines of obstacles that are out of sight, and since when.
    beats: Vec<(Beat, f64)>,
    /// Where the robot is, and its radius.
    robot: Option<(Point2D, f64)>,
}

impl MovingObstacleTracker {
    /// `static_map` holds the obstacles that never move. Later grids may
    /// cover another area, such as a window around the robot, but need the
    /// same resolution.
    pub fn new(
        config: MovingObstacleTrackerConfig,
        static_map: &CostGrid<'_>,
    ) -> RoboticsResult<Self> {
        for (name, value) in [
            ("gate", config.gate),
            ("window", config.window),
            ("max_size", config.max_size),
            ("map_margin", config.map_margin),
            ("min_travel", config.min_travel),
            ("coast", config.coast),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(RoboticsError::InvalidParameter(format!(
                    "{name} must be positive and finite"
                )));
            }
        }
        let mut tracker = Self {
            config,
            known: Vec::new(),
            width: 0,
            resolution: static_map.resolution(),
            origin: static_map.origin(),
            tracks: Vec::new(),
            beats: Vec::new(),
            robot: None,
        };
        tracker.set_static_map(static_map);
        Ok(tracker)
    }

    /// Exchange the static map, for one that shows other surroundings for
    /// example, and keep following the obstacles.
    pub fn set_static_map(&mut self, static_map: &CostGrid<'_>) {
        let (data, width) = (static_map.data(), static_map.width());
        // Before the new one is made, so that there are never two.
        self.known = Vec::new();
        let mut known = vec![false; data.len()];
        let reach = (self.config.map_margin / static_map.resolution()).round() as usize;
        for (i, _) in data.iter().enumerate().filter(|(_, &c)| c == LETHAL_COST) {
            known[i] = true;
            for j in neighbours(i, reach, width, data.len()) {
                known[j] = true;
            }
        }
        self.known = known;
        self.width = width;
        self.resolution = static_map.resolution();
        self.origin = static_map.origin();
    }

    /// Whether the static map has an obstacle there, or within the margin.
    pub fn is_on_map(&self, p: Point2D) -> bool {
        let x = ((p.x - self.origin.x) / self.resolution).floor();
        let y = ((p.y - self.origin.y) / self.resolution).floor();
        x >= 0.0
            && y >= 0.0
            && x < self.width as f64
            && self.known.get(y as usize * self.width + x as usize) == Some(&true)
    }

    /// Say where the robot is, so that what stops in front of it is not taken
    /// for irregular.
    pub fn set_robot(&mut self, position: Point2D, radius: f64) {
        self.robot = Some((position, radius));
    }

    /// Take in the grid observed at `time` \[s\].
    pub fn update(&mut self, grid: &CostGrid<'_>, time: f64) -> RoboticsResult<()> {
        if (grid.resolution() - self.resolution).abs() > 1e-9 {
            return Err(RoboticsError::InvalidParameter(
                "grid resolution differs from the static map".into(),
            ));
        }
        let (data, width) = (grid.data(), grid.width());
        let cells: Vec<bool> = data.iter().map(|&c| c == LETHAL_COST).collect();
        let groups = self.groups(cells, width, grid.origin(), 1, true);
        self.follow(groups, time);
        Ok(())
    }

    /// Take in the hit points of one laser scan, in map coordinates, instead
    /// of a grid. This reaches as far as the sensor, not only to the edge of
    /// the local costmap, and shows nothing that is already gone.
    pub fn update_scan(&mut self, hits: &[Point2D], time: f64) {
        let cell = |v: f64, origin: f64| ((v - origin) / self.resolution).floor() as i64;
        let cells: Vec<(i64, i64)> = hits
            .iter()
            .filter(|p| p.x.is_finite() && p.y.is_finite())
            .map(|p| (cell(p.x, self.origin.x), cell(p.y, self.origin.y)))
            .collect();
        let low = |f: fn(&(i64, i64)) -> i64| cells.iter().map(f).min().unwrap_or(0);
        let high = |f: fn(&(i64, i64)) -> i64| cells.iter().map(f).max().unwrap_or(0);
        let (x0, y0) = (low(|c| c.0), low(|c| c.1));
        let width = (high(|c| c.0) - x0 + 1) as usize;
        let height = (high(|c| c.1) - y0 + 1) as usize;
        let mut open = vec![false; width * height];
        for (x, y) in cells {
            open[(y - y0) as usize * width + (x - x0) as usize] = true;
        }
        let origin = Point2D::new(
            self.origin.x + x0 as f64 * self.resolution,
            self.origin.y + y0 as f64 * self.resolution,
        );
        // Neighbouring beams may leave a cell between them.
        let groups = self.groups(open, width, origin, 2, false);
        self.follow(groups, time);
    }

    /// Continue the tracks with the groups seen at `time`, nearest first.
    fn follow(&mut self, mut groups: Vec<(Point2D, f64)>, time: f64) {
        groups.retain(|g| g.1 <= self.config.max_size);
        let mut old: Vec<Option<Track>> = std::mem::take(&mut self.tracks)
            .into_iter()
            .map(Some)
            .collect();
        let mut pairs = Vec::new();
        for (i, track) in old.iter().flatten().enumerate() {
            let last = track.history[track.history.len() - 1].1;
            let expected = match track.on_beat(time) {
                Some(o) => o.position,
                None => track.state(time).map_or(last, |s| s.0),
            };
            for (j, (centre, _)) in groups.iter().enumerate() {
                let distance = (expected.x - centre.x).hypot(expected.y - centre.y);
                if distance <= self.config.gate {
                    pairs.push((distance, i, j));
                }
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut matched: Vec<Option<Track>> = vec![None; groups.len()];
        for (_, i, j) in pairs {
            if matched[j].is_none() {
                matched[j] = old[i].take();
            }
        }
        for ((centre, size), track) in groups.into_iter().zip(matched) {
            let mut track = track.unwrap_or(Track {
                history: VecDeque::new(),
                start: centre,
                travelled: false,
                fast: time,
                leg: (centre, false, centre),
                speed: None,
                beat: None,
                near: time,
                doubt: 1,
            });
            let hidden = track.history.back().map_or(0.0, |h| time - h.0);
            if hidden > self.config.window {
                // It may have turned in the meantime.
                track.leg = (centre, false, centre);
                track.fast = time;
            }
            track.history.push_back((time, centre, size / 2.0));
            // Keep enough to know the velocity when it was hidden for a while.
            while track.history.len() > 3 && time - track.history[0].0 > self.config.window + 1e-9 {
                track.history.pop_front();
            }
            self.note_travel(&mut track, time);
            let held_up = self.is_held_up(&track, track.leg.2);
            track.note_turn(held_up);
            if track.travelled && track.beat.is_none() {
                self.recall(&mut track);
            }
            self.tracks.push(track);
        }
        for track in old.into_iter().flatten() {
            let age = time - track.history[track.history.len() - 1].0;
            let coast = match track.on_beat(time) {
                Some(_) => self.config.coast.max(BEAT_COAST),
                None => self.config.coast,
            };
            if age <= coast + 1e-9 && self.moving(&track, time).is_some() {
                self.tracks.push(track);
            } else if let Some(beat) = track.beat {
                self.beats.push((beat, time));
            }
        }
        self.beats.retain(|b| time - b.1 <= REMEMBER);
    }

    /// It may be one that was out of sight, back on its line.
    fn recall(&mut self, track: &mut Track) {
        let Some(speed) = track.speed else {
            return;
        };
        let same = |b: &Beat| {
            let (first, last) = (track.history[0].1, track.history[track.history.len() - 1].1);
            let (a, b1) = (b.offset(first).0, b.offset(last).0);
            let way = (last.x - first.x).hypot(last.y - first.y);
            b.is_near(first, OFF_BEAT.0)
                && b.is_near(last, OFF_BEAT.0)
                && (a - b1).abs() > 0.9 * way
                && (0.7 * b.speed..1.4 * b.speed).contains(&speed)
        };
        if let Some(k) = self.beats.iter().position(|b| same(&b.0)) {
            track.beat = Some(self.beats.swap_remove(k).0);
        }
    }

    /// Whether the robot is in the way of an obstacle at `at`.
    fn is_held_up(&self, track: &Track, at: Point2D) -> bool {
        self.robot.is_some_and(|(p, radius)| {
            let size = track.history[track.history.len() - 1].2;
            (p.x - at.x).hypot(p.y - at.y) - radius - size < AWAITED
        })
    }

    /// Decides whether the obstacle has really gone somewhere. One that
    /// stops for longer than `coast` has to prove it again.
    fn note_travel(&self, track: &mut Track, time: f64) {
        let Some((at, velocity)) = track.state(time) else {
            return;
        };
        if velocity.0.hypot(velocity.1) >= self.config.min_speed {
            track.fast = time;
        } else if track.travelled && time - track.fast > self.config.coast {
            (track.start, track.travelled) = (at, false);
            let held_up = self.is_held_up(track, at);
            if let Some(beat) = track.beat.as_mut().filter(|_| !held_up) {
                beat.doubt = DOUBT.1;
            }
        }
        track.travelled |=
            (at.x - track.start.x).hypot(at.y - track.start.y) >= self.config.min_travel;
    }

    fn moving(&self, track: &Track, time: f64) -> Option<MovingObstacle> {
        let radius = track.history.iter().map(|h| h.2).fold(0.0, f64::max);
        if let Some(obstacle) = track.on_beat(time).filter(|_| track.travelled) {
            return Some(MovingObstacle { radius, ..obstacle });
        }
        let (position, velocity) = track.state(time)?;
        let fast = velocity.0.hypot(velocity.1) >= self.config.min_speed;
        (fast && track.travelled).then_some(MovingObstacle {
            position,
            velocity,
            // The side in view may be the narrow one.
            radius,
            turns: None,
        })
    }

    /// Moving obstacles, extrapolated to `time`.
    pub fn obstacles(&self, time: f64) -> Vec<MovingObstacle> {
        self.tracks
            .iter()
            .filter_map(|track| self.moving(track, time))
            .collect()
    }

    /// The lines that obstacles go up and down, as ends and the obstacle's
    /// radius, also of those that have been out of sight for up to ten minutes.
    pub fn lines(&self) -> impl Iterator<Item = (Point2D, Point2D, f64)> + '_ {
        let seen = self.tracks.iter().filter_map(|t| t.beat);
        seen.chain(self.beats.iter().map(|b| b.0))
            .map(|b| (b.from, b.to, b.radius))
    }

    /// Centre and bounding-box diagonal of each group of unknown obstacle
    /// cells. Cells up to `reach` apart belong together.
    fn groups(
        &self,
        mut open: Vec<bool>,
        width: usize,
        origin: Point2D,
        reach: usize,
        window: bool,
    ) -> Vec<(Point2D, f64)> {
        let height = open.len() / width;
        let offset = |a: f64, b: f64| ((a - b) / self.resolution).round() as i64;
        let (ox, oy) = (
            offset(origin.x, self.origin.x),
            offset(origin.y, self.origin.y),
        );
        let mapped = |i: usize| {
            let (x, y) = ((i % width) as i64 + ox, (i / width) as i64 + oy);
            (0..self.width as i64).contains(&x)
                && y >= 0
                && self.known.get(y as usize * self.width + x as usize) == Some(&true)
        };
        for (i, cell) in open.iter_mut().enumerate() {
            *cell = *cell && !mapped(i);
        }
        let mut groups = Vec::new();
        let mut stack = Vec::new();
        for start in 0..open.len() {
            if !std::mem::take(&mut open[start]) {
                continue;
            }
            stack.push(start);
            let (mut low, mut high) = ((usize::MAX, usize::MAX), (0, 0));
            while let Some(i) = stack.pop() {
                let (x, y) = (i % width, i / width);
                low = (low.0.min(x), low.1.min(y));
                high = (high.0.max(x + 1), high.1.max(y + 1));
                for j in neighbours(i, reach, width, open.len()) {
                    if std::mem::take(&mut open[j]) {
                        stack.push(j);
                    }
                }
            }
            // Cut off by the edge of the grid: its centre would seem to move
            // with the window.
            if window && (low.0 == 0 || low.1 == 0 || high.0 == width || high.1 == height) {
                continue;
            }
            let r = self.resolution;
            let centre = Point2D::new(
                origin.x + (low.0 + high.0) as f64 / 2.0 * r,
                origin.y + (low.1 + high.1) as f64 / 2.0 * r,
            );
            let size = ((high.0 - low.0) as f64).hypot((high.1 - low.1) as f64) * r;
            groups.push((centre, size));
        }
        groups
    }
}

/// The cells up to `reach` rows and columns from cell `i`.
fn neighbours(i: usize, reach: usize, width: usize, len: usize) -> impl Iterator<Item = usize> {
    let (x, y) = (i % width, i / width);
    let height = len / width;
    (y.saturating_sub(reach)..(y + reach + 1).min(height)).flat_map(move |ny| {
        (x.saturating_sub(reach)..(x + reach + 1).min(width))
            .map(move |nx| ny * width + nx)
            .filter(move |&j| j != i)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const N: usize = 60;

    fn grid(data: &[u8]) -> CostGrid<'_> {
        CostGrid::new(data, N, N, 0.05, Point2D::new(0.0, 0.0)).unwrap()
    }

    fn with_box(x: f64, y: f64) -> Vec<u8> {
        let mut data = vec![0u8; N * N];
        // A mapped wall and an unmapped 0.3 m box with its corner at (x, y).
        data[..N].fill(254);
        let (x, y) = ((x / 0.05).round() as usize, (y / 0.05).round() as usize);
        for row in y..y + 6 {
            data[row * N + x..row * N + x + 6].fill(254);
        }
        data
    }

    #[test]
    fn estimates_position_and_velocity() {
        let mut wall = vec![0u8; N * N];
        wall[..N].fill(254);
        let mut tracker =
            MovingObstacleTracker::new(MovingObstacleTrackerConfig::default(), &grid(&wall))
                .unwrap();
        for k in 0..8 {
            let time = 0.2 * f64::from(k);
            let data = with_box(0.2 + 0.4 * time, 1.0);
            tracker.update(&grid(&data), time).unwrap();
        }
        let found = tracker.obstacles(1.4);
        assert_eq!(found.len(), 1);
        let o = found[0];
        assert!((o.velocity.0 - 0.4).abs() < 0.06 && o.velocity.1.abs() < 1e-9);
        assert!((o.position.x - 0.91).abs() < 0.05 && (o.position.y - 1.15).abs() < 1e-9);
        assert!((o.radius - 0.15 * 2f64.sqrt()).abs() < 1e-9);
    }

    #[test]
    fn ignores_the_static_map_and_boxes_that_stand_still() {
        let mut wall = vec![0u8; N * N];
        wall[..N].fill(254);
        let mut tracker =
            MovingObstacleTracker::new(MovingObstacleTrackerConfig::default(), &grid(&wall))
                .unwrap();
        for k in 0..8 {
            tracker
                .update(&grid(&with_box(1.0, 1.0)), 0.2 * f64::from(k))
                .unwrap();
        }
        assert!(tracker.obstacles(1.4).is_empty());
        assert!(tracker
            .update(
                &CostGrid::new(&[0], 1, 1, 0.1, Point2D::new(0.0, 0.0)).unwrap(),
                2.0
            )
            .is_err());
    }

    #[test]
    fn works_through_a_window_that_moves_with_the_robot() {
        let mut wall = vec![0u8; N * N];
        wall[..N].fill(254);
        let mut tracker =
            MovingObstacleTracker::new(MovingObstacleTrackerConfig::default(), &grid(&wall))
                .unwrap();
        for k in 0..8usize {
            let time = 0.2 * k as f64;
            let data = with_box(1.0 + 0.25 * time, 0.5);
            // A 2 m window over the same world, one cell further each time.
            let window: Vec<u8> = (0..40)
                .flat_map(|y| data[y * N + k..y * N + k + 40].to_vec())
                .collect();
            let origin = Point2D::new(0.05 * k as f64, 0.0);
            let view = CostGrid::new(&window, 40, 40, 0.05, origin).unwrap();
            tracker.update(&view, time).unwrap();
        }
        let found = tracker.obstacles(1.4);
        assert_eq!(found.len(), 1);
        assert!((found[0].velocity.0 - 0.25).abs() < 0.03);
    }

    /// Hit points on the near sides of a mapped wall and of a box.
    fn scan(x: Option<f64>) -> Vec<Point2D> {
        let wall = (0..40).map(|i| Point2D::new(0.05 * f64::from(i) + 0.02, 0.02));
        let side = (0..7).map(|i| 0.05 * f64::from(i));
        let side = side.flat_map(|d| x.map(|x| Point2D::new(x + d, 4.0)));
        wall.chain(side).collect()
    }

    #[test]
    fn follows_scan_points_beyond_the_map_and_coasts_while_hidden() {
        let mut wall = vec![0u8; N * N];
        wall[..N].fill(254);
        let mut tracker =
            MovingObstacleTracker::new(MovingObstacleTrackerConfig::default(), &grid(&wall))
                .unwrap();
        let x = |time: f64| 1.0 + 0.4 * time;
        for k in 0..6 {
            let time = 0.2 * f64::from(k);
            tracker.update_scan(&scan(Some(x(time))), time);
        }
        // Hidden for 0.6 s: still where its course leads.
        for time in [1.2, 1.4, 1.6] {
            tracker.update_scan(&scan(None), time);
        }
        let found = tracker.obstacles(1.6);
        assert_eq!(found.len(), 1);
        assert!((found[0].velocity.0 - 0.4).abs() < 0.06);
        assert!((found[0].position.x - (x(1.6) + 0.15)).abs() < 0.08);
        // Back in view it is the same obstacle; hidden for good it is dropped.
        tracker.update_scan(&scan(Some(x(1.8))), 1.8);
        assert_eq!(tracker.obstacles(1.8).len(), 1);
        for k in 0..6 {
            tracker.update_scan(&[], 2.0 + 0.2 * f64::from(k));
        }
        assert!(tracker.obstacles(3.0).is_empty());
    }

    #[test]
    fn a_changing_view_of_a_standing_box_is_not_motion() {
        let empty = vec![0u8; N * N];
        let mut tracker =
            MovingObstacleTracker::new(MovingObstacleTrackerConfig::default(), &grid(&empty))
                .unwrap();
        // One side of a 0.3 m box comes into view bit by bit.
        for k in 0..8 {
            let seen: Vec<Point2D> = (0..=k.min(6))
                .map(|i| Point2D::new(1.02 + 0.05 * f64::from(i), 1.02))
                .collect();
            let time = 0.2 * f64::from(k);
            tracker.update_scan(&seen, time);
            assert!(tracker.obstacles(time).is_empty(), "at {time}");
        }
    }

    #[test]
    fn an_obstacle_that_stopped_has_to_set_off_again() {
        let empty = vec![0u8; N * N];
        let mut tracker =
            MovingObstacleTracker::new(MovingObstacleTrackerConfig::default(), &grid(&empty))
                .unwrap();
        let mut moving = Vec::new();
        for k in 0..40 {
            let time = 0.2 * f64::from(k);
            // 0.4 m/s, a stand of 4 s, 0.4 m/s again.
            let x = 0.5 + 0.4 * (time.min(1.4) + (time - 5.4).max(0.0));
            let side = (0..7).map(|i| Point2D::new(x + 0.05 * f64::from(i), 1.02));
            tracker.update_scan(&side.collect::<Vec<_>>(), time);
            moving.push(!tracker.obstacles(time).is_empty());
        }
        assert!(moving[4..7].iter().all(|m| *m), "{moving:?}");
        assert!(moving[14..27].iter().all(|m| !m), "{moving:?}");
        assert!(moving[33..].iter().all(|m| *m), "{moving:?}");
    }

    /// Up and down between x = 0.5 and 2.1 at 0.4 m/s.
    fn shuttle(time: f64) -> f64 {
        0.5 + fold(0.4 * time, 1.6)
    }

    fn after_shuttling(steps: u32, seen: impl Fn(f64) -> bool) -> MovingObstacleTracker {
        let empty = vec![0u8; N * N];
        let config = MovingObstacleTrackerConfig::default();
        let mut tracker = MovingObstacleTracker::new(config, &grid(&empty)).unwrap();
        for k in 0..steps {
            let time = 0.2 * f64::from(k);
            tracker.update_scan(&scan(seen(time).then(|| shuttle(time))), time);
        }
        tracker
    }

    #[test]
    fn knows_where_one_that_goes_up_and_down_turns_back() {
        // Turns at 4 s, 8 s, 12 s and 16 s.
        let tracker = after_shuttling(71, |_| true);
        let found = tracker.obstacles(14.0);
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(found[0].turns.is_some());
        for ahead in [0.0, 1.0, 2.0, 3.0, 4.0, 6.5] {
            let there = found[0].at(ahead);
            // The scan shows the side that is 0.3 m long.
            let error = there.x - (shuttle(14.0 + ahead) + 0.15);
            assert!(error.abs() < 0.15, "{ahead} s: {error}");
        }
        // Just after a turn it is not mistaken for one that stands.
        let found = after_shuttling(82, |_| true).obstacles(16.2);
        assert!(found.len() == 1 && found[0].velocity.0 > 0.3, "{found:?}");
        // Two turns do not tell that it goes on like that.
        let found = after_shuttling(51, |_| true).obstacles(10.0);
        assert!(found.len() == 1 && found[0].turns.is_none(), "{found:?}");
    }

    #[test]
    fn a_pose_that_is_off_for_a_moment_does_not_move_the_line() {
        // At 14 s all of the scan jumps by 0.4 m across the line.
        let after = |off: std::ops::Range<f64>| {
            let mut tracker = after_shuttling(70, |_| true);
            for k in 70..80 {
                let time = 0.2 * f64::from(k);
                let aside = if off.contains(&time) { 0.4 } else { 0.0 };
                let hits = scan(Some(shuttle(time))).into_iter();
                let hits: Vec<_> = hits.map(|p| Point2D::new(p.x, p.y + aside)).collect();
                tracker.update_scan(&hits, time);
            }
            tracker.lines().count()
        };
        assert_eq!(after(14.0..14.7), 1);
        // For longer it has really left it.
        assert_eq!(after(14.0..20.0), 0);
    }

    #[test]
    fn remembers_the_line_of_one_that_was_out_of_sight() {
        for back in [21.0, 26.0] {
            let tracker = after_shuttling(148, |t| !(14.0..back).contains(&t));
            let found = tracker.obstacles(29.4);
            assert!(found.len() == 1 && found[0].turns.is_some(), "{found:?}");
            assert!((found[0].at(2.0).x - shuttle(31.4) - 0.15).abs() < 0.12);
        }
    }

    #[test]
    fn a_turn_after_it_was_out_of_sight_counts() {
        // Seen turning at 4 s and 8 s, out of sight, and turning at 16 s.
        for (until, relied_on) in [(75, false), (86, true)] {
            let tracker = after_shuttling(until, |t| !(10.0..12.8).contains(&t));
            let time = 0.2 * f64::from(until - 1);
            let found = tracker.obstacles(time);
            assert_eq!(found.len(), 1, "{found:?}");
            assert_eq!(found[0].turns.is_some(), relied_on, "{time} {found:?}");
        }
    }

    #[test]
    fn still_relies_on_one_that_had_to_wait_for_the_robot() {
        // Held up at 1.3 m for 3 s on the way down, then it goes back up.
        let x = |time: f64| match time {
            t if t < 14.0 => shuttle(t),
            t if t < 17.0 => 1.3,
            t => shuttle(t - 15.0),
        };
        for (robot, relied_on) in [(1.0, true), (0.2, false)] {
            let empty = vec![0u8; N * N];
            let config = MovingObstacleTrackerConfig::default();
            let mut tracker = MovingObstacleTracker::new(config, &grid(&empty)).unwrap();
            tracker.set_robot(Point2D::new(robot, 4.0), 0.2);
            for k in 0..=94 {
                let time = 0.2 * f64::from(k);
                tracker.update_scan(&scan(Some(x(time))), time);
            }
            let found = tracker.obstacles(18.8);
            assert_eq!(found.len(), 1, "{found:?}");
            assert_eq!(found[0].turns.is_some(), relied_on, "{robot} {found:?}");
        }
    }

    #[test]
    fn does_not_rely_on_one_that_turns_anywhere() {
        // 1.6 m there, then back only 0.9 m.
        let x = |time: f64| {
            let way = (0.4 * time).rem_euclid(5.0);
            let parts = [(1.6, 1.0), (0.9, -1.0), (0.9, 1.0), (1.6, -1.0)];
            let mut left = way;
            parts.iter().fold(0.5, |x, (length, sign)| {
                let step = left.clamp(0.0, *length);
                left -= step;
                x + sign * step
            })
        };
        let empty = vec![0u8; N * N];
        let config = MovingObstacleTrackerConfig::default();
        let mut tracker = MovingObstacleTracker::new(config, &grid(&empty)).unwrap();
        for k in 0..250 {
            let time = 0.2 * f64::from(k);
            tracker.update_scan(&scan(Some(x(time))), time);
            // Until then it goes the same 0.9 m three times.
            let regular = tracker.obstacles(time).iter().any(|o| o.turns.is_some());
            assert!(time < 12.0 || !regular, "{time} s");
        }
        assert!(tracker.lines().next().is_some());
    }
}
