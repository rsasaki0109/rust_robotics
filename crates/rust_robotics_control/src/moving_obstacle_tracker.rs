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

/// A disc moving at constant velocity.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MovingObstacle {
    pub position: Point2D,
    /// Velocity along x and y \[m/s\].
    pub velocity: (f64, f64),
    pub radius: f64,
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
            let expected = track.state(time).map_or(last, |s| s.0);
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
            });
            track.history.push_back((time, centre, size / 2.0));
            // Keep enough to know the velocity when it was hidden for a while.
            while track.history.len() > 3 && time - track.history[0].0 > self.config.window + 1e-9 {
                track.history.pop_front();
            }
            self.note_travel(&mut track, time);
            self.tracks.push(track);
        }
        for track in old.into_iter().flatten() {
            let age = time - track.history[track.history.len() - 1].0;
            if age <= self.config.coast + 1e-9 && self.moving(&track, time).is_some() {
                self.tracks.push(track);
            }
        }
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
        }
        track.travelled |=
            (at.x - track.start.x).hypot(at.y - track.start.y) >= self.config.min_travel;
    }

    fn moving(&self, track: &Track, time: f64) -> Option<MovingObstacle> {
        let (position, velocity) = track.state(time)?;
        let fast = velocity.0.hypot(velocity.1) >= self.config.min_speed;
        (fast && track.travelled).then(|| MovingObstacle {
            position,
            velocity,
            // The side in view may be the narrow one.
            radius: track.history.iter().map(|h| h.2).fold(0.0, f64::max),
        })
    }

    /// Moving obstacles, extrapolated to `time`.
    pub fn obstacles(&self, time: f64) -> Vec<MovingObstacle> {
        self.tracks
            .iter()
            .filter_map(|track| self.moving(track, time))
            .collect()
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
}
