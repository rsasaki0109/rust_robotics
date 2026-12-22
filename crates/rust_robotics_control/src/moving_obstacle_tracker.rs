//! Finds moving obstacles in a sequence of cost grids.
//!
//! A costmap shows where obstacles are, not where they are going. This
//! tracker compares each new grid with the known static map, groups the
//! remaining obstacle cells, follows the groups from grid to grid and fits
//! their velocity, so that [`DiffDriveMppi`](crate::diff_drive_mppi::DiffDriveMppi)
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
    /// Groups wider than this are taken for unmapped structure \[m\].
    pub max_size: f64,
    /// Obstacle cells this close to a mapped one belong to the map \[m\];
    /// covers localization error.
    pub map_margin: f64,
}

impl Default for MovingObstacleTrackerConfig {
    fn default() -> Self {
        Self {
            gate: 0.5,
            window: 0.8,
            min_speed: 0.1,
            max_size: 1.2,
            map_margin: 0.05,
        }
    }
}

#[derive(Debug, Clone)]
struct Track {
    /// Time and centre, oldest first.
    history: VecDeque<(f64, Point2D)>,
    radius: f64,
}

impl Track {
    /// Least-squares line through the history: centre and velocity at `time`.
    fn state(&self, time: f64) -> Option<(Point2D, (f64, f64))> {
        if self.history.len() < 3 {
            return None;
        }
        let n = self.history.len() as f64;
        let mean = |f: &dyn Fn(&(f64, Point2D)) -> f64| self.history.iter().map(f).sum::<f64>() / n;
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
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(RoboticsError::InvalidParameter(format!(
                    "{name} must be positive and finite"
                )));
            }
        }
        let (data, width) = (static_map.data(), static_map.width());
        let mut known = vec![false; data.len()];
        let reach = (config.map_margin / static_map.resolution()).round() as usize;
        for (i, _) in data.iter().enumerate().filter(|(_, &c)| c == LETHAL_COST) {
            known[i] = true;
            for j in neighbours(i, reach, width, data.len()) {
                known[j] = true;
            }
        }
        Ok(Self {
            config,
            known,
            width,
            resolution: static_map.resolution(),
            origin: static_map.origin(),
            tracks: Vec::new(),
        })
    }

    /// Take in the grid observed at `time` \[s\].
    pub fn update(&mut self, grid: &CostGrid<'_>, time: f64) -> RoboticsResult<()> {
        if (grid.resolution() - self.resolution).abs() > 1e-9 {
            return Err(RoboticsError::InvalidParameter(
                "grid resolution differs from the static map".into(),
            ));
        }
        let mut old = std::mem::take(&mut self.tracks);
        for (centre, size) in self.groups(grid) {
            if size > self.config.max_size {
                continue;
            }
            let distance = |t: &Track| {
                let last = t.history[t.history.len() - 1].1;
                (last.x - centre.x).hypot(last.y - centre.y)
            };
            let nearest = (0..old.len())
                .filter(|&i| distance(&old[i]) <= self.config.gate)
                .min_by(|&a, &b| distance(&old[a]).total_cmp(&distance(&old[b])));
            let mut track = match nearest {
                Some(i) => old.swap_remove(i),
                None => Track {
                    history: VecDeque::new(),
                    radius: 0.0,
                },
            };
            track.history.push_back((time, centre));
            while time - track.history[0].0 > self.config.window + 1e-9 {
                track.history.pop_front();
            }
            track.radius = size / 2.0;
            self.tracks.push(track);
        }
        Ok(())
    }

    /// Moving obstacles, extrapolated to `time`.
    pub fn obstacles(&self, time: f64) -> Vec<MovingObstacle> {
        self.tracks
            .iter()
            .filter_map(|track| {
                let (position, velocity) = track.state(time)?;
                (velocity.0.hypot(velocity.1) >= self.config.min_speed).then_some(MovingObstacle {
                    position,
                    velocity,
                    radius: track.radius,
                })
            })
            .collect()
    }

    /// Centre and bounding-box diagonal of each group of unknown obstacle
    /// cells.
    fn groups(&self, grid: &CostGrid<'_>) -> Vec<(Point2D, f64)> {
        let (data, width) = (grid.data(), grid.width());
        let height = data.len() / width;
        let offset = |a: f64, b: f64| ((a - b) / self.resolution).round() as i64;
        let (ox, oy) = (
            offset(grid.origin().x, self.origin.x),
            offset(grid.origin().y, self.origin.y),
        );
        let mapped = |i: usize| {
            let (x, y) = ((i % width) as i64 + ox, (i / width) as i64 + oy);
            (0..self.width as i64).contains(&x)
                && y >= 0
                && self.known.get(y as usize * self.width + x as usize) == Some(&true)
        };
        let mut open: Vec<bool> = data
            .iter()
            .enumerate()
            .map(|(i, &c)| c == LETHAL_COST && !mapped(i))
            .collect();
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
                for j in neighbours(i, 1, width, open.len()) {
                    if std::mem::take(&mut open[j]) {
                        stack.push(j);
                    }
                }
            }
            // Cut off by the edge of the grid: its centre would seem to move
            // with the window.
            if low.0 == 0 || low.1 == 0 || high.0 == width || high.1 == height {
                continue;
            }
            let r = grid.resolution();
            let centre = Point2D::new(
                grid.origin().x + (low.0 + high.0) as f64 / 2.0 * r,
                grid.origin().y + (low.1 + high.1) as f64 / 2.0 * r,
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
}
