//! Log-odds occupancy grid built from LiDAR scans at known poses, e.g. the
//! node scans of [`crate::lidar_graph_slam::LidarGraphSlam`] at their
//! optimized poses.
//!
//! Every beam marks the cells it passes through as free and its end cell as
//! occupied (Bresenham ray tracing). The grid answers occupancy queries for
//! planning and provides a distance-to-nearest-obstacle field for scan
//! likelihoods ([`OccupancyGrid::distance_field`]).

use nalgebra::Vector2;
use rust_robotics_core::Pose2D;

use crate::scan_to_map::{beam_angle, transform_scan_to_world};

/// Log-odds down to which a cell is taken for free by [`GAP`]s alone.
const GAP_MOST: f32 = -0.8;
/// Taken to be free because the beams to both sides are.
const GAP: u8 = 1;
const MISS: u8 = 2;
const HIT: u8 = 3;

/// The cells one scan observed; a hit overrides a miss. Kept from scan to scan, with all
/// marks at zero in between.
#[derive(Debug, Clone, Default)]
struct ScanUpdate {
    width: usize,
    marks: Vec<u8>,
    touched: Vec<usize>,
}

impl ScanUpdate {
    fn sized(mut self, width: usize, height: usize) -> Self {
        self.width = width;
        self.marks.resize(width * height, 0);
        self
    }

    fn mark(&mut self, (x, y): (usize, usize), mark: u8) {
        self.mark_index(y * self.width + x, mark);
    }

    fn mark_index(&mut self, index: usize, mark: u8) {
        let known = &mut self.marks[index];
        if *known == 0 {
            self.touched.push(index);
        }
        *known = (*known).max(mark);
    }
}

/// Log-odds increments and thresholds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OccupancyConfig {
    /// Cell edge \[m\].
    pub resolution: f64,
    /// Log-odds added to the end cell of a beam.
    pub hit: f32,
    /// Log-odds added to cells a beam passes through (negative).
    pub miss: f32,
    /// Log-odds clamp, so a cell can still change its mind.
    pub clamp: f32,
    /// Cells above this log-odds are occupied.
    pub occupied_threshold: f32,
    /// Cells below this log-odds are free.
    pub free_threshold: f32,
}

impl Default for OccupancyConfig {
    fn default() -> Self {
        Self {
            resolution: 0.1,
            hit: 0.9,
            miss: -0.4,
            clamp: 5.0,
            occupied_threshold: 0.6,
            free_threshold: -0.3,
        }
    }
}

/// State of one cell.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CellState {
    Unknown,
    Free,
    Occupied,
}

/// Evidence applied to a cell after resolving all beams in one scan.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OccupancyEvidence {
    Hit,
    Miss,
}

/// One actual log-odds update. Each cell appears at most once per scan.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OccupancyCellUpdate {
    pub x: usize,
    pub y: usize,
    pub evidence: OccupancyEvidence,
    pub before: f32,
    pub after: f32,
}

/// A fixed-size log-odds occupancy grid over an axis-aligned world rectangle.
#[derive(Debug, Clone)]
pub struct OccupancyGrid {
    config: OccupancyConfig,
    origin: Vector2<f64>,
    width: usize,
    height: usize,
    log_odds: Vec<f32>,
    scratch: ScanUpdate,
}

impl OccupancyGrid {
    /// Creates an all-unknown grid covering `[min, max]` (world, meters).
    pub fn new(min: Vector2<f64>, max: Vector2<f64>, config: OccupancyConfig) -> Self {
        let resolution = config.resolution.max(1.0e-3);
        let width = (((max.x - min.x) / resolution).ceil() as usize).max(1);
        let height = (((max.y - min.y) / resolution).ceil() as usize).max(1);
        Self {
            config: OccupancyConfig {
                resolution,
                ..config
            },
            origin: min,
            width,
            height,
            log_odds: vec![0.0; width * height],
            scratch: ScanUpdate::default(),
        }
    }

    /// Builds a grid from body-frame scans taken at `poses`, sized to fit
    /// every pose and scan point plus `margin` meters.
    pub fn from_scans<'a>(
        scans: impl IntoIterator<Item = (Pose2D, &'a [Vector2<f64>])> + Clone,
        margin: f64,
        config: OccupancyConfig,
    ) -> Self {
        let mut min = Vector2::new(f64::INFINITY, f64::INFINITY);
        let mut max = Vector2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        for (pose, scan) in scans.clone() {
            let origin = Vector2::new(pose.x, pose.y);
            min = min.inf(&origin);
            max = max.sup(&origin);
            for point in transform_scan_to_world(scan, pose) {
                min = min.inf(&point);
                max = max.sup(&point);
            }
        }
        if !min.x.is_finite() {
            min = Vector2::zeros();
            max = Vector2::zeros();
        }
        let margin = Vector2::new(margin, margin);
        let mut grid = Self::new(min - margin, max + margin, config);
        for (pose, scan) in scans {
            grid.insert_scan(pose, scan);
        }
        grid
    }

    /// Cell edge \[m\].
    pub fn resolution(&self) -> f64 {
        self.config.resolution
    }

    /// Length of the grid's diagonal \[m\].
    fn diagonal(&self) -> f64 {
        (self.width as f64).hypot(self.height as f64) * self.config.resolution
    }

    /// `(width, height)` in cells.
    pub fn size(&self) -> (usize, usize) {
        (self.width, self.height)
    }

    /// World position of the grid corner (cell `(0, 0)`'s lower-left corner).
    pub fn origin(&self) -> Vector2<f64> {
        self.origin
    }

    /// Cell containing `point`, if inside the grid.
    pub fn cell_of(&self, point: Vector2<f64>) -> Option<(usize, usize)> {
        // From zero on, a cast to an integer rounds down.
        let x = (point.x - self.origin.x) / self.config.resolution;
        let y = (point.y - self.origin.y) / self.config.resolution;
        (x >= 0.0 && y >= 0.0 && (x as usize) < self.width && (y as usize) < self.height)
            .then_some((x as usize, y as usize))
    }

    /// World center of cell `(x, y)`.
    pub fn cell_center(&self, x: usize, y: usize) -> Vector2<f64> {
        self.origin
            + Vector2::new(
                (x as f64 + 0.5) * self.config.resolution,
                (y as f64 + 0.5) * self.config.resolution,
            )
    }

    /// Log-odds of cell `(x, y)` being occupied (0 = unknown).
    pub fn log_odds(&self, x: usize, y: usize) -> f32 {
        self.log_odds[y * self.width + x]
    }

    /// State of cell `(x, y)`.
    pub fn state(&self, x: usize, y: usize) -> CellState {
        let value = self.log_odds[y * self.width + x];
        if value > self.config.occupied_threshold {
            CellState::Occupied
        } else if value < self.config.free_threshold {
            CellState::Free
        } else {
            CellState::Unknown
        }
    }

    /// State of the cell containing `point` (`Unknown` outside the grid).
    pub fn state_at(&self, point: Vector2<f64>) -> CellState {
        self.cell_of(point)
            .map_or(CellState::Unknown, |(x, y)| self.state(x, y))
    }

    /// World centers of every occupied cell.
    pub fn occupied_points(&self) -> Vec<Vector2<f64>> {
        (0..self.height)
            .flat_map(|y| (0..self.width).map(move |x| (x, y)))
            .filter(|&(x, y)| self.state(x, y) == CellState::Occupied)
            .map(|(x, y)| self.cell_center(x, y))
            .collect()
    }

    /// Integrates one body-frame scan taken at `pose`. Each cell is updated
    /// at most once per scan, and a hit wins over a miss, so a wall cell is
    /// not erased by neighboring beams that graze it.
    pub fn insert_scan(&mut self, pose: Pose2D, scan_body: &[Vector2<f64>]) {
        self.insert_scan_observed(pose, scan_body, |_| {});
    }

    /// Integrates a sparse return scan and records the updates actually
    /// applied, including clamping. Missing observations produce no updates;
    /// use [`Self::insert_ranges`] for a full range scan with no-return beams.
    pub fn insert_scan_with_trace(
        &mut self,
        pose: Pose2D,
        scan_body: &[Vector2<f64>],
    ) -> Vec<OccupancyCellUpdate> {
        let mut trace = Vec::new();
        self.insert_scan_observed(pose, scan_body, |update| trace.push(update));
        trace
    }

    fn insert_scan_observed(
        &mut self,
        pose: Pose2D,
        scan_body: &[Vector2<f64>],
        observe: impl FnMut(OccupancyCellUpdate),
    ) {
        let Some(start) = self.cell_of(Vector2::new(pose.x, pose.y)) else {
            return;
        };
        let mut update = std::mem::take(&mut self.scratch).sized(self.width, self.height);
        for point in transform_scan_to_world(scan_body, pose) {
            let Some(end) = self.cell_of(point) else {
                continue;
            };
            self.walk(&mut update, start, end, MISS);
            update.mark(end, HIT);
        }
        self.apply_observed(update, observe);
    }

    /// Integrates a full 360° range scan taken at `pose` (beam order of
    /// [`crate::scan_to_map::ray_cast_ranges`]). Beams without a return
    /// (non-finite or beyond `max_range`) still clear the cells out to
    /// `max_range`, so open space becomes known free instead of unknown (NaN
    /// beams are skipped entirely, e.g. ones that hit a moving object), and
    /// free-only sub-rays fill the angular gaps between beams so far cells are
    /// not left as unknown speckles (which would look like frontiers). Those do not
    /// wipe out what a beam has hit there.
    pub fn insert_ranges(&mut self, pose: Pose2D, ranges: &[f64], max_range: f64) {
        let count = ranges.len();
        let beams = ranges.iter().enumerate();
        let beams: Vec<(f64, f64)> = beams.map(|(k, r)| (beam_angle(k, count), *r)).collect();
        self.insert_beams(pose, &beams, max_range);
    }

    /// The same for beams whose angles are not quite equally spaced: angle and range of
    /// each, one for every sector of a full turn in the order of
    /// [`insert_ranges`](Self::insert_ranges). The wall is put where the beam met it, not
    /// in the middle of the sector: at 10 m and one degree that can be 9 cm to the side.
    pub fn insert_beams(&mut self, pose: Pose2D, beams: &[(f64, f64)], max_range: f64) {
        let Some(start) = self.cell_of(Vector2::new(pose.x, pose.y)) else {
            return;
        };
        // No ray can usefully reach past the grid; this also bounds the
        // sub-ray count for an unlimited (infinite) `max_range`.
        let max_range = max_range.min(self.diagonal());
        let count = beams.len();
        let spacing = std::f64::consts::TAU / count.max(1) as f64;
        // Half-cell ray spacing at max range: 8-connected lines one cell
        // apart can leave moiré gaps between them.
        let sub_rays =
            ((2.0 * max_range * spacing / self.config.resolution).ceil() as usize).max(1);
        let begin_of_all = self.config.resolution / (4.0 * spacing / sub_rays as f64);
        let mut update = std::mem::take(&mut self.scratch).sized(self.width, self.height);
        for (beam, &(own, range)) in beams.iter().enumerate() {
            if range.is_nan() {
                continue;
            }
            let hit = range.is_finite() && range <= max_range;
            let reach = if hit { range } else { max_range };
            let center = pose.yaw + beam_angle(beam, count);
            // Sub-rays span the half-open sector around the beam. The one in the middle
            // is the beam itself, unless that is somewhere else in the sector.
            let aside = (pose.yaw + own - center).abs() > 0.25 * spacing / sub_rays as f64;
            for sub in (0..sub_rays).filter(|sub| aside || *sub != sub_rays / 2) {
                // They stop a cell short of a wall they may not actually reach.
                let length = if hit {
                    (reach - self.config.resolution).max(0.0)
                } else {
                    reach
                };
                // Close to the robot fewer of them already touch every cell: every second
                // one begins where the others are half a cell apart, and so on.
                let every = (beam * sub_rays + sub).trailing_zeros().min(30);
                let far = begin_of_all / f64::from(1_u32 << every);
                if far >= length {
                    continue;
                }
                let turn = (sub as f64 + 0.5) / sub_rays as f64 - 0.5;
                let (sin, cos) = (center + spacing * turn).sin_cos();
                let at = |r: f64| Vector2::new(pose.x + r * cos, pose.y + r * sin);
                let begin = self.cell_of(at(far)).unwrap_or(start);
                if let Some((end, _)) = self.last_cell_along(at, length) {
                    self.walk(&mut update, begin, end, GAP);
                    update.mark(end, GAP);
                }
            }
            let (sin, cos) = (pose.yaw + own).sin_cos();
            let at = |r: f64| Vector2::new(pose.x + r * cos, pose.y + r * sin);
            if let Some((end, whole)) = self.last_cell_along(at, reach) {
                self.walk(&mut update, start, end, MISS);
                update.mark(end, if hit && whole { HIT } else { MISS });
            }
        }
        self.apply(update);
    }

    /// The last grid cell on a ray of `length`, and whether that is the end of the ray.
    fn last_cell_along(
        &self,
        at: impl Fn(f64) -> Vector2<f64>,
        length: f64,
    ) -> Option<((usize, usize), bool)> {
        if let Some(cell) = self.cell_of(at(length)) {
            return Some((cell, true));
        }
        let steps = (length / self.config.resolution).ceil() as usize;
        (0..steps).rev().find_map(|step| {
            let cell = self.cell_of(at(length * step as f64 / steps as f64))?;
            Some((cell, false))
        })
    }

    /// Applies one scan's marks: +hit on hit cells, +miss on the others.
    fn apply(&mut self, update: ScanUpdate) {
        self.apply_observed(update, |_| {});
    }

    fn apply_observed(
        &mut self,
        mut update: ScanUpdate,
        mut observe: impl FnMut(OccupancyCellUpdate),
    ) {
        let clamp = self.config.clamp;
        for index in update.touched.drain(..) {
            let mark = std::mem::take(&mut update.marks[index]);
            // Between two beams there is room for the leg of a chair. What was seen there
            // is wiped out only by a beam that goes through it.
            let known = self.log_odds[index];
            if mark == GAP && !(GAP_MOST..=0.0).contains(&known) {
                continue;
            }
            let delta = if mark == HIT {
                self.config.hit
            } else {
                self.config.miss
            };
            let cell = &mut self.log_odds[index];
            let before = *cell;
            *cell = (*cell + delta).clamp(-clamp, clamp);
            observe(OccupancyCellUpdate {
                x: index % self.width,
                y: index / self.width,
                evidence: if mark == HIT {
                    OccupancyEvidence::Hit
                } else {
                    OccupancyEvidence::Miss
                },
                before,
                after: *cell,
            });
        }
        self.scratch = update;
    }

    /// Marks every cell from `start` up to (not including) `end` as free.
    fn walk(&self, update: &mut ScanUpdate, start: (usize, usize), end: (usize, usize), mark: u8) {
        let (mut x, mut y) = (start.0 as i64, start.1 as i64);
        let (x1, y1) = (end.0 as i64, end.1 as i64);
        let (dx, dy) = ((x1 - x).abs(), -(y1 - y).abs());
        let (sx, sy) = (if x < x1 { 1 } else { -1 }, if y < y1 { 1 } else { -1 });
        let mut error = dx + dy;
        let mut index = start.1 * self.width + start.0;
        let row = if sy > 0 {
            self.width
        } else {
            self.width.wrapping_neg()
        };
        while (x, y) != (x1, y1) {
            update.mark_index(index, mark);
            let doubled = 2 * error;
            if doubled >= dy {
                error += dy;
                x += sx;
                index = index.wrapping_add_signed(sx as isize);
            }
            if doubled <= dx {
                error += dx;
                y += sy;
                index = index.wrapping_add(row);
            }
        }
    }

    /// Distance \[m\] from every cell center to the nearest occupied cell
    /// center (two-pass chamfer approximation, exact along axes and
    /// diagonals), capped at `max_distance`. Row-major, `width × height`.
    pub fn distance_field(&self, max_distance: f64) -> Vec<f32> {
        let resolution = self.config.resolution as f32;
        let cap = max_distance as f32;
        let mut field: Vec<f32> = (0..self.width * self.height)
            .map(|index| {
                let (x, y) = (index % self.width, index / self.width);
                if self.state(x, y) == CellState::Occupied {
                    0.0
                } else {
                    cap
                }
            })
            .collect();
        let straight = resolution;
        let diagonal = resolution * std::f32::consts::SQRT_2;
        let (w, h) = (self.width as i64, self.height as i64);
        let relax = |field: &mut [f32], x: i64, y: i64, offsets: &[(i64, i64, f32)]| {
            let index = (y * w + x) as usize;
            for &(dx, dy, cost) in offsets {
                let (nx, ny) = (x + dx, y + dy);
                if nx >= 0 && ny >= 0 && nx < w && ny < h {
                    let candidate = field[(ny * w + nx) as usize] + cost;
                    if candidate < field[index] {
                        field[index] = candidate;
                    }
                }
            }
        };
        let forward = [
            (-1, 0, straight),
            (0, -1, straight),
            (-1, -1, diagonal),
            (1, -1, diagonal),
        ];
        let backward = [
            (1, 0, straight),
            (0, 1, straight),
            (1, 1, diagonal),
            (-1, 1, diagonal),
        ];
        for y in 0..h {
            for x in 0..w {
                relax(&mut field, x, y, &forward);
            }
        }
        for y in (0..h).rev() {
            for x in (0..w).rev() {
                relax(&mut field, x, y, &backward);
            }
        }
        for value in &mut field {
            *value = value.min(cap);
        }
        field
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scan_to_map::{ranges_to_points, ray_cast_ranges, LineSegment};

    fn room() -> Vec<LineSegment> {
        let c = [
            Vector2::new(-3.0, -2.0),
            Vector2::new(3.0, -2.0),
            Vector2::new(3.0, 2.0),
            Vector2::new(-3.0, 2.0),
        ];
        (0..4)
            .map(|i| LineSegment::new(c[i], c[(i + 1) % 4]))
            .collect()
    }

    fn room_grid() -> OccupancyGrid {
        let pose = Pose2D::new(0.0, 0.0, 0.3);
        let scan = ranges_to_points(&ray_cast_ranges(pose, &room(), 360, 10.0));
        OccupancyGrid::from_scans([(pose, scan.as_slice())], 0.5, OccupancyConfig::default())
    }

    #[test]
    fn beams_leave_few_holes_between_them() {
        let (low, high) = (Vector2::new(-9.0, -9.0), Vector2::new(9.0, 9.0));
        let config = OccupancyConfig {
            resolution: 0.05,
            ..Default::default()
        };
        // Counts that make the gaps uneven from one sector to the next, and beams that
        // are not in the middle of theirs.
        for (count, aside) in [(360, 0.0), (360, 0.4), (270, -0.4), (181, 0.3)] {
            let mut grid = OccupancyGrid::new(low, high, config);
            let beams: Vec<(f64, f64)> = (0..count)
                .map(|k| beam_angle(k, count) + aside * std::f64::consts::TAU / count as f64)
                .map(|angle| (angle, f64::INFINITY))
                .collect();
            let pose = Pose2D::new(0.013, -0.021, 0.3);
            grid.insert_beams(pose, &beams, 8.0);
            let (width, height) = grid.size();
            let unknown = (0..width * height)
                .map(|i| (i % width, i / width))
                .filter(|&(x, y)| {
                    let p = grid.cell_center(x, y);
                    (p.x - pose.x).hypot(p.y - pose.y) < 7.9 && grid.log_odds(x, y) == 0.0
                })
                .count();
            // Of 78,000 cells. A few are left out, as a line of cells is not quite the ray.
            assert!(unknown < 1900, "{unknown} holes with {count} beams");
        }
    }

    fn grid_4m() -> OccupancyGrid {
        let low = Vector2::new(-2.05, -2.05);
        OccupancyGrid::new(low, -low, OccupancyConfig::default())
    }

    #[test]
    fn the_leg_of_a_chair_stays_on_the_map() {
        // Three times the leg is hit; then the beams go by on both sides of it.
        let mut grid = grid_4m();
        let (mut near, wide) = (vec![1.8; 36], vec![1.8; 36]);
        near[18] = 1.0;
        let leg = Vector2::new(1.0, 0.0);
        let start = Pose2D::origin();
        for _ in 0..3 {
            grid.insert_ranges(start, &near, 1.9);
        }
        let turned = Pose2D::new(0.0, 0.0, 5.0_f64.to_radians());
        for _ in 0..20 {
            grid.insert_ranges(turned, &wide, 1.9);
        }
        let (x, y) = grid.cell_of(leg).unwrap();
        assert_eq!(grid.state(x, y), CellState::Occupied);
        // A beam through it does take it away.
        for _ in 0..20 {
            grid.insert_ranges(start, &wide, 1.9);
        }
        assert_eq!(grid.state(x, y), CellState::Free);
    }

    #[test]
    fn a_wall_is_where_the_beam_met_it() {
        let mut grid = grid_4m();
        let mut beams: Vec<(f64, f64)> = (0..36).map(|k| (beam_angle(k, 36), f64::NAN)).collect();
        // At the edge of its sector of ten degrees.
        let angle = beams[18].0 + 4.9_f64.to_radians();
        beams[18] = (angle, 1.5);
        grid.insert_beams(Pose2D::origin(), &beams, 1.9);
        let wall = Vector2::new(1.5 * angle.cos(), 1.5 * angle.sin());
        let (x, y) = grid.cell_of(wall).unwrap();
        assert_eq!(grid.state(x, y), CellState::Occupied);
    }

    #[test]
    fn sparse_trace_matches_legacy_cells_transforms_and_clamps() {
        let mut traced = OccupancyGrid::new(
            Vector2::zeros(),
            Vector2::new(8.0, 8.0),
            OccupancyConfig {
                resolution: 0.5,
                ..OccupancyConfig::default()
            },
        );
        let mut legacy = traced.clone();
        let pose = Pose2D::new(2.25, 2.25, std::f64::consts::FRAC_PI_2);
        let scan = [
            Vector2::new(3.0, 0.0),
            Vector2::new(2.0, -1.0),
            Vector2::new(99.0, 0.0),
        ];
        for _ in 0..20 {
            let before = traced.log_odds.clone();
            let updates = traced.insert_scan_with_trace(pose, &scan);
            legacy.insert_scan(pose, &scan);
            assert_eq!(traced.log_odds, legacy.log_odds);
            let mut seen = std::collections::BTreeSet::new();
            for u in updates {
                let index = u.y * 16 + u.x;
                assert!(seen.insert(index));
                assert_eq!(u.before, before[index]);
                assert_eq!(u.after, traced.log_odds[index]);
                let delta = if u.evidence == OccupancyEvidence::Hit {
                    0.9
                } else {
                    -0.4
                };
                assert_eq!(u.after, (u.before + delta).clamp(-5.0, 5.0));
            }
            for (index, value) in before.iter().enumerate() {
                if !seen.contains(&index) {
                    assert_eq!(*value, traced.log_odds[index]);
                }
            }
        }
        assert_eq!(traced.log_odds(4, 10), 5.0);
        let before = traced.log_odds.clone();
        assert!(traced.insert_scan_with_trace(pose, &[]).is_empty());
        assert!(traced
            .insert_scan_with_trace(Pose2D::new(-1.0, 0.0, 0.0), &scan)
            .is_empty());
        assert_eq!(before, traced.log_odds);
    }

    #[test]
    fn sparse_trace_resolves_hits_once_even_with_duplicates_and_grazing_beams() {
        let mut grid = OccupancyGrid::new(
            Vector2::zeros(),
            Vector2::new(12.0, 8.0),
            OccupancyConfig {
                resolution: 0.5,
                ..OccupancyConfig::default()
            },
        );
        let pose = Pose2D::new(2.25, 4.25, 0.0);
        let scan = [Vector2::new(4.0, 0.0), Vector2::new(7.0, 0.2)];
        let mut duplicated = grid.clone();
        for step in 1..=10 {
            let trace = grid.insert_scan_with_trace(pose, &scan);
            let other =
                duplicated.insert_scan_with_trace(pose, &[scan[0], scan[1], scan[0], scan[1]]);
            assert_eq!(trace, other);
            assert_eq!(grid.log_odds, duplicated.log_odds);
            let hits: Vec<_> = trace.iter().filter(|u| (u.x, u.y) == (12, 8)).collect();
            assert_eq!(hits.len(), 1);
            assert_eq!(hits[0].evidence, OccupancyEvidence::Hit);
            assert!(hits[0].after >= hits[0].before);
            if step >= 6 {
                assert_eq!(hits[0].after, 5.0);
            }
        }
    }

    #[test]
    fn walls_are_occupied_inside_is_free_outside_is_unknown() {
        let grid = room_grid();
        assert_eq!(grid.state_at(Vector2::new(3.0, 0.5)), CellState::Occupied);
        assert_eq!(grid.state_at(Vector2::new(-1.0, 2.0)), CellState::Occupied);
        assert_eq!(grid.state_at(Vector2::new(1.0, 0.5)), CellState::Free);
        assert_eq!(grid.state_at(Vector2::new(0.0, 0.0)), CellState::Free);
        assert_eq!(grid.state_at(Vector2::new(3.4, 0.0)), CellState::Unknown);
        assert_eq!(grid.state_at(Vector2::new(50.0, 0.0)), CellState::Unknown);
    }

    #[test]
    fn occupied_points_lie_on_the_walls() {
        let grid = room_grid();
        let points = grid.occupied_points();
        assert!(points.len() > 100);
        for point in points {
            let to_wall = (3.0 - point.x.abs()).min(2.0 - point.y.abs()).abs();
            assert!(to_wall < 0.15, "{point:?}");
        }
    }

    #[test]
    fn beams_without_a_return_clear_open_space() {
        // Only the wall at x = 3 is in range; every other beam has no return.
        let wall = [LineSegment::new(
            Vector2::new(3.0, -1.0),
            Vector2::new(3.0, 1.0),
        )];
        let pose = Pose2D::new(0.0, 0.0, 0.0);
        let ranges = ray_cast_ranges(pose, &wall, 360, 5.0);
        let mut grid = OccupancyGrid::new(
            Vector2::new(-6.0, -6.0),
            Vector2::new(6.0, 6.0),
            OccupancyConfig::default(),
        );
        grid.insert_ranges(pose, &ranges, 5.0);
        // The wall lies on a cell boundary; its hits land on either side.
        let wall_cells = [Vector2::new(2.95, 0.35), Vector2::new(3.05, 0.35)];
        assert!(wall_cells
            .iter()
            .any(|point| grid.state_at(*point) == CellState::Occupied));
        assert_eq!(grid.state_at(Vector2::new(-4.0, 0.0)), CellState::Free);
        assert_eq!(grid.state_at(Vector2::new(0.0, 4.5)), CellState::Free);
        assert_eq!(grid.state_at(Vector2::new(-5.5, 0.0)), CellState::Unknown);
        assert_eq!(grid.state_at(Vector2::new(4.0, 0.0)), CellState::Unknown);
    }

    #[test]
    fn an_unlimited_max_range_is_bounded_by_the_grid() {
        let pose = Pose2D::new(0.0, 0.0, 0.0);
        let mut grid = OccupancyGrid::new(
            Vector2::new(-6.0, -6.0),
            Vector2::new(6.0, 6.0),
            OccupancyConfig::default(),
        );
        // No returns at all, no range limit: clears the whole grid, and returns.
        grid.insert_ranges(pose, &[f64::INFINITY; 90], f64::INFINITY);
        assert_eq!(grid.state_at(Vector2::new(-5.5, 0.0)), CellState::Free);
        assert_eq!(grid.state_at(Vector2::new(5.5, 5.5)), CellState::Free);
    }

    #[test]
    fn distance_field_grows_away_from_walls() {
        let grid = room_grid();
        let field = grid.distance_field(2.0);
        let (w, _) = grid.size();
        let at = |p: Vector2<f64>| {
            let (x, y) = grid.cell_of(p).unwrap();
            field[y * w + x]
        };
        assert_eq!(at(Vector2::new(3.0, 0.5)), 0.0);
        let one_meter = at(Vector2::new(2.0, 0.0));
        assert!((one_meter - 1.0).abs() < 0.15, "{one_meter}");
        assert!(at(Vector2::new(0.0, 0.0)) > 1.8);
    }
}
