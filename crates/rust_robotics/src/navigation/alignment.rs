//! Corrects the localizer's pose by laying each scan over the map.
//!
//! A particle filter such as AMCL is often off by 10 cm and a degree or two:
//! enough to see walls where there are none and to pass too close to real
//! ones. Starting from its pose, a few steps of the iterative closest point
//! method bring the scan onto the walls of the map.

use nalgebra::{Matrix3, Vector3};
use rust_robotics_control::diff_drive_mppi::CostGrid;
use rust_robotics_control::regulated_pure_pursuit::unicycle_step;
use rust_robotics_core::{normalize_angle, Point2D, Pose2D};
use rust_robotics_planning::costmap::LETHAL_OBSTACLE;

/// Points of a scan that are used, at most and at least.
const POINTS: (usize, usize) = (180, 30);
/// How far a point may be from a wall to be drawn to it \[m\]: in the first
/// steps, and then.
const REACH: (f64, f64) = (0.5, 0.2);
/// Steps with the long reach, and all together.
const STEPS: (usize, usize) = (4, 12);
/// Weight of staying where the search began, as a share of the points. It
/// decides along a corridor, where the walls do not.
const PRIOR: f64 = 0.02;
/// The scan fits if this share of its points is this close to a wall \[m\].
const FIT: (f64, f64) = (0.6, 0.1);
/// Largest correction \[m\], \[rad\].
const LARGEST: (f64, f64) = (0.5, 0.35);
/// Longest time between updates over which the speeds are relied on \[s\].
const GAP: f64 = 0.3;
/// After so many scans that do not fit, the localizer is believed again.
const MISSES: u32 = 5;

/// A small rigid motion of the map: turned about its origin, then shifted.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Shift {
    x: f64,
    y: f64,
    yaw: f64,
}

impl Shift {
    const NONE: Self = Self {
        x: 0.0,
        y: 0.0,
        yaw: 0.0,
    };

    /// The one that takes `from` to `to`.
    fn between(from: Pose2D, to: Pose2D) -> Self {
        let yaw = normalize_angle(to.yaw - from.yaw);
        let (s, c) = yaw.sin_cos();
        Self {
            x: to.x - (c * from.x - s * from.y),
            y: to.y - (s * from.x + c * from.y),
            yaw,
        }
    }

    fn apply(&self, p: Pose2D) -> Pose2D {
        let (s, c) = self.yaw.sin_cos();
        Pose2D::new(
            c * p.x - s * p.y + self.x,
            s * p.x + c * p.y + self.y,
            normalize_angle(p.yaw + self.yaw),
        )
    }
}

/// `POINTS.0` of a scan's points at most.
pub(super) fn thinned(hits: &[Point2D]) -> Vec<Point2D> {
    let finite = |p: &&Point2D| p.x.is_finite() && p.y.is_finite();
    let step = hits.iter().filter(finite).count().div_ceil(POINTS.0).max(1);
    hits.iter().filter(finite).step_by(step).copied().collect()
}

/// `pose` after the motion of the map that takes `from` to `to`.
pub(super) fn moved_along(from: Pose2D, to: Pose2D, pose: Pose2D) -> Pose2D {
    Shift::between(from, to).apply(pose)
}

/// Lays scans over the map.
#[derive(Debug, Clone)]
pub(super) struct MapAligner {
    /// One bit for each cell with a wall, row by row.
    walls: Vec<u64>,
    width: usize,
    height: usize,
    resolution: f64,
    origin: Point2D,
    /// Cells within the long reach, nearest first, with their distance \[m\].
    around: Vec<(i32, i32, f64)>,
    correction: Shift,
    /// Scans since one that fitted.
    misses: u32,
    /// The corrected pose of the last update and its time, unless a scan has
    /// fitted since.
    last: Option<(Pose2D, f64)>,
}

impl MapAligner {
    pub(super) fn new(map: &CostGrid<'_>) -> Self {
        let mut aligner = Self {
            walls: Vec::new(),
            width: 0,
            height: 0,
            resolution: map.resolution(),
            origin: map.origin(),
            around: Vec::new(),
            correction: Shift::NONE,
            misses: MISSES,
            last: None,
        };
        let n = (REACH.0 / map.resolution()).ceil() as i32;
        for y in -n..=n {
            for x in -n..=n {
                let away = f64::from(x).hypot(f64::from(y)) * map.resolution();
                if away <= REACH.0 {
                    aligner.around.push((x, y, away));
                }
            }
        }
        aligner.around.sort_by(|a, b| a.2.total_cmp(&b.2));
        aligner.set_map(map);
        aligner
    }

    /// Exchange the map for one that shows other surroundings.
    pub(super) fn set_map(&mut self, map: &CostGrid<'_>) {
        self.walls.clear();
        self.walls.resize(map.data().len().div_ceil(64), 0);
        for (i, _) in map
            .data()
            .iter()
            .enumerate()
            .filter(|(_, &c)| c == LETHAL_OBSTACLE)
        {
            self.walls[i / 64] |= 1 << (i % 64);
        }
        (self.width, self.height) = (map.width(), map.data().len() / map.width().max(1));
        (self.resolution, self.origin) = (map.resolution(), map.origin());
    }

    /// The corrected pose for the localizer's `pose` at `time`, and speeds as
    /// reported.
    pub(super) fn update(&mut self, pose: Pose2D, speeds: (f64, f64), time: f64) -> Pose2D {
        if !(pose.x.is_finite() && pose.y.is_finite() && pose.yaw.is_finite()) {
            return pose;
        }
        if let Some((before, since)) = self.last.filter(|_| self.misses == 0) {
            // Until the next scan the speeds tell better how the robot moves:
            // the localizer's pose jumps when it changes its mind.
            let elapsed = time - since;
            if (0.0..GAP).contains(&elapsed) {
                let expected = unicycle_step(before, speeds.0, speeds.1, elapsed);
                let shift = Shift::between(pose, expected);
                if self.is_small(shift, pose) {
                    self.correction = shift;
                }
            }
        }
        let corrected = self.correction.apply(pose);
        self.last = Some((corrected, time));
        corrected
    }

    /// Lay a scan over the map. Returns the corrected pose of the sensor.
    pub(super) fn observe(&mut self, sensor: Pose2D, hits: &[Point2D]) -> Pose2D {
        let points = thinned(hits);
        let found = [self.correction, Shift::NONE]
            .into_iter()
            .map(|start| self.fit(start.apply(sensor), &points))
            .find_map(|pose| pose.filter(|p| self.is_small(Shift::between(sensor, *p), sensor)));
        if let Some(pose) = found {
            self.correction = Shift::between(sensor, pose);
            self.misses = 0;
            self.last = None;
        } else {
            self.misses = (self.misses + 1).min(MISSES);
            if self.misses == MISSES {
                self.correction = Shift::NONE;
            }
        }
        self.correction.apply(sensor)
    }

    fn is_small(&self, shift: Shift, at: Pose2D) -> bool {
        let to = shift.apply(at);
        (to.x - at.x).hypot(to.y - at.y) <= LARGEST.0 && shift.yaw.abs() <= LARGEST.1
    }

    /// Where the sensor must be for `points` to lie on walls; `None` if too
    /// few do.
    fn fit(&self, start: Pose2D, points: &[Point2D]) -> Option<Pose2D> {
        if points.len() < POINTS.1 {
            return None;
        }
        let pose = self.descend(start, points)?;
        let close = self.walls_near(pose, points, FIT.1).count();
        (close as f64 >= FIT.0 * points.len() as f64).then_some(pose)
    }

    /// Whether the last scan fitted.
    pub(super) fn fits(&self) -> bool {
        self.misses == 0
    }

    /// Share of `points` with a wall close by.
    pub(super) fn share(&self, pose: Pose2D, points: &[Point2D]) -> f64 {
        self.walls_near(pose, points, FIT.1).count() as f64 / points.len().max(1) as f64
    }

    /// The same, but only of those seen past no other wall.
    pub(super) fn clear_share(&self, pose: Pose2D, points: &[Point2D]) -> f64 {
        let clear = |p: &Point2D| {
            let long = (p.x - pose.x).hypot(p.y - pose.y);
            let steps = ((long - 3.0 * FIT.1) / self.resolution).max(0.0) as usize;
            (1..=steps).all(|k| {
                let f = k as f64 * self.resolution / long;
                let x = pose.x + f * (p.x - pose.x) - self.origin.x;
                let y = pose.y + f * (p.y - pose.y) - self.origin.y;
                let cell = |v: f64| (v / self.resolution).floor() as i64;
                !self.is_wall(cell(x), cell(y))
            })
        };
        let near = self.walls_near(pose, points, FIT.1);
        near.filter(|(at, _)| clear(at)).count() as f64 / points.len().max(1) as f64
    }

    /// The same, but with a wall only roughly near, for a first look.
    pub(super) fn rough_share(&self, pose: Pose2D, points: &[Point2D]) -> f64 {
        self.walls_near(pose, points, 2.5 * FIT.1).count() as f64 / points.len().max(1) as f64
    }

    /// Where the scan fits best from `start` on, and its share there.
    pub(super) fn settle(&self, start: Pose2D, points: &[Point2D]) -> (Pose2D, f64) {
        let pose = self.descend(start, points).unwrap_or(start);
        (pose, self.share(pose, points))
    }

    fn descend(&self, start: Pose2D, points: &[Point2D]) -> Option<Pose2D> {
        let mut pose = start;
        for step in 0..STEPS.1 {
            let reach = if step < STEPS.0 { REACH.0 } else { REACH.1 };
            let weight = PRIOR * points.len() as f64;
            let mut a = Matrix3::identity() * weight;
            let mut b = Vector3::new(
                start.x - pose.x,
                start.y - pose.y,
                normalize_angle(start.yaw - pose.yaw),
            ) * weight;
            for (p, (ex, ey, _)) in self.walls_near(pose, points, reach) {
                // It moves by (dx - ry * dyaw, dy + rx * dyaw).
                let (rx, ry) = (p.x - pose.x, p.y - pose.y);
                a += Matrix3::new(1.0, 0.0, -ry, 0.0, 1.0, rx, -ry, rx, rx * rx + ry * ry);
                b += Vector3::new(ex, ey, rx * ey - ry * ex);
            }
            let d = a.cholesky()?.solve(&b);
            pose = Pose2D::new(pose.x + d.x, pose.y + d.y, normalize_angle(pose.yaw + d.z));
            let still = d.x.hypot(d.y) < 1e-3 && d.z.abs() < 1e-3;
            if still && step >= STEPS.0 {
                break;
            }
        }
        Some(pose)
    }

    /// Those of `points` with a wall in `reach`, in map coordinates, and the
    /// way to the middle of its nearest cell with its approximate length.
    fn walls_near<'a>(
        &'a self,
        pose: Pose2D,
        points: &'a [Point2D],
        reach: f64,
    ) -> impl Iterator<Item = (Point2D, (f64, f64, f64))> + 'a {
        let (s, c) = pose.yaw.sin_cos();
        points.iter().filter_map(move |p| {
            let at = Point2D::new(pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y);
            let x = (at.x - self.origin.x) / self.resolution;
            let y = (at.y - self.origin.y) / self.resolution;
            let (i, j) = (x.floor() as i64, y.floor() as i64);
            let (dx, dy, away) = self
                .around
                .iter()
                .take_while(|o| o.2 <= reach)
                .find(|o| self.is_wall(i + i64::from(o.0), j + i64::from(o.1)))?;
            let ex = (i as f64 + f64::from(*dx) + 0.5 - x) * self.resolution;
            let ey = (j as f64 + f64::from(*dy) + 0.5 - y) * self.resolution;
            Some((at, (ex, ey, *away)))
        })
    }

    fn is_wall(&self, x: i64, y: i64) -> bool {
        if x < 0 || y < 0 || x >= self.width as i64 || y >= self.height as i64 {
            return false;
        }
        let i = y as usize * self.width + x as usize;
        self.walls[i / 64] >> (i % 64) & 1 == 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const N: usize = 160;

    /// Cells of 5 cm with walls where `wall` says.
    fn map(wall: impl Fn(usize, usize) -> bool) -> Vec<u8> {
        let cost = |i| {
            if wall(i % N, i / N) {
                LETHAL_OBSTACLE
            } else {
                0
            }
        };
        (0..N * N).map(cost).collect()
    }

    fn grid(data: &[u8]) -> CostGrid<'_> {
        CostGrid::new(data, N, N, 0.05, Point2D::new(0.0, 0.0)).unwrap()
    }

    /// A room of 8 m x 6 m with a cupboard.
    fn room() -> Vec<u8> {
        map(|x, y| {
            let cupboard = (100..115).contains(&x) && (70..85).contains(&y);
            !(2..N - 2).contains(&x) || y < 2 || (118..120).contains(&y) || cupboard
        })
    }

    /// What a scanner with a range of 6 m sees from `at`.
    fn hits(data: &[u8], at: Pose2D) -> Vec<Point2D> {
        let ray = |i: i32| {
            let angle = f64::from(i).to_radians();
            let (s, c) = (at.yaw + angle).sin_cos();
            let far = (1..1200).map(|k| 0.005 * f64::from(k)).find(|r| {
                let (x, y) = ((at.x + r * c) / 0.05, (at.y + r * s) / 0.05);
                x < 0.0
                    || y < 0.0
                    || data.get(y as usize * N + x as usize) == Some(&LETHAL_OBSTACLE)
            })?;
            Some(Point2D::new(far * angle.cos(), far * angle.sin()))
        };
        (0..360).filter_map(ray).collect()
    }

    fn off(p: Pose2D, q: Pose2D) -> (f64, f64) {
        let yaw = normalize_angle(p.yaw - q.yaw).abs();
        ((p.x - q.x).hypot(p.y - q.y), yaw)
    }

    #[test]
    fn finds_the_place_in_a_room() {
        let data = room();
        let aligner = MapAligner::new(&grid(&data));
        for (x, y, yaw) in [(2.0, 2.0, 0.3), (6.5, 4.0, -2.0), (4.0, 5.0, 1.5)] {
            let at = Pose2D::new(x, y, yaw);
            let seen = hits(&data, at);
            for (dx, dy, turned) in [(0.12, -0.1, 0.05), (-0.2, 0.1, -0.08), (0.0, 0.0, 0.0)] {
                let told = Pose2D::new(x + dx, y + dy, yaw + turned);
                let mut aligner = aligner.clone();
                // One scan brings it most of the way, the next ones the rest.
                let found = [(); 3].map(|()| aligner.observe(told, &seen));
                let (away, turned) = off(found[0], at);
                assert!(away < 0.05 && turned < 0.015, "{at:?} {found:?}");
                let (away, turned) = off(found[2], at);
                assert!(away < 0.02 && turned < 0.01, "{at:?} {found:?}");
            }
        }
    }

    #[test]
    fn keeps_the_localizers_word_along_a_corridor() {
        let data = map(|_, y| y == 40 || y == 80);
        let at = Pose2D::new(4.0, 3.0, 0.0);
        let told = Pose2D::new(4.1, 3.1, 0.03);
        let found = MapAligner::new(&grid(&data)).observe(told, &hits(&data, at));
        assert!((found.y - at.y).abs() < 0.03, "{found:?}");
        assert!(found.yaw.abs() < 0.01, "{found:?}");
        assert!((found.x - told.x).abs() < 0.05, "{found:?}");
    }

    #[test]
    fn does_not_follow_the_localizers_jumps() {
        let data = room();
        let mut aligner = MapAligner::new(&grid(&data));
        let at = Pose2D::new(3.0, 3.0, 0.0);
        let _ = aligner.observe(Pose2D::new(3.1, 3.0, 0.0), &hits(&data, at));
        let _ = aligner.update(Pose2D::new(3.1, 3.0, 0.0), (0.4, 0.0), 1.0);
        // It has driven 2 cm; the localizer makes it 15 cm to the side.
        let found = aligner.update(Pose2D::new(3.1, 3.15, 0.05), (0.4, 0.0), 1.05);
        let (away, turned) = off(found, Pose2D::new(3.02, 3.0, 0.0));
        assert!(away < 0.03 && turned < 0.01, "{found:?}");
    }

    #[test]
    fn believes_the_localizer_where_the_map_does_not_fit() {
        let data = room();
        let mut aligner = MapAligner::new(&grid(&data));
        let at = Pose2D::new(3.0, 3.0, 0.0);
        let told = Pose2D::new(3.1, 3.0, 0.0);
        assert_ne!(aligner.observe(told, &hits(&data, at)), told);
        // A crowd all around it.
        let crowd: Vec<Point2D> = (0..360)
            .map(|i| f64::from(i).to_radians())
            .map(|a| Point2D::new(a.cos(), a.sin()))
            .collect();
        for _ in 0..MISSES {
            let _ = aligner.observe(told, &crowd);
        }
        assert_eq!(aligner.observe(told, &crowd), told);
        assert_eq!(aligner.update(told, (0.0, 0.0), 2.0), told);
        assert_eq!(aligner.observe(told, &[]), told);
    }
}
