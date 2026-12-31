//! An earlier map that is gone on with: where the robot is on it, and what of it still
//! holds.

use nalgebra::{Matrix2, Matrix3, Vector2};
use rust_robotics_slam::lidar_graph_slam::LidarGraphSlam;
use rust_robotics_slam::lidar_occupancy::{CellState, OccupancyGrid};
use rust_robotics_slam::scan_to_map::{compose_pose, relative_pose};

use super::super::locate::Locator;
use super::super::{OccupancyMap, Scan};
use rust_robotics_core::{Point2D, Pose2D, RoboticsResult};

/// Evidence against a wall of the earlier map for it to be taken away: beams have to go
/// through it, not only by both of its sides.
const GONE: f32 = -1.3;
/// Evidence for something where the earlier map is free: about three scans. Somebody who
/// walks by is not that long in one place.
const NEW: f32 = 2.0;
/// What a scan that fits the earlier map says about where it was taken \[m\], \[rad\].
/// Less along directions that fewer of its points than this share say something about.
const SPREAD: (f64, f64) = (0.03, 0.01);
const FIRM: f64 = 0.1;
/// The graph is optimized if it is off by more than this \[m\], \[rad\].
const OFF: (f64, f64) = (0.05, 0.01);
/// The place on the map may differ from that by the scans since by so much \[m\], \[rad\],
/// and so much for each metre since it was last known. Else it is a room that looks the
/// same.
const APART: (f64, f64) = (0.2, 0.05);
const DRIFT: (f64, f64) = (0.05, 0.005);
/// Known at so many nodes it is not mistaken.
const SURE: usize = 10;
/// Before that it may turn out to be elsewhere, if all that was seen fits so many times
/// better there: a new room may look like one on the map.
const BETTER: f64 = 1.3;
/// Of the points of a scan that many are looked at for this, and a wall may be so many
/// cells away.
const LOOKED_AT: (usize, i64) = (60, 2);

#[derive(Debug)]
pub(super) struct Earlier {
    cells: Vec<CellState>,
    width: usize,
    height: usize,
    pub(super) resolution: f64,
    pub(super) origin: Point2D,
    /// Its odometry is the pose of the matcher.
    locator: Locator,
    /// Nodes whose place on it is known, and the way since the last scan that fitted.
    nodes: usize,
    since: f64,
}

impl Earlier {
    pub(super) fn new(map: &OccupancyMap<'_>) -> RoboticsResult<Self> {
        let cells = map.cells.iter().map(|c| match *c {
            0..=25 => CellState::Free,
            c if c >= 65 => CellState::Occupied,
            _ => CellState::Unknown,
        });
        Ok(Self {
            locator: Locator::new(map)?,
            cells: cells.collect(),
            width: map.width,
            height: map.height,
            resolution: map.resolution,
            origin: map.origin,
            nodes: 0,
            since: 0.0,
        })
    }

    pub(super) fn corners(&self) -> [Vector2<f64>; 2] {
        let low = Vector2::new(self.origin.x, self.origin.y);
        let size = Vector2::new(self.width as f64, self.height as f64);
        [low, low + size * self.resolution]
    }

    /// Whether the last scan fitted it.
    pub(super) fn fits(&self) -> bool {
        self.nodes > 0 && self.since == 0.0
    }

    /// The robot is there on the map while the matcher has it at `front`.
    pub(super) fn place(&mut self, pose: Pose2D, front: Pose2D) {
        self.locator.place(pose, front);
        (self.nodes, self.since) = (0, 0.0);
    }

    /// It was drawn just now, and the matcher begins anew at this pose on it.
    pub(super) fn go_on_at(&mut self, pose: Pose2D) {
        self.place(pose, pose);
        self.nodes = SURE;
    }

    /// How well all that was seen fits the map if the graph is moved `by`: points at walls
    /// less those where it is free. What is on no map says nothing.
    fn score(&self, slam: &LidarGraphSlam, by: Pose2D) -> f64 {
        let mut score = 0.0;
        for (k, pose) in slam.node_poses().into_iter().enumerate() {
            let (pose, scan) = (compose_pose(by, pose), slam.node_scan(k).unwrap_or(&[]));
            let (sin, cos) = pose.yaw.sin_cos();
            for p in scan.iter().step_by(scan.len().div_ceil(LOOKED_AT.0).max(1)) {
                let x = pose.x + cos * p.x - sin * p.y - self.origin.x;
                let y = pose.y + sin * p.x + cos * p.y - self.origin.y;
                let cell = |v: f64| (v / self.resolution).floor() as i64;
                let (x, y, n) = (cell(x), cell(y), LOOKED_AT.1);
                let mut near = (-n..=n).flat_map(|i| (-n..=n).map(move |j| (x + i, y + j)));
                if near.any(|(x, y)| self.state(x, y) == CellState::Occupied) {
                    score += 1.0;
                } else if self.state(x, y) == CellState::Free {
                    score -= 1.0;
                }
            }
        }
        score
    }

    fn state(&self, x: i64, y: i64) -> CellState {
        if x < 0 || y < 0 || x >= self.width as i64 || y >= self.height as i64 {
            return CellState::Unknown;
        }
        self.cells[y as usize * self.width + x as usize]
    }

    /// Look where a scan is on the map that was taken at `front`, after `way` since the
    /// last, and tell the graph. If that is news, the graph is moved there, and the
    /// motion is returned.
    pub(super) fn observe(
        &mut self,
        scan: &Scan,
        front: Pose2D,
        way: f64,
        slam: &mut LidarGraphSlam,
        is_node: bool,
    ) -> Option<Pose2D> {
        self.since += way;
        let fits = self.locator.observe(scan, front);
        let there = self.locator.pose(front)?;
        let here = slam.pose();
        let off = relative_pose(here, there);
        let far = (
            APART.0 + DRIFT.0 * self.since,
            APART.1 + DRIFT.1 * self.since,
        );
        let agrees = off.x.hypot(off.y) <= far.0 && off.yaw.abs() <= far.1;
        let mut moved = None;
        let by = compose_pose(there, relative_pose(here, Pose2D::origin()));
        let is_better = || {
            let now = self.score(slam, Pose2D::origin());
            self.score(slam, by) > BETTER * now.max(0.0)
        };
        if self.nodes == 0 || (!agrees && fits && self.nodes < SURE && is_better()) {
            if !fits {
                return None;
            }
            slam.forget_known_poses();
            slam.move_by(by);
            self.nodes = 0;
            moved = Some(by);
        } else if !(fits && agrees) {
            // The graph knows better.
            if fits || self.nodes >= SURE {
                self.locator.place(here, front);
            }
            return None;
        }
        self.since = 0.0;
        if is_node || moved.is_some() {
            let index = slam.node_front_end_poses().len() - 1;
            // It may have been a little before.
            let node = slam.node_front_end_poses()[index];
            let at = compose_pose(there, relative_pose(front, node));
            let eigen = self.locator.hold(scan).symmetric_eigen();
            let mut firm = Matrix2::zeros();
            for (value, v) in eigen
                .eigenvalues
                .iter()
                .zip(eigen.eigenvectors.column_iter())
            {
                let weight = (value / FIRM).min(1.0) / SPREAD.0.powi(2);
                firm += weight * v * v.transpose();
            }
            let mut information = Matrix3::zeros();
            information.fixed_view_mut::<2, 2>(0, 0).copy_from(&firm);
            information[(2, 2)] = 1.0 / SPREAD.1.powi(2);
            slam.know_pose(index, at, information, OFF);
            self.nodes += 1;
        }
        moved
    }
}

/// The map as it is by now: what was seen since goes before what the earlier one says.
#[derive(Debug, Clone, Copy)]
pub(super) struct Drawn<'a> {
    pub(super) grid: &'a OccupancyGrid,
    earlier: Option<(&'a Earlier, i64, i64)>,
}

impl<'a> Drawn<'a> {
    pub(super) fn new(grid: &'a OccupancyGrid, earlier: Option<&'a Earlier>) -> Self {
        let cells = |v: f64| (v / grid.resolution()).round() as i64;
        let corner = grid.origin();
        let earlier = earlier.map(|e| {
            let (x, y) = (corner.x - e.origin.x, corner.y - e.origin.y);
            (e, cells(x), cells(y))
        });
        Self { grid, earlier }
    }

    pub(super) fn state(&self, x: usize, y: usize) -> CellState {
        let now = self.grid.state(x, y);
        let Some((earlier, i, j)) = self.earlier else {
            return now;
        };
        let before = earlier.state(x as i64 + i, y as i64 + j);
        match (before, now) {
            (CellState::Unknown, _) => now,
            (_, CellState::Unknown) => before,
            (CellState::Occupied, CellState::Free) if self.grid.log_odds(x, y) > GONE => before,
            (CellState::Free, CellState::Occupied) if self.grid.log_odds(x, y) < NEW => before,
            _ => now,
        }
    }
}
