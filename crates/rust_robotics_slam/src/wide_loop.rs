//! Correlative scan matching for loops that odometry drift has moved out of
//! reach of the local search.
//!
//! After a long round trip the estimate can be tens of metres off, so
//! registration has no useful seed. [`CoarseMap::search`] tries every pose in
//! a window around an old node instead, first on a map of block maxima and
//! then, only where that leaves a chance, on the map itself.

use std::f64::consts::PI;

use nalgebra::Vector2;
use rust_robotics_core::{normalize_angle, Pose2D};

/// Cell size of the map and of the translation search \[m\].
const RESOLUTION: f64 = 0.2;
/// Cells per side of a coarse block.
const BLOCK: usize = 4;
/// The map covers this far around its node \[m\].
const EXTENT: f64 = 16.0;
/// Step of the heading search \[rad\].
const YAW_STEP: f64 = 0.02;
/// Value of an occupied cell and of its neighbours.
const HIT: u8 = 2;
const NEAR: u8 = 1;

/// Occupancy around an old node, in that node's frame.
#[derive(Debug, Clone)]
pub(crate) struct CoarseMap {
    size: usize,
    cells: Vec<u8>,
    /// Maximum over the block that starts at each cell.
    blocks: Vec<u8>,
}

/// Best match of [`CoarseMap::search`].
#[derive(Debug, Clone, Copy)]
pub(crate) struct CoarseMatch {
    pub pose: Pose2D,
    /// 1 if every point fell on an occupied cell.
    pub score: f64,
}

impl CoarseMap {
    pub(crate) fn new(points: &[Vector2<f64>]) -> Self {
        let size = (2.0 * EXTENT / RESOLUTION) as usize;
        let mut cells = vec![0u8; size * size];
        for point in points {
            let column = ((point.x + EXTENT) / RESOLUTION).floor();
            let row = ((point.y + EXTENT) / RESOLUTION).floor();
            let last = size as f64 - 2.0;
            if !(1.0..=last).contains(&column) || !(1.0..=last).contains(&row) {
                continue;
            }
            let (column, row) = (column as usize, row as usize);
            for r in row - 1..=row + 1 {
                for c in column - 1..=column + 1 {
                    let value = if (r, c) == (row, column) { HIT } else { NEAR };
                    let cell = &mut cells[r * size + c];
                    *cell = value.max(*cell);
                }
            }
        }
        // Maxima along rows, then along columns.
        let mut rows = cells.clone();
        for (i, value) in rows.iter_mut().enumerate() {
            let end = (i + BLOCK).min((i / size + 1) * size);
            *value = cells[i..end].iter().copied().max().unwrap_or(0);
        }
        let blocks = (0..size * size)
            .map(|i| {
                (0..BLOCK)
                    .filter_map(|k| rows.get(i + k * size))
                    .copied()
                    .max()
                    .unwrap_or(0)
            })
            .collect();
        Self {
            size,
            cells,
            blocks,
        }
    }

    /// The pose of `source` that puts most of its points on occupied cells:
    /// within `reach` metres of the node and `yaw_tolerance` of `yaw`.
    /// `None` if no pose scores at least `min_score`.
    pub(crate) fn search(
        &self,
        source: &[Vector2<f64>],
        yaw: f64,
        yaw_tolerance: f64,
        reach: f64,
        min_score: f64,
    ) -> Option<CoarseMatch> {
        if source.is_empty() {
            return None;
        }
        let full = source.len() as f64 * f64::from(HIT);
        let mut best = (min_score * full).ceil().max(1.0) as u32;
        let mut found = None;
        let steps = (yaw_tolerance.min(PI) / YAW_STEP).ceil() as i64;
        let reach = (reach / RESOLUTION).round() as i64;
        for k in -steps..=steps {
            let angle = yaw + k as f64 * YAW_STEP;
            let (sin, cos) = angle.sin_cos();
            // Cells of the points with the robot on the node.
            let cells: Vec<(i64, i64)> = source
                .iter()
                .map(|p| {
                    let x = cos * p.x - sin * p.y;
                    let y = sin * p.x + cos * p.y;
                    let cell = |v: f64| ((v + EXTENT) / RESOLUTION).floor() as i64;
                    (cell(x), cell(y))
                })
                .collect();
            for block_y in (-reach..=reach).step_by(BLOCK) {
                for block_x in (-reach..=reach).step_by(BLOCK) {
                    if self.score(&self.blocks, &cells, block_x, block_y) < best {
                        continue;
                    }
                    for dy in block_y..block_y + BLOCK as i64 {
                        for dx in block_x..block_x + BLOCK as i64 {
                            let score = self.score(&self.cells, &cells, dx, dy);
                            if score >= best {
                                best = score + 1;
                                found = Some(CoarseMatch {
                                    pose: Pose2D::new(
                                        dx as f64 * RESOLUTION,
                                        dy as f64 * RESOLUTION,
                                        normalize_angle(angle),
                                    ),
                                    score: f64::from(score) / full,
                                });
                            }
                        }
                    }
                }
            }
        }
        found
    }

    fn score(&self, map: &[u8], cells: &[(i64, i64)], dx: i64, dy: i64) -> u32 {
        let size = self.size as i64;
        cells
            .iter()
            .map(|&(x, y)| {
                // A block may start outside the map and still reach into it;
                // points that far out do not matter.
                let (x, y) = (x + dx, y + dy);
                if (0..size).contains(&x) && (0..size).contains(&y) {
                    u32::from(map[(y * size + x) as usize])
                } else {
                    0
                }
            })
            .sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An L-shaped room with a pillar.
    fn room() -> Vec<Vector2<f64>> {
        let line = |a: (f64, f64), b: (f64, f64)| {
            (0..=100).map(move |i| {
                let t = f64::from(i) / 100.0;
                Vector2::new(a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1))
            })
        };
        line((-5.0, -3.0), (6.0, -3.0))
            .chain(line((6.0, -3.0), (6.0, 1.0)))
            .chain(line((6.0, 1.0), (1.0, 1.0)))
            .chain(line((1.0, 1.0), (1.0, 6.0)))
            .chain(line((1.0, 6.0), (-5.0, 6.0)))
            .chain(line((-5.0, 6.0), (-5.0, -3.0)))
            .chain(line((-2.0, 2.0), (-1.5, 2.5)))
            .collect()
    }

    #[test]
    fn finds_a_pose_far_from_the_guess() {
        let room = room();
        let truth = Pose2D::new(1.7, -1.3, 0.55);
        let (sin, cos) = truth.yaw.sin_cos();
        let scan: Vec<Vector2<f64>> = room
            .iter()
            .map(|p| {
                let (x, y) = (p.x - truth.x, p.y - truth.y);
                Vector2::new(cos * x + sin * y, -sin * x + cos * y)
            })
            .collect();
        let map = CoarseMap::new(&room);
        let found = map.search(&scan, 0.0, 0.8, 3.0, 0.5).unwrap();
        assert!(found.score > 0.7, "{found:?}");
        assert!((found.pose.x - truth.x).hypot(found.pose.y - truth.y) < 0.3);
        assert!((found.pose.yaw - truth.yaw).abs() < 0.05);
        // The heading is out of the window.
        let miss = map.search(&scan, 0.0, 0.2, 3.0, 0.7);
        assert!(miss.is_none(), "{miss:?}");
        assert!(map.search(&[], 0.0, 0.2, 3.0, 0.7).is_none());
    }
}
