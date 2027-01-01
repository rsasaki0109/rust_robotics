//! Tells what moves from walls that only seem to.
//!
//! Where no map shows a wall, the tracker takes the spots where the beams meet it for things,
//! and these run along the wall as the robot drives by. What really moves goes where the scanner
//! has seen that there was nothing, or leaves such a place behind.

use std::collections::VecDeque;

use super::*;

/// Scans are kept this far apart, and for so long \[s\].
const KEEP: (f64, f64) = (0.2, 2.0);
/// Beams pass a place if they do so within this distance on either side, and get this much
/// farther \[m\].
const PAST: (f64, f64) = (0.15, 0.2);

#[derive(Debug)]
struct View {
    sensor: Point2D,
    time: f64,
    /// Where its beams ended.
    ends: Vec<Point2D>,
}

impl View {
    /// Whether there was nothing at `p`, by the next beam on either side.
    fn sees_past(&self, p: Point2D) -> bool {
        let (dx, dy) = (p.x - self.sensor.x, p.y - self.sensor.y);
        let far = dx.hypot(dy);
        if far < 1e-6 {
            return true;
        }
        let (ux, uy) = (dx / far, dy / far);
        // How far beside `p` a beam passes on that side, and how far it gets.
        let mut next = [(f64::INFINITY, 0.0); 2];
        for end in &self.ends {
            let (ex, ey) = (end.x - self.sensor.x, end.y - self.sensor.y);
            let along = ex * ux + ey * uy;
            if along <= 0.0 {
                continue;
            }
            let beside = (ey * ux - ex * uy) / along * far;
            let side = &mut next[usize::from(beside > 0.0)];
            if beside.abs() < side.0 {
                *side = (beside.abs(), ex.hypot(ey));
            }
        }
        next.iter().all(|n| n.0 < PAST.0 && n.1 > far + PAST.1)
    }
}

/// The scans of the last moments.
#[derive(Debug, Default)]
pub(super) struct Views(VecDeque<View>);

impl Views {
    pub(super) fn add(&mut self, sensor: Pose2D, time: f64, hits: &[Point2D], misses: &[Point2D]) {
        let since = self.0.back().map_or(f64::INFINITY, |v| time - v.time);
        if since < 0.0 {
            self.0.clear();
        } else if since < KEEP.0 - 1e-6 {
            return;
        }
        self.0.push_back(View {
            sensor: Point2D::new(sensor.x, sensor.y),
            time,
            ends: hits.iter().chain(misses).copied().collect(),
        });
        while self.0.front().is_some_and(|v| time - v.time > KEEP.1) {
            self.0.pop_front();
        }
    }

    /// Whether it came from elsewhere. `time` is when it is at its position.
    pub(super) fn has_moved(&self, o: &MovingObstacle, time: f64) -> bool {
        let Some(now) = self.0.back() else {
            return false;
        };
        let (vx, vy) = o.velocity;
        self.0.iter().any(|then| {
            let ago = time - then.time;
            // It no longer covers where its middle was.
            vx.hypot(vy) * ago > o.radius && {
                let was = Point2D::new(o.position.x - vx * ago, o.position.y - vy * ago);
                then.sees_past(o.position) || now.sees_past(was)
            }
        })
    }
}
