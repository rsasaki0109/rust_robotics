//! Where a foot can stand.

use super::*;

/// Ground under a foot is no more uneven than this \[m\], besides what the points scatter.
const EVEN: f64 = 0.025;
/// A foot this much nearer to an edge than it likes is as bad as one so far beside its
/// place.
const EDGE: f64 = 0.5;

impl SurfaceMap {
    /// The best place for a foot near `wish`: on ground that is joined to `body`, where
    /// the robot stands, all of the foot of radius `foot` \[m\] on it, none of it over an
    /// edge or on a place without points, and no further off than `reach` \[m\] as seen
    /// from above. The place counts as good that is near, and not close to an edge.
    pub fn foothold(
        &self,
        body: SurfaceId,
        wish: Point2D,
        foot: f64,
        reach: f64,
    ) -> Option<Point3D> {
        let res = self.config.resolution;
        let from = self.surfaces[body].position;
        let far = (wish.x - from.x).hypot(wish.y - from.y);
        // Over a grid it is further than straight.
        let ball = self.ball(body, 1.1 * (far + reach) + 2.0 * res, |_, _| false, None);
        let near: HashMap<u32, SurfaceId> = ball.iter().map(|b| (self.cells[b.0], b.0)).collect();
        let stands = |p: Point2D, radius: f64| -> Option<f64> {
            let middle = *near.get(&(self.cell_at(p.x, p.y)? as u32))?;
            let z = self.surfaces[middle].position.z;
            let rise = self.config.max_slope.tan();
            let cells = (radius / res).ceil() as i64;
            for dy in -cells..=cells {
                for dx in -cells..=cells {
                    let q = [p.x + dx as f64 * res, p.y + dy as f64 * res];
                    let cell = self.cell_at(q[0], q[1])?;
                    // As far as the nearest part of that cell.
                    let part = |v: f64, k: usize, origin: f64| {
                        let low = origin + k as f64 * res;
                        (low - v).max(v - low - res).max(0.0)
                    };
                    let away = part(p.x, cell % self.width, self.origin.x).hypot(part(
                        p.y,
                        cell / self.width,
                        self.origin.y,
                    ));
                    if away >= radius {
                        continue;
                    }
                    let other = *near.get(&(cell as u32))?;
                    let step = (self.surfaces[other].position.z - z).abs();
                    let far = (dx as f64).hypot(dy as f64) * res;
                    if step > EVEN + self.scatter + rise * far || !self.is_seen(other) {
                        return None;
                    }
                }
            }
            Some(z)
        };
        // Places closer to one another than the cells, so that feet do not jump.
        let fine = 0.02f64.min(0.5 * res);
        let most = (reach / fine).ceil() as i64;
        let mut places: Vec<(f64, Point2D)> = (-most..=most)
            .flat_map(|y| (-most..=most).map(move |x| (x as f64 * fine, y as f64 * fine)))
            .map(|(x, y)| (x.hypot(y), Point2D::new(wish.x + x, wish.y + y)))
            .filter(|(away, _)| *away <= reach)
            .collect();
        places.sort_by(|a, b| a.0.total_cmp(&b.0));
        // The edge can lie anywhere in its cell, so with one to spare. If there is no such
        // place, with less.
        [1.0, 0.3].into_iter().find_map(|spare| {
            let whole = foot + spare * res;
            let mut best: Option<(f64, Point3D)> = None;
            for (away, p) in &places {
                if best.as_ref().is_some_and(|b| b.0 <= *away) {
                    break;
                }
                let Some(z) = stands(*p, whole) else { continue };
                let roomy = stands(*p, whole + 0.5 * res).is_some();
                let cost = away + if roomy { 0.0 } else { EDGE * res };
                if best.as_ref().map_or(true, |b| cost < b.0) {
                    best = Some((cost, Point3D::new(p.x, p.y, z)));
                }
            }
            best.map(|b| b.1)
        })
    }

    /// The highest ground straight between two places \[m\].
    pub(crate) fn highest_between(&self, a: Point3D, b: Point3D) -> f64 {
        let top = a.z.max(b.z);
        let n = (2.0 * a.distance(&b) / self.config.resolution)
            .ceil()
            .max(1.0) as usize;
        (0..=n)
            .filter_map(|k| {
                let q = k as f64 / n as f64;
                let p = Point3D::new(a.x + q * (b.x - a.x), a.y + q * (b.y - a.y), top);
                let id = self.surface_at(p, self.config.robot_height)?;
                Some(self.surfaces[id].position.z)
            })
            .fold(top, f64::max)
    }

    /// Whether there is a step that is higher than wheels take within `reach` \[m\], or
    /// so far off.
    pub(crate) fn is_by_a_step(&self, id: SurfaceId, reach: f64) -> bool {
        let ball = self.ball(id, reach, |_, _| false, None);
        ball.iter()
            .any(|(n, _)| (0..8).any(|k| self.next[*n][k] != NONE && self.step(*n, k) > 0.05))
    }

    /// Whether there are points of this ground, and not only beside it.
    fn is_seen(&self, id: SurfaceId) -> bool {
        let cell = self.cells[id] as usize;
        let column = &self.seen[self.first_seen[cell] as usize..self.first_seen[cell + 1] as usize];
        let z = self.surfaces[id].position.z;
        column
            .iter()
            .any(|p| (f64::from(p.0) - z).abs() < 0.05 + self.scatter)
    }
}
