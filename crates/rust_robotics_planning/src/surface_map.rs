//! Where a wheeled robot can drive in a 3D point cloud: floors, ramps and
//! bridges, also above one another, and the way over them.
//!
//! A grid seen from above holds one height for each cell, so a bridge shuts the
//! way below it. Here each cell can hold several surfaces. Neighbouring ones are
//! joined if the wheels get from one to the other, so a storey is only reached
//! over its ramp.
//!
//! ```
//! use rust_robotics_core::{Point3D, RoboticsResult};
//! use rust_robotics_planning::surface_map::{SurfaceConfig, SurfaceMap};
//!
//! # fn main() -> RoboticsResult<()> {
//! // A ramp of 8 m that ends 1 m up.
//! let ground = |x: f64| (x / 8.0).clamp(0.0, 1.0);
//! let points = (0..240 * 40).map(|i| {
//!     let (x, y) = (0.05 * (i % 240) as f64 - 2.0, 0.05 * (i / 240) as f64);
//!     Point3D::new(x, y, ground(x))
//! });
//! let map = SurfaceMap::from_points(points, SurfaceConfig::default())?;
//! let way = map.plan(Point3D::new(-1.0, 1.0, 0.0), Point3D::new(9.0, 1.0, 1.0))?;
//! assert!(way.len() > 50 && (way[way.len() - 1].z - 1.0).abs() < 0.05);
//! # Ok(())
//! # }
//! ```

//! Where there is no way, [`SurfaceMap::why_not`] says what is in it, where, and
//! which limit would let the robot through.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};

use ordered_float::OrderedFloat;
use rust_robotics_core::{Point2D, Point3D, RoboticsError, RoboticsResult};

mod why;
pub use why::{Limit, NoWay, Shortfall};

/// Most cells of the grid seen from above.
const MOST_CELLS: f64 = 1e8;
/// The eight cells around one. Opposite ones are four apart.
const AROUND: [(i64, i64); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];
/// How much longer a way may be to keep off edges, and how fast that wears off
/// with the distance \[1/m\].
const KEEP_OFF: (f64, f64) = (4.0, 5.0);
/// How much longer a way may be to avoid the steepest slope.
const KEEP_LEVEL: f64 = 0.5;
/// Points in one cell this close in height are kept as one \[m\], and those of
/// the same ground lie within this.
const SAME: f64 = 0.01;
const ROUGH: f64 = 0.04;
/// Least height of a step that is told from a slope \[m\].
const STEP: f64 = 0.015;
/// No cell, no surface.
const NONE: u32 = u32::MAX;

/// What the robot can drive over, and how the points are taken.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceConfig {
    /// Side of a cell \[m\]. Most cells need a point on each surface.
    pub resolution: f64,
    /// Radius of the robot \[m\].
    pub robot_radius: f64,
    /// Height that has to be free above the ground \[m\].
    pub robot_height: f64,
    /// Highest step that the wheels take \[m\].
    pub max_step: f64,
    /// Steepest slope that it drives on, up, down or across \[rad\].
    pub max_slope: f64,
    /// Places without points are taken for ground if there is ground at both
    /// sides, no further apart than this \[m\]. A hole that is not wider is
    /// not seen, so keep it below what the wheels get over.
    pub fill_gaps: f64,
    /// How far the points of even ground scatter in height \[m\], which
    /// [`SurfaceMap::scatter`] estimates. The ground is smoothed by that much, so
    /// steps that are lower are not seen, whatever `max_step` is.
    pub scatter: f64,
}

impl Default for SurfaceConfig {
    fn default() -> Self {
        Self {
            resolution: 0.1,
            robot_radius: 0.22,
            robot_height: 0.5,
            max_step: 0.04,
            max_slope: 15f64.to_radians(),
            fill_gaps: 0.25,
            scatter: 0.0,
        }
    }
}

impl SurfaceConfig {
    fn validate(&self) -> RoboticsResult<()> {
        for (name, value) in [
            ("resolution", self.resolution),
            ("robot_radius", self.robot_radius),
            ("robot_height", self.robot_height),
        ] {
            if !(value.is_finite() && value > 0.0) {
                return Err(invalid(format!("{name} must be positive and finite")));
            }
        }
        for (name, value) in [
            ("max_step", self.max_step),
            ("fill_gaps", self.fill_gaps),
            ("scatter", self.scatter),
        ] {
            if !(value.is_finite() && value >= 0.0) {
                return Err(invalid(format!("{name} must be finite and not negative")));
            }
        }
        if !(self.max_slope > 0.0 && self.max_slope < 1.5) {
            return Err(invalid(
                "max_slope must be above 0 and below 1.5 rad".into(),
            ));
        }
        if self.scatter >= 0.5 * self.robot_height {
            return Err(invalid(
                "scatter must be less than half of robot_height".into(),
            ));
        }
        if self.max_step >= self.robot_height {
            return Err(invalid("max_step must be less than robot_height".into()));
        }
        Ok(())
    }
}

/// One cell of ground.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Surface {
    /// Middle of the cell, at the height of the ground.
    pub position: Point3D,
    /// How steep it is \[rad\].
    pub slope: f64,
    /// Distance to the nearest place where the ground ends, by a wall, a drop
    /// or a slope that is too steep \[m\]. Beyond some metres it is not looked for.
    pub to_edge: f64,
}

/// Number of a [`Surface`] in its [`SurfaceMap`].
pub type SurfaceId = usize;

/// The ground in a point cloud, see the [module](self).
#[derive(Debug, Clone)]
pub struct SurfaceMap {
    config: SurfaceConfig,
    origin: Point2D,
    width: usize,
    height: usize,
    /// The surfaces of cell `i` are those from `first[i]` to `first[i + 1]`,
    /// upwards.
    first: Vec<u32>,
    cells: Vec<u32>,
    surfaces: Vec<Surface>,
    /// Heights of the points in cell `i`, upwards and with how many there are,
    /// are those from `first_seen[i]` to `first_seen[i + 1]`.
    first_seen: Vec<u32>,
    seen: Vec<(f32, u32)>,
    /// Joined to the surface in this cell around, or `NONE`.
    next: Vec<[u32; 8]>,
}

impl SurfaceMap {
    /// Find the ground in points in map coordinates, z up. Points that are not
    /// finite are left out.
    pub fn from_points(
        points: impl IntoIterator<Item = Point3D>,
        config: SurfaceConfig,
    ) -> RoboticsResult<Self> {
        config.validate()?;
        let mut points: Vec<[f64; 3]> = points
            .into_iter()
            .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
            .map(|p| [p.x, p.y, p.z])
            .collect();
        if points.is_empty() {
            return Err(invalid("there are no points".into()));
        }
        let res = config.resolution;
        let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in &points {
            for k in 0..2 {
                low[k] = low[k].min(p[k]);
                high[k] = high[k].max(p[k]);
            }
        }
        // On whole cells, and with an empty one around.
        let origin = low.map(|v| ((v / res).floor() - 1.0) * res);
        let size = [0, 1].map(|k| ((high[k] - origin[k]) / res).floor() + 2.0);
        if size[0] * size[1] > MOST_CELLS {
            return Err(invalid(format!(
                "points over {:.0} m x {:.0} m are too many cells of {res} m",
                high[0] - low[0],
                high[1] - low[1]
            )));
        }
        let (width, height) = (size[0] as usize, size[1] as usize);
        let cell = |p: &[f64; 3]| {
            let x = ((p[0] - origin[0]) / res) as usize;
            let y = ((p[1] - origin[1]) / res) as usize;
            y.min(height - 1) * width + x.min(width - 1)
        };
        points.sort_unstable_by(|a, b| cell(a).cmp(&cell(b)).then(a[2].total_cmp(&b[2])));

        let mut first_seen = vec![0; width * height + 1];
        let mut seen: Vec<(f32, u32)> = Vec::new();
        for column in points.chunk_by(|a, b| cell(a) == cell(b)) {
            let before = seen.len();
            let mut from = 0;
            for k in 1..=column.len() {
                if k == column.len() || column[k][2] - column[from][2] > SAME {
                    let sum: f64 = column[from..k].iter().map(|p| p[2]).sum();
                    seen.push(((sum / (k - from) as f64) as f32, (k - from) as u32));
                    from = k;
                }
            }
            first_seen[cell(&column[0]) + 1] = (seen.len() - before) as u32;
        }
        for i in 0..width * height {
            first_seen[i + 1] += first_seen[i];
        }
        drop(points);
        let origin = Point2D::new(origin[0], origin[1]);
        Self::build(config, origin, (width, height), first_seen, seen)
    }

    /// The same points for other limits, or another robot. The resolution has to
    /// stay as it is.
    pub fn with_config(&self, config: SurfaceConfig) -> RoboticsResult<Self> {
        config.validate()?;
        if config.resolution != self.config.resolution {
            return Err(invalid("the resolution cannot be changed".into()));
        }
        let (first, seen) = (self.first_seen.clone(), self.seen.clone());
        Self::build(config, self.origin, (self.width, self.height), first, seen)
    }

    fn build(
        config: SurfaceConfig,
        origin: Point2D,
        (width, height): (usize, usize),
        first_seen: Vec<u32>,
        seen: Vec<(f32, u32)>,
    ) -> RoboticsResult<Self> {
        let res = config.resolution;
        // In each cell, whatever has room for the robot above it.
        let mut columns: Vec<(usize, Vec<f64>, Vec<f64>)> = Vec::new();
        for (at, ends) in first_seen.windows(2).enumerate() {
            let column = &seen[ends[0] as usize..ends[1] as usize];
            if !column.is_empty() {
                let z = column.iter().map(|p| f64::from(p.0)).collect();
                columns.push((at, ground(column, &config), z));
            }
        }
        fill_gaps(&mut columns, width, height, &config);

        let mut first = vec![0; width * height + 1];
        let (mut cells, mut surfaces) = (Vec::new(), Vec::new());
        for (at, heights, _) in &columns {
            first[at + 1] = heights.len() as u32;
            for &z in heights {
                cells.push(*at as u32);
                surfaces.push(Surface {
                    position: Point3D::new(
                        origin.x + ((at % width) as f64 + 0.5) * res,
                        origin.y + ((at / width) as f64 + 0.5) * res,
                        z,
                    ),
                    slope: 0.0,
                    to_edge: f64::INFINITY,
                });
            }
        }
        if surfaces.len() >= NONE as usize {
            return Err(invalid("there are too many surfaces".into()));
        }
        for i in 0..width * height {
            first[i + 1] += first[i];
        }
        let mut map = Self {
            config,
            origin,
            width,
            height,
            first_seen,
            seen,
            first,
            cells,
            next: vec![[NONE; 8]; surfaces.len()],
            surfaces,
        };
        map.smooth();
        map.join();
        map.measure_slopes();
        map.measure_edges();
        Ok(map)
    }

    /// What it was made with.
    pub fn config(&self) -> &SurfaceConfig {
        &self.config
    }

    /// All ground that was found, also where the robot cannot go.
    pub fn surfaces(&self) -> &[Surface] {
        &self.surfaces
    }

    /// Corner of the first cell.
    pub fn origin(&self) -> Point2D {
        self.origin
    }

    /// Cells along x and y.
    pub fn size(&self) -> (usize, usize) {
        (self.width, self.height)
    }

    /// The ground at `p`: of those above one another the one nearest in height,
    /// if it is within `reach` \[m\] of it.
    pub fn surface_at(&self, p: Point3D, reach: f64) -> Option<SurfaceId> {
        let cell = self.cell_at(p.x, p.y)?;
        let away = |id: &usize| (self.surfaces[*id].position.z - p.z).abs();
        self.stack(cell)
            .min_by(|a, b| away(a).total_cmp(&away(b)))
            .filter(|id| away(id) <= reach)
    }

    /// Whether the robot has a place with its middle there.
    pub fn is_free(&self, id: SurfaceId) -> bool {
        self.surfaces[id].to_edge >= self.config.robot_radius
    }

    /// The surfaces joined to this one.
    pub fn neighbours(&self, id: SurfaceId) -> impl Iterator<Item = SurfaceId> + '_ {
        let all = self.next[id].iter().filter(|n| **n != NONE);
        all.map(|n| *n as usize)
    }

    /// The way from one place on the ground to another. See
    /// [`plan_around`](Self::plan_around).
    pub fn plan(&self, from: Point3D, to: Point3D) -> RoboticsResult<Vec<Point3D>> {
        let way = self.plan_around(from, to, &HashSet::new())?;
        Ok(way.iter().map(|id| self.surfaces[*id].position).collect())
    }

    /// The same as surfaces, and not over those in `blocked`, nor closer to them
    /// than the robot's radius. It keeps off edges and steep slopes where that is
    /// not much longer. Fails if there is no ground at one of the places or no
    /// way between them.
    pub fn plan_around(
        &self,
        from: Point3D,
        to: Point3D,
        blocked: &HashSet<SurfaceId>,
    ) -> RoboticsResult<Vec<SurfaceId>> {
        let start = self.stand("start", from)?;
        let goal = self.stand("goal", to)?;
        let taboo = self.around(blocked);
        // The robot may stand closer to an edge than it would go.
        let inside = |id: usize| {
            let near = |p: Point3D| {
                let q = self.surfaces[id].position;
                (q.x - p.x).hypot(q.y - p.y) <= 2.0 * self.config.robot_radius
            };
            self.is_free(id) && !taboo.contains(&id) || near(self.surfaces[start].position)
        };
        if !self.is_free(goal) || taboo.contains(&goal) {
            return Err(no_way(format!(
                "the robot has no place at the goal ({:.2}, {:.2}, {:.2}): {:.2} m to where the ground ends or is taken",
                to.x, to.y, to.z, self.surfaces[goal].to_edge
            )));
        }
        let end = self.surfaces[goal].position;
        let left = |id: usize| self.surfaces[id].position.distance(&end);
        let mut best = vec![(f64::INFINITY, NONE); self.surfaces.len()];
        best[start] = (0.0, start as u32);
        let mut open = BinaryHeap::from([(Reverse(OrderedFloat(left(start))), start)]);
        let mut done = vec![false; self.surfaces.len()];
        while let Some((_, id)) = open.pop() {
            if id == goal {
                let mut way = vec![goal];
                let mut at = goal;
                while at != start {
                    at = best[at].1 as usize;
                    way.push(at);
                }
                way.reverse();
                return Ok(way);
            }
            if std::mem::replace(&mut done[id], true) {
                continue;
            }
            let so_far = best[id].0;
            for n in self.neighbours(id) {
                if done[n] || !inside(n) {
                    continue;
                }
                let s = &self.surfaces[n];
                let spare = (s.to_edge - self.config.robot_radius).max(0.0);
                let dearer = 1.0
                    + KEEP_OFF.0 * (-KEEP_OFF.1 * spare).exp()
                    + KEEP_LEVEL * s.slope / self.config.max_slope;
                let cost = so_far + dearer * self.surfaces[id].position.distance(&s.position);
                if cost < best[n].0 {
                    best[n] = (cost, id as u32);
                    open.push((Reverse(OrderedFloat(cost + left(n))), n));
                }
            }
        }
        Err(no_way(format!(
            "there is no way from ({:.2}, {:.2}, {:.2}) to ({:.2}, {:.2}, {:.2}) for this robot",
            from.x, from.y, from.z, to.x, to.y, to.z
        )))
    }

    /// The first part of `way` spread out flat, with the ground around it: a sheet
    /// that has one surface in each cell. It ends where the way comes to be above
    /// or below what is on the sheet already. `margin` \[m\] around the way is
    /// surely on it, and the ground further off as far as `reach` \[m\], where
    /// nothing else is in its cell.
    pub fn sheet(&self, way: &[SurfaceId], margin: f64, reach: f64) -> Sheet {
        let mut taken: HashMap<u32, usize> = HashMap::new();
        let mut steps = 0;
        'way: for &id in way {
            let ball = self.spread(&[id], margin);
            for (n, _) in &ball {
                if taken.get(&self.cells[*n]).is_some_and(|other| other != n) {
                    break 'way;
                }
            }
            taken.extend(ball.iter().map(|(n, _)| (self.cells[*n], *n)));
            steps += 1;
        }
        let mut from: Vec<usize> = taken.values().copied().collect();
        from.sort_unstable();
        // Nearer ones first, so that these get the cell.
        for (n, _) in self.spread(&from, reach) {
            taken.entry(self.cells[n]).or_insert(n);
        }

        let (mut x, mut y) = ((usize::MAX, 0), (usize::MAX, 0));
        for &cell in taken.keys() {
            let (cx, cy) = (cell as usize % self.width, cell as usize / self.width);
            x = (x.0.min(cx), x.1.max(cx));
            y = (y.0.min(cy), y.1.max(cy));
        }
        if taken.is_empty() {
            (x, y) = ((0, 0), (0, 0));
        }
        // With a closed cell around.
        let (width, height) = (x.1 - x.0 + 3, y.1 - y.0 + 3);
        let mut ground = vec![NONE; width * height];
        for (&cell, &id) in &taken {
            let (cx, cy) = (cell as usize % self.width, cell as usize / self.width);
            ground[(cy + 1 - y.0) * width + cx + 1 - x.0] = id as u32;
        }
        let steep = |id: u32| self.surfaces[id as usize].slope > self.config.max_slope;
        let closed = (0..width * height)
            .map(|i| {
                let id = ground[i];
                if id == NONE || steep(id) {
                    return true;
                }
                // A drop between two cells, or a storey next to another.
                (0..8).step_by(2).any(|k| {
                    let (cx, cy) = (
                        (i % width) as i64 + AROUND[k].0,
                        (i / width) as i64 + AROUND[k].1,
                    );
                    let other = ground[cy as usize * width + cx as usize];
                    other != NONE && self.next[id as usize][k] != other
                })
            })
            .collect();
        let res = self.config.resolution;
        Sheet {
            width,
            height,
            resolution: res,
            origin: Point2D::new(
                self.origin.x + (x.0 as f64 - 1.0) * res,
                self.origin.y + (y.0 as f64 - 1.0) * res,
            ),
            steps,
            ground,
            closed,
        }
    }

    /// Slope along the heading `yaw` \[rad\], positive uphill.
    pub fn pitch(&self, id: SurfaceId, yaw: f64) -> f64 {
        let (gx, gy) = self.gradient(id, |id, k| self.step(id, k) > 0.0, None);
        (gx * yaw.cos() + gy * yaw.sin()).atan()
    }

    fn cell_at(&self, x: f64, y: f64) -> Option<usize> {
        let cx = ((x - self.origin.x) / self.config.resolution).floor();
        let cy = ((y - self.origin.y) / self.config.resolution).floor();
        let inside = cx >= 0.0 && cy >= 0.0 && cx < self.width as f64 && cy < self.height as f64;
        inside.then(|| cy as usize * self.width + cx as usize)
    }

    fn stack(&self, cell: usize) -> std::ops::Range<usize> {
        self.first[cell] as usize..self.first[cell + 1] as usize
    }

    fn stand(&self, name: &str, p: Point3D) -> RoboticsResult<SurfaceId> {
        self.surface_at(p, self.config.robot_height).ok_or_else(|| {
            no_way(format!(
                "there is no ground at the {name} ({:.2}, {:.2}, {:.2}) with {:.2} m of room above it",
                p.x, p.y, p.z, self.config.robot_height
            ))
        })
    }

    /// Two surfaces on opposite sides of this one, for each direction in which
    /// there are, that differ from it by no more than `most` over a cell.
    fn beside(&self, id: SurfaceId, most: f64) -> impl Iterator<Item = [f64; 2]> + '_ {
        let cell = self.cells[id] as usize;
        let z = self.surfaces[id].position.z;
        let near = move |k: usize| {
            let (dx, dy) = AROUND[k];
            let other = (cell as i64 + dy * self.width as i64 + dx) as usize;
            let all = self.stack(other).map(|n| self.surfaces[n].position.z);
            let away = |v: &f64| (v - z).abs();
            all.min_by(|a, b| away(a).total_cmp(&away(b)))
                .filter(|v| away(v) <= most * (dx as f64).hypot(dy as f64))
        };
        (0..4).filter_map(move |k| Some([near(k)?, near(k + 4)?]))
    }

    /// Take out what the points scatter. Steps that are higher stay sharp.
    fn smooth(&mut self) {
        /// So often: the more, the wider.
        const TIMES: usize = 4;
        if self.config.scatter == 0.0 {
            return;
        }
        let rise = self.config.max_slope.tan() * self.config.resolution;
        for _ in 0..TIMES {
            let smooth: Vec<f64> = (0..self.surfaces.len())
                .map(|id| {
                    // In pairs, or the edge of a slope would sink.
                    let pairs = self.beside(id, self.config.scatter + rise);
                    let (sum, n) = pairs.fold((0.0, 0.0), |(s, n), [a, b]| (s + a + b, n + 2.0));
                    (self.surfaces[id].position.z + sum) / (1.0 + n)
                })
                .collect();
            for (surface, z) in self.surfaces.iter_mut().zip(smooth) {
                surface.position.z = z;
            }
        }
    }

    /// An estimate of how far the points of even ground scatter in height, for
    /// [`SurfaceConfig::scatter`] \[m\]: nine out of ten cells are that close to
    /// the mean of two at their sides. Ask a map that was made without any.
    pub fn scatter(&self) -> f64 {
        let mut off: Vec<f64> = (0..self.surfaces.len())
            .flat_map(|id| {
                let z = self.surfaces[id].position.z;
                self.beside(id, 0.15)
                    .map(move |[a, b]| (0.5 * (a + b) - z).abs())
            })
            .collect();
        let at = off.len() * 9 / 10;
        if off.is_empty() {
            return 0.0;
        }
        *off.select_nth_unstable_by(at, f64::total_cmp).1
    }

    /// Join each surface to those that the wheels get to from it.
    fn join(&mut self) {
        let rise = self.config.max_slope.tan() * self.config.resolution;
        for id in 0..self.surfaces.len() {
            let cell = self.cells[id] as usize;
            let z = self.surfaces[id].position.z;
            for (k, (dx, dy)) in AROUND.iter().enumerate() {
                // There is always an empty cell around.
                let other = (cell as i64 + dy * self.width as i64 + dx) as usize;
                let most = self.config.max_step + rise * (*dx as f64).hypot(*dy as f64);
                let away = |n: &usize| (self.surfaces[*n].position.z - z).abs();
                let near = self.stack(other).min_by(|a, b| away(a).total_cmp(&away(b)));
                if let Some(n) = near.filter(|n| away(n) <= most) {
                    self.next[id][k] = n as u32;
                }
            }
        }
        // Only both ways.
        for id in 0..self.surfaces.len() {
            for k in 0..8 {
                let n = self.next[id][k];
                if n != NONE && self.next[n as usize][(k + 4) % 8] != id as u32 {
                    self.next[id][k] = NONE;
                }
            }
        }
        // The rise of a slope over a cell makes no step higher.
        let limit = self.config.max_step;
        let steps: Vec<[f64; 8]> = (0..self.surfaces.len())
            .map(|id| std::array::from_fn(|k| self.step(id, k)))
            .collect();
        let mut high = Vec::new();
        for (id, step) in steps.iter().enumerate() {
            for k in 0..8 {
                // Beside high ones there is hardly a gap for the wheels.
                let beside = |k_side: usize| match self.next[id][k_side % 8] {
                    NONE => false,
                    n => steps[n as usize][k] > limit,
                };
                let (left, right) = (beside(k + 2), beside(k + 6));
                if step[k] > limit || left && right || (left || right) && step[k] > 0.5 * limit {
                    high.push((id, k));
                }
            }
        }
        for (id, k) in high {
            self.next[id][k] = NONE;
        }
    }

    /// Height of the step on the way to the next surface in direction `k` \[m\],
    /// or 0 if there is none or it rises there no more than further on.
    fn step(&self, id: SurfaceId, k: usize) -> f64 {
        let go = |id: usize, k: usize| match self.next[id][k] {
            NONE => None,
            n => Some(n as usize),
        };
        let z = |id: usize| self.surfaces[id].position.z;
        let Some(n) = go(id, k) else { return 0.0 };
        let back = (k + 4) % 8;
        // The edge can lie inside of a cell, which is then half up.
        let before = go(id, back);
        let after = go(n, k);
        let rise = z(after.unwrap_or(n)) - z(before.unwrap_or(id));
        if rise.abs() <= STEP {
            return 0.0;
        }
        // The middle one of three, so that the next step does not count.
        let slope = |from: Option<usize>, k: usize| {
            let mut rises = [0.0; 3];
            let (mut at, mut n) = (from?, 0);
            while let Some(next) = go(at, k).filter(|_| n < 3) {
                rises[n] = (z(next) - z(at)).abs();
                (at, n) = (next, n + 1);
            }
            rises[..n].sort_unstable_by(f64::total_cmp);
            (n > 0).then(|| rises[n / 2])
        };
        let trend = match (slope(before, back), slope(after, k)) {
            (Some(a), Some(b)) => a.max(b),
            (Some(a), None) | (None, Some(a)) => a,
            (None, None) => return 0.0,
        };
        let links = 1 + usize::from(before.is_some()) + usize::from(after.is_some());
        let step = rise.abs() - links as f64 * trend;
        let own = (z(n) - z(id)).abs();
        if step > STEP && own > (0.25 * step).max(1.5 * trend) {
            step
        } else {
            0.0
        }
    }

    /// Of a plane through the ground that the robot stands on, as far as the next
    /// step.
    fn gradient(
        &self,
        id: SurfaceId,
        step: impl Fn(SurfaceId, usize) -> bool,
        marks: Option<&mut Marks>,
    ) -> (f64, f64) {
        let reach = self.config.robot_radius.max(1.5 * self.config.resolution);
        let near = self.ball(id, reach, step, marks);
        let n = near.len() as f64;
        let at = |k: &(usize, f64)| self.surfaces[k.0].position;
        let mean = near.iter().map(at).fold([0.0; 3], |m, p| {
            [m[0] + p.x / n, m[1] + p.y / n, m[2] + p.z / n]
        });
        let (mut xx, mut xy, mut yy, mut xz, mut yz) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for p in near.iter().map(at) {
            let (x, y, z) = (p.x - mean[0], p.y - mean[1], p.z - mean[2]);
            xx += x * x;
            xy += x * y;
            yy += y * y;
            xz += x * z;
            yz += y * z;
        }
        let det = xx * yy - xy * xy;
        if det > 1e-9 {
            ((yy * xz - xy * yz) / det, (xx * yz - xy * xz) / det)
        } else if xx + yy > 1e-9 {
            // All in a row.
            (xz / (xx + yy), yz / (xx + yy))
        } else {
            (0.0, 0.0)
        }
    }

    fn measure_slopes(&mut self) {
        let steps: Vec<u8> = (0..self.surfaces.len())
            .map(|id| (0..8).fold(0, |all, k| all | u8::from(self.step(id, k) > 0.0) << k))
            .collect();
        let mut marks = Marks::new(self.surfaces.len());
        for id in 0..self.surfaces.len() {
            let step = |id: usize, k: usize| steps[id] >> k & 1 == 1;
            let (gx, gy) = self.gradient(id, step, Some(&mut marks));
            self.surfaces[id].slope = gx.hypot(gy).atan();
        }
    }

    /// How far it is to where the ground ends.
    fn measure_edges(&mut self) {
        let res = self.config.resolution;
        let reach = self.config.robot_radius + 1.0;
        // Beyond the last cell of ground, that is where the next one would be.
        let mut open = BinaryHeap::new();
        let mut from: Vec<Option<Point2D>> = vec![None; self.surfaces.len()];
        for (id, from) in from.iter_mut().enumerate() {
            let p = self.surfaces[id].position;
            let steep = self.surfaces[id].slope > self.config.max_slope;
            let ends = (0..8).filter(|k| self.next[id][*k] == NONE).map(|k| {
                let (dx, dy) = AROUND[k];
                Point2D::new(p.x + dx as f64 * res, p.y + dy as f64 * res)
            });
            for end in ends.chain(steep.then_some(Point2D::new(p.x, p.y))) {
                let away = (end.x - p.x).hypot(end.y - p.y);
                if away < self.surfaces[id].to_edge {
                    self.surfaces[id].to_edge = away;
                    *from = Some(end);
                    open.push((Reverse(OrderedFloat(away)), id));
                }
            }
        }
        while let Some((Reverse(away), id)) = open.pop() {
            let Some(end) = from[id].filter(|_| away.0 <= self.surfaces[id].to_edge) else {
                continue;
            };
            for k in 0..8 {
                let n = self.next[id][k];
                if n == NONE {
                    continue;
                }
                let p = self.surfaces[n as usize].position;
                let away = (end.x - p.x).hypot(end.y - p.y);
                if away < self.surfaces[n as usize].to_edge && away <= reach {
                    self.surfaces[n as usize].to_edge = away;
                    from[n as usize] = Some(end);
                    open.push((Reverse(OrderedFloat(away)), n as usize));
                }
            }
        }
    }

    /// The ground within `reach` of one place without going over a step. With `marks`
    /// it is faster if there are many cells, which pays if it is asked for often.
    fn ball(
        &self,
        id: SurfaceId,
        reach: f64,
        step: impl Fn(SurfaceId, usize) -> bool,
        mut marks: Option<&mut Marks>,
    ) -> Vec<(SurfaceId, f64)> {
        let mut all = Vec::with_capacity(32);
        all.push((id, 0.0));
        let mut open = Vec::with_capacity(32);
        open.push(0);
        if let Some(marks) = marks.as_deref_mut() {
            marks.clear();
            marks.set(id, 0);
        }
        let mut next = 0;
        while let Some(&at) = open.get(next) {
            next += 1;
            let (id, away) = all[at];
            for (k, n) in self.next[id].iter().enumerate() {
                let further =
                    away + self.config.resolution * [1.0, std::f64::consts::SQRT_2][k % 2];
                let n = *n as usize;
                if n == NONE as usize || further > reach || step(id, k) {
                    continue;
                }
                let old = match marks.as_deref() {
                    Some(marks) => marks.get(n),
                    None => all.iter().position(|a| a.0 == n),
                };
                match old {
                    Some(old) if all[old].1 <= further + 1e-9 => continue,
                    Some(old) => {
                        all[old].1 = further;
                        open.push(old);
                    }
                    None => {
                        if let Some(marks) = marks.as_deref_mut() {
                            marks.set(n, all.len());
                        }
                        all.push((n, further));
                        open.push(all.len() - 1);
                    }
                }
            }
        }
        all
    }

    /// The ground within `reach` of these, going over the ground, nearest first.
    fn spread(&self, from: &[SurfaceId], reach: f64) -> Vec<(SurfaceId, f64)> {
        let mut best: HashMap<usize, f64> = from.iter().map(|id| (*id, 0.0)).collect();
        let mut open: BinaryHeap<_> = from
            .iter()
            .map(|id| (Reverse(OrderedFloat(0.0)), *id))
            .collect();
        let mut all = Vec::new();
        while let Some((Reverse(away), id)) = open.pop() {
            if away.0 > best[&id] {
                continue;
            }
            all.push((id, away.0));
            for (k, n) in self.next[id].iter().enumerate() {
                let further = away.0
                    + self.config.resolution
                        * if k % 2 == 0 {
                            1.0
                        } else {
                            std::f64::consts::SQRT_2
                        };
                let n = *n as usize;
                if n == NONE as usize || further > reach {
                    continue;
                }
                if best.get(&n).map_or(true, |b| further < *b) {
                    best.insert(n, further);
                    open.push((Reverse(OrderedFloat(further)), n));
                }
            }
        }
        all
    }

    /// Where the robot would touch one of these.
    fn around(&self, blocked: &HashSet<SurfaceId>) -> HashSet<SurfaceId> {
        let from: Vec<usize> = blocked.iter().copied().collect();
        let near = self.spread(&from, self.config.robot_radius);
        near.into_iter().map(|(id, _)| id).collect()
    }
}

/// Where each surface is in a list, forgotten at once for the next list.
struct Marks {
    list: u32,
    at: Vec<(u32, u32)>,
}

impl Marks {
    fn new(surfaces: usize) -> Self {
        Self {
            list: 0,
            at: vec![(0, 0); surfaces],
        }
    }

    fn clear(&mut self) {
        self.list += 1;
    }

    fn set(&mut self, id: SurfaceId, at: usize) {
        self.at[id] = (self.list, at as u32);
    }

    fn get(&self, id: SurfaceId) -> Option<usize> {
        let (list, at) = self.at[id];
        (list == self.list).then_some(at as usize)
    }
}

/// Ground spread out flat, see [`SurfaceMap::sheet`]. Its cells are those of the
/// map seen from above.
#[derive(Debug, Clone, PartialEq)]
pub struct Sheet {
    /// Cells along x.
    pub width: usize,
    /// Cells along y.
    pub height: usize,
    /// Side of a cell \[m\].
    pub resolution: f64,
    /// Corner of the first cell.
    pub origin: Point2D,
    /// So many surfaces of the way are on it.
    pub steps: usize,
    ground: Vec<u32>,
    closed: Vec<bool>,
}

impl Sheet {
    /// The surface shown at this place.
    pub fn surface_at(&self, x: f64, y: f64) -> Option<SurfaceId> {
        self.surface_in(self.cell_at(x, y)?)
    }

    /// The surface shown in a cell, counted row by row.
    pub fn surface_in(&self, cell: usize) -> Option<SurfaceId> {
        let id = *self.ground.get(cell)?;
        (id != NONE).then_some(id as usize)
    }

    /// Row by row, whether a cell has no ground, or lies at a drop.
    pub fn closed(&self) -> &[bool] {
        &self.closed
    }

    /// Number of the cell at this place.
    pub fn cell_at(&self, x: f64, y: f64) -> Option<usize> {
        let cx = ((x - self.origin.x) / self.resolution).floor();
        let cy = ((y - self.origin.y) / self.resolution).floor();
        let inside = cx >= 0.0 && cy >= 0.0 && cx < self.width as f64 && cy < self.height as f64;
        inside.then(|| cy as usize * self.width + cx as usize)
    }
}

/// Heights in one cell, upwards, that have room for the robot above.
fn ground(seen: &[(f32, u32)], config: &SurfaceConfig) -> Vec<f64> {
    let same = config.max_step.min(ROUGH).max(config.scatter);
    let mut found = Vec::new();
    for (i, (top, _)) in seen.iter().enumerate() {
        let top = f64::from(*top);
        if seen
            .get(i + 1)
            .map_or(true, |next| f64::from(next.0) - top > config.robot_height)
        {
            // The top is the highest of many, so take what is just below too.
            let same = seen[..=i]
                .iter()
                .rev()
                .take_while(|v| top - f64::from(v.0) <= same);
            let (sum, n) = same.fold((0.0, 0.0), |(s, n), (z, many)| {
                (s + f64::from(*z) * f64::from(*many), n + f64::from(*many))
            });
            found.push(sum / n);
        }
    }
    found
}

/// Put ground where there are no points between ground at both sides.
fn fill_gaps(
    columns: &mut Vec<(usize, Vec<f64>, Vec<f64>)>,
    width: usize,
    height: usize,
    config: &SurfaceConfig,
) {
    let most = (config.fill_gaps / config.resolution).round() as i64;
    if most < 1 {
        return;
    }
    let mut place = vec![NONE; width * height];
    for (k, c) in columns.iter().enumerate() {
        place[c.0] = k as u32;
    }
    let mut added: HashMap<usize, Vec<f64>> = HashMap::new();
    let rise = config.max_slope.tan() * config.resolution;
    for cell in 0..width * height {
        let (x, y) = ((cell % width) as i64, (cell / width) as i64);
        let look = |k: usize, steps: i64| -> &[f64] {
            let (nx, ny) = (x + AROUND[k].0 * steps, y + AROUND[k].1 * steps);
            if nx < 0 || ny < 0 || nx >= width as i64 || ny >= height as i64 {
                return &[];
            }
            match place[ny as usize * width + nx as usize] {
                NONE => &[],
                at => &columns[at as usize].1,
            }
        };
        let here: &[f64] = match place[cell] {
            NONE => &[],
            at => &columns[at as usize].2,
        };
        // Something is there already, on the ground or in the robot's way.
        let taken = |z: f64, new: &[f64]| {
            let near = |v: &f64| {
                *v > z - 2.0 * config.max_step - config.scatter - rise
                    && *v < z + config.robot_height
            };
            here.iter().any(near) || new.iter().any(near)
        };
        let mut new: Vec<f64> = Vec::new();
        for k in 0..4 {
            for a in 1..=most {
                for b in 1..=most + 1 - a {
                    for &za in look(k, a) {
                        for &zb in look(k + 4, b) {
                            let far = (a + b) as f64;
                            let z = (za * b as f64 + zb * a as f64) / far;
                            if (za - zb).abs() <= config.max_step + config.scatter + rise * far
                                && !taken(z, &new)
                            {
                                new.push(z);
                            }
                        }
                    }
                }
            }
        }
        if !new.is_empty() {
            added.insert(cell, new);
        }
    }
    for (cell, new) in added {
        let at = match place[cell] {
            NONE => {
                columns.push((cell, Vec::new(), Vec::new()));
                columns.len() - 1
            }
            at => at as usize,
        };
        columns[at].1.extend(new);
        columns[at].1.sort_unstable_by(f64::total_cmp);
    }
    columns.sort_unstable_by_key(|c| c.0);
}

fn invalid(message: String) -> RoboticsError {
    RoboticsError::InvalidParameter(message)
}

fn no_way(message: String) -> RoboticsError {
    RoboticsError::PlanningError(message)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Points on a plane over a rectangle, 5 cm apart.
    fn plane(
        points: &mut Vec<Point3D>,
        x: (f64, f64),
        y: (f64, f64),
        mut z: impl FnMut(f64, f64) -> f64,
    ) {
        let n = |r: (f64, f64)| ((r.1 - r.0) / 0.05).round() as usize;
        for i in 0..n(x) {
            for j in 0..n(y) {
                let (px, py) = (x.0 + 0.05 * i as f64 + 0.02, y.0 + 0.05 * j as f64 + 0.02);
                points.push(Point3D::new(px, py, z(px, py)));
            }
        }
    }

    /// A street, a bridge of 1.2 m over it, and a ramp at one end.
    fn bridge(slope: f64) -> SurfaceMap {
        let mut points = Vec::new();
        let run = 1.2 / slope.tan();
        plane(&mut points, (0.0, 12.0 + run), (0.0, 6.0), |_, _| 0.0);
        plane(&mut points, (0.0, 10.0), (2.0, 4.0), |_, _| 1.2);
        plane(&mut points, (10.0, 10.0 + run), (2.0, 4.0), |x, _| {
            1.2 - (x - 10.0) * slope.tan()
        });
        SurfaceMap::from_points(points, SurfaceConfig::default()).unwrap()
    }

    #[test]
    fn goes_under_and_over_a_bridge() {
        let map = bridge(0.2);
        // Across the street, straight below the bridge.
        let below = map
            .plan(Point3D::new(5.0, 0.5, 0.0), Point3D::new(5.0, 5.5, 0.0))
            .unwrap();
        assert!(below
            .iter()
            .all(|p| p.z.abs() < 0.02 && (p.x - 5.0).abs() < 0.6));
        // The same place on the bridge is far away.
        let up = map
            .plan(Point3D::new(5.0, 3.0, 0.0), Point3D::new(5.0, 3.0, 1.2))
            .unwrap();
        let length: f64 = up.windows(2).map(|w| w[0].distance(&w[1])).sum();
        assert!(
            (up[up.len() - 1].z - 1.2).abs() < 0.02 && length > 18.0,
            "{length}"
        );
        for w in up.windows(2) {
            assert!((w[0].z - w[1].z).abs() < 0.07, "{w:?}");
        }
    }

    #[test]
    fn a_ramp_too_steep_is_no_way() {
        let map = bridge(0.35);
        let (from, to) = (Point3D::new(5.0, 0.5, 0.0), Point3D::new(5.0, 3.0, 1.2));
        assert!(map.plan(from, to).is_err());
    }

    #[test]
    fn a_beam_shuts_the_way_for_a_tall_robot_only() {
        let mut points = Vec::new();
        plane(&mut points, (0.0, 6.0), (0.0, 2.0), |_, _| 0.0);
        plane(&mut points, (3.0, 3.2), (0.0, 2.0), |_, _| 0.7);
        for (robot_height, passes) in [(0.5, true), (0.9, false)] {
            let config = SurfaceConfig {
                robot_height,
                ..Default::default()
            };
            let map = SurfaceMap::from_points(points.clone(), config).unwrap();
            let way = map.plan(Point3D::new(1.0, 1.0, 0.0), Point3D::new(5.0, 1.0, 0.0));
            assert_eq!(way.is_ok(), passes, "{robot_height}");
        }
    }

    #[test]
    fn steps_and_drops_end_the_ground() {
        let up = |step: f64, max_step: f64| {
            let mut points = Vec::new();
            plane(&mut points, (0.0, 3.0), (0.0, 2.0), |_, _| 0.0);
            plane(&mut points, (3.0, 6.0), (0.0, 2.0), |_, _| step);
            let map = SurfaceMap::from_points(
                points,
                SurfaceConfig {
                    max_step,
                    ..Default::default()
                },
            )
            .unwrap();
            map.plan(Point3D::new(1.0, 1.0, 0.0), Point3D::new(5.0, 1.0, step))
                .is_ok()
        };
        assert!(up(0.03, 0.04) && !up(0.17, 0.04) && !up(-0.17, 0.04));
        // The limit is the limit, for lower and for higher ones.
        assert!(!up(0.055, 0.04) && !up(-0.055, 0.04));
        assert!(up(0.09, 0.1) && up(-0.09, 0.1) && !up(0.12, 0.1));
    }

    #[test]
    fn small_gaps_are_ground_and_wide_ones_are_not() {
        let across = |gap: f64| {
            let mut points = Vec::new();
            plane(&mut points, (0.0, 3.0), (0.0, 2.0), |_, _| 0.0);
            plane(&mut points, (3.0 + gap, 6.0), (0.0, 2.0), |_, _| 0.0);
            let map = SurfaceMap::from_points(points, SurfaceConfig::default()).unwrap();
            map.plan(Point3D::new(1.0, 1.0, 0.0), Point3D::new(5.0, 1.0, 0.0))
                .is_ok()
        };
        assert!(across(0.2) && !across(0.5));
    }

    #[test]
    fn a_sheet_ends_before_the_way_crosses_itself() {
        let map = bridge(0.2);
        // Below the bridge, round to the ramp and over the same place.
        let way = map
            .plan_around(
                Point3D::new(5.0, 3.0, 0.0),
                Point3D::new(1.0, 3.0, 1.2),
                &HashSet::new(),
            )
            .unwrap();
        let first = map.sheet(&way, 1.0, 5.0);
        assert!(
            first.steps > 50 && first.steps < way.len(),
            "{}",
            first.steps
        );
        // On the street the sheet shows the street.
        let id = first.surface_at(5.0, 3.0).unwrap();
        assert!(map.surfaces()[id].position.z.abs() < 0.02);
        assert!(!first.closed()[first.cell_at(5.0, 3.0).unwrap()]);
        // The rest is on the next one, where the edge of the bridge is closed.
        let next = map.sheet(&way[first.steps - 10..], 1.0, 5.0);
        assert_eq!(next.steps, way.len() - first.steps + 10);
        let id = next.surface_at(5.0, 3.0).unwrap();
        assert!((map.surfaces()[id].position.z - 1.2).abs() < 0.02);
        let closed = |y: f64| next.cell_at(5.0, y).map_or(true, |c| next.closed()[c]);
        assert!(!closed(3.0) && !closed(3.7) && (closed(3.95) || closed(4.05)));
    }

    #[test]
    fn goes_another_way_round_what_is_blocked() {
        let mut points = Vec::new();
        plane(&mut points, (0.0, 6.0), (0.0, 4.0), |_, _| 0.0);
        let map = SurfaceMap::from_points(points, SurfaceConfig::default()).unwrap();
        let (from, to) = (Point3D::new(1.0, 1.0, 0.0), Point3D::new(5.0, 1.0, 0.0));
        let wall: HashSet<usize> = (0..25)
            .filter_map(|k| map.surface_at(Point3D::new(3.05, 0.05 + 0.1 * k as f64, 0.0), 0.1))
            .collect();
        let way = map.plan_around(from, to, &wall).unwrap();
        let most = way
            .iter()
            .map(|id| map.surfaces()[*id].position.y)
            .fold(0.0, f64::max);
        assert!(most > 2.6, "{most}");
    }

    /// As in maps that were made while driving: even ground is some centimetres
    /// thick there.
    #[test]
    fn smooths_ground_that_scatters() {
        let mut state = 7u64;
        let mut noise = || {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            0.12 * ((state >> 33) as f64 / (1u64 << 31) as f64 - 0.5)
        };
        // Level, a slope of 10 degrees, and a step of 0.2 m at the end.
        let ground = |x: f64| match x {
            x if x < 4.0 => 0.0,
            x if x < 8.0 => (x - 4.0) * 10f64.to_radians().tan(),
            x if x < 12.0 => 4.0 * 10f64.to_radians().tan(),
            _ => 4.0 * 10f64.to_radians().tan() + 0.2,
        };
        let mut points = Vec::new();
        plane(&mut points, (0.0, 15.0), (0.0, 3.0), |x, _| {
            ground(x) + noise()
        });
        let raw = SurfaceMap::from_points(points, SurfaceConfig::default()).unwrap();
        let (from, on_top) = (Point3D::new(1.0, 1.5, 0.0), Point3D::new(10.0, 1.5, 0.7));
        assert!(raw.plan(from, on_top).is_err());
        let scatter = raw.scatter();
        assert!((0.015..0.07).contains(&scatter), "{scatter}");
        let config = SurfaceConfig {
            scatter,
            ..Default::default()
        };
        let map = raw.with_config(config).unwrap();
        assert!(map.scatter() < 0.5 * scatter, "{}", map.scatter());
        let way = map.plan(from, on_top).unwrap();
        for p in &way {
            // Within what it was smoothed by; the points on top were taken.
            assert!((p.z - ground(p.x)).abs() < 0.06, "{p}");
        }
        assert!(map.plan(from, Point3D::new(13.5, 1.5, 0.9)).is_err());

        // Ground that is even needs none.
        assert!(bridge(0.2).scatter() < 0.005);
        let thick = SurfaceConfig {
            scatter: 0.3,
            ..Default::default()
        };
        assert!(raw.with_config(thick).is_err());
    }

    #[test]
    fn says_what_is_wrong_with_the_input() {
        assert!(SurfaceMap::from_points([], SurfaceConfig::default()).is_err());
        let one = [Point3D::new(0.0, 0.0, 0.0)];
        let config = SurfaceConfig {
            max_slope: 2.0,
            ..Default::default()
        };
        assert!(SurfaceMap::from_points(one, config).is_err());
        let map = SurfaceMap::from_points(one, SurfaceConfig::default()).unwrap();
        assert!(map.plan(Point3D::new(9.0, 0.0, 0.0), one[0]).is_err());
    }
}
