//! Where a robot can drive or walk in a 3D point cloud: floors, ramps, stairs and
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

mod file;
mod footholds;
mod why;
pub use why::{Limit, MapFault, NoWay, Shortfall};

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
/// Points that scatter less need no smoothing, and what is measured as more than
/// the second is taken for something else, such as plants \[m\].
const SCATTER: (f64, f64) = (0.02, 0.1);
/// Whatever takes steps from this height on has legs, and steps are told otherwise \[m\].
const WALKS: f64 = 0.06;
/// No cell, no surface.
const NONE: u32 = u32::MAX;

/// What the robot can drive over, and how the points are taken.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceConfig {
    /// Side of a cell \[m\]. Most cells need a point on each surface, see
    /// [`SurfaceMap::resolution_for`].
    pub resolution: f64,
    /// Radius of the robot \[m\].
    pub robot_radius: f64,
    /// Height that has to be free above the ground \[m\].
    pub robot_height: f64,
    /// Highest step that the wheels take, or the legs \[m\]. Stairs need cells of 5 cm, and
    /// a [`Walker`](crate::walker::Walker) that finds places for the feet on them.
    pub max_step: f64,
    /// Steepest slope that it drives on, up, down or across \[rad\].
    pub max_slope: f64,
    /// Places without points are taken for ground if there is ground at both
    /// sides, no further apart than this \[m\]. A hole that is not wider is
    /// not seen, so keep it below what the wheels get over.
    pub fill_gaps: f64,
    /// How far the points of even ground scatter in height \[m\], or `None` to
    /// have it measured, which [`SurfaceMap::scatter`] tells. The ground is smoothed
    /// by that much. If it was measured, only where the points do scatter, and steps
    /// higher than `max_step` and the scatter together still end the ground: on a map
    /// that is rough all over it may fall into parts. If it is given, all of the map
    /// is smoothed, which joins those, but kerbs of some centimetres more than
    /// `max_step` can pass for ramps. So give it only where there are none.
    pub scatter: Option<f64>,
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
            scatter: None,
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
            ("scatter", self.scatter.unwrap_or(0.0)),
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
        if self.scatter.unwrap_or(0.0) >= 0.5 * self.robot_height {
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
    /// What the ground is smoothed by.
    scatter: f64,
    /// What was measured, if it was.
    measured: Option<f64>,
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
        let points: Vec<[f64; 3]> = points
            .into_iter()
            .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
            .map(|p| [p.x, p.y, p.z])
            .collect();
        if points.is_empty() {
            return Err(invalid("there are no points".into()));
        }
        if points.len() >= NONE as usize {
            return Err(invalid("there are too many points".into()));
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
        // Heights only, those of each cell together and upwards.
        let mut ends = vec![0u32; width * height + 1];
        for p in &points {
            ends[cell(p) + 1] += 1;
        }
        for i in 0..width * height {
            ends[i + 1] += ends[i];
        }
        let mut heights = vec![0.0; points.len()];
        let mut free = ends.clone();
        for p in &points {
            let at = &mut free[cell(p)];
            heights[*at as usize] = p[2];
            *at += 1;
        }
        drop((points, free));

        let mut first_seen = vec![0; width * height + 1];
        let mut seen: Vec<(f32, u32)> = Vec::new();
        for (at, ends) in ends.windows(2).enumerate() {
            let column = &mut heights[ends[0] as usize..ends[1] as usize];
            column.sort_unstable_by(f64::total_cmp);
            let mut from = 0;
            for k in 1..=column.len() {
                if k == column.len() || column[k] - column[from] > SAME {
                    let sum: f64 = column[from..k].iter().sum();
                    seen.push(((sum / (k - from) as f64) as f32, (k - from) as u32));
                    from = k;
                }
            }
            first_seen[at + 1] = seen.len() as u32;
        }
        drop((heights, ends));
        let size = (width, height);
        let origin = Point2D::new(origin[0], origin[1]);
        Self::smoothed(config, None, origin, size, first_seen, seen)
    }

    /// The first of these sizes of cells, fine ones first, that suits a map: most of
    /// its cells need some points, or the ground falls into holes. The last one, if
    /// none does. For [`SurfaceConfig::resolution`].
    pub fn resolution_for(points: &[Point3D], sizes: &[f64]) -> Option<f64> {
        /// Points for each cell that has any.
        const EACH: f64 = 4.0;
        let fits = |size: f64| {
            let cell = |v: f64| (v / size).floor() as i64;
            let mut filled = HashSet::new();
            let mut last = None;
            for p in points {
                // Those of one scan often lie next to one another.
                let at = Some((cell(p.x), cell(p.y)));
                if at != last {
                    filled.extend(at);
                    last = at;
                    if filled.len() as f64 * EACH > points.len() as f64 {
                        return false;
                    }
                }
            }
            true
        };
        let found = sizes.iter().copied().find(|size| fits(*size));
        found.or(sizes.last().copied())
    }

    /// The same points for other limits, or another robot. The resolution has to
    /// stay as it is, or become a whole multiple of that.
    pub fn with_config(&self, config: SurfaceConfig) -> RoboticsResult<Self> {
        config.validate()?;
        if config.resolution != self.config.resolution {
            let times = config.resolution / self.config.resolution;
            if times.round() < 2.0 || (times - times.round()).abs() > 1e-6 {
                let now = self.config.resolution;
                return Err(invalid(format!(
                    "the resolution can only be changed to a whole multiple of {now} m"
                )));
            }
            return self.coarser(config, times.round() as usize);
        }
        let (first, seen) = (self.first_seen.clone(), self.seen.clone());
        let size = (self.width, self.height);
        Self::smoothed(config, self.measured, self.origin, size, first, seen)
    }

    /// With so many cells made one, along x and y.
    fn coarser(&self, config: SurfaceConfig, times: usize) -> RoboticsResult<Self> {
        // The outermost cells are empty and stay so.
        let to = |at: usize| at.div_ceil(times);
        let [width, height] = [self.width, self.height].map(|n| to(n - 2) + 2);
        let mut first_seen = vec![0; width * height + 1];
        let mut seen = Vec::with_capacity(self.seen.len());
        for y in 0..height {
            for x in 0..width {
                let from = seen.len();
                let old = |at: usize| (at * times + 1).saturating_sub(times)..at * times + 1;
                for y in old(y).filter(|y| *y < self.height) {
                    for x in old(x).filter(|x| *x < self.width) {
                        let cell = y * self.width + x;
                        let ends = [self.first_seen[cell], self.first_seen[cell + 1]];
                        seen.extend_from_slice(&self.seen[ends[0] as usize..ends[1] as usize]);
                    }
                }
                seen[from..].sort_unstable_by(|a: &(f32, u32), b| a.0.total_cmp(&b.0));
                first_seen[y * width + x + 1] = seen.len() as u32;
            }
        }
        let shift = (times - 1) as f64 * self.config.resolution;
        let origin = Point2D::new(self.origin.x - shift, self.origin.y - shift);
        Self::smoothed(config, None, origin, (width, height), first_seen, seen)
    }

    fn smoothed(
        config: SurfaceConfig,
        measured: Option<f64>,
        origin: Point2D,
        size: (usize, usize),
        first_seen: Vec<u32>,
        seen: Vec<(f32, u32)>,
    ) -> RoboticsResult<Self> {
        let most = 0.4 * config.robot_height;
        let mut measured = measured;
        let given = config.scatter.or(measured.map(|m| m.min(most)));
        let start = given.unwrap_or(0.0);
        let mut map = Self::spread_out(config, start, origin, size, first_seen, seen)?;
        if given.is_none() {
            // No more than an estimate, so in whole centimetres.
            let found = (100.0 * map.measure_scatter()).ceil() / 100.0;
            let found = if found > SCATTER.0 { found } else { 0.0 }.min(SCATTER.1);
            measured = Some(found);
            if found > 0.0 {
                let (first, seen) = (map.first_seen, map.seen);
                map = Self::spread_out(config, found.min(most), origin, size, first, seen)?;
            }
        }
        map.measured = measured;
        let rough: Vec<f64> = map.surfaces.iter().map(|s| s.position.z).collect();
        let around = map.smooth();
        map.sharpen();
        map.join();
        if config.scatter.is_none() {
            map.part_at_steps(&rough, &around);
        }
        map.measure_slopes();
        map.measure_edges();
        Ok(map)
    }

    /// The ground in each cell, not joined yet.
    fn spread_out(
        config: SurfaceConfig,
        scatter: f64,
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
                columns.push((at, ground(column, &config, scatter), z));
            }
        }
        fill_gaps(&mut columns, width, height, &config, scatter);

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
        Ok(Self {
            config,
            scatter,
            measured: None,
            origin,
            width,
            height,
            first_seen,
            seen,
            first,
            cells,
            next: vec![[NONE; 8]; surfaces.len()],
            surfaces,
        })
    }

    /// What it was made with.
    pub fn config(&self) -> &SurfaceConfig {
        &self.config
    }

    /// All ground that was found, also where the robot cannot go.
    pub fn surfaces(&self) -> &[Surface] {
        &self.surfaces
    }

    /// The points it was made from, as far as they are kept: in the middle of their
    /// cell, those at nearly the same height as one.
    pub fn points(&self) -> impl Iterator<Item = Point3D> + '_ {
        let middle = |k: usize| (k as f64 + 0.5) * self.config.resolution;
        self.first_seen
            .windows(2)
            .enumerate()
            .flat_map(move |(cell, ends)| {
                let x = self.origin.x + middle(cell % self.width);
                let y = self.origin.y + middle(cell / self.width);
                let column = &self.seen[ends[0] as usize..ends[1] as usize];
                column
                    .iter()
                    .map(move |p| Point3D::new(x, y, f64::from(p.0)))
            })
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

    /// The surfaces joined to this one that the robot can go on to, if it can be on
    /// those that are `inside`. It does not cut the corner between two of them.
    pub fn neighbours(
        &self,
        id: SurfaceId,
        inside: impl Fn(SurfaceId) -> bool,
    ) -> impl Iterator<Item = SurfaceId> {
        let next = self.next[id];
        let open = next.map(|n| n != NONE && inside(n as usize));
        (0..8)
            .filter(move |k| open[*k] && (k % 2 == 0 || open[k - 1] && open[(k + 1) % 8]))
            .map(move |k| next[k] as usize)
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
            for n in self.neighbours(id, &inside) {
                if done[n] {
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
        let mut marks = Marks::new(self.surfaces.len());
        let mut steps = 0;
        'way: for &id in way {
            let ball = self.ball(id, margin, |_, _| false, Some(&mut marks));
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
        let (gx, gy) = self.gradient(id, |id, k| self.is_step(id, k), None);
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

    /// Take out what the points scatter, and return how much that is around each
    /// surface. Steps that are higher stay sharp.
    fn smooth(&mut self) -> Vec<f64> {
        /// So often: the more, the wider.
        const TIMES: usize = 4;
        if self.scatter == 0.0 {
            return vec![0.0; self.surfaces.len()];
        }
        let rise = self.config.max_slope.tan() * self.config.resolution;
        let scatter = match self.config.scatter {
            Some(_) => vec![self.scatter; self.surfaces.len()],
            None => self.scatter_around(),
        };
        for _ in 0..TIMES {
            let smooth: Vec<f64> = (0..self.surfaces.len())
                .map(|id| {
                    // In pairs, or the edge of a slope would sink.
                    if scatter[id] == 0.0 {
                        return self.surfaces[id].position.z;
                    }
                    let pairs = self.beside(id, scatter[id] + rise);
                    let (sum, n) = pairs.fold((0.0, 0.0), |(s, n), [a, b]| (s + a + b, n + 2.0));
                    (self.surfaces[id].position.z + sum) / (1.0 + n)
                })
                .collect();
            for (surface, z) in self.surfaces.iter_mut().zip(smooth) {
                surface.position.z = z;
            }
        }
        scatter
    }

    /// The edge of a step lies inside of a cell, and the points on its front give that one
    /// any height between. Take those cells to the side that is nearer, or a walking robot
    /// finds slopes there. Not for wheels: what they get over is not that high.
    fn sharpen(&mut self) {
        /// Height of such a step, and how even it is on both sides \[m\].
        const HIGH: f64 = 0.09;
        const EVEN: f64 = 0.03;
        if self.config.max_step < WALKS {
            return;
        }
        let most = self.config.max_step + self.scatter + 0.02;
        let near = |id: SurfaceId, k: usize| {
            let (dx, dy) = AROUND[k];
            let other = self.cells[id] as i64 + dy * self.width as i64 + dx;
            let other = usize::try_from(other)
                .ok()
                .filter(|o| *o + 1 < self.first.len())?;
            let away =
                |n: &usize| (self.surfaces[*n].position.z - self.surfaces[id].position.z).abs();
            let near = self.stack(other).min_by(|a, b| away(a).total_cmp(&away(b)));
            near.filter(|n| away(n) <= most)
        };
        let z = |id: SurfaceId| self.surfaces[id].position.z;
        let sharp: Vec<(SurfaceId, f64)> = (0..self.surfaces.len())
            .filter_map(|id| {
                [0, 2].into_iter().find_map(|k| {
                    let sides = [k, k + 4].map(|k| {
                        let one = near(id, k)?;
                        let two = near(one, k)?;
                        ((z(two) - z(one)).abs() < EVEN).then(|| z(one))
                    });
                    let [Some(a), Some(b)] = sides else {
                        return None;
                    };
                    let between = (z(id) - a) * (z(id) - b) < 0.0;
                    let nearer = if (z(id) - a).abs() < (z(id) - b).abs() {
                        a
                    } else {
                        b
                    };
                    (between && (a - b).abs() > HIGH).then_some((id, nearer))
                })
            })
            .collect();
        for (id, z) in sharp {
            self.surfaces[id].position.z = z;
        }
    }

    /// Smoothing makes ramps of steps too. So those are looked for in the heights from
    /// before: what one side is higher than the other, less what a slope would be.
    fn part_at_steps(&mut self, rough: &[f64], scatter: &[f64]) {
        if self.scatter == 0.0 {
            return;
        }
        let mut high = Vec::new();
        for k in [0, 2] {
            for (id, rise) in self.rises(k, rough, |id| scatter[id] > 0.0) {
                if rise.abs() > self.config.max_step + scatter[id] {
                    high.push((id, k));
                }
            }
        }
        for (id, k) in high {
            for k in [k, k + 4] {
                let n = std::mem::replace(&mut self.next[id][k], NONE);
                if n != NONE {
                    self.next[n as usize][(k + 4) % 8] = NONE;
                }
            }
        }
    }

    /// Height of a step at each of these surfaces, along x or y as `k` is 0 or 2, and
    /// below zero if it goes down there.
    fn rises(
        &self,
        k: usize,
        rough: &[f64],
        of: impl Fn(SurfaceId) -> bool,
    ) -> Vec<(SurfaceId, f64)> {
        /// Cells on each side of a step.
        const SIDE: usize = 3;
        let go =
            |id: usize, k: usize| Some(self.next[id][k] as usize).filter(|n| *n != NONE as usize);
        // Along the step nothing changes, so that all this scatters less.
        let level = |id: usize| {
            let beside = [k + 2, (k + 6) % 8].into_iter().filter_map(|k| go(id, k));
            let (sum, n) = beside.fold((rough[id], 1.0), |(s, n), id| (s + rough[id], n + 1.0));
            sum / n
        };
        // Mean and slope of one side, away from here, lowest and highest.
        let side = |id: usize, k: usize| {
            let (mut at, mut z) = (id, [0.0; SIDE]);
            for z in &mut z {
                at = go(at, k)?;
                *z = level(at);
            }
            let slope = (z[SIDE - 1] - z[0]) / (SIDE - 1) as f64;
            let ends = z.iter().fold((z[0], z[0]), |e, v| (v.min(e.0), v.max(e.1)));
            Some((z.iter().sum::<f64>() / SIDE as f64, slope, ends))
        };
        (0..self.surfaces.len())
            .filter(|id| of(*id))
            .filter_map(|id| {
                let (a, b) = (side(id, k)?, side(id, k + 4)?);
                let rise = a.0 - b.0 - (SIDE + 1) as f64 * 0.5 * (a.1 - b.1);
                let most = (a.2 .1 - b.2 .0).max(b.2 .1 - a.2 .0);
                Some((id, rise.clamp(-most, most)))
            })
            .collect()
    }

    /// How far the points of even ground scatter in height \[m\], as it was
    /// [given](SurfaceConfig::scatter) or measured. The ground is smoothed by that.
    pub fn scatter(&self) -> f64 {
        self.scatter
    }

    /// Nine out of ten cells are that close to the mean of two at their sides.
    fn measure_scatter(&self) -> f64 {
        let mut off: Vec<f64> = (0..self.surfaces.len())
            .filter_map(|id| self.unevenness(id))
            .collect();
        nine_of_ten(&mut off)
    }

    /// How far a cell is off the mean of two at its sides. The edge of a step is
    /// straight, so along it cells are even: what counts is the least of all
    /// directions, and that is so much less for points that scatter.
    fn unevenness(&self, id: SurfaceId) -> Option<f64> {
        const LEAST: f64 = 1.83;
        let z = self.surfaces[id].position.z;
        let (n, off) = self
            .beside(id, 0.15)
            .map(|[a, b]| (0.5 * (a + b) - z).abs())
            .fold((0, f64::INFINITY), |(n, least), v| (n + 1, least.min(v)));
        (n == 4).then_some(LEAST * off)
    }

    /// The same for the ground around each surface. Where it is even nothing has to
    /// be smoothed, and kerbs stay what they are, however rough it is elsewhere.
    fn scatter_around(&self) -> Vec<f64> {
        /// Side of the blocks, of which one and those around it count \[m\].
        const BLOCK: f64 = 0.8;
        let block = |id: usize| {
            let p = self.surfaces[id].position;
            [p.x, p.y, p.z].map(|v| (v / BLOCK).floor() as i64)
        };
        let mut blocks: HashMap<[i64; 3], (Vec<f64>, f64)> = HashMap::new();
        for id in 0..self.surfaces.len() {
            let all = &mut blocks.entry(block(id)).or_default().0;
            all.extend(self.unevenness(id));
        }
        let keys: Vec<_> = blocks.keys().copied().collect();
        let mut near = Vec::new();
        for [x, y, z] in keys {
            near.clear();
            for k in 0..27 {
                let other = [x + k % 3 - 1, y + k / 3 % 3 - 1, z + k / 9 - 1];
                near.extend(blocks.get(&other).into_iter().flat_map(|b| &b.0));
            }
            let found = nine_of_ten(&mut near);
            if let Some(block) = blocks.get_mut(&[x, y, z]) {
                let least = SCATTER.0;
                block.1 = if found > least {
                    found.min(self.scatter)
                } else {
                    0.0
                };
            }
        }
        let all = 0..self.surfaces.len();
        all.map(|id| blocks[&block(id)].1).collect()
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

    /// Whether the ground ends at a step there, and a new piece begins.
    fn is_step(&self, id: SurfaceId, k: usize) -> bool {
        /// Rises this much higher than any slope are no matter of how it goes on, over
        /// one cell and over two, as the edge can lie inside of one \[m\]. Those that
        /// wheels take are lower, and so told by `step`.
        const PLAIN: [f64; 2] = [0.06, 0.09];
        let go =
            |id: usize, k: usize| Some(self.next[id][k] as usize).filter(|n| *n != NONE as usize);
        let Some(n) = go(id, k) else { return false };
        let far = [1.0, std::f64::consts::SQRT_2][k % 2] * self.config.resolution;
        let slope = self.config.max_slope.tan() * far;
        let z = |id: usize| self.surfaces[id].position.z;
        let two = [(go(id, (k + 4) % 8), Some(n)), (Some(id), go(n, k))];
        (z(n) - z(id)).abs() > slope + PLAIN[0]
            || two.iter().any(|(a, b)| {
                a.zip(*b)
                    .is_some_and(|(a, b)| (z(b) - z(a)).abs() > 2.0 * slope + PLAIN[1])
            })
            || self.step(id, k) > 0.0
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
        // Between two steps, one cell wide: that is their edges, and no slope.
        let narrow = 0.2 * n * self.config.resolution.powi(2);
        if self.config.max_step >= WALKS && det < narrow * (xx + yy) {
            return (0.0, 0.0);
        }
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
            .map(|id| (0..8).fold(0, |all, k| all | u8::from(self.is_step(id, k)) << k))
            .collect();
        let mut marks = Marks::new(self.surfaces.len());
        for id in 0..self.surfaces.len() {
            let step = |id: usize, k: usize| steps[id] >> k & 1 == 1;
            let (gx, gy) = self.gradient(id, step, Some(&mut marks));
            self.surfaces[id].slope = gx.hypot(gy).atan();
        }
    }

    /// Numbers that are the same for surfaces that the ground joins.
    fn parts(&self) -> Vec<u32> {
        let mut parts = vec![NONE; self.surfaces.len()];
        let mut open = Vec::new();
        for first in 0..self.surfaces.len() {
            if parts[first] != NONE {
                continue;
            }
            parts[first] = first as u32;
            open.push(first);
            while let Some(id) = open.pop() {
                for n in self.next[id].into_iter().filter(|n| *n != NONE) {
                    if parts[n as usize] == NONE {
                        parts[n as usize] = first as u32;
                        open.push(n as usize);
                    }
                }
            }
        }
        parts
    }

    /// Whether there is ground next to this that is only joined to it by a way
    /// round. A [`Sheet`] closes both cells then, and there has to be a way on it too.
    fn is_at_drop(&self, id: SurfaceId, parts: &[u32]) -> bool {
        let z = self.surfaces[id].position.z;
        (0..8).step_by(2).any(|k| {
            let (dx, dy) = AROUND[k];
            let other = (self.cells[id] as i64 + dy * self.width as i64 + dx) as usize;
            self.next[id][k] == NONE
                && self.stack(other).any(|n| {
                    parts[n] == parts[id]
                        && (self.surfaces[n].position.z - z).abs() < self.config.robot_height
                })
        })
    }

    /// How far it is to where the ground ends.
    fn measure_edges(&mut self) {
        let res = self.config.resolution;
        let reach = self.config.robot_radius + 1.0;
        // Beyond the last cell of ground, that is where the next one would be.
        let mut open = BinaryHeap::new();
        let mut from: Vec<Option<Point2D>> = vec![None; self.surfaces.len()];
        let parts = self.parts();
        for (id, from) in from.iter_mut().enumerate() {
            let p = self.surfaces[id].position;
            let steep = self.surfaces[id].slope > self.config.max_slope;
            let ends = (0..8).filter(|k| self.next[id][*k] == NONE).map(|k| {
                let (dx, dy) = AROUND[k];
                Point2D::new(p.x + dx as f64 * res, p.y + dy as f64 * res)
            });
            let here = steep || self.is_at_drop(id, &parts);
            for end in ends.chain(here.then_some(Point2D::new(p.x, p.y))) {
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
        let mut best = Best::new(from, self.surfaces.len());
        let mut open: BinaryHeap<_> = from
            .iter()
            .map(|id| (Reverse(OrderedFloat(0.0)), *id))
            .collect();
        let mut all = Vec::new();
        while let Some((Reverse(away), id)) = open.pop() {
            if away.0 > *best.at(id) {
                continue;
            }
            all.push((id, away.0));
            for (k, n) in self.next[id].iter().enumerate() {
                let further =
                    away.0 + self.config.resolution * [1.0, std::f64::consts::SQRT_2][k % 2];
                let n = *n as usize;
                if n == NONE as usize || further > reach {
                    continue;
                }
                let best = best.at(n);
                if further < *best {
                    *best = further;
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

/// The shortest distance to each surface so far.
enum Best {
    Few(HashMap<SurfaceId, f64>),
    /// For all of the map: faster, if it is not for a few of them only.
    All(Vec<f64>),
}

impl Best {
    fn new(from: &[SurfaceId], surfaces: usize) -> Self {
        let mut best = if from.len() > 256 {
            Self::All(vec![f64::INFINITY; surfaces])
        } else {
            Self::Few(HashMap::new())
        };
        for id in from {
            *best.at(*id) = 0.0;
        }
        best
    }

    fn at(&mut self, id: SurfaceId) -> &mut f64 {
        match self {
            Self::Few(best) => best.entry(id).or_insert(f64::INFINITY),
            Self::All(best) => &mut best[id],
        }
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

/// The value that nine out of ten are below, or 0 without any.
fn nine_of_ten(all: &mut [f64]) -> f64 {
    let at = all.len() * 9 / 10;
    if all.is_empty() {
        return 0.0;
    }
    *all.select_nth_unstable_by(at, f64::total_cmp).1
}

/// Heights in one cell, upwards, that have room for the robot above.
fn ground(seen: &[(f32, u32)], config: &SurfaceConfig, scatter: f64) -> Vec<f64> {
    let same = config.max_step.min(ROUGH).max(scatter);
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
    scatter: f64,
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
                *v > z - 2.0 * config.max_step - scatter - rise && *v < z + config.robot_height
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
                            if (za - zb).abs() <= config.max_step + scatter + rise * far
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

    /// What drives there is not let through either.
    #[test]
    fn cuts_no_corner() {
        let small = SurfaceConfig {
            robot_radius: 0.05,
            fill_gaps: 0.0,
            ..Default::default()
        };
        let way = |over: f64| {
            let mut points = Vec::new();
            plane(&mut points, (0.0, 1.0 + over), (0.0, 1.0), |_, _| 0.0);
            plane(&mut points, (1.0, 2.0), (1.0, 2.0), |_, _| 0.0);
            let map = SurfaceMap::from_points(points, small).unwrap();
            map.plan(Point3D::new(0.5, 0.5, 0.0), Point3D::new(1.5, 1.5, 0.0))
        };
        assert!(way(0.0).is_err());
        assert!(way(0.3).is_ok());
    }

    /// A sheet closes the cells on both sides of a step.
    #[test]
    fn finds_ways_that_are_open_on_the_sheet() {
        let mut points = Vec::new();
        // 0.1 m up, beside a ramp to there.
        let ramp = |x: f64, y: f64| {
            if y > 2.0 {
                0.1
            } else {
                0.1 * (x / 2.0).min(1.0)
            }
        };
        plane(&mut points, (0.0, 6.0), (0.0, 2.0), ramp);
        plane(&mut points, (0.0, 6.0), (2.0, 4.0), ramp);
        let map = SurfaceMap::from_points(points, SurfaceConfig::default()).unwrap();
        let at = |x, y, z| map.surfaces()[map.surface_at(Point3D::new(x, y, z), 0.3).unwrap()];
        assert_eq!(at(0.15, 1.95, 0.0).to_edge, 0.0);
        assert_eq!(at(0.15, 2.05, 0.1).to_edge, 0.0);
        let way = map
            .plan_around(
                Point3D::new(0.5, 1.0, 0.0),
                Point3D::new(0.5, 3.0, 0.1),
                &HashSet::new(),
            )
            .unwrap();
        let sheet = map.sheet(&way, 1.0, 3.0);
        for id in &way {
            let p = map.surfaces()[*id].position;
            let r = map.config().robot_radius;
            for (dx, dy) in [(0.0, 0.0), (0.0, r), (0.0, -r), (r, 0.0), (-r, 0.0)] {
                let cell = sheet.cell_at(p.x + dx, p.y + dy).unwrap();
                assert!(!sheet.closed()[cell], "{p:?}");
            }
        }
    }

    #[test]
    fn finds_the_size_of_cells() {
        // 100 points for a square metre.
        let grid = |k: i32| Point3D::new(f64::from(k % 50) * 0.1, f64::from(k / 50) * 0.1, 0.0);
        let points: Vec<Point3D> = (0..2500).map(grid).collect();
        let size = |sizes: &[f64]| SurfaceMap::resolution_for(&points, sizes);
        assert_eq!(size(&[0.1, 0.15, 0.25, 0.4]), Some(0.25));
        assert_eq!(size(&[0.05, 0.1]), Some(0.1));
        assert_eq!(size(&[]), None);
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
        let config = SurfaceConfig {
            scatter: Some(0.0),
            ..Default::default()
        };
        let raw = SurfaceMap::from_points(points.clone(), config).unwrap();
        let (from, on_top) = (Point3D::new(1.0, 1.5, 0.0), Point3D::new(10.0, 1.5, 0.7));
        assert!(raw.plan(from, on_top).is_err());
        // Without being told, also for another robot.
        let map = SurfaceMap::from_points(points, SurfaceConfig::default()).unwrap();
        let scatter = map.scatter();
        assert!((0.03..0.07).contains(&scatter), "{scatter}");
        assert!(map.measure_scatter() < 0.5 * scatter);
        assert_eq!(map.with_config(config).unwrap().scatter(), 0.0);
        let map = raw.with_config(SurfaceConfig::default()).unwrap();
        assert_eq!(map.scatter(), scatter);
        let way = map.plan(from, on_top).unwrap();
        for p in &way {
            // Within what it was smoothed by; the points on top were taken.
            assert!((p.z - ground(p.x)).abs() < 0.06, "{p}");
        }
        assert!(map.plan(from, Point3D::new(13.5, 1.5, 0.9)).is_err());

        // Ground that is even needs none.
        assert_eq!(bridge(0.2).scatter(), 0.0);
        let thick = SurfaceConfig {
            scatter: Some(0.3),
            ..Default::default()
        };
        assert!(raw.with_config(thick).is_err());
    }

    /// Rough ground at one place must not make a ramp of a kerb at another.
    #[test]
    fn a_kerb_stays_one_if_it_is_rough_elsewhere() {
        let mut state = 7u64;
        let mut noise = |by: f64| {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            by * ((state >> 33) as f64 / (1u64 << 31) as f64 - 0.5)
        };
        // Up by 0.09 m on even ground, where the edge lies inside of a cell.
        let mut points = Vec::new();
        plane(&mut points, (0.0, 12.0), (0.0, 4.0), |x, _| {
            let kerb = if x < 9.05 { 0.0 } else { 0.09 };
            kerb + noise(if x < 7.0 { 0.16 } else { 0.01 })
        });
        let (from, to) = (Point3D::new(8.0, 2.0, 0.0), Point3D::new(11.0, 2.0, 0.09));
        let map = SurfaceMap::from_points(
            points,
            SurfaceConfig {
                max_step: 0.06,
                ..Default::default()
            },
        )
        .unwrap();
        assert!(map.scatter() > 0.03);
        assert!(map.plan(from, to).is_err());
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
