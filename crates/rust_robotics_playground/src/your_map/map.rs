//! The ground in the points, and what can be reached on it.

use rust_robotics::navigation::terrain::{NoWay, SurfaceConfig, SurfaceId, SurfaceMap};
use rust_robotics_core::Point3D;
use web_time::Instant;

/// Most cells and least points in each that has any, for one size of cells to be
/// chosen.
const CELLS: (f64, f64) = (1.6e6, 4.0);
/// Points of even ground that scatter less need no smoothing \[m\].
const SMOOTH: f64 = 0.02;
/// Ups and downs that are smaller do not count \[m\].
const UNEVEN: f64 = 0.15;
/// Points that are no ground, in the picture.
const DOTS: usize = 150_000;
/// Coordinates larger than this are counted from the corner of the map \[m\].
const FAR: f64 = 10_000.0;

/// The points, z up.
pub struct Cloud {
    points: Vec<Point3D>,
    /// Where the coordinates are counted from, if they are large.
    pub corner: Option<[f64; 2]>,
}

impl Cloud {
    pub fn new(points: &[Point3D], y_up: bool) -> Self {
        let up = |p: &Point3D| match y_up {
            true => Point3D::new(p.x, -p.z, p.y),
            false => *p,
        };
        let mut points: Vec<Point3D> = points.iter().map(up).collect();
        let low = |v: fn(&Point3D) -> f64| points.iter().map(v).fold(f64::INFINITY, f64::min);
        let corner = [low(|p| p.x), low(|p| p.y)].map(f64::floor);
        let corner = corner.iter().any(|v| v.abs() > FAR).then_some(corner);
        if let Some([x, y]) = corner {
            for p in &mut points {
                *p = Point3D::new(p.x - x, p.y - y, p.z);
            }
        }
        Self { points, corner }
    }

    /// The smallest cells that are not too many and have points enough.
    pub fn cell(&self, sizes: &[f64]) -> f64 {
        let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in &self.points {
            for (k, v) in [p.x, p.y].into_iter().enumerate() {
                (low[k], high[k]) = (low[k].min(v), high[k].max(v));
            }
        }
        // Finer than usual only on demand.
        let fits = |size: f64| {
            let n = [0, 1].map(|k| ((high[k] - low[k]) / size).floor() + 1.0);
            if n[0] * n[1] > CELLS.0 {
                return false;
            }
            let mut filled = vec![false; (n[0] * n[1]) as usize];
            for p in &self.points {
                let [x, y] = [(p.x - low[0]) / size, (p.y - low[1]) / size].map(f64::floor);
                filled[(y * n[0] + x) as usize] = true;
            }
            let filled = filled.iter().filter(|f| **f).count();
            self.points.len() as f64 / filled as f64 >= CELLS.1
        };
        let mut usual = sizes.iter().copied().filter(|s| *s >= 0.1);
        let last = sizes[sizes.len() - 1];
        usual.find(|s| fits(*s)).unwrap_or(last)
    }
}

pub struct Way {
    points: Vec<Point3D>,
    /// So far along \[m\].
    along: Vec<f64>,
    steepest: f64,
}

impl Way {
    pub fn new(points: Vec<Point3D>, steepest: f64) -> Self {
        let mut along = vec![0.0];
        for w in points.windows(2) {
            along.push(along[along.len() - 1] + w[0].distance(&w[1]));
        }
        Self {
            points,
            along,
            steepest,
        }
    }

    pub fn points(&self) -> &[Point3D] {
        &self.points
    }

    pub fn length(&self) -> f64 {
        self.along[self.along.len() - 1]
    }

    pub fn at(&self, along: f64) -> Point3D {
        let k = self.along.partition_point(|a| *a < along);
        let k = k.clamp(1, self.points.len().max(2) - 1);
        let (Some(a), Some(b)) = (self.points.get(k - 1), self.points.get(k)) else {
            return self.points[0];
        };
        let long = (self.along[k] - self.along[k - 1]).max(1e-9);
        let share = ((along - self.along[k - 1]) / long).clamp(0.0, 1.0);
        Point3D::new(
            a.x + share * (b.x - a.x),
            a.y + share * (b.y - a.y),
            a.z + share * (b.z - a.z),
        )
    }

    pub fn says(&self) -> String {
        // Up and down between turning points, without the unevenness of the ground.
        let (mut up, mut down, mut last) = (0.0, 0.0, self.points[0].z);
        let (mut low, mut high) = (last, last);
        for p in &self.points {
            (low, high) = (low.min(p.z), high.max(p.z));
            if p.z < high - UNEVEN && high > last {
                up += high - last;
                (last, low) = (high, p.z);
            } else if p.z > low + UNEVEN && low < last {
                down += last - low;
                (last, high) = (low, p.z);
            }
        }
        let end = self.points[self.points.len() - 1].z;
        up += (end - last).max(0.0);
        down += (last - end).max(0.0);
        format!(
            "There is a way: {:.0} m, {:.1} m up and {:.1} m down, at most {:.0}° steep.",
            self.length(),
            up,
            down,
            self.steepest.to_degrees()
        )
    }
}

/// How a piece of ground is for the robot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Reached,
    /// There is room for it, but no way there.
    Apart,
    Tight,
    Steep,
}

pub struct Map {
    surfaces: SurfaceMap,
    kinds: Vec<Kind>,
    dots: Vec<Point3D>,
    heights: [f64; 2],
    way: Option<Way>,
    start: Option<Point3D>,
    /// How long the limits took \[s\].
    took: f64,
    /// Changes with whatever is seen of it.
    pub version: u64,
    pub corner: Option<[f64; 2]>,
}

impl Map {
    pub fn new(cloud: &Cloud, limits: SurfaceConfig, cell: f64) -> Result<Self, String> {
        let clock = Instant::now();
        let config = SurfaceConfig {
            resolution: cell,
            // The points of larger cells are further apart.
            fill_gaps: 2.5 * cell,
            scatter: 0.0,
            ..limits
        };
        let made = SurfaceMap::from_points(cloud.points.iter().copied(), config);
        let mut surfaces = made.map_err(|e| e.to_string())?;
        // Rounded, as it is no more than an estimate.
        let scatter = (100.0 * surfaces.scatter()).ceil() / 100.0;
        if scatter > SMOOTH {
            let scatter = scatter.min(0.4 * config.robot_height);
            let config = SurfaceConfig { scatter, ..config };
            surfaces = surfaces.with_config(config).map_err(|e| e.to_string())?;
        }
        let every = (cloud.points.len() / 1_000_000).max(1);
        let some = cloud.points.iter().step_by(every);
        let near = 0.05 + surfaces.config().scatter + 0.3 * cell;
        let mut dots: Vec<Point3D> = some
            .filter(|p| surfaces.surface_at(**p, near).is_none())
            .copied()
            .collect();
        let every = dots.len().div_ceil(DOTS).max(1);
        dots = dots.into_iter().step_by(every).collect();
        let mut z: Vec<f64> = cloud.points.iter().step_by(17).map(|p| p.z).collect();
        z.sort_unstable_by(f64::total_cmp);
        let at = |share: f64| z[((z.len() - 1) as f64 * share) as usize];
        let heights = [(at(0.005) - 0.1).floor(), (at(0.999) + 0.1).ceil()];
        let mut map = Self {
            kinds: vec![],
            dots,
            heights,
            surfaces,
            way: None,
            start: None,
            took: clock.elapsed().as_secs_f64(),
            version: 0,
            corner: cloud.corner,
        };
        map.sort_out();
        Ok(map)
    }

    pub fn config(&self) -> &SurfaceConfig {
        self.surfaces.config()
    }

    pub fn surfaces(&self) -> &SurfaceMap {
        &self.surfaces
    }

    pub fn kinds(&self) -> &[Kind] {
        &self.kinds
    }

    pub fn dots(&self) -> &[Point3D] {
        &self.dots
    }

    /// Lowest and highest, but for a few stray points \[m\].
    pub fn heights(&self) -> [f64; 2] {
        self.heights
    }

    pub fn way(&self) -> Option<&Way> {
        self.way.as_ref()
    }

    pub fn took(&self) -> f64 {
        self.took
    }

    /// Takes a robot with other limits.
    pub fn limit(&mut self, limits: SurfaceConfig) -> Result<(), String> {
        let clock = Instant::now();
        let made = self.surfaces.with_config(limits);
        self.surfaces = made.map_err(|e| e.to_string())?;
        self.sort_out();
        self.took = clock.elapsed().as_secs_f64();
        Ok(())
    }

    /// The way from here to there, and all that can be reached.
    pub fn plan(&mut self, start: Point3D, goal: Option<Point3D>) {
        self.start = Some(start);
        self.sort_out();
        let ids = goal.and_then(|goal| {
            let way = self.surfaces.plan_around(start, goal, &Default::default());
            way.ok()
        });
        self.way = ids.map(|ids| {
            let all = self.surfaces.surfaces();
            let points: Vec<Point3D> = ids.iter().map(|id| all[*id].position).collect();
            let steepest = ids.iter().map(|id| all[*id].slope).fold(0.0, f64::max);
            Way::new(points, steepest)
        });
    }

    pub fn why(&self, start: Point3D, goal: Point3D) -> Vec<NoWay> {
        self.surfaces.why_not(start, goal, &Default::default())
    }

    /// Goes over all free ground that is joined to this, and any ground as `near` as
    /// that \[m\]: the robot may stand closer to an edge than it would go.
    fn flood(&self, from: SurfaceId, near: f64, seen: &mut [bool]) -> Vec<SurfaceId> {
        let map = &self.surfaces;
        let first = map.surfaces()[from].position;
        let mut all = vec![from];
        seen[from] = true;
        let mut next = 0;
        while let Some(&id) = all.get(next) {
            next += 1;
            for n in map.neighbours(id) {
                let p = map.surfaces()[n].position;
                let begins = (p.x - first.x).hypot(p.y - first.y) < near;
                if !seen[n] && (map.is_free(n) || begins) {
                    seen[n] = true;
                    all.push(n);
                }
            }
        }
        all
    }

    fn sort_out(&mut self) {
        let map = &self.surfaces;
        let config = map.config();
        let mut kinds: Vec<Kind> = (map.surfaces().iter().enumerate())
            .map(|(id, s)| match map.is_free(id) {
                true => Kind::Apart,
                false if s.slope > config.max_slope => Kind::Steep,
                false => Kind::Tight,
            })
            .collect();
        let start = self
            .start
            .and_then(|p| map.surface_at(p, config.robot_height));
        if let Some(start) = start {
            let near = 2.0 * config.robot_radius;
            let reached = self.flood(start, near, &mut vec![false; kinds.len()]);
            for id in reached.into_iter().filter(|id| map.is_free(*id)) {
                kinds[id] = Kind::Reached;
            }
        }
        self.kinds = kinds;
        self.version += 1;
    }

    pub fn area(&self) -> String {
        let cell = self.config().resolution.powi(2);
        let of = |kind| self.kinds.iter().filter(|k| **k == kind).count() as f64 * cell;
        let (reached, apart) = (of(Kind::Reached), of(Kind::Apart));
        format!("It can reach {reached:.0} m² from the start, and has room on {apart:.0} m² more that it cannot get to.")
    }

    /// Two places far apart on the largest piece of ground.
    pub fn somewhere(&self) -> Option<[Point3D; 2]> {
        let mut seen = vec![false; self.kinds.len()];
        let mut largest: Vec<SurfaceId> = Vec::new();
        for id in 0..self.kinds.len() {
            if !seen[id] && self.surfaces.is_free(id) {
                let piece = self.flood(id, 0.0, &mut seen);
                if piece.len() > largest.len() {
                    largest = piece;
                }
            }
        }
        let free = largest.into_iter().filter(|id| self.surfaces.is_free(*id));
        let all: Vec<Point3D> = free
            .map(|id| self.surfaces.surfaces()[id].position)
            .collect();
        let furthest = |from: &Point3D| {
            let far = |p: &&Point3D| p.distance(from);
            all.iter().max_by(|a, b| far(a).total_cmp(&far(b))).copied()
        };
        let a = furthest(all.first()?)?;
        Some([a, furthest(&a)?])
    }
}
