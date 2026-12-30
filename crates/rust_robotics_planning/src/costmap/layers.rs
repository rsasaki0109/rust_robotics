use std::any::Any;

use rust_robotics_core::{Point2D, Pose2D, RoboticsError, RoboticsResult};

use super::costmap_2d::{
    for_each_line_cell, CellBounds, Costmap2D, FREE_SPACE, LETHAL_OBSTACLE, NO_INFORMATION,
};

/// One source of costs stacked into a [`LayeredCostmap`].
///
/// Mirrors the Nav2 `costmap_2d::Layer` plugin interface.
pub trait Layer: Any {
    /// Short identifier, unique within one costmap.
    fn name(&self) -> &str;

    /// Called once when the layer joins a costmap, so it can size its own
    /// storage to the master grid. Returns an error when it cannot.
    fn on_initialize(&mut self, master: &Costmap2D) -> RoboticsResult<()> {
        let _ = master;
        Ok(())
    }

    /// Called after a rolling-window costmap moved its origin, so the layer
    /// can shift its own storage to match `master`.
    fn on_origin_changed(&mut self, master: &Costmap2D) {
        let _ = master;
    }

    /// Grow `bounds` by the cells this layer must rewrite this cycle.
    fn update_bounds(&mut self, robot: Pose2D, master: &Costmap2D, bounds: &mut CellBounds);

    /// Write this layer's costs into `master`, inside `bounds` only.
    fn update_costs(&mut self, master: &mut Costmap2D, bounds: CellBounds);

    /// Upcast used by [`LayeredCostmap::layer_mut`].
    fn as_any_mut(&mut self) -> &mut dyn Any;

    /// Upcast used by [`LayeredCostmap::layer`].
    fn as_any(&self) -> &dyn Any;
}

/// Master costmap plus an ordered stack of layers.
pub struct LayeredCostmap {
    master: Costmap2D,
    layers: Vec<Box<dyn Layer>>,
    needs_full_update: bool,
    last_bounds: CellBounds,
    rolling_window: bool,
    slack: f64,
}

impl std::fmt::Debug for LayeredCostmap {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("LayeredCostmap")
            .field("width", &self.master.width())
            .field("height", &self.master.height())
            .field("resolution", &self.master.resolution())
            .field(
                "layers",
                &self.layers.iter().map(|l| l.name()).collect::<Vec<_>>(),
            )
            .field("last_bounds", &self.last_bounds)
            .finish()
    }
}

impl LayeredCostmap {
    /// Wrap `master`, whose geometry and default value every layer follows.
    pub fn new(master: Costmap2D) -> Self {
        Self {
            master,
            layers: Vec::new(),
            needs_full_update: true,
            last_bounds: CellBounds::empty(),
            rolling_window: false,
            slack: 0.0,
        }
    }

    /// Keep the map centred on the robot (Nav2 `rolling_window`), as for a
    /// local costmap. Each update shifts the origin by whole cells so the
    /// robot stays in the middle, keeping the overlapping cells.
    pub fn with_rolling_window(mut self, rolling: bool) -> Self {
        self.rolling_window = rolling;
        self
    }

    /// Let a rolling window rest until the robot is more than `slack` \[m\]
    /// from its middle along x or y. Every move rewrites the whole map, too
    /// much to do each time for a large one.
    pub fn with_rolling_slack(mut self, slack: f64) -> Self {
        self.slack = slack;
        self
    }

    pub fn is_rolling_window(&self) -> bool {
        self.rolling_window
    }

    /// Append a layer on top of the stack.
    pub fn add_layer<L: Layer>(&mut self, mut layer: L) -> RoboticsResult<()> {
        if self.layers.iter().any(|l| l.name() == layer.name()) {
            return Err(RoboticsError::InvalidParameter(format!(
                "costmap already has a layer named '{}'",
                layer.name()
            )));
        }
        layer.on_initialize(&self.master)?;
        self.layers.push(Box::new(layer));
        self.needs_full_update = true;
        Ok(())
    }

    /// First layer of type `L`.
    pub fn layer<L: Layer>(&self) -> Option<&L> {
        self.layers
            .iter()
            .find_map(|l| l.as_ref().as_any().downcast_ref::<L>())
    }

    /// First layer of type `L`, mutably (to feed it sensor data).
    pub fn layer_mut<L: Layer>(&mut self) -> Option<&mut L> {
        self.layers
            .iter_mut()
            .find_map(|l| l.as_mut().as_any_mut().downcast_mut::<L>())
    }

    /// Layer named `name`, mutably.
    pub fn layer_by_name_mut(&mut self, name: &str) -> Option<&mut dyn Layer> {
        self.layers
            .iter_mut()
            .find(|l| l.name() == name)
            .map(|l| l.as_mut())
    }

    /// Names of the layers, bottom first.
    pub fn layer_names(&self) -> Vec<&str> {
        self.layers.iter().map(|l| l.name()).collect()
    }

    /// The combined costmap.
    pub fn costmap(&self) -> &Costmap2D {
        &self.master
    }

    /// The combined costmap alone, without the layers.
    pub fn into_costmap(self) -> Costmap2D {
        self.master
    }

    /// Cells rewritten by the most recent [`update_map`](Self::update_map).
    pub fn last_update_bounds(&self) -> CellBounds {
        self.last_bounds
    }

    /// Rewrite the whole map on the next update.
    pub fn request_full_update(&mut self) {
        self.needs_full_update = true;
    }

    /// Run one update cycle and return the cells that were rewritten.
    pub fn update_map(&mut self, robot: Pose2D) -> CellBounds {
        let (width, height) = (self.master.width(), self.master.height());
        if self.rolling_window {
            let res = self.master.resolution();
            let new_x = robot.x - width as f64 * res / 2.0;
            let new_y = robot.y - height as f64 * res / 2.0;
            let off = (new_x - self.master.origin_x())
                .abs()
                .max((new_y - self.master.origin_y()).abs());
            let far = self.slack <= 0.0 || off > self.slack;
            if far && self.master.update_origin(new_x, new_y) {
                for layer in &mut self.layers {
                    layer.on_origin_changed(&self.master);
                }
                // Cells that scrolled in hold no data yet, and inflation
                // near the edges depends on cells that scrolled out.
                self.needs_full_update = true;
            }
        }
        let mut bounds = if self.needs_full_update {
            CellBounds::full(width, height)
        } else {
            CellBounds::empty()
        };
        for layer in &mut self.layers {
            layer.update_bounds(robot, &self.master, &mut bounds);
        }
        let bounds = bounds.clamped(width, height);
        if !bounds.is_empty() {
            self.master.reset_bounds(bounds);
            for layer in &mut self.layers {
                layer.update_costs(&mut self.master, bounds);
            }
        }
        self.needs_full_update = false;
        self.last_bounds = bounds;
        bounds
    }
}

/// Write `layer` into `master` with Nav2's `updateWithMax` rule: unknown
/// layer cells are skipped, unknown master cells are overwritten, otherwise
/// the larger cost wins.
fn combine_max(layer: &[u8], master: &mut Costmap2D, bounds: CellBounds) {
    let width = master.width();
    let data = master.data_mut();
    for my in bounds.min_y..bounds.max_y {
        let row = my * width;
        for index in row + bounds.min_x..row + bounds.max_x {
            let cost = layer[index];
            if cost == NO_INFORMATION {
                continue;
            }
            let old = data[index];
            if old == NO_INFORMATION || cost > old {
                data[index] = cost;
            }
        }
    }
}

/// Parameters of [`StaticLayer`], named after Nav2's `static_layer`.
#[derive(Debug, Clone, PartialEq)]
pub struct StaticLayerConfig {
    /// Occupancy values at or above this are lethal.
    pub lethal_cost_threshold: i8,
    /// Keep `-1` cells as [`NO_INFORMATION`]; otherwise they become free.
    pub track_unknown_space: bool,
    /// Combine with max instead of overwriting the cells below.
    pub use_maximum: bool,
}

impl Default for StaticLayerConfig {
    fn default() -> Self {
        Self {
            lethal_cost_threshold: 100,
            track_unknown_space: true,
            use_maximum: false,
        }
    }
}

/// Prior map layer, loaded from ROS-style occupancy values.
///
/// Values are `-1` (unknown) or `0..=100` (occupancy probability in percent).
/// With the default trinary interpretation, cells at or above
/// `lethal_cost_threshold` are lethal and the rest are free.
///
/// The prior keeps its own geometry. When it matches the master costmap
/// rows are copied; otherwise (a rolling-window local costmap over a global
/// map, or a different resolution) each master cell samples the prior at its
/// centre, and cells outside the prior are left untouched.
#[derive(Debug, Clone)]
pub struct StaticLayer {
    name: String,
    config: StaticLayerConfig,
    prior: Costmap2D,
    /// Built from bare occupancy values: take the master's origin and
    /// resolution when added to a costmap.
    adopt_master_geometry: bool,
    dirty: bool,
}

impl StaticLayer {
    /// Build from row-major occupancy values with default parameters. The
    /// layer takes the geometry of the costmap it is added to, which must be
    /// `width x height`.
    pub fn from_occupancy(width: usize, height: usize, occupancy: &[i8]) -> RoboticsResult<Self> {
        Self::from_occupancy_with_config(width, height, occupancy, StaticLayerConfig::default())
    }

    /// Build from row-major occupancy values.
    pub fn from_occupancy_with_config(
        width: usize,
        height: usize,
        occupancy: &[i8],
        config: StaticLayerConfig,
    ) -> RoboticsResult<Self> {
        let mut prior = Costmap2D::new(width, height, 1.0, 0.0, 0.0, NO_INFORMATION)?;
        fill_from_occupancy(&mut prior, occupancy, &config)?;
        Ok(Self {
            name: "static_layer".to_string(),
            config,
            prior,
            adopt_master_geometry: true,
            dirty: true,
        })
    }

    /// Build from occupancy values on a map with its own geometry (origin and
    /// resolution), e.g. a global map under a rolling-window local costmap.
    pub fn from_occupancy_map(
        geometry: &Costmap2D,
        occupancy: &[i8],
        config: StaticLayerConfig,
    ) -> RoboticsResult<Self> {
        let mut prior = geometry.same_geometry();
        fill_from_occupancy(&mut prior, occupancy, &config)?;
        Ok(Self {
            name: "static_layer".to_string(),
            config,
            prior,
            adopt_master_geometry: false,
            dirty: true,
        })
    }

    /// Use the costs of an existing costmap (e.g. the master of a global
    /// costmap) as the prior.
    pub fn from_costmap(prior: Costmap2D) -> Self {
        Self {
            name: "static_layer".to_string(),
            config: StaticLayerConfig::default(),
            prior,
            adopt_master_geometry: false,
            dirty: true,
        }
    }

    /// Build from obstacle points in world coordinates, with every other
    /// cell free. `geometry` supplies the grid the points are binned into.
    pub fn from_obstacle_points(geometry: &Costmap2D, points: &[Point2D]) -> Self {
        let mut prior = geometry.same_geometry();
        prior.fill(FREE_SPACE);
        for p in points {
            if let Some((mx, my)) = prior.world_to_map(p.x, p.y) {
                prior.set_cost(mx, my, LETHAL_OBSTACLE);
            }
        }
        Self::from_costmap(prior)
    }

    /// Rename the layer (to stack several static layers).
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = name.into();
        self
    }

    /// Replace the prior map values (same size); the whole map is rewritten
    /// on the next update.
    pub fn set_occupancy(&mut self, occupancy: &[i8]) -> RoboticsResult<()> {
        fill_from_occupancy(&mut self.prior, occupancy, &self.config)?;
        self.dirty = true;
        Ok(())
    }

    /// The prior map as costs.
    pub fn prior(&self) -> &Costmap2D {
        &self.prior
    }

    /// Layer costs, row-major.
    pub fn costs(&self) -> &[u8] {
        self.prior.data()
    }
}

/// Cost of every occupancy value, by its bits as `u8`.
pub(super) fn occupancy_costs(config: &StaticLayerConfig) -> [u8; 256] {
    let mut costs = [FREE_SPACE; 256];
    for (bits, cost) in costs.iter_mut().enumerate() {
        let value = bits as u8 as i8;
        if value < 0 {
            if config.track_unknown_space {
                *cost = NO_INFORMATION;
            }
        } else if value >= config.lethal_cost_threshold {
            *cost = LETHAL_OBSTACLE;
        }
    }
    costs
}

fn fill_from_occupancy(
    prior: &mut Costmap2D,
    occupancy: &[i8],
    config: &StaticLayerConfig,
) -> RoboticsResult<()> {
    if occupancy.len() != prior.data().len() {
        return Err(RoboticsError::InvalidParameter(format!(
            "occupancy has {} cells, expected {}x{}",
            occupancy.len(),
            prior.width(),
            prior.height()
        )));
    }
    let costs = occupancy_costs(config);
    for (cell, &value) in prior.data_mut().iter_mut().zip(occupancy) {
        *cell = costs[usize::from(value as u8)];
    }
    Ok(())
}

impl Layer for StaticLayer {
    fn name(&self) -> &str {
        &self.name
    }

    fn on_initialize(&mut self, master: &Costmap2D) -> RoboticsResult<()> {
        if self.adopt_master_geometry {
            if self.prior.width() != master.width() || self.prior.height() != master.height() {
                return Err(RoboticsError::InvalidParameter(format!(
                    "static layer is {}x{} but the costmap is {}x{}",
                    self.prior.width(),
                    self.prior.height(),
                    master.width(),
                    master.height()
                )));
            }
            let mut prior = master.same_geometry();
            prior.data_mut().copy_from_slice(self.prior.data());
            self.prior = prior;
            self.adopt_master_geometry = false;
        }
        self.dirty = true;
        Ok(())
    }

    fn on_origin_changed(&mut self, _master: &Costmap2D) {
        self.dirty = true;
    }

    fn update_bounds(&mut self, _robot: Pose2D, master: &Costmap2D, bounds: &mut CellBounds) {
        if self.dirty {
            bounds.union(&CellBounds::full(master.width(), master.height()));
            self.dirty = false;
        }
    }

    fn update_costs(&mut self, master: &mut Costmap2D, bounds: CellBounds) {
        let width = master.width();
        if self.prior.same_geometry_as(master) {
            if self.config.use_maximum {
                combine_max(self.prior.data(), master, bounds);
                return;
            }
            let data = master.data_mut();
            for my in bounds.min_y..bounds.max_y {
                let row = my * width;
                let range = row + bounds.min_x..row + bounds.max_x;
                data[range.clone()].copy_from_slice(&self.prior.data()[range]);
            }
            return;
        }
        for my in bounds.min_y..bounds.max_y {
            for mx in bounds.min_x..bounds.max_x {
                let (wx, wy) = master.map_to_world(mx, my);
                let Some(cost) = self.prior.cost_at_world(wx, wy) else {
                    continue;
                };
                let old = master.cost(mx, my);
                if !self.config.use_maximum
                    || old == NO_INFORMATION
                    || (cost != NO_INFORMATION && cost > old)
                {
                    master.set_cost(mx, my, cost);
                }
            }
        }
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// Parameters of [`ObstacleLayer`], named after Nav2's `obstacle_layer`.
#[derive(Debug, Clone, PartialEq)]
pub struct ObstacleLayerConfig {
    /// Points farther than this from the sensor are not marked \[m\].
    pub obstacle_max_range: f64,
    /// Points closer than this to the sensor are not marked \[m\].
    pub obstacle_min_range: f64,
    /// Free space is cleared along each ray up to this distance \[m\].
    pub raytrace_max_range: f64,
    /// Clearing starts this far from the sensor \[m\].
    pub raytrace_min_range: f64,
    /// Clear free space along rays.
    pub clearing: bool,
    /// Mark ray endpoints as obstacles.
    pub marking: bool,
}

impl Default for ObstacleLayerConfig {
    fn default() -> Self {
        Self {
            obstacle_max_range: 2.5,
            obstacle_min_range: 0.0,
            raytrace_max_range: 3.0,
            raytrace_min_range: 0.0,
            clearing: true,
            marking: true,
        }
    }
}

/// Points of a scan are of one surface if they follow each other within this
/// distance \[m\], and its direction is told from points this far apart \[m\].
const SURFACE: (f64, f64) = (0.5, 0.3);
/// A ray grazes a surface if the sine of the angle between them is below the first,
/// and is not to clear anything within the second of it \[cells\].
const GRAZING: (f64, f64) = (0.4, 1.5);
/// Beyond the range that is cleared, surfaces are looked for this much further \[m\].
const LONGEST_GRAZE: f64 = 1.5;

/// How long before its end each ray gets close to the surface that its point is on,
/// if it comes in along it. Not told for rays that are longer than `longest`.
fn grazing(origin: Point2D, points: &[Point2D], resolution: f64, longest: f64) -> Vec<f64> {
    let away = |a: &Point2D, b: &Point2D| (a.x - b.x).powi(2) + (a.y - b.y).powi(2);
    let (gap, far) = (SURFACE.0 * SURFACE.0, SURFACE.1 * SURFACE.1);
    // The surface that `k` is on goes from the first to the last of these.
    let (mut first, mut last) = (0, 0);
    // Points on both sides that its direction is told from.
    let (mut a, mut b) = (0, 0);
    let one = |(k, p): (usize, &Point2D)| {
        if k >= last {
            first = k;
            last = k + 1;
            while last < points.len() && away(&points[last], &points[last - 1]) <= gap {
                last += 1;
            }
            a = k;
        }
        while a + 1 < k && away(&points[a + 1], p) >= far {
            a += 1;
        }
        a = a.max(first);
        b = b.max(k);
        while b + 1 < last && away(&points[b], p) < far {
            b += 1;
        }
        let range = away(&origin, p);
        if range == 0.0 || range > longest * longest {
            return 0.0;
        }
        let (a, b) = (&points[a], &points[b]);
        let length = away(a, b);
        if length < far {
            return 0.0;
        }
        let cross = (b.x - a.x) * (p.y - origin.y) - (b.y - a.y) * (p.x - origin.x);
        let sine = cross * cross / (length * range);
        if sine < GRAZING.0 * GRAZING.0 {
            GRAZING.1 * resolution / sine.sqrt().max(1e-6)
        } else {
            0.0
        }
    };
    points.iter().enumerate().map(one).collect()
}

#[derive(Debug, Clone)]
struct PendingScan {
    origin: Point2D,
    points: Vec<Point2D>,
    /// Endpoints of rays that hit nothing within range (clear only).
    misses: Vec<Point2D>,
}

/// Sensor layer: marks scan endpoints and clears free space along rays.
///
/// Unlike in Nav2, a ray that comes in along a wall does not clear the cells
/// beside that wall: it would wipe out what was marked there from nearer.
///
/// Cells start as [`NO_INFORMATION`], so this layer only changes the master
/// where it has observed something.
#[derive(Debug, Clone)]
pub struct ObstacleLayer {
    name: String,
    config: ObstacleLayerConfig,
    grid: Option<Costmap2D>,
    pending: Vec<PendingScan>,
    touched: CellBounds,
}

impl ObstacleLayer {
    pub fn new(config: ObstacleLayerConfig) -> Self {
        Self {
            name: "obstacle_layer".to_string(),
            config,
            grid: None,
            pending: Vec::new(),
            touched: CellBounds::empty(),
        }
    }

    /// Rename the layer (to stack several obstacle layers).
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = name.into();
        self
    }

    pub fn config(&self) -> &ObstacleLayerConfig {
        &self.config
    }

    /// Queue a scan: `points` are hit points in world coordinates seen from
    /// `origin`. Applied on the next costmap update.
    pub fn add_scan(&mut self, origin: Point2D, points: &[Point2D]) {
        self.pending.push(PendingScan {
            origin,
            points: points.to_vec(),
            misses: Vec::new(),
        });
    }

    /// Queue a scan that also contains rays with no return. `misses` are the
    /// far ends of those rays; they clear space but mark nothing.
    pub fn add_scan_with_misses(&mut self, origin: Point2D, hits: &[Point2D], misses: &[Point2D]) {
        self.pending.push(PendingScan {
            origin,
            points: hits.to_vec(),
            misses: misses.to_vec(),
        });
    }

    /// Queue a planar range scan in the style of `sensor_msgs/LaserScan`:
    /// beam `i` points along `sensor.yaw + angle_min + i * angle_increment`.
    /// Ranges that are not finite or not below `range_max` are no-returns.
    pub fn add_laser_scan(
        &mut self,
        sensor: Pose2D,
        angle_min: f64,
        angle_increment: f64,
        ranges: &[f64],
        range_max: f64,
    ) {
        let origin = Point2D::new(sensor.x, sensor.y);
        let mut hits = Vec::with_capacity(ranges.len());
        let mut misses = Vec::new();
        for (i, &range) in ranges.iter().enumerate() {
            let angle = sensor.yaw + angle_min + i as f64 * angle_increment;
            let (s, c) = angle.sin_cos();
            if range.is_finite() && range < range_max {
                hits.push(Point2D::new(origin.x + range * c, origin.y + range * s));
            } else {
                misses.push(Point2D::new(
                    origin.x + range_max * c,
                    origin.y + range_max * s,
                ));
            }
        }
        self.pending.push(PendingScan {
            origin,
            points: hits,
            misses,
        });
    }

    /// Forget all observations.
    pub fn reset(&mut self) {
        if let Some(grid) = &mut self.grid {
            grid.fill(NO_INFORMATION);
            self.touched = CellBounds::full(grid.width(), grid.height());
        }
        self.pending.clear();
    }

    /// Layer costs, row-major, once initialized.
    pub fn costs(&self) -> Option<&[u8]> {
        self.grid.as_ref().map(|g| g.data())
    }

    fn apply_scan(&mut self, scan: &PendingScan) {
        let Some(grid) = self.grid.as_mut() else {
            return;
        };
        let config = &self.config;
        let origin_cell = grid.world_to_map_unbounded(scan.origin.x, scan.origin.y);
        let (width, height) = (grid.width() as i64, grid.height() as i64);
        let touched = &mut self.touched;

        let mut clear_ray = |grid: &mut Costmap2D, target: Point2D, spare: f64| {
            let dx = target.x - scan.origin.x;
            let dy = target.y - scan.origin.y;
            let length = dx.hypot(dy);
            if length <= config.raytrace_min_range || length == 0.0 {
                return;
            }
            let end = (length - spare).min(config.raytrace_max_range);
            let begin = config.raytrace_min_range;
            if spare > 0.0 && end <= begin {
                return;
            }
            let (ux, uy) = (dx / length, dy / length);
            let start_cell = if begin > 0.0 {
                grid.world_to_map_unbounded(scan.origin.x + ux * begin, scan.origin.y + uy * begin)
            } else {
                origin_cell
            };
            let end_cell =
                grid.world_to_map_unbounded(scan.origin.x + ux * end, scan.origin.y + uy * end);
            let hit_cell = grid.world_to_map_unbounded(target.x, target.y);
            for_each_line_cell(start_cell, end_cell, |x, y| {
                if (x, y) == hit_cell {
                    return false;
                }
                if x >= 0 && y >= 0 && x < width && y < height {
                    grid.set_cost(x as usize, y as usize, FREE_SPACE);
                    touched.include_cell(x as usize, y as usize);
                }
                true
            });
        };

        if config.clearing {
            let longest = config.raytrace_max_range + LONGEST_GRAZE;
            let spare = grazing(scan.origin, &scan.points, grid.resolution(), longest);
            for (&p, spare) in scan.points.iter().zip(spare) {
                clear_ray(grid, p, spare);
            }
            for &p in &scan.misses {
                clear_ray(grid, p, 0.0);
            }
        }
        if config.marking {
            for p in &scan.points {
                let range = (p.x - scan.origin.x).hypot(p.y - scan.origin.y);
                if range > config.obstacle_max_range || range < config.obstacle_min_range {
                    continue;
                }
                if let Some((mx, my)) = grid.world_to_map(p.x, p.y) {
                    grid.set_cost(mx, my, LETHAL_OBSTACLE);
                    touched.include_cell(mx, my);
                }
            }
        }
    }
}

impl Layer for ObstacleLayer {
    fn name(&self) -> &str {
        &self.name
    }

    fn on_initialize(&mut self, master: &Costmap2D) -> RoboticsResult<()> {
        let mut grid = master.same_geometry();
        grid.fill(NO_INFORMATION);
        self.grid = Some(grid);
        self.touched = CellBounds::empty();
        Ok(())
    }

    fn on_origin_changed(&mut self, master: &Costmap2D) {
        if let Some(grid) = &mut self.grid {
            grid.update_origin(master.origin_x(), master.origin_y());
        }
    }

    fn update_bounds(&mut self, _robot: Pose2D, _master: &Costmap2D, bounds: &mut CellBounds) {
        let pending = std::mem::take(&mut self.pending);
        for scan in &pending {
            self.apply_scan(scan);
        }
        bounds.union(&self.touched);
        self.touched = CellBounds::empty();
    }

    fn update_costs(&mut self, master: &mut Costmap2D, bounds: CellBounds) {
        if let Some(grid) = &self.grid {
            combine_max(grid.data(), master, bounds);
        }
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn master(width: usize, height: usize) -> Costmap2D {
        Costmap2D::new(width, height, 0.1, 0.0, 0.0, NO_INFORMATION).unwrap()
    }

    #[test]
    fn static_layer_trinary_interpretation() {
        let occupancy = [-1, 0, 50, 100];
        let mut costmap = LayeredCostmap::new(master(2, 2));
        costmap
            .add_layer(StaticLayer::from_occupancy(2, 2, &occupancy).unwrap())
            .unwrap();
        costmap.update_map(Pose2D::origin());
        assert_eq!(
            costmap.costmap().data(),
            &[NO_INFORMATION, FREE_SPACE, FREE_SPACE, LETHAL_OBSTACLE]
        );
    }

    #[test]
    fn static_layer_rejects_mismatched_size() {
        let mut costmap = LayeredCostmap::new(master(3, 3));
        let layer = StaticLayer::from_occupancy(2, 2, &[0; 4]).unwrap();
        assert!(costmap.add_layer(layer).is_err());
        assert!(StaticLayer::from_occupancy(2, 2, &[0; 3]).is_err());
    }

    #[test]
    fn duplicate_layer_names_are_rejected() {
        let mut costmap = LayeredCostmap::new(master(4, 4));
        costmap
            .add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))
            .unwrap();
        assert!(costmap
            .add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))
            .is_err());
        costmap
            .add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()).with_name("bumper"))
            .unwrap();
        assert_eq!(costmap.layer_names(), vec!["obstacle_layer", "bumper"]);
    }

    #[test]
    fn obstacle_layer_marks_and_clears() {
        let mut costmap = LayeredCostmap::new(master(50, 50));
        costmap
            .add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))
            .unwrap();
        let origin = Point2D::new(0.55, 2.55);
        costmap
            .layer_mut::<ObstacleLayer>()
            .unwrap()
            .add_scan(origin, &[Point2D::new(2.05, 2.55)]);
        costmap.update_map(Pose2D::new(origin.x, origin.y, 0.0));
        let map = costmap.costmap();
        assert_eq!(map.cost(20, 25), LETHAL_OBSTACLE);
        for mx in 5..20 {
            assert_eq!(map.cost(mx, 25), FREE_SPACE, "cell {mx} should be cleared");
        }
        assert_eq!(map.cost(21, 25), NO_INFORMATION);
        assert_eq!(map.cost(10, 30), NO_INFORMATION);

        // The obstacle moved: a later ray passing through the old hit clears it.
        costmap
            .layer_mut::<ObstacleLayer>()
            .unwrap()
            .add_scan(origin, &[Point2D::new(2.55, 2.55)]);
        costmap.update_map(Pose2D::new(origin.x, origin.y, 0.0));
        let map = costmap.costmap();
        assert_eq!(map.cost(20, 25), FREE_SPACE);
        assert_eq!(map.cost(25, 25), LETHAL_OBSTACLE);
    }

    #[test]
    fn obstacle_layer_respects_ranges() {
        let config = ObstacleLayerConfig {
            obstacle_max_range: 1.0,
            raytrace_max_range: 0.5,
            ..ObstacleLayerConfig::default()
        };
        let mut costmap = LayeredCostmap::new(master(50, 50));
        costmap.add_layer(ObstacleLayer::new(config)).unwrap();
        costmap.layer_mut::<ObstacleLayer>().unwrap().add_scan(
            Point2D::new(0.05, 0.05),
            &[Point2D::new(1.55, 0.05), Point2D::new(0.85, 0.05)],
        );
        costmap.update_map(Pose2D::origin());
        let map = costmap.costmap();
        assert_eq!(map.cost(15, 0), NO_INFORMATION, "beyond obstacle_max_range");
        assert_eq!(map.cost(8, 0), LETHAL_OBSTACLE);
        assert_eq!(map.cost(3, 0), FREE_SPACE);
        assert_eq!(map.cost(7, 0), NO_INFORMATION, "beyond raytrace_max_range");
    }

    /// Seen from one end and then from the other, a wall stays whole.
    #[test]
    fn a_wall_is_not_wiped_out_by_rays_along_it() {
        for resolution in [0.05, 0.1] {
            let cells = |m: f64| (m / resolution).round() as usize;
            let map = Costmap2D::new(cells(3.0), cells(9.0), resolution, 0.0, 0.0, FREE_SPACE);
            let mut costmap = LayeredCostmap::new(map.unwrap());
            costmap
                .add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))
                .unwrap();
            let look = |costmap: &mut LayeredCostmap, y: f64, wall: bool| {
                let ray = |k: i32| {
                    let (sin, cos) = f64::from(k).to_radians().sin_cos();
                    // The wall is uneven by 2 cm.
                    let x = 2.02 + 0.01 * f64::from(k % 3);
                    let r = if wall { (x - 1.2) / cos } else { 12.0 };
                    Point2D::new(1.2 + r * cos, y + r * sin)
                };
                let ends: Vec<Point2D> = (-85..=85).map(ray).collect();
                let (hits, misses) = if wall { (ends, vec![]) } else { (vec![], ends) };
                let layer = costmap.layer_mut::<ObstacleLayer>().unwrap();
                layer.add_scan_with_misses(Point2D::new(1.2, y), &hits, &misses);
                costmap.update_map(Pose2D::new(1.2, y, 0.0));
            };
            let marked = |costmap: &LayeredCostmap| {
                let is = |x: f64, y: f64| costmap.costmap().cost_at_world(x, y);
                let row = |k: &usize| {
                    let y = (*k as f64 + 0.5) * resolution;
                    (0..5).any(|n| is(1.9 + 0.05 * f64::from(n), y) == Some(LETHAL_OBSTACLE))
                };
                (cells(2.0)..cells(7.0)).filter(row).count()
            };
            for k in 0..=100 {
                look(&mut costmap, 2.0 + 0.05 * f64::from(k), true);
            }
            assert_eq!(marked(&costmap), cells(5.0), "{resolution}");
            // It is gone when seen to be.
            for k in 0..=10 {
                look(&mut costmap, 2.0 + 0.5 * f64::from(k), false);
            }
            assert_eq!(marked(&costmap), 0, "{resolution}");
        }
    }

    #[test]
    fn obstacle_layer_clears_static_unknown_but_not_static_lethal() {
        let mut occupancy = vec![-1_i8; 20 * 20];
        occupancy[10 * 20 + 5] = 100;
        let mut costmap = LayeredCostmap::new(master(20, 20));
        costmap
            .add_layer(StaticLayer::from_occupancy(20, 20, &occupancy).unwrap())
            .unwrap();
        costmap
            .add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))
            .unwrap();
        costmap
            .layer_mut::<ObstacleLayer>()
            .unwrap()
            .add_scan(Point2D::new(0.05, 1.05), &[Point2D::new(1.55, 1.05)]);
        costmap.update_map(Pose2D::origin());
        let map = costmap.costmap();
        assert_eq!(map.cost(2, 10), FREE_SPACE);
        assert_eq!(map.cost(5, 10), LETHAL_OBSTACLE);
        assert_eq!(map.cost(15, 10), LETHAL_OBSTACLE);
    }

    #[test]
    fn laser_scan_no_returns_only_clear() {
        let mut costmap = LayeredCostmap::new(master(40, 40));
        costmap
            .add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))
            .unwrap();
        costmap
            .layer_mut::<ObstacleLayer>()
            .unwrap()
            .add_laser_scan(
                Pose2D::new(0.05, 0.05, 0.0),
                0.0,
                std::f64::consts::FRAC_PI_2,
                &[f64::INFINITY, 1.0],
                2.0,
            );
        costmap.update_map(Pose2D::origin());
        let map = costmap.costmap();
        assert_eq!(map.cost(10, 0), FREE_SPACE);
        assert_eq!(map.cost(19, 0), FREE_SPACE);
        assert!(map.data().iter().filter(|&&c| c == LETHAL_OBSTACLE).count() == 1);
        assert_eq!(map.cost(0, 10), LETHAL_OBSTACLE);
    }

    #[test]
    fn incremental_update_only_touches_scanned_window() {
        let mut costmap = LayeredCostmap::new(master(100, 100));
        costmap
            .add_layer(StaticLayer::from_occupancy(100, 100, &vec![0; 100 * 100]).unwrap())
            .unwrap();
        costmap
            .add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))
            .unwrap();
        let first = costmap.update_map(Pose2D::origin());
        assert_eq!(first, CellBounds::full(100, 100));
        assert!(costmap.update_map(Pose2D::origin()).is_empty());

        costmap
            .layer_mut::<ObstacleLayer>()
            .unwrap()
            .add_scan(Point2D::new(1.05, 1.05), &[Point2D::new(1.55, 1.05)]);
        let bounds = costmap.update_map(Pose2D::origin());
        assert_eq!(
            bounds,
            CellBounds {
                min_x: 10,
                min_y: 10,
                max_x: 16,
                max_y: 11
            }
        );
    }

    #[test]
    fn rolling_window_follows_robot_over_global_prior() {
        // 10 m x 10 m global map at 0.1 m with a wall at x = 5 m.
        let global = Costmap2D::new(100, 100, 0.1, 0.0, 0.0, NO_INFORMATION).unwrap();
        let mut occupancy = vec![0_i8; 100 * 100];
        for y in 0..100 {
            occupancy[y * 100 + 50] = 100;
        }
        let static_layer =
            StaticLayer::from_occupancy_map(&global, &occupancy, StaticLayerConfig::default())
                .unwrap();
        // 3 m x 3 m local costmap.
        let local = Costmap2D::new(30, 30, 0.1, 0.0, 0.0, NO_INFORMATION).unwrap();
        let mut costmap = LayeredCostmap::new(local).with_rolling_window(true);
        costmap.add_layer(static_layer).unwrap();
        costmap
            .add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))
            .unwrap();

        let robot = Pose2D::new(2.0, 5.0, 0.0);
        costmap
            .layer_mut::<ObstacleLayer>()
            .unwrap()
            .add_scan(Point2D::new(2.0, 5.0), &[Point2D::new(2.55, 5.05)]);
        costmap.update_map(robot);
        let map = costmap.costmap();
        assert!((map.origin_x() - 0.5).abs() < 1e-9);
        assert!((map.origin_y() - 3.5).abs() < 1e-9);
        // Wall at x = 5 m is outside [0.5, 3.5).
        let lethal = map.data().iter().filter(|&&c| c == LETHAL_OBSTACLE).count();
        assert_eq!(lethal, 1, "only the scanned obstacle");
        assert_eq!(map.cost_at_world(2.55, 5.05), Some(LETHAL_OBSTACLE));

        // Drive towards the wall: it scrolls in, the marked obstacle stays put
        // in the world frame.
        let robot = Pose2D::new(4.0, 5.0, 0.0);
        costmap.update_map(robot);
        let map = costmap.costmap();
        assert!((map.origin_x() - 2.5).abs() < 1e-9);
        assert_eq!(map.cost_at_world(5.05, 4.0), Some(LETHAL_OBSTACLE));
        assert_eq!(map.cost_at_world(4.5, 4.0), Some(FREE_SPACE));
        assert_eq!(map.cost_at_world(2.55, 5.05), Some(LETHAL_OBSTACLE));

        // Far away: the observation scrolled out and is forgotten.
        costmap.update_map(Pose2D::new(8.0, 5.0, 0.0));
        costmap.update_map(Pose2D::new(4.0, 5.0, 0.0));
        assert_eq!(
            costmap.costmap().cost_at_world(2.55, 5.05),
            Some(FREE_SPACE)
        );
    }
}
