//! Places on the map where a robot must not go, or only slowly: the
//! counterpart of Nav2's keepout and speed filters.
//!
//! ```
//! use rust_robotics::navigation::{*, zones::*};
//! use rust_robotics::prelude::*;
//!
//! # fn main() -> RoboticsResult<()> {
//! # let map = OccupancyMap { width: 80, height: 80, resolution: 0.05, origin: Point2D::new(0.0, 0.0), cells: &[0; 6400] };
//! let square = |x: f64, y: f64, side: f64| {
//!     [(0.0, 0.0), (side, 0.0), (side, side), (0.0, side)].map(|(i, j)| Point2D::new(x + i, y + j))
//! };
//! let mut zones = Zones::new();
//! zones.add_keep_out_area(&square(1.5, 1.0, 1.0))?;
//! zones.add_slow_area(&square(2.5, 2.0, 1.0), 0.2)?; // m/s
//!
//! let mut navigator = Navigator::new(NavigatorConfig::default(), &map)?;
//! navigator.set_zones(zones)?;
//! # Ok(())
//! # }
//! ```
//!
//! Masks and parameter files made for Nav2 are read by [`Zones::from_nav2`].
//!
//! In a zone to keep out of, no part of the robot has a place, while Nav2
//! allows for its centre only unless the zones are inflated there. In a slow
//! zone the centre counts, and the robot brakes before it gets there. Zones
//! tell where to plan and drive; they do not replace a safety-rated stop.

use std::path::Path;

use super::explain::Ways;
use super::*;

/// Side of the cells that areas are cut into \[m\].
const CELL: f64 = 0.05;
/// Most cells of one zone.
const MOST_CELLS: f64 = 1e8;
/// Deceleration before a slow zone \[m/s²\].
const BRAKE: f64 = 0.4;

/// What the numbers of a speed limit mean.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpeedUnit {
    /// Percent of the robot's top speed, Nav2's filter type 1.
    Percent,
    /// Nav2's filter type 2.
    MetresPerSecond,
}

/// What holds in the cells of a mask.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Rule {
    /// Cells of 100 are closed, those between 0 and 100 cost more.
    KeepOut,
    /// `base + multiplier * cell`, but no limit where the cell is 0 or -1.
    Speed {
        base: f64,
        multiplier: f64,
        unit: SpeedUnit,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Mask {
    pub(super) rule: Rule,
    pub(super) width: usize,
    pub(super) height: usize,
    pub(super) resolution: f64,
    pub(super) origin: Point2D,
    pub(super) cells: Vec<i8>,
}

impl Mask {
    fn at(&self, p: Point2D) -> i8 {
        let x = ((p.x - self.origin.x) / self.resolution).floor();
        let y = ((p.y - self.origin.y) / self.resolution).floor();
        let inside = x >= 0.0 && y >= 0.0 && x < self.width as f64 && y < self.height as f64;
        match inside {
            true => self.cells[y as usize * self.width + x as usize],
            false => 0,
        }
    }

    fn away(&self, cell: usize, p: Point2D) -> f64 {
        let at = |k: usize| (k as f64 + 0.5) * self.resolution;
        let x = self.origin.x + at(cell % self.width) - p.x;
        x.hypot(self.origin.y + at(cell / self.width) - p.y)
    }

    /// Whether it can be used, as one from a recording may not be.
    pub(super) fn check(&self) -> RoboticsResult<()> {
        let fits = self.width.checked_mul(self.height) == Some(self.cells.len());
        let place = [self.resolution, self.origin.x, self.origin.y];
        if !fits || self.cells.is_empty() {
            return Err(invalid("a zone's size does not match its cells"));
        }
        if self.resolution <= 0.0 || !place.iter().all(|v| v.is_finite()) {
            return Err(invalid("a zone needs a valid origin and resolution"));
        }
        if let Rule::Speed {
            base, multiplier, ..
        } = self.rule
        {
            if !(base.is_finite() && multiplier.is_finite()) {
                return Err(invalid("a speed limit must be finite"));
            }
        }
        Ok(())
    }
}

/// Where a robot must not go, or only slowly. See the [module](self).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Zones {
    pub(super) masks: Vec<Mask>,
}

impl Zones {
    /// None yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// Read a parameter file with Nav2's `costmap_filter_info_server`s and the
    /// `map_server`s of their masks, as the one that is given to Nav2's
    /// `costmap_filter_info.launch.py`. The masks are read as by
    /// [`MapFile::read`].
    pub fn from_nav2(yaml: impl AsRef<Path>) -> RoboticsResult<Self> {
        super::files::zones_of_nav2(yaml.as_ref())
    }

    /// Keep out of the cells of this mask that are 100, and rather avoid those
    /// above 0, the more so the higher they are.
    pub fn add_keep_out(&mut self, mask: &OccupancyMap<'_>) -> RoboticsResult<()> {
        self.add(Rule::KeepOut, mask)
    }

    /// In every cell go no faster than `base + multiplier * cell`. There is no
    /// limit where the cell or that number is 0 or less.
    pub fn add_speed_limits(
        &mut self,
        mask: &OccupancyMap<'_>,
        base: f64,
        multiplier: f64,
        unit: SpeedUnit,
    ) -> RoboticsResult<()> {
        let rule = Rule::Speed {
            base,
            multiplier,
            unit,
        };
        self.add(rule, mask)
    }

    /// Keep out of the area with these corners.
    pub fn add_keep_out_area(&mut self, corners: &[Point2D]) -> RoboticsResult<()> {
        self.masks.push(area(Rule::KeepOut, corners)?);
        Ok(())
    }

    /// Go no faster than `speed` \[m/s\] in the area with these corners.
    pub fn add_slow_area(&mut self, corners: &[Point2D], speed: f64) -> RoboticsResult<()> {
        if !(speed.is_finite() && speed > 0.0) {
            return Err(invalid("the speed in a zone must be positive"));
        }
        let rule = Rule::Speed {
            base: speed,
            multiplier: 0.0,
            unit: SpeedUnit::MetresPerSecond,
        };
        self.masks.push(area(rule, corners)?);
        Ok(())
    }

    /// Take away the zone to keep out of that is nearest to `at`, as suggested by
    /// `explain`: of each mask the cells that hang together
    /// there. False if there is none.
    pub fn open_nearest(&mut self, at: Point2D) -> bool {
        let closed = self.masks.iter_mut().filter(|m| m.rule == Rule::KeepOut);
        let mut near: Vec<(f64, usize, &mut Mask)> = closed
            .filter_map(|m| {
                let cells = (0..m.cells.len()).filter(|&c| m.cells[c] >= 100);
                let all = cells.map(|c| (m.away(c, at), c));
                let (away, cell) = all.min_by(|a, b| a.0.total_cmp(&b.0))?;
                Some((away, cell, m))
            })
            .collect();
        let least = near.iter().map(|n| n.0).fold(f64::INFINITY, f64::min);
        near.retain(|(away, _, m)| *away <= least + 2.0 * m.resolution);
        for (_, cell, mask) in &mut near {
            let (w, h) = (mask.width as i64, mask.height as i64);
            let mut queue = vec![*cell];
            while let Some(c) = queue.pop() {
                if mask.cells[c] < 100 {
                    continue;
                }
                mask.cells[c] = 0;
                let (x, y) = (c as i64 % w, c as i64 / w);
                let around = (-1..=1).flat_map(|j| (-1..=1).map(move |i| (x + i, y + j)));
                let inside = around.filter(|&(x, y)| x >= 0 && y >= 0 && x < w && y < h);
                queue.extend(inside.map(|(x, y)| (y * w + x) as usize));
            }
        }
        !near.is_empty()
    }

    /// Whether there are none.
    pub fn is_empty(&self) -> bool {
        self.masks.is_empty()
    }

    /// Whether this place is in a zone to keep out of.
    pub fn is_closed(&self, p: Point2D) -> bool {
        let mut masks = self.masks.iter();
        masks.any(|m| m.rule == Rule::KeepOut && m.at(p) >= 100)
    }

    /// The speed allowed here \[m/s\] for a robot with this top speed, if there
    /// is a limit.
    pub fn speed_limit(&self, p: Point2D, top: f64) -> Option<f64> {
        let limits = self.masks.iter().filter_map(|m| {
            let Rule::Speed {
                base,
                multiplier,
                unit,
            } = m.rule
            else {
                return None;
            };
            let cell = Some(m.at(p)).filter(|&c| c > 0)?;
            let value = base + multiplier * f64::from(cell);
            let limit = match unit {
                SpeedUnit::Percent => value / 100.0 * top,
                SpeedUnit::MetresPerSecond => value,
            };
            (limit > 0.0).then_some(limit)
        });
        limits.min_by(f64::total_cmp).filter(|&l| l < top)
    }

    pub(super) fn has_speed_limits(&self) -> bool {
        self.masks.iter().any(|m| m.rule != Rule::KeepOut)
    }

    fn add(&mut self, rule: Rule, mask: &OccupancyMap<'_>) -> RoboticsResult<()> {
        let mask = Mask {
            rule,
            width: mask.width,
            height: mask.height,
            resolution: mask.resolution,
            origin: mask.origin,
            cells: mask.cells.to_vec(),
        };
        mask.check()?;
        self.masks.push(mask);
        Ok(())
    }
}

/// The cells of which the centre is within these corners.
fn area(rule: Rule, corners: &[Point2D]) -> RoboticsResult<Mask> {
    let finite = corners.iter().all(|p| p.x.is_finite() && p.y.is_finite());
    if corners.len() < 3 || !finite {
        return Err(invalid("a zone needs three or more finite corners"));
    }
    let (mut low, mut high) = (corners[0], corners[0]);
    for p in corners {
        low = Point2D::new(low.x.min(p.x), low.y.min(p.y));
        high = Point2D::new(high.x.max(p.x), high.y.max(p.y));
    }
    let cells = |length: f64| (length / CELL).ceil().max(1.0);
    let (width, height) = (cells(high.x - low.x), cells(high.y - low.y));
    if width * height > MOST_CELLS {
        return Err(invalid("a zone is too large"));
    }
    let (width, height) = (width as usize, height as usize);
    let inside = |x: f64, y: f64| {
        let ends = corners.iter().zip(corners.iter().cycle().skip(1));
        let crossed = ends.filter(|(a, b)| {
            (a.y > y) != (b.y > y) && x < a.x + (y - a.y) / (b.y - a.y) * (b.x - a.x)
        });
        crossed.count() % 2 == 1
    };
    let centre = |k: usize| (k as f64 + 0.5) * CELL;
    let cells: Vec<i8> = (0..width * height)
        .map(|i| 100 * i8::from(inside(low.x + centre(i % width), low.y + centre(i / width))))
        .collect();
    if cells.iter().all(|&c| c == 0) {
        return Err(invalid("a zone has no area"));
    }
    Ok(Mask {
        rule,
        width,
        height,
        resolution: CELL,
        origin: low,
        cells,
    })
}

/// Draws zones to keep out of, inflated by itself: a robot that got into one
/// must be able to drive out again, so they are no obstacles.
#[derive(Debug)]
pub(super) struct ZoneLayer {
    config: InflationLayerConfig,
    /// Costs round each zone.
    drawn: Vec<Costmap2D>,
    /// No more than this. A little less than usual while the robot is in a
    /// zone, or it could not tell the walls there from the zone.
    most: u8,
}

impl ZoneLayer {
    pub(super) fn new(config: InflationLayerConfig) -> Self {
        Self {
            config,
            drawn: Vec::new(),
            most: INSCRIBED_INFLATED_OBSTACLE,
        }
    }

    fn covers(&self, x: f64, y: f64) -> bool {
        let covers = |z: &Costmap2D| z.cost_at_world(x, y) == Some(INSCRIBED_INFLATED_OBSTACLE);
        self.drawn.iter().any(covers)
    }

    /// The costmap needs a full update afterwards.
    pub(super) fn draw(&mut self, zones: &Zones, resolution: f64) -> RoboticsResult<()> {
        let closed = zones.masks.iter().filter(|m| m.rule == Rule::KeepOut);
        self.drawn = closed
            .map(|m| draw(m, &self.config, resolution))
            .collect::<RoboticsResult<_>>()?;
        Ok(())
    }
}

/// With cells about as large as the costmap's, however coarse the mask is.
fn draw(mask: &Mask, config: &InflationLayerConfig, wanted: f64) -> RoboticsResult<Costmap2D> {
    let split = (mask.resolution / wanted - 1e-6).ceil().max(1.0);
    if mask.cells.len() as f64 * split * split > MOST_CELLS {
        return Err(invalid("a zone is too large"));
    }
    let split = split as usize;
    let resolution = mask.resolution / split as f64;
    let more = (config.inflation_radius.max(config.inscribed_radius) / resolution).ceil() as usize;
    let mut map = Costmap2D::new(
        mask.width * split + 2 * more,
        mask.height * split + 2 * more,
        resolution,
        mask.origin.x - more as f64 * resolution,
        mask.origin.y - more as f64 * resolution,
        0,
    )?;
    let mut closed = vec![false; map.data().len()];
    let width = map.width();
    for y in 0..mask.height * split {
        let start = (y + more) * width + more;
        let row = &mask.cells[y / split * mask.width..][..mask.width];
        let row = row.iter().flat_map(|c| std::iter::repeat(c).take(split));
        for (x, &cell) in row.enumerate() {
            closed[start + x] = cell >= 100;
            if (1..100).contains(&cell) {
                let cost = f64::from(cell) * f64::from(LETHAL_OBSTACLE) / 100.0;
                map.data_mut()[start + x] = (cost.round() as u8).min(INSCRIBED_INFLATED_OBSTACLE);
            }
        }
    }
    let room = Ways::new(&map, config.inscribed_radius).room(&closed);
    for (cost, room) in map.data_mut().iter_mut().zip(room) {
        let distance = f64::from(room).sqrt() * resolution;
        let near = config.cost_at_distance(distance);
        *cost = (*cost).max(near.min(INSCRIBED_INFLATED_OBSTACLE));
    }
    Ok(map)
}

impl Layer for ZoneLayer {
    fn name(&self) -> &str {
        "zones"
    }

    /// Changes come with a request for a full update.
    fn update_bounds(&mut self, _: Pose2D, _: &Costmap2D, _: &mut CellBounds) {}

    fn update_costs(&mut self, master: &mut Costmap2D, bounds: CellBounds) {
        let (width, resolution) = (master.width(), master.resolution());
        let (left, bottom) = (master.origin_x(), master.origin_y());
        for zone in &self.drawn {
            let side = |cells: usize| cells as f64 * zone.resolution();
            let (x, y) = (zone.origin_x(), zone.origin_y());
            // The cells with a centre in it.
            let low = |from: f64, start: f64, least: usize| {
                (((from - start) / resolution - 0.5).ceil().max(0.0) as usize).max(least)
            };
            let high = |to: f64, start: f64, most: usize| {
                (((to - start) / resolution - 0.5).ceil().max(0.0) as usize).min(most)
            };
            let columns =
                low(x, left, bounds.min_x)..high(x + side(zone.width()), left, bounds.max_x);
            for my in
                low(y, bottom, bounds.min_y)..high(y + side(zone.height()), bottom, bounds.max_y)
            {
                let wy = bottom + (my as f64 + 0.5) * resolution;
                for mx in columns.clone() {
                    let wx = left + (mx as f64 + 0.5) * resolution;
                    let Some(cost) = zone.cost_at_world(wx, wy) else {
                        continue;
                    };
                    let cell = &mut master.data_mut()[my * width + mx];
                    // Next to a zone nothing more is known than before.
                    let known = *cell != NO_INFORMATION;
                    if known && cost > *cell || !known && cost == INSCRIBED_INFLATED_OBSTACLE {
                        *cell = cost.min(self.most).max(if known { *cell } else { 0 });
                    }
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

/// A map in tiles on which the zones to keep out of are walls.
#[derive(Debug)]
struct WithZones {
    source: Arc<dyn TileSource>,
    zones: Zones,
}

/// A robot in a zone looks for the way out this far \[m\].
const WAY_OUT: f64 = 5.0;
/// and if it can, this much farther from walls than it must be \[m\].
const ROOM_TO_SPARE: f64 = 0.1;

impl TileSource for WithZones {
    fn layout(&self) -> &TileLayout {
        self.source.layout()
    }

    fn read(&self, column: usize, row: usize, cells: &mut Vec<i8>) -> RoboticsResult<bool> {
        if !self.source.read(column, row, cells)? {
            return Ok(false);
        }
        let l = *self.layout();
        for (i, cell) in cells.iter_mut().enumerate() {
            let (x, y) = (column * l.tile + i % l.tile, row * l.tile + i / l.tile);
            let p = Point2D::new(
                l.origin_x + (x as f64 + 0.5) * l.resolution,
                l.origin_y + (y as f64 + 0.5) * l.resolution,
            );
            if self.zones.is_closed(p) {
                *cell = 100;
            }
        }
        Ok(true)
    }
}

impl Navigator {
    /// Keep to these zones from now on, in place of any earlier ones; none
    /// lifts them all. They may change on the way. On a map larger than
    /// [`map_window`](NavigatorConfig::map_window) the ways through it are
    /// looked for again, which takes as long as making the navigator. Fails,
    /// leaving everything as it was, if that does.
    pub fn set_zones(&mut self, zones: Zones) -> RoboticsResult<()> {
        zones.masks.iter().try_for_each(Mask::check)?;
        let mut drawn = Vec::new();
        for map in [&self.global, &self.local] {
            let layer = map.layer::<ZoneLayer>().map(|l| l.config.clone());
            let mut layer = ZoneLayer::new(layer.unwrap_or_default());
            layer.draw(&zones, map.costmap().resolution())?;
            drawn.push(layer.drawn);
        }
        if let Some(large) = &mut self.large {
            let source = WithZones {
                source: large.source.clone(),
                zones: zones.clone(),
            };
            large.graph = RouteGraph::new(
                Arc::new(source),
                self.config.map.clone(),
                self.config.inflation.clone(),
                self.config.planner.clone(),
            )?;
            large.routes = None;
        }
        for (map, drawn) in [&mut self.global, &mut self.local].into_iter().zip(drawn) {
            if let Some(layer) = map.layer_mut::<ZoneLayer>() {
                layer.drawn = drawn;
            }
            map.request_full_update();
        }
        self.zones = zones;
        if let Some(shape) = &mut self.shape {
            shape.forget_zones();
        }
        // The path may lead through one.
        self.planner.reset();
        self.last_plan = None;
        Ok(())
    }

    /// The zones in force.
    pub fn zones(&self) -> &Zones {
        &self.zones
    }

    /// If the robot is in a zone to keep out of, or too close to one, the nearest
    /// place outside to which it can drive straight without meeting anything
    /// else.
    pub(super) fn way_out(&self, here: Point2D) -> Option<Point2D> {
        let zones = self.global.layer::<ZoneLayer>()?;
        let map = self.global.costmap();
        if !zones.covers(here.x, here.y) {
            return None;
        }
        let (x, y) = map.world_to_map(here.x, here.y)?;
        let reach = (WAY_OUT / map.resolution()) as usize;
        let rows = y.saturating_sub(reach)..(y + reach + 1).min(map.height());
        let columns = x.saturating_sub(reach)..(x + reach + 1).min(map.width());
        let mut free: Vec<(usize, usize, usize)> = rows
            .flat_map(|j| columns.clone().map(move |i| (i, j)))
            .filter(|&(i, j)| map.cost(i, j) < INSCRIBED_INFLATED_OBSTACLE)
            .map(|(i, j)| (i.abs_diff(x).pow(2) + j.abs_diff(y).pow(2), i, j))
            .collect();
        free.sort_unstable();
        // Costs near a wall are the same as those of a zone, so measure.
        let walls: Vec<bool> = map.data().iter().map(|&c| c == LETHAL_OBSTACLE).collect();
        let radius = self.config.inflation.inscribed_radius;
        let room = Ways::new(map, radius).room(&walls);
        let room = |x: f64, y: f64| {
            let cell = map.world_to_map(x, y).map(|(i, j)| j * map.width() + i);
            cell.map_or(0.0, |c| f64::from(room[c]).sqrt() * map.resolution())
        };
        let now = room(here.x, here.y);
        let clear = |to: Point2D, spare: f64| {
            let length = (to.x - here.x).hypot(to.y - here.y);
            let steps = (length / (0.5 * map.resolution())).ceil() as usize;
            (0..=steps).all(|k| {
                let t = k as f64 / steps.max(1) as f64;
                let (x, y) = (here.x + t * (to.x - here.x), here.y + t * (to.y - here.y));
                let known = map.cost_at_world(x, y).is_some_and(|c| c != NO_INFORMATION);
                known && room(x, y) > (radius + spare).min(now - 1e-9)
            })
        };
        [ROOM_TO_SPARE, 0.0].iter().find_map(|&spare| {
            let mut places = free.iter().map(|&(_, i, j)| {
                let (x, y) = map.map_to_world(i, j);
                Point2D::new(x, y)
            });
            places.find(|&p| clear(p, spare))
        })
    }

    /// Let the controller see walls in a zone that the robot has to get out of.
    pub(super) fn show_walls_in_zones(&mut self) {
        let Some(pose) = self.pose else { return };
        if let Some(layer) = self.local.layer_mut::<ZoneLayer>() {
            let inside = layer.covers(pose.x, pose.y);
            let most = INSCRIBED_INFLATED_OBSTACLE - u8::from(inside);
            if std::mem::replace(&mut layer.most, most) != most {
                self.local.request_full_update();
            }
        }
    }

    /// The speed allowed now \[m/s\]: that of the place, or less if a slower one
    /// is close ahead.
    pub(super) fn zone_limit(&self, pose: Pose2D) -> f64 {
        if !self.zones.has_speed_limits() {
            return f64::INFINITY;
        }
        let top = self.config.controller.vx_max;
        let here = Point2D::new(pose.x, pose.y);
        // It is a little further on when the command takes effect.
        let late = top * (self.command_delay() + 2.0 * self.period());
        let allowed = |p: Point2D, away: f64| match self.zones.speed_limit(p, top) {
            Some(limit) => (limit * limit + 2.0 * BRAKE * (away - late).max(0.0)).sqrt(),
            None => f64::INFINITY,
        };
        let reach = top * top / (2.0 * BRAKE) + late;
        let mut least = allowed(here, 0.0);
        // Along the path, and straight on if it is not quite on it.
        let (mut away, mut before) = (0.0, here);
        let mut ahead = &self.path[self.nearest_on_path(here)..];
        // Not back to a point it has passed.
        if let [p, next, ..] = ahead {
            if (next.x - p.x) * (here.x - p.x) + (next.y - p.y) * (here.y - p.y) > 0.0 {
                ahead = &ahead[1..];
            }
        }
        for &p in ahead {
            away += (p.x - before.x).hypot(p.y - before.y);
            if away > reach {
                break;
            }
            least = least.min(allowed(p, away));
            before = p;
        }
        let (sin, cos) = pose.yaw.sin_cos();
        // In small steps, or the limit would drop in large ones.
        for k in 1..=30 {
            let away = k as f64 * 0.01;
            let p = Point2D::new(here.x + away * cos, here.y + away * sin);
            least = least.min(allowed(p, away));
        }
        least
    }
}
