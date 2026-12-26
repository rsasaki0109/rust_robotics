use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use rust_robotics_core::{Point2D, Pose2D, RoboticsError, RoboticsResult};

use super::costmap_2d::{Costmap2D, NO_INFORMATION};
use super::inflation::{InflationLayer, InflationLayerConfig};
use super::layers::{LayeredCostmap, StaticLayerConfig};
use super::planner::{factor_table, heap_key, nearest_traversable, CostmapPlannerConfig, BLOCKED};
use super::tiles::{TileLayout, TileSource, TiledLayer};

/// Openings between tiles wider than this get several crossings \[m\].
const CROSSING_SPACING: f64 = 5.0;
/// Spacing of the points of a route beyond the costmap \[m\].
const TAIL_SPACING: f64 = 0.5;

/// The ways through a tiled map, tile by tile: where one can cross from one
/// tile to the next, and what it costs to get from crossing to crossing.
///
/// With it a [`CostmapPlanner`](super::CostmapPlanner) finds the way to a
/// goal far outside its costmap, which then need not cover more than the
/// surroundings of the robot. The idea is that of HPA* (Botea, Müller and
/// Schaeffer, "Near Optimal Hierarchical Path-Finding", 2004). Costs are
/// those of the planner on the inflated map, but routes only change tiles at
/// the crossings, one at least every 5 m of an opening, so that a far part
/// of a route may be somewhat longer than necessary.
#[derive(Debug, Clone)]
pub struct RouteGraph {
    source: Arc<dyn TileSource>,
    settings: Settings,
    crossings: Vec<Crossing>,
    /// Other crossings of the same tiles and the cost of getting there.
    ways: Vec<Vec<(u32, f32)>>,
    /// Crossings on the border of each tile.
    of_tile: Vec<Vec<u32>>,
}

#[derive(Debug, Clone)]
struct Settings {
    map: StaticLayerConfig,
    inflation: InflationLayerConfig,
    planner: CostmapPlannerConfig,
}

/// A pair of free cells side by side, one in each of two tiles.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Crossing {
    /// In the left or lower tile.
    from: (usize, usize),
    /// In the right or upper tile.
    to: (usize, usize),
    /// Of the step between them.
    cost: f32,
}

/// The best ways from every crossing to one goal.
#[derive(Debug, Clone)]
pub struct GoalRoutes {
    goal: Point2D,
    /// Infinite if there is no way.
    cost: Vec<f32>,
    /// Itself at the last crossing before the goal.
    next: Vec<u32>,
}

impl GoalRoutes {
    /// The goal.
    pub fn goal(&self) -> Point2D {
        self.goal
    }
}

/// A place on a costmap where a route to a goal beyond it leaves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RouteExit {
    pub position: Point2D,
    /// Cost from here to the goal, in cells times the planner's cost factor.
    pub cost: f32,
    crossing: u32,
}

/// What was found out about one tile.
struct Tile {
    crossings: Vec<Crossing>,
    /// Between each two of them, row by row.
    costs: Vec<f32>,
}

/// Costs of a tile and of enough around it for inflation to be exact.
struct Patch {
    map: Costmap2D,
    margin: usize,
}

impl RouteGraph {
    /// Work out the crossings of a map. Goes through all its tiles, several
    /// at a time if there are processors for it, and searches each of them
    /// once per crossing. That takes a while for a large map, but is done
    /// only once.
    pub fn new(
        source: Arc<dyn TileSource>,
        map: StaticLayerConfig,
        inflation: InflationLayerConfig,
        planner: CostmapPlannerConfig,
    ) -> RoboticsResult<Self> {
        inflation.validate()?;
        planner.validate()?;
        let settings = Settings {
            map,
            inflation,
            planner,
        };
        let layout = *source.layout();
        let count = layout.columns() * layout.rows();
        let next = AtomicUsize::new(0);
        let found = Mutex::new(Vec::with_capacity(count));
        let workers = std::thread::available_parallelism()
            .map_or(1, |n| n.get())
            .min(count);
        let work = || {
            let mut flood = Flood::default();
            loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                if i >= count {
                    return;
                }
                let tile = settings.explore(&source, i, &mut flood);
                if let Ok(mut found) = found.lock() {
                    found.push((i, tile));
                }
            }
        };
        // This thread is one of them: there may be no others, as in a browser.
        std::thread::scope(|scope| {
            for _ in 1..workers {
                scope.spawn(work);
            }
            work();
        });
        let mut found = found
            .into_inner()
            .map_err(|_| RoboticsError::PlanningError("exploring a tile failed".to_string()))?;
        found.sort_by_key(|(i, _)| *i);

        let mut graph = Self {
            source,
            settings,
            crossings: Vec::new(),
            ways: Vec::new(),
            of_tile: vec![Vec::new(); count],
        };
        // Both tiles find the crossings of a border, and find the same.
        let mut numbers = HashMap::new();
        for (i, tile) in found {
            let tile = tile?;
            let ids: Vec<u32> = tile
                .crossings
                .iter()
                .map(|c| {
                    *numbers.entry((c.from, c.to)).or_insert_with(|| {
                        graph.crossings.push(*c);
                        graph.ways.push(Vec::new());
                        graph.crossings.len() as u32 - 1
                    })
                })
                .collect();
            for (a, &id) in ids.iter().enumerate() {
                for (b, &other) in ids.iter().enumerate() {
                    let cost = tile.costs[a * ids.len() + b];
                    if a != b && cost.is_finite() {
                        // Half of each crossing belongs to either tile.
                        let steps = tile.crossings[a].cost + tile.crossings[b].cost;
                        graph.ways[id as usize].push((other, cost + 0.5 * steps));
                    }
                }
            }
            graph.of_tile[i] = ids;
        }
        for ways in &mut graph.ways {
            ways.shrink_to_fit();
        }
        Ok(graph)
    }

    /// Number of places where a route can change tiles.
    pub fn crossings(&self) -> usize {
        self.crossings.len()
    }

    /// Find the best ways to `goal` from everywhere. Fails if it is off the
    /// map or, by more than the planner's tolerance, inside an obstacle.
    pub fn routes_to(&self, goal: Point2D) -> RoboticsResult<GoalRoutes> {
        let layout = *self.source.layout();
        let off_map = || RoboticsError::PlanningError("goal is outside the map".to_string());
        let place = |v: f64, from: f64, size: usize| {
            let cell = ((v - from) / layout.resolution).floor();
            (cell >= 0.0 && cell < size as f64).then_some(cell as usize)
        };
        let x = place(goal.x, layout.origin_x, layout.width).ok_or_else(off_map)?;
        let y = place(goal.y, layout.origin_y, layout.height).ok_or_else(off_map)?;
        let tile = (y / layout.tile) * layout.columns() + x / layout.tile;
        let patch = self.settings.patch(&self.source, tile)?;
        let factors = factor_table(&self.settings.planner);
        let corner = patch.corner(&layout, tile);
        let local = |c: (usize, usize)| {
            (
                (c.0 as i64 - corner.0) as usize,
                (c.1 as i64 - corner.1) as usize,
            )
        };
        let tolerance = self.settings.planner.tolerance;
        let start = nearest_traversable(&patch.map, &factors, local((x, y)), tolerance)
            .ok_or_else(|| RoboticsError::PlanningError("goal is in collision".to_string()))?;

        let mut cost = vec![f32::INFINITY; self.crossings.len()];
        let mut next: Vec<u32> = (0..self.crossings.len() as u32).collect();
        let mut heap = BinaryHeap::new();
        let ids = &self.of_tile[tile];
        let sides: Vec<_> = ids
            .iter()
            .map(|&i| local(self.crossings[i as usize].side_in(&layout, tile)))
            .collect();
        let mut flood = Flood::default();
        let from_goal = flood.costs(&patch.map, &factors, start, &sides);
        for (&i, c) in ids.iter().zip(from_goal) {
            if c.is_finite() {
                cost[i as usize] = c + 0.5 * self.crossings[i as usize].cost;
                heap.push(Reverse(heap_key(cost[i as usize], i)));
            }
        }
        while let Some(Reverse(key)) = heap.pop() {
            let i = key as u32;
            let so_far = cost[i as usize];
            if heap_key(so_far, i) != key {
                continue;
            }
            for &(other, step) in &self.ways[i as usize] {
                if so_far + step < cost[other as usize] {
                    cost[other as usize] = so_far + step;
                    next[other as usize] = i;
                    heap.push(Reverse(heap_key(so_far + step, other)));
                }
            }
        }
        Ok(GoalRoutes { goal, cost, next })
    }

    /// Where the routes leave `costmap`: crossings at least `margin` \[m\]
    /// inside it from which the way goes on to one that is not. Costs near
    /// the edge of a costmap that shows a part of the map only may be too
    /// low, for want of the obstacles beyond.
    pub fn exits(&self, routes: &GoalRoutes, costmap: &Costmap2D, margin: f64) -> Vec<RouteExit> {
        let inside = |i: u32| {
            let p = self.position(i);
            let within = |v: f64, from: f64, cells: usize| {
                let size = cells as f64 * costmap.resolution();
                v >= from + margin && v < from + size - margin
            };
            within(p.x, costmap.origin_x(), costmap.width())
                && within(p.y, costmap.origin_y(), costmap.height())
        };
        let goal_inside = costmap.world_to_map(routes.goal.x, routes.goal.y).is_some();
        (0..self.crossings.len() as u32)
            .filter(|&i| {
                let next = routes.next[i as usize];
                let leaves = if next == i {
                    !goal_inside
                } else {
                    !inside(next)
                };
                routes.cost[i as usize].is_finite() && leaves && inside(i)
            })
            .map(|i| RouteExit {
                position: self.position(i),
                cost: routes.cost[i as usize],
                crossing: i,
            })
            .collect()
    }

    /// The route from an exit to the goal, without the exit. Straight from
    /// one crossing to the next, so it may cut through obstacles: it shows
    /// the way and its rough length, and is not for driving.
    pub fn beyond(&self, routes: &GoalRoutes, exit: &RouteExit) -> Vec<Point2D> {
        let mut points = Vec::new();
        let mut last = exit.position;
        let mut to = |p: Point2D| {
            let way = (p.x - last.x).hypot(p.y - last.y);
            let steps = (way / TAIL_SPACING).ceil().max(1.0);
            for k in 1..=steps as usize {
                let t = k as f64 / steps;
                points.push(Point2D::new(
                    last.x + t * (p.x - last.x),
                    last.y + t * (p.y - last.y),
                ));
            }
            last = p;
        };
        let mut i = exit.crossing;
        while routes.next[i as usize] != i {
            i = routes.next[i as usize];
            to(self.position(i));
        }
        to(routes.goal);
        points
    }

    fn position(&self, crossing: u32) -> Point2D {
        let layout = self.source.layout();
        let (x, y) = self.crossings[crossing as usize].from;
        Point2D::new(
            layout.origin_x + (x as f64 + 0.5) * layout.resolution,
            layout.origin_y + (y as f64 + 0.5) * layout.resolution,
        )
    }
}

impl Crossing {
    /// Its cell in one of its two tiles.
    fn side_in(&self, layout: &TileLayout, tile: usize) -> (usize, usize) {
        let (x, y) = self.from;
        if (y / layout.tile) * layout.columns() + x / layout.tile == tile {
            self.from
        } else {
            self.to
        }
    }
}

impl Patch {
    /// Its lower left cell, in cells of the map.
    fn corner(&self, layout: &TileLayout, tile: usize) -> (i64, i64) {
        let (column, row) = (tile % layout.columns(), tile / layout.columns());
        let margin = self.margin as i64;
        (
            (column * layout.tile) as i64 - margin,
            (row * layout.tile) as i64 - margin,
        )
    }
}

impl Settings {
    fn patch(&self, source: &Arc<dyn TileSource>, tile: usize) -> RoboticsResult<Patch> {
        let layout = source.layout();
        let (column, row) = (tile % layout.columns(), tile / layout.columns());
        let reach = (self.inflation.inflation_radius / layout.resolution).ceil() as usize;
        let margin = reach + 2;
        let origin = |from: f64, i: usize| {
            from + ((i * layout.tile) as f64 - margin as f64) * layout.resolution
        };
        let side = layout.tile + 2 * margin;
        let mut map = LayeredCostmap::new(Costmap2D::new(
            side,
            side,
            layout.resolution,
            origin(layout.origin_x, column),
            origin(layout.origin_y, row),
            NO_INFORMATION,
        )?);
        map.add_layer(TiledLayer::new(source.clone(), self.map.clone()))?;
        map.add_layer(InflationLayer::new(self.inflation.clone())?)?;
        map.update_map(Pose2D::origin());
        let unread = map.layer::<TiledLayer>().map_or(0, |l| l.failed_reads());
        if unread > 0 {
            return Err(RoboticsError::PlanningError(
                "a tile of the map cannot be read".to_string(),
            ));
        }
        Ok(Patch {
            map: map.into_costmap(),
            margin,
        })
    }

    /// Crossings of a tile's borders and the ways between them.
    fn explore(
        &self,
        source: &Arc<dyn TileSource>,
        tile: usize,
        flood: &mut Flood,
    ) -> RoboticsResult<Tile> {
        let layout = *source.layout();
        let patch = self.patch(source, tile)?;
        let factors = factor_table(&self.planner);
        let (m, n) = (patch.margin, layout.tile);
        let corner = patch.corner(&layout, tile);
        let limits = (layout.width as i64, layout.height as i64);
        let on_map = |c: (usize, usize)| {
            let (x, y) = (c.0 as i64 + corner.0, c.1 as i64 + corner.1);
            (0..limits.0).contains(&x) && (0..limits.1).contains(&y)
        };
        let factor = |c: (usize, usize)| match on_map(c) {
            true => factors[usize::from(patch.map.cost(c.0, c.1))],
            false => BLOCKED,
        };
        let spacing = ((CROSSING_SPACING / layout.resolution) as usize).max(1);

        let mut crossings = Vec::new();
        let mut cells = Vec::new();
        // The cells on either side of each border, `k` along it, the left or
        // lower one first; and which of the two is in this tile.
        type Side = fn(usize, usize, usize) -> ((usize, usize), (usize, usize));
        let sides: [(Side, bool); 4] = [
            (|k, m, _| ((m - 1, m + k), (m, m + k)), false),
            (|k, m, n| ((m + n - 1, m + k), (m + n, m + k)), true),
            (|k, m, _| ((m + k, m - 1), (m + k, m)), false),
            (|k, m, n| ((m + k, m + n - 1), (m + k, m + n)), true),
        ];
        for (side, from_is_here) in sides {
            let cost = |k: usize| {
                let (a, b) = side(k, m, n);
                0.5 * (factor(a) + factor(b))
            };
            let mut k = 0;
            while k < n {
                if cost(k) == BLOCKED {
                    k += 1;
                    continue;
                }
                let end = (k..n).find(|&j| cost(j) == BLOCKED).unwrap_or(n);
                let parts = (end - k).div_ceil(spacing);
                for part in 0..parts {
                    let a = k + part * (end - k) / parts;
                    let b = k + (part + 1) * (end - k) / parts;
                    // The roomiest, and of equal ones that in the middle.
                    let off = |j: usize| (2 * j + 1).abs_diff(a + b);
                    let Some(best) = (a..b)
                        .min_by(|&i, &j| cost(i).total_cmp(&cost(j)).then(off(i).cmp(&off(j))))
                    else {
                        continue;
                    };
                    let (from, to) = side(best, m, n);
                    cells.push(if from_is_here { from } else { to });
                    let global = |c: (usize, usize)| {
                        (
                            (c.0 as i64 + corner.0) as usize,
                            (c.1 as i64 + corner.1) as usize,
                        )
                    };
                    crossings.push(Crossing {
                        from: global(from),
                        to: global(to),
                        cost: cost(best),
                    });
                }
                k = end;
            }
        }
        let count = cells.len();
        let mut costs = vec![0.0; count * count];
        for a in 0..count {
            // The way back costs the same but for the first and last cell.
            let found = flood.costs(&patch.map, &factors, cells[a], &cells[a + 1..]);
            for (b, c) in (a + 1..count).zip(found) {
                costs[a * count + b] = c;
                costs[b * count + a] = c;
            }
        }
        Ok(Tile { crossings, costs })
    }
}

/// Dijkstra's search over a costmap, with the steps of the planner.
#[derive(Default)]
struct Flood {
    cost: Vec<f32>,
    heap: BinaryHeap<Reverse<u64>>,
}

impl Flood {
    /// Costs from `start` to each of `targets`, infinite without a way.
    fn costs(
        &mut self,
        map: &Costmap2D,
        factors: &[f32; 256],
        start: (usize, usize),
        targets: &[(usize, usize)],
    ) -> Vec<f32> {
        let (w, h) = (map.width(), map.height());
        let data = map.data();
        self.cost.clear();
        self.cost.resize(w * h, f32::INFINITY);
        self.heap.clear();
        let index = |c: (usize, usize)| c.1 * w + c.0;
        self.cost[index(start)] = 0.0;
        self.heap.push(Reverse(heap_key(0.0, index(start) as u32)));
        let mut left: Vec<usize> = targets.iter().map(|&t| index(t)).collect();
        left.sort_unstable();
        left.dedup();
        while let Some(Reverse(key)) = self.heap.pop() {
            let i = (key & 0xffff_ffff) as usize;
            let here = self.cost[i];
            if heap_key(here, i as u32) != key {
                continue;
            }
            if let Ok(at) = left.binary_search(&i) {
                left.remove(at);
                if left.is_empty() {
                    break;
                }
            }
            let (x, y) = (i % w, i / w);
            let factor = |inside: bool, j: usize| match inside {
                true => factors[usize::from(data[j])],
                false => BLOCKED,
            };
            let right = factor(x + 1 < w, i + 1);
            let left_ = factor(x > 0, i.wrapping_sub(1));
            let up = factor(y + 1 < h, i + w);
            let down = factor(y > 0, i.wrapping_sub(w));
            let mut step = |j: usize, length: f32, factor: f32| {
                let cost = here + length * factor;
                if cost < self.cost[j] {
                    self.cost[j] = cost;
                    self.heap.push(Reverse(heap_key(cost, j as u32)));
                }
            };
            for (j, f) in [
                (i + 1, right),
                (i.wrapping_sub(1), left_),
                (i + w, up),
                (i.wrapping_sub(w), down),
            ] {
                if f != BLOCKED {
                    step(j, 1.0, f);
                }
            }
            // No corner cutting.
            for (a, b, row, right) in [
                (right, up, 1, true),
                (right, down, -1, true),
                (left_, up, 1, false),
                (left_, down, -1, false),
            ] {
                if a != BLOCKED && b != BLOCKED {
                    let line = if row > 0 { i + w } else { i - w };
                    let j = if right { line + 1 } else { line - 1 };
                    let f = factors[usize::from(data[j])];
                    if f != BLOCKED {
                        step(j, std::f32::consts::SQRT_2, f);
                    }
                }
            }
        }
        targets.iter().map(|&t| self.cost[index(t)]).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::costmap::{CostmapPlanner, PackedMap, StaticLayer, FREE_SPACE};

    const SIDE: usize = 400;
    const RES: f64 = 0.1;

    /// 40 m x 40 m: rooms of 8 m with a door in every wall but some, and
    /// pillars.
    fn occupancy() -> Vec<i8> {
        let mut cells = vec![0i8; SIDE * SIDE];
        let wall = |v: usize| v % 80 == 0 || v == SIDE - 1;
        for y in 0..SIDE {
            for x in 0..SIDE {
                let door = |along: usize, room: usize| {
                    let from = 10 + (room * 37) % 50;
                    room % 7 != 3 && (from..from + 12).contains(&(along % 80))
                };
                let rim = x == 0 || y == 0 || x == SIDE - 1 || y == SIDE - 1;
                let closed = (wall(x) && !door(y, x / 80 * 5 + y / 80))
                    || (wall(y) && !door(x, y / 80 * 5 + x / 80 + 11));
                let pillar = x % 40 / 4 == 6 && y % 50 / 5 == 5;
                if rim || closed || pillar {
                    cells[y * SIDE + x] = 100;
                }
            }
        }
        cells
    }

    fn layout() -> TileLayout {
        TileLayout {
            width: SIDE,
            height: SIDE,
            resolution: RES,
            origin_x: -7.0,
            origin_y: 3.0,
            tile: 64,
        }
    }

    fn graph(cells: &[i8]) -> RouteGraph {
        RouteGraph::new(
            Arc::new(PackedMap::new(layout(), cells).unwrap()),
            StaticLayerConfig::default(),
            InflationLayerConfig::default(),
            CostmapPlannerConfig::default(),
        )
        .unwrap()
    }

    fn at(x: f64, y: f64) -> Point2D {
        Point2D::new(x - 7.0, y + 3.0)
    }

    /// Cut out by a rolling window from the whole map.
    fn window(cells: &[i8], centre: Point2D) -> LayeredCostmap {
        let blank = Costmap2D::new(160, 160, RES, -7.0, 3.0, NO_INFORMATION).unwrap();
        let mut map = LayeredCostmap::new(blank).with_rolling_window(true);
        let packed = PackedMap::new(layout(), cells).unwrap();
        map.add_layer(TiledLayer::new(
            Arc::new(packed),
            StaticLayerConfig::default(),
        ))
        .unwrap();
        map.add_layer(InflationLayer::new(InflationLayerConfig::default()).unwrap())
            .unwrap();
        map.update_map(Pose2D::new(centre.x, centre.y, 0.0));
        map
    }

    #[test]
    fn routes_are_nearly_as_good_as_on_the_whole_map() {
        let cells = occupancy();
        let blank = Costmap2D::new(SIDE, SIDE, RES, -7.0, 3.0, FREE_SPACE).unwrap();
        let mut whole = LayeredCostmap::new(blank);
        whole
            .add_layer(StaticLayer::from_occupancy(SIDE, SIDE, &cells).unwrap())
            .unwrap();
        whole
            .add_layer(InflationLayer::new(InflationLayerConfig::default()).unwrap())
            .unwrap();
        whole.update_map(Pose2D::origin());
        let mut planner = CostmapPlanner::new(CostmapPlannerConfig::default()).unwrap();
        let graph = graph(&cells);
        let mut far = 0;
        for (start, goal) in [
            (at(4.0, 4.0), at(36.0, 36.0)),
            (at(36.0, 4.0), at(4.0, 36.0)),
            (at(20.0, 20.0), at(36.0, 4.0)),
            (at(4.0, 20.0), at(36.0, 20.0)),
            // Inside the window.
            (at(12.0, 12.0), at(13.0, 18.0)),
        ] {
            let (_, best) = planner
                .plan_with_stats(whole.costmap(), start, goal)
                .unwrap();
            let map = window(&cells, start);
            let routes = graph.routes_to(goal).unwrap();
            let exits = graph.exits(&routes, map.costmap(), 1.0);
            let (path, stats, exit) = planner
                .plan_beyond(map.costmap(), start, goal, &exits)
                .unwrap();
            let mut cost = stats.path_cost;
            let mut points = path.points;
            if let Some(exit) = exit {
                far += 1;
                cost += f64::from(exits[exit].cost) * RES;
                points.extend(graph.beyond(&routes, &exits[exit]));
            }
            assert!(
                cost > 0.99 * best.path_cost && cost < 1.06 * best.path_cost,
                "{cost} instead of {}",
                best.path_cost
            );
            let end = points[points.len() - 1];
            assert!((end.x - goal.x).hypot(end.y - goal.y) < 0.1);
            for pair in points.windows(2) {
                assert!((pair[1].x - pair[0].x).hypot(pair[1].y - pair[0].y) < 1.0);
            }
        }
        assert!(far >= 4, "{far} goals beyond the window");
    }

    #[test]
    fn a_goal_that_cannot_be_reached_has_no_routes() {
        let mut cells = occupancy();
        // Close off the room in the lower left corner.
        for k in 0..=80 {
            cells[80 * SIDE + k] = 100;
            cells[k * SIDE + 80] = 100;
        }
        let graph = graph(&cells);
        let routes = graph.routes_to(at(4.0, 4.0)).unwrap();
        let map = window(&cells, at(20.0, 20.0));
        assert!(graph.exits(&routes, map.costmap(), 1.0).is_empty());
        assert!(graph.routes_to(at(-1.0, 4.0)).is_err());
        assert!(graph.routes_to(at(f64::NAN, 4.0)).is_err());
        // In the middle of a pillar.
        assert!(graph.routes_to(at(2.6, 2.75)).is_err());
    }
}
