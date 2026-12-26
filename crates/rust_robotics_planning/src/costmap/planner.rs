use std::cmp::Reverse;
use std::collections::BinaryHeap;

use rust_robotics_core::{Path2D, Point2D, RoboticsError, RoboticsResult};

use super::costmap_2d::{Costmap2D, INSCRIBED_INFLATED_OBSTACLE, MAX_NON_OBSTACLE, NO_INFORMATION};
use super::route_graph::RouteExit;

/// Parameters of [`CostmapPlanner`], named after Nav2's Smac 2D planner.
#[derive(Debug, Clone, PartialEq)]
pub struct CostmapPlannerConfig {
    /// Weight of the cell cost relative to distance. A step through a cell
    /// of cost `c` costs `length * (1 + cost_penalty * c / 252)`.
    pub cost_penalty: f64,
    /// Added to the factor of cells dearer than `tight_cost`, in full at 252
    /// and in proportion below: where the robot barely fits, a little error
    /// in its position or in what it sees closes the way. Zero disables it.
    pub tight_penalty: f64,
    /// See `tight_penalty`.
    pub tight_cost: u8,
    /// Plan through [`NO_INFORMATION`] cells.
    pub allow_unknown: bool,
    /// Cost assigned to unknown cells when `allow_unknown` is set.
    pub unknown_cost: u8,
    /// Search at most this many expansions before giving up.
    pub max_iterations: usize,
    /// When the goal cell is blocked, accept the closest traversable cell
    /// within this distance of it \[m\]. Zero disables the fallback.
    pub tolerance: f64,
    /// When the start cell is blocked, as after a jump in localization,
    /// start from the closest traversable cell within this distance \[m\].
    /// Zero disables the fallback.
    pub start_tolerance: f64,
    /// Replace the 8-connected staircase with any-angle shortcuts that
    /// never raise the path's cost or its highest cell cost (so never bring
    /// it closer to an obstacle), then resample it every cell. Off returns
    /// the raw cell-centre path.
    pub smooth_path: bool,
}

impl Default for CostmapPlannerConfig {
    fn default() -> Self {
        Self {
            cost_penalty: 2.0,
            tight_penalty: 0.0,
            tight_cost: MAX_NON_OBSTACLE,
            allow_unknown: true,
            unknown_cost: MAX_NON_OBSTACLE,
            max_iterations: 1_000_000,
            tolerance: 0.125,
            start_tolerance: 0.25,
            smooth_path: true,
        }
    }
}

impl CostmapPlannerConfig {
    /// Check that every parameter is in range.
    pub fn validate(&self) -> RoboticsResult<()> {
        if !(self.cost_penalty.is_finite() && self.cost_penalty >= 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "cost_penalty must be finite and non-negative".to_string(),
            ));
        }
        for (name, value) in [
            ("tight_penalty", self.tight_penalty),
            ("tolerance", self.tolerance),
            ("start_tolerance", self.start_tolerance),
        ] {
            if !(value.is_finite() && value >= 0.0) {
                return Err(RoboticsError::InvalidParameter(format!(
                    "{name} must be finite and non-negative"
                )));
            }
        }
        if self.max_iterations == 0 {
            return Err(RoboticsError::InvalidParameter(
                "max_iterations must be positive".to_string(),
            ));
        }
        Ok(())
    }
}

/// Counters from one [`CostmapPlanner::plan_with_stats`] call.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CostmapPlannerStats {
    /// Cells taken off the open list.
    pub expanded: usize,
    /// Cost of the grid path found by the search, in metres times the cost
    /// factor (before smoothing).
    pub path_cost: f64,
}

/// Cost-aware 8-connected A* over a [`Costmap2D`].
///
/// Cells at or above [`INSCRIBED_INFLATED_OBSTACLE`] are blocked; cheaper
/// cells are traversable but penalised by their cost, so paths keep away
/// from obstacles where the map allows it. Diagonal moves may not cut the
/// corner of a blocked cell. The octile-distance heuristic is admissible,
/// so the grid path is optimal for the step cost above; with
/// [`CostmapPlannerConfig::smooth_path`] it is then shortened without
/// raising that cost.
///
/// The search keeps its buffers between calls: five bytes per cell, of which
/// only one is cleared for every plan.
#[derive(Debug, Clone)]
pub struct CostmapPlanner {
    config: CostmapPlannerConfig,
    /// Cost from the start; stale unless the cell was [`SEEN`] this call.
    g: Vec<f32>,
    /// [`SEEN`] and [`CLOSED`] flags, and in the low bits the move that led
    /// to the cell.
    state: Vec<u8>,
    heap: BinaryHeap<Reverse<u64>>,
}

/// The cell was reached.
const SEEN: u8 = 0x10;
/// The cell was expanded.
const CLOSED: u8 = 0x20;
/// A route may leave the costmap here.
const EXIT: u8 = 0x40;
/// Bits of the cell state that hold the index of a move.
const MOVE: u8 = 0x07;
/// Cost factor of a blocked cell.
pub(super) const BLOCKED: f32 = f32::INFINITY;

#[inline]
pub(super) fn heap_key(f: f32, index: u32) -> u64 {
    // Non-negative floats order like their bit patterns.
    (u64::from(f.to_bits()) << 32) | u64::from(index)
}

impl CostmapPlanner {
    /// Create a planner; fails if the configuration is invalid.
    pub fn new(config: CostmapPlannerConfig) -> RoboticsResult<Self> {
        config.validate()?;
        Ok(Self {
            config,
            g: Vec::new(),
            state: Vec::new(),
            heap: BinaryHeap::new(),
        })
    }

    /// The configuration in use.
    pub fn config(&self) -> &CostmapPlannerConfig {
        &self.config
    }

    /// Plan from `start` to `goal` in world coordinates.
    pub fn plan(
        &mut self,
        costmap: &Costmap2D,
        start: Point2D,
        goal: Point2D,
    ) -> RoboticsResult<Path2D> {
        self.plan_with_stats(costmap, start, goal)
            .map(|(path, _)| path)
    }

    fn reset_buffers(&mut self, cells: usize) {
        if self.g.len() == cells {
            self.state.fill(0);
        } else {
            // Free the old buffers before asking for new ones. Zeroed memory
            // is not backed by pages until a cell is written.
            self.g = Vec::new();
            self.g = vec![0.0; cells];
            self.state = Vec::new();
            self.state = vec![0; cells];
        }
        self.heap.clear();
    }

    /// Plan and also return search counters.
    pub fn plan_with_stats(
        &mut self,
        costmap: &Costmap2D,
        start: Point2D,
        goal: Point2D,
    ) -> RoboticsResult<(Path2D, CostmapPlannerStats)> {
        self.plan_beyond(costmap, start, goal, &[])
            .map(|(path, stats, _)| (path, stats))
    }

    /// Plan to `goal`, which may lie beyond the costmap, either directly or
    /// to the best of `exits` as found by
    /// [`RouteGraph::exits`](super::RouteGraph::exits). Also returns the
    /// index of the exit at the end of the path, if it is not the goal; the
    /// counters are about the path as far as there.
    pub fn plan_beyond(
        &mut self,
        costmap: &Costmap2D,
        start: Point2D,
        goal: Point2D,
        exits: &[RouteExit],
    ) -> RoboticsResult<(Path2D, CostmapPlannerStats, Option<usize>)> {
        let factors = factor_table(&self.config);
        let start_cell = costmap.world_to_map(start.x, start.y).ok_or_else(|| {
            RoboticsError::PlanningError("start is outside the costmap".to_string())
        })?;
        let start_cell =
            nearest_traversable(costmap, &factors, start_cell, self.config.start_tolerance)
                .ok_or_else(|| RoboticsError::PlanningError("start is in collision".to_string()))?;
        let goal_cell = match costmap.world_to_map(goal.x, goal.y) {
            Some(cell) => Some(
                nearest_traversable(costmap, &factors, cell, self.config.tolerance).ok_or_else(
                    || RoboticsError::PlanningError("goal is in collision".to_string()),
                )?,
            ),
            None if exits.is_empty() => {
                return Err(RoboticsError::PlanningError(
                    "goal is outside the costmap".to_string(),
                ))
            }
            None => None,
        };

        let width = costmap.width();
        let height = costmap.height();
        let cells = width * height;
        if cells + exits.len() >= u32::MAX as usize {
            return Err(RoboticsError::PlanningError(
                "costmap too large for the planner".to_string(),
            ));
        }
        self.reset_buffers(cells);

        let data = costmap.data();
        let (gx, gy) = match goal_cell {
            Some(cell) => (cell.0 as i32, cell.1 as i32),
            None => {
                let (x, y) = costmap.world_to_map_unbounded(goal.x, goal.y);
                // Farther away than any costmap reaches it makes no odds.
                let limit = i64::from(i32::MAX / 4);
                (x.clamp(-limit, limit) as i32, y.clamp(-limit, limit) as i32)
            }
        };
        const DIAGONAL_EXTRA: f32 = std::f32::consts::SQRT_2 - 1.0;
        let heuristic = |x: i32, y: i32| {
            let dx = (x - gx).unsigned_abs() as f32;
            let dy = (y - gy).unsigned_abs() as f32;
            dx.max(dy) + DIAGONAL_EXTRA * dx.min(dy)
        };

        let start_index = start_cell.1 * width + start_cell.0;
        let mut end_index = goal_cell.map(|cell| cell.1 * width + cell.0);
        self.g[start_index] = 0.0;
        // Going on from an exit is a step to a place of its own, numbered
        // after the cells.
        let exit_cells: Vec<Option<usize>> = exits
            .iter()
            .map(|e| costmap.world_to_map(e.position.x, e.position.y))
            .map(|cell| cell.map(|(x, y)| y * width + x))
            .collect();
        for &cell in exit_cells.iter().flatten() {
            self.state[cell] = EXIT;
        }
        let mut exit = None;
        self.state[start_index] |= SEEN;
        self.heap.push(Reverse(heap_key(
            heuristic(start_cell.0 as i32, start_cell.1 as i32),
            start_index as u32,
        )));

        let w = width as isize;
        // (dx, dy, index offset, length); diagonals last.
        let moves: [(i32, i32, isize, f32); 8] = [
            (1, 0, 1, 1.0),
            (-1, 0, -1, 1.0),
            (0, 1, w, 1.0),
            (0, -1, -w, 1.0),
            (1, 1, w + 1, std::f32::consts::SQRT_2),
            (1, -1, 1 - w, std::f32::consts::SQRT_2),
            (-1, 1, w - 1, std::f32::consts::SQRT_2),
            (-1, -1, -w - 1, std::f32::consts::SQRT_2),
        ];

        let mut expanded = 0;
        let mut found = false;
        while let Some(Reverse(key)) = self.heap.pop() {
            let index = (key & 0xffff_ffff) as usize;
            if index >= cells {
                exit = Some(index - cells);
                end_index = exit_cells[index - cells];
                found = true;
                break;
            }
            if self.state[index] & CLOSED != 0 {
                continue;
            }
            self.state[index] |= CLOSED;
            expanded += 1;
            if Some(index) == end_index {
                found = true;
                break;
            }
            if expanded > self.config.max_iterations {
                break;
            }
            let x = (index % width) as i32;
            let y = (index / width) as i32;
            let g_here = self.g[index];
            if self.state[index] & EXIT != 0 {
                for (i, e) in exits.iter().enumerate() {
                    if exit_cells[i] == Some(index) {
                        let key = heap_key(g_here + e.cost, (cells + i) as u32);
                        self.heap.push(Reverse(key));
                    }
                }
            }
            // Straight neighbours first: their passability gates diagonals.
            let mut open_side = [false; 4];
            for (k, &(dx, dy, offset, length)) in moves.iter().enumerate() {
                let nx = x + dx;
                let ny = y + dy;
                if nx < 0 || ny < 0 || nx >= width as i32 || ny >= height as i32 {
                    continue;
                }
                if k >= 4 {
                    // No corner cutting: both orthogonal neighbours must be free.
                    let side_x = if dx > 0 { 0 } else { 1 };
                    let side_y = if dy > 0 { 2 } else { 3 };
                    if !(open_side[side_x] && open_side[side_y]) {
                        continue;
                    }
                }
                let next = (index as isize + offset) as usize;
                let factor = factors[usize::from(data[next])];
                if factor == BLOCKED {
                    continue;
                }
                if k < 4 {
                    open_side[k] = true;
                }
                if self.state[next] & CLOSED != 0 {
                    continue;
                }
                let tentative = g_here + length * factor;
                if self.state[next] & SEEN == 0 || tentative < self.g[next] {
                    self.state[next] = (self.state[next] & EXIT) | SEEN | k as u8;
                    self.g[next] = tentative;
                    self.heap.push(Reverse(heap_key(
                        tentative + heuristic(nx, ny),
                        next as u32,
                    )));
                }
            }
        }

        let (true, Some(end_index)) = (found, end_index) else {
            return Err(RoboticsError::PlanningError(format!(
                "no path found after {expanded} expansions"
            )));
        };

        let mut cells_on_path = vec![end_index];
        let mut cursor = end_index;
        while cursor != start_index {
            let (_, _, offset, _) = moves[usize::from(self.state[cursor] & MOVE)];
            cursor = (cursor as isize - offset) as usize;
            cells_on_path.push(cursor);
        }
        cells_on_path.reverse();
        let stats = CostmapPlannerStats {
            expanded,
            path_cost: f64::from(self.g[end_index]) * costmap.resolution(),
        };
        // Cell-centre coordinates in cells.
        let grid: Vec<(f64, f64)> = cells_on_path
            .iter()
            .map(|&i| ((i % width) as f64 + 0.5, (i / width) as f64 + 0.5))
            .collect();
        let grid = if self.config.smooth_path {
            resample(&shortcut(costmap, &factors, &grid))
        } else {
            grid
        };
        let resolution = costmap.resolution();
        let points = grid
            .into_iter()
            .map(|(cx, cy)| {
                Point2D::new(
                    costmap.origin_x() + cx * resolution,
                    costmap.origin_y() + cy * resolution,
                )
            })
            .collect();
        Ok((Path2D::from_points(points), stats, exit))
    }
}

/// Step-cost factor of every cost value, [`BLOCKED`] if not traversable.
pub(super) fn factor_table(config: &CostmapPlannerConfig) -> [f32; 256] {
    let mut table = [BLOCKED; 256];
    for (cost, factor) in table.iter_mut().enumerate() {
        let mut cost = cost as u8;
        if cost == NO_INFORMATION {
            if !config.allow_unknown {
                continue;
            }
            cost = config.unknown_cost;
        }
        if cost < INSCRIBED_INFLATED_OBSTACLE {
            let band = f64::from(MAX_NON_OBSTACLE.saturating_sub(config.tight_cost).max(1));
            let over = f64::from(cost.saturating_sub(config.tight_cost));
            let tight = config.tight_penalty * (over / band).min(1.0);
            *factor =
                (1.0 + tight + config.cost_penalty * f64::from(cost) / f64::from(MAX_NON_OBSTACLE))
                    as f32;
        }
    }
    table
}

pub(super) fn nearest_traversable(
    costmap: &Costmap2D,
    factors: &[f32; 256],
    cell: (usize, usize),
    tolerance: f64,
) -> Option<(usize, usize)> {
    if factors[usize::from(costmap.cost(cell.0, cell.1))].is_finite() {
        return Some(cell);
    }
    let radius = (tolerance / costmap.resolution()).floor() as i64;
    let mut best: Option<((usize, usize), i64)> = None;
    for dy in -radius..=radius {
        for dx in -radius..=radius {
            let d2 = dx * dx + dy * dy;
            if d2 > radius * radius {
                continue;
            }
            let x = cell.0 as i64 + dx;
            let y = cell.1 as i64 + dy;
            if x < 0 || y < 0 || x >= costmap.width() as i64 || y >= costmap.height() as i64 {
                continue;
            }
            let candidate = (x as usize, y as usize);
            if factors[usize::from(costmap.cost(candidate.0, candidate.1))].is_finite()
                && best.map_or(true, |(_, bd)| d2 < bd)
            {
                best = Some((candidate, d2));
            }
        }
    }
    best.map(|(c, _)| c)
}

/// Samples per cell when integrating cost along a segment.
const SAMPLES_PER_CELL: f64 = 4.0;

/// Cost integral and highest cost value along the segment `a`-`b` (cell
/// coordinates), or `None` if it touches a blocked cell. The first point
/// is excluded so consecutive segments do not count it twice.
fn segment_cost(
    costmap: &Costmap2D,
    factors: &[f32; 256],
    a: (f64, f64),
    b: (f64, f64),
) -> Option<(f64, u8)> {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let length = dx.hypot(dy);
    let steps = (length * SAMPLES_PER_CELL).ceil().max(1.0) as usize;
    let h = length / steps as f64;
    let (w, ht) = (costmap.width() as f64, costmap.height() as f64);
    let mut total = 0.0;
    let mut highest = 0u8;
    for k in 1..=steps {
        let t = k as f64 / steps as f64;
        let (x, y) = (a.0 + t * dx, a.1 + t * dy);
        if x < 0.0 || y < 0.0 || x >= w || y >= ht {
            return None;
        }
        let cost = costmap.cost(x as usize, y as usize);
        let factor = factors[usize::from(cost)];
        if factor == BLOCKED {
            return None;
        }
        total += h * f64::from(factor);
        highest = highest.max(cost);
    }
    Some((total, highest))
}

/// Greedy any-angle shortcutting of a grid path (cell coordinates). From
/// each anchor it reaches as far ahead as a straight segment can go
/// without costing more than the path it replaces or passing a higher
/// cost value than that stretch of path does.
fn shortcut(costmap: &Costmap2D, factors: &[f32; 256], path: &[(f64, f64)]) -> Vec<(f64, f64)> {
    if path.len() < 3 {
        return path.to_vec();
    }
    // Prefix cost and running maximum cost along the grid path.
    let mut cumulative = vec![0.0; path.len()];
    let mut peak = vec![0u8; path.len()];
    for k in 1..path.len() {
        let (cost, highest) = segment_cost(costmap, factors, path[k - 1], path[k])
            .expect("grid path cells are traversable");
        cumulative[k] = cumulative[k - 1] + cost;
        peak[k] = highest;
    }
    // Consecutive failures tolerated before giving up on a longer reach:
    // the acceptance test is not monotonic in the reach.
    const PATIENCE: usize = 12;
    let mut out = vec![path[0]];
    let mut anchor = 0;
    while anchor < path.len() - 1 {
        let mut best = anchor + 1;
        let mut stretch_peak = peak[anchor + 1];
        let mut misses = 0;
        let mut j = anchor + 2;
        while j < path.len() && misses < PATIENCE {
            stretch_peak = stretch_peak.max(peak[j]);
            match segment_cost(costmap, factors, path[anchor], path[j]) {
                Some((cost, highest))
                    if highest <= stretch_peak
                        && cost <= cumulative[j] - cumulative[anchor] + 1e-9 =>
                {
                    best = j;
                    misses = 0;
                }
                Some(_) => misses += 1,
                None => misses += 1,
            }
            j += 1;
        }
        out.push(path[best]);
        anchor = best;
    }
    out
}

/// Resample a polyline (cell coordinates) so consecutive points are at
/// most one cell apart, keeping every vertex.
fn resample(path: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out = Vec::with_capacity(path.len() * 4);
    if let Some(&first) = path.first() {
        out.push(first);
    }
    for pair in path.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let n = (b.0 - a.0).hypot(b.1 - a.1).ceil().max(1.0) as usize;
        for k in 1..=n {
            let t = k as f64 / n as f64;
            out.push((a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1)));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::costmap::costmap_2d::{FREE_SPACE, LETHAL_OBSTACLE};
    use crate::costmap::inflation::{InflationLayer, InflationLayerConfig};
    use crate::costmap::layers::{LayeredCostmap, StaticLayer};
    use rust_robotics_core::Pose2D;

    fn wall_map(gap_y: std::ops::Range<usize>) -> Costmap2D {
        let mut map = Costmap2D::new(40, 40, 0.1, 0.0, 0.0, FREE_SPACE).unwrap();
        for y in 0..40 {
            if !gap_y.contains(&y) {
                map.set_cost(20, y, LETHAL_OBSTACLE);
            }
        }
        map
    }

    fn path_is_traversable(map: &Costmap2D, path: &Path2D) -> bool {
        path.points
            .iter()
            .all(|p| map.cost_at_world(p.x, p.y).unwrap() < INSCRIBED_INFLATED_OBSTACLE)
    }

    #[test]
    fn finds_straight_path_on_empty_map() {
        let map = Costmap2D::new(30, 30, 0.1, 0.0, 0.0, FREE_SPACE).unwrap();
        let mut planner = CostmapPlanner::new(CostmapPlannerConfig::default()).unwrap();
        let (path, stats) = planner
            .plan_with_stats(&map, Point2D::new(0.05, 0.05), Point2D::new(2.95, 0.05))
            .unwrap();
        assert_eq!(path.len(), 30);
        assert!((stats.path_cost - 2.9).abs() < 1e-9);
        // An admissible, consistent heuristic on an empty map expands only the line.
        assert_eq!(stats.expanded, 30);
    }

    #[test]
    fn goes_through_gap_in_wall() {
        let map = wall_map(30..34);
        let mut planner = CostmapPlanner::new(CostmapPlannerConfig::default()).unwrap();
        let path = planner
            .plan(&map, Point2D::new(0.55, 0.55), Point2D::new(3.55, 0.55))
            .unwrap();
        assert!(path_is_traversable(&map, &path));
        assert!(path
            .points
            .iter()
            .any(|p| (p.x - 2.05).abs() < 0.06 && p.y > 3.0 && p.y < 3.4));
    }

    #[test]
    fn reports_blocked_goal_and_start() {
        let map = wall_map(0..0);
        let mut planner = CostmapPlanner::new(CostmapPlannerConfig::default()).unwrap();
        assert!(planner
            .plan(&map, Point2D::new(0.55, 0.55), Point2D::new(3.55, 0.55))
            .is_err());
        // The wall is one cell thick, so a start in it is moved out of it
        // unless that is turned off.
        let start = Point2D::new(2.05, 0.55);
        let path = planner.plan(&map, start, Point2D::new(0.55, 0.55)).unwrap();
        assert!(path_is_traversable(&map, &path));
        let mut strict = CostmapPlanner::new(CostmapPlannerConfig {
            start_tolerance: 0.0,
            ..CostmapPlannerConfig::default()
        })
        .unwrap();
        assert!(strict.plan(&map, start, Point2D::new(0.55, 0.55)).is_err());
        assert!(planner
            .plan(&map, Point2D::new(-1.0, 0.55), Point2D::new(0.55, 0.55))
            .is_err());
    }

    #[test]
    fn goal_tolerance_snaps_to_free_cell() {
        let map = wall_map(0..0);
        let mut planner = CostmapPlanner::new(CostmapPlannerConfig::default()).unwrap();
        let path = planner
            .plan(&map, Point2D::new(0.55, 0.55), Point2D::new(2.05, 0.55))
            .unwrap();
        let end = path.points.last().unwrap();
        assert!((end.x - 1.95).abs() < 1e-9);
    }

    #[test]
    fn unknown_space_policy() {
        let mut map = Costmap2D::new(20, 3, 0.1, 0.0, 0.0, FREE_SPACE).unwrap();
        for y in 0..3 {
            map.set_cost(10, y, NO_INFORMATION);
        }
        let start = Point2D::new(0.05, 0.15);
        let goal = Point2D::new(1.95, 0.15);
        let mut allow = CostmapPlanner::new(CostmapPlannerConfig::default()).unwrap();
        assert!(allow.plan(&map, start, goal).is_ok());
        let mut deny = CostmapPlanner::new(CostmapPlannerConfig {
            allow_unknown: false,
            ..CostmapPlannerConfig::default()
        })
        .unwrap();
        assert!(deny.plan(&map, start, goal).is_err());
    }

    #[test]
    fn cost_penalty_keeps_path_off_obstacles() {
        // A corridor with an obstacle near its lower wall: the cost-aware
        // path stays farther from it than a pure shortest path.
        let master = Costmap2D::new(60, 30, 0.05, 0.0, 0.0, FREE_SPACE).unwrap();
        let mut points = Vec::new();
        for x in 0..60 {
            points.push(Point2D::new(x as f64 * 0.05 + 0.025, 0.025));
            points.push(Point2D::new(x as f64 * 0.05 + 0.025, 1.475));
        }
        for y in 0..10 {
            points.push(Point2D::new(1.525, y as f64 * 0.05 + 0.025));
        }
        let static_layer = StaticLayer::from_obstacle_points(&master, &points);
        let mut costmap = LayeredCostmap::new(master);
        costmap.add_layer(static_layer).unwrap();
        costmap
            .add_layer(
                InflationLayer::new(InflationLayerConfig {
                    inflation_radius: 0.6,
                    cost_scaling_factor: 3.0,
                    inscribed_radius: 0.1,
                    inflate_unknown: false,
                })
                .unwrap(),
            )
            .unwrap();
        costmap.update_map(Pose2D::origin());
        let map = costmap.costmap();

        let start = Point2D::new(0.3, 0.6);
        let goal = Point2D::new(2.7, 0.6);
        let max_cost = |path: &Path2D| {
            path.points
                .iter()
                .map(|p| map.cost_at_world(p.x, p.y).unwrap())
                .max()
                .unwrap()
        };
        let mut shortest = CostmapPlanner::new(CostmapPlannerConfig {
            cost_penalty: 0.0,
            ..CostmapPlannerConfig::default()
        })
        .unwrap();
        let mut aware = CostmapPlanner::new(CostmapPlannerConfig {
            cost_penalty: 10.0,
            ..CostmapPlannerConfig::default()
        })
        .unwrap();
        let short_path = shortest.plan(map, start, goal).unwrap();
        let aware_path = aware.plan(map, start, goal).unwrap();
        assert!(path_is_traversable(map, &aware_path));
        assert!(max_cost(&aware_path) < max_cost(&short_path));
        assert!(aware_path.total_length() >= short_path.total_length());
    }

    #[test]
    fn tight_penalty_prefers_a_longer_way_with_room() {
        // A wall with a gap that barely fits on the straight way and a wide
        // one further up.
        let mut map = Costmap2D::new(40, 60, 0.05, 0.0, 0.0, FREE_SPACE).unwrap();
        for y in 0..60 {
            if !(40..50).contains(&y) {
                map.set_cost(20, y, LETHAL_OBSTACLE);
            }
        }
        map.set_cost(20, 10, 230);
        let highest = |tight_penalty: f64| {
            let mut planner = CostmapPlanner::new(CostmapPlannerConfig {
                tight_penalty,
                tight_cost: 200,
                ..CostmapPlannerConfig::default()
            })
            .unwrap();
            let (start, goal) = (Point2D::new(0.5, 0.525), Point2D::new(1.5, 0.525));
            let path = planner.plan(&map, start, goal).unwrap();
            path.points.iter().map(|p| p.y).fold(0.0, f64::max)
        };
        assert!(highest(0.0) < 1.0);
        assert!(highest(100.0) > 2.0);
    }

    #[test]
    fn diagonal_moves_do_not_cut_corners() {
        let mut map = Costmap2D::new(3, 3, 1.0, 0.0, 0.0, FREE_SPACE).unwrap();
        map.set_cost(1, 0, LETHAL_OBSTACLE);
        map.set_cost(0, 1, LETHAL_OBSTACLE);
        let mut planner = CostmapPlanner::new(CostmapPlannerConfig {
            tolerance: 0.0,
            ..CostmapPlannerConfig::default()
        })
        .unwrap();
        assert!(planner
            .plan(&map, Point2D::new(0.5, 0.5), Point2D::new(2.5, 2.5))
            .is_err());
    }

    #[test]
    fn smoothing_shortens_without_raising_cost_or_touching_obstacles() {
        let mut map = Costmap2D::new(80, 80, 0.05, 0.0, 0.0, FREE_SPACE).unwrap();
        // An L-shaped obstacle with an inflated rim.
        for y in 20..60 {
            for x in 38..42 {
                map.set_cost(x, y, LETHAL_OBSTACLE);
            }
        }
        for x in 20..42 {
            for y in 56..60 {
                map.set_cost(x, y, LETHAL_OBSTACLE);
            }
        }
        for y in 15..65 {
            for x in 15..47 {
                if map.cost(x, y) == FREE_SPACE {
                    map.set_cost(x, y, 120);
                }
            }
        }
        let start = Point2D::new(0.5, 3.5);
        let goal = Point2D::new(3.6, 0.4);
        let mut raw = CostmapPlanner::new(CostmapPlannerConfig {
            smooth_path: false,
            ..CostmapPlannerConfig::default()
        })
        .unwrap();
        let mut smooth = CostmapPlanner::new(CostmapPlannerConfig::default()).unwrap();
        let raw_path = raw.plan(&map, start, goal).unwrap();
        let smooth_path = smooth.plan(&map, start, goal).unwrap();
        assert!(smooth_path.total_length() < raw_path.total_length() - 0.1);
        let peak = |path: &Path2D| {
            let mut peak = 0;
            for pair in path.points.windows(2) {
                for k in 0..=20 {
                    let t = k as f64 / 20.0;
                    let x = pair[0].x + t * (pair[1].x - pair[0].x);
                    let y = pair[0].y + t * (pair[1].y - pair[0].y);
                    peak = peak.max(map.cost_at_world(x, y).unwrap());
                }
            }
            peak
        };
        assert!(peak(&smooth_path) < INSCRIBED_INFLATED_OBSTACLE);
        assert!(peak(&smooth_path) <= peak(&raw_path));
        let first = smooth_path.points.first().unwrap();
        let last = smooth_path.points.last().unwrap();
        assert!((first.x - 0.525).abs() < 1e-9 && (first.y - 3.525).abs() < 1e-9);
        assert!((last.x - 3.625).abs() < 1e-9 && (last.y - 0.425).abs() < 1e-9);
        for pair in smooth_path.points.windows(2) {
            assert!(pair[0].distance(&pair[1]) <= 0.05 + 1e-9);
        }
    }

    #[test]
    fn repeated_plans_reuse_buffers_and_agree() {
        let map = wall_map(30..34);
        let mut planner = CostmapPlanner::new(CostmapPlannerConfig::default()).unwrap();
        let a = planner
            .plan(&map, Point2D::new(0.55, 0.55), Point2D::new(3.55, 0.55))
            .unwrap();
        let _ = planner.plan(&map, Point2D::new(3.55, 3.55), Point2D::new(0.55, 3.85));
        let b = planner
            .plan(&map, Point2D::new(0.55, 0.55), Point2D::new(3.55, 0.55))
            .unwrap();
        assert_eq!(a.points, b.points);
    }
}
