use std::cmp::Reverse;
use std::collections::BinaryHeap;

use ordered_float::OrderedFloat;
use rust_robotics_core::{Path2D, Point2D, RoboticsError, RoboticsResult};

use super::costmap_2d::{Costmap2D, INSCRIBED_INFLATED_OBSTACLE, MAX_NON_OBSTACLE, NO_INFORMATION};

/// Parameters of [`CostmapPlanner`], named after Nav2's Smac 2D planner.
#[derive(Debug, Clone, PartialEq)]
pub struct CostmapPlannerConfig {
    /// Weight of the cell cost relative to distance. A step through a cell
    /// of cost `c` costs `length * (1 + cost_penalty * c / 252)`.
    pub cost_penalty: f64,
    /// Plan through [`NO_INFORMATION`] cells.
    pub allow_unknown: bool,
    /// Cost assigned to unknown cells when `allow_unknown` is set.
    pub unknown_cost: u8,
    /// Search at most this many expansions before giving up.
    pub max_iterations: usize,
    /// When the goal cell is blocked, accept the closest traversable cell
    /// within this distance of it \[m\]. Zero disables the fallback.
    pub tolerance: f64,
}

impl Default for CostmapPlannerConfig {
    fn default() -> Self {
        Self {
            cost_penalty: 2.0,
            allow_unknown: true,
            unknown_cost: MAX_NON_OBSTACLE,
            max_iterations: 1_000_000,
            tolerance: 0.125,
        }
    }
}

impl CostmapPlannerConfig {
    pub fn validate(&self) -> RoboticsResult<()> {
        if !(self.cost_penalty.is_finite() && self.cost_penalty >= 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "cost_penalty must be finite and non-negative".to_string(),
            ));
        }
        if !(self.tolerance.is_finite() && self.tolerance >= 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "tolerance must be finite and non-negative".to_string(),
            ));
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
    pub expanded: usize,
    pub path_cost: f64,
}

/// Cost-aware 8-connected A* over a [`Costmap2D`].
///
/// Cells at or above [`INSCRIBED_INFLATED_OBSTACLE`] are blocked; cheaper
/// cells are traversable but penalised by their cost, so paths keep away
/// from obstacles where the map allows it. Diagonal moves may not cut the
/// corner of a blocked cell. The octile-distance heuristic is admissible,
/// so the returned path is optimal for the step cost above.
#[derive(Debug, Clone)]
pub struct CostmapPlanner {
    config: CostmapPlannerConfig,
    g: Vec<f64>,
    parent: Vec<u32>,
    closed: Vec<bool>,
}

const NO_PARENT: u32 = u32::MAX;

impl CostmapPlanner {
    pub fn new(config: CostmapPlannerConfig) -> RoboticsResult<Self> {
        config.validate()?;
        Ok(Self {
            config,
            g: Vec::new(),
            parent: Vec::new(),
            closed: Vec::new(),
        })
    }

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

    /// Multiplier on step length for a cell, or `None` if blocked.
    #[inline]
    fn cell_factor(&self, cost: u8) -> Option<f64> {
        let cost = if cost == NO_INFORMATION {
            if !self.config.allow_unknown {
                return None;
            }
            self.config.unknown_cost
        } else {
            cost
        };
        if cost >= INSCRIBED_INFLATED_OBSTACLE {
            None
        } else {
            Some(1.0 + self.config.cost_penalty * f64::from(cost) / f64::from(MAX_NON_OBSTACLE))
        }
    }

    fn nearest_traversable(
        &self,
        costmap: &Costmap2D,
        cell: (usize, usize),
    ) -> Option<(usize, usize)> {
        if self.cell_factor(costmap.cost(cell.0, cell.1)).is_some() {
            return Some(cell);
        }
        let radius = (self.config.tolerance / costmap.resolution()).floor() as i64;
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
                if self
                    .cell_factor(costmap.cost(candidate.0, candidate.1))
                    .is_some()
                    && best.map_or(true, |(_, bd)| d2 < bd)
                {
                    best = Some((candidate, d2));
                }
            }
        }
        best.map(|(c, _)| c)
    }

    /// Plan and also report search counters.
    pub fn plan_with_stats(
        &mut self,
        costmap: &Costmap2D,
        start: Point2D,
        goal: Point2D,
    ) -> RoboticsResult<(Path2D, CostmapPlannerStats)> {
        let start_cell = costmap.world_to_map(start.x, start.y).ok_or_else(|| {
            RoboticsError::PlanningError("start is outside the costmap".to_string())
        })?;
        let goal_cell = costmap.world_to_map(goal.x, goal.y).ok_or_else(|| {
            RoboticsError::PlanningError("goal is outside the costmap".to_string())
        })?;
        if self
            .cell_factor(costmap.cost(start_cell.0, start_cell.1))
            .is_none()
        {
            return Err(RoboticsError::PlanningError(
                "start is in collision".to_string(),
            ));
        }
        let goal_cell = self
            .nearest_traversable(costmap, goal_cell)
            .ok_or_else(|| RoboticsError::PlanningError("goal is in collision".to_string()))?;

        let width = costmap.width();
        let height = costmap.height();
        let cells = width * height;
        if cells > NO_PARENT as usize {
            return Err(RoboticsError::PlanningError(
                "costmap too large for the planner".to_string(),
            ));
        }
        self.g.clear();
        self.g.resize(cells, f64::INFINITY);
        self.parent.clear();
        self.parent.resize(cells, NO_PARENT);
        self.closed.clear();
        self.closed.resize(cells, false);

        let data = costmap.data();
        let (gx, gy) = (goal_cell.0 as i64, goal_cell.1 as i64);
        let heuristic = |x: i64, y: i64| {
            let dx = (x - gx).abs() as f64;
            let dy = (y - gy).abs() as f64;
            let (lo, hi) = if dx < dy { (dx, dy) } else { (dy, dx) };
            hi + (std::f64::consts::SQRT_2 - 1.0) * lo
        };

        let start_index = start_cell.1 * width + start_cell.0;
        let goal_index = goal_cell.1 * width + goal_cell.0;
        self.g[start_index] = 0.0;
        let mut open = BinaryHeap::new();
        open.push(Reverse((
            OrderedFloat(heuristic(start_cell.0 as i64, start_cell.1 as i64)),
            start_index as u32,
        )));

        const MOVES: [(i64, i64, f64); 8] = [
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, std::f64::consts::SQRT_2),
            (1, -1, std::f64::consts::SQRT_2),
            (-1, 1, std::f64::consts::SQRT_2),
            (-1, -1, std::f64::consts::SQRT_2),
        ];

        let mut expanded = 0;
        let mut found = false;
        while let Some(Reverse((_, index))) = open.pop() {
            let index = index as usize;
            if self.closed[index] {
                continue;
            }
            self.closed[index] = true;
            expanded += 1;
            if index == goal_index {
                found = true;
                break;
            }
            if expanded > self.config.max_iterations {
                break;
            }
            let x = (index % width) as i64;
            let y = (index / width) as i64;
            let g_here = self.g[index];
            for &(dx, dy, length) in &MOVES {
                let nx = x + dx;
                let ny = y + dy;
                if nx < 0 || ny < 0 || nx >= width as i64 || ny >= height as i64 {
                    continue;
                }
                let next = ny as usize * width + nx as usize;
                if self.closed[next] {
                    continue;
                }
                let Some(factor) = self.cell_factor(data[next]) else {
                    continue;
                };
                if dx != 0 && dy != 0 {
                    let side_a = y as usize * width + nx as usize;
                    let side_b = ny as usize * width + x as usize;
                    if self.cell_factor(data[side_a]).is_none()
                        || self.cell_factor(data[side_b]).is_none()
                    {
                        continue;
                    }
                }
                let tentative = g_here + length * factor;
                if tentative < self.g[next] {
                    self.g[next] = tentative;
                    self.parent[next] = index as u32;
                    open.push(Reverse((
                        OrderedFloat(tentative + heuristic(nx, ny)),
                        next as u32,
                    )));
                }
            }
        }

        if !found {
            return Err(RoboticsError::PlanningError(format!(
                "no path found after {expanded} expansions"
            )));
        }

        let resolution = costmap.resolution();
        let mut cells_on_path = vec![goal_index];
        let mut cursor = goal_index;
        while self.parent[cursor] != NO_PARENT {
            cursor = self.parent[cursor] as usize;
            cells_on_path.push(cursor);
        }
        cells_on_path.reverse();
        let points = cells_on_path
            .into_iter()
            .map(|i| {
                let (wx, wy) = costmap.map_to_world(i % width, i / width);
                Point2D::new(wx, wy)
            })
            .collect();
        let stats = CostmapPlannerStats {
            expanded,
            path_cost: self.g[goal_index] * resolution,
        };
        Ok((Path2D::from_points(points), stats))
    }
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
            .any(|p| (p.x - 2.05).abs() < 1e-9 && p.y > 3.0 && p.y < 3.4));
    }

    #[test]
    fn reports_blocked_goal_and_start() {
        let map = wall_map(0..0);
        let mut planner = CostmapPlanner::new(CostmapPlannerConfig::default()).unwrap();
        assert!(planner
            .plan(&map, Point2D::new(0.55, 0.55), Point2D::new(3.55, 0.55))
            .is_err());
        assert!(planner
            .plan(&map, Point2D::new(2.05, 0.55), Point2D::new(0.55, 0.55))
            .is_err());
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
}
