// Grid map for path planning algorithms
//
// Provides occupancy grid representation and utility functions
// for grid-based path planning algorithms like A*, Dijkstra, D* Lite.

use rust_robotics_core::{Obstacles, RoboticsError, RoboticsResult};

/// Node for grid-based path search
#[derive(Debug, Clone)]
pub struct Node {
    pub x: i32,
    pub y: i32,
    pub cost: f64,
    pub parent_index: Option<usize>,
}

impl Node {
    pub fn new(x: i32, y: i32, cost: f64, parent_index: Option<usize>) -> Self {
        Node {
            x,
            y,
            cost,
            parent_index,
        }
    }
}

/// 8-connected motion model (dx, dy, cost)
pub fn get_motion_model_8() -> Vec<(i32, i32, f64)> {
    vec![
        (1, 0, 1.0),
        (0, 1, 1.0),
        (-1, 0, 1.0),
        (0, -1, 1.0),
        (-1, -1, std::f64::consts::SQRT_2),
        (-1, 1, std::f64::consts::SQRT_2),
        (1, -1, std::f64::consts::SQRT_2),
        (1, 1, std::f64::consts::SQRT_2),
    ]
}

/// 4-connected motion model (dx, dy, cost)
pub fn get_motion_model_4() -> Vec<(i32, i32, f64)> {
    vec![(1, 0, 1.0), (0, 1, 1.0), (-1, 0, 1.0), (0, -1, 1.0)]
}

/// Occupancy grid map for path planning
#[derive(Debug, Clone)]
pub struct GridMap {
    pub resolution: f64,
    pub robot_radius: f64,
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
    pub x_width: i32,
    pub y_width: i32,
    pub obstacle_map: Vec<Vec<bool>>,
}

/// Set of visited grid cells stored as a flat bitmap over the map.
///
/// Replaces hashed closed sets in the grid searches: membership is a direct
/// index instead of a hash lookup. Callers must pass in-bounds cells, which
/// holds for any cell that passed [`GridMap::is_valid`].
#[derive(Debug, Clone)]
pub(crate) struct CellSet {
    width: usize,
    height: usize,
    cells: Vec<bool>,
}

impl CellSet {
    pub(crate) fn new(grid_map: &GridMap) -> Self {
        let width = grid_map.x_width.max(0) as usize;
        let height = grid_map.y_width.max(0) as usize;
        Self {
            width,
            height,
            cells: vec![false; width * height],
        }
    }

    #[inline]
    fn offset(&self, x: i32, y: i32) -> usize {
        debug_assert!(
            x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height,
            "cell ({x}, {y}) outside {}x{} grid",
            self.width,
            self.height
        );
        y as usize * self.width + x as usize
    }

    #[inline]
    pub(crate) fn contains(&self, x: i32, y: i32) -> bool {
        self.cells[self.offset(x, y)]
    }

    #[inline]
    /// Marks the cell; returns `true` if it was not marked before.
    pub(crate) fn insert(&mut self, x: i32, y: i32) -> bool {
        let offset = self.offset(x, y);
        !std::mem::replace(&mut self.cells[offset], true)
    }

    #[inline]
    pub(crate) fn remove(&mut self, x: i32, y: i32) {
        let offset = self.offset(x, y);
        self.cells[offset] = false;
    }
}

/// Per-cell values stored densely over the grid, with `empty` for unset cells.
///
/// The value-carrying counterpart of [`CellSet`] (g-costs, node indices).
/// Same contract: callers must pass in-bounds cells.
#[derive(Debug, Clone)]
pub(crate) struct CellMap<T: Copy> {
    width: usize,
    height: usize,
    cells: Vec<T>,
}

impl<T: Copy> CellMap<T> {
    pub(crate) fn new(grid_map: &GridMap, empty: T) -> Self {
        let width = grid_map.x_width.max(0) as usize;
        let height = grid_map.y_width.max(0) as usize;
        Self {
            width,
            height,
            cells: vec![empty; width * height],
        }
    }

    #[inline]
    fn offset(&self, x: i32, y: i32) -> usize {
        debug_assert!(
            x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height,
            "cell ({x}, {y}) outside {}x{} grid",
            self.width,
            self.height
        );
        y as usize * self.width + x as usize
    }

    #[inline]
    pub(crate) fn get(&self, x: i32, y: i32) -> T {
        self.cells[self.offset(x, y)]
    }

    #[inline]
    pub(crate) fn set(&mut self, x: i32, y: i32, value: T) {
        let offset = self.offset(x, y);
        self.cells[offset] = value;
    }
}

impl GridMap {
    /// Create a new grid map from obstacle points
    pub fn new(ox: &[f64], oy: &[f64], resolution: f64, robot_radius: f64) -> Self {
        Self::try_new(ox, oy, resolution, robot_radius).expect(
            "invalid grid map input: obstacle list must be non-empty, finite, and match lengths; resolution must be > 0; robot_radius must be >= 0",
        )
    }

    /// Create a validated grid map from obstacle points
    pub fn try_new(
        ox: &[f64],
        oy: &[f64],
        resolution: f64,
        robot_radius: f64,
    ) -> RoboticsResult<Self> {
        Self::validate_inputs(ox, oy, resolution, robot_radius)?;

        let min_x = ox.iter().fold(f64::INFINITY, |a, &b| a.min(b)).round();
        let min_y = oy.iter().fold(f64::INFINITY, |a, &b| a.min(b)).round();
        let max_x = ox.iter().fold(f64::NEG_INFINITY, |a, &b| a.max(b)).round();
        let max_y = oy.iter().fold(f64::NEG_INFINITY, |a, &b| a.max(b)).round();

        let x_width = ((max_x - min_x) / resolution).round() as i32;
        let y_width = ((max_y - min_y) / resolution).round() as i32;

        if x_width <= 0 || y_width <= 0 {
            return Err(RoboticsError::InvalidParameter(
                "obstacles must span a non-zero 2D area at the requested resolution".to_string(),
            ));
        }

        // Initialize obstacle map
        let mut obstacle_map = vec![vec![false; y_width as usize]; x_width as usize];

        // Generate obstacle map with robot radius inflation. Each obstacle only
        // marks the cells in its bounding box (one extra cell of margin so float
        // rounding at the box edge cannot drop a cell); the distance test is the
        // same as checking every cell against every obstacle, at a fraction of
        // the cost for large maps.
        let reach = (robot_radius / resolution).ceil() as i32 + 1;
        for (&iox, &ioy) in ox.iter().zip(oy.iter()) {
            let cx = ((iox - min_x) / resolution).round() as i32;
            let cy = ((ioy - min_y) / resolution).round() as i32;
            for ix in (cx - reach).max(0)..=(cx + reach).min(x_width - 1) {
                let x = Self::calc_grid_position_static(ix, min_x, resolution);
                for iy in (cy - reach).max(0)..=(cy + reach).min(y_width - 1) {
                    if obstacle_map[ix as usize][iy as usize] {
                        continue;
                    }
                    let y = Self::calc_grid_position_static(iy, min_y, resolution);
                    let d = ((iox - x).powi(2) + (ioy - y).powi(2)).sqrt();
                    if d <= robot_radius {
                        obstacle_map[ix as usize][iy as usize] = true;
                    }
                }
            }
        }

        Ok(GridMap {
            resolution,
            robot_radius,
            min_x,
            min_y,
            max_x,
            max_y,
            x_width,
            y_width,
            obstacle_map,
        })
    }

    /// Create a validated grid map from obstacle points
    pub fn from_obstacles(
        obstacles: &Obstacles,
        resolution: f64,
        robot_radius: f64,
    ) -> RoboticsResult<Self> {
        let ox = obstacles.x_coords();
        let oy = obstacles.y_coords();
        Self::try_new(&ox, &oy, resolution, robot_radius)
    }

    /// Convert world position to grid index (uses min_x as reference)
    pub fn calc_xy_index(&self, position: f64) -> i32 {
        ((position - self.min_x) / self.resolution).round() as i32
    }

    /// Convert world x position to grid index
    pub fn calc_x_index(&self, x: f64) -> i32 {
        ((x - self.min_x) / self.resolution).round() as i32
    }

    /// Convert world y position to grid index
    pub fn calc_y_index(&self, y: f64) -> i32 {
        ((y - self.min_y) / self.resolution).round() as i32
    }

    /// Convert grid index to world position
    pub fn calc_grid_position(&self, index: i32) -> f64 {
        index as f64 * self.resolution + self.min_x
    }

    /// Convert grid x index to world x position
    pub fn calc_x_position(&self, ix: i32) -> f64 {
        ix as f64 * self.resolution + self.min_x
    }

    /// Convert grid y index to world y position
    pub fn calc_y_position(&self, iy: i32) -> f64 {
        iy as f64 * self.resolution + self.min_y
    }

    fn calc_grid_position_static(index: i32, min_position: f64, resolution: f64) -> f64 {
        index as f64 * resolution + min_position
    }

    /// Calculate unique grid index for a node
    pub fn calc_grid_index(&self, node: &Node) -> i32 {
        (node.y - self.min_y as i32) * self.x_width + (node.x - self.min_x as i32)
    }

    /// Calculate unique grid index from grid coordinates
    pub fn calc_index(&self, x: i32, y: i32) -> i32 {
        (y - self.min_y as i32) * self.x_width + (x - self.min_x as i32)
    }

    /// Verify if a node is valid (within bounds and not in obstacle)
    pub fn verify_node(&self, node: &Node) -> bool {
        self.is_valid(node.x, node.y)
    }

    /// Check if grid coordinates are valid
    pub fn is_valid(&self, x: i32, y: i32) -> bool {
        let px = self.calc_x_position(x);
        let py = self.calc_y_position(y);

        if px < self.min_x || py < self.min_y || px >= self.max_x || py >= self.max_y {
            return false;
        }

        // Check bounds for obstacle map access
        if x < 0 || x >= self.x_width || y < 0 || y >= self.y_width {
            return false;
        }

        // Collision check
        !self.obstacle_map[x as usize][y as usize]
    }

    /// Check whether a single adjacent step is valid.
    ///
    /// Diagonal steps are rejected when either orthogonal side cell is
    /// blocked, matching no-corner-cutting grid semantics.
    pub fn is_valid_step(&self, from_x: i32, from_y: i32, to_x: i32, to_y: i32) -> bool {
        if !self.is_valid(from_x, from_y) || !self.is_valid(to_x, to_y) {
            return false;
        }

        let dx = to_x - from_x;
        let dy = to_y - from_y;

        if dx.abs() > 1 || dy.abs() > 1 || (dx == 0 && dy == 0) {
            return false;
        }

        if dx != 0 && dy != 0 {
            self.is_valid(from_x + dx, from_y) && self.is_valid(from_x, from_y + dy)
        } else {
            true
        }
    }

    /// Check whether an adjacent `(dx, dy)` move is valid from the given cell.
    pub fn is_valid_offset(&self, x: i32, y: i32, dx: i32, dy: i32) -> bool {
        self.is_valid_step(x, y, x + dx, y + dy)
    }

    fn validate_inputs(
        ox: &[f64],
        oy: &[f64],
        resolution: f64,
        robot_radius: f64,
    ) -> RoboticsResult<()> {
        if ox.len() != oy.len() {
            return Err(RoboticsError::InvalidParameter(format!(
                "obstacle x/y coordinates must have matching lengths, got {} and {}",
                ox.len(),
                oy.len()
            )));
        }
        if ox.is_empty() {
            return Err(RoboticsError::InvalidParameter(
                "grid planners require at least one obstacle point".to_string(),
            ));
        }
        if !resolution.is_finite() || resolution <= 0.0 {
            return Err(RoboticsError::InvalidParameter(format!(
                "resolution must be positive and finite, got {}",
                resolution
            )));
        }
        if !robot_radius.is_finite() || robot_radius < 0.0 {
            return Err(RoboticsError::InvalidParameter(format!(
                "robot_radius must be non-negative and finite, got {}",
                robot_radius
            )));
        }
        if ox.iter().chain(oy.iter()).any(|value| !value.is_finite()) {
            return Err(RoboticsError::InvalidParameter(
                "obstacle coordinates must be finite".to_string(),
            ));
        }

        Ok(())
    }
}

// Alias for backward compatibility
pub type SearchNode = Node;

#[cfg(test)]
mod tests {
    use super::*;
    use rust_robotics_core::Point2D;

    fn create_obstacles() -> Obstacles {
        Obstacles::from_points(vec![
            Point2D::new(0.0, 0.0),
            Point2D::new(10.0, 0.0),
            Point2D::new(0.0, 10.0),
            Point2D::new(10.0, 10.0),
        ])
    }

    #[test]
    fn test_try_new_rejects_empty_obstacles() {
        let err = GridMap::try_new(&[], &[], 1.0, 0.5).unwrap_err();
        assert!(matches!(err, RoboticsError::InvalidParameter(_)));
    }

    #[test]
    fn test_try_new_rejects_invalid_resolution() {
        let obstacles = create_obstacles();
        let ox = obstacles.x_coords();
        let oy = obstacles.y_coords();

        let err = GridMap::try_new(&ox, &oy, 0.0, 0.5).unwrap_err();
        assert!(matches!(err, RoboticsError::InvalidParameter(_)));
    }

    #[test]
    fn test_cell_set_marks_individual_cells() {
        let ox = [0.0, 6.0, 6.0, 0.0];
        let oy = [0.0, 0.0, 4.0, 4.0];
        let grid_map = GridMap::new(&ox, &oy, 1.0, 0.0);
        let mut cells = CellSet::new(&grid_map);
        assert!(!cells.contains(2, 3));
        cells.insert(2, 3);
        assert!(cells.contains(2, 3));
        // Transposed and neighbouring cells stay unmarked.
        assert!(!cells.contains(3, 2));
        assert!(!cells.contains(1, 3));
        cells.insert(grid_map.x_width - 1, grid_map.y_width - 1);
        assert!(cells.contains(grid_map.x_width - 1, grid_map.y_width - 1));
        // `insert` reports whether the cell was newly marked; `remove` clears it.
        assert!(!cells.insert(2, 3));
        cells.remove(2, 3);
        assert!(!cells.contains(2, 3));
        assert!(cells.insert(2, 3));
    }

    #[test]
    fn test_cell_map_stores_per_cell_values() {
        let ox = [0.0, 6.0, 6.0, 0.0];
        let oy = [0.0, 0.0, 4.0, 4.0];
        let grid_map = GridMap::new(&ox, &oy, 1.0, 0.0);
        let mut g = CellMap::new(&grid_map, f64::INFINITY);
        assert_eq!(g.get(2, 3), f64::INFINITY);
        g.set(2, 3, 1.5);
        assert_eq!(g.get(2, 3), 1.5);
        assert_eq!(g.get(3, 2), f64::INFINITY);

        let mut closed: CellMap<Option<usize>> = CellMap::new(&grid_map, None);
        let (mx, my) = (grid_map.x_width - 1, grid_map.y_width - 1);
        closed.set(mx, my, Some(7));
        assert_eq!(closed.get(mx, my), Some(7));
        closed.set(mx, my, None);
        assert_eq!(closed.get(mx, my), None);
    }

    #[test]
    fn test_from_obstacles_builds_valid_map() {
        let obstacles = create_obstacles();
        let grid_map = GridMap::from_obstacles(&obstacles, 1.0, 0.5).unwrap();

        assert_eq!(grid_map.min_x, 0.0);
        assert_eq!(grid_map.min_y, 0.0);
        assert_eq!(grid_map.x_width, 10);
        assert_eq!(grid_map.y_width, 10);
    }

    #[test]
    fn test_is_valid_step_blocks_corner_cutting() {
        let open_obstacles = Obstacles::from_points(vec![
            Point2D::new(0.0, 0.0),
            Point2D::new(1.0, 0.0),
            Point2D::new(2.0, 0.0),
            Point2D::new(3.0, 0.0),
            Point2D::new(0.0, 1.0),
            Point2D::new(3.0, 1.0),
            Point2D::new(0.0, 2.0),
            Point2D::new(3.0, 2.0),
            Point2D::new(0.0, 3.0),
            Point2D::new(1.0, 3.0),
            Point2D::new(2.0, 3.0),
            Point2D::new(3.0, 3.0),
        ]);
        let open_grid_map = GridMap::from_obstacles(&open_obstacles, 1.0, 0.0).unwrap();

        assert!(open_grid_map.is_valid_step(1, 1, 2, 1));
        assert!(open_grid_map.is_valid_step(1, 1, 2, 2));

        let blocked_obstacles = Obstacles::from_points(vec![
            Point2D::new(0.0, 0.0),
            Point2D::new(1.0, 0.0),
            Point2D::new(2.0, 0.0),
            Point2D::new(3.0, 0.0),
            Point2D::new(0.0, 1.0),
            Point2D::new(3.0, 1.0),
            Point2D::new(0.0, 2.0),
            Point2D::new(3.0, 2.0),
            Point2D::new(0.0, 3.0),
            Point2D::new(1.0, 3.0),
            Point2D::new(2.0, 3.0),
            Point2D::new(3.0, 3.0),
            Point2D::new(1.0, 2.0),
            Point2D::new(2.0, 1.0),
        ]);
        let grid_map = GridMap::from_obstacles(&blocked_obstacles, 1.0, 0.0).unwrap();

        assert!(grid_map.is_valid(1, 1));
        assert!(grid_map.is_valid(2, 2));
        assert!(!grid_map.is_valid_step(1, 1, 2, 2));
    }

    #[test]
    fn inflation_matches_brute_force_check() {
        let ox = [0.0, 10.0, 3.3, 7.1, 5.0, 0.0, 10.0, 2.25];
        let oy = [0.0, 0.0, 4.4, 2.9, 8.8, 10.0, 10.0, 6.75];
        for (resolution, robot_radius) in [(1.0, 0.5), (0.5, 1.2), (0.25, 0.8), (0.3, 0.0)] {
            let grid = GridMap::try_new(&ox, &oy, resolution, robot_radius).unwrap();
            for ix in 0..grid.x_width {
                let x = grid.calc_x_position(ix);
                for iy in 0..grid.y_width {
                    let y = grid.calc_y_position(iy);
                    let expected = ox.iter().zip(&oy).any(|(&px, &py)| {
                        ((px - x).powi(2) + (py - y).powi(2)).sqrt() <= robot_radius
                    });
                    assert_eq!(
                        grid.obstacle_map[ix as usize][iy as usize], expected,
                        "cell ({ix}, {iy}) at resolution {resolution}, radius {robot_radius}"
                    );
                }
            }
        }
    }
}
