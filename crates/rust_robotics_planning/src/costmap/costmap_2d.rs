use rust_robotics_core::{RoboticsError, RoboticsResult};

/// Cost of a cell far from any obstacle.
pub const FREE_SPACE: u8 = 0;
/// Highest cost that still lets the robot centre occupy the cell.
pub const MAX_NON_OBSTACLE: u8 = 252;
/// The robot footprint touches an obstacle when its centre is in this cell.
pub const INSCRIBED_INFLATED_OBSTACLE: u8 = 253;
/// The cell itself is occupied.
pub const LETHAL_OBSTACLE: u8 = 254;
/// Nothing is known about the cell.
pub const NO_INFORMATION: u8 = 255;

/// Rectangle of cells `[min_x, max_x) x [min_y, max_y)`.
///
/// An empty rectangle (`min >= max` on either axis) means "nothing to update".
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CellBounds {
    pub min_x: usize,
    pub min_y: usize,
    pub max_x: usize,
    pub max_y: usize,
}

impl CellBounds {
    /// Bounds that contain no cell.
    pub const fn empty() -> Self {
        Self {
            min_x: usize::MAX,
            min_y: usize::MAX,
            max_x: 0,
            max_y: 0,
        }
    }

    /// Bounds covering a whole `width x height` map.
    pub const fn full(width: usize, height: usize) -> Self {
        Self {
            min_x: 0,
            min_y: 0,
            max_x: width,
            max_y: height,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.min_x >= self.max_x || self.min_y >= self.max_y
    }

    /// Grow the bounds to contain cell `(x, y)`.
    pub fn include_cell(&mut self, x: usize, y: usize) {
        self.min_x = self.min_x.min(x);
        self.min_y = self.min_y.min(y);
        self.max_x = self.max_x.max(x + 1);
        self.max_y = self.max_y.max(y + 1);
    }

    /// Grow the bounds to contain `other`.
    pub fn union(&mut self, other: &CellBounds) {
        if other.is_empty() {
            return;
        }
        if self.is_empty() {
            *self = *other;
            return;
        }
        self.min_x = self.min_x.min(other.min_x);
        self.min_y = self.min_y.min(other.min_y);
        self.max_x = self.max_x.max(other.max_x);
        self.max_y = self.max_y.max(other.max_y);
    }

    /// Grow by `cells` on every side, clamped to a `width x height` map.
    pub fn dilated(&self, cells: usize, width: usize, height: usize) -> Self {
        if self.is_empty() {
            return *self;
        }
        Self {
            min_x: self.min_x.saturating_sub(cells),
            min_y: self.min_y.saturating_sub(cells),
            max_x: self.max_x.saturating_add(cells).min(width),
            max_y: self.max_y.saturating_add(cells).min(height),
        }
    }

    /// Clamp to a `width x height` map.
    pub fn clamped(&self, width: usize, height: usize) -> Self {
        Self {
            min_x: self.min_x.min(width),
            min_y: self.min_y.min(height),
            max_x: self.max_x.min(width),
            max_y: self.max_y.min(height),
        }
    }

    /// Number of cells inside the bounds.
    pub fn area(&self) -> usize {
        if self.is_empty() {
            0
        } else {
            (self.max_x - self.min_x) * (self.max_y - self.min_y)
        }
    }
}

impl Default for CellBounds {
    fn default() -> Self {
        Self::empty()
    }
}

/// Row-major grid of `u8` costs anchored at a world-frame origin.
///
/// Cell `(mx, my)` covers world `[origin_x + mx * res, origin_x + (mx + 1) * res)`
/// and the same for `y`, like a ROS `OccupancyGrid`.
#[derive(Debug, Clone, PartialEq)]
pub struct Costmap2D {
    width: usize,
    height: usize,
    resolution: f64,
    origin_x: f64,
    origin_y: f64,
    default_value: u8,
    data: Vec<u8>,
}

impl Costmap2D {
    /// Create a costmap filled with `default_value`.
    pub fn new(
        width: usize,
        height: usize,
        resolution: f64,
        origin_x: f64,
        origin_y: f64,
        default_value: u8,
    ) -> RoboticsResult<Self> {
        if width == 0 || height == 0 {
            return Err(RoboticsError::InvalidParameter(
                "costmap width and height must be positive".to_string(),
            ));
        }
        if !(resolution.is_finite() && resolution > 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "costmap resolution must be positive and finite".to_string(),
            ));
        }
        if !(origin_x.is_finite() && origin_y.is_finite()) {
            return Err(RoboticsError::InvalidParameter(
                "costmap origin must be finite".to_string(),
            ));
        }
        let cells = width.checked_mul(height).ok_or_else(|| {
            RoboticsError::InvalidParameter("costmap size overflows usize".to_string())
        })?;
        Ok(Self {
            width,
            height,
            resolution,
            origin_x,
            origin_y,
            default_value,
            data: vec![default_value; cells],
        })
    }

    /// An empty costmap with the same geometry and default value.
    pub fn same_geometry(&self) -> Self {
        Self {
            data: vec![self.default_value; self.data.len()],
            ..*self
        }
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    pub fn resolution(&self) -> f64 {
        self.resolution
    }

    pub fn origin_x(&self) -> f64 {
        self.origin_x
    }

    pub fn origin_y(&self) -> f64 {
        self.origin_y
    }

    pub fn default_value(&self) -> u8 {
        self.default_value
    }

    /// Row-major cost array (`index = my * width + mx`).
    pub fn data(&self) -> &[u8] {
        &self.data
    }

    pub fn data_mut(&mut self) -> &mut [u8] {
        &mut self.data
    }

    /// Whether two costmaps cover the same cells.
    pub fn same_geometry_as(&self, other: &Costmap2D) -> bool {
        self.width == other.width
            && self.height == other.height
            && self.resolution == other.resolution
            && self.origin_x == other.origin_x
            && self.origin_y == other.origin_y
    }

    #[inline]
    pub fn index(&self, mx: usize, my: usize) -> usize {
        my * self.width + mx
    }

    /// Cost of cell `(mx, my)`. Panics when out of bounds.
    #[inline]
    pub fn cost(&self, mx: usize, my: usize) -> u8 {
        self.data[self.index(mx, my)]
    }

    #[inline]
    pub fn set_cost(&mut self, mx: usize, my: usize, cost: u8) {
        let index = self.index(mx, my);
        self.data[index] = cost;
    }

    /// Cell containing world point `(wx, wy)`, or `None` outside the map or
    /// if a coordinate is NaN.
    pub fn world_to_map(&self, wx: f64, wy: f64) -> Option<(usize, usize)> {
        if wx.is_nan() || wy.is_nan() {
            return None;
        }
        let (mx, my) = self.world_to_map_unbounded(wx, wy);
        if mx < 0 || my < 0 || mx >= self.width as i64 || my >= self.height as i64 {
            None
        } else {
            Some((mx as usize, my as usize))
        }
    }

    /// Cell index of `(wx, wy)` without bounds checking (may be negative).
    pub fn world_to_map_unbounded(&self, wx: f64, wy: f64) -> (i64, i64) {
        (
            ((wx - self.origin_x) / self.resolution).floor() as i64,
            ((wy - self.origin_y) / self.resolution).floor() as i64,
        )
    }

    /// World coordinates of the centre of cell `(mx, my)`.
    pub fn map_to_world(&self, mx: usize, my: usize) -> (f64, f64) {
        (
            self.origin_x + (mx as f64 + 0.5) * self.resolution,
            self.origin_y + (my as f64 + 0.5) * self.resolution,
        )
    }

    /// Cost at a world point, or `None` outside the map.
    pub fn cost_at_world(&self, wx: f64, wy: f64) -> Option<u8> {
        self.world_to_map(wx, wy).map(|(mx, my)| self.cost(mx, my))
    }

    /// Move the origin towards `(new_origin_x, new_origin_y)` by a whole
    /// number of cells, keeping the costs of cells inside both the old and
    /// new windows and resetting the others to the default value (Nav2
    /// `Costmap2D::updateOrigin`). Returns whether the origin moved.
    pub fn update_origin(&mut self, new_origin_x: f64, new_origin_y: f64) -> bool {
        let shift_x = whole_cells((new_origin_x - self.origin_x) / self.resolution);
        let shift_y = whole_cells((new_origin_y - self.origin_y) / self.resolution);
        if shift_x == 0 && shift_y == 0 {
            return false;
        }
        let (w, h) = (self.width as i64, self.height as i64);
        let mut data = vec![self.default_value; self.data.len()];
        // New cell (x, y) is old cell (x + shift_x, y + shift_y).
        let x0 = (-shift_x).max(0);
        let x1 = (w - shift_x).min(w);
        let y0 = (-shift_y).max(0);
        let y1 = (h - shift_y).min(h);
        if x0 < x1 && y0 < y1 {
            for y in y0..y1 {
                let src = ((y + shift_y) * w + x0 + shift_x) as usize;
                let dst = (y * w + x0) as usize;
                let len = (x1 - x0) as usize;
                data[dst..dst + len].copy_from_slice(&self.data[src..src + len]);
            }
        }
        self.data = data;
        self.origin_x += shift_x as f64 * self.resolution;
        self.origin_y += shift_y as f64 * self.resolution;
        true
    }

    /// Set every cell to `value`.
    pub fn fill(&mut self, value: u8) {
        self.data.fill(value);
    }

    /// Set every cell inside `bounds` to `value`.
    pub fn fill_bounds(&mut self, bounds: CellBounds, value: u8) {
        let bounds = bounds.clamped(self.width, self.height);
        if bounds.is_empty() {
            return;
        }
        for my in bounds.min_y..bounds.max_y {
            let row = my * self.width;
            self.data[row + bounds.min_x..row + bounds.max_x].fill(value);
        }
    }

    /// Reset cells inside `bounds` to the default value.
    pub fn reset_bounds(&mut self, bounds: CellBounds) {
        self.fill_bounds(bounds, self.default_value);
    }

    /// Whether the robot centre may occupy `(wx, wy)`: inside the map and
    /// below [`INSCRIBED_INFLATED_OBSTACLE`]. Unknown cells count as free
    /// when `allow_unknown` is set.
    pub fn is_traversable_world(&self, wx: f64, wy: f64, allow_unknown: bool) -> bool {
        match self.cost_at_world(wx, wy) {
            Some(NO_INFORMATION) => allow_unknown,
            Some(cost) => cost < INSCRIBED_INFLATED_OBSTACLE,
            None => false,
        }
    }

    /// Highest cost of the cells crossed by the segment from `(x0, y0)` to
    /// `(x1, y1)`, or `None` when part of it leaves the map. Unknown cells
    /// report [`NO_INFORMATION`].
    pub fn max_cost_along_line(&self, x0: f64, y0: f64, x1: f64, y1: f64) -> Option<u8> {
        let start = self.world_to_map(x0, y0)?;
        let end = self.world_to_map(x1, y1)?;
        let mut worst = 0_u8;
        for_each_line_cell(
            (start.0 as i64, start.1 as i64),
            (end.0 as i64, end.1 as i64),
            |x, y| {
                worst = worst.max(self.cost(x as usize, y as usize));
                true
            },
        );
        Some(worst)
    }
}

/// Visit the cells of the Bresenham line from `start` to `end`, both
/// included. Stops early when `visit` returns `false`.
pub(crate) fn for_each_line_cell(
    start: (i64, i64),
    end: (i64, i64),
    mut visit: impl FnMut(i64, i64) -> bool,
) {
    let (mut x, mut y) = start;
    let dx = (end.0 - x).abs();
    let dy = -(end.1 - y).abs();
    let sx = if x < end.0 { 1 } else { -1 };
    let sy = if y < end.1 { 1 } else { -1 };
    let mut err = dx + dy;
    loop {
        if !visit(x, y) {
            return;
        }
        if x == end.0 && y == end.1 {
            return;
        }
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x += sx;
        }
        if e2 <= dx {
            err += dx;
            y += sy;
        }
    }
}

/// Truncate towards zero, but take 5.999999 (rounding error in an origin that
/// already lies on the grid) as 6. Otherwise a layer that follows the master
/// ends up one cell behind it.
fn whole_cells(shift: f64) -> i64 {
    let nearest = shift.round();
    if (shift - nearest).abs() < 1e-6 {
        nearest as i64
    } else {
        shift.trunc() as i64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nan_is_outside_the_map() {
        let map = Costmap2D::new(10, 10, 0.1, 0.0, 0.0, 0).unwrap();
        assert_eq!(map.world_to_map(f64::NAN, 0.5), None);
        assert_eq!(map.cost_at_world(0.5, f64::NAN), None);
        assert_eq!(map.world_to_map(f64::INFINITY, 0.5), None);
    }

    #[test]
    fn world_map_round_trip() {
        let map = Costmap2D::new(20, 10, 0.5, -2.0, 1.0, FREE_SPACE).unwrap();
        assert_eq!(map.world_to_map(-2.0, 1.0), Some((0, 0)));
        assert_eq!(map.world_to_map(-1.76, 1.26), Some((0, 0)));
        assert_eq!(map.world_to_map(7.99, 5.99), Some((19, 9)));
        assert_eq!(map.world_to_map(8.0, 1.0), None);
        assert_eq!(map.world_to_map(-2.01, 1.0), None);
        let (wx, wy) = map.map_to_world(3, 4);
        assert!((wx + 0.25).abs() < 1e-12);
        assert!((wy - 3.25).abs() < 1e-12);
    }

    #[test]
    fn rejects_bad_geometry() {
        assert!(Costmap2D::new(0, 10, 0.1, 0.0, 0.0, 0).is_err());
        assert!(Costmap2D::new(10, 10, 0.0, 0.0, 0.0, 0).is_err());
        assert!(Costmap2D::new(10, 10, 0.1, f64::NAN, 0.0, 0).is_err());
    }

    #[test]
    fn bounds_operations() {
        let mut bounds = CellBounds::empty();
        assert!(bounds.is_empty());
        bounds.include_cell(3, 4);
        bounds.include_cell(1, 7);
        assert_eq!(
            bounds,
            CellBounds {
                min_x: 1,
                min_y: 4,
                max_x: 4,
                max_y: 8
            }
        );
        let grown = bounds.dilated(2, 5, 9);
        assert_eq!(
            grown,
            CellBounds {
                min_x: 0,
                min_y: 2,
                max_x: 5,
                max_y: 9
            }
        );
        assert_eq!(CellBounds::empty().dilated(3, 10, 10).area(), 0);
    }

    #[test]
    fn fill_bounds_only_touches_window() {
        let mut map = Costmap2D::new(4, 4, 1.0, 0.0, 0.0, FREE_SPACE).unwrap();
        map.fill_bounds(
            CellBounds {
                min_x: 1,
                min_y: 1,
                max_x: 3,
                max_y: 2,
            },
            LETHAL_OBSTACLE,
        );
        let lethal: Vec<_> = (0..16)
            .filter(|&i| map.data()[i] == LETHAL_OBSTACLE)
            .collect();
        assert_eq!(lethal, vec![5, 6]);
    }

    #[test]
    fn line_cost_reports_worst_cell() {
        let mut map = Costmap2D::new(10, 10, 1.0, 0.0, 0.0, FREE_SPACE).unwrap();
        map.set_cost(5, 5, 100);
        assert_eq!(map.max_cost_along_line(0.5, 0.5, 9.5, 9.5), Some(100));
        assert_eq!(map.max_cost_along_line(0.5, 9.5, 9.5, 9.5), Some(0));
        assert_eq!(map.max_cost_along_line(0.5, 0.5, 10.5, 9.5), None);
    }

    #[test]
    fn update_origin_keeps_overlap() {
        let mut map = Costmap2D::new(5, 4, 1.0, 0.0, 0.0, NO_INFORMATION).unwrap();
        map.set_cost(3, 2, LETHAL_OBSTACLE);
        map.set_cost(0, 0, 7);
        assert!(map.update_origin(2.3, 1.0));
        assert_eq!((map.origin_x(), map.origin_y()), (2.0, 1.0));
        // World cell (3, 2) is now map cell (1, 1); (0, 0) scrolled out.
        assert_eq!(map.cost(1, 1), LETHAL_OBSTACLE);
        assert_eq!(
            map.data().iter().filter(|&&c| c != NO_INFORMATION).count(),
            1
        );
        assert!(!map.update_origin(2.9, 1.5));
        assert!(map.update_origin(-10.0, -10.0));
        assert!(map.data().iter().all(|&c| c == NO_INFORMATION));
    }

    #[test]
    fn a_grid_that_follows_another_stays_aligned() {
        let mut master = Costmap2D::new(60, 60, 0.05, 0.0, 0.0, 0).unwrap();
        let mut layer = master.same_geometry();
        for i in 0..2000 {
            let x = 20.0 + 0.013 * f64::from(i);
            master.update_origin(x, 9.0 - 0.37 * x);
            layer.update_origin(master.origin_x(), master.origin_y());
            assert!(
                (layer.origin_x() - master.origin_x()).abs() < 1e-6,
                "step {i}"
            );
            assert!(
                (layer.origin_y() - master.origin_y()).abs() < 1e-6,
                "step {i}"
            );
        }
    }

    #[test]
    fn bresenham_includes_endpoints() {
        let mut cells = Vec::new();
        for_each_line_cell((0, 0), (3, -2), |x, y| {
            cells.push((x, y));
            true
        });
        assert_eq!(cells.first(), Some(&(0, 0)));
        assert_eq!(cells.last(), Some(&(3, -2)));
        assert_eq!(cells.len(), 4);
    }
}
