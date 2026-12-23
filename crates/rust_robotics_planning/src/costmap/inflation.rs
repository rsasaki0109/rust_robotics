use std::any::Any;

use rust_robotics_core::{Pose2D, RoboticsError, RoboticsResult};

use super::costmap_2d::{
    CellBounds, Costmap2D, FREE_SPACE, INSCRIBED_INFLATED_OBSTACLE, LETHAL_OBSTACLE,
    MAX_NON_OBSTACLE, NO_INFORMATION,
};
use super::layers::Layer;

/// Parameters of [`InflationLayer`], named after Nav2's `inflation_layer`.
#[derive(Debug, Clone, PartialEq)]
pub struct InflationLayerConfig {
    /// Costs are spread up to this distance from lethal cells \[m\].
    pub inflation_radius: f64,
    /// Exponential decay rate of the cost outside the inscribed radius \[1/m\].
    pub cost_scaling_factor: f64,
    /// Radius of the largest circle inside the robot footprint \[m\].
    pub inscribed_radius: f64,
    /// Let inflation raise unknown cells to any positive cost, instead of
    /// only to [`INSCRIBED_INFLATED_OBSTACLE`] and above.
    pub inflate_unknown: bool,
}

impl Default for InflationLayerConfig {
    fn default() -> Self {
        Self {
            inflation_radius: 0.55,
            cost_scaling_factor: 10.0,
            inscribed_radius: 0.22,
            inflate_unknown: false,
        }
    }
}

impl InflationLayerConfig {
    pub fn validate(&self) -> RoboticsResult<()> {
        if !(self.inflation_radius.is_finite() && self.inflation_radius >= 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "inflation_radius must be finite and non-negative".to_string(),
            ));
        }
        if !(self.inscribed_radius.is_finite() && self.inscribed_radius >= 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "inscribed_radius must be finite and non-negative".to_string(),
            ));
        }
        if !(self.cost_scaling_factor.is_finite() && self.cost_scaling_factor >= 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "cost_scaling_factor must be finite and non-negative".to_string(),
            ));
        }
        Ok(())
    }

    /// Cost at `distance` metres from the nearest lethal cell, using the
    /// Nav2 formula `252 * exp(-cost_scaling_factor * (d - inscribed_radius))`.
    pub fn cost_at_distance(&self, distance: f64) -> u8 {
        if distance <= 0.0 {
            LETHAL_OBSTACLE
        } else if distance <= self.inscribed_radius {
            INSCRIBED_INFLATED_OBSTACLE
        } else if distance > self.inflation_radius {
            FREE_SPACE
        } else {
            let factor = (-self.cost_scaling_factor * (distance - self.inscribed_radius)).exp();
            (f64::from(INSCRIBED_INFLATED_OBSTACLE - 1) * factor) as u8
        }
    }

    /// Distance \[m\] from the nearest lethal cell at which the cost drops to
    /// `cost`: the inverse of [`cost_at_distance`](Self::cost_at_distance).
    /// Controllers use it to read obstacle clearance off a costmap.
    pub fn distance_at_cost(&self, cost: u8) -> f64 {
        match cost {
            LETHAL_OBSTACLE | NO_INFORMATION => 0.0,
            INSCRIBED_INFLATED_OBSTACLE => self.inscribed_radius,
            FREE_SPACE => self.inflation_radius,
            c => {
                if self.cost_scaling_factor <= 0.0 {
                    return self.inscribed_radius;
                }
                let ratio = f64::from(c) / f64::from(MAX_NON_OBSTACLE);
                (self.inscribed_radius - ratio.ln() / self.cost_scaling_factor)
                    .min(self.inflation_radius)
            }
        }
    }
}

/// Spreads decaying costs around lethal cells.
///
/// Distances come from an exact squared Euclidean distance transform
/// (Felzenszwalb & Huttenlocher, 2012), linear in the number of cells of the
/// update window. Nav2's inflation layer instead propagates a brushfire
/// wave whose distances are approximate away from the axes.
#[derive(Debug, Clone)]
pub struct InflationLayer {
    name: String,
    config: InflationLayerConfig,
    cell_radius: usize,
    /// Cost for each squared cell distance `0..=cell_radius^2`.
    cost_lut: Vec<u8>,
    resolution: f64,
    scratch: EdtScratch,
}

impl InflationLayer {
    pub fn new(config: InflationLayerConfig) -> RoboticsResult<Self> {
        config.validate()?;
        Ok(Self {
            name: "inflation_layer".to_string(),
            config,
            cell_radius: 0,
            cost_lut: Vec::new(),
            resolution: 0.0,
            scratch: EdtScratch::default(),
        })
    }

    /// Rename the layer.
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = name.into();
        self
    }

    pub fn config(&self) -> &InflationLayerConfig {
        &self.config
    }

    /// Inflation radius in cells, once initialized.
    pub fn cell_inflation_radius(&self) -> usize {
        self.cell_radius
    }

    fn build_lut(&mut self, resolution: f64) {
        self.resolution = resolution;
        self.cell_radius = (self.config.inflation_radius / resolution).ceil() as usize;
        let max_sq = self.cell_radius * self.cell_radius;
        self.cost_lut = (0..=max_sq)
            .map(|sq| {
                self.config
                    .cost_at_distance((sq as f64).sqrt() * resolution)
            })
            .collect();
    }
}

impl Layer for InflationLayer {
    fn name(&self) -> &str {
        &self.name
    }

    fn on_initialize(&mut self, master: &Costmap2D) -> RoboticsResult<()> {
        self.build_lut(master.resolution());
        Ok(())
    }

    fn update_bounds(&mut self, _robot: Pose2D, master: &Costmap2D, bounds: &mut CellBounds) {
        // A lethal cell that changed inside `bounds` alters costs up to one
        // inflation radius away, and one that vanished must be un-inflated.
        *bounds = bounds.dilated(self.cell_radius, master.width(), master.height());
    }

    fn update_costs(&mut self, master: &mut Costmap2D, bounds: CellBounds) {
        if bounds.is_empty() {
            return;
        }
        if self.resolution != master.resolution() {
            self.build_lut(master.resolution());
        }
        // Large areas are done in bands of rows, so that the distances of the
        // whole map are never held at once. Inflating neither adds nor
        // removes a lethal cell, so the bands do not depend on each other.
        let rows = (8 * self.cell_radius).max(MIN_BAND_ROWS);
        for min_y in (bounds.min_y..bounds.max_y).step_by(rows) {
            let max_y = (min_y + rows).min(bounds.max_y);
            self.inflate(
                master,
                CellBounds {
                    min_y,
                    max_y,
                    ..bounds
                },
            );
        }
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl InflationLayer {
    fn inflate(&mut self, master: &mut Costmap2D, bounds: CellBounds) {
        // Obstacles up to one radius outside the bounds still inflate into them.
        let window = bounds.dilated(self.cell_radius, master.width(), master.height());
        let max_sq = (self.cell_radius * self.cell_radius) as u64;
        let distances = self.scratch.squared_distances(master, window, max_sq);
        let window_width = window.max_x - window.min_x;
        let inflate_unknown = self.config.inflate_unknown;
        let width = master.width();
        let data = master.data_mut();
        for my in bounds.min_y..bounds.max_y {
            let window_row = (my - window.min_y) * window_width;
            let row = my * width;
            for mx in bounds.min_x..bounds.max_x {
                let sq = distances[window_row + mx - window.min_x];
                if sq > max_sq {
                    continue;
                }
                let cost = self.cost_lut[sq as usize];
                let index = row + mx;
                let old = data[index];
                if old == NO_INFORMATION {
                    let raise = if inflate_unknown {
                        cost > FREE_SPACE
                    } else {
                        cost >= INSCRIBED_INFLATED_OBSTACLE
                    };
                    if raise {
                        data[index] = cost;
                    }
                } else if cost > old {
                    data[index] = cost;
                }
            }
        }
    }
}

/// Rows inflated at a time, at least.
const MIN_BAND_ROWS: usize = 64;

/// Reusable buffers for the separable distance transform.
#[derive(Debug, Clone, Default)]
struct EdtScratch {
    grid: Vec<u64>,
    column: Vec<u64>,
    out: Vec<u64>,
    hull_sites: Vec<usize>,
    hull_bounds: Vec<f64>,
}

impl EdtScratch {
    /// Squared distance (in cells) from each cell of `window` to the nearest
    /// lethal cell inside `window`, row-major over the window. Values above
    /// `cap` are only guaranteed to be above `cap`.
    fn squared_distances(&mut self, master: &Costmap2D, window: CellBounds, cap: u64) -> &[u64] {
        let ww = window.max_x - window.min_x;
        let wh = window.max_y - window.min_y;
        // Anything at least this large means "no obstacle within reach".
        let far = cap.saturating_add(1).max((ww * ww + wh * wh) as u64 + 1);
        self.grid.clear();
        self.grid.resize(ww * wh, far);

        // Pass 1, along x: exact 1-D distance to the nearest lethal cell in
        // the row, by a forward and a backward sweep.
        let width = master.width();
        let data = master.data();
        for wy in 0..wh {
            let row = (window.min_y + wy) * width + window.min_x;
            let out_row = &mut self.grid[wy * ww..(wy + 1) * ww];
            let mut last: Option<usize> = None;
            for wx in 0..ww {
                if data[row + wx] == LETHAL_OBSTACLE {
                    last = Some(wx);
                }
                if let Some(l) = last {
                    let d = (wx - l) as u64;
                    out_row[wx] = d * d;
                }
            }
            last = None;
            for wx in (0..ww).rev() {
                if data[row + wx] == LETHAL_OBSTACLE {
                    last = Some(wx);
                }
                if let Some(l) = last {
                    let d = (l - wx) as u64;
                    out_row[wx] = out_row[wx].min(d * d);
                }
            }
        }

        // Pass 2, along y: lower envelope of parabolas per column.
        self.column.resize(wh, 0);
        self.out.resize(wh, 0);
        for wx in 0..ww {
            for wy in 0..wh {
                self.column[wy] = self.grid[wy * ww + wx];
            }
            lower_envelope(
                &self.column,
                &mut self.out,
                far,
                &mut self.hull_sites,
                &mut self.hull_bounds,
            );
            for wy in 0..wh {
                self.grid[wy * ww + wx] = self.out[wy];
            }
        }
        &self.grid
    }
}

/// 1-D squared distance transform of sampled function `f`
/// (`d[q] = min_p (q - p)^2 + f[p]`). Entries `>= far` are treated as
/// +infinity.
fn lower_envelope(
    f: &[u64],
    d: &mut [u64],
    far: u64,
    sites: &mut Vec<usize>,
    boundaries: &mut Vec<f64>,
) {
    let n = f.len();
    sites.clear();
    boundaries.clear();
    for (q, &fq) in f.iter().enumerate() {
        if fq >= far {
            continue;
        }
        loop {
            let Some(&p) = sites.last() else {
                sites.push(q);
                boundaries.push(f64::NEG_INFINITY);
                break;
            };
            // Intersection of the parabolas rooted at p and q.
            let s = ((fq as f64 + (q * q) as f64) - (f[p] as f64 + (p * p) as f64))
                / (2.0 * (q as f64 - p as f64));
            if s <= *boundaries.last().unwrap_or(&f64::NEG_INFINITY) {
                sites.pop();
                boundaries.pop();
            } else {
                sites.push(q);
                boundaries.push(s);
                break;
            }
        }
    }
    if sites.is_empty() {
        d[..n].fill(far);
        return;
    }
    let mut k = 0;
    for (q, out) in d.iter_mut().enumerate().take(n) {
        while k + 1 < sites.len() && boundaries[k + 1] < q as f64 {
            k += 1;
        }
        let p = sites[k];
        let dq = q.abs_diff(p) as u64;
        *out = dq * dq + f[p];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::costmap::layers::{LayeredCostmap, StaticLayer};
    use rust_robotics_core::Point2D;

    fn inflated(
        width: usize,
        height: usize,
        resolution: f64,
        lethal: &[(usize, usize)],
        config: InflationLayerConfig,
    ) -> LayeredCostmap {
        let master = Costmap2D::new(width, height, resolution, 0.0, 0.0, FREE_SPACE).unwrap();
        let points: Vec<_> = lethal
            .iter()
            .map(|&(x, y)| {
                let (wx, wy) = master.map_to_world(x, y);
                Point2D::new(wx, wy)
            })
            .collect();
        let static_layer = StaticLayer::from_obstacle_points(&master, &points);
        let mut costmap = LayeredCostmap::new(master);
        costmap.add_layer(static_layer).unwrap();
        costmap
            .add_layer(InflationLayer::new(config).unwrap())
            .unwrap();
        costmap.update_map(Pose2D::origin());
        costmap
    }

    fn brute_force_sq(lethal: &[(usize, usize)], x: usize, y: usize) -> u64 {
        lethal
            .iter()
            .map(|&(lx, ly)| {
                let dx = lx.abs_diff(x) as u64;
                let dy = ly.abs_diff(y) as u64;
                dx * dx + dy * dy
            })
            .min()
            .unwrap_or(u64::MAX)
    }

    #[test]
    fn cost_function_matches_nav2_formula() {
        let config = InflationLayerConfig::default();
        assert_eq!(config.cost_at_distance(0.0), LETHAL_OBSTACLE);
        assert_eq!(config.cost_at_distance(0.1), INSCRIBED_INFLATED_OBSTACLE);
        assert_eq!(config.cost_at_distance(0.22), INSCRIBED_INFLATED_OBSTACLE);
        let expected = (252.0 * (-10.0_f64 * (0.3 - 0.22)).exp()) as u8;
        assert_eq!(config.cost_at_distance(0.3), expected);
        assert_eq!(config.cost_at_distance(0.56), FREE_SPACE);
        // Monotone decay.
        let mut previous = u8::MAX;
        for i in 0..=60 {
            let cost = config.cost_at_distance(i as f64 * 0.01);
            assert!(cost <= previous);
            previous = cost;
        }
    }

    #[test]
    fn distance_at_cost_inverts_cost_at_distance() {
        let config = InflationLayerConfig::default();
        for i in 23..55 {
            let d = i as f64 * 0.01;
            let cost = config.cost_at_distance(d);
            if cost == FREE_SPACE {
                continue;
            }
            let back = config.distance_at_cost(cost);
            // Truncation to u8 loses at most one cost step.
            assert!(
                back >= d - 1e-9 && back <= d + 0.01,
                "d={d} cost={cost} back={back}"
            );
        }
    }

    #[test]
    fn rejects_invalid_config() {
        let config = InflationLayerConfig {
            inflation_radius: -1.0,
            ..InflationLayerConfig::default()
        };
        assert!(InflationLayer::new(config).is_err());
    }

    #[test]
    fn inflation_uses_exact_euclidean_distance() {
        let lethal = [(5, 5), (30, 12), (17, 28), (31, 31), (0, 39)];
        let config = InflationLayerConfig {
            inflation_radius: 1.0,
            cost_scaling_factor: 3.0,
            inscribed_radius: 0.15,
            inflate_unknown: false,
        };
        let costmap = inflated(40, 40, 0.05, &lethal, config.clone());
        let map = costmap.costmap();
        for y in 0..40 {
            for x in 0..40 {
                let sq = brute_force_sq(&lethal, x, y);
                let expected = config.cost_at_distance((sq as f64).sqrt() * 0.05);
                assert_eq!(map.cost(x, y), expected, "cell ({x}, {y})");
            }
        }
    }

    #[test]
    fn envelope_matches_brute_force() {
        let f = [9, u64::MAX, 0, 4, u64::MAX, u64::MAX, 1, u64::MAX];
        let far = 1000;
        let clipped: Vec<u64> = f.iter().map(|&v| v.min(far)).collect();
        let mut d = vec![0; f.len()];
        lower_envelope(&clipped, &mut d, far, &mut Vec::new(), &mut Vec::new());
        for (q, &got) in d.iter().enumerate() {
            let expected = clipped
                .iter()
                .enumerate()
                .filter(|(_, &v)| v < far)
                .map(|(p, &v)| (q.abs_diff(p) as u64).pow(2) + v)
                .min()
                .unwrap();
            assert_eq!(got, expected, "q={q}");
        }
    }

    #[test]
    fn unknown_cells_only_take_inscribed_costs_by_default() {
        let master = Costmap2D::new(30, 1, 0.1, 0.0, 0.0, NO_INFORMATION).unwrap();
        let mut occupancy = vec![-1_i8; 30];
        occupancy[0] = 100;
        let mut costmap = LayeredCostmap::new(master);
        costmap
            .add_layer(StaticLayer::from_occupancy(30, 1, &occupancy).unwrap())
            .unwrap();
        costmap
            .add_layer(InflationLayer::new(InflationLayerConfig::default()).unwrap())
            .unwrap();
        costmap.update_map(Pose2D::origin());
        let map = costmap.costmap();
        assert_eq!(map.cost(1, 0), INSCRIBED_INFLATED_OBSTACLE);
        assert_eq!(map.cost(4, 0), NO_INFORMATION);
    }

    #[test]
    fn incremental_update_matches_full_rebuild() {
        use crate::costmap::layers::{ObstacleLayer, ObstacleLayerConfig};

        let build = || {
            let master = Costmap2D::new(80, 80, 0.05, 0.0, 0.0, FREE_SPACE).unwrap();
            let mut costmap = LayeredCostmap::new(master);
            costmap
                .add_layer(ObstacleLayer::new(ObstacleLayerConfig::default()))
                .unwrap();
            costmap
                .add_layer(InflationLayer::new(InflationLayerConfig::default()).unwrap())
                .unwrap();
            costmap
        };
        let origin = Point2D::new(0.5, 2.0);
        let scans = [
            vec![Point2D::new(2.0, 2.0), Point2D::new(2.0, 2.5)],
            vec![Point2D::new(2.6, 2.0)],
            vec![Point2D::new(1.2, 3.1), Point2D::new(1.0, 0.9)],
        ];

        let mut incremental = build();
        for scan in &scans {
            incremental
                .layer_mut::<ObstacleLayer>()
                .unwrap()
                .add_scan(origin, scan);
            incremental.update_map(Pose2D::origin());
        }

        let mut full = build();
        for scan in &scans {
            full.layer_mut::<ObstacleLayer>()
                .unwrap()
                .add_scan(origin, scan);
        }
        full.request_full_update();
        full.update_map(Pose2D::origin());

        assert_eq!(incremental.costmap().data(), full.costmap().data());
    }

    #[test]
    fn a_tall_map_is_inflated_without_seams() {
        let config = InflationLayerConfig::default();
        let (width, height, resolution) = (40, 300, 0.05);
        // One obstacle around every border between bands of rows, and others.
        let lethal: Vec<_> = (0..60).map(|k| (k * 17 % width, k * 5)).collect();
        let costmap = inflated(width, height, resolution, &lethal, config.clone());
        for y in 0..height {
            for x in 0..width {
                let nearest = lethal
                    .iter()
                    .map(|&(lx, ly)| x.abs_diff(lx).pow(2) + y.abs_diff(ly).pow(2))
                    .min()
                    .unwrap();
                let expected = config.cost_at_distance((nearest as f64).sqrt() * resolution);
                assert_eq!(costmap.costmap().cost(x, y), expected, "cell ({x}, {y})");
            }
        }
    }
}
