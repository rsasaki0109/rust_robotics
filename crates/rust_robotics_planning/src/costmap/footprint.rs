use rust_robotics_core::{Point2D, Pose2D, RoboticsError, RoboticsResult};

use super::costmap_2d::{
    for_each_line_cell, Costmap2D, INSCRIBED_INFLATED_OBSTACLE, LETHAL_OBSTACLE, NO_INFORMATION,
};
use super::inflation::InflationLayerConfig;

/// Robot outline in the robot frame (x forward, y left), as in Nav2's
/// `footprint` / `robot_radius` parameters.
#[derive(Debug, Clone, PartialEq)]
pub enum Footprint {
    /// Round robot of the given radius \[m\].
    Circle(f64),
    /// Convex or concave polygon, vertices in order \[m\].
    Polygon(Vec<Point2D>),
}

impl Footprint {
    /// Round footprint.
    pub fn circle(radius: f64) -> RoboticsResult<Self> {
        if !(radius.is_finite() && radius >= 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "footprint radius must be finite and non-negative".to_string(),
            ));
        }
        Ok(Self::Circle(radius))
    }

    /// Polygon footprint with at least three vertices.
    pub fn polygon(vertices: Vec<Point2D>) -> RoboticsResult<Self> {
        if vertices.len() < 3 {
            return Err(RoboticsError::InvalidParameter(
                "a footprint polygon needs at least three vertices".to_string(),
            ));
        }
        if vertices
            .iter()
            .any(|p| !(p.x.is_finite() && p.y.is_finite()))
        {
            return Err(RoboticsError::InvalidParameter(
                "footprint vertices must be finite".to_string(),
            ));
        }
        Ok(Self::Polygon(vertices))
    }

    /// Read a polygon as Nav2's `footprint` parameter gives it, such as
    /// `"[[0.4, 0.25], [0.4, -0.25], [-0.4, -0.25], [-0.4, 0.25]]"`.
    pub fn from_nav2(text: &str) -> RoboticsResult<Self> {
        let bad = || {
            RoboticsError::InvalidParameter(format!(
                "a footprint must look like [[x, y], [x, y], [x, y]], not {text:?}"
            ))
        };
        let plain: String = text.chars().filter(|c| !c.is_whitespace()).collect();
        let plain = plain.trim_matches(|c| c == '"' || c == '\'');
        let list = plain
            .strip_prefix("[[")
            .and_then(|t| t.strip_suffix("]]"))
            .ok_or_else(bad)?;
        let corners = list.split("],[").map(|pair| {
            let (x, y) = pair.split_once(',').ok_or_else(bad)?;
            let number = |t: &str| t.parse::<f64>().map_err(|_| bad());
            Ok(Point2D::new(number(x)?, number(y)?))
        });
        Self::polygon(corners.collect::<RoboticsResult<_>>()?)
    }

    /// Axis-aligned rectangle: `front` ahead of and `rear` behind the robot
    /// origin, `width` across.
    pub fn rectangle(front: f64, rear: f64, width: f64) -> RoboticsResult<Self> {
        if !(front + rear > 0.0 && width > 0.0) {
            return Err(RoboticsError::InvalidParameter(
                "rectangle footprint needs positive length and width".to_string(),
            ));
        }
        let h = width / 2.0;
        Self::polygon(vec![
            Point2D::new(front, h),
            Point2D::new(-rear, h),
            Point2D::new(-rear, -h),
            Point2D::new(front, -h),
        ])
    }

    /// Grow the footprint by `padding` \[m\] (Nav2 `footprint_padding`).
    /// Polygon vertices move away from the origin along both axes.
    pub fn padded(&self, padding: f64) -> Self {
        match self {
            Self::Circle(r) => Self::Circle((r + padding).max(0.0)),
            Self::Polygon(points) => Self::Polygon(
                points
                    .iter()
                    .map(|p| {
                        Point2D::new(p.x + padding * p.x.signum(), p.y + padding * p.y.signum())
                    })
                    .collect(),
            ),
        }
    }

    /// Radius of the largest origin-centred circle inside the footprint \[m\].
    pub fn inscribed_radius(&self) -> f64 {
        match self {
            Self::Circle(r) => *r,
            Self::Polygon(points) => {
                let n = points.len();
                (0..n)
                    .map(|i| {
                        point_segment_distance(Point2D::origin(), points[i], points[(i + 1) % n])
                    })
                    .fold(f64::INFINITY, f64::min)
            }
        }
    }

    /// Radius of the smallest origin-centred circle containing the
    /// footprint \[m\].
    pub fn circumscribed_radius(&self) -> f64 {
        match self {
            Self::Circle(r) => *r,
            Self::Polygon(points) => points.iter().map(|p| p.x.hypot(p.y)).fold(0.0, f64::max),
        }
    }

    /// Whether `p`, in the robot's frame, is inside.
    pub fn contains(&self, p: Point2D) -> bool {
        self.distance(p) <= 0.0
    }

    /// Distance from `p`, in the robot's frame, to the edge \[m\]; negative
    /// inside.
    pub fn distance(&self, p: Point2D) -> f64 {
        let points = match self {
            Self::Circle(r) => return p.x.hypot(p.y) - r,
            Self::Polygon(points) => points,
        };
        let (mut inside, mut edge) = (false, f64::INFINITY);
        for (k, &a) in points.iter().enumerate() {
            let b = points[(k + 1) % points.len()];
            edge = edge.min(point_segment_distance(p, a, b));
            if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
                inside = !inside;
            }
        }
        if inside {
            -edge
        } else {
            edge
        }
    }

    /// Vertices placed at `pose` in the world frame (empty for a circle).
    pub fn oriented(&self, pose: Pose2D) -> Vec<Point2D> {
        match self {
            Self::Circle(_) => Vec::new(),
            Self::Polygon(points) => {
                let (s, c) = pose.yaw.sin_cos();
                points
                    .iter()
                    .map(|p| Point2D::new(pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y))
                    .collect()
            }
        }
    }
}

fn point_segment_distance(p: Point2D, a: Point2D, b: Point2D) -> f64 {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len_sq = dx * dx + dy * dy;
    let t = if len_sq > 0.0 {
        (((p.x - a.x) * dx + (p.y - a.y) * dy) / len_sq).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (a.x + t * dx - p.x).hypot(a.y + t * dy - p.y)
}

/// Footprint collision checks against a costmap, like Nav2's
/// `FootprintCollisionChecker`.
///
/// Costs are assumed to be inflated with the footprint's inscribed radius
/// (as `InflationLayerConfig::inscribed_radius`), so for a circle the
/// centre cell decides. For a polygon the cost is the maximum over the cells
/// it covers, interior included. When the centre cost is below the cost at the
/// circumscribed radius (Nav2's "possibly inscribed" cost, padded here by a
/// cell diagonal so the shortcut never misses a collision), no part of the
/// footprint can touch an obstacle and the edge walk is skipped.
#[derive(Debug, Clone)]
pub struct FootprintCollisionChecker {
    footprint: Footprint,
    inflation: Option<InflationLayerConfig>,
}

impl FootprintCollisionChecker {
    /// Checker without the circumscribed shortcut.
    pub fn new(footprint: Footprint) -> Self {
        Self {
            footprint,
            inflation: None,
        }
    }

    /// Checker that skips the edge walk for poses whose centre cost shows
    /// no obstacle within the circumscribed radius. `inflation` must be the
    /// configuration that inflated the costmap.
    pub fn with_inflation(footprint: Footprint, inflation: &InflationLayerConfig) -> Self {
        Self {
            footprint,
            inflation: Some(inflation.clone()),
        }
    }

    /// Centre cost below which no footprint cell can be lethal. Costs are
    /// computed between cell centres, so the circumscribed radius is padded
    /// by one cell diagonal to stay exact.
    fn possibly_inscribed_cost(&self, resolution: f64) -> Option<u8> {
        let inflation = self.inflation.as_ref()?;
        let reach = self.footprint.circumscribed_radius() + resolution * std::f64::consts::SQRT_2;
        Some(inflation.cost_at_distance(reach))
    }

    pub fn footprint(&self) -> &Footprint {
        &self.footprint
    }

    /// Highest cost under the footprint at `pose`, or `None` when part of
    /// it is outside the map. [`LETHAL_OBSTACLE`] means collision; for a
    /// circle, [`INSCRIBED_INFLATED_OBSTACLE`] does too.
    pub fn footprint_cost(&self, costmap: &Costmap2D, pose: Pose2D) -> Option<u8> {
        let centre = costmap.cost_at_world(pose.x, pose.y)?;
        let vertices = match &self.footprint {
            Footprint::Circle(_) => return Some(centre),
            Footprint::Polygon(_) => self.footprint.oriented(pose),
        };
        if let Some(threshold) = self.possibly_inscribed_cost(costmap.resolution()) {
            if centre != NO_INFORMATION && centre < threshold {
                return Some(centre);
            }
        }
        let cells: Vec<(i64, i64)> = vertices
            .iter()
            .map(|v| {
                costmap
                    .world_to_map(v.x, v.y)
                    .map(|(x, y)| (x as i64, y as i64))
            })
            .collect::<Option<_>>()?;
        // Rasterise the outline, then fill each row between its outermost
        // outline cells. Exact for convex footprints and conservative for
        // concave ones; Nav2 checks the outline only and misses obstacles
        // that lie wholly inside a large footprint.
        let min_y = cells.iter().map(|c| c.1).min()?;
        let max_y = cells.iter().map(|c| c.1).max()?;
        let mut spans = vec![(i64::MAX, i64::MIN); (max_y - min_y + 1) as usize];
        for i in 0..cells.len() {
            let (a, b) = (cells[i], cells[(i + 1) % cells.len()]);
            for_each_line_cell(a, b, |x, y| {
                let span = &mut spans[(y - min_y) as usize];
                span.0 = span.0.min(x);
                span.1 = span.1.max(x);
                true
            });
        }
        let width = costmap.width();
        let data = costmap.data();
        let mut worst = centre;
        let mut any_known = centre != NO_INFORMATION;
        for (row, &(x0, x1)) in spans.iter().enumerate() {
            if x0 > x1 {
                continue;
            }
            let base = (min_y as usize + row) * width;
            for &cost in &data[base + x0 as usize..=base + x1 as usize] {
                match cost {
                    LETHAL_OBSTACLE => return Some(LETHAL_OBSTACLE),
                    NO_INFORMATION => {}
                    c => {
                        if !any_known || c > worst {
                            worst = c;
                        }
                        any_known = true;
                    }
                }
            }
        }
        Some(worst)
    }

    /// Whether the robot at `pose` touches an obstacle or leaves the map.
    /// Unknown cells count as free when `allow_unknown` is set.
    pub fn in_collision(&self, costmap: &Costmap2D, pose: Pose2D, allow_unknown: bool) -> bool {
        match self.footprint_cost(costmap, pose) {
            None => true,
            Some(NO_INFORMATION) => !allow_unknown,
            Some(cost) => match self.footprint {
                Footprint::Circle(_) => cost >= INSCRIBED_INFLATED_OBSTACLE,
                Footprint::Polygon(_) => cost >= LETHAL_OBSTACLE,
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::costmap::costmap_2d::FREE_SPACE;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn radii_of_rectangle() {
        let fp = Footprint::rectangle(0.6, 0.2, 0.4).unwrap();
        assert!((fp.inscribed_radius() - 0.2).abs() < 1e-12);
        assert!((fp.circumscribed_radius() - 0.6_f64.hypot(0.2)).abs() < 1e-12);
        let padded = fp.padded(0.05);
        assert!((padded.inscribed_radius() - 0.25).abs() < 1e-12);
        assert!(Footprint::polygon(vec![Point2D::origin(); 2]).is_err());
        assert!(Footprint::rectangle(0.0, 0.0, 1.0).is_err());
        assert!(Footprint::circle(-1.0).is_err());
    }

    #[test]
    fn reads_nav2_footprints() {
        let text = "[ [0.4, 0.25], [0.4,-0.25],[-0.3, -0.25], [-0.3, 0.25] ]";
        let fp = Footprint::from_nav2(text).unwrap();
        assert!((fp.inscribed_radius() - 0.25).abs() < 1e-12);
        assert_eq!(fp, Footprint::from_nav2(&format!("\"{text}\"")).unwrap());
        assert!(fp.contains(Point2D::new(0.39, 0.24)));
        assert!((fp.distance(Point2D::new(0.7, 0.65)) - 0.5).abs() < 1e-12);
        assert!((fp.distance(Point2D::new(0.3, 0.0)) + 0.1).abs() < 1e-12);
        for bad in [
            "",
            "[[1, 2]]",
            "[[1, 2], [3, 4], [5]]",
            "[[a, 1], [1, 2], [3, 1]]",
            "[1, 2]",
        ] {
            assert!(Footprint::from_nav2(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn oriented_rotates_about_origin() {
        let fp = Footprint::rectangle(1.0, 0.0, 0.2).unwrap();
        let v = fp.oriented(Pose2D::new(2.0, 3.0, FRAC_PI_2));
        assert!((v[0].x - 1.9).abs() < 1e-12 && (v[0].y - 4.0).abs() < 1e-12);
    }

    #[test]
    fn long_robot_hits_obstacle_only_when_turned() {
        let mut map = Costmap2D::new(40, 40, 0.1, 0.0, 0.0, FREE_SPACE).unwrap();
        // Obstacle 1 m to the left of the robot centre.
        map.set_cost(20, 30, LETHAL_OBSTACLE);
        let checker = FootprintCollisionChecker::new(Footprint::rectangle(1.2, 1.2, 0.3).unwrap());
        let along_x = Pose2D::new(2.05, 2.05, 0.0);
        let along_y = Pose2D::new(2.05, 2.05, FRAC_PI_2);
        assert!(!checker.in_collision(&map, along_x, false));
        assert!(checker.in_collision(&map, along_y, false));
        assert_eq!(checker.footprint_cost(&map, along_y), Some(LETHAL_OBSTACLE));
        // Partly off the map.
        assert!(checker.in_collision(&map, Pose2D::new(0.5, 2.0, 0.0), false));
    }

    #[test]
    fn circumscribed_shortcut_agrees_with_full_check() {
        use crate::costmap::inflation::InflationLayer;
        use crate::costmap::layers::{LayeredCostmap, StaticLayer};

        let inflation = InflationLayerConfig {
            inflation_radius: 1.0,
            cost_scaling_factor: 3.0,
            inscribed_radius: 0.15,
            inflate_unknown: false,
        };
        let master = Costmap2D::new(60, 60, 0.05, 0.0, 0.0, FREE_SPACE).unwrap();
        let points: Vec<_> = (0..60)
            .map(|i| Point2D::new(1.525, i as f64 * 0.05 + 0.025))
            .chain((0..20).map(|i| Point2D::new(i as f64 * 0.05 + 0.025, 1.0)))
            .collect();
        let mut costmap = LayeredCostmap::new(master.clone());
        costmap
            .add_layer(StaticLayer::from_obstacle_points(&master, &points))
            .unwrap();
        costmap
            .add_layer(InflationLayer::new(inflation.clone()).unwrap())
            .unwrap();
        costmap.update_map(Pose2D::origin());
        let map = costmap.costmap();

        let fp = Footprint::rectangle(0.3, 0.1, 0.3).unwrap();
        let plain = FootprintCollisionChecker::new(fp.clone());
        let fast = FootprintCollisionChecker::with_inflation(fp, &inflation);
        for iy in 0..25 {
            for ix in 0..25 {
                for k in 0..4 {
                    let pose = Pose2D::new(
                        0.4 + ix as f64 * 0.09,
                        0.4 + iy as f64 * 0.09,
                        k as f64 * 0.8,
                    );
                    assert_eq!(
                        plain.in_collision(map, pose, false),
                        fast.in_collision(map, pose, false),
                        "{pose:?}"
                    );
                }
            }
        }
    }
}
