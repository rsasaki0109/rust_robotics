//! Layered 2-D costmap in the style of the Nav2 `costmap_2d` package.
//!
//! The costmap stores one `u8` cost per cell with the same cost semantics
//! as Nav2, so parameters and maps transfer directly:
//!
//! | value | constant | meaning |
//! |---|---|---|
//! | 0 | [`FREE_SPACE`] | no obstacle nearby |
//! | 1..=252 | — | inflated cost, decays with distance to the nearest obstacle |
//! | 253 | [`INSCRIBED_INFLATED_OBSTACLE`] | robot centre here means the footprint touches an obstacle |
//! | 254 | [`LETHAL_OBSTACLE`] | the cell itself is occupied |
//! | 255 | [`NO_INFORMATION`] | unknown |
//!
//! A [`LayeredCostmap`] owns a master [`Costmap2D`] and a stack of
//! [`Layer`]s. Each update cycle follows the Nav2 protocol:
//!
//! 1. every layer grows the dirty [`CellBounds`] it needs to rewrite
//!    ([`Layer::update_bounds`]),
//! 2. the master is reset to its default value inside those bounds,
//! 3. every layer, in insertion order, writes its costs into the master
//!    inside those bounds ([`Layer::update_costs`]).
//!
//! Three standard layers are provided:
//!
//! - [`StaticLayer`]: a prior map (ROS `OccupancyGrid` values), overwrite.
//! - [`ObstacleLayer`]: sensor marking and ray-trace clearing, max-combine.
//! - [`InflationLayer`]: cost decay around lethal cells. Unlike Nav2's
//!   brushfire propagation, which approximates the distance to the nearest
//!   obstacle, it uses an exact linear-time Euclidean distance transform.
//!
//! [`CostmapPlanner`] searches the resulting costmap with cost-aware A*
//! (comparable to Nav2's Smac 2D / NavFn planners).
//!
//! # Example
//!
//! ```
//! use rust_robotics_planning::costmap::{
//!     Costmap2D, InflationLayer, InflationLayerConfig, LayeredCostmap, ObstacleLayer,
//!     ObstacleLayerConfig, StaticLayer, LETHAL_OBSTACLE, NO_INFORMATION,
//! };
//! use rust_robotics_core::{Point2D, Pose2D};
//!
//! let master = Costmap2D::new(100, 100, 0.05, 0.0, 0.0, NO_INFORMATION).unwrap();
//! let mut occupancy = vec![0_i8; 100 * 100];
//! occupancy[50 * 100 + 50] = 100;
//! let mut costmap = LayeredCostmap::new(master);
//! costmap.add_layer(StaticLayer::from_occupancy(100, 100, &occupancy).unwrap()).unwrap();
//! costmap.add_layer(ObstacleLayer::new(ObstacleLayerConfig::default())).unwrap();
//! costmap.add_layer(InflationLayer::new(InflationLayerConfig::default()).unwrap()).unwrap();
//!
//! costmap
//!     .layer_mut::<ObstacleLayer>()
//!     .unwrap()
//!     .add_scan(Point2D::new(1.0, 1.0), &[Point2D::new(1.5, 1.0)]);
//! costmap.update_map(Pose2D::new(1.0, 1.0, 0.0));
//!
//! let map = costmap.costmap();
//! assert_eq!(map.cost(50, 50), LETHAL_OBSTACLE);
//! let (mx, my) = map.world_to_map(1.5, 1.0).unwrap();
//! assert_eq!(map.cost(mx, my), LETHAL_OBSTACLE);
//! ```

mod costmap_2d;
mod footprint;
mod heading_mask;
mod inflation;
mod layers;
mod oriented;
mod planner;
mod route_graph;
mod route_keeper;
mod tiles;
mod timed;

pub use costmap_2d::{
    CellBounds, Costmap2D, FREE_SPACE, INSCRIBED_INFLATED_OBSTACLE, LETHAL_OBSTACLE,
    MAX_NON_OBSTACLE, NO_INFORMATION,
};
pub use footprint::{Footprint, FootprintCollisionChecker};
pub use heading_mask::{HeadingMask, HEADINGS};
pub use inflation::{InflationLayer, InflationLayerConfig};
pub use layers::{
    Layer, LayeredCostmap, ObstacleLayer, ObstacleLayerConfig, StaticLayer, StaticLayerConfig,
};
pub use oriented::{OrientedPlanner, OrientedPlannerConfig};
pub use planner::{CostmapPlanner, CostmapPlannerConfig, CostmapPlannerStats};
pub use route_graph::{GoalRoutes, RouteExit, RouteGraph};
pub use route_keeper::{RouteKeeper, RouteKeeperConfig};
pub use tiles::{PackedMap, TileFiles, TileLayout, TileSource, TiledLayer};
pub use timed::{plan_in_time, TimedPlannerConfig};
