# Nav2 parity

Goal: a navigation stack in plain Rust that matches Nav2 component by
component, and beats it on axes we can measure: speed, determinism,
`no_std` deployment and use without ROS.

This page tracks what exists, how it maps onto Nav2 (parameter names are
kept identical where possible, so YAML tuning carries over), and what is
missing.

## Run it

```bash
# Closed loop: costmap + cost-aware A* + Regulated Pure Pursuit
cargo run --release -p rust_robotics --example headless_costmap_navigation --features "planning,control"

# Micro-benchmarks (400 x 400 cells, 5 cm)
cargo bench -p rust_robotics_planning --bench costmap
```

The example puts a box that is missing from the prior map in front of a door.
The lidar marks it in the obstacle layer, the plan becomes blocked, and the
robot replans through the other door. The run fails if the goal is not reached
or if the robot body comes closer to an obstacle than its radius.

## Component map

| Nav2 | RustRobotics | Status |
|---|---|---|
| `costmap_2d::Costmap2D` (cost semantics 0/253/254/255) | `planning::costmap::Costmap2D` | done |
| `LayeredCostmap`, `Layer` plugin API (`updateBounds` / `updateCosts`) | `LayeredCostmap`, `Layer` trait | done |
| `StaticLayer` (trinary, `lethal_cost_threshold`, `track_unknown_space`, `use_maximum`) | `StaticLayer` | done |
| `ObstacleLayer` (marking, ray-trace clearing, `obstacle_max_range`, `raytrace_max_range`, `updateWithMax`) | `ObstacleLayer` (+ `add_laser_scan`) | done; 2-D only |
| `InflationLayer` (`inflation_radius`, `cost_scaling_factor`, `inflate_unknown`) | `InflationLayer` | done, **exact Euclidean distances** |
| `VoxelLayer` | — | todo |
| Rolling-window local costmap | `LayeredCostmap::with_rolling_window`, `Costmap2D::update_origin` | done; static layer samples a global prior by world coordinates |
| Footprint polygons, `footprint_padding`, `FootprintCollisionChecker` | `Footprint`, `FootprintCollisionChecker` | done; **checks the interior too** |
| Keepout / speed filters | — | todo |
| `nav2_smac_planner` 2D (`cost_penalty`, `allow_unknown`, `tolerance`) | `CostmapPlanner` | done |
| Smac Hybrid-A* / State Lattice | `HybridAStarPlanner::from_costmap{,_with_vehicle}`; `state_lattice` | Hybrid-A* done (no cost penalty yet); lattice: integrate |
| `nav2_regulated_pure_pursuit_controller` | `control::RegulatedPurePursuit` | done; runs on `no_std` |
| RPP collision look-ahead | `first_collision_along_arc` | done |
| `nav2_mppi_controller` | `control::mppi` (no costmap critics yet) | integrate |
| `nav2_dwb_controller` | `planning::dwa` | integrate |
| Behaviors (spin, backup, wait, clear costmap) | — | todo |
| `nav2_collision_monitor`, `nav2_velocity_smoother` | — | todo |
| `nav2_bt_navigator` | `control::behavior_tree` (generic) | integrate |
| `nav2_waypoint_follower` | `ros2_nodes/waypoint_navigator_node` | partial |

## Where we already differ on purpose

- **Exact inflation.** Nav2 spreads inflation as a brushfire from each
  obstacle with a cached distance kernel; the distance a cell receives is
  that of the obstacle whose wave front got there first, which is not
  guaranteed to be the nearest one. `InflationLayer` runs a separable squared Euclidean
  distance transform (Felzenszwalb & Huttenlocher) over the update window,
  linear in its cell count. A test checks every cell against brute force.
- **Incremental updates are tested against full rebuilds.** A test feeds
  the same scans to an incrementally updated costmap and to one rebuilt from
  scratch, and requires the two to be identical bit for bit.
- **Footprint checks cover the interior.** Nav2's `FootprintCollisionChecker`
  walks only the polygon outline, so an obstacle wholly inside a large
  footprint goes unnoticed. `FootprintCollisionChecker` fills each row
  between the outline cells (exact for convex footprints, conservative for
  concave ones). Its "possibly inscribed" shortcut is padded by one cell
  diagonal, and a test checks that it never changes a result.
- **The controller has no ROS or map dependency.** RPP takes the obstacle
  distance as a number, so it builds for `thumbv7em-none-eabihf` together with
  the other Tier 1 controllers.

## Numbers so far

`cargo bench -p rust_robotics_planning --bench costmap`, release build, one
core of the development container, 400 x 400 cells at 5 cm, static border, a
lattice of 0.3 m pillars and Nav2 default inflation parameters:

| Benchmark | Time |
|---|---|
| Full update (static + obstacle + inflation, 160 000 cells) | 2.9 ms |
| Incremental update after a 360-beam scan | 0.29 ms |
| Cost-aware A*, corner to corner (≈ 27 m) | 7.4 ms |

These have not been compared with Nav2 on the same machine yet; that is the
next step (below). Until then they show only that one costmap cycle at
these sizes fits comfortably inside Nav2's default 5 Hz global / 20 Hz local
update rates.

## Same-problem comparison with Nav2

`parity_benchmark` exports a 20 m x 20 m office map (`map.pgm`/`map.yaml`),
a `nav2_params.yaml` with the same static + inflation settings, and 50
start/goal pairs; `scripts/parity/` runs them through `planner_server`
(Smac2D and NavFn) and `compare` scores every planner with the same exact
distance transform. See [scripts/parity/README.md](../scripts/parity/README.md).

```bash
cargo run --release -p rust_robotics --example parity_benchmark -- export target/parity
# ROS 2 machine: scripts/parity/nav2_bench.launch.py + nav2_bench.py
cargo run --release -p rust_robotics --example parity_benchmark -- compare target/parity
```

RustRobotics side (release build, this container):

| Planner | Solved | Median plan time | Mean length | Mean / worst min clearance |
|---|---|---|---|---|
| CostmapPlanner (cost_penalty 2.0) | 50/50 | 3.7 ms | 14.03 m | 0.370 / 0.225 m |

Nav2 rows: not run yet (no ROS 2 in CI).

## Next steps

1. **Run the parity benchmark on a ROS 2 machine** and record the Nav2
   numbers (exact Nav2 version and CPU) below.
2. Cost penalty in costmap-backed Hybrid-A*; MPPI critics (path follow,
   goal, obstacle) over the costmap.
3. Behaviors, collision monitor, velocity smoother, then a BT navigator that
   drives them; swap the stack into the TurtleBot3 Gazebo demo in
   [ROS2 integration](ros2_integration.md).
