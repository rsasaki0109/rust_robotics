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
| `nav2_mppi_controller` | `control::diff_drive_mppi::DiffDriveMppi` | done; differential drive only, own cost terms |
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

- **Any-angle paths that keep their clearance.** `CostmapPlanner` shortcuts
  the 8-connected path only where the straight segment costs no more and
  passes no higher cell cost than the stretch it replaces.

## Numbers so far

`cargo bench -p rust_robotics_planning --bench costmap`, release build, one
core of the development container, 400 x 400 cells at 5 cm, static border, a
lattice of 0.3 m pillars and Nav2 default inflation parameters:

| Benchmark | Time |
|---|---|
| Full update (static + obstacle + inflation, 160 000 cells) | 2.8 ms |
| Incremental update after a 360-beam scan | 0.26 ms |
| Cost-aware A*, corner to corner (≈ 27 m) | 4.2 ms |

The planner is compared with Nav2 on the same problems below; the costmap
update times are not.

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

Measured in December 2026 on one 4-core Ubuntu 24.04 cloud container, ROS 2 Jazzy
debs (Nav2 1.3.14), planners run one after the other. Four problem
sets (`--seed 0 100 200 300`); the planner was tuned on seed 0 only.

| Planner | Solved | Median plan time per set | Mean length | Mean min clearance | Worst clearance |
|---|---|---|---|---|---|
| CostmapPlanner | 200/200 | 2.2–2.7 ms | 14.32 m | 0.340 m | 0.199 m |
| Nav2 Smac2D | 200/200 | 7.7–10.9 ms | 14.36 m | 0.328 m | 0.187 m |
| Nav2 NavFn (A*) | 200/200 | 1.7–2.3 ms | 15.01 m | 0.335 m | 0.175 m |

All times are bare library calls; `scripts/parity/nav2_harness` loads the Nav2
plugins without planner_server. Paths are from planner_server. (Through the
library, NavFn failed one of the 200.) Paired per problem:

- **Against Smac2D:** 4x faster (median) and faster on all 200. Path length
  is a tie: 0.04 m shorter on average, 95 % interval ±0.06 m, and longer on
  two of the four sets.
- **Against NavFn:** 0.69 ± 0.12 m shorter, and shorter on 191 of 200, but
  **NavFn is about 1.2x faster**, and faster on 132 of 199. An earlier
  version of this page had it the other way round because it used the time
  planner_server reports, which includes server work.

## Closed-loop path tracking against Nav2's controllers

Every controller drives the same simulated robot (20 Hz, 2.5 m/s² and
3.2 rad/s² limits, exact pose, no latency) along the same paths, one control
step at a time. Nav2's RPP and MPPI run as plugins inside
`scripts/parity/nav2_harness`; MPPI has nav2_bringup's parameters, and both
RPPs have the same ones. Three situations: the path is free; two 0.2–0.3 m
boxes sit on it and it is not replanned; the same boxes after replanning.

`DiffDriveMppi` was tuned on seed 0 only. These are the other three sets, 36
runs per situation; averages are over runs both controllers finished.

| MPPI | Ours | Nav2 | Paired difference (95 %) |
|---|---|---|---|
| Reached, free path | 36/36 | 35/36 | |
| Reached, boxes, no replanning | 35/36 | 4/36 | |
| Reached, boxes, replanned | 36/36 | 29/36 | |
| Collisions | 0 | 0 | |
| Time, free path | 32.1 s | 34.1 s | −2.0 ± 1.7 s |
| Time, replanned | 36.1 s | 42.6 s | −6.5 ± 1.4 s |
| RMS off the path, free path | 0.026 m | 0.033 m | −0.007 ± 0.004 m |
| Min clearance, replanned | 0.250 m | 0.241 m | +0.009 ± 0.004 m |
| RMS yaw acceleration, free path | 0.30 rad/s² | **0.21 rad/s²** | +0.09 ± 0.02 |
| RMS yaw acceleration, replanned | 0.34 rad/s² | **0.22 rad/s²** | +0.13 ± 0.02 |
| Compute per step, median / p99 | 1.7 / 2.6 ms | 4.5 / 6.2 ms | |

- **Nav2's MPPI turns more smoothly.** Ours shakes the yaw rate 1.4–1.6x as
  much. Linear acceleration is the same.
- **Most Nav2 failures are stalls, not crashes.** On seed 0 it stopped about
  0.7 m short of the box, where the inflated cost begins, and stayed there
  until the time limit. A running Nav2 replans every second and has recovery
  behaviours, so the "no replanning" row overstates the practical gap.
- **RPP drives identically**, as it should: tracking, clearance and
  smoothness agree to three digits. Ours finished 48 and Nav2's 36 of the 72
  free and replanned runs; the rest stop on their collision look-ahead,
  where the two footprint checks differ slightly. Neither gets past an
  unplanned box. A step takes 0.004 ms against 0.48 ms, which includes
  Nav2's transforms.

Limits of the comparison: Nav2's MPPI ran with its stock parameters while
ours was tuned on maps of the same style, so part of the lead may be tuning.
The costmap is complete and static; sensor noise, localization error, moving
obstacles, delays and real robots are not covered. Nav2's MPPI also draws its
noise on a second thread, which its time does not show; ours is
single-threaded.

## Next steps

1. Smoother yaw rate for `DiffDriveMppi`; closed-loop runs with replanning,
   sensor noise, delay and moving obstacles, on recorded real maps.
2. Cost penalty in costmap-backed Hybrid-A*.
3. Behaviors, collision monitor, velocity smoother, then a BT navigator that
   drives them; swap the stack into the TurtleBot3 Gazebo demo in
   [ROS2 integration](ros2_integration.md).
