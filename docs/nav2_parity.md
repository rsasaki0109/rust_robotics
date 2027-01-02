# Nav2 parity

Goal: a navigation stack in plain Rust that matches Nav2 component by
component, and beats it on axes we can measure: speed, determinism,
`no_std` deployment and use without ROS.

This page tracks what exists, how it maps onto Nav2 (parameter names are
kept identical where possible, so YAML tuning carries over), and what is
missing.

## Run it

```bash
# Map, scans and goals in, commands out: the whole stack behind one type
cargo run --release -p rust_robotics --example headless_navigator --features "planning,control"

# Drives that fail, why, and what helps; recorded and done again
cargo run --release -p rust_robotics --example headless_navigator_explain --features "planning,control"

# In 3D: a map of points, two storeys, ramps and a 3D lidar
cargo run --release -p rust_robotics --example headless_terrain_navigator --features "planning,control"

# With the parameter file of a robot that has Nav2
cargo run --release -p rust_robotics --bin rr-nav -- nav2_params.yaml --map map.yaml --from 0,0 --to 5,2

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
| `nav2_params.yaml` | `navigation::nav2::Nav2Params`, `rr-nav`, `NAVIGATOR_NAV2_PARAMS` | done, see [with the parameters of Nav2](#with-the-parameters-of-nav2) |
| `costmap_2d::Costmap2D` (cost semantics 0/253/254/255) | `planning::costmap::Costmap2D` | done |
| `LayeredCostmap`, `Layer` plugin API (`updateBounds` / `updateCosts`) | `LayeredCostmap`, `Layer` trait | done |
| `StaticLayer` (trinary, `lethal_cost_threshold`, `track_unknown_space`, `use_maximum`) | `StaticLayer` | done |
| `ObstacleLayer` (marking, ray-trace clearing, `obstacle_max_range`, `raytrace_max_range`, `updateWithMax`) | `ObstacleLayer` (+ `add_laser_scan`) | done; 2-D only |
| `InflationLayer` (`inflation_radius`, `cost_scaling_factor`, `inflate_unknown`) | `InflationLayer` | done, **exact Euclidean distances** |
| `VoxelLayer` | `navigation::terrain::TerrainNavigator` for a robot with a 3D sensor | another way: height above the ground, see [In 3D](#in-3d-ramps-bridges-and-storeys); no layer for `LayeredCostmap` |
| Rolling-window local costmap | `LayeredCostmap::with_rolling_window`, `Costmap2D::update_origin` | done; static layer samples a global prior by world coordinates |
| Footprint polygons, `footprint_padding`, `FootprintCollisionChecker` | `Footprint`, `FootprintCollisionChecker` | done; **checks the interior too**. `NavigatorConfig::footprint` drives such a robot, see [below](#robots-that-are-not-round) |
| Keepout / speed filters | `navigation::zones::Zones`, also from the filters' parameter files | done, see [Zones](#zones); no binary filter |
| `nav2_smac_planner` 2D (`cost_penalty`, `allow_unknown`, `tolerance`) | `CostmapPlanner` | done |
| Smac Hybrid-A* / State Lattice | `HybridAStarPlanner::from_costmap{,_with_vehicle}`; `state_lattice` | Hybrid-A* done (no cost penalty yet); lattice: integrate |
| `nav2_regulated_pure_pursuit_controller` | `control::RegulatedPurePursuit` | done; runs on `no_std` |
| RPP collision look-ahead | `first_collision_along_arc` | done |
| `nav2_mppi_controller` | `control::diff_drive_mppi::DiffDriveMppi` | done; differential drive only, own cost terms; avoids predicted positions of moving obstacles (`MovingObstacleTracker`); allows for command delay, learned while driving (`CommandDelay`) |
| `nav2_dwb_controller` | `planning::dwa` | integrate |
| Behaviors (spin, drive on heading, backup, wait), progress checker, recovery order | `control::recovery` (no_std); assisted teleop is missing | done |
| AMCL, SLAM Toolbox | `navigation::locate::Locator`, `navigation::explore::Explorer::{look_on, going_on}` | under Nav2 as `locator_node`, see [below](#under-nav2-in-place-of-amcl-and-slam-toolbox) |
| — (left to AMCL) | `Navigator` lays each scan over the map and corrects the localizer's pose (`NavigatorConfig::align_to_map`) | ours; no direct Nav2 counterpart |
| — (SLAM Toolbox, and exploration packages) | `navigation::explore::Explorer` | makes the map by itself, see [Without a map](#without-a-map) |
| — | `navigation::memory::SpatialMemory`, `Navigator::set_doubts` | shut ways and things from one drive to the next, see [below](#what-it-remembers-from-one-drive-to-the-next); no direct Nav2 counterpart |
| Error codes, logs | `Navigator::explain`: what is wrong, where, and what helps | see [below](#when-a-drive-fails) |
| `ros2 bag` | `navigation::record`: the same drive again, bit for bit, without ROS | records what the navigator gets, nothing else |
| Replanning without switching back and forth between routes | `RouteKeeper` | ours; no direct Nav2 counterpart |
| `nav2_collision_monitor` | `control::collision_monitor` | "approach" action, round or with corners; runs on `no_std`. `EvasiveMonitor` adds moving obstacles; no direct Nav2 counterpart |
| `nav2_velocity_smoother` | `control::velocity_smoother` (no_std); forward speed and yaw rate only | done |
| `nav2_bt_navigator` (navigate to pose, through poses) | `rust_robotics::navigation::Navigator` | done for the default tree's behavior; the order is fixed in code except for the list of recovery actions, no XML trees. `control::behavior_tree` is generic and separate |
| `nav2_waypoint_follower` | `Navigator::set_goals`; `navigator_node` | visits goals in turn; no task to run at each. The node leaves out what it cannot reach, as Nav2, `Navigator` itself fails there |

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
3.2 rad/s² limits) along the same paths, one control step at a time. Nav2's
RPP and MPPI run as plugins inside `scripts/parity/nav2_harness`; MPPI has
nav2_bringup's parameters, and both RPPs have the same ones. The situations:

- **free**: nothing on the path;
- **boxes**: two 0.2–0.3 m boxes on it, path not replanned;
- **replanned**: the same boxes, path planned around them;
- **noisy**: free path, but the pose drifts by 3 cm and 0.02 rad, speeds are
  measured with noise, commands arrive 0.1 s late and the base drives up to
  10 % too fast or slow;
- **moving**: three 0.3 m boxes cross the path at 0.2–0.5 m/s and never give
  way. The costmap updates at 5 Hz.

`DiffDriveMppi` was tuned on seed 0. The numbers are from seeds 400, 500 and
600, first run after the settings were fixed: 36 runs per situation.

| MPPI: reached without contact | Ours | Nav2 |
|---|---|---|
| free | 36/36 | 36/36 |
| boxes | 35/36 | 8/36 |
| replanned | 36/36 | 32/36 |
| noisy | 34/36 (**2 contacts**) | **35/36** (0 contacts) |
| moving | 31/36 (5 contacts) | 8/36 (28 contacts) |

Averages over the runs both finished, with the paired 95 % interval:

| MPPI | Ours | Nav2 | Difference |
|---|---|---|---|
| Time, free | 34.6 s | 34.0 s | +0.6 ± 0.7 s |
| Time, replanned | 35.9 s | 39.3 s | −3.4 ± 1.1 s |
| RMS off the path, free | 0.026 m | 0.028 m | −0.002 ± 0.001 m |
| RMS off the path, noisy | 0.034 m | 0.039 m | −0.005 ± 0.004 m |
| RMS yaw acceleration, free | 0.185 rad/s² | 0.191 rad/s² | −0.006 ± 0.012 |
| RMS yaw acceleration, noisy | 0.330 rad/s² | 0.346 rad/s² | −0.016 ± 0.014 |
| RMS yaw acceleration, replanned | 0.242 rad/s² | **0.214 rad/s²** | +0.028 ± 0.017 |
| RMS acceleration, free | 0.113 m/s² | 0.128 m/s² | −0.015 ± 0.005 |
| Compute per step, median / p99 | 1.8 / 3.0 ms | 4.1 / 5.1 ms | |

- **On a free path the two are level**, including yaw smoothness, where ours
  used to be 1.4–1.6x worse. The smoothness term compared neighbouring steps
  and mostly saw sampling noise; it now spans 0.25 s. The price is speed: an
  earlier, jerkier tuning was about 2 s faster than Nav2 there.
- **Ours still turns harder around boxes**, replanned or not.
- **Ours grazed a corner in 2 of 36 noisy runs**, by 5–8 mm. Over seven sets
  it is 3 of 84, always where the path passes 22–24 cm from an obstacle (the
  contact test trips at about 20 cm) and the pose is off by a few centimetres. A
  steeper cost beside walls and tighter tracking did not reliably help. Plan
  with more clearance than your localization error.
- **Moving boxes are where prediction pays.** `MovingObstacleTracker` finds
  them in the same costmaps Nav2 gets, plus the static map, and estimates
  their velocity. Without it our controller was hit in 8 of 12 runs on seed
  0, with it in none. Nav2's MPPI treats each costmap as frozen. Most of the
  remaining contacts are boxes running into the robot from behind while it
  drives at full speed.
- **Most Nav2 failures with fixed boxes are stalls, not crashes**: it stops
  where the inflated cost begins. A running Nav2 replans every second and has
  recovery behaviours and a collision monitor, so the "boxes" and "moving"
  rows overstate the practical gap.
- **RPP drives identically**, as it should. Reached, ours / Nav2: free 34/30,
  boxes 0/0, replanned 20/14, noisy 32/23, moving 19/17. The difference is in
  how often each stops on its collision look-ahead. Contacts with moving
  boxes: 15 / 14. A step takes 0.004 ms against 0.4–0.5 ms, which includes
  Nav2's transforms.

Limits of the comparison: Nav2's MPPI ran with its stock parameters while
ours was tuned on maps of the same style, so part of the lead may be tuning.
Walls and boxes are seen perfectly, noise levels are our choice, and nothing
here ran on recorded sensor data or a real robot. Nav2's MPPI also draws its
noise on a second thread, which its time does not show; ours is
single-threaded.

## Whole stacks against each other

The runs above hand every controller a finished costmap and path. Here each
stack has to build its own costmaps from a simulated laser, replan while
driving and recover when stuck. `parity_benchmark` runs ours and
`nav2_harness DIR navigation` runs Nav2's, in the same simulator:

- **Known:** the map. **Not known:** two boxes on the way, and in the last
  situation three moving ones that never give way.
- **Sensing:** 360 beams, 3.5 m, 1 cm noise, 5 Hz. Pose error, delay and
  drive error as in the noisy runs above, in every run.
- **Nav2:** its own static, obstacle and inflation layers, NavFn at 1 Hz and
  MPPI in a 3 m rolling window, with nav2_bringup 1.3.14's parameters.
- **Ours:** the same layers and sizes, `CostmapPlanner` in a `RouteKeeper`,
  `DiffDriveMppi` with `MovingObstacleTracker`, which here still followed
  the costmap (see "Tracking from the scan").
- **Around both:** one supervisor modelled on Nav2's default behavior tree
  (clear costmaps, spin, wait, go back, at most six recoveries) and a
  collision monitor like Nav2's "approach" action. These are
  reimplementations; the BT navigator and its servers are not running.

Development used seeds 0–300. These are seeds 700, 800 and 900: 36
runs per situation. Success of ours is given for three random seeds of the
controller, because a single one is noisy; the rest of the column is the
first of them. A contact is anything within 0.20 m of
the robot's centre (the stacks plan with a radius of 0.22 m).

| | Ours | Nav2 |
|---|---|---|
| Nothing off the map: reached without contact | 35, 35, 35 of 36 | **36/36** |
| Two unknown boxes: reached without contact | 30, 30, 32 of 36 | 27/36 |
| Boxes and moving obstacles: reached without contact | **13, 17, 12 of 36** | 3/36 |
| – reached at all | 31/36 | 24/36 |
| – runs with a contact | 18 | 30 |
| – runs with a contact while driving at the obstacle | 7 | 17 |
| Recoveries, boxes / moving | 15 / 26 | 41 / 54 |
| Control step, median / p99 | 1.8 / 2.7 ms | 4.6 / 6.1 ms |
| Plan, median / p99 | 1.6 / 9.5 ms | 2.8 / 8.5 ms |

Averages over the runs both finished, with the paired 95 % interval:

| | Ours | Nav2 | Difference |
|---|---|---|---|
| Time, nothing off the map | 36.0 s | 40.7 s | −4.7 ± 1.7 s |
| Time, boxes | 39.8 s | 55.6 s | −15.8 ± 7.6 s |
| Path length, boxes | 15.8 m | 17.2 m | −1.4 ± 0.9 m |
| Min clearance, boxes | 0.315 m | **0.341 m** | −0.026 ± 0.015 m |
| RMS yaw acceleration, map only | 0.39 rad/s² | 0.37 rad/s² | +0.02 ± 0.02 |
| RMS yaw acceleration, boxes | 0.53 rad/s² | **0.39 rad/s²** | +0.13 ± 0.04 |

- **With unknown boxes the success rates are close** (three to five runs
  apart). Ours
  gets there sooner, but passes closer and turns harder.
- **Moving obstacles are the clear difference**, and a contact is not always
  the robot's fault: the boxes ram whatever stands in their way. Nav2's
  default stack has no prediction to answer them with.
- **`RouteKeeper` matters.** With pose error, a narrow passage opens and
  closes from scan to scan, and plain replanning sends the robot back and
  forth. It raised our box runs from 39, 37 and 40 to 43, 43 and 45 of 48
  over three controller seeds, and cut recoveries from 86 to 35.
- **Our failure without boxes** is what it does not solve: a goal in a
  doorway with two ways to it, between which the robot commuted for 100 s.
  Doubling the patience at each change did not help.
- **An earlier version of this table was too good:** 21 of 36 with moving
  obstacles. That was one run per scenario, and the local costmap had a bug
  (see "Costmaps from recorded scans"). On the development seeds the fix itself does no
  harm: 51 of 96 with it, 45 without; the rest is the noise of one run.
- Both stacks lose up to a quarter of the box runs, mostly at gaps that are
  barely wider than the robot once the pose error is added.

Limits: Nav2 ran with stock parameters, ours was developed on maps of the
same style. The world is 2-D, there are no ROS message delays, and nothing
ran on a real robot. Recovery and collision monitoring are
the same code for both, so this says nothing about Nav2's own.

## On maps of real buildings

The same comparison on maps built by our graph SLAM from two public laser
logs of the
[SLAM benchmark](http://ais.informatik.uni-freiburg.de/slamevaluation/datasets.php),
Freiburg 079 (offices) and MIT CSAIL (corridors): three random 20 m pieces
of each, 36 runs per situation and building. Nothing was tuned on them.
Robot, laser and obstacles are still simulated.

| Reached without contact | Freiburg, ours | Nav2 | MIT, ours | Nav2 |
|---|---|---|---|---|
| Nothing off the map | 35/36 | 35/36 | 32/36 | 32/36 |
| Two unknown boxes | 32/36 | 30/36 | 32/36 | 31/36 |
| Boxes and moving obstacles | 17/36 | 12/36 | **12/36** | 3/36 |

Both buildings together, runs both finished, paired 95 % interval:

| | Ours | Nav2 | Difference |
|---|---|---|---|
| Time, nothing off the map | 32.2 s | 35.6 s | −3.4 ± 1.9 s |
| Time, boxes | 34.9 s | 40.4 s | −5.5 ± 3.0 s |
| Min clearance, boxes | 0.312 m | 0.319 m | −0.007 ± 0.007 m |
| RMS yaw acceleration, boxes | 0.55 rad/s² | **0.41 rad/s²** | +0.14 ± 0.03 |

- The lead is smaller than on the generated maps. Without moving obstacles
  the success rates are level; ours is faster on average, though not in the
  MIT corridors with nothing off the map.
- With moving obstacles ours succeeds more often (29 against 15 of 72), but
  drives at an obstacle about as often (25 against 28 runs). The low count
  on the generated maps did not carry over.
- Failures with nothing off the map are the same runs for both. One per
  building starts 0.19 m from a wall and so counts as a contact. In a first look at
  MIT these were goals in slivers of free space seen through a door or
  glass. That look also showed goals next to the cut edge of a piece, which
  the laser saw as a wall and the map did not; pieces now have a wall there,
  and both stacks were run again.

## Tracking from the scan, and new maps

In the runs above, our robot had often lost the moving obstacle shortly
before a contact: the tracker forgot an obstacle that was hidden for one
costmap and saw only the 3 m window. `MovingObstacleTracker` now can follow
the points of each laser scan (`update_scan`) and lets a hidden obstacle keep
its course for a second (`coast`). In plain view it now misses about 2 % of
the nearby obstacles; most of the rest are behind walls or have just
appeared.

The change was chosen on the generated seeds 0–300 and the Freiburg and MIT
pieces, which are therefore development data from here on. The final runs
use maps nothing was tried on: generated seeds 1000, 1100 and 1200, and
three pieces of a third building, the Intel Research Lab. Boxes and moving
obstacles, three controller seeds, 36 runs each:

| Reached without contact | Generated | Intel | Together |
|---|---|---|---|
| Ours, new tracking | 18, 20, 17 | 19, 14, 18 | **106/216** |
| Ours, before | 14, 18, 16 | 14, 14, 15 | 91/216 |
| Nav2 (one run) | 6 | 7 | 13/72 |

All situations, both groups of maps together, first controller seed:

| | Ours | Nav2 |
|---|---|---|
| Nothing off the map | 71/72 | 64/72 |
| Two unknown boxes | **65/72** | 47/72 |
| Boxes and moving obstacles | **37/72** | 13/72 |
| – runs with a contact while driving at the obstacle | 19 | 24 |

- **The better tracking helps a little.** On the development maps it was 128
  against 111 of 240.
- **It did not clearly reduce contacts that are our own fault**, which was
  the aim: 63 against 69 over the three seeds. Heavier or wider avoidance
  costs did not either, nor did leaving tracked obstacles out of the
  costmaps; leaving them out of the global one made things worse.
- **With unknown boxes ours leads on these maps**, 18 runs that only ours
  finished and none that only Nav2 did. On the earlier maps the two were
  close, so the size of this lead depends on the map.
- Ours still turns harder around boxes: 0.62 against 0.41 rad/s² on both
  groups of maps.

## Getting out of the way

Most remaining contacts came from the side, and in many of them the
collision monitor had just cut the command to zero: it takes every point for
a fixed one, so it stopped the robot in front of the obstacle. Two changes:

- `EvasiveMonitor` plays tracked obstacles forward with the robot. If they
  would meet, it compares slowing down, stopping and driving out of the way,
  and takes what puts contact off longest. Fixed points are handled as
  before.
- `DiffDriveMppi::set_pending_commands`: the base reacts 0.1 s late, so the
  controller now plans from where the robot will be by then.

On the development maps (240 runs with moving obstacles) runs without contact
rose from 128 to 168. The final runs use maps nothing was tried on: generated
seeds 2000, 2100 and 2200, and three pieces of a fourth building, ACES. Three
controller seeds, 36 runs each:

| Boxes and moving obstacles | Generated | ACES | Together |
|---|---|---|---|
| Reached without contact, now | 28, 31, 27 | 22, 24, 26 | **158/216** |
| – before | 26, 26, 23 | 22, 23, 23 | 143/216 |
| – Nav2 (one run) | 10 | 5 | 15/72 |
| Contacts while driving at the obstacle, now | 4, 4, 3 | 8, 6, 3 | **28** |
| – before | 4, 6, 10 | 11, 13, 6 | 50 |

- **Contacts that are our own fault fell by 44 %** (22 fewer; 95 % interval
  over the 72 scenarios 2 to 43).
- **The gain in successful runs is not certain:** 15 more, interval −2 to 34,
  and much less than on the development maps.
- With unknown boxes only, nothing changed: 209 of 216 before and after.
- **The price is harder turning:** RMS yaw acceleration 0.88 instead of
  0.78 rad/s² with moving obstacles, 0.68 instead of 0.65 with boxes.
- Of the 72 contacts that remain (116 before), 44 are obstacles running into
  the robot.

All situations, both groups of maps, first controller seed:

| | Ours | Nav2 |
|---|---|---|
| Nothing off the map | 72/72 | 71/72 |
| Two unknown boxes | 70/72 | 63/72 |
| Boxes and moving obstacles | **50/72** | 15/72 |
| – runs with a contact while driving at the obstacle | **9** | 31 |
| Time, boxes, runs both finished | 40.5 s | 45.8 s (ours −5.3 ± 3.1 s) |
| Min clearance, boxes | 0.313 m | **0.337 m** |
| RMS yaw acceleration, boxes | 0.68 rad/s² | **0.41 rad/s²** |

Nav2 runs with stock parameters and a copy of its own collision monitor,
which has no notion of moving obstacles; it is not told about the delay.

## Turning more smoothly

Ours turned harder than Nav2 around boxes. Part of the cause was a mistake:
with nothing moving at all, `MovingObstacleTracker` reported a moving
obstacle 37 % of the time, because the visible part of a box changes as the
robot passes. An obstacle now has to come 0.2 m before it counts
(`min_travel`). `DiffDriveMppi` also weighs smoothness four times as much,
except while a moving obstacle is within reach; without that exception, runs
without contact fell from 90 to 75 of 120 on the development maps.

The final runs again use maps nothing was tried on: generated seeds 3000,
3100 and 3200, and three pieces of MIT Killian Court (as a whole that map is
wrong, but over 20 m it is good enough). Three controller seeds, 216 runs
per situation:

| | Now | Before |
|---|---|---|
| RMS yaw acceleration, nothing off the map | **0.31 rad/s²** | 0.36 rad/s² |
| – boxes | **0.45 rad/s²** | 0.61 rad/s² |
| – boxes and moving obstacles | **0.84 rad/s²** | 0.89 rad/s² |
| Reached without contact, nothing off the map | 203/216 | 204/216 |
| – boxes | 195/216 | 197/216 |
| – boxes and moving obstacles | 162/216 | 167/216 |
| Contacts while driving at the obstacle | 22 | 16 |

The success rates and contacts differ by no more than chance would explain
(moving obstacles: 95 % interval −22 to +11 runs, −6 to +20 contacts), which
also means a small loss cannot be ruled out.

Against Nav2, first controller seed, 72 runs per situation:

| | Ours | Nav2 |
|---|---|---|
| Nothing off the map: reached without contact | 68/72 | 67/72 |
| Two unknown boxes: reached without contact | 65/72 | 66/72 |
| Boxes and moving obstacles: reached without contact | **54/72** | 19/72 |
| RMS yaw acceleration, nothing off the map | **0.31 rad/s²** | 0.37 rad/s² |
| – boxes (paired difference +0.05 ± 0.03) | 0.45 rad/s² | **0.39 rad/s²** |
| – boxes and moving obstacles (15 runs) | 0.80 rad/s² | **0.44 rad/s²** |
| Time, boxes | **39.4 s** | 46.5 s |
| Min clearance, boxes | 0.339 m | **0.358 m** |

- **Around boxes most of the gap is gone**: 0.05 rad/s² instead of 0.27 on
  the previous set of maps. With moving obstacles ours still turns nearly
  twice as hard as Nav2, which mostly does not avoid them.
- **On these maps the lead with boxes is gone too**: 65 against 66 runs. It
  was 70 against 63 and 65 against 47 on earlier ones, so it depends on the
  map.
- Raising the softmax temperature as well reaches Nav2's smoothness, but
  loses a few box runs (213 instead of 219 of 240 on the development maps).

The tables further up were made before this change.

## Costmaps from recorded scans

`parity_benchmark replay` and `nav2_harness DIR replay` feed every recorded
scan of the two logs to both rolling local costmaps (obstacle layer +
inflation) and compare every tenth result cell by cell.

| | Freiburg 079 | MIT CSAIL |
|---|---|---|
| Scans | 4934 | 1988 |
| Obstacle cells in both, of those in either | 96.3 % | 98.1 % |
| Costs that differ by more than 10 | 3.2 % | 2.3 % |
| Update, median, ours / Nav2 | 0.14 / 0.20 ms | 0.15 / 0.19 ms |

This found a bug: at first only 43 % of the obstacle cells agreed. When the
window moved by, say, 5.999999 cells, the obstacle layer moved by 5 and sat
5 cm off the map. The earlier tests used rounder numbers and passed.

Before the change of the next section, 98.1 % and 99.1 % of the obstacle cells agreed.

### Walls that are forgotten

A robot marks what is within 2.5 m. In front of a longer wall that the map does not show, it has to
remember the part that it saw before. But rays that come in along a wall pass through the cells
beside it, and in Nav2's obstacle layer each ray clears all cells up to its end. So the robot wiped out
one end of the wall while it looked at the other, always saw a way past it, and could go to and fro for
ever, with nothing to say when asked why. Now a ray that comes in along a surface stops clearing
shortly before it. Simulated drives, with walls that are not on the map:

| | Before | Now |
|---|---|---|
| Shut from wall to wall, cells of 0.1 m: gave up | 28 of 40 in 10 min | 40 of 40, after 211 s on average |
| The same, cells of 0.05 m | 20 of 20, after 195 s | 20 of 20, after 191 s |
| The same in 3D, cells of 0.1 m | 0 of 12 in 500 s | 12 of 12, after 148 to 392 s |
| With a way past, on flat maps: arrived | 238 of 240, in 64 s on average | 238 of 240, in 61 s |
| With a gap, in 3D: arrived | 12 of 12 | 12 of 12 |

In the two that did not arrive, one place with both sizes of cells, the gap was next to a wall of the
map and too narrow. It takes minutes to give up since the robot clears its costmaps and looks at the
whole wall again before it believes it. An update takes 0.104 ms instead of 0.097 ms (Freiburg).
What we changed was not tried in Nav2 itself.

`MovingObstacleTracker` following the costmap reports something moving in 23 %
(Freiburg) and 16 % (MIT) of the updates. The logs have no labels, so how many of these are
people and how many are false alarms is unknown.

## Recovery and velocity smoothing

`control::recovery` holds what the benchmark's supervisor used to do itself:
notice a lack of progress, choose the next action, and carry out a spin, wait
or straight drive that stops in front of obstacles. The benchmark now uses
it. On 144 runs over four development maps, 141 came out the same as before;
the other three gave up in both versions, at slightly different times.
(Backing up has since become going back the way the robot came, see
[below](#getting-out-of-a-tight-place).) The
behaviors have unit tests but were not compared with Nav2's behavior server.

`control::velocity_smoother` is tested against the real node: for 400
requests in two configurations its answers equal Nav2 1.3.14's to within
1e-9, including the option that keeps the curvature and the deadband. The
benchmark does not use it, since its controllers already respect the limits.

## One type for the whole stack

`rust_robotics::navigation::Navigator` takes a map, laser scans and goals and
returns velocity commands. It owns the costmaps, `RouteKeeper`,
`DiffDriveMppi`, `MovingObstacleTracker`, `EvasiveMonitor` and the recovery
sequence, and hands one set of limits, radius and control period to all of
them. It has no clock, threads or middleware.

- **Same driving as measured above.** The benchmark's own supervisor is gone;
  it now runs `Navigator`. On 144 runs over four development maps (0, 100,
  Freiburg and MIT CSAIL pieces) every state of every run was identical to
  the old supervisor's.
- **New, and covered by tests only:** turning to a goal's heading, several
  goals in turn, a new goal on the way, cancelling, and standing still while
  scans are missing or the pose is not finite. These were not compared with
  Nav2.
- **Timing now covers more.** The benchmark's control time is a whole update,
  including the collision monitor (2.04 ms against 1.96 ms before), and its
  plan time includes the global costmap update (1.45 ms against 0.54 ms). The
  Nav2 columns time the planner and controller calls alone, so this favours
  Nav2. Tables above were made before the change.
- **Limits:** a robot with differential drive and one planar laser. The
  map cannot be replaced while running. It has not driven a real robot.

## With the parameters of Nav2

A robot that drives with Nav2 has a `nav2_params.yaml` of a few hundred lines. `rr-nav` reads it,
without ROS, and says what becomes of it:

```text
$ cargo run --release -p rust_robotics --bin rr-nav -- nav2_params.yaml \
    --map depot.yaml --from 0,0 --to 5,0,1.5
Taken over:
  local_costmap robot_radius: 0.22 -> robot_radius
  controller_server FollowPath.vx_max: 0.5 -> controller.vx_max
  velocity_smoother max_accel: 2.5 -> controller.ax_max
  ...
Mind:
  local_costmap inflation_layer.inflation_raduis: this looks like inflation_radius misspelt; Nav2 takes no notice of it either
Not used:
  controller_server (81 settings): tuning of Nav2's own; the planner and controller here are others and need none
  ...
Arrived at (4.92, -0.01) after 14.9 s and 4.9 m, 0 recoveries
```

In a program it is `Nav2Params::read(file)?.config`, for `navigator_node` it is
`NAVIGATOR_NAV2_PARAMS`.

[In the browser](https://rsasaki0109.github.io/rust_robotics/playground/?tab=nav2) the same happens
to a file dropped on the page: what to mind, what was taken, and a drive through two rooms, which grow
with the robot. Click on the map for another goal. The file stays on your computer.

- **Taken:** footprint or radius with padding; limits of MPPI, DWB, Regulated Pure Pursuit,
  Graceful and what a Rotation Shim turns for, cut off by the velocity smoother; tolerances and the
  progress checker; inflation; ranges and topic of the scan; unknown space; speeds of the spin; the
  approach polygon of the collision monitor; the pause at waypoints; keepout and speed zones, if the servers of their masks are
  in the file. The file that comes with Nav2 (Jazzy) gives our defaults, exactly.
- **Said under "Mind":** what the robot will do differently (no driving sideways, no depth cameras, one
  scan, no stop and slowdown polygons, no behavior trees in XML), and what looks wrong: misspelt
  names, inflation that ends inside the robot, another shape in each costmap.
- **Everything else** is listed as not used, with the reason. `cost_scaling_factor` is doubled, since
  costs count differently here.
- A tolerance below 0.1 m becomes 0.1 m. The robot still tries for 0.05 m, but does not go back and forth
  for it: with 0.03 m and the shape of a 1 m robot it did so for half an hour.

Tried with all 35 parameter files in 9 packages of ROS 2 Jazzy that bring some (Clearpath, TurtleBot 3
and 4, Neobotix, Raspberry Pi Mouse, RTAB-Map demos, Vector Pursuit; many of a package are alike). The
first version failed on 12 of them, over ways to write a footprint. Now all are read, and a simulated robot
with each arrived at each of four goals in the depot map of Nav2, without a recovery, and through the
rooms of the browser page, where a box stands that is not on the map. That robot is
round for the laser, does what it is told, and meets nobody.

## Staying with Nav2: is the file right?

Nav2 takes no notice of a name that it does not know. A setting that is misspelt, left over from an
older version or one level too far left changes nothing, and nobody is told. A value of the wrong kind,
`1` for `1.0`, stops a server with a message that names neither the file nor the line. `rr-nav --check`
says both beforehand, without ROS:

```text
$ rr-nav nav2_params.yaml --check
Nav2 does not start with these:
  line 278, planner_server GridBased.plugin: there is no plugin nav2_navfn_planner/NavfnPlanner, it is nav2_navfn_planner::NavfnPlanner; the node does not start
Nav2 takes no notice of these, and does not say so:
  line 116, controller_server progress_checker_plugin: Nav2 has no such setting, it is progress_checker_plugins
  line 166, controller_server FollowPath.stateful: Nav2 has no such setting there; general_goal_checker has
Without effect, or less than it looks, because of other settings:
  line 126, controller_server FollowPath.AckermannConstraints.min_turning_r: it is only read with motion_model: Ackermann, which is DiffDrive
```

It ends with 1 if something stops Nav2, and with `--strict` also if something is ignored. For every change
of a repository there is a [GitHub Action](../actions/check-nav2/README.md) that marks the lines. In a
program it is `navigation::nav2::check::Check::read(file)?`.
Nothing to install at all: [drop the file on this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=nav2).

**Correcting it:** `rr-nav nav2_params.yaml --fix corrected.yaml`, or the button on that page, writes the file
with what is beyond doubt set right, and says what: a misspelt name that is like only one other, numbers without
their point, quotes around them, the old way to write plugins, libraries that Nav2 loads by itself. All else
stays as it is, comments too. Look at what it lists: a setting that was ignored so far takes effect then.
Whether a number is a sensible one it cannot know, and `026` it leaves to you.

### Settings that make trouble on the way

A file can be right in all of this, and the robot still stands around. What the numbers in it do on a drive is hard to see from the
file, so we measured it: Nav2 1.3.14 with a robot in simulation, one setting changed at a time. `--check`, the page and the
action name those that made a difference again and again, with what was measured and what to write instead. They
are not mistakes, so they do not count for the end with 1, and `--fix` leaves them alone. The file that Nav2 itself brings has two:

```text
$ rr-nav nav2_params.yaml --check
Nav2 takes these, and they make trouble on the way:
  line 98, controller_server FollowPath.enforce_path_inversion: where a path turns back on itself, as into a room and out again with NavigateThroughPoses, the robot all but stands before the turn, and may give up
    better: controller_server FollowPath.enforce_path_inversion: true
    measured: into three rooms and out again, 168 s, 226 s and given up after 205 s; with true 78 s, 83 s and 90 s
  line 148, controller_server FollowPath.PreferForwardCritic.cost_weight: when the way begins behind it the robot drives backwards for a while before it turns round, or all of the way if it may drive fast, also if it sees nothing there
    better: controller_server FollowPath.PreferForwardCritic.cost_weight: 20.0
    measured: 14 m with the goal behind it took 38 to 44 s, 2 m of them backwards; with 20.0 it was 34 s and none; at 1 m/s 52 s, all of it backwards, and 20 s
```

`rr-nav nav2_params.yaml --tune tuned.yaml`, or the second button on the page, writes them into the file, with the corrections and
with your comments. **The robot drives in another way then, so look at the changes and try them.** In a program it is `Check::advice` and
`Check::take_advice`.

These settings were found in one building. Then we gave `--tune` files with them for another building that had not been used
before, with two rooms, narrower doors and tables, and drove before and after:

| In the file | Before | After `--tune` |
|---|---|---|
| As Nav2 brings it, four places in one go (3 runs) | 151 to 165 s | 125 s each time |
| As Nav2 brings it, three goals (2 runs) | 0.5 and 0.6 m backwards | none, as fast |
| `vx_max: 1.0` and nothing else, as when one wants it faster (2 runs) | 89 and 92 s, never over 0.6 m/s | **54 and 55 s**, 1.0 m/s |
| A slow robot's accelerations in the controller (2 runs) | 175 and 172 s | 91 and 92 s, with the same limits in the `velocity_smoother` |
| Inflation narrower than the robot (2 runs) | down to 0 mm from walls, 3 contacts | 17 cm |
| The same for a robot of 0.9 by 0.4 m (2 runs) | 6 and 9 cm | 13 and 15 cm, 4 to 9 % slower |
| Progress checker shorter than the robot needs, at 0.2 m/s (1 run) | 0 of 3 goals | 3 of 3 |
| Regulated Pure Pursuit with `use_rotate_to_heading: false` (2 runs) | 125 and 101 s | 87 and 81 s with `true`, which `--tune` leaves to you |

- **Nearly half of the published files have one.** Of the 35 above, 15 have at least one of these: 14 drive with MPPI and have the first two, and two
  inflate by less than their robot. After `--tune` none was left in any of them, nor in 800 files with mistakes in them,
  and nothing was wrong that was right before.
- **What it costs.** More room around things makes the way longer and slower, by a third in the first building. In doors of
  65 cm for a robot of 44 cm Nav2 gave up 1 of 15 drives, both before and after the weight for going forwards. A robot that has to
  back into bays may want that weight lower. A larger local costmap takes more of the computer.
- **What is not in it.** About ten others made no difference in our scenes, though most were tried only once: tolerances of 5 cm
  at the goal, a planner tolerance of 0.2 m, a local costmap once a second, a collision monitor that looks 3 s ahead, slow turning,
  and for the long robot `consider_footprint`. One looked bad in the first building, where four of six drives were given up with a lookahead of 1.5 m,
  and did no harm in the second, so it was left out.
- **Limits.** A robot with two driven wheels, exact odometry and a laser that sees all round, in simulation, and few runs of
  each. The numbers are from Jazzy. In the files for the other versions the same settings are named if they
  are there under the same name; drives with those versions were not made.
- `scripts/parity/settings_bench.py` makes the drives again.

### Another version, and before you change over

`--nav2 VERSION` checks for the Nav2 of ROS 2 Humble (1.1.20), Jazzy (1.3.14, if nothing is said), Kilted
(1.4.2) or Lyrical (1.5.4). With `--upgrade-from` it leaves out what is wrong already and shows only what is
different; the page above has buttons for both. This is the file that TurtleBot 4 brings for Jazzy:

```text
$ rr-nav nav2.yaml --upgrade-from jazzy --nav2 lyrical
Not in the file, and another default than before:
  bt_navigator default_cancel_timeout: 50 instead of 20
Nav2 does not start with these:
  line 16, bt_navigator error_code_names: it is error_code_name_prefixes now, without _error_code at the end of each; the node does not start with the old one
  line 62, controller_server FollowPath.motion_model: motion models are plugins in this version, and FollowPath.DiffDrive.plugin does not say which; the node does not start without DiffDrive: {plugin: "mppi::DiffDriveMotionModel"}
Nav2 takes no notice of these, and does not say so:
  line 10, bt_navigator action_server_result_timeout: Nav2 1.5.4 has no such setting, jazzy was the last with it
  line 58, controller_server FollowPath.prune_distance: Nav2 has no such setting there; PathHandler has
  ...
```

- A name that another version has is said to be of that one, not misspelt.
- `--fix` also does what only has another name or form now: `error_code_names`, which keeps the BT navigator of Kilted from
  starting, `local_costmap_topic`, plugins with `/` or `::`, the plugin that MPPI's motion model is in Lyrical, the
  corners of a polygon.
- Defaults that have changed are listed for what the file does not say, such as velocity commands
  with a time stamp (`enable_stamped_cmd_vel`), which a base has to be ready for.
- The same name can mean something else: `global_frame` of the behavior server. That is said, not changed.

The 35 published files below, changed over without another look:

| From, to | Servers that started before and do not any more | After `--fix` |
|---|---|---|
| Humble, Jazzy | 34, in 13 files | 0 |
| Jazzy, Kilted | 16, in 16 files | 0 |
| Kilted, Lyrical | 14, in 14 files | 0 |
| Jazzy, Lyrical | 30, in 16 files | 0 |
| Humble, Lyrical | 64, in 29 files | 0 |

This is about starting, not about driving: whether the robot drives as well as before is to be tried.
Code of your own is not looked at. Behavior trees are, see [the next section](#behavior-trees).

### Behavior trees

The same for the trees that Nav2 drives by, `rr-nav tree.xml --check`, with the same options, page and
GitHub Action:

```text
$ rr-nav navigate.xml --check
Nav2 does not take the tree, or a drive ends there:
  line 14, Spin spin_distance: Spin has no such port, only error_code_id, is_recovery, server_name, server_timeout, spin_dist, time_allowance
Nav2 takes no notice of these, and does not say so:
  line 8, ComputePathToPose goal: nothing in the tree writes {gaol}, nor does the navigator; it is {goal}
  line 16, Wait wait_duration: Nav2 reads only 2 of 2,5
```

It finds nodes and ports that this version does not have, ports that are missing, values that Nav2 does not
read as they are meant, variables that nothing writes or that are used for two kinds of things, wrong numbers of nodes
inside of a node, trees that are not there or use themselves, and tags that do not close. Some things that Nav2 does
silently, which we did not know before:

- **Jazzy and Kilted drive with another tree** if the one with the name `MainTree` is missing in your file:
  with the `MainTree` that they have read before, which is the default one. The drive looks normal. Lyrical does the same
  with the names of the trees that it brings.
- A number with something behind it, `2,5` or `5 s`, is read up to there. In Humble a value that is no number at all
  is taken as if it were not there.
- `_skipif` for `_skipIf`: from Jazzy on, wrong names with `_` in front are ignored.

**Before you change over:** the trees that come with Nav2 for Humble, Jazzy and Kilted, as they are, in the Nav2 of
Lyrical: it takes 26 of 38. The other 12 have nodes with another name now, such as `IsPathValid`, which is `ValidatePath`. All
38 load after `--upgrade-from VERSION --nav2 lyrical --fix`. That also writes down what was the default before and
is not any more: `RoundRobin` started again after its last recovery, and in Lyrical it only does so with
`wrap_around="true"`. Nav2 takes the old tree without a word, and gives up once each recovery was tried.

**Against Nav2:** which nodes and ports there are was asked of the libraries of each version
(`scripts/parity/nav2_trees.py`). `scripts/parity/nav2_tree_check.py` then has the real `bt_navigator` drive with a tree,
with made-up servers around it, and notes whether it takes it. Same answer as the check:

| Trees | Humble | Jazzy | Kilted | Lyrical |
|---|---|---|---|---|
| The 54 that come with the four versions, and 246 made by hand | 300 of 300 | 298 | 298 | 298 |
| 213 with a value or a script to be read | 211 | 209 | 209 | 209 |
| 150 with one mistake made at random, never seen before | 148 | 148 | 148 | 150 |

In one process Nav2 keeps trees and the kinds of variables of the files before. That is what the six
differences in the last row are: each tree in a process of its own, Nav2 agrees with the check on all. So are the two in the
first row. What the check misses in the second are scripts with variables that do not exist. Two earlier rounds with
random mistakes had shown us rules that we had missed, such as variables for the name of a service, which has to be there when the tree
is loaded; in the round before the last, 583 of 600 answers were the same before we added those.

1005 trees that `--fix` had written, corrected or changed over, went back to Nav2: 1003 times the same answer, and the other two
met the same leftovers. The 50 changed over from an older version all load.

**What it cannot know:** nodes of your own, which it names and leaves alone; files that a tree includes;
without a parameter file, whether your robot has the planners and servers that a tree asks for. Scripts (`_skipIf`, `Script`) are only looked at for an
end that is missing, not for variables that do not exist. A variable is not followed into a subtree to see
whether both use it for the same kind of thing. And a tree that loads can still be a bad one.

### The tree and the parameters together

Both files can be right and still not go together: the tree asks for a planner by a name that the parameters do not
list. Nav2 loads the tree, and each drive ends there. Give both, in any order:

```text
$ rr-nav nav2_params.yaml navigate.xml --check
navigate.xml:
Nav2 does not take the tree, or a drive ends there:
  line 8, ComputePathToPose planner_id: planner_server has no planner Gridbased, only GridBased (nav2_params.yaml line 3); a drive ends where it is asked for
  line 16, BackUp: behavior_server has no behavior backup, only spin, wait (nav2_params.yaml line 8); Nav2 does not take the tree
```

- It compares planners, controllers, goal checkers, progress checkers, path handlers, smoothers and behaviors. If the
  robot has two planners, a node has to say which; with one alone Nav2 does without.
- `rr-nav navigate.xml --with nav2_params.yaml --fix right.xml` corrects names that are like only one other. To see only
  the tree, use `--with` for the parameters. The page takes the folder with both, and the GitHub Action
  compares what it finds.
- With several parameter files it is enough if one of them has the name. What is filled in at launch
  (`$(var planners)`) is not judged.
- **From the parameters alone:** without a tree of your own, Nav2 drives by the ones it brings. They ask for
  `GridBased`, `FollowPath`, `spin`, `wait` and `backup`. If `behavior_plugins` lacks `backup`,
  `bt_navigator` does not start at all, even if you named a tree for `navigate_to_pose` and forgot
  `default_nav_through_poses_bt_xml`. A tree that is only named when launching it does not know.
- `ClearEntireCostmap` with a service name that costmaps do not have, and a selector without a default, are said without a
  parameter file.

**Against Nav2:** `scripts/parity/nav2_pair_check.py` has the real planner, controller, smoother and behavior
servers drive 10 cm with each tree. The answers compared are whether the tree is taken and whether the drive arrives.

| Pairs made at random, in each of the four versions | Same answer at once | Same once run alone | Not the same |
|---|---|---|---|
| First 60 | 230 of 240 | 6 | 4: a selector without a default, which the check now says is worth a look |
| 72 more, never seen before | 282 of 288 | 2 | 4: one tree whose second mistake, a behavior called `spn`, it did not mention; now it does, as worth a look |

What differed at first and not alone were costmaps that came too late in our test. In both rows the check is right in what it
calls wrong; the misses are one tree each. Of these trees `--fix` changed 65. Nav2 of Jazzy and Lyrical gave the
same answer as the check for 127 of 130 of them; two of the others are the tree with `spn`, and for one the
navigator of Lyrical did not come up in our test.

**None of the 35 published files** below lacks what the default trees ask for. We do not know how often this
happens on robots: we did not have pairs of such files and trees of their own to compare.

### How it knows

**Where the names are from:** Nav2 itself. `scripts/parity/nav2_parameters.py` starts every server of a version with
every plugin that comes with it, and asks for its parameters: 900 to 1300 lines with names, kinds and
defaults for each of the four. For another version run it there and give its output to
`--parameters`. What a renamed setting is called now is from the migration guides of Nav2.

**Against Nav2:** `scripts/parity/nav2_check.py` gives a file to Nav2's servers and notes which of
them do not start and which of the given names they never declared. All of it was done with all four versions:

| Files | Starts or not: same answer | Names that Nav2 ignores: found |
|---|---|---|
| Those of the 9 packages above and of Nav2 itself, 275 servers | 273 each in Humble, Jazzy, Kilted and Lyrical; the other two use plugins that were not installed | 354 of 354, 267 of 267, 294 of 294, 278 of 278 |
| 80 with one mistake made at random, never seen before | 80 each | 41 of 41, 29 of 29, 34 of 34, 37 of 37 |

600 more files with a mistake had shown 4 wrong answers for Jazzy before, which are corrected, and 44 ignored names not
found, all in one file whose list of critics is gone.

**A mistake of ours:** the first version of this check called 7 settings ignored that Nav2 does read, among them
`speed_limit_topic` of the speed filter and `flip_threshold` of the binary filter. Costmap filters only ask for
these once they are active, and we had looked before that. None of the 35 files has one of them, so that the
comparison did not show it. Now the servers are activated too. The BT navigator lists
whatever it is given, so for its names there is only the table.

**What came of it for Jazzy:** each of the 35 published files has at least one setting that Nav2 1.3.14 ignores, the
one that comes with Nav2 too (`docking_server controller.simulation_step`, which is
`simulation_time_step`). With 15 of them at least one server does not start; 7 of those are in folders
for ROS 2 Humble, whose names for plugins Jazzy no longer takes, and 8 are not.

**After correcting them:** with the 35 published files, all 35 servers that did not start for a reason that is in
the file did so then, and none that started before stopped. The two that remain lack their plugin. Of 200 more files
with a random mistake, 104 kept a server from starting; 42 of those started then, and again none
stopped. The other mistakes have to be set right by hand, since the file does not say what was there: a value or a
line that is gone, or a line too far left.

**What it cannot know:** plugins that do not come with Nav2, which it names and leaves alone; values
that are filled in at launch; whether a good value is a wise one.

## When a drive fails

`Navigator::explain` can be asked at any time, also after it has given up:

```text
No way to the goal is wide enough: the widest is 0.09 m wide at (3.98, 2.33), next to something that is not on the map, and the robot needs more than 0.44 m.
  - clear the way at (3.94, 2.00); there is one then
```

It looks at what everything else rests on first: whether scans come and with which
clock, whether they fit the map, then the robot's place, the goal, the way, and whether
the base does as it is told. A suggestion about the map is made only if there is a way
with it. A scan that does not fit is laid over the map in all headings and places within
5 m, and mirrored, to find out how the laser or the pose is wrong.

We made drives that have one known fault each, in two rooms with furniture and a door
(`parity_benchmark export --stranded`), and gave the same ones to all of Nav2 with the
parameters of `nav2_bringup`, on a made-up robot whose motion, scans and pose have the
fault (`scripts/parity/nav2_stranded.py`). The reason counts as told if words for it are
in the text; for Nav2 that is the result of the action and its log. Four cases each, a
seed not used before, 120 s at most:

| What is wrong | Nav2 told | Ours told | Ours: a suggestion that works |
|---|---|---|---|
| Goal inside furniture on the map | 0 | 4 | 4 |
| Goal under a box not on the map | 0, but 3 arrived nearby | 4 | 4 |
| Door too narrow | 0 | 4 | 1 |
| Box not on the map in the only door | 0 | 4 | 4 |
| Scans stop | 4 | 4 | — |
| Scans carry another clock | 4 | 4 | 4 |
| Laser mounted the wrong way | 0 | 3, and 1 arrived | 3 |
| Robot not where it is said to be | 0 | 4 | 3 |
| Base does not move | 4 | 4 | — |
| Base turns the wrong way | 0 | 4 | — |
| **All 40** | **12** | **39** | **23** |
| Nothing wrong | 4 arrived | 4 arrived, nothing told | — |

- **What Nav2 says.** Where there is no way it is `Failed to create plan with tolerance
  of: 0.500000`, whatever the cause. A stopped sensor or another clock shows in the
  collision monitor's warnings, 20 a second. In 1.3.14 the result's message was empty.
- **Nav2's planner takes any place within 0.5 m of the goal**, so it can drive up to a box on it. We
  allow 0.125 m and give up, with the nearest goal that can be reached.
- **On 88 more cases** (another unused seed, ours only) 2 of 80 arrived all the same, 77 of
  the other 78 were told, and 55 of 63 suggestions brought the robot to its goal. In the
  one left, a box on the goal was reported as a way too narrow next to something that is
  not on the map. All eight suggestions that failed are the other reading of a turned laser:
  that the robot stands elsewhere, which one scan cannot rule out.
- **Not found:** three faults at a time were not tested, nor a real robot. A
  symmetric room or a hall without features leaves the pose open. Too narrow a door
  mostly has no remedy. Scans that are late by a little (0.35 s) are found while
  driving with turns; this and an upside-down laser are only covered by tests.
- **Cost:** nothing worth measuring while driving; asking takes up to 0.1 s for 24 000 cells,
  and 0.3 to 0.6 s if the scan does not fit.
- **Driving is the same.** On 90 runs over three maps every state is identical to
  before. The one change concerns goals under an unmapped box: the navigator used to go
  round it for ever, since it cleared its costmap each time it had seen all sides. It now gives up.
- **Giving up soon.** Turning and going back do not help if something stands at the goal. If the laser sees it there, the
  robot waits once, as long as the longest `Wait` of its recovery (5 s), and goes on as soon as it is gone. Then it gives up
  and tells why: after 5 s where it took 14. If only the map is in the way it gives up at once. Someone who was seen to walk there is given as much time as before.
  What is worse now: someone who already stood still when the robot came and leaves after 6 to 10 s was waited for, and is
  not any more. A longer `Wait` gives more time.

### Next to Nav2 as it is

[`why_stopped.py`](ros2_integration.md#why-the-robot-does-not-get-on-under-nav2) listens to a Nav2 that is left as it is. The same kinds of drives
as above, of a seed that was not used while it was made, four each; both answers are from the same drive:

| What is wrong | Nav2 told | `why_stopped.py` told | after |
|---|---|---|---|
| Goal inside furniture on the map | 0 | 4 | 0.0 to 0.2 s |
| Goal under a box not on the map | 0, and 2 "arrived" beside it | 4 | 18 to 21 s, once it is there |
| Door too narrow | 0 | 4 | 0.1 to 0.2 s |
| Box not on the map in the only door | 0 | 4 | 1.4 to 3.4 s |
| Scans stop (3 s after the start) | 4 | 4 | 4.5 to 4.7 s |
| Scans carry another clock | 4 | 4 | 0.0 to 0.2 s |
| Laser mounted the wrong way | 0, and 1 arrived | 4, with the right angle | 1.6 to 1.8 s |
| Robot not where it is said to be | 0 | 4, with the right place | 1.6 to 1.7 s |
| Base does not move | 4 | 4 | 2.3 to 2.9 s |
| Base turns the wrong way | 0 | 4 | 3.3 to 14.8 s |
| **All 40** | **12** | **40** | |
| Nothing wrong | 4 arrived | nothing said | |

- **No other reason was named** in these 44 drives.
- **It costs** 7 to 12 % of one processor.
- **Nav2 did not get ready** in a few starts; those were repeated, as were some that we had spoiled by running two at once.
- The maps are small, the robot is made up, and the faults come from our list. Localizers that stop, servers that end and a holding
  collision monitor were only tried with a made-up Nav2. No real robot.

#### What it found by itself: poses that lead into a dead end

`NavigateThroughPoses` with five rooms and nothing in the way: of four rounds with Nav2's own parameters two were aborted (error 105), and two took 213 and
217 s, most of it standing. The path goes to a pose in a room and back out the same way, and 0.7 m before it turns the MPPI controller commands next to nothing:

```text
   29.5 s  Nav2's controller commands next to nothing (0.01 m/s on average), although there is a way: the path turns back on itself at (2.50, 6.40), 0.7 m ahead, and the controller does not get round that.
             - if the controller is MPPI, set its enforce_path_inversion to true (FollowPath in controller_server)
             - send the robot to one place after the other, as FollowWaypoints does, and not through all at once
```

With that one parameter three of three rounds arrived, in 117, 123 and 126 s; with `FollowWaypoints` they take 124 to 126 s.

### When two things are wrong at once

A laser mounted the wrong way used to hide that the goal was inside a cupboard: that was
only told once the laser was put right. Now what comes later is looked at as it would be
with the first suggestion for all before it, as far as the last scan tells:

```text
The scan does not fit the map: 17 % of its points lie on walls. The robot is not where it is said to be, or the sensor or the map is not as given.
  - turn the sensor's mounting by -114 deg: 100 % of the points fit then
  - tell the localizer that the robot is at (1.19, 1.29) with heading -47 deg: 100 % of the points fit there
The robot cannot stand at the goal: it is inside something on the map.
  - use (5.03, 1.28), the nearest goal that can be reached
These are wrong at once: it takes the first suggestion for each of them.
```

120 drives with two of the ten faults above, three for each of the 40 pairs that go
together (`parity_benchmark export target/parity --double-stranded --queries 120 --seed 7`,
a seed not used before). The first suggestion for each reason was followed, what has none
(a dead base, stopped scans, a door too narrow for any radius) was repaired, and the drive done again:

| | Before | Now |
|---|---|---|
| Both told at once | 13 | 71 |
| Arrives after asking once | 15 | 71 |
| after asking twice | 98 | 44 |
| after asking more often | 2 | 2 |
| Does not arrive after asking four times | 5 | 3 |
| Something told that is not wrong | 1 | 1 |

- **Most of the other 49 cannot be told at once**, since the robot has not met the second fault yet: a box on
  the goal behind a door it did not get through, or a base that was never told to move because no
  scan came. The second question finds those.
- **If nobody knows where the robot is**, only the goal is looked at, on the map alone.
- On drives with one fault what is told is as before.

All of Nav2 got 40 more such drives, one of each pair and another unused seed (`--queries 40 --seed 31`,
then `nav2_stranded.py --double`), judged as above by the words in the text:

| | Nav2, result and log | **ours**, asked once |
|---|---|---|
| Both told | 2 | **27** |
| One told | 17 | 13 |
| None told | 21 | **0** |

| What is wrong (8 drives each) | Nav2 told | Ours told |
|---|---|---|
| Goal inside furniture on the map | 0 | **8** |
| Goal under a box not on the map | 0 | 0 |
| Door too narrow | 0 | **8** |
| Box not on the map in the only door | 0 | **7** |
| Scans stop | 8 | 8 |
| Scans carry another clock | 8 | 8 |
| Laser mounted the wrong way | 0 | **8** |
| Robot not where it is said to be | 0 | **8** |
| Base does not move | 5 | 6 |
| Base turns the wrong way | 0 | **6** |

- **Nav2 is as good for sensors:** scans that stop or carry another clock show in its log each time,
  also with something else wrong. Its two cases with both told are those with a base that does not move.
- **Neither tells of a box on the goal** when something else is wrong as well: ours tells the other fault
  first, and the box when asked again.
- In all 40 neither arrived. Those in which ours arrives in spite of the faults were not taken.
- For Nav2 `Failed to make progress` counts as telling that the base does not move, though it logs that
  for other reasons too. Two drives in which Nav2 did not start up were done again.

### The same drive again

`navigation::record::Recorder` stands in for a `Navigator` and writes down the
parameters, map, goals, scans and states it gets, with the commands it gave. `Replay`
gives them to a new one, and tells for each command whether it is the same, bit for bit.
That needs no simulator, no robot and no ROS, and works in a debugger or a test:

```bash
NAVIGATOR_RECORD=drive.rrnav ros2_nodes/navigator_node/target/release/navigator_node
cargo run --release -p rust_robotics --example replay_drive --features "planning,control" -- drive.rrnav
```

Two drives of the node with real ROS messages, recorded this way, gave the same 161 and 528 commands in
another program. It is exact for the same version on the same kind of computer. With
other parameters (`Replay::with`) the robot still moves as it did, so that answers what
would have been done at a moment, not how the drive would have ended.

### Looking at it in the browser

[Drive Replay](https://rsasaki0109.github.io/rust_robotics/playground/?tab=replay) in the
playground opens such a file, by dialog or dropped on the page. It shows map, scans, path
and robot at any moment, what the robot was doing over time, and what `explain` says, with
the places marked. The page runs the same Rust code; the file is not sent anywhere.
Four failing drives are built in, and there the suggestions can be tried with a click.

A browser rounds differently from the robot's computer, so many commands differ in the
last digits, which the page says. This did not change the outcome: 44 drives
(`parity_benchmark export --stranded --queries 44 --seed 7`, which also keeps the
recordings) ended the same way in Chromium, with the same text for the reason. In 37 no
command differed by more than 0.00002 m/s or rad/s, but in three single ones did by up to 0.2 m/s
and 0.8 rad/s. Drives of one to two minutes opened in 1 to 54 s without a graphics card, and can
be looked at meanwhile. Reasons are asked for when the status changes, every 5 to 40 s
while the robot stays in one place, and at the end.

The start of a file has a checksum, so that a broken one is told instead of believed.

## Zones

Places to keep out of and places to go slowly in, though nothing is there to see:

```rust
let mut zones = Zones::new();
zones.add_keep_out_area(&corners)?;
zones.add_slow_area(&others, 0.2)?; // m/s
navigator.set_zones(zones)?; // or Zones::from_nav2("nav2_params.yaml")?
```

`from_nav2` takes the parameter file of Nav2's filters with the masks that it names, so
zones drawn for Nav2 can be used as they are. They may change at any time, are kept in
recordings, and `explain` tells which one shuts the way and whether there is one without it:

```text
There is no way to the goal: it is closed by a zone to keep out of at (2.83, 2.62).
  - take away the zone to keep out of at (3.10, 2.00); there is a way then
```

25 drives in rooms with furniture, five of each kind and a seed not used before, with the
same masks and parameter files for all (`parity_benchmark export target/parity --zones
--queries 25 --seed 2`, then `nav2_stranded.py --zones`). Nav2 1.3.14 is set up as in its
tutorials, and once more with what its options offer: an inflation layer after the
keepout filter, `override_lethal_cost`, and the speed filter in the local costmap:

| | Nav2 | Nav2, more set up | **ours** |
|---|---|---|---|
| Zone to keep out of on the way: arrived | 5 of 5 | 5 of 5 | 5 of 5 |
| its body reached into the zone by up to | 0.21 m | **0** | **0** |
| median time | 25.0 s | 26.6 s | **20.4 s** |
| Slow zone, 0.2 instead of 0.5 m/s: arrived | 5 of 5 | 5 of 5 | 5 of 5 |
| fastest in it | 0.50 m/s | 0.50 m/s | **0.18 m/s** |
| way in it driven too fast, median | 0.35 m | 0.15 m | **0** |
| Robot starts in a zone to keep out of: arrived | 0 of 5 | 0 of 5, or 5 | 5 of 5 |
| Goal in such a zone: told | 0 of 5 | 0 of 5 | **5 of 5** |
| Only door closed by one: told | 0 of 5 | 0 of 5 | **5 of 5** |

- **Keeping out.** Nav2 keeps the robot's centre out, unless zones are inflated. We keep the whole robot out.
- **Slowing down.** Nav2 slows down once it is in the zone and its costmap has been updated. We brake before it.
- **Starting inside.** With `override_lethal_cost` alone Nav2 left the zone and arrived in all five. With
  the inflation as well it got out and then stood still in the margin around the zone. So one
  has to choose; we need neither option.
- **What Nav2 says** is `Failed to create plan with tolerance of: 0.500000` in the last two rows. Its filters'
  messages that a mask has arrived come in every drive and do not count.
- **On 200 more cases** (`--queries 100` with seeds 3 and 4, ours only) it arrived in all 120 that can be
  solved, never with its body in a zone nor too fast in a slow one, and named the zone in the other 80. Two of
  the first 100 had failed: costs in a zone hid a wall in it, which is mended.
- **Not every run of Nav2 is alike.** Three of the 25 with more set up did not start and were
  repeated. In a run while the computer was also compiling, one that arrived otherwise gave up.
- **Limits.** This is no safety function. Slow zones count for the robot's centre, as in Nav2. Masks have to
  be PGM or PNG images; 108 PNG maps of 18 kinds were read cell for cell as `map_server` does. Shades between free and closed count as costs nearby, but not in the graph for
  far routes on large maps. After a change, that graph is made anew, which takes seconds on a very large map.
  There is no counterpart to Nav2's binary filter.

## Robots that are not round

A robot that is longer than wide fits through a door in one heading and not in another.
`NavigatorConfig::footprint` takes its corners, also as Nav2 writes them:

```rust
let footprint = Footprint::from_nav2("[[0.45, 0.25], [0.45, -0.25], [-0.45, -0.25], [-0.45, 0.25]]")?;
let config = NavigatorConfig { footprint: Some(footprint), ..Default::default() };
```

That is all there is to set. The planner then knows the heading in every cell, and the robot
turns where there is room, backs out of a dead end and into a bay. `explain` tells what a
round robot would not run into, with changes that were tried:

```text
The robot cannot get round at (3.78, 1.98): the way is wide enough, but not for turning there, next to something that is not on the map.
  - clear the way at (3.59, 2.33); there is one then
  - use (3.88, 1.93), the nearest goal that can be reached
```

50 drives, ten of each kind, of robots 0.7 to 1.1 m long and 0.4 to 0.6 m wide, half of which
turn about a point behind their middle (`parity_benchmark export target/parity --long
--queries 50 --seed 5`, a seed not used before, then `nav2_stranded.py --long` and `--long
--careful`). Every one can be solved with 3 cm to spare. Nav2 1.3.14 once has its shipped parameters
with the `footprint`, and once what its documentation advises for such robots: the state lattice
planner, MPPI that looks at the footprint, and more inflation. We also turned off the
critic that prefers going forwards, after Nav2 had failed at bays with it:

| Arrived, and median time | Nav2 | Nav2, set up with care | **ours** |
|---|---|---|---|
| Door narrower than the robot is long | 10 of 10, 19.8 s | 10 of 10, 22.0 s | 10 of 10, 19.4 s |
| Alley with two right angles | 10 of 10, 35.1 s | 10 of 10, 41.1 s | 10 of 10, 32.4 s |
| Starts nose first in a dead end | 10 of 10, 31.3 s | 9 of 10, 25.1 s | 10 of 10, 26.0 s |
| Goal in a bay, nose or tail first | 6 of 10, 21.6 s | 10 of 10, 32.3 s | 10 of 10, 26.4 s |
| Furniture, some of it not on the map | 10 of 10, 22.1 s | 10 of 10, 27.6 s | 10 of 10, 23.8 s |
| Drives in which it ran into something | 3 | 0 | 0 |

- **Set up with care, Nav2 does about as well.** What differs is that we need the corners and
  nothing else. With the footprint alone Nav2 did not get into any of the four bays tail first.
- **How Nav2 ran.** With the footprint alone two drives ran at a time, and those that failed were repeated
  alone; one arrived then. Set up with care all ran alone. Its one failure was `Start occupied`.
- **On 800 more drives**, ours only (seeds 2, 3, 6 and 7, 200 each), it arrived in 797. Seeds 2 to 4 were
  used while this was made, 6 and 7 were not. One of the three that failed touched a wall and gave up, one gave
  up in a dead end, and one was still going to and fro in an alley after 120 s; left alone it got there after 371 s.
- **Limits.** Differential drive only. Room is known to about 2 cm, so where less than 3 cm are left
  it may not find a way that exists. An update takes 1.6 ms in the median, about as for a round robot.
  Nothing here moved (the next section has people), and it has not driven a real robot.

### Among people

40 drives of such robots, ten of each kind, among people who walk at 0.3 to 0.8 m/s and never
give way; who runs into the robot stands for a second and turns round (`--long-people --queries 40
--seed 9`, then `nav2_stranded.py --long-people --jobs 1`, also with `--careful`; that seed was not
used to choose anything). The robots drive at 0.5 m/s at most, so not every contact can be avoided.

| | Nav2 | Nav2, set up with care | **ours** |
|---|---|---|---|
| Arrived | 37 of 40 | 33 of 40 | 38 of 40 |
| Arrived without touching anyone or anything | 6 of 40 | 5 of 40 | **23 of 40** |
| – across a room with three people | 0 of 10 | 0 of 10 | 6 of 10 |
| – along a corridor with two people | 0 of 10 | 1 of 10 | 4 of 10 |
| – through a door, people on both sides | 5 of 10 | 3 of 10 | 9 of 10 |
| – out of a dead end, two people pass its mouth | 1 of 10 | 1 of 10 | 4 of 10 |
| Touched someone while moving, times in all | 97 | 70 | **26** |
| Someone walked into it while it stood | 17 | 11 | 1 |
| Median time | **28.2 s** | 37.7 s | 36.4 s |

- **Ours touches people less, but is not safe among them:** 17 of 40 drives still had a contact or
  did not arrive. Nav2 with its shipped parameters is quicker.
- **On 600 more drives**, ours only (seeds 1 to 4 and 15 to 20, 60 each), it arrived in 572, 367 of them without a contact.
- **What did not help.** Many contacts are grazes of a centimetre or two, and in others the person had just
  turned round and was expected elsewhere. We tried some 25 changes: looking further ahead, a higher price for
  coming near, more room, more ways to dodge, a better guess of where a person's middle is. The
  best one had 44 of 60 drives without a contact, against 37 before, but on 120 other drives it had 68 against
  72 and arrived less often (109 against 115).
- **Nor did another design.** Commands that leave a way out whether people go on, stop or turn back, and waiting where
  the way ahead would meet someone, had 156 of 240 drives without a contact against 147 before, but on 360
  others 216 against 220: 47 better, 51 worse. None of all this was kept; `Navigator` is as it was.
- **How much there is to gain.** Told where everyone really is and how fast, that design without the waiting
  had 167 of 240, and told all that they will do, 175. Better sensing and prediction alone would therefore not bring it
  near 240 either: they walk faster than the robot can get away, and in the corridor there is often no room to pass.
- Nav2 did not come up in one drive of each set, which was repeated.

## Without a map

Before a robot can navigate, somebody drives it through the whole building with a joystick
and saves the map. With Nav2 that is SLAM Toolbox, or it takes a package for exploring from
somewhere else. `navigation::explore::Explorer` does it with nothing but odometry and laser scans:

```rust
let mut explorer = Explorer::new(ExplorerConfig::default())?;
while explorer.status() != ExplorerStatus::Finished {
    explorer.observe_scan(&scan); // where the sensor is by odometry
    let command = explorer.update(&state);
}
explorer.map().write("map.yaml")?; // for map_server, too
println!("{}", explorer.report());
```

```bash
cargo run --release -p rust_robotics --example headless_explore --features "planning,control,slam" -- map.yaml
```

On a robot with ROS 2 it is [one environment variable](ros2_integration.md#exploring) for `navigator_node`, which
then goes on with goals on its own map, without AMCL.

Or [watch it on this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=explore).

- **Where next.** To where it will see the most unknown ground for the way there. If that has
  been seen on the way, or turns out to be shut, it chooses anew at once.
- **The map** is a pose graph that is corrected when a place is recognized. The robot goes on
  driving while the new map is drawn, and does not jump on it.
- **People** who walk about are left out of the map.
- **At the end** it comes back, and says which openings it could not look into and why. With
  `area` it does not go out by an open door.

Simulated offices of 22 to 30 rooms on 560 to 760 m², a laser with 8 m range and 1 cm noise, and
wheels by which it would have been up to 12 m off at the end. Four buildings, one drive in each:

| | |
|---|---|
| Finished and came back, without touching anything | 4 of 4 |
| Ground on the map | 97 to 98 % |
| Position on the map off by, each building's average (root mean square) | 0.02 to 0.04 m |
| at most | 0.09 m |
| Time | 20 to 31 minutes, 430 to 680 m |
| Then six goals in each on its own map, with nothing but odometry and scans | 24 of 24, off by 0.15 m at most |

- **Going back on purpose did not help.** `revisit_after` sends it to a known place when it has not
  recognized any for long, the usual idea of active SLAM. When we tried, the map came out no
  better (off by 0.07 instead of 0.06 m; our SLAM was less exact then), so it is off by default. The way through the
  rooms leads past known places often enough.
- **Limits.** Simulation only, and only on such floors: straight walls, no glass, no long halls without
  features. Drawing the map anew takes up to 0.3 s in one update of a building of this size when four such
  robots share one computer.

### Next to SLAM Toolbox, Nav2 and explore_lite

The usual way to do this in ROS 2 is Nav2 with SLAM Toolbox and
[explore_lite](https://github.com/robo-friends/m-explore-ros2). We let them map six of our buildings of 6 and
10 rooms (150 and 240 m²), one drive each: the same simulated robot, wheels and scanner, Nav2 1.3.14 and
SLAM Toolbox 2.8.5 of Jazzy with the parameters they come with, `ros2 launch nav2_bringup bringup_launch.py
slam:=True`, in real time. Ours is `navigator_node`, over the same topics, in real time as well. [How to run it](../scripts/parity/README.md#exploring-without-a-map).

| Average of 6 buildings | SLAM Toolbox + Nav2 + explore_lite | RustRobotics |
|---|---|---|
| All explored | 6 of 6 | 6 of 6 |
| after | 16.7 minutes | **10.2 minutes** |
| Came back to the start | 2 of 6 | **6 of 6** |
| Touched something | 0 | 0 |
| Ground on the map | 96.0 % | **97.6 %** |
| Position while driving off by (root mean square) | 0.041 m | **0.023 m** |
| at most | 0.15 m | **0.11 m** |
| CPU time, all of it | 557 s | **49 s** |
| Then six goals in each on its own map | not tried | 36 of 36, off by 0.16 m at most |
| Our SLAM on what *their* robot saw: off by, average of 6 | 0.041 m | **0.021 m** |
| at most | 0.15 m | **0.09 m** |

These are our third drives. In the first two rounds the robot lost its way once on its own map, along a corridor, and
once it backed into a corner and stayed there. Both are mended, with a test for each, and the table was measured
after that, in the same buildings. Ten more, without ROS, went without a fault, 60 of 60 goals included.

- **explore_lite as it comes** did worse, so the table has `blacklist_reached` set, which its README advises.
  Without it, two of the six went to the same spot over and over and never finished, one never left the start, and
  one map was off by up to 0.68 m.
- **It did not come back** in four of six because explore_lite cancels all goals at the end, at times also the one
  to go back that it has just sent.
- **CPU time** is not only a matter of the algorithms. Theirs has ten servers and the messages between them, ours is
  one node, which publishes less: no costmaps to look at, and the map every 2 s. The library without ROS takes 34 s. SLAM
  Toolbox by itself took 30 s, our SLAM 10 s on the same scans.
- **We have the home advantage**: the buildings, the scanner and the tuning of the explorer are ours, there were only
  six drives, and nobody tuned Nav2 for them. Each has a fault or two that a user of theirs may have fixed at home.
- **It found faults of ours.** On their first drives SLAM Toolbox was more exact than we were in three of five.
  See [what was wrong](datasets.md#the-other-side-of-a-wall).

### On records of real robots

So far this was simulation. `scripts/recorded_robots/slam.py` gives the scans and the odometry of 11 public records
of three real robots to our SLAM and to SLAM Toolbox: a warehouse robot of Magazino, a PR2 in offices and a
Pioneer in a hall. [How to run it](../scripts/recorded_robots/README.md#maps-and-positions).

Where a robot came back to a place, two scans half a minute or more apart tell how it really moved between them.
Off by, mean and most:

| Record | Compared | Odometry | SLAM Toolbox | RustRobotics |
|---|---|---|---|---|
| Magazino, corridor of 80 m and back, front laser | 83 | 47 m | 50 cm, 58 cm | **2.5 cm, 5.5 cm** |
| the same drive, rear laser | 85 | 41 m | 32 cm, 42 cm | **1.3 cm, 2.1 cm** |
| PR2, 170 m | 1 | 64 cm | 12 cm | **5.3 cm** |
| PR2, 113 m | 2 | 2.4 cm | 2.3 cm, **2.8 cm** | 2.1 cm, 3.7 cm |
| PR2, 75 m | 30 | 2.9 cm | 3.3 cm, 21 cm | **1.5 cm, 5.0 cm** |
| PR2, 110 m | 85 | 2.1 cm | 2.1 cm, 4.9 cm | **1.1 cm, 2.5 cm** |

Motion capture watched the Pioneer. Off by, mean, with the two faults that
[the check of the robot](ros2_integration.md#is-the-robot-ready) finds in these records put right, and as recorded:

| Drive | Odometry | SLAM Toolbox | RustRobotics | As recorded: SLAM Toolbox | RustRobotics |
|---|---|---|---|---|---|
| 1 | 12.7 cm | 4.4 cm | **3.0 cm** | **7.1 cm** | 7.8 cm |
| 2 | 19.0 cm | 2.2 cm | 2.0 cm | 15.6 cm | 15.8 cm |
| 3 | 35.9 cm | 4.2 cm | 4.3 cm | 14.5 cm | 14.7 cm |
| 4 | **1.9 cm** | 6.8 cm | 2.6 cm | 14.9 cm | **10.0 cm** |

So a clock that is 0.26 s late does more harm than the choice between the two.

Then the robot's place on a finished map, that of drive 2, with
`navigation::locate::Locator` next to AMCL (`nav2_amcl`), both told where they begin. Off by, mean and 95 % below:

| Drive | Map made by | AMCL | RustRobotics |
|---|---|---|---|
| 1 | ours | 6.3 cm, 12.8 cm | **3.6 cm, 6.3 cm** |
| 1 | SLAM Toolbox | 6.8 cm, 13.5 cm | **3.9 cm, 7.1 cm** |
| 3 | ours | 8.0 cm, 17.1 cm | **3.8 cm, 7.1 cm** |
| 3 | SLAM Toolbox | 8.4 cm, 17.6 cm | **3.8 cm, 6.3 cm** |
| 4 | ours | 5.7 cm, 18.7 cm | 5.7 cm, **8.5 cm** |
| 4 | SLAM Toolbox | 5.3 cm, 16.6 cm | **4.7 cm, 7.6 cm** |

- **These are replays.** Nothing was driven by our commands.
- **All have the settings they come with**, and nobody tuned SLAM Toolbox or AMCL for these robots. SLAM Toolbox takes
  a scan every half second by default, ours takes each. A pose is what was known before the next scan came.
- **CPU time** for a record of the PR2 or Magazino is 3 to 13 s with ours, 5 to 15 s with SLAM Toolbox: as much on the
  80 m corridor and back, less on all others. On the short ones of the Pioneer it is 0.1 to 0.3 s against 2 to 3 s.
- **It found faults of ours**, and we mended them on the records of the Pioneer, so the numbers there flatter us. Our
  maps put a far wall up to 9 cm beside its place, and the gaps between the beams wiped out legs of chairs.
  On such a map our own localization was worse than AMCL in two of three drives.
- **In simulation the change made no difference to the SLAM**: given the same drives through offices, the versions before
  and after are off by the same to a tenth of a millimetre, 2.5 to 3.0 cm (root mean square). The table of the
  section above was measured before the change.
- On two of the records, one of each larger robot, no place was seen again, so nothing can be said about them.

To make a map while somebody else drives, call `Explorer::look_on` in place of `update`.

Where is the robot, if nobody says so? `Locator` was started at 507 moments of these records and of drives through
eight simulated offices, each on a map from another drive or, for the offices, on its own. It found the right place
467 times, mostly at once or within a metre of driving, in the offices after 2.5 m (median) and at most 16 m. It
never took a wrong place for the right one. 40 times it had not found out within a minute, 26 of them in a hall
that had been rearranged since the map was made. On maps of *other* buildings, where any answer is wrong, it
gave one in 6 of 153 tries.

### Under Nav2, in place of AMCL and SLAM Toolbox

[`locator_node`](ros2_integration.md#locator_node) is for those who keep Nav2 and want only this part. Nav2 1.3.14 of
Jazzy drove in three simulated offices of six rooms, in real time and with the parameters it comes with, and knew where it
was from the one or the other ([how](../scripts/parity/README.md#nav2-without-amcl-and-slam-toolbox)).
The numbers are how far off that pose was at each moment. Averages of the three, the worst of all for "at most":

| While the map is made, 19 goals each | SLAM Toolbox | `locator_node` |
|---|---|---|
| Goals reached | 57 of 57 | 57 of 57 |
| Position off by (root mean square), at most | 8.0 cm, 13.8 cm | **3.7 cm, 6.7 cm** |
| Heading off by, mean | 0.6° | **0.1°** |
| Walls on the map are off by, mean | 4.0 cm | **2.1 cm** |
| CPU time for 3.5 minutes | 6.0 s | **4.2 s** |

| On the true map, 4 goals each | AMCL | `locator_node` |
|---|---|---|
| Goals reached | 12 of 12 | 12 of 12 |
| Position off by (root mean square), at most | 13.7 cm, 41.4 cm | **0.9 cm, 2.6 cm** |
| Heading off by, mean | 1.1° | **0.1°** |
| CPU time for 4 minutes | 11.1 s | **4.4 s** |

- **It is a simulation of ours**, with wheels that slip and noise on the ranges, but nothing moves and the map is true to
  the walls. On records of real robots (above) the difference is smaller: 4 to 6 cm against 5 to 8 cm.
- **Nav2 drives no faster with it.** Both needed the same time on average within a few per cent, but for one drive in
  which Nav2 stood 33 cm beside its goal for 40 s, with the right pose; driven again, it did not.
- Nothing was touched in any drive. No real robot has driven with it.

### A map that is no longer right

Shelves are moved, a wing is added, and the map stays as it was. AMCL can only drive on with it. SLAM Toolbox goes on
with a map if its pose graph was saved beside the picture, and if somebody says where the robot is.
`Explorer::going_on`, and [`locator_node` with `new_map:=`](ros2_integration.md#when-the-building-has-changed), take
the picture alone, from whatever program, find the robot on it, and write a new map in the same coordinates.

Three simulated offices, of which one half had been mapped. Then all desks and cupboards were moved, and the robot went
through the whole office, past people in the corridors ([how](../scripts/parity/README.md#going-on-with-a-map-after-the-furniture-was-moved)).
SLAM Toolbox 2.8.5 was given its pose graph and the exact pose at the start. Averages of the three:

| | SLAM Toolbox | SLAM Toolbox, "lifelong" | RustRobotics |
|---|---|---|---|
| Where the robot is | told | told | found after 4 to 5 s |
| Free ground that is on the new map | 94.2 % | 92.7 % | **97.4 %** |
| Moved furniture that is gone from where it was | 96 % | 91 % | **99 %** |
| Moved furniture that is drawn where it is, of all its sides | **53 %** | 51 % | 52 % |
| Cells with something where nothing is, as traces of people | 76 | 810 | **5** |
| Position off by, mean, at most | **4.2 cm, 9.6 cm** | 8.7 cm, 50 cm | 6.9 cm, 14.1 cm |
| The same after laying the whole track on the truth, mean | 2.4 cm | 9.3 cm | **2.3 cm** |
| CPU time for 6 minutes | 10.3 s | 12.3 s | **4.1 s** |

- **SLAM Toolbox knew better where the robot was in the office.** The form of both maps is equally good, but ours lay 3 to
  7 cm beside the true one. Some of that is from the first seconds of the first drive, when somebody walked
  in front of the robot. Then the old map stays where it is, on purpose: goals and zones on it are to hold.
- **About half of the sides of the furniture** is all that could be seen from the way; a map made anew shows as much.
- Told to go on ten times, each time with the map from the last, the maps got no worse (3 offices).
- **On records of a real robot** (the Pioneer above, in a hall that was rearranged between two of the days) it was found
  in all of six tries, after at most 23 s, and was off by 2.4 to 6.8 cm by motion capture. The boxes that had been
  taken away were gone from the map. On maps of other buildings it was not found in three of three tries, as it should be.
- A new room may look like one that is on the map. As long as it is not sure it compares all that it has seen with both.
- No real robot has done this under Nav2 yet.

### Errands that go on by themselves

"Fetch a box from the shelf" is more than a goal. Nav2 says that it has arrived, not whether there is a box on the
robot. [`routine.py`](ros2_integration.md#errands-that-go-on-by-themselves) stays on top of Nav2, and does steps again
or in another way when something goes wrong. Here the real Nav2 1.3 of Jazzy drives a simulated robot in all three columns, with the
parameters it is shipped with; the goals come from `routine.py`, or from Nav2's own waypoint follower with its default
behavior tree. There is a second shelf with boxes. Mean seconds of two drives each
([how](../scripts/parity/README.md)):

| What goes wrong | Waypoints: shelf, home | Waypoints: both shelves, home | `routine.py` |
|---|---|---|---|
| Nothing | 47 | 59 | **46** |
| The first shelf is empty | no box, and says "done" | 59 | **58** |
| A door on the way is shut | **65** | 77 | **65** |
| The box falls off on the way home | no box, and says "done" | no box, and says "done" | **80** |
| Something stands in front of the first shelf | no box | 231 | **95** |
| Came home with a box | 4 of 10 | 8 of 10 | **10 of 10** |

- **Driving is Nav2's in all of them.** The shut door was dealt with by Nav2 alone, no worse without us.
- **Where the time goes with a blocked shelf:** Nav2 itself goes on trying for some minutes. `within: 60` in the file of
  the routine cuts that short; without it `routine.py` was as slow as the waypoints.
- **What is not fair about it:** the waypoint follower is not meant to look after a load. A behavior tree
  written for this errand could do the same as the routine, but Nav2 comes with no node that reads a sensor like this one, so
  that takes a plugin in C++. We did not write one to compare with.
- Two drives each are few, the place of the robot was exact, and boxes got onto the robot by themselves. **No real
  robot has done this.** The same with an arm is [here](moveit_parity.md#on-top-of-moveit).

### With an arm on it

A Panda on a round base takes a box from a table to a desk, told by
[one file](../ros2_nodes/launch/routine_mobile_example.yaml). The real MoveIt 2.12 moves the arm. The real Nav2 drives, or
[`navigator_node`](ros2_integration.md#navigator_node) in its place with the same `nav2_params.yaml`. Next to it the same calls to Nav2 one after the
other, as in a script that ends when one of them fails, and is then started from the beginning until 400 s are over
([how](../scripts/parity/README.md)). Mean seconds of the runs that ended with the box on the desk:

| What goes wrong | Script, again if it fails, Nav2 | `routine.py`, Nav2 | `routine.py`, `navigator_node` |
|---|---|---|---|
| Nothing | 3 of 3, 63 s | 6 of 6, 63 s | 6 of 6, **52 s** |
| The box is put on another table as the robot comes near | 3 of 3, 86 s | 6 of 6, 78 s | 6 of 6, **73 s** |
| The box is moved by a hand's breadth as the hand comes near | none, and says "done" | 6 of 6, 66 s | 6 of 6, **55 s** |
| The box falls on the floor on the way | none, and says "done" | 6 of 6, 92 s | 6 of 6, **74 s** |
| Something stands on the desk where the box has to go | none | 6 of 6, 68 s | 6 of 6, **58 s** |
| Something stands where the robot has to be at the table | none | 4 of 6, 128 s | **6 of 6**, **63 s** |
| Box on the desk | 6 of 18 | 34 of 36 | **36 of 36** |

- **The two failures:** the robot drove into the gap of 35 cm between table and obstacle, and Nav2's controller did not get it out again
  ("Failed to make progress"). The routine sent it to the other sides of the box in vain, gave up after four minutes, and said so.
  `navigator_node` waits there for 5 s, says that something stands at the goal, and the routine takes the next side. In the first runs it
  also turned and went back before it said so, and took 73 s; the last row was measured anew in the same six rooms.
- **Tuned before:** three earlier runs of each kind showed that places beside the obstacle were too close to it, and that Nav2's
  goal tolerance of 0.25 m is too much for the arm. It is 0.1 in all columns.
- **Where ours was slower at first:** in its first run without trouble `navigator_node` took 76 s. It stopped some 20 cm short of the table
  and turned to and fro there. That was mended with runs in two of the six rooms. Three of the rooms were used only after that, for both: 18 of 18
  with `navigator_node` and 18 of 18 with Nav2, 52 s and 64 s if nothing goes wrong.
- **The script does no better with `navigator_node`:** 6 of 18. It does not look whether the box is still there.
- **What is not fair about it:** a script that looks into its hand and at the box would do better. That is what the facts in the file are.
- **What was made easy:** the place of the robot and of the box was exact, and the box stands upright after its fall. Nav2 did not
  start in some runs with three at a time on one computer; these were done anew, two of them with the computer to itself. **No real robot has done this.**

### Programs made for Nav2

Nine programs come with `nav2_simple_commander`, to copy from. We ran them as they are, on the `depot` map that they were made for,
with `navigator_node` in place of Nav2 and with all of Nav2 (Jazzy, `bringup_launch.py`, AMCL;
[how](../scripts/parity/README.md)). One run each with a simulated robot, seconds from setting off to the end of the program:

| Program | Nav2 | `navigator_node` |
|---|---|---|
| `demo_security`, one round of five places | 136 s | 131 s |
| `demo_inspection`, ten waypoints and back | 156 s | 155 s |
| `demo_picking` | 55 s | 59 s |
| `example_nav_to_pose` | done | done |
| `example_nav_through_poses` | done | done |
| `example_waypoint_follower` | done | done |
| `demo_recoveries`, there, backwards, round and back | 47 s | 49 s |
| `example_follow_path` | done | done |
| `example_assisted_teleop`, 20 s | done | done |

- **Before**, all nine waited for ever in `waitUntilNav2Active()`.
- **The three examples** give up their goal after a while and go back, 18 or 35 s after the start, so that their times say nothing.
- **Through several poses** Nav2 drops a pose once the robot is within 0.7 m of it, also if there is a wall between. Here it is 0.5 m
  along the way.
- **It tells more:** which pose or waypoint could not be reached, and why, is in `error_msg`. So it is for a way that is only asked
  for (`ComputePathToPose`, `ComputePathThroughPoses`): what closes it, where, and the nearest goal that can be reached.
- **Along a given path** (`FollowPath`) it drives to the end also if the path ends where it begins or crosses itself. If something
  closes the path it gives up after 10 s without getting on and says where; it does not look for another way, as Nav2 does not.
- **`BackUp`, `DriveOnHeading` and `Spin`** go as far as there is room, wait 3 s for what is in the way, and then give up. Nav2 gives
  up as soon as something is within the next two seconds. Here they also end a drive that is under way, and the other way round.
- **What is different:** a goal by another action replaces the one before.
- **What was easy:** nobody in the way, exact odometry. In two runs of `demo_recoveries` with others on the same computer AMCL
  took no first pose and Nav2 never set off; with the computer to itself it was done.

### Places that cannot be reached

One of five places is in a room without a door. Before it sets off, `navigator_node` looks at the way to each, and says which
cannot be reached, why, and what would help:

```text
The robot goes to the others.
waypoint 3 of 5 cannot be reached: From (2.50, 1.50) to (7.50, 1.50): There is no way to the goal: it is closed by something on the map at (3.98, 2.98).
```

`NAVIGATOR_UNREACHABLE` [chooses](ros2_integration.md): not set off (`refuse`), go to the others (`skip`), or go and see (`try`). If it is not
set, it ends as with Nav2: waypoints are left out, and through poses the robot does not set off. In Rust it is
`Navigator::unreachable`, and what to do with the answer is up to you.

We sent a simulated robot round five rooms, with Nav2 (Jazzy, `bringup_launch.py`, its own parameters) and with `navigator_node`
([how](../scripts/parity/README.md)). Two runs each, seconds until whoever asked can know that it is the third place:

| The third place is | Nav2, waypoints | here | Nav2, through poses | here |
|---|---|---|---|---|
| in a room without a door | 122 to 123 s | **0.2 s** | gives up after 17 s, does not say which | **0.2 s**, and which |
| inside a block | 120 to 133 s | **0.1 s** | gives up after 18 s, does not say which | **0.1 s**, and which |
| off the map | 104 to 105 s | **0.1 s** | 0.1 s, does not say which | 0.1 s, and which |
| behind a door that is shut, but open on the map | 123 to 128 s | 106 to 108 s | gives up after 106 and 196 s, does not say which | after 57 to 58 s, and which |

- **The whole round** with the room without a door, to waypoints: 88 s here, 122 to 123 s with Nav2, which
  spends 15 to 18 s on trying, and is slower on the way too.
  Neither drove for nothing: through poses 0.3 m with Nav2 and 0 m here. What is saved is time.
- **Set to `try`,** as it was before, `navigator_node` took 99 to 100 s for that round, and through poses it drove 9 m before it gave up.
- **A door that is shut for now** does not count as unreachable: the robot goes there, as it may be open by then. With one that opened
  after 15 s it went to all five places, 4 of 4. Nav2 did so 3 of 4 times.
- **With nothing in the way** Nav2 failed in one of two runs through the poses, and took 183 s in the other (89 s here): its controller
  got stuck several times where the robot has to turn round in a room. To waypoints both arrived, in 124 to 125 s and 102 s.
- **What it cannot know:** a door that is shut, and not on the map, is found out only there. What was seen counts within 2.5 m, as with
  Nav2. And the map has to be right: a door that was shut when the map was made is a wall. Then set `try`, or
  [go on with the map](#a-map-that-is-no-longer-right).
- **How long it takes:** 50 places on Nav2's `depot` map (30 m x 15 m) take 0.06 s, or 0.3 s with a robot that is not round. To find out
  why takes 0.3 s for each that cannot be reached. A robot that is driving stops for that, and the questions are spread over several periods.
- Nav2 did not get ready in one start, which was repeated.

#### With Nav2 as it is

[`round_check.py`](ros2_integration.md#which-places-can-be-reached-before-the-robot-sets-off) asks the planner of a Nav2 that is left as
it is, and then sends its waypoint follower only to the places that can be reached. The same five rooms, two runs each:

| The third place is | Nav2: which one it is, known after | the round | with `round_check.py`: known after | the round |
|---|---|---|---|---|
| in a room without a door | 122 to 123 s | 122 to 123 s | **0.7 to 1.6 s** | **101 to 109 s** |
| inside a block | 120 to 133 s | 120 to 133 s | **0.4 to 1.4 s** | **106 to 107 s** |
| off the map | 104 to 105 s | 104 to 105 s | **1.4 to 1.5 s** | 106 s |
| behind a door that is shut, but open on the map | 123 to 128 s | 123 to 128 s | no sooner: 127 to 132 s | 127 to 132 s |
| like the others | | 124 to 125 s | | 123 to 124 s |

- **It also says why,** and the nearest place that can be reached; Nav2 gives the number 208.
- **The door that is shut** could not be seen from where the robot set off, so that Nav2's planner answered that there is a way. Once Nav2
  has seen it, it is told as shut for now, which we tried only with a made-up Nav2.
- **A door that opened after 15 s** did no harm: the robot went to all five places, 2 of 2.
- A real robot has not been tried. Nav2 did not get ready in one start here either, which was repeated.

### Driven by hand

`AssistedTeleop` lets somebody steer and keeps the robot from running into things. `navigator_node` has it too, and
`Navigator::drive_by_hand` for programs in Rust. We steered both carelessly, in simulation and three times each, the robot with
exact odometry and a laser with 1 cm of noise ([how](../scripts/parity/README.md)). Nav2 is that of Jazzy as it is shipped, with its
velocity smoother and collision monitor; the stick says 0.5 m/s:

| | Nav2 | `navigator_node` |
|---|---|---|
| At a wall for 12 s | stops 9 to 10 cm before it | stops 6 cm before it |
| Full speed back from there, 2 s | 0.89 m | 0.91 to 0.94 m |
| At a wall, aslant, and then turned while still pushed forward | does not move in 4 s, 3 of 3 | turns and drives off, 3 of 3 |
| Nothing comes from the stick any more | still drives 10 s later, 3 of 3 | stops after 0.29 m, 3 of 3 |
| Somebody crosses ahead at 0.6 m/s | touched at 0.25 to 0.38 m/s, 3 of 3 | waits, 18 to 19 cm of room, 0 of 3 touched |
| Through a door of 0.8 m, 5 cm off its middle | 7.2 s | 7.2 s |

- One more start of Nav2 was not ready within 90 s, and was repeated.
- **Why:** Nav2 slows speed and turn by the same share, down to nothing, so that the way out is shut as well. It keeps the
  last that came from the stick for as long as the action runs. And it takes people for walls that stand still.
- **It says what is in the way,** once for each place, on `/navigation_explanation`: "Driven by hand, held back by something at
  (4.50, 2.96), 0.68 m from the robot's centre."
- **It never moves by itself,** also if somebody walks up to it. Zones that are closed or slow hold for whoever steers, too.
- **Without a map,** or if nobody knows where on it the robot is, `navigator_node` goes by odometry and laser
  (`Navigator::without_map`). We steered again so, three times each: the same came out for both, from a gap of 6 cm at the wall to
  0 of 3 touched. As Nav2 is launched, it does not get that far: its planner waits for the map, and after a minute
  `navigation_launch.py` gives up. We made only its controller, behavior server, velocity smoother and collision monitor work.
- **While the robot [explores](#without-a-map)** somebody can take over and let go again. What is seen in the meantime goes on the
  map, and the robot goes on by itself from where it is then.
- **What to mind:** programs that send the stick's speed only when it changes have to repeat it, or set
  `NAVIGATOR_TELEOP_TIMEOUT`. Without a place on the map, zones do not hold; the log says so.

## What it remembers from one drive to the next

A map shows the walls. That the short way is blocked by a trolley on most days, or where
the cup was, is not on it, and Nav2's costmaps start empty each time.
`navigation::memory::SpatialMemory` keeps it, and in a file from day to day:

```rust
let mut memory = SpatialMemory::load(MemoryConfig::default(), "memory.txt")?;
navigator.set_doubts(memory.doubts(now)); // before a goal
memory.observe(&navigator, now); // after each scan
memory.look(&camera_view, &recognized, now); // what the camera tells

let places = memory.find("cup", now); // each with how likely it is there
let order = memory.search(&places, here, way); // the shortest search to be expected
memory.save("memory.txt")?;
```

```bash
cargo run --release -p rust_robotics --example headless_spatial_memory --features "planning,control"
```

- **How likely.** What was seen a minute ago is still there. With time that fades to how often it
  usually is there. A place that was looked at without finding it counts, but not one behind a cupboard.
- **Shut ways.** The robot takes the longer way if going to look, and back, is expected to
  take longer. After three days it tries again, later if it was shut often.
- **Things** also have room for the numbers that a network gives to pictures and words, so that
  `find_like` answers to "something to drink from". The network itself is not part of this.

Measured in simulation, with a door on the shorter way that is shut on most of the first eight
of twelve days, and seen only from close by. Four such times, there and back each day:

| | without | with memory |
|---|---|---|
| All 48 days | 125 minutes | **116 minutes** |
| Way | 3,210 m | **3,019 m** |
| A day on which it was shut and the robot knew (14 days) | 193 s | **138 s** |
| Shut, and it went to try again (2 days) | 193 s | 191 s |
| Open, though it was shut the last time (15 days) | **121 s** | 135 s |

- For the cup at four places it went 12.9 m on average until it had it, and 17.9 m looking at the nearest
  place first (made-up habits of whoever carries it, 2,000 days).
- **Limits.** Recognizing things is up to you. How fast memories fade is set by hand, not learned. On
  [maps in tiles](#memory), ways are weighed only within the part that is loaded.

## In 3D: ramps, bridges and storeys

Nav2 plans on a flat grid: one value for each place seen from above. A bridge and
the floor below it, or two storeys, do not fit on one such map, and a ramp seen by
a flat laser looks like a wall. `rust_robotics::navigation::terrain::TerrainNavigator`
takes the points of a 3D map instead.

- **Ground.** `planning::surface_map::SurfaceMap` finds what the robot can stand on:
  flat or sloped up to a limit, steps up to a limit, with room for its height above.
  Each place can have several such surfaces above one another. The goal is a point in
  3D, and its height says which storey is meant.
- **Driving.** The ground along the way is spread out flat as far as nothing lies above
  it, and the `Navigator` described above drives on that. The next sheet takes over
  before the way crosses itself.
- **Obstacles.** Points of a 3D lidar or depth camera count by their height above the
  ground at that place, so a ramp is ground, a pipe at the height of the robot is an
  obstacle, and the storey above is neither.
- **Drops.** Where the ground ends on the map, the robot keeps away as from a wall.
- **Shut.** If it cannot get through, it remembers what stands there and takes another
  ramp if there is one.

[Drop your own map on this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=map3d) (PCD, PLY or LAS; it stays on
your computer) to see where a robot of your size can go, click a start and a goal, and read
what is in the way. `core::point_cloud_file::read` reads the same files in a program.

Measured in simulation only, in one made-up building of 25 m x 12 m with two storeys, two
ramps of 10 degrees, doorways, a shelf and a pipe across the hall. The map came from a
simulated scanner (2.7 million points), the pose was exact. 300 drives between
random places, 148 of them between different heights, with up to six boxes that were not
on the map, one person who walks to and fro without looking, and in every third drive a
board across one ramp:

| | Drives |
|---|---|
| Arrived | 297 |
| Touched by or touched the person, while moving | 3 |
| Touched the building, a box or the board | 0 |
| Fell off an edge | 0 |

It gave up its way and looked for another in 20 of them. The ground was found in 0.7 s, a way through the
building in 15 ms.

**Limits.** Not compared with Nav2 or any other 3D navigation, and not tried on a real
robot. Stairs are for [legs](#on-legs-stairs-lifts-and-doors) only. The pose has to come from elsewhere,
in 3D, since scans are not aligned to the map here. A hole that the map does not show is
not seen. The person walks at up to 0.75 m/s, faster than the robot, and never gives way;
such a person is still met in some of the drives.

### On legs: stairs, lifts and doors

With a `max_step` of 6 cm or more, `SurfaceMap` takes steps for ground to walk on (give it cells of 5 cm or less).
`planning::walker::Walker` then says where each foot goes, for two, four, six or any other number of legs: on the tread,
off its edge, and still while it carries the robot. It gives the feet and the body; **to move the joints and to keep
the balance is left to the walking controller of the robot.** `planning::storeys::route` compares the way on foot with
the one by lift, also over several lifts, and takes what is sooner.

```bash
cargo run --release -p rust_robotics --example headless_stairs --features "planning,control"
cargo run --release -p rust_robotics --example headless_dog_errand --features "planning,control,manipulation"
```

The second is the film at the top of the README, and [on this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=fetch) it is worked out while you watch, with what
the cameras and the lidar see, the ways of body and hand, where each foot lands, and the speeds that were asked for and
done beside it: a robot on four legs with an arm on its back goes to a lift, presses the
button, rides up, opens a door, takes a box off a table and brings it down 15 steps to a bench. By its own estimate the
lift was sooner on the way up, and the stairs on the way down. Arm and body are planned together, see
[An arm on a base that moves](moveit_parity.md#an-arm-on-a-base-that-moves). It is told by which wall the button is, which doorway and which table; where exactly button, door
and box are it finds with a simulated depth camera in its hand, see
[Finding what to take hold of](moveit_parity.md#finding-what-to-take-hold-of). A test goes through all of it once more,
with box and button in three different places, and looks for anything that body, arm or box touch (away from the feet), with boxes for the legs. The plans keep 2 cm
away from things, as the feet carry the body a little askew.

**Limits.** One made-up building in simulation, without physics: nothing slips, tips or is heavy. The pose was exact, and
the place of the lift was known. The camera was simulated, with noise that grows with the distance, and sizes and rough
places of button, door and box were given. The robot decides by times that you give it for the lift, and
does not see people in it. Not tried on a real robot.

#### When something goes wrong on an errand

In the Fetch tab, buttons in the picture get in the way of the robot at any moment, and the example takes the same with a
time, such as `-- drops@100 sticks@0`. The robot is not told. It has to see or feel it:

| What happens | How it notices | What it does |
|---|---|---|
| Someone moves the box | the hand camera sees through where the box was | looks again and takes it there |
| The box falls out of the hand | the fingers close further than the box is thick | stops where it can stand, down the stairs if need be, looks around, picks it up, and lays it on its end if it holds it so |
| The door gets stuck | it does not turn on when pulled | lets it back a little and pulls again, four times |
| The lift does not come | 10 s more than it was told | takes the stairs |

The order of new tries is not written down for each case. It follows from what each step needs and gives, see
[Going on after a failure](moveit_parity.md#going-on-after-a-failure).

After five new tries without success it stops and says what is wrong. In the last random cases, 112 with one to three of
these at random times and the box in random places, it brought the box in all 112, and the test found nothing touched that
should not be. Those before had found faults that are mended now, so take this as "nearly always" rather than "always".

**Limits.** All made up in simulation: a dropped box falls beside the robot by a simple rule, never breaks and never
rolls away, and the robot itself never slips or falls. A box that lands out of sight of the places where it looks stays
lost. It looks in up to 30 directions, which can take two minutes. How it looks for the
box, frees the door and waits for the lift is part of the example, not of the library.

### Why there is no way

`TerrainNavigator::explain`, or `SurfaceMap::why_not` without a robot, names the place, what
is there, the limit, and one that would do:

```text
the slope at (15.25, 10.05, 1.23) is 10.9 degrees, the limit is 7.0; 11.1 would do,
and there is 0.90 m of room above the ground at (14.95, 10.05, 1.27), the robot needs 1.20 m; one of 0.85 m fits
```

This is `cargo run --release -p rust_robotics --example headless_terrain_explain --features "planning,control"`.
It also tells a goal without a place, with the nearest one that has; a place that something
not on the map shuts; and where the ground ends and goes on, as points may be missing there.
The limits named were tried: with them there is a way (`TerrainNavigator::set_ground` takes
them). Whether the robot can really do that is for you to say.

In 400 made-up corridors with a ramp, a step, a beam and a doorway, points with 1 cm of
noise, and a random number seed not used before:

| | Cause named | And its place | The limit named opens the way |
|---|---|---|---|
| One of them in the way | 300 of 300 | 300 of 300 | 300 of 300 |
| Two of them | 98 of 100 | 93 of 100 | 100 of 100 |

With another seed it was 299 and 299 of 300 for one, 94 and 91 of 100 for two, and the limit named
opened the way in all 400. There a step was taken for a passage that is too narrow.

Slopes were right to 2.4 degrees, the room above to 2 cm, doorways to 16 cm (the cells are
10 cm). Steps were right to 2 cm where nothing else was in the way, else in 38 of 49, and the
others were up to 9 cm off. If there are several ways, only the one that misses the
least is told. In the building above it takes 0.6 to 3 s, longest for a wide robot, so do not call it in the control loop.

### The same drive in 3D again

`navigation::terrain::record::TerrainRecorder` stands in for a `TerrainNavigator`, and
`TerrainReplay` goes through the file, as [on flat maps](#the-same-drive-again):

```bash
cargo run --release -p rust_robotics --example headless_terrain_navigator --features "planning,control" -- drive.rrnav
cargo run --release -p rust_robotics --example replay_drive --features "planning,control" -- drive.rrnav
```

The file has the ground of the map, and of each 3D scan only what the robot goes by: in each of 360
directions the nearest obstacle, or the furthest ground. So the other points cannot be looked at again.

| Drive, in simulation | Map as it came | Recording, map included | Commands that differ |
|---|---|---|---|
| Building, 443 s, 16 million points | 193 MB | 31 MB | 0 of 8854 |
| Garage, 200 s, 8 million points | 90 MB | 6 MB | 0 of 3992 |
| Street 1, 90 s, 1.5 million points | 38 MB | 5 MB | 0 of 1795 |

After the map it is at most 70 MB an hour, for 5 scans and 20 updates a second.

[Your 3D Map](https://rsasaki0109.github.io/rust_robotics/playground/?tab=map3d&map3d_sample=drive)
in the playground shows such a file: the robot in the map, where it was, its way, the obstacles it saw,
and why it gave up. From any moment you can go on to plan on that map, with other limits, goals or cells. A
browser rounds differently: in three drives most commands differed, by up to 0.0007 m/s and
0.0002 rad/s. The drives of 90 to 222 s were gone through in 21 to 43 s in Chromium on this server, with
three at once; the building took 108 s. They can be looked at meanwhile.

### On recorded maps

The ground was also looked for in the outdoor map that comes with
[hdl_localization](https://github.com/koide3/hdl_localization) (2 million points, 197 m x
256 m, made while moving). Its even ground is about 8 cm thick, which fell into steps: the
largest area for a robot that takes steps of 4 cm was 9 m². `SurfaceMap::scatter` measures
that thickness, and with it as `SurfaceConfig::scatter` all of the ground is smoothed: about
840 m² around the start then, and 1770 m² for an off-road robot of 0.8 m. Nothing was
driven in this one.

Others, whose authors tell what is really there, were driven in. The maps are recorded, but
the robot and its lidar are simulated there: a disc of 0.66 m that takes steps of 6 cm and
slopes of 15 degrees. No real robot was driven. How to repeat it:
[scripts/recorded_maps](../scripts/recorded_maps/README.md).

| Map | Drives | |
|---|---|---|
| Building with two storeys, 16 million points, mapped by a wheeled robot | 3 of 3 arrived, 200 m, 200 m and 255 m, from one storey to the other round the building | Only with `scatter: Some(0.04)`. Without, no way was found |
| The same building, 0.35 million points | 1 of 2 arrived, 194 m | Up again it stopped 0.35 m before the goal, in cells of 0.3 m, and gave up |
| Four streets, laser scans | 7 of 8 arrived, 37 to 107 m | For the last it found no way; see below |
| Garage with three storeys, which is itself a simulation | 2 of 2 arrived, 90 m, in cells of 0.2 m | Without `scatter`, none in cells of 0.1 m, the size that is chosen for it, or 0.15 m: the points of the upper ramp lie in layers up to 10 cm apart |

No drive touched anything. A step of the control loop took 1.0 to 1.6 ms on average on this
server, and up to 0.2 s when the next part of a long way was laid out.

The building also came with the way that the real robot drove, 315 m, and with the 2018 scans of its
lidar. Shown 1836 of those one after the other, with `scatter: Some(0.04)`, the navigator never took
another way; it waited or recovered in 6, and stood still for a moment in 130 more. Of 12197 looks at where the real robot was 1 to 3 s later, it held the ground for
taken in 67, and the map was shut there in 882 (7 %), since the real robot came closer to things
than a disc of 0.66 m can. For that reason it has no place at the last goal either, which is
why the last 182 scans were not shown.

In the streets people had marked what is a kerb. Of points on kerbs the ground was called free at
0 % in two streets and 4.2 % in another (the fourth has none marked), and at 0 % of the
risers of stairs. Those 4.2 % are up to 8 cm high, where the limit was 6 cm: the points scatter
by 3 cm in places there. Smoothing all of the ground by that called 14 % free, up to 12 cm high, so
it is only done where the points scatter unless you ask for it. **Do so only where there are no
kerbs.** Of the road 70 to 83 % was free; the rest is at its edges and near cars and
posts. The settings were chosen while looking at these maps, so others may do worse.

Where there is no way, the map itself may be the reason, and not the robot.
`TerrainNavigator::explain` and `SurfaceMap::faults` try that: the ground smoothed, and larger
cells. Each says where the way was shut and what opens it, with a warning, since it can
hide a kerb or a hole. In the playground each is a button. In these maps, with the robot as it is:

| No way in | It says | With that, in the simulation |
|---|---|---|
| Building, default settings | Rough ground: smooth it by 4 cm. Or missing points: cells of 0.2 m | Both arrived, 200 m and 199 m |
| Garage, cells of 0.1 m | Rough ground: smooth it by 5 cm, if the 10 cm on the upper ramp are no kerb | Arrived, 89 m |
| Street 1, second drive | Missing points at one place: cells of 0.2 m | Arrived, 39 m |

It names the limits of the robot too, as before, and cannot tell which of the two is true: only
somebody who knows the place can. Of 54 more pairs of places without a way in the streets,
it called the ground rough for one, where the way does go over a kerb: so heed the warning. An
explanation took about 80 s for the building with 16 million points and 5 to 14 s in the others,
reading the map included.

What went wrong in them at first and was put right: ways over the 3D map cut corners that the
planner on the flat part does not cut, or passed closer to a step, so that the robot stopped
half way at a place that it had been promised; and ground that scatters was seen as an obstacle by
the lidar.

The maps: [streets](https://zenodo.org/records/23724440) by Balado Frias, Díaz Vilariño, Arias and
González-Jorge, and [building and garage](https://zenodo.org/records/23434551) from the paper on
NavMap by Martín Rico and others, both CC BY 4.0. They are not part of this repository.

## In Gazebo, against all of Nav2

Here nothing of Nav2 is reimplemented. `ros2_nodes/navigator_node` wraps
`Navigator`; `scripts/parity/gazebo/drive.py` puts it, or the complete Nav2
1.3.14 with the parameters it ships, between Nav2's AMCL and a simulated
TurtleBot3 Waffle in Nav2's sandbox world, with the same goals (position and
heading). Scores come from the simulator's true poses and the robot's
rectangular body.

The present state is in "Smoother among moving obstacles", "In a furnished
office" and "Memory" below; the tables before them are from earlier versions
of `Navigator`. Seeds 20–24, six goals each:

| | Ours | Nav2 |
|---|---|---|
| Map only: reached without contact | 18/18 | 18/18 |
| Three unknown boxes: reached without contact | 30/30 | 30/30 |
| Time, map only | **11.6 s** | 14.1 s |
| Time, boxes | **12.1 s** | 17.6 s (difference −5.5 s, 95 % interval −7.3 to −3.6) |
| Path length, boxes | **3.13 m** | 3.67 m |
| Mean smallest gap to a pillar or box, boxes | 0.144 m | **0.189 m** |
| – smallest of all | 0.106 m | 0.081 m |
| RMS yaw acceleration, boxes | 0.52 rad/s² | **0.31 rad/s²** |
| Distance from the goal, boxes | 0.22 m | **0.14 m** |

- **The first attempt lost.** On seeds 10–14 ours reached 28 of 30 goals with
  boxes and Nav2 30 of 30. Ours had entered a 0.51 m gap between a box and a
  pillar, touched, and could not get out for this goal or the next. It had
  been given Nav2's radius of 0.22 m, but the body reaches 0.25 m at its rear
  corners. The table is with 0.25 m, on seeds not used before; Nav2 kept its
  0.22 m.
- **The table predates the way out of tight places** described next. With it,
  seeds 20 and 21 with boxes were driven again: 12 of 12, without contact.
- **Not the same settings.** Ours was also told the base's real limits (0.46
  m/s, 1 m/s², 2 rad/s²), which Nav2's shipped parameters do not match. Part
  of the time saved is that ours stops at the edge of the 0.25 m tolerance.
- **Limits:** one small world, one simulated robot, nothing moving (see below). The
  outer wall is not part of the gap measurement.

### Getting out of a tight place

In that lost attempt every recovery action was refused, since obstacles were
close. Now the last one, which was backing up 0.3 m, goes back 0.6 m along
the way the robot came. While it does, and only then, the robot may move
slowly although something is within its radius, as long as it comes no
closer. Planning then avoids the place, unless there is no other way.

`drive.py --wedged` starts the robot between a pillar and a box, 1 cm from
its body on either side. One goal each on seeds 30–37, not used before:

| | Reached | Left the gap |
|---|---|---|
| Ours | **7/8** (18–24 s) | 8/8 |
| Ours before | 0/8 | 0/8 |
| Nav2 | 0/8 (six gave up, two still trying after 120 s) | 0/8 |

- **The failure:** it backed out into a corner of the outer wall and found no
  way on from there. It does not look which way out is better.
- **What this does not show:** a robot placed there does not know how it came,
  so it backs straight up. Following the way back is covered by unit tests
  only. Nav2 has its shipped parameters; others may do better.
- **Normal driving is unchanged:** on six maps of the office benchmark, 87 of
  90 runs are identical to before; the other three give up in both versions.

### Among moving posts

`drive.py --movers 2` adds two posts of 0.25 m that are not on the map and go
up and down lines across the ways between the goals, at 0.2–0.4 m/s. They
never give way: a post that comes within 3 cm of the body stops there, which
counts as a hit, and turns back after three seconds. Seeds 50–59, six goals
each, not used before:

| | Ours | Nav2 |
|---|---|---|
| Reached | 60/60 | 60/60 |
| Reached without a hit | **56/60** | 44/60 |
| Hits | **4** | 25 (21 more, 95 % interval over sessions 6 to 37) |
| – while the robot was moving | **4** | 18 |
| Mean time | **16.1 s** | 19.9 s (difference −3.7 s, −6.2 to −1.7) |
| Mean smallest gap to a pillar | 0.170 m | **0.221 m** |
| RMS yaw acceleration | 0.58 rad/s² | **0.33 rad/s²** |
| Distance from the goal | 0.21 m | **0.11 m** |

- **Why:** ours estimates where obstacles are going; Nav2's shipped setup sees
  them only as cells in the costmap.
- **Our hits:** all four came while the robot was moving, up to 0.46 m/s, with
  the post coming from the side or from behind. In development drives they
  followed a post turning round at the end of its line, which the velocity,
  fitted over 0.8 s, shows late. Dropping the old motion once an obstacle
  leaves its course was tried and not kept: over 20 benchmark runs with moving
  obstacles own contacts stayed at 2–3 against 3, and one or two runs no
  longer reached the goal.
- **Limits:** the posts turn round at once and yield to nobody, so this is not
  how people move. Meetings differ between the two, since each arrives at its
  own time. Settings differ as above.

### Gentler defaults

Ours was faster above but came closer to things, turned more abruptly and
stopped further from the goal. The defaults now drive on to within 0.12 m of
the goal, limit turning unless a moving obstacle is near, and weigh distance
from obstacles more, in planning and in driving. All three conditions again,
on seeds not used before (70–74 with boxes, 70–72 map only, 70–78 with
posts), six goals each. Differences are ours minus Nav2, with 95 % intervals:

| | Ours | Nav2 | Difference |
|---|---|---|---|
| **Three boxes:** reached without contact | 30/30 | 30/30 | |
| Time | 17.4 s | **15.8 s** | +1.6 s (+0.7 to +2.3) |
| Path length | **3.69 m** | 3.79 m | −0.10 m (−0.17 to −0.02) |
| Mean smallest gap | 0.207 m | 0.215 m | −0.008 m (−0.023 to +0.006) |
| RMS yaw acceleration | 0.325 rad/s² | 0.323 rad/s² | +0.002 (−0.024 to +0.025) |
| Distance from the goal | 0.117 m | 0.095 m | +0.022 m (−0.013 to +0.056) |
| Heading error at the goal, mean | 0.06 rad | 0.21 rad | |
| **Map only:** reached without contact | 18/18 | 18/18 | |
| Time | 16.8 s | **14.3 s** | +2.5 s (+1.6 to +3.3) |
| Mean smallest gap | 0.228 m | 0.234 m | −0.006 m (−0.020 to +0.008) |
| RMS yaw acceleration | 0.299 rad/s² | 0.306 rad/s² | −0.007 (−0.025 to +0.010) |
| Distance from the goal | 0.121 m | 0.107 m | +0.014 m (−0.028 to +0.056) |
| **Two posts:** reached | 54/54 | 54/54 | |
| Reached without a hit | **51/54** | 40/54 | +11 (over sessions, +6 to +16) |
| Hits | 8 | 14 | −6 (over sessions, −16 to +8) |
| – while the robot was moving | **2** | 13 | −11 (over sessions, −17 to −6) |
| Mean time | 21.0 s | 17.5 s | +3.5 s (−0.1 to +7.7) |
| Mean smallest gap to a pillar | 0.212 m | 0.208 m | +0.004 m (−0.010 to +0.018) |
| RMS yaw acceleration | 0.42 rad/s² | **0.34 rad/s²** | +0.08 (+0.05 to +0.10) |
| Distance from the goal | 0.110 m | 0.105 m | +0.005 m (−0.014 to +0.024) |

- **What it bought and cost:** gap and distance from the goal no longer differ
  measurably from Nav2's, nor does turning except among posts. The time
  advantage is gone: ours is now the slower one.
- **The smallest gap of all** is still smaller with ours: 0.099 against 0.112 m
  with boxes, 0.125 against 0.177 m map only, 0.069 against 0.109 m with posts.
- **Two slow drives among posts:** on seed 73 two goals in a row took 97 and
  89 s; the next longest took 42 s. The robot stood so close to something that
  it could not move, and it took over half a minute to get to going back:
  each failed attempt had to run out its ten seconds first. Six of the eight
  hits are one post touching it again and again while it stood there.
- **Office benchmark:** old and new defaults on 13 seeds, 156 runs each:
  reached 144 → 146, contacts 12 → 11, of which own 5 → 4. More room and
  smoother turns in all three kinds of run, for up to about 10 % more time.
- **Limits:** seed 79 had no room for the posts, for either. Nav2 has its
  shipped parameters throughout; tuning was done for ours only.

### Winning back time

The defaults above had cost the time advantage. Since then `Navigator` no
longer creeps over the last half metre to a goal, goes back at once when it
stands with no room to move, and samples more boldly unless a moving obstacle
is near. Again on seeds not used before (90–94 with boxes, 90–92 map only,
90–97 without 91 with posts), six goals each:

| | Ours | Nav2 | Difference |
|---|---|---|---|
| **Three boxes:** reached without contact | 30/30 | 30/30 | |
| Time | 15.8 s | 15.6 s | +0.3 s (−1.1 to +1.7) |
| Mean smallest gap | 0.187 m | 0.189 m | −0.002 m (−0.018 to +0.014) |
| RMS yaw acceleration | 0.329 rad/s² | **0.299 rad/s²** | +0.030 (+0.016 to +0.044) |
| Distance from the goal | 0.112 m | 0.120 m | −0.009 m (−0.042 to +0.026) |
| **Map only:** reached without contact | 18/18 | 18/18 | |
| Time | 13.7 s | 14.5 s | −0.8 s (−2.6 to +0.9) |
| Mean smallest gap | 0.183 m | **0.206 m** | −0.022 m (−0.046 to −0.002) |
| RMS yaw acceleration | 0.326 rad/s² | 0.308 rad/s² | +0.018 (−0.005 to +0.040) |
| Distance from the goal | 0.139 m | 0.122 m | +0.018 m (−0.025 to +0.060) |
| **Two posts:** reached | 42/42 | 41/42 | |
| Reached without a hit | 40/42 | 37/42 | +3 (over sessions, 0 to +7) |
| Hits, all while the robot was moving | 3 | 5 | −2 (over sessions, −5 to +2) |
| Time, where both reached the goal | 20.4 s | 20.4 s | +0.1 s (−5.5 to +4.3) |
| Path length | 4.26 m | **3.96 m** | +0.30 m (+0.04 to +0.61) |
| Mean smallest gap to a pillar | 0.191 m | 0.206 m | −0.015 m (−0.031 to +0.001) |
| RMS yaw acceleration | 0.46 rad/s² | **0.34 rad/s²** | +0.13 (+0.10 to +0.15) |
| Distance from the goal | 0.109 m | 0.099 m | +0.010 m (−0.019 to +0.039) |

- **What it bought:** ours is no longer the slower one, but not measurably
  faster either. The longest drive among posts took 44 s, against 97 s
  before; Nav2 had one of 117 s and one that ran out of time at 120 s. The
  typical drive among posts is slower with ours: median 18.5 against 15.1 s.
- **What it cost:** turning is slightly less smooth than Nav2's with boxes
  again, and the gap slightly smaller map only. The smallest gap of all was
  0.092 against 0.082 m with boxes, 0.099 against 0.128 m map only, 0.046
  against 0.111 m with posts.
- **A first version was measured on seeds 80–88**, and changed because of
  what it showed. It was bolder near moving obstacles too: there it kept less
  room than Nav2 (0.177 against 0.199 m) and turned less smoothly (0.53
  against 0.35 rad/s²), with 42 against 36 of 48 goals reached without a hit.
  Times were level in all three conditions.
- **To and fro:** a narrow gap can look blocked from near and open from afar,
  and ours went back and forth between two ways because of it. A place that
  has turned it back twice is now avoided until the goal is reached.
- **Office benchmark**, 13 seeds, 156 runs each, also used for tuning:
  reached 146 → 148, without contact 138 → 142, contacts 11 → 7, of which own
  4 → 0. Room is about 1 cm less; times are 1–4 % shorter. The contacts were
  flattered by choosing on these seeds: on 30 new ones, 116 runs with moving
  obstacles, the same settings had 49 contacts, 21 of them own.
- **Limits:** seeds 91 and 98 had no room for the posts, for either. With so
  few hits, the difference among posts is not certain. Nav2 has its shipped
  parameters; tuning was done for ours only.

### Smoother among moving obstacles

Among posts ours turned far less smoothly than Nav2. The cause: `Navigator`
allowed abrupt turns as soon as any moving obstacle was within its planning
reach of about 4 m, so nearly always. On seeds 80–88 over 60 % of the turning
effort came more than 1 m from any post. Now the leave to turn abruptly grows
with how near the present plan comes to a moving obstacle's predicted way
(`moving_alert`, 0.6 m), and even then turns are kept smoother. Seeds not
used before (110–120 without 113 and 117 with posts, 110–114 with boxes,
110–112 map only), six goals each:

| | Ours | Nav2 | Difference |
|---|---|---|---|
| **Two posts:** reached | 54/54 | 54/54 | |
| Reached without a hit | **51/54** | 42/54 | +9 (over sessions, +3 to +16) |
| Hits | **3** | 35 | −32 (over sessions, −54 to −13) |
| – while the robot was moving | 2 | 17 | |
| Time | **19.1 s** | 24.2 s | −5.2 s (−10.7 to −0.8) |
| – median | 17.6 s | 16.6 s | |
| – longest | 38 s | 116 s | |
| Path length | 4.19 m | 4.19 m | 0.00 m (−0.22 to +0.22) |
| Mean smallest gap to a pillar | 0.207 m | 0.202 m | +0.005 m (−0.007 to +0.018) |
| RMS yaw acceleration | 0.385 rad/s² | **0.351 rad/s²** | +0.034 (+0.008 to +0.059) |
| Distance from the goal | 0.130 m | 0.118 m | +0.012 m (−0.014 to +0.038) |
| **Three boxes:** reached without contact | 30/30 | 30/30 | |
| Time | 15.5 s | 18.6 s | −3.2 s (−10.2 to +1.2) |
| – median | 15.0 s | 14.4 s | |
| Mean smallest gap | 0.184 m | 0.196 m | −0.013 m (−0.034 to +0.007) |
| RMS yaw acceleration | 0.311 rad/s² | 0.303 rad/s² | +0.007 (−0.019 to +0.036) |
| Distance from the goal | 0.130 m | **0.098 m** | +0.032 m (+0.002 to +0.062) |
| **Map only:** reached without contact | 18/18 | 18/18 | |
| Time | 16.0 s | 18.9 s | −3.0 s (−13.5 to +3.2) |
| – median | 15.2 s | 13.8 s | |
| Mean smallest gap | 0.211 m | **0.228 m** | −0.017 m (−0.034 to −0.002) |
| RMS yaw acceleration | 0.316 rad/s² | 0.314 rad/s² | +0.002 (−0.019 to +0.025) |
| Distance from the goal | 0.109 m | 0.103 m | +0.006 m (−0.038 to +0.047) |

- **Better:** the disadvantage in smoothness among posts fell from 0.13 to
  0.03 rad/s², though these are different seeds, and the longer way and the
  smaller mean gap seen there before were not seen again.
- **Still behind:** turning among posts, the gap map only and the distance
  from the goal with boxes. The typical drive is also slower in all three
  conditions: the mean favours ours because Nav2 now and then takes very
  long (six drives over 40 s among posts, one of 107 s each with boxes and
  map only), and ours never did here.
- **A close call:** with boxes ours once came within 0.024 m of an obstacle;
  Nav2's smallest was 0.096 m. Map only it was 0.152 against 0.177 m, and to
  the pillars among posts 0.068 against 0.083 m.
- **How much the hits vary:** 25 of Nav2's 35 came in three of the nine
  sessions, often several in one drive. On seeds 90–97 it had only five,
  against three of ours.
- **Fast simulation of posts**, 288 runs, used for tuning: without a hit
  281 → 286, hits 8 → 2, yaw acceleration 0.386 → 0.307 rad/s², time 19.3 →
  19.5 s. Asking for more room there only cost time and gave none.
- **Office benchmark**, moving obstacles: on the 13 tuning seeds it looked
  worse (without contact 42 → 36 of 52, contacts 7 → 18, own 0 → 11), on 30
  new seeds level (73 → 79 of 116, 49 → 46, own 21 → 17). Together 115 of 168
  before and after. Yaw acceleration fell from 0.74 to 0.57 rad/s² on the new
  seeds, for 0.9 s more.
- **Limits:** seeds 113, 117 and 121 had no room for the posts, for either.
  Nav2 failed to start once on seed 114 and was started again. It has its
  shipped parameters; tuning was done for ours only.

### In a furnished office

The sandbox is one small place. `drive.py --office` builds 20 m x 20 m of
rooms with 1 m doors and 45 pieces of furniture, laid out anew for each seed,
with goals at least 5 m apart. Six unknown boxes (seeds 20–26) or six moving
posts that cross the way (seeds 20–27), four goals each, none of these seeds
used before:

| | Ours | Nav2 | Difference |
|---|---|---|---|
| **Six posts:** reached | 31/32 | 31/32 | |
| Reached without a hit | **31/32** | 14/32 | +17 (over sessions, +11 to +23) |
| Hits | **1** | 31 | −30 (over sessions, −46 to −16) |
| – while the robot was moving | 0 | 19 | |
| Time | 67.1 s | 80.4 s | −13.4 s (−29.6 to +1.9) |
| – median | 57.8 s | 65.5 s | |
| Mean smallest gap to a wall or furniture | 0.163 m | 0.187 m | −0.024 m (−0.067 to +0.022) |
| – smallest of all | 0.015 m | **0.071 m** | |
| RMS yaw acceleration | 0.383 rad/s² | 0.351 rad/s² | +0.032 (−0.010 to +0.076) |
| **Six boxes:** reached without contact | 28/28 | 25/28 | |
| Time | 52.4 s | 57.3 s | −4.9 s (−13.5 to +0.4) |
| – median | 52.7 s | 59.3 s | |
| Mean smallest gap | 0.172 m | 0.185 m | −0.013 m (−0.033 to +0.012) |
| – smallest of all | 0.087 m | 0.086 m | |
| RMS yaw acceleration | 0.283 rad/s² | 0.292 rad/s² | −0.009 (−0.030 to +0.018) |

Times and gaps are compared only over drives that both began at the same
place and finished: 29 with posts, 25 with boxes.

- **Clear:** far fewer hits. The times favour ours, but the intervals include
  zero.
- **Our failure:** on seed 22 ours dodged posts for minutes, was then held
  between a post and furniture, and gave up within three seconds, having
  tried three times over to go back where there was no way. Nav2 reached that
  goal, with three hits. Since then `Navigator` waits after it could not go
  back; the table is from before. Nav2's three failures with boxes are
  successive goals of one session, so perhaps one cause.
- **Close calls are ours:** 0.015 m once and 0.037 m once, against 0.071 m.
  The robot is planned for as a circle of 0.25 m, about its reach at the rear
  corners, with nothing to spare. The 0.024 m of the sandbox came while it
  turned on the spot at a goal, 13 cm off towards a pillar.
- **What costs ours time:** gaps of about 0.5 m that open and close in the
  costmap as it comes nearer, and doorways in which a post goes back and
  forth, where it waits for up to two minutes.
- **Tried and left out:** an extra cost for places that barely fit
  (`CostmapPlannerConfig::tight_penalty`). It halved the time of the drives
  it was made for and lengthened others as much: on seeds 1–4, −2.8 s with
  boxes (−11.8 to +3.7) and +0.8 s with posts (−14.8 to +19.8). It is off.

#### Again, after the wait was added

`Navigator` now waits after it could not go back. Same task with posts, on
seeds 40–47, none used before, both stacks:

| | Ours | Nav2 | Difference |
|---|---|---|---|
| Reached | 32/32 | 32/32 | |
| Reached without a hit | **30/32** | 9/32 | +21 (over sessions, +16 to +26) |
| Hits | **3** | 51 | −48 (over sessions, −76 to −25) |
| – while the robot was moving | 3 | 32 | |
| Time | 62.2 s | 66.2 s | −4.0 s (−15.3 to +5.8) |
| – median | 51.5 s | 53.4 s | |
| Mean smallest gap to a wall or furniture | 0.185 m | 0.207 m | −0.022 m (−0.055 to +0.010) |
| – smallest of all | 0.035 m | 0.029 m | |

- **The hits are ours to fix too:** all three are one post on seed 40.
- **The failure is gone where it was seen:** seed 22 now reaches all four
  goals, with three hits by the post in that doorway instead of one. Whether
  the wait was needed on seeds 40–47 was not recorded.
- **Room to walls is unsolved.** Planning for a radius of 0.28 m instead of
  0.25 m kept 0.096 m at least on seeds 20–27 (0.045 m without), but drives
  became 4 m longer (0.3 to 9.3) and 12 s slower (−2 to +29) against the
  version in the table above. It was left at 0.25 m; where there is room to
  spare, `robot_radius` can be set larger.

#### Posts that go back and forth in the way

On layout 40 of the table above, one post goes up and down in a doorway and
another right by a goal. The robot used to dodge each time they came, and gave
up in some drives. Now:

- `MovingObstacleTracker` learns the two ends of such a line and predicts the
  turns. It relies on them from the third turn on, and only while the obstacle
  keeps turning where expected; a stop or turn forced by the robot does not
  count against it.
- `Navigator` makes these lines costly in its map, so it prefers a way around.
- Where the way does cross one, `plan_in_time` searches in space and time, in
  the spirit of SIPP (Phillips and Likhachev, 2011), for where to wait and when
  to go. The robot waits there facing its way, and does not rest on the line.

In Gazebo, against our version before this (Nav2 was not run again):

| | Before | Now |
|---|---|---|
| Layout 40, three drives of 4 goals: reached | 9/12 | **12/12** |
| – hits | 8 | **1** |
| – second goal, through the doorway | 146 s, 268 s, failed | 77–81 s |
| – fourth goal, by the post | 180 s, two failed | 62–73 s |
| Layouts 66–69, none used before: reached | 15/16 | 16/16 |
| – hits | 1, and once a wall | 0 |
| – time, 14 goals both reached | 77.0 s | 61.7 s (−53.1 to +0.8) |

- **Layout 40 was used to develop this**, so it shows that the case is solved,
  not how often it helps. Layouts 66–69 are too few to prove a gain. The
  version just before the last fix was level with the old one on six other
  unused layouts (60–65): 24/24 reached without a hit by both.
- **In the fast simulation, 76 unused layouts**, with late scans and commands
  as on a real robot: 302 of 304 goals reached instead of 300, hits 7 instead
  of 19, and 7 to 12 s less per goal. Without the delays only a few seconds
  are gained, and hits stay the same within chance.
- **Posts that turn at random places** are not predicted; for them nothing
  measurable changed.
- With those delays the robot at times turned on the spot for minutes, before
  and after this change. That is solved next.

#### A post through the middle of the only door

On layout 86 a post goes up and down through the only door of a room, 1 m
wide, so the robot has to slip in during the few seconds the post is out of it.
It lost minutes there, although the planner kept finding a way. Now the timed
way includes the time turns take and leads through the door also from beside
the post's line; the robot keeps to a way once chosen instead of changing
sides; the learned line outlasts a pose that is off for a moment; and the way
needs 2 cm of room to the post instead of 8 cm, as tracked obstacles look some
5 cm larger than they are.

| | Before | Now |
|---|---|---|
| Gazebo, layout 86, first goal, three drives | 215 s, 274 s, timeout | 184 s, 66 s, 204 s |
| – reached, all goals | 10/12 | 12/12 |
| – hits | 1 | 0 |
| Gazebo, layouts 91–94, not used before: reached, hits | 16/16, 0 | 16/16, 0 |
| – mean time | 66.7 s | 62.0 s |
| Fast simulation, layout 86, first goal, 16 drives | 237 s | 127 s |
| – reached, all goals | 51/64 | 60/64 |
| Fast simulation, 52 unused layouts: reached | 207/208 | 207/208 |
| – hits | 6 | 4 |
| – mean time | **52.4 s** | 53.4 s (+0.3 to +1.8) |

(A timeout counts as 300 s in the mean times.)

- **Shorter, not solved:** two of the three drives in Gazebo still took about
  three minutes for a way of some 6 m.
- **It costs about a second per goal** on ordinary layouts in the fast
  simulation. The four layouts in Gazebo are too few to tell.
- **Layout 86 was used to develop this**, and the room of 2 cm was chosen on
  it, so expect less elsewhere.
- **Looking for another way** after 20 s without progress did not help: there
  is no other door.
- A search takes 13 ms in the middle and 25 ms at most, 0.3 % of a core over a
  drive.

#### Bases that act late on commands

A controller that does not know its commands take effect late corrects again
what it has already corrected, and the robot can keep turning on the spot.
`command_delay` had to be measured and set by hand. `CommandDelay` now learns
it while driving: it plays the commands sent to a model of the base for every
delay from 0 to 0.5 s, and believes the one closest to the reported speeds.
`command_delay` is only where it starts; `learn_command_delay: false` keeps it
fixed.

Fast simulation, scans and commands 0.1 s late, the delay not told, 76 layouts
not used to develop this, 304 goals:

| | Before | Now |
|---|---|---|
| Goals with more than two turns in one go | 73 | **8** |
| – more than five | 44 | **0** |
| Reached | 302 | 304 |
| Hits | 7 | 4 |
| Mean time, a failure counted as 300 s | 75.0 s | **51.0 s** |

- **Other bases** (7 layouts, 28 goals each, learning off and on, all
  reached): commands 0.2 s late 73.9 → 58.7 s, 0.3 s late 77.4 → 55.3 s, half
  the acceleration 66.2 → 58.2 s, motors with a lag of 0.15 s 74.9 → 62.5 s.
  Without a delay 58.0 s both times.
- **Nothing gained or lost** where the delay was already right.
- **Limits:** the base must report its speeds, and it takes some driving with
  changing speeds until the delay is known.

In Gazebo, layouts 70–73, none used before, 16 goals each:

| | Before | Now |
|---|---|---|
| Commands made 0.15 s late: reached, hits | 16, 0 | 15, 0 |
| – time, 14 goals comparable | 86.5 s | **55.9 s** (−48.5 to −15.5) |
| – most turns in one go | 9.8 | 1.1 |
| As they are: reached, hits | 16, 0 | 16, 0 |
| – time | 61.4 s | 70.1 s (−3.0 to +23.4) |

- It learned 0.15 to 0.20 s with the late commands, and 0 to 0.05 s without.
- **The one failure** was on layout 73, where a post goes back and forth
  through a doorway every ten seconds. The robot stood in front of it for
  minutes without a way, and did not turn. In 24 drives through that layout in
  the fast simulation, 96 of 96 goals were reached, and 93 before.
  Two more drives each through it in Gazebo reached 8 of 8 both before and now,
  in 88 and 77 s per goal. The next section
  looks into it.
- **Without late commands** the longer time is within chance, and the delay it
  used was nearly always the same 0 s as before. The fast simulation, 16
  drives through each of these layouts, gives 52.9 and 53.0 s.

#### Laying the scan over the map

The recordings of those waits showed another cause than the posts. AMCL's pose
was off by 10 cm in the median, 20 to 30 cm at worst, and by 1 to 4°. Walls
then seemed to stand beside themselves and looked like obstacles that move,
five to seven of them at all times. Posts seemed to leave their line, so their
turns were predicted a third of the time only, and a doorway looked closed that
was not. The robot went to and fro between two routes instead of waiting for
the post.

`Navigator` now lays each scan over the map (at most 180 points, matched to the
nearest walls) and corrects the pose with it. Between scans it goes by the
reported speeds, so the localizer's jumps no longer reach the controller. Where
the scan does not fit the map, five times in a row, the localizer is believed
as before. `Navigator::pose` tells the corrected pose;
`NavigatorConfig::align_to_map: false` turns this off. The tracker also counts
a turn at a known end of the line if the post was out of sight before.

Scans recorded in six Gazebo drives, played back:

| | Before | Now |
|---|---|---|
| Things wrongly taken for moving, at any time | 5.7 | **0.2** |
| Posts whose turns are predicted, share of the time | 30 % | **67 %** |
| Error of the position predicted for 5 s later | 1.0 m | **0.42 m** |

With AMCL-like errors made up for the purpose, the corrected pose was off by
1.1 cm in the median and 2 cm at the 90th percentile.

In Gazebo, layouts 74–79, none used before, one drive of 4 goals each:

| | Before | Now |
|---|---|---|
| Reached | 20/24 | **24/24** |
| Hits | 0 | 0 |
| Time, the 20 goals both reached | 67.7 s | 59.5 s (−21.2 to +2.6) |
| Standing within half a metre for over 12 s | 298 of 1709 s | 73 of 1508 s |

- **The four failures** are one event: on layout 77 the robot came to stand
  2 cm from a wall, on a place its map called blocked, and did not get away
  for the rest of the drive. Without that layout it stood still for 78 s
  before and 44 s now. One event does not tell how often this helps.
- **The time** is within chance. On layouts 73 and 40, where this was
  developed, it went from 82.2 to 60.9 s per goal, and the goal that had taken
  217 s took 107 s; there was one hit by a post, and none before.
- **Not nearer to the goal:** 13 cm off on average both times.
- **In the fast simulation nothing changed beyond chance:** 26 unused layouts,
  in five settings with exact poses or AMCL-like errors, 520 goals each, all
  reached by both; 12 hits before and 13 now, times between 1.8 s shorter and
  0.5 s longer. That simulation does not show the trouble seen in Gazebo.
- **Limits:** along a bare corridor the scan does not tell how far along it the
  robot is, and the localizer's word is kept. A pose more than half a metre or
  20° off is not corrected. The robot still waits 13 to 18 s at times where
  posts pass.

#### Going slowly through tight places: tried, left off

`DiffDriveMppiConfig` has `tight_speed`, a lower top speed where the way only
just fits, and `tight_weight`, a cost for coming closer to walls there than the
path does. `Navigator` uses neither:

- **Going slowly** made the robot turn back before a gap of 50 cm in Gazebo
  (layout 85) in 8 of 8 drives, against 2 of 6
  without. In the fast simulation (208 goals) it brought no more room and took
  61.8 instead of 60.1 s per goal, which may be chance.
- **The cost alone** (weight 120) gave 0.7 cm more room on average (0.3 to 1.0)
  over 416 unused goals of the fast simulation, with 22 passes closer than 10 cm
  instead of 31, which may be chance. In Gazebo, layouts 85–90, it reached 22 of
  24 goals and all 24 without it; both failures were waits of 300 s at one spot
  of layout 86, where the robot without it lost some 200 s too. That may be
  chance, but it is no reason to turn it on.
- **Correction to the fast simulation:** until here it drove a robot of radius
  0.22 m with accelerations of 2.5 m/s² and 3.2 rad/s², easier than Gazebo's
  0.25 m, 1.0 m/s² and 2.0 rad/s². The figures from it further up compare
  versions under those easier terms. A first gain of a fifth fewer close passes
  was found that way and did not hold with Gazebo's values.

### Memory

`scripts/parity/gazebo/memory.py` runs `navigator_node` or Nav2 on square
maps of any size (the offices above, side by side, at 5 cm) with a point robot
that follows `/cmd_vel`, sent to the opposite corner. Counted is what sits
between the localizer and `/cmd_vel`, as proportional set size, so that
shared libraries count once; median over the first 15 s of the drive:

| Map | Ours | Ours, map read from disk | Nav2, one process each | – without route, docking and waypoint servers | Nav2, composed |
|---|---|---|---|---|---|
| 20 m x 20 m | **20 MB** | | 272 MB | 209 MB | 171–172 MB |
| 100 m x 100 m | **30 MB** | | 424 MB | 347 MB | 656–701 MB |
| 200 m x 200 m | 43 MB | **26 MB** | 829 MB | 706 MB | 800–818 MB |
| CPU time, 200 m (one core = 100 %) | **8 %** | 9 % | 146 % | 134 % | 122–125 % |

In the Gazebo office, before the CPU savings below, ours took 21 MB and 11 %
of a core, Nav2 281 MB and 114 %, or 218 MB and 92 % without the three servers
ours has no part for.

- **How:** of a map larger than 50 m only that much around the robot is held
  cell by cell. The rest is run-length encoded in tiles of 10 m, 0.7 MB for
  the 16 million cells of the largest map, or stays on disk. Autoware loads
  its point cloud maps in tiles in the same way. Routes to goals further away
  go over a graph of the places where one can cross from tile to tile, after
  HPA* (Botea, Müller and Schaeffer, 2004).
- **CPU time:** the controller still tries 2000 motions of 56 steps, 20 times
  a second, but scores them step by step, several at once (SIMD), without storing their
  paths, and reads its random numbers from a
  table made once. One cycle takes 1.17 instead of 1.63 ms. Between steps
  the node sleeps until the next one is due instead of looking every 2 ms.
  On the 20 m map that is 6.9 % instead of 9.6 % of a core while driving and
  0.9 % instead of 2.2 % at rest.
- **Not fewer motions:** 1000 would halve the cycle again, but among moving
  boxes (279 drives over 71 layouts in the fast simulation) the robot then
  ran into something by its own fault in 39 and 40 drives. With 2000 it was
  30 and 33, and before these savings 22, 32 and 33, each figure with other
  random numbers.
- **The drives after these savings:** in the Gazebo office with posts, layouts
  40–47, 31 of 32 goals were reached instead of 32, 30 without a hit as
  before, with 1 hit instead of 3 and in the same time. The one failure, on
  layout 40, was in front of a post that goes back and forth right by the
  goal. Three drives through that layout with each version failed at 1 of 12
  goals before and 3 of 12 after: too few to tell chance from a loss.
- **What it costs:** routes are no longer the best possible. On 40 pairs of
  places each, their cost was 1.3 % above that of a search of the whole map
  at 100 m (5.7 % at worst) and 3.0 % at 200 m (9.1 % at worst). Making the
  graph took 0.6 and 2.8 s on four cores, once at the start. Planning at
  200 m came down from 252 to 45 ms on average.
- **Before this**, ours could not cross such maps at all: at 100 m the search
  hit its limit of a million cells before it got to the opposite corner.
- **Not remembered:** obstacles seen earlier are forgotten once they are out
  of the window, so a blocked passage far away is found blocked again on the
  next visit.
- **Limits:** Nav2 has its shipped parameters. A rolling global costmap would
  save it memory too, but then goals must lie inside it. ROS's own share is
  in all figures. One run each for ours, one or two for Nav2, and maps with
  long runs of equal cells; a map from noisy scans packs less well.

## Next steps

1. Slow down where an obstacle may come out of a doorway; gaps close to the robot's width;
   our SLAM on the MIT Killian Court log, whose map is still wrong
   ([datasets](datasets.md)).
2. Cost penalty in costmap-backed Hybrid-A*.
3. In Gazebo: shorter waits still at the door of layout 86, more room to spare
   when passing and turning, less waiting at doorways and dodging of posts; then a real robot.
