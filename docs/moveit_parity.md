# MoveIt parity

Goal: the core of MoveIt's single-arm pipeline in plain Rust, usable
without ROS: URDF in, collision-free time-parameterized trajectory out.
Lives in the `rust_robotics_manipulation` crate (umbrella feature
`manipulation`).

## Run it

```bash
# URDF -> planning scene -> sampled collision matrix -> IK pose goal
# -> RRT-Connect -> TOPP-RA -> Cartesian approach
cargo run --release -p rust_robotics --example headless_arm_motion_planning --features manipulation

# Carry a cup over a wall without tilting it
cargo run --release -p rust_robotics --example headless_arm_constraints --features manipulation

# Grasp a part, lift it over a divider and put it down
cargo run --release -p rust_robotics --example headless_pick_and_place --features manipulation

# Reach into a bin made of triangles; with arguments, try another URDF
cargo run --release -p rust_robotics --example headless_arm_meshes --features manipulation

cargo bench -p rust_robotics_manipulation --bench manipulation
```

The example places a 6-DOF arm next to a table with a divider on it. The arm
plans from one side of the divider to 12 cm above a part on the other side,
with the gripper pointing down, then moves straight down 10 cm. It fails if
any trajectory sample touches an obstacle, breaks a joint limit, or misses
the target.

## Component map

| MoveIt | `rust_robotics_manipulation` | Status |
|---|---|---|
| `RobotModel` from URDF (links, joints, limits, collision geometry) | `RobotModel::from_urdf_file`, `from_urdf_str` + `load_meshes` | done; STL and OBJ meshes, no DAE |
| `JointModelGroup` (serial chain), tool frame | `KinematicChain`, `with_tool_offset` | done; one chain is planned for, other joints (fingers, mimic joints included) stay where `chain_with` puts them |
| `joint_limits.yaml` (velocity / acceleration overrides) | `set_velocity_limits`, `set_acceleration_limits` | done |
| FK, Jacobian | `forward_kinematics`, `link_poses`, `jacobian` | done |
| KDL / TRAC-IK plugin | `ik::solve_ik`, `solve_ik_filtered` | done: LM damped least squares + random restarts |
| `PlanningScene`, world objects, ACM | `collision::PlanningScene` | done: spheres, capsules, boxes, meshes |
| Setup Assistant collision matrix (`Adjacent` / `Default` / `Never`), `disable_collisions` of an SRDF | `generate_collision_matrix`, `allow_from_srdf` | done; the rest of an SRDF is not read |
| Collision padding | `set_padding` | done |
| OMPL RRTConnect + path simplification | `planner::RrtConnect` (+ shortcutting) | done |
| Pose goals via IK | `RrtConnect::plan_to_pose` | done; tries the closest solutions first, then all found at once |
| Time-optimal trajectory generation | `time_parameterization::parameterize` | done: corner blends (as in TOTG) + **TOPP-RA** |
| `computeCartesianPath` (eef_step, jump threshold) | `cartesian::compute_cartesian_path` | done |
| Attached collision objects | `PlanningScene::attach_object`, `detach_object` | done |
| Pick and place of the MoveIt Task Constructor | `pick_place::PickPlace`, `box_grasps` | done for a fixed order of stages; no freely composed tasks, no finger motions |
| Mesh collision (FCL) | `mesh::Mesh` | done, exact for hollow shapes too |
| Octomap | — | todo |
| Ruckig jerk-limited smoothing, servoing (MoveIt Servo) | — | todo |
| Path constraints (orientation, position) | `constrained::ConstrainedRrtConnect` | done; one axis or the whole orientation, position box; no joint or visibility constraints |
| Planning request adapters | — | todo |

## Where we already differ on purpose

- **TOPP-RA instead of a numerically integrated TOTG.** With joint velocity
  and acceleration box limits, the admissible path accelerations at a grid
  point form an interval whose ends are piecewise linear in the squared path
  speed. The controllable sets therefore have a closed form, and the
  parameterization needs no LP solver. It uses the interpolation scheme, so
  limits are enforced at both ends of every grid step. Tests check that a
  blended square path stays within 0.5 % of the acceleration limits, that
  1-D paths match analytic bang-bang and trapezoid durations, and that
  velocity scaling stretches time exactly.
- **Blends are collision checked.** TOTG's corner blends leave the planner's
  validated segments. `parameterize_collision_free` checks the timed
  trajectory and halves the blend deviation until it is collision-free. At
  zero deviation the trajectory follows the original segments exactly. In
  the example this keeps blends on, with a duration of 1.7 s.
- **Exact shapes, capsules where they do.** Boxes, cylinders, capsules and
  spheres of the links are checked as they are. Distances from cylinders are
  worked out with GJK, but only within 2 cm of something; further away the
  capsule around the cylinder does. Tests compare the distances with
  alternating projections. Until December 2026 links were checked as capsules
  up to 1.4 times as thick as they are, which ruled out some tasks.
- **Continuous motion checks.** Motions are not sampled at a fixed step. From
  each checked state the check advances only as far as no link can cover its
  measured clearance, so thin obstacles cannot be stepped over. The parity
  benchmark exposed one such miss in 120 trajectories with the earlier
  0.01 rad sampling; a test sweeps the arm past 1 mm needles.
- **Deterministic.** IK restarts, RRT-Connect sampling, shortcutting and
  collision-matrix sampling all take explicit seeds, so the same inputs give
  the same trajectory.

## Numbers so far

The example in release mode, on the same development container, single
thread:

| Stage | Result |
|---|---|
| URDF parse + chain | 0.2 ms |
| Collision matrix, 10 000 samples | 42 ms (11 never-colliding pairs found) |
| IK goal (8 candidates) + RRT-Connect + shortcutting | 12 ms, 2.25 rad joint-space path |
| TOPP-RA with collision-checked blends | 0.6 ms, 1.67 s trajectory |
| Cartesian approach, 10 cm at 5 mm steps | 0.1 ms, fraction 1.0 |

Micro-benchmarks (`cargo bench -p rust_robotics_manipulation`):

| Benchmark | Time |
|---|---|
| Forward kinematics (6 DOF) | 0.21 µs |
| Jacobian | 0.27 µs |
| Full collision check (self + 2 world boxes) | 2.3 µs |
| IK from the zero configuration | 8.5 µs |
| RRT-Connect around a wall, incl. shortcutting | 15 ms |
| TOPP-RA on that path (2 mm grid, 10 ms samples) | 0.31 ms |

## Same-problem comparison with MoveIt

`parity_benchmark` exports the arm (URDF, an SRDF whose disabled pairs come
from our sampled collision matrix, KDL kinematics, joint limits with
acceleration), the table scene and 30 tool0 pose queries;
`scripts/parity/moveit_bench.py` plans them with `moveit_py` (OMPL + time
optimal parameterization, no config package needed) and `compare` scores
every trajectory with the same collision model, limits and goal error. See
[scripts/parity/README.md](../scripts/parity/README.md).

Measured in December 2026 on one 4-core Ubuntu 24.04 cloud container, ROS 2 Jazzy
debs (MoveIt 2.12.4), planners run one after the other. Four problem
sets (`--seed 0 100 200 300`); the planner was tuned on seed 0 only.
Our time includes IK, RRT-Connect, shortcutting and collision-checked
TOPP-RA; MoveIt's is `plan()` with OMPL RRTConnect, the default adapters and
TOTG.

| Planner | Solved | Median plan time per set | Mean duration | Mean joint path | Touching | Max goal error |
|---|---|---|---|---|---|---|
| IK + RRT-Connect + TOPP-RA | 120/120 | **0.2–0.3 ms** | 1.49 s | 3.39 rad | 0 | 0.01 mm |
| MoveIt 2 RRTConnect + TOTG | 120/120 | 21–25 ms | 1.63 s | 3.89 rad | 0 | 1.00 mm |

Paired per query, ours plans 78x faster (median; faster on all 120) and
its motions are 0.14 ± 0.09 s shorter on average (95 % interval). That
average hides a spread: ours is the quicker motion on 65 of 120 queries.

### What made it faster

Until December 2026 ours took 2.8–3.9 ms on such queries. A profile showed that
collision checks were a small part, so batching them would have gained little:

- **Timing** took most of it. The limits are now worked out once per straight
  stretch instead of every 2 mm, and the highest controllable speed comes from
  where the limits cross instead of 80 halvings (2.2 → 0.2 ms).
- **IK** let attempts that were stuck at a joint limit run for all 150
  iterations. They now end when 10 iterations bring next to nothing. On 2000
  random poses as many were solved as before (1999), in 66 instead of 281 µs on
  average.
- **Collision checks** use the exact distance from a capsule to a box in closed
  form instead of a search, and a trajectory is checked as a whole
  (`PlanningScene::is_path_valid`), so clearance measured at one sample also
  counts for the next ones.

On 240 queries, half of them not used while working on this, the paths had the
same length and duration as before and the same ones failed. **Problems that take
a long search gain less**, about 1.5 to 2 times: around a wall 20 → 15 ms.
The exact shapes that came afterwards cost time where the arm passes close to
something: the slowest query takes 15 ms.

Limits of the comparison:

- Earlier versions of this page listed 6 MoveIt trajectories as touching
  something. That was due to our capsules, which were fatter than the URDF
  shapes. With the shapes as they are, none does.
- MoveIt's goal error is its goal tolerance (1 mm), not a failure to reach.
- MoveIt's time includes its Python call and planning pipeline.
- One table scene, other arms [below](#arms-made-of-meshes), single-shot RRTConnect with default
  settings. MoveIt's other planners, perception, servoing and hardware support
  are not compared.

## Arms made of meshes

Real URDFs describe their links by triangle meshes. `RobotModel::from_urdf_file`
reads them, and `Shape::Mesh` does the same for objects. A mesh is checked in
three stages, each only if the one before leaves the question open: the capsule
around it, its convex hull (GJK), and, if it is not convex, the triangles
themselves in a tree of boxes. Hollows therefore stay hollow, without splitting
the mesh into convex pieces first. `headless_arm_meshes` reaches into a bin.

**Do both see the same collisions?** Panda, UR5e, UR10 and Fanuc M-10iA from the
ROS packages, 5000 random states each, self-collisions and the table scene:
MoveIt (FCL) and we agree on all 20 000.

**Planning**, 30 queries per arm that were not used to develop this
(`--seed 300`), scene 1.5 and 1.6 times as large for the UR10 and the Fanuc:

| | Solved, ours | MoveIt 2 | Plan time, ours | MoveIt 2 | Motion, ours | MoveIt 2 | State check, ours | MoveIt 2 |
|---|---|---|---|---|---|---|---|---|
| Panda (7 joints) | 30/30 | 28/30 | **0.6 ms** | 27.5 ms | 1.40 s | 1.72 s | 4.3 µs | 10.5 µs |
| UR5e | 30/30 | 30/30 | **1.2 ms** | 48.9 ms | 1.24 s | 2.47 s | 10.1 µs | 11.8 µs |
| UR10 | 30/30 | 30/30 | **1.0 ms** | 37.5 ms | 1.54 s | 2.54 s | 15.2 µs | 13.1 µs |
| Fanuc | 30/30 | 30/30 | **0.3 ms** | 27.2 ms | 1.03 s | 1.25 s | 36.4 µs | 22.4 µs |

Plan times are medians, motions the mean over the queries that both solved.

- **Per query** ours is 45 times faster (median) and faster in 111 of the 118 that
  both solved.
- **The slowest are slow:** 3.6 s for one query of the UR10 and 0.7 s for one of the
  UR5e, most of it spent on shortening the path. MoveIt's slowest took 5 s, its
  limit.
- **A single check** is no faster than FCL for the UR10 and the Fanuc, whose hollow
  links are close to each other all the time. Plans are quick because most of them
  need few checks.
- **UR motions are shorter**, probably because their joints can turn by two full
  turns and ours takes the nearest of several equal positions.
- **Touching:** none of our trajectories, one of MoveIt's (UR5e).
- **During development** (seed 0) 13 of the first 94 queries failed: ours had
  picked one arm posture as goal, which was sometimes cut off from the start. Now
  it searches towards all of them at once and solves 119 of 120. It gives up on
  the last one only after 17 s; lower `max_iterations` where that matters.
- **Limits:** no DAE files, and something wholly inside a mesh whose surface has
  gaps may not be noticed.
## Constraints along the way

`ConstrainedRrtConnect` plans motions during which the tool keeps to
`ToolConstraint`s: an axis that points one way (a cup kept upright), a whole
orientation, or a box for the position, which can be as thin as a plane. Random
joint states hardly ever keep such a constraint, so every step of the search is
pulled back onto it with the Jacobian, after CBiRRT (Berenson, Srinivasa, Ferguson
and Kuffner, 2009). The motions between two states are checked without gaps, as
for collisions, and may exceed a tolerance by 2 % at most; rounded corners are
checked again after timing. All solutions of the inverse kinematics found are
goals at once, because a constraint can cut joint space into parts.

`headless_arm_constraints` carries a cup over a wall, 50 tasks, tilt up to
2.9°:

| | Solved | Plan time, median | Motion, median | Worst tilt |
|---|---|---|---|---|
| No constraint | 50/50 | 11–13 ms | 1.5 s | 54° |
| Cup kept upright | 50/50 | 23–27 ms | 3.0 s | 2.4° |

The scene of the comparison above, with the tool pointing down within 3° from
start to end (`--upright 3`), 60 queries not used to develop this (seeds 200 and
300), three attempts each. MoveIt gets the same demand as an orientation
constraint and searches either as it does by default or in OMPL's projected
state space:

| | Ours | MoveIt 2 | MoveIt 2, projected |
|---|---|---|---|
| Solved | **58/60** | 49/60 | 52/60 |
| Plan time, median of all | **1.0 ms** | 1481 ms | 1110 ms |
| – longest | 0.34 s | 5 s (its limit) | 5 s (its limit) |
| Worst tilt | 3.0° | 2.9° | 3.1° |

- **Per query** ours is 665 and 393 times faster (median) and faster in every one
  that both solved. MoveIt's two ways ran at the same time, on two of four cores.
- **Motions take as long:** 1.69 s against 1.83 s (between 0.29 s shorter and
  0.01 s longer), and 1.72 s against 1.82 s in the projected space.
- **The two that ours did not solve** MoveIt did not solve either.
- **During development** (seeds 0 and 100) four queries failed at first, which led
  to searching from all goals at once.
- **Attempts:** MoveIt counts as having solved a query if one of its three
  attempts did; ours counts the first only.
- **Limits:** one arm at one table. MoveIt has its default settings; precomputed
  constraint approximations, which it also offers, were not tried. Its
  tolerance is about two axes, so it may tilt a little further in between.

## Pick and place

`PickPlace` is given an object, ways to grasp it and poses to put it in, and
plans the whole task: reach, approach, lift, transfer, lower, retreat. While it
is held the object is part of the arm: it must not touch anything except the
hand, and what it stands on while it is lifted and lowered. Because the grasp
decides how the object can be put down, both ends are solved first and the
long motions between them last; if one combination does not work, others are
tried. If none does, the error says which part of the task was the obstacle.

The MoveIt Task Constructor (0.1.8) got the same tasks through
`scripts/parity/moveit_pick_place.py`: boxes of random size and pose on the
table of the comparison above, to be put down across the divider, with the same
grasps, distances and symmetric final poses. 120 tasks not used to develop this
(`--seed 101 102`), scored by playing the stages back in one scene:

| | Ours | MoveIt Task Constructor |
|---|---|---|
| Solved | 78/120 | 78/120 (the same ones) |
| Plan time, median | **31 ms** | 174 and 191 ms |
| – longest | 57 ms | 2.1 s |
| Motion, mean | **4.52 s** | 4.80 s |
| Something touched | **0** | 4 |

- **The other 42** neither solved. They are most likely out of reach of this
  arm: on 120 further tasks, about 50 times the search for arm postures solved
  none more (89 both times).
- **What touched** were the part or a link and the divider, for a moment between
  two of the states that MoveIt checks. Here motions are checked without gaps.
- **Its settings:** RRTConnect and stopping at the first solution, as here, and
  5 ms for the postures of each grasp. With 50 ms it took 0.9 s and solved
  no more on the development tasks.
- **Limits:** boxes, one arm without finger joints, one table. The Task
  Constructor can put stages together in any way and also returns several
  solutions to choose from.

## Next steps

1. Extend the parity benchmark to more scenes and to MoveIt's other planners.
2. Pick and place with finger motions, handing over, and stages in any order.
3. An octomap or point cloud as world.
4. Jerk-limited smoothing and a servo loop that reuses the IK and
   collision checker.
