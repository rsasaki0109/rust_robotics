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
| `RobotModel` from URDF (links, joints, limits, collision geometry) | `robot_model::RobotModel::from_urdf_str` | done; meshes parsed but not used for collision |
| `JointModelGroup` (serial chain), tool frame | `KinematicChain`, `with_tool_offset` | done; chains only, no trees or mimic joints |
| `joint_limits.yaml` (velocity / acceleration overrides) | `set_velocity_limits`, `set_acceleration_limits` | done |
| FK, Jacobian | `forward_kinematics`, `link_poses`, `jacobian` | done |
| KDL / TRAC-IK plugin | `ik::solve_ik`, `solve_ik_filtered` | done: LM damped least squares + random restarts |
| `PlanningScene`, world objects, ACM | `collision::PlanningScene` | done: spheres, capsules, boxes |
| Setup Assistant collision matrix (`Adjacent` / `Default` / `Never`) | `generate_collision_matrix` | done |
| Collision padding | `set_padding` | done |
| OMPL RRTConnect + path simplification | `planner::RrtConnect` (+ shortcutting) | done |
| Pose goals via IK | `RrtConnect::plan_to_pose` | done; keeps the closest collision-free IK solution |
| Time-optimal trajectory generation | `time_parameterization::parameterize` | done: corner blends (as in TOTG) + **TOPP-RA** |
| `computeCartesianPath` (eef_step, jump threshold) | `cartesian::compute_cartesian_path` | done |
| Attached objects, grasp/place stages (MoveIt Task Constructor) | — | todo |
| Mesh collision (FCL), octomap | — | todo |
| Ruckig jerk-limited smoothing, servoing (MoveIt Servo) | — | todo |
| Planning request adapters, constraints (orientation, joint) | — | todo |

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
- **Conservative capsules, so "free" means free.** Robot links are bounded
  by capsules that provably contain their URDF cylinder, box and sphere
  geometry; tests check box corners and cylinder rims. Capsule–box distance
  is exact, by golden-section search on the convex distance along the
  segment.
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
| Collision matrix, 10 000 samples | 12–20 ms (9 never-colliding pairs found) |
| IK goal (8 candidates) + RRT-Connect + shortcutting | ~0.1 s, 2.27 rad joint-space path |
| TOPP-RA with collision-checked blends | ~5 ms, 1.68 s trajectory |
| Cartesian approach, 10 cm at 5 mm steps | 0.3 ms, fraction 1.0 |

Micro-benchmarks (`cargo bench -p rust_robotics_manipulation`):

| Benchmark | Time |
|---|---|
| Forward kinematics (6 DOF) | 0.25 µs |
| Jacobian | 0.33 µs |
| Full collision check (self + 2 world boxes) | 0.84 µs |
| IK from the zero configuration | 19 µs |
| RRT-Connect around a wall, incl. shortcutting | 19 ms |
| TOPP-RA on that path (2 mm grid, 10 ms samples) | 4.6 ms |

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

| Planner | Solved | Median plan time per set | Mean duration | Mean joint path | Touching (capsule model) | Max goal error |
|---|---|---|---|---|---|---|
| IK + RRT-Connect + TOPP-RA | 120/120 | 2.8–3.9 ms | 1.46 s | 3.36 rad | 0 | 0.01 mm |
| MoveIt 2 RRTConnect + TOTG | 120/120 | 24–32 ms | 1.64 s | 3.98 rad | 7 | 1.00 mm |

Paired per query, ours plans 8.5x faster (median; faster on 118 of 120) and
its motions are 0.17 ± 0.08 s shorter on average (95 % interval). That
average hides a spread: ours is the quicker motion on 68 of 120 queries.

Limits of the comparison:

- "Touching" uses our capsules, which are fatter than the URDF shapes MoveIt
  checks. The 7 MoveIt trajectories are **not** shown to be real collisions.
- MoveIt's goal error is its goal tolerance (1 mm), not a failure to reach.
- MoveIt's time includes its Python call and planning pipeline, and it checks
  exact shapes; ours checks cheaper capsules and does not support meshes.
- One 6-DOF arm and one table scene, single-shot RRTConnect with default
  settings. MoveIt's other planners, perception, grasping, servoing and
  hardware support are not compared.

## Next steps

1. Extend the parity benchmark to more robots and scenes and to MoveIt's
   other planners.
2. Attached collision objects and a pick-and-place task pipeline
   (approach / grasp / lift / place stages).
3. Mesh collision via convex decomposition, and an octomap world.
4. Jerk-limited smoothing and a servo loop that reuses the IK and
   collision checker.
