# MoveIt parity

Goal: the core of MoveIt's single-arm pipeline in plain Rust, usable
without ROS: URDF in, collision-free time-parameterized trajectory out.
Lives in the `rust_robotics_manipulation` crate (umbrella feature
`manipulation`).

## Run it

```bash
# Your own arm: finds joints, tool and meshes, says what is wrong with the file, and plans
cargo run --release -p rust_robotics --bin rr-arm -- robot.urdf --to 0.4,0.2,0.4

# URDF -> planning scene -> sampled collision matrix -> IK pose goal
# -> RRT-Connect -> TOPP-RA -> Cartesian approach
cargo run --release -p rust_robotics --example headless_arm_motion_planning --features manipulation

# Carry a cup over a wall without tilting it
cargo run --release -p rust_robotics --example headless_arm_constraints --features manipulation

# Grasp a part, lift it over a divider and put it down
cargo run --release -p rust_robotics --example headless_pick_and_place --features manipulation

# Swap two parts and stack them with fingers: 24 steps put together freely
cargo run --release -p rust_robotics --example headless_arm_task --features manipulation
cargo run --release -p rust_robotics --example headless_arm_retry --features manipulation

# Reach into a bin made of triangles; with arguments, try another URDF
cargo run --release -p rust_robotics --example headless_arm_meshes --features manipulation

# Avoid what two depth cameras see
cargo run --release -p rust_robotics --example headless_arm_point_cloud --features manipulation

# Follow commands moment by moment, as from a joystick or a camera
cargo run --release -p rust_robotics --example headless_arm_servo --features manipulation

# Carry a tray no faster than what lies on it can stand
cargo run --release -p rust_robotics --example headless_arm_load --features manipulation

# Seven plans that fail: why, and what helps
cargo run --release -p rust_robotics --example headless_arm_explain --features manipulation

# Tasks that fail: which step, why, and what helps
cargo run --release -p rust_robotics --example headless_arm_task_explain --features manipulation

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
| `RobotModel` from URDF (links, joints, limits, collision geometry) | `RobotModel::from_urdf_file`, `from_urdf_str` + `load_meshes` | done; STL, OBJ and DAE meshes |
| `JointModelGroup` (serial chain), tool frame | `KinematicChain`, `with_tool_offset` | done; one chain is planned for, on which mimic joints follow their leader; other joints (fingers) stay where `chain_with` puts them |
| `joint_limits.yaml` (velocity / acceleration overrides) | `set_velocity_limits`, `set_acceleration_limits` | done |
| FK, Jacobian | `forward_kinematics`, `link_poses`, `jacobian` | done |
| KDL / TRAC-IK plugin | `ik::solve_ik`, `solve_ik_filtered` | done: LM damped least squares + random restarts |
| `PlanningScene`, world objects, ACM | `collision::PlanningScene` | done: spheres, capsules, boxes, meshes, voxels |
| Setup Assistant collision matrix (`Adjacent` / `Default` / `Never`), `disable_collisions` of an SRDF | `generate_collision_matrix`, `allow_from_srdf` | done; the rest of an SRDF is read as well, see [settings made for MoveIt](#settings-made-for-moveit) |
| The program `xacro` | `xacro::from_file`, or `rr-arm` with a xacro file | done, see [xacro without ROS](#xacro-without-ros) |
| `*_moveit_config` packages | `ArmSetup::from_moveit`, or `rr-arm` with the folder | done: groups, poses, pairs of links and joint limits, see [settings made for MoveIt](#settings-made-for-moveit) |
| Setup Assistant as a whole | `setup::ArmSetup`, command `rr-arm`, and [in the browser](https://rsasaki0109.github.io/rust_robotics/playground/?tab=urdf) | done without questions: arm, tool, matrix and home state are worked out; writes an SRDF, no launch files or controllers |
| Collision padding | `set_padding` | done |
| OMPL RRTConnect + path simplification | `planner::RrtConnect` (+ shortcutting) | done |
| Pose goals via IK | `RrtConnect::plan_to_pose` | done; tries the closest solutions first, then all found at once |
| Time-optimal trajectory generation | `time_parameterization::parameterize` | done: corner blends (as in TOTG) + **TOPP-RA** |
| `computeCartesianPath` (eef_step, jump threshold) | `cartesian::compute_cartesian_path` | done |
| Attached collision objects | `PlanningScene::attach_object`, `detach_object` | done |
| MoveIt Task Constructor | `task::Task`, `Step`, `Gripper`; `pick_place::PickPlace`, `box_grasps` | done for one arm: steps in any order, choices, fingers, several solutions; no two arms, no stages of one's own |
| Mesh collision (FCL) | `mesh::Mesh` | done, exact for hollow shapes too |
| Octomap and its updater for point clouds | `voxels::VoxelMap`, `Shape::Voxels` | done: points in, voxels out; no depth images, no reading of octomap files |
| Ruckig jerk-limited smoothing | `time_parameterization::parameterize_smooth`, `set_jerk_limits` | done, for whole trajectories |
| Servoing (MoveIt Servo) | `servo::Servo`, `detour::PoseServo` | done: joint and tool velocities, poses; slides along obstacles; keeps constraints on the tool; plans a way around when stuck; no messages or controllers around it |
| No counterpart: loads that slip or spill | `load::Load`, `set_load` | done for timing and servoing; one load per arm, no sloshing |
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
- **Continuous motion checks.** Motions are not sampled at a fixed step. The
  middle of a motion is checked first; pairs with less clearance there than they
  can cover until the ends are looked at again in both halves, and so on. Thin
  obstacles cannot be stepped over, and collisions tend to show early. The parity
  benchmark exposed one such miss in 120 trajectories with the earlier
  0.01 rad sampling; a test sweeps the arm past 1 mm needles.
- **Deterministic.** IK restarts, RRT-Connect sampling, shortcutting and
  collision-matrix sampling all take explicit seeds, so the same inputs give
  the same trajectory, unless `max_time` limits the time for a plan.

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
  settings. MoveIt's other planners, perception and hardware support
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
(`--seed 400`), five attempts each, scene 1.5 and 1.6 times as large for the UR10
and the Fanuc:

| | Solved, ours | MoveIt 2 | Plan time, ours | MoveIt 2, if in time | Attempts out of time (5 s), MoveIt 2 | Motion, ours | MoveIt 2 |
|---|---|---|---|---|---|---|---|
| Panda (7 joints) | 30/30 | 29/30 | **0.6 ms** | 26.7 ms | 0 % | 1.47 s | 1.90 s |
| UR5e | 30/30 | 30/30 | **0.6 ms** | 35.3 ms | 39 % | 1.40 s | 3.00 s |
| UR10 | 30/30 | 29/30 | **0.9 ms** | 36.4 ms | 45 % | 1.43 s | 3.45 s |
| Fanuc | 28/30 | 28/30 | **0.5 ms** | 28.4 ms | 10 % | 1.28 s | 1.40 s |

Plan times are medians, those of MoveIt without the attempts that ran out of time.
Motions are means over the queries that both solved. MoveIt counts as having
solved a query if one of its attempts did, ours only if the first did.

- **Per query** ours is 54 times faster (median) and faster in 114 of the 116 that
  both solved, attempts out of time not counted.
- **The slowest** plan that ours found took 0.6 s. The slowest of an earlier set
  (`--seed 300`), on the UR10, went from 6.8 to 1.5 s, and the sum over each arm to
  between a sixth and two thirds, with paths of the same length. Two changes did
  that: motions are checked from the middle, looking closer only at the pairs that
  need it, and shortcuts end once 50 of them gain less than 1 %.
- **Giving up** takes long, up to 9 s on the Fanuc for the two queries it did not
  solve. `max_time` in `RrtConnectConfig` sets a limit; a path found by then
  is returned as it is.
- **A single state check** takes 3, 8, 20 and 45 µs for the four arms, that of MoveIt
  15, 11, 19 and 22 µs. The hollow links of the last two are close to each other
  all the time. Plans are quick because most of them need few checks.
- **Checking the checks:** of 6329 random motions between obstacles that ours
  accepted, none touched anything at 401 states along the way.
- **UR motions are shorter**, probably because their joints can turn by two full
  turns and ours takes the nearest of several equal positions.
- **Touching:** none of our trajectories, three of MoveIt's (two on the UR5e, one on
  the Fanuc).
- **During development** (seed 0) 13 of the first 94 queries failed: ours had
  picked one arm posture as goal, which was sometimes cut off from the start. Now
  it searches towards all of them at once and solves 119 of 120.
- **Limits:** something wholly inside a mesh whose surface has
  gaps may not be noticed.

## From a URDF to a plan

MoveIt plans once a package with the settings of the robot exists: groups, end effector, collision
matrix, poses, joint limits, kinematics and controllers. The Setup Assistant asks for them one by
one. `rr-arm`, or `ArmSetup` in a program, works them out from the URDF:

```text
$ rr-arm ur5e.urdf --to 0.5,0.2,0.5,3.14159,0,0 --box 0.4,-0.6,0.2,0.05,0.4,0.4
ur, set up in 0.1 s
  arm    world -> tool0, 6 joints: shoulder_pan_joint, shoulder_lift_joint, elbow_joint, ...
  links  7 with a shape, 10 of their 21 pairs need no collision check
  home   0.069, -0.176, 1.921, 0.642, -0.953, 0.877
note: a URDF has no acceleration limits; assumed 6.3, 6.3, 6.3, 6.3, 6.3, 6.3 rad/s^2, ...
Tried out: 50/50 random tool poses reached (0.01 ms each), 50/50 motions planned (0.7 ms each, ...)
Planned in 1 ms: a motion of 1.30 s to 0.130, -0.974, 0.755, 1.790, 1.571, 1.701
```

- **The arm** is the row of joints up to where it parts into fingers. Two arms on a torso are two
  arms; wheels, legs and heads are none. `--base` and `--tip` choose another one.
- **Meshes** are looked for around the file, in a folder with the right `package.xml`, in
  `$AMENT_PREFIX_PATH` and in `--packages`. A missing one is an error that says where it should
  be, while the others are still read.
- **What is wrong with the file** is listed: limits in degrees, meshes in millimetres (made
  smaller), a velocity limit of 0, links without a collision shape (what they look like is used),
  links that always touch, and links that make most states impossible.
- **Links that need no check** are those that never come within 2 cm in 5000 random states, and
  not within 5 mm when they are brought together on purpose. Random states alone, as the Setup
  Assistant uses them, are not enough: that way the UR10e's base and wrist were taken for a pair
  that never touches, and they do in 1 of 7000 states.
- **`--upright 5`** keeps the tool as upright on the way as it is at the start, up to 5°, and
  `--from X,Y,Z` starts at a place. If there is no way, it says why, see
  [below](#when-the-tool-has-to-keep-to-something). On 58 URDF files of the kind below (some of
  them twice, from different packages) it was asked for four places around the home state of
  each, 0.2 to 0.3 of the way from the base to the tool away. Without `--upright` 205 of the 232 could be planned,
  with it 204 (0 to 51 ms, tilt 5.0° at most), among them 27 of 28 for arms with four or
  five joints. "Upright" takes the base to stand level.
- **`--save`** writes a program to start from, an SRDF, and the plan for the
  [browser](#looking-at-it-in-the-browser).

How well that works was tried on robots from ROS packages and `example-robot-data`. While it was
made, it saw 55 URDF files. Then it was tried once on 44 others: more URs, KUKA Agilus and Elite
arms, and robots with two arms.

| | seen before | new |
|---|---|---|
| robots | 55 | 44 |
| right arm chosen | 32 of 34 with a human-made SRDF | 42 |
| set up, median / longest | 0.2 s / 5.3 s | 0.3 s / 5.5 s |
| random motions planned | 1637 of 1650 | 2085 of 2091 |
| time per plan, median | 0.9 ms | 1.8 ms |
| unchecked pairs that touch in 200 000 states | 0 of 182 | 0 of 195 |

- **Arms:** the two that differ from the SRDF are a Z1, where the SRDF counts the gripper as part
  of the arm, and the Stretch, whose SRDF leaves out the joints that follow another one; ours moves
  them along. Of the new ones, it chose the neck of the Romeo first, which was then corrected, and
  still takes the spine of a model of the human body for an arm.
- **Slow ones:** the Romeo takes 2.6 s per plan, as its wrist is made of dense meshes that nearly
  always touch, of which `rr-arm` warns. The human takes 0.4 s.
- **Pairs** were counted on 26 and 41 robots, and the way to find them was improved after three of
  the new robots had one that touches. So the zero there is not from robots it had never seen.
- **Motions that fail** are mostly those of a few arms: 5 of 13 on the arm of a Hextilt drone, and
  5 of 30 on each of the two OpenMANIPULATOR-Y. A plan is given 2 s; that their goals cannot be
  reached from the home state is likely, but was not proven.
- **In the browser**, [Your Arm](https://rsasaki0109.github.io/rust_robotics/playground/?tab=urdf)
  does the same with a folder that is dropped on the page, or a .zip. It shows the arm in 3D with
  the list of what is wrong, plans to wherever the tool is dragged, says why when there is no way,
  and saves the SRDF and the plan. Nothing is sent anywhere. If the meshes are missing, their folder
  can be dropped afterwards. *Keep the tool upright* does what `--upright` does, and *Start from
  there* makes the goal the start. 19 folders with robots, most of them from the lists above, opened with
  the arm moving 2.8 s after the drop (median) in Chromium, without a graphics card; 18 took less
  than 5 s and the Romeo 15 s, as it is slow to plan for. In programs: `ArmSetup::from_files`.
- **Limits:** acceleration limits and grasps are not in a URDF and stay up to you, unless there are
  [settings made for MoveIt](#settings-made-for-moveit). Nothing was tried
  on a real arm.

### Settings made for MoveIt

Whoever has a `*_moveit_config` need not set the arm up again:

```text
$ rr-arm moveit_resources_panda_moveit_config --to extended
  group  panda_arm
  poses  ready, extended
WARNING: panda_link2 and panda_link6 do touch, in less than 1 % of all states, such as at 2.814,
  0.701, 1.452, ..., although the SRDF says never, so MoveIt does not check them: checked here. ...
```

- **What is taken over:** the groups as arms (`--group`), named poses (`--from`, `--to`), links that
  are not checked against each other, limits on positions, velocities, accelerations and jerks, and
  the default scaling factors: with `ArmSetup::timing`, as `rr-arm` uses it, the arm moves as fast as
  before. The robot is found from what the Setup Assistant noted down, or by the names in the SRDF; `rr-arm robot.urdf --moveit FOLDER` names it.
- **What is not:** planners, solvers, controllers and sensors, which are settings of MoveIt's plugins. For those who
  stay with MoveIt they are [checked](#are-your-files-for-moveit-right).
  Groups that branch, such as an arm with its fingers, are no arm here.
- **What is checked:** poses beyond the limits or in collision, names that the robot does not have,
  and pairs of links that the SRDF calls `Never`. The Setup Assistant writes that if they did not
  touch in its random states, and from then on MoveIt lets them go through each other.
- **What came of it:** 86 combinations of a robot and its settings, from 16 packages for UR, KUKA,
  Elite, Kinova, Franka and others. For 27 of them the package with the robot was not there. The other 59 were set up in 0.2 s
  (median, at most 4.2 s), and 1765 of 1770 random motions were planned. The joints of the group were those
  that MoveIt 2.12 finds in all 59.
- **Links that touch although they are called `Never`:** see [below](#an-srdf-that-misses-collisions).
- **In the browser**, drop the `*_moveit_config` together with the robot's folder, or one after the other. 12
  such pairs opened within 1.7 to 7.2 s. There are buttons for groups and poses.

### Are your files for MoveIt right?

A `*_moveit_config` has five YAML files that have to go with the robot and with each other. MoveIt says little about
mistakes in them: it ends right after its start, or takes no notice. `rr-arm --check` looks at all five, without ROS:

```text
$ rr-arm my_moveit_config --check --fix fixed
kinematics.yaml:5: error: arm.kinematics_solver_timeout: has to be a number with a point, like 1.0: move_group ends
  right after its start (1 -> 1.0)
moveit_controllers.yaml:13: error: ...joints: the robot has no joint jont3 ... (jont3 -> joint3)
ros2_controllers.yaml:16: warning: arm_controller.constraints.goal_tme: this controller has no such setting (goal_tme -> goal_time)
```

| File | What is looked for |
|---|---|
| `kinematics.yaml` | groups that the SRDF does not have, solvers that do not exist, misspelt settings, kinds of values |
| `joint_limits.yaml` | joints that the robot does not have, limits without `has_...: true`, joints without an acceleration limit, kinds of values |
| `ompl_planning.yaml` | plugins and adapters, as before ROS 2 Jazzy too, planners and their settings, groups |
| `moveit_controllers.yaml` | joints that no controller moves, types and names of actions, controllers without a section |
| `ros2_controllers.yaml` | types, interfaces, settings of each controller, joints that differ from those of `moveit_controllers.yaml` |

What MoveIt 2.12 of ROS 2 Jazzy makes of such mistakes, tried out one by one:

- **`max_velocity: 1` instead of `1.0`** ends `move_group` right after its start; so do `"1.0"`, and `max_solver_iterations: 100.0`
  the other way round.
- **No `max_acceleration`, or `has_acceleration_limits: false`:** everything starts, and no motion can be planned.
- **`longest_valid_segment_fraction: 1`** is left out, and with a point, `1.0`, MoveIt plans through collisions and then refuses its own path.
- **A misspelt name of a setting** is ignored without a word. So is `has_position_limits: false`: positions count all the same.
- **One joint more or fewer in one of the two controller files:** the controller refuses each motion.
- **`planning_plugin` and adapters in one text, as in Humble and Iron:** `move_group` ends. `--fix` writes the lists for Jazzy and later.

`--fix FOLDER` writes the files with what is beyond doubt corrected; comments and all else stay, and your files are left alone. Limits that are missing are left to you, as only you know the arm.
The [GitHub Action](../actions/check-moveit/README.md) looks at the same files and marks the lines, and the
[Your Arm page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=urdf) shows them for a dropped `*_moveit_config`, with a button to save the corrected ones. In programs: `moveit_check::Config`.

**Published packages:** the 16 `*_moveit_config` for ROS 2 Jazzy that we got hold of, of the Panda, UR, KUKA, Kinova, Elite, TurtleBot3 and others:

- 2 of 16 cannot move the arm as they are. **TurtleBot3 manipulation** has no acceleration limits, and its launch files still set up planning as before Jazzy; the **KUKA iiwa** has no acceleration limits. Real MoveIt says
  the same: `move_group` ends, or every motion fails with "No acceleration limit". For the iiwa, planning works with limits put in.
- 7 more have settings without effect, such as `start_state_max_bounds_error`, or settings for groups of another robot. The Panda has a hand without a controller in the default file.
- We found no wrong alarm in the 16, having looked at each finding.

**Against MoveIt:** `scripts/parity/moveit_config_check.py` starts the real `move_group` and ros2_control with
simulated hardware, asks for inverse kinematics, plans and moves, and notes which settings were read. What is compared is whether something breaks, something is ignored or all is well:

| Files of the Panda | Same answer at once | Once run alone |
|---|---|---|
| 106 mistakes made on purpose, from which the rules were made | | 100 |
| 100 with one or two mistakes made at random | 90 | 94 |
| 100 more, never seen before | 96 | 97 |

- What differed at first and not alone were controllers that did not come up in our test, as three robots ran at once.
- **In the last row all 3 differences are harmless:** two are settings of planners that were not in use, which MoveIt does not mention and the check does, and one is
  a `max_jerk` that is switched off, which the check takes for wanted. In both random rows the check named everything that broke, and called nothing an error that worked.
- One of the 106 breaks and is only mentioned as a note: a `kinematics.yaml` wrapped in `/**`, which is right for some launch files and not for others.
- **Corrected files:** of all these `--fix` changed 241, and 234 had nothing left to do by hand. 208 of them then said the same as the good files; the other 26 went
  back to MoveIt, and all started and moved. Two corrections did harm or were the wrong way round when we tried that first, and are not made any more.

**What it cannot know:** Iron, Rolling and older versions were not tried. Solvers, planners and controllers of your own are named
and left alone. What launch files change is not seen, but for `planning_plugin`, `planning_plugins` and the spawner. Whether limits are right for the arm, it cannot say. Sensors, Pilz, STOMP and CHOMP files are not looked at.

### Settings that make trouble once the arm moves

A file can be right in all of this, and MoveIt still finds no way into the shelf, or says that a way is good which goes through the
board. So we measured it: the real MoveIt 2.12.4 of ROS 2 Jazzy, one setting changed at a time, with arms that reach into a shelf and
out again, between rods, around boxes and past a wall, and that carry something level. `--check`, the page and the action name those
settings that made a difference again and again, with what was measured and what to write instead. They are not mistakes, so they do not
count for the end with 1, and `--fix` leaves them alone:

```text
$ rr-arm my_moveit_config --check
MoveIt takes these, and they make trouble once the arm moves:
  config/ompl_planning.yaml:146: panda_arm.longest_valid_segment_fraction: the planner looks for collisions only after every 20 degrees
  that the joints turn together, and steps over what is thin. Some of these plans are refused in the end, others go through things and
  MoveIt says that they are good
    better: panda_arm.longest_valid_segment_fraction: 0.001, panda_arm_hand.longest_valid_segment_fraction: 0.001
    measured: into and out of a shelf with boards of 2 cm, 47 of 80 plans were good for MoveIt and 19 of these went through it (Panda);
    with 0.001 79 and 3, which only grazed it ...
```

| What is named | What we saw | `--tune` |
|---|---|---|
| The planner looks for collisions too seldom: `longest_valid_segment_fraction` counts in shares of all joint ranges together, so the 0.01 that is taken without it is 20 degrees for a Panda and 40 for a UR | plans found between rods 43 of 80, with 0.001 77; through a rod 15, then 5 | writes one for the arm |
| A planner that needs a `projection_evaluator` and has none (KPIECE, SBL and five more) | not one plan, and most end MoveIt | adds it |
| A planner that always uses up its time (RRTstar, PRMstar and three more) | 5 s each time, motions hardly shorter | takes an RRTConnect that is in the file |
| Joints that can turn nearly twice round | UR5e from and to the shelf 58 of 80, 73 with half the range; but 72 and 58 with the tool upright | left to you |
| No `default_velocity_scaling_factor`, or 0.1, which is the same | programs that do not ask for a speed move at a tenth: 15 s instead of 3.3 s | left to you, as faster is not safer |

`rr-arm my_moveit_config --check --tune FOLDER`, or the second button on the page, writes them, with the corrections and with your
comments. **The arm moves in another way then, so look at the changes and try them.** In a program it is `Check::advice` and
`Config::take_advice`.

These settings were found with a Panda and a UR5e. Then we took four arms that had not been used before, as they are published (KUKA iisy 11,
Elite CS66, Kinova Gen3 lite, FANUC M-10iA), and a scene that had not been used either, a deep bin, and planned before and after `--tune`, and the two known
arms with new goals. A way counts as going through something if the curve that the controller drives does, looked at every 0.01 rad:

| | Plans found before | After | Through something before | After |
|---|---|---|---|---|
| Four new arms | 1234 of 1566 (79 %) | 1473 of 1560 (**94 %**) | 49 | **12** |
| Panda and UR5e, new goals | 514 of 640 (80 %) | 576 of 640 (**90 %**) | 54 | **7** |
| Of all these, shelf | 361 of 480 | 433 of 460 | 32 | 5 |
| Between rods of 1 cm | 252 of 472 | 412 of 472 | 55 | 11 |
| Around boxes | 424 of 480 | 454 of 480 | 14 | 3 |
| Bin | 455 of 480 | 476 of 480 | 0 | 0 |
| Carried level | 256 of 294 | 274 of 308 | 2 | 0 |

- **Of the 16 published packages above 15 have the first one.** The other one has no `ompl_planning.yaml`. 11 move at a tenth of the speed unless asked,
  and 4 have joints that turn nearly twice round. After `--tune` nothing that it can write was left, in the packages that could be copied and in
  86 sets of files with mistakes in them, and nothing was wrong that was right before.
- **What it costs.** Looking more often takes time: the search took 0.02 to 0.3 s before, typically, and 0.04 to 0.6 s after; for the Kinova in the
  shelf 1.9 s. Nearly all motions stay as long; where they became longer it was mostly because harder goals were reached at all.
- **Where it was no better.** UR5e around boxes 66, then 64 of 80; Kinova level 66, then 64 of 68. The FANUC went through a box once after and not before.
  Going through things has become rare, not impossible: MoveIt rounds corners after it has looked. What is left is at most 1 % of a path.
- **What is not in it.** More time for the inverse kinematics, closer corners, finer steps in time, the `range` of RRTConnect,
  `simplify_solutions`, `enforce_constrained_state_space` and padding around the robot made no difference that held for both arms, or did harm to one.
- **Limits.** Plans only, in simulation: no controller and no real arm. The numbers are from Jazzy; with the other versions the
  same settings are named, and nothing was planned. Two runs were cut short by our time limit, so a few rows have fewer plans on one side.
  Joints of half the range were tried on the Elite too, and helped in the shelf (63, then 71 of 80), between rods (18, then 43 of 72) and around boxes (66, then 77 of 80);
  carrying level was not tried with it.
- `scripts/parity/arm_settings_bench.py` does it again.

### Another version of MoveIt, and before you change over

`--ros humble|jazzy|kilted|lyrical` checks the YAML files for that version (MoveIt 2.5.10, 2.12.4, 2.14.3 and 2.15.2; Jazzy without it).
With `--upgrade-from` it leaves out what is wrong already and shows only what the new version changes:

```text
$ rr-arm my_moveit_config --ros lyrical --upgrade-from humble --fix fixed
ompl_planning.yaml:1: error: planning_plugin: is planning_plugins since ROS 2 Jazzy, and a list: move_group ends right after its start
ompl_planning.yaml:2: error: request_adapters: since ROS 2 Jazzy these are lists with other names, and what works on the result is in response_adapters ...
ros2_controllers.yaml:10: error: hand_controller.type: there is no position_controllers/GripperActionController in ROS 2 Lyrical, only in Humble and Jazzy ...
```

What is different, each tried out with the real programs:

| From | To | |
|---|---|---|
| Humble | Jazzy or later | `planning_plugin` and adapters are lists with other names; the old ones end `move_group` |
| Humble | Jazzy or later | without acceleration limits nothing can be planned, where Humble took 1 rad/s² |
| Humble | Jazzy or later | `path_tolerance`, `resample_dt` and `min_angle_change` are read from `totg.`; the LMA solver is gone |
| Jazzy | Kilted or later | `position_controllers/GripperActionController` is gone. The parallel one takes its place, if MoveIt says `ParallelGripperCommand` in the other file as well |
| Kilted | Lyrical | controllers do not get the file that `ros2_control_node` was given: the spawner needs `--param-file`. This is told, not corrected, as it is in your launch files |

`--fix` changes both files for the gripper at once. The way back to an older version works too. The action has the inputs `ros` and `upgrade-from`, the
[Your Arm page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=urdf) a choice of versions, programs `Config::distro` and `Config::upgrade`.

**Against MoveIt,** with the Panda, as above but in every version:

| Files | Same answer |
|---|---|
| Made on purpose, for Humble, Kilted and Lyrical (97, 105 and 105) | 86, 99 and 99 |
| 40 for each of the four versions with one or two random mistakes, never seen before | 35 Humble, 36 Jazzy, 37 Kilted, 38 Lyrical |
| Good files changed over with `--fix`: Humble to each of the other three, Jazzy to Kilted and Lyrical, and Jazzy back to Humble | all 6 start, plan and move |

- **Where they differ, the check says more,** but for four: three are the wrapped `kinematics.yaml` of above, once in each version, and one is a `max_jerk` that is switched off. The others are mistakes that MoveIt
  does not mention, such as in a planner that was not used. Among the random ones, everything that broke was called an error, and nothing that worked.
- **120 random files before those** showed what the check did not know yet, in all versions: adapters without `AddTimeOptimalParameterization`, a value
  that is missing in `ros2_controllers.yaml`, and interfaces that do not go together, such as velocity without position. They are rules now, so that these files count for nothing here.
- **Corrected files:** `--fix` changed 412 of all these, those 120 among them. 10 had something left to do by hand, 335 said the same as the good files, and the other 67 went back to MoveIt, where all started and moved.

**Published packages:** of the 16 for Jazzy from above, 4 cannot use their gripper in Kilted as they are, the Panda and three of Kinova. In Lyrical it is these and 3 more, whose launch files start controllers without `--param-file`.
We started the controllers of the Kinova Gen3 lite with simulated hardware: in Kilted and Lyrical its gripper was not loaded, and after `--fix` it was.

**What it cannot know:** `effort_controllers/GripperActionController` is not replaced, as the new controller gives a position to the hardware. Launch files, the URDF
and your own C++ or Python code can need changes that are not looked at.

### An SRDF that misses collisions

For those who go on with MoveIt, `--fix-srdf` writes the files of the SRDF again without the lines
that are wrong:

```text
$ rr-arm kuka_kr_moveit_config/urdf/kr7_r900_3.srdf --fix-srdf fixed
Looked at the 6 pairs of links that the SRDF calls Never, in 0.1 s: 1 touch
  link_4 and link_6 do touch, in 15 % of all states, such as at joint_5=1.8744, joint_6=1.0715,
  where MoveIt sees nothing wrong
Wrote fixed/kuka_kr_moveit_config/urdf/kr7_r900_3.srdf
  to replace .../kr7_r900_3.srdf: line 46 is a comment now, all else is as it was
```

- **What is looked at:** all pairs called `Never`, on the whole robot, so on the other arm and between
  fingers as well: in 5000 random states, and on purpose for those that come close. Links that
  touch in a pose with a name are left alone, as somebody has been there, and so are those that
  touch in more than half of all states, where the shapes are to be looked at instead.
- **What is written:** only the files that change, laid out as in their package, with those lines as a
  comment. In a xacro file the line is found where it is written, even in a macro; the result is
  made again and compared. If the line cannot be found, what xacro makes is written instead. Files
  are never written over in place.
- **What came of it:** the 59 combinations above call 514 pairs `Never`. 27 of them touch, in 15 of the
  59. In 13 combinations there are states in which nothing else touches, so that MoveIt 2.12 takes a
  robot that touches itself for a good one: 9 KUKA Agilus, the Panda, alone and as a pair, the OpenMANIPULATOR-Y
  and the fingers of the Kinova Gen3 lite, 14 pairs in all. In the 12 others that were changed, MoveIt sees that something is
  wrong by other links wherever we looked. The last one, the laser scanner of the TurtleBot3, is in the
  arm in 92 % of all states and was left.
- **Tried with MoveIt:** it read the files as they were and as they were written, and was asked for
  all 27 states. Before, it found nothing wrong with those 14, and afterwards it did with all 26 that were
  changed. No pose with a name is refused that was not before.
- **At every change:** a [GitHub Action](../actions/check-moveit/README.md) does that for whoever keeps a
  robot on GitHub, without ROS, and marks the lines. It calls `rr-arm FOLDER --check`, which ends with 1 if
  something is wrong and works on any other CI as well.
- **Limits:** that is so with the shapes in those packages; whether the real arms touch was not tried.
  A pair of which nothing was found may still touch in some rare state.
- **In programs:** `ArmSetup::overlooked` and `MoveItFiles::without`. In the browser: *Correct the SRDF for
  MoveIt* under [Your Arm](https://rsasaki0109.github.io/rust_robotics/playground/?tab=urdf).

### Xacro without ROS

Manufacturers hand out xacro files, and turning one into a URDF used to take ROS, or at least Python.
`rr-arm`, `ArmSetup` and the browser read them as they are; `rr-arm FILE NAME:=VALUE --urdf robot.urdf`
only converts. In programs: `xacro::from_file` and `xacro::from_files`.

```text
$ rr-arm ur_description/urdf/ur.urdf.xacro
...: cannot read '.../config/ur5x/visual_parameters.yaml' ... Set ur_type:=, one of ur3, ur3e, ur5, ...
```

- **What it knows:** macros with blocks, defaults and forwarded parameters, properties with their
  scopes, conditions, includes with namespaces and wildcards, YAML with units, `$(find)`, `$(arg)`,
  `$(env)`, and the part of Python that expressions use, with list comprehensions, `lambda`, text
  formatting and `math`.
- **What it adds:** the values that make sense for an argument, taken from the files that are there.
  In the browser the closest one is taken for a first look, which it says, and the others are in a
  list. An argument in the name of the robot can have its default later in the file: the original
  refuses `ur.urdf.xacro` without `name:=`. A package that is not there only matters if one of its
  files is needed.
- **How it compares:** all 204 xacro files of 29 ROS packages, from UR, KUKA, Elite, Kinova, ROBOTIS
  and others, were run through both, as they are and with one argument changed at a time: 512
  cases. Where the original gave a robot, ours was the same one in 328 of 330 cases. In the other
  two, one package was installed twice, and ours took the meshes next to the file. There were 18 more
  that only ours could read, and 164 that neither could, mostly as the changed value made no sense.
  574 small files, with an expression or a rule of the language each, were made to find differences.
  Those left are odd: `1:2` in YAML is 62 for the original, and `${}` in a CDATA section stays.
- **Speed:** the UR10e takes 4 ms, and 0.12 s with the original.
- **In the browser**, folders with nothing but xacro files opened with the arm moving after 1 to 6 s:
  UR, Elite, KUKA Agilus, iisy and iiwa, CRANE+, PRBT and TurtleBot3 with its arm.
- **Limits:** dictionaries and lists cannot be changed in place, as with `append`; f-strings are not
  known; comments are left out of the URDF.

## Limited jerk

The fastest trajectory switches accelerations at once, which makes real arms shake.
`set_jerk_limits` limits how fast they may change. `parameterize_smooth` then
averages the fastest trajectory over a moving window just wide enough. An average
exceeds neither the speeds nor the accelerations that go into it, so those limits
hold as before. The motion takes as much longer as the window is wide; lower speeds
and accelerations allow a narrower one, so the best mix is searched for. From rest
to rest along a line that comes within 5 % of the theoretical optimum. Corners are
cut a little more, so the result is checked for collisions and constraints, and
made gentler if it fails.

The comparison above with limits on the jerk of ten times those on the acceleration
(`--jerk 10`; accelerations take 0.1 s to build up), MoveIt with its Ruckig
smoothing, 30 queries per arm not used to develop this (`--seed 600`):

| | Solved, ours | MoveIt 2 | Plan time, ours | MoveIt 2, if in time | Motion, ours | MoveIt 2 | Beyond the jerk limit, ours | MoveIt 2 |
|---|---|---|---|---|---|---|---|---|
| Panda (7 joints) | 30/30 | 29/30 | **1.8 ms** | 32.5 ms | 1.62 s | 2.10 s | 0 | 9 |
| UR5e | 30/30 | 29/30 | **2.0 ms** | 39.5 ms | 1.52 s | 2.54 s | 0 | 13 |
| UR10 | 30/30 | 29/30 | **2.1 ms** | 31.5 ms | 1.48 s | 2.77 s | 0 | 13 |
| Fanuc | 30/30 | 30/30 | **3.2 ms** | 30.0 ms | 1.26 s | 1.38 s | 0 | 17 |

- **Beyond the limit** counts trajectories whose acceleration changes by more than
  1 % too much from one sample to the next, up to twice as fast as allowed for MoveIt.
- **Start and end:** not counted there, MoveIt's trajectories set off and stop at up to
  full acceleration at once. Ours build it up from zero, and down again.
- **Per query** ours is 15 times faster (median) and faster in 114 of the 117 that
  both solved, attempts out of time (0 to 43 %) not counted. Without limits on the
  jerk it is about three times quicker still.
- **Touching:** none of our trajectories, two of MoveIt's.
- **With the tool kept upright** (development seed 0) as many queries were solved
  as without limits, and motions take 1.96 instead of 1.85 s.
- **Limits:** starts and ends at rest only. MoveIt's trajectories have a sample
  every 0.1 s and ours every 0.01 s; what happens in between is not scored.

## Obstacles from point clouds

What stands around the arm need not be described: `VoxelMap` gathers the points of
depth cameras or laser scanners in cubes, 2 cm by default, and
`Shape::Voxels` puts them into the scene. `PlanningScene::sort_points` first tells
apart what is new and what is the arm, the object it holds or an object that the
scene knows already. A voxel that later scans see through is forgotten; one
that is hidden from view stays.

`headless_arm_point_cloud` plans around a box that only the cameras know, then
around another one that blocks the first way. A scan of 640 x 480 points
takes about 40 ms: 22 ms to sort the points and 13 to 18 ms to take them in.

The comparison with MoveIt has the table and divider replaced by the
voxels that two simulated cameras make of them (`--voxels 0.02`, 2210 to 2556
voxels). MoveIt gets the same ones as an octomap. 30 queries per arm not
used to develop this (`--seed 500`), five attempts each:

| | Solved, ours | MoveIt 2 | Plan time, ours | MoveIt 2, if in time | Attempts out of time (5 s), MoveIt 2 | Motion, ours | MoveIt 2 |
|---|---|---|---|---|---|---|---|
| Panda (7 joints) | 30/30 | 28/30 | **0.9 ms** | 60.6 ms | 0 % | 1.53 s | 1.79 s |
| UR5e | 30/30 | 29/30 | **1.0 ms** | 44.4 ms | 41 % | 1.37 s | 2.97 s |
| UR10 | 30/30 | 27/30 | **1.3 ms** | 51.9 ms | 39 % | 1.55 s | 2.81 s |
| Fanuc | 30/30 | 30/30 | **0.5 ms** | 42.8 ms | 5 % | 1.05 s | 1.18 s |

- **The same collisions:** on 5000 random states per arm, both agree on all 20 000.
  A check takes 5, 13, 25 and 47 µs, with FCL 46, 38, 34 and 65 µs.
- **Per query** ours is 62 times faster (median) and faster in 112 of the 114 that
  both solved, attempts out of time not counted. Its slowest plan took 0.25 s.
- **Touching:** none of our trajectories, three of MoveIt's.
- **Two arms at a time** were measured, on four cores, which slows both sides.
- **Limits:** simulated cameras only. What no sensor has seen counts as free, as in
  MoveIt, so a side that no camera sees is not avoided. Places where a
  camera reports nothing at all do not clear voxels. The map itself was not
  compared with MoveIt's updater, only planning with the same voxels.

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
(`--seed 101 102 --queries 60`), scored by playing the stages back in one scene:

| | Ours | MoveIt Task Constructor |
|---|---|---|
| Solved | **90/120** | 88/120 (none besides) |
| Plan time, median | **25 ms** | 254 ms |
| – longest | 40 ms | 1.2 s |
| Motion, mean | **4.48 s** | 4.73 s |
| Something touched | **0** | 9 |

- **The other 30** neither solved. They are most likely out of reach of this
  arm: on 120 further tasks, about 50 times the search for arm postures solved
  none more (89 both times).
- **What touched** were the part or a link and the divider, for a moment between
  two of the states that MoveIt checks. Here motions are checked without gaps.
- **Its settings:** RRTConnect and stopping at the first solution, as here, and
  5 ms for the postures of each grasp. With 50 ms it took 0.9 s and solved
  no more on the development tasks.
- **Limits:** boxes, one arm without finger joints, one table.

## Tasks of any steps, with fingers

`PickPlace` is one fixed list of steps for `task::Task`, which takes any list:
moves to a state, a pose, a grasp or a place, straight motions, fingers that open,
fingers that close on an object and hold it, letting go, and choices between lists of
further steps. `pick` and `put` give the usual ones. Places can be relative to another
object, wherever that is by then, and `plan_several` returns several plans, the
quickest first.

- **Fingers** close until they touch the object, and it only counts as held if two of
  them do. Their motions are checked without gaps like those of the arm.
- **The search** works out the ends of all motions first and the long free motions
  last. What can come next depends on where the objects are, how the hand holds one
  and where the fingers are, but hardly on how the arm got there. So each such
  situation is worked out once, however many ways lead to it. Without
  that, giving up on a task that cannot be done took up to 24 s instead of half a
  second.
- **An error** names the step that no way was found for, and `Task::explain` tells why, see
  [below](#when-a-task-fails).

The comparison uses the Panda with its meshes and its hand, on the same table and with
the same grasps for both, through `scripts/parity/moveit_tasks.py`. In half of the
tasks a box is carried across the divider; in the other half two boxes on one side
change places, which takes three moves and 25 motions in a row.
40 tasks not used to develop this (`--seed 950 951 --queries 20`), scored by playing the motions
back in one scene; times and motions are for the tasks that all solved:

| | Ours | Task Constructor, IK 10 ms | IK 50 ms |
|---|---|---|---|
| One move: solved | **20/20** | 18/20 | 19/20 |
| – plan time, median | **47 ms** | 291 ms | 631 ms |
| – motion of the arm, mean | **4.24 s** | 5.12 s | 5.01 s |
| Three moves: solved | 17/20 | 17/20 (the same ones) | 17/20 (the same ones) |
| – plan time, median | **94 ms** | 2.1 s | 4.9 s |
| – motion of the arm, mean | **9.94 s** | 11.17 s | 11.55 s |
| Longest time, also to give up | **0.18 s** | 46 s | stopped at 60 s |
| Something touched | **0** | 4 | 5 |

- **Its settings:** the stages of its own pick and place demo for each move, RRTConnect,
  up to 8 arm postures for each grasp within the time given, and the first solution.
  As in the demo its fingers close all the way through the object, with contacts
  allowed; here they stop at it. The time for the fingers is left out of the motions.
- **Fewer grasps would make it faster:** it works on all of them side by side, up to 16 for a
  box. It was given what is given here, and not tuned further.
- **What touched** did so for a moment between two of the states that MoveIt checks.
- **Limits:** one arm, boxes, one table, and grasps that are given, not found. The Task
  Constructor also plans for two arms, with handing over, and takes stages and costs of
  one's own.

## Following commands moment by moment

`servo::Servo` is for a joystick, a camera or another program that says every 10 ms
or so where to go: velocities of the joints or of the tool, or a pose that may move.
It answers with the next state for the motors, within the limits on speed,
acceleration and jerk. A step is taken only if the whole way to a stop after it is
free of obstacles, checked without gaps, and within the joint limits. So the arm
brakes as late as it can, and not earlier because something is near but not in the
way. It stops before singularities too, and commands that lead away again are
followed.

Where the way is blocked, the arm does not just stop: it goes on along the obstacle,
or the elbow gets out of the way, as long as that brings the tool further and without
turning it. Each step on that way is checked like any other. It reports `Sliding` then.
`ServoConfig::slide` turns this off, for tasks in which the tool has to stay on its line.

Sliding never leads away from a target, so it can end in front of an obstacle.
`detour::PoseServo` is `Servo` for a target pose that gets out of there: when the arm
hardly gets closer for 0.1 s, it backs off a few millimetres, plans a motion around what
is in the way in a thread of its own, follows it, and servos on from there. If something
new blocks the detour or the target moves away, it plans again, and `progress()` says
what it is doing.

`ServoConfig::constraints` takes the `ToolConstraint`s of the planner: a cup that must not
tilt, or a box that the tool must not leave. They are checked like obstacles, up to
where the arm would stop, whatever the command is, and the arm slides along them too.
Detours keep them as well: they are planned with `ConstrainedRrtConnect` then.

`headless_arm_servo` moves onto a table, brakes for a box that appears, follows a
target that goes around in a circle, 1 mm behind it, slides along a wall and gets to
the other side of one, also with a cup that must not tilt.

The comparison with MoveIt Servo gives both 2 s of a constant velocity of the tool
from random states in the scene above, then 0.6 s to stop; many of these lead into
an obstacle, a joint limit or a singularity. 40 tasks for each of three arms not used
to develop the motions (`--servo --queries 40 --seed 900`), three settings of MoveIt
Servo: as in its Panda example, the same with 100 collision checks per
second instead of 10, and its Butterworth filter, which is its default:

| Arm | Servo | Touching | Beyond a joint limit | Way along the command | Off its line, mean / worst | Highest acceleration / limit | Time per step, median / 99 % / longest |
|---|---|---|---|---|---|---|---|
| Example arm (6 joints) | **ours** | **0** | **0** | **0.42 m** | 81 / 289 mm | **1.0** | **0.04** / 0.26 / 1.2 ms |
| | **ours**, not sliding | **0** | **0** | 0.34 m | 3.4 / 37 mm | **1.0** | **0.03** / 0.16 / 0.5 ms |
| | MoveIt, as in its example | 12 | 1 | 0.32 m | 1.0 / 6 mm | 26 | 0.20 / 0.60 / 21 ms |
| | MoveIt, 100 checks/s | 9 | 1 | 0.31 m | 1.0 / 8 mm | 21 | 0.18 / 0.45 / 14 ms |
| | MoveIt, Butterworth | 2 | 0 | 0.26 m | **0.3 / 1 mm** | 14 | 0.17 / 0.28 / 1.9 ms |
| Panda (7 joints) | **ours** | **0** | 0 | **0.33 m** | 11 / 66 mm | **1.0** | **0.03** / 3.10 / 6.9 ms |
| | **ours**, not sliding | **0** | 0 | 0.30 m | 1.9 / 11 mm | **1.0** | **0.02** / 1.47 / 5.9 ms |
| | MoveIt, as in its example | 4 | 0 | 0.23 m | 0.7 / 4 mm | 18 | 0.22 / 0.34 / 4.2 ms |
| | MoveIt, 100 checks/s | 2 | 0 | 0.22 m | 0.7 / 4 mm | 16 | 0.19 / 0.33 / 7.7 ms |
| | MoveIt, Butterworth | 0 | 0 | 0.17 m | **0.2 / 1 mm** | 14 | 0.19 / 0.31 / 1.7 ms |
| Fanuc | **ours** | **0** | 0 | **0.40 m** | 42 / 395 mm | **1.0** | **0.03** / 1.00 / 5.5 ms |
| | **ours**, not sliding | **0** | 0 | 0.35 m | 1.4 / 4 mm | **1.0** | **0.02** / 2.12 / 6.5 ms |
| | MoveIt, as in its example | 1 | 0 | 0.34 m | 0.4 / 2 mm | 13 | 0.19 / 0.34 / 2.0 ms |
| | MoveIt, 100 checks/s | 2 | 0 | 0.34 m | 0.4 / 2 mm | 7 | 0.17 / 0.30 / 0.9 ms |
| | MoveIt, Butterworth | 1 | 0 | 0.26 m | **0.3 / 1 mm** | 7 | 0.16 / 0.27 / 1.5 ms |

- **Touching** counts tasks. MoveIt Servo slows down the closer the arm is to
  something, whichever way it moves, and checks where the arm is, not where it is
  going to stop.
- **Sliding leaves the line**, that is what it is for: 9 to 22 % further along the
  command, up to 40 cm beside its line at worst.
- **MoveIt keeps closer to the line**, also than ours without sliding. It does so with
  accelerations beyond the limits in 38 to 40 of 40 tasks, in every setting. Ours keeps the limits, so where joints
  have to speed up or brake quickly, mostly next to singularities, the tool leaves
  the line by up to a few centimetres.
- **The highest accelerations** of MoveIt include its stops for a collision: it sends
  nothing then, and the arm is taken to stop at once.
- **Time:** our steps are the quicker ones in general, but with meshes close to
  each other the slowest 1 % take longer than MoveIt's, which checks collisions in a
  thread of its own. `ServoConfig::time_limit`, half a period here, bounds them: what
  cannot be checked in time is not done, and the arm brakes. It is off by default;
  without it single steps of the Fanuc took up to 43 ms.
- **Another 40 tasks per arm** (`--seed 1300`, ours without sliding) had none touching,
  none beyond the limits, and at most 27 mm off the line.
- **How it was run:** MoveIt Servo through its C++ interface, handled as its
  `servo_node` does, in real time and with three arms at a time on four cores. The arms are
  perfect: they are where they were sent at once.
- **Limits:** no real arm has been moved with it. The promise not to touch anything
  holds for a scene that stays as it is; when something new gets in the way the arm
  brakes at once, which may be too late. A limited jerk adds a delay (`Servo::delay`).
  It keeps 1 mm away from everything on top of the padding, and slides 2 mm away.

The second comparison gives a target pose instead, 6 s to get there, and the same
three settings of MoveIt Servo. In half of the 40 tasks per arm an object is in the
straight way, which would work without it. An arm has arrived if it is within 5 mm and
0.02 rad (`--servo --queries 40 --seed 2100`, not used to develop this):

| Arm | Servo | Arrived, way free | Arrived, object in the way | Left if in the way, median | Touching | Highest acceleration / limit |
|---|---|---|---|---|---|---|
| Example arm | **ours, with detours** | **20/20** | **20/20** | **0 mm** | **0** | **1.0** |
| | ours | 19/20 | 7/20 | 58 mm | **0** | **1.0** |
| | ours, not sliding | 19/20 | 0/20 | 221 mm | **0** | **1.0** |
| | MoveIt, as in its example | 8/20 | 0/20 | 213 mm | 16 | 35 |
| | MoveIt, 100 checks/s | 8/20 | 0/20 | 222 mm | 12 | 30 |
| | MoveIt, Butterworth | 11/20 | 0/20 | 231 mm | 2 | 17 |
| Panda | **ours, with detours** | **20/20** | **20/20** | **0 mm** | **0** | **1.0** |
| | ours | 19/20 | 11/20 | **0 mm** | **0** | **1.0** |
| | ours, not sliding | 19/20 | 1/20 | 196 mm | **0** | **1.0** |
| | MoveIt, as in its example | 12/20 | 0/20 | 184 mm | 14 | 23 |
| | MoveIt, 100 checks/s | 14/20 | 0/20 | 202 mm | 7 | 18 |
| | MoveIt, Butterworth | 16/20 | 1/20 | 209 mm | 1 | 13 |
| Fanuc | **ours, with detours** | **20/20** | **19/20** | **0 mm** | **0** | **1.0** |
| | ours | **20/20** | 2/20 | 79 mm | **0** | **1.0** |
| | ours, not sliding | **20/20** | 1/20 | 141 mm | **0** | **1.0** |
| | MoveIt, as in its example | **20/20** | 0/20 | 153 mm | 8 | 23 |
| | MoveIt, 100 checks/s | **20/20** | 0/20 | 153 mm | 4 | 28 |
| | MoveIt, Butterworth | **20/20** | 0/20 | 159 mm | 5 | 13 |

- **Sliding does not replace a planner.** Two in three of the blocked targets, and 18 of
  20 with the Fanuc, were still not reached: the arm never moves away from the target to get
  around something, so it ends in front of a flat side or with a link behind an edge.
  It stops there and says `Blocked`.
- **With detours** 119 of 120 were reached, 43 of them on a planned way. The arm stood
  still for 40 to 65 ms (median for each arm) to plan it. The one that is missing found no
  way in three tries of about a second.
- **MoveIt Servo has no such thing in it.** With MoveIt it is up to the program around it
  to notice that the arm is stuck, to plan with `move_group` and to switch back; that was
  not built for this comparison.
- **On a detour the tool may turn any way** unless there are constraints, and leaves the
  straight line.

The third comparison has targets that the tool can be moved to without tilting it, as with
a cup in the hand. Ours was told not to tilt by more than 3°. MoveIt Servo cannot be told,
so it only got the target (`--servo --upright 3 --queries 40 --seed 2200`, not used to
develop this):

| Arm | Servo | Arrived, way free | Arrived, object in the way | Touching | Worst tilt | Tilted by more than 3° |
|---|---|---|---|---|---|---|
| Example arm | **ours, with detours** | **20/20** | **20/20** | **0** | 2.5° | **0** |
| | ours, free to tilt | **20/20** | **20/20** | **0** | 75° | 11 |
| | ours, without detours | **20/20** | 5/20 | **0** | 1.2° | **0** |
| | MoveIt, as in its example | 15/20 | 0/20 | 14 | 6.0° | 4 |
| | MoveIt, 100 checks/s | 15/20 | 0/20 | 12 | 5.8° | 2 |
| | MoveIt, Butterworth | 19/20 | 0/20 | 2 | **0.6°** | **0** |
| Panda | **ours, with detours** | **20/20** | **20/20** | **0** | 2.5° | **0** |
| | ours, free to tilt | **20/20** | **20/20** | **0** | 131° | 9 |
| | ours, without detours | **20/20** | 11/20 | **0** | **1.5°** | **0** |
| | MoveIt, as in its example | 13/20 | 0/20 | 16 | 15.8° | 4 |
| | MoveIt, 100 checks/s | 15/20 | 0/20 | 14 | 15.8° | 4 |
| | MoveIt, Butterworth | 18/20 | 1/20 | 1 | 16.6° | 5 |
| Fanuc | **ours, with detours** | **20/20** | **19/20** | **0** | 2.5° | **0** |
| | ours, free to tilt | **20/20** | 19/20 | **0** | 130° | 17 |
| | ours, without detours | **20/20** | 1/20 | **0** | 1.3° | **0** |
| | MoveIt, as in its example | **20/20** | 0/20 | 11 | 0.9° | **0** |
| | MoveIt, 100 checks/s | **20/20** | 0/20 | 6 | 0.9° | **0** |
| | MoveIt, Butterworth | **20/20** | 0/20 | 2 | **0.1°** | **0** |

- **Keeping upright costs nothing here:** as many arrive as when free to tilt, in the
  median within 0.03 s of the same time. The one that is missing is the same for both.
- **Only the angle is kept.** A cup also spills if it speeds up too fast, see below.

### Loads that slip or spill

Something on a tray slips, a cup spills and a tall part tips over when the force that they
feel, gravity and what comes from speeding up together, leans too far over from the
upright of the tool. `set_load` of a chain or a scene takes a `Load`: where it is on the
tool, and how much it may be accelerated. `Load::resting` works that out from the angle it
can stand, such as `friction.atan()`, less what the tool may tilt. It then holds for

- **all that is timed for that arm** (`parameterize_for_chain`, planners, `Task`s): the
  acceleration of the load is one more limit in TOPP-RA, next to those of the joints,
- **`Servo` and `PoseServo`**, whatever they are told: a step is taken only if the load
  can stand the whole way to a stop too, so that braking for an obstacle spills nothing.

`headless_arm_load` carries a tray over a wall, 25 tasks, with friction 0.25 (14°) and
joints that accelerate by 10–15 rad/s²:

| Timing | Mean time | Slips |
|---|---|---|
| As fast as the joints go | 1.54 s | 25/25 |
| Slowed down as a whole, by one factor for all tasks | 2.79 s | 0/25 |
| Slowed down as a whole, by the least that does for each task | 2.42 s | 0/25 |
| **With a `Load`** | **2.12 s** | **0/25** |

With an arm that speeds up by 3–6 rad/s² only, there is little to gain: 2.52 s instead of
2.55 s.

The targets of the comparison above again, with something that stands 10 cm above the tool
and stays there up to 15°. The recordings of MoveIt Servo are the same as above; it has no
such limit and was not told. What it feels is worked out from the positions sent. For MoveIt each number is the best of its three settings:

| Arm | Servo | Arrived, way free | Arrived, object in the way | Leaning by more than 15° | Worst lean |
|---|---|---|---|---|---|
| Example arm | **ours, for a load** | **20/20** | **20/20** | **0/40** | 12.3° |
| | ours, without | **20/20** | **20/20** | 8/40 | 26.7° |
| | MoveIt | 19/20 | 0/20 | 37/40 | 90.7° |
| Panda | **ours, for a load** | **20/20** | **20/20** | **0/40** | 12.3° |
| | ours, without | **20/20** | **20/20** | 13/40 | 26.3° |
| | MoveIt | 18/20 | 1/20 | 35/40 | 86.6° |
| Fanuc | **ours, for a load** | **20/20** | 16/20 | **0/40** | 12.4° |
| | ours, without | **20/20** | **19/20** | 35/40 | 90.5° |
| | MoveIt | **20/20** | 0/20 | 40/40 | 100.4° |

- **It costs time where the way around is long:** three of the four Fanuc tasks that are
  missing were still on their way when the 6 s were over. For the fourth no way is found
  without a load either. Of the ways that `PoseServo` finds it takes the quickest, and
  looks for others for as long as 5 % of the time that this takes (`DetourConfig::search`).
- **MoveIt's numbers have to do with its accelerations**, up to 40 times the limits, which it
  does not check while servoing. On a real arm the controller would smooth them.
- **What is worked out:** a rigid part, or a liquid at rest in the cup. A liquid swings; how
  much is not modelled, so leave it room and limit the jerk. There is one load per arm, taken
  for a point, and its weight does not count.

## An arm on a base that moves

`RobotModel::on_moving_base` puts a robot on joints along x and y and about z, so that IK, RRT-Connect, straight motions,
collision checks and timing are for the base and the arm at once: where to stand comes out of the plan. That is
right for legs and for wheels that go any way; one that can only drive ahead and turn is not modelled.

`mobile::open` opens doors, flaps and drawers. You say what moves (the panel and its handle), about which hinge or along
which way, and where the hand can hold the handle. It finds a place to stand, and the robot steps out of the way while
the door comes round.

```rust
let model = model.on_moving_base(&MovingBase::within([-3.0, -3.0], [3.0, 3.0]))?;
let scene = PlanningScene::new(model.chain_with("map", "tool0", &[("finger", 0.03)])?);
// ... with "door", "bar" and the walls in it
let door = Opening {
    parts: vec!["door".into(), "bar".into()],
    way: Way::Turns { hinge, axis: Vector3::z_axis(), angle: 1.4 },
    grips,
};
let plan = open(&scene, &["hand", "left_finger", "right_finger"], &start, &door, &OpenConfig::default())?;
```

100 random doors, 50 pulled and 50 pushed, 0.75 m to 1.1 m wide, hinged left or right, some with a corner of the room
10 cm beside the handle: all were opened by 80 degrees, planned in 9 ms (median) and 50 ms at most (test
`opens_doors_of_many_kinds`). When a door cannot be opened, the message says how far it goes and what stops it there.

- **Limits:** no latch or knob that has to be turned first, and no closer that pushes back: forces are not
  looked at. The base is taken to be upright on even ground. Not compared with MoveIt, and not tried on a real robot.


### Finding what to take hold of

`manipulation::find` finds things in the points of a depth camera by their size, without training: flat surfaces first,
then what stands on them or out of them, such as a box on a table, a button on a wall or the handle of a door.
`Surface` gives the size of a panel and with it its hinge edge, `Body::as_box` the pose of a box of a known size.

```rust
let found = surfaces(&eye, &points, &FindConfig::default());
let pose = found[0].bodies.iter().find_map(|body| body.as_box(&size, 0.01));
```

`headless_dog_errand` does its whole errand with it. It worked in all of 64 random cases, with the box anywhere within
60 cm of the middle of the table, turned in any way, and the button up to 15 cm to the side and 20 cm up or down.
You can move the box in the [Fetch tab](https://rsasaki0109.github.io/rust_robotics/playground/?tab=fetch), and see
what was recognized drawn into the camera picture.

Things may go wrong then, and it goes on by itself. While the hand goes for the box, `still_there` looks whether that is
still where it was seen; in the hand, the gap between the fingers tells. If the box is gone, the robot looks for it
around itself, then where its hand was empty first, then where it was going to, and takes it again.
See [what it does if something goes wrong](nav2_parity.md#when-something-goes-wrong-on-an-errand).

**Limits.** Only simulated cameras so far, with 1 mm noise and 2 mm more at 1 m, and false points at edges. In one test
view with other things around, a box was found in 40 of 40 pictures, at most 8 mm and 5 degrees off. In the errand the
box was up to about 1 cm off from a metre away. The thing has to stand on something flat that is seen around it, apart
from others by 2 cm or more, and the size has to be known. It tells things apart by size alone, and gives no answer
in the errand if two of them fit.

### Going on after a failure

A plan is made for how things were when it was made. Then the part is moved, or slips out of the hand.
`core::routine::Routine` goes on from there. You write down the steps, with what each needs and gives, and how your
robot tells whether that is so. There is no tree to build, and nothing to write about failures:

```rust
Routine::new([
    Step::new("look for the part").gives(Seen).rounds(3),
    Step::new("take it").needs(Seen).gives(Held).rounds(2).within(30.0),
    Step::new("bring it").keeps(Held).within(30.0),
    Step::new("let go of it").needs(Held).gives(There),
])
```

If the hand is empty on the way, it goes back to "take it", and if the part is not where it was seen, to "look for the
part". A step that fails, takes too long, or does not give what it should is tried once more or in another way (`or`).
If no way works, it goes back to what the step needs, and if that does not help either, further: the arm cannot reach the part
however it is turned, so the robot has to stand somewhere else.
If it gives up, it says what it tried, when, and why each of these failed:

```text
look for the part: no part to be seen there, after 3 more tries:
  - 3.2 s, take it: the hand is empty; no part to be seen there; went on with: look for the part
  - 4.6 s, look for the part: no part to be seen there; went on with: look for the part
  ...
```

`go_on` never waits, so it goes into a control loop, and it works without `std`. `headless_arm_retry` is an arm at a
table with a simulated camera. In 600 random cases, four in five of them with one to four troubles in the first 12 s, it brought the part
in all 600, with 368 new tries. The robot dog does [its errand](nav2_parity.md#when-something-goes-wrong-on-an-errand)
with it too.

**Limits.** It is only as good as the answers about facts: if the robot takes an empty hand for a full one, nothing is
noticed. It goes back to one step and on from there, does not work out new orders of steps, and does one thing at a
time. It does not undo anything: a robot that holds something and has to take it anew has to put it down itself. Only in simulation, and not compared with
behavior trees.

### On top of MoveIt

The same for those who keep MoveIt: [`routine.py`](ros2_integration.md#errands-that-go-on-by-themselves) lets it do the
steps of a file, `move_arm` and `straight` ways, with nothing to build. Here the real MoveIt 2.12 of Jazzy moves a
simulated Panda in all three columns, with the files that come for it. A box has to go to one of two places. The Task
Constructor plans all of it first, with the stages of its own demo and the same grasp; "again" opens the hand and starts
anew if planning or moving fails. Mean seconds of three runs each ([how](../scripts/parity/README.md)):

| What goes wrong | Task Constructor | Task Constructor, again if it fails | `routine.py` |
|---|---|---|---|
| Nothing | **8.7** | 8.8 | 10.9 |
| One of the places is taken | **8.7** | 9.2 | 11.7 |
| The box is not held the first time | gives up | 16.9 | **14.4** |
| Something is put into the way of the arm | gives up | 19.7 | **15.4** |
| Somebody moves the box as the hand comes near | no box, and says "done" | no box, and says "done" | **13.3** |
| The box falls out on the way | no box, and says "done" | no box, and says "done" | **15.8** |
| The box is where it belongs | 6 of 18 | 12 of 18 | **18 of 18** |

- **If nothing goes wrong the Task Constructor is faster,** by two seconds of eleven. It plans everything
  at once, and knows before it moves whether all of it can be done; the routine finds out at the place that it is taken.
- **What is not fair about it:** the Task Constructor is for planning, and does not look whether something is in the hand. A program
  around it that does, and that plans anew from there, could do the same; `routine.py` is that program.
- The time differs with the ways that OMPL finds. The arm followed exactly, box and hand were told without errors, and
  the box always fell straight down and stood. **No real robot has done this.**

## When a plan fails

`explain::explain` looks for everything that keeps a path from being found and says
it in numbers, with the names of joints, links and objects: a state beyond a limit or
in contact, a goal out of reach, one that the tool cannot turn to, one where every
posture touches something, no way between start and goal, pairs that always touch.
Each suggestion that comes with it was tried first: with it a path was found. For a
state, the suggestion is a valid one near by.

```text
The goal cannot be reached without touching something. In all 2 postures found there is contact, between 'gripper' and 'table' (2).
  Any of these helps, as was tried:
  - move the goal by 11.3 mm along +z
  - allow 'gripper' and 'table' to touch, if they are meant to
  - take away 'table', without which there is a path
```

For the comparison, plans that work are spoiled in one known way each. MoveIt gets the
same cases, and everything it says counts: the error code and the log at its default
level. A reason counts as told if the text names it, such as the joint and its limit, a
pair that touches, or that the goal is too far. 20 cases of each kind, on the example
arm and the Panda, not used to develop this (`--failures --queries 100 --seed 5`):

| What is wrong | MoveIt tells | **ours** tells | **ours**: a suggestion works | Time, MoveIt / ours (median, Panda) |
|---|---|---|---|---|
| Start beyond a joint limit | 20 | 20 | 20 | 1 / 37 ms |
| Start in contact | 18 | 20 | 19 | 1 / 48 ms |
| Goal joints in degrees | 18, 2 planned | 20 | 20 | 42 / 58 ms |
| Goal inside the table | 0, 3 planned | **20** | 20 | 5050 / 232 ms |
| Goal out of reach | 0 | **20** | 20 | 5058 / 221 ms |
| Goal in millimetres | 0 | **20** | 20 | 5029 / 45 ms |
| Orientation that cannot be had | 0, 1 planned | **20** | 20 | 5061 / 130 ms |
| Wall and ceiling in the way | 0 | **20** | 20 | 5002 / 1080 ms |

- **What MoveIt says well:** what is wrong with the start, and joint goals beyond the
  limits. For the four kinds of pose goals that fail it says the same after the 5 s it is
  given, whichever it is: "Unable to sample any valid states for goal tree" (75 of the 76
  that it did not plan; the other one failed at the soft limits below).
- **All 249 suggestions helped** when tried by a planner with other random numbers. In
  one case, a start inside the floor, none was found.
- **Planned by MoveIt all the same:** four pose goals 0.4 to 3 mm away from ones that work,
  which its tolerance lets pass (1 mm, 0.6 degrees), and two joint goals in degrees;
  where those plans end was not looked at. A base that touches the floor it stands on is a problem
  here (told in 20 of 20 cases), but not in MoveIt, which does not check it. Of 20
  plans with nothing wrong, none was found fault with here.
- **Where the 2 starts in contact went:** MoveIt told of a joint limit instead, as it keeps
  to the narrower soft limits of the Panda.
- **Limits:** the cases are made up, one thing wrong in each, and the words to look
  for were chosen by us. That there is no way is never proven: it means that none was
  found. MoveIt has tools of its own for a closer look, such as RViz; they are not
  counted.

### When the tool has to keep to something

With `ExplainConfig::constraints` it explains motions of `ConstrainedRrtConnect`: which
constraint does not hold at the start or the goal and by how much, or that there is a way, but
none that keeps them. It suggests a state or pose near by that keeps them, the tolerance that
would do, an axis that points the other way, or another number of postures or iterations.

```text
The goal breaks a constraint: the tool is tilted by 22.9 deg, 3.0 deg are allowed.
  Any of these helps, as was tried:
  - turn the goal by 20.5 deg to roll -3.100, pitch -0.000, yaw 0.000
  - let the tool tilt by 25.0 deg, not 3.0
  - do without the constraint on the tilt of the tool
```

Motions over the divider of the scene above that work with the tool within 5.7° of upright, spoiled
in one known way each: 20 of each kind on the example arm (`--constraint-failures
--queries 160 --seed 11`) and on the Panda (`--seed 12`), not used to develop this.

| What is wrong | Reason told | A suggestion works | Suggestions that work | Time, example arm / Panda (median) |
|---|---|---|---|---|
| Start tilted too far | 40/40 | 40/40 | 117 of 119 | 9 / 15 ms |
| Goal pose tilted too far | 40/40 | 40/40 | 108 of 108 | 52 / 86 ms |
| Goal joints tilted too far | 40/40 | 40/40 | 93 of 93 | 140 / 72 ms |
| Axis the wrong way round | 40/40 | 40/40 | 80 of 80 | 8 / 15 ms |
| No turning about the axis either | 40/40 | 40/40 | 91 of 91 | 972 / 78 ms |
| Goal outside of the box to stay in | 40/40 | 40/40 | 64 of 65 | 228 / 1025 ms |
| Box too low to get over the divider | 40/40 | 40/40 | 119 of 122 | 399 / 1385 ms |

- **6 of 678 suggestions did not help** a planner with other random numbers: ways that keep a
  constraint can be so narrow that finding one is a matter of luck. Each change of the goal or
  of a constraint on the way is tried twice before it is suggested; for the start it is only
  checked that the start itself is fine with it. With nothing wrong, nothing was found fault with in 40 of 40.
- **The longest took 2.7 s.**
- **Limits:** the cases are made up, one thing wrong in each. Nothing was compared with MoveIt here.

### When two things are wrong at once

Then there is a problem for each, and the first suggestions for all of them together were
tried. Where a single change does not get past one of them, it looks for the fewest that do together
(`Fix::Together`). This goal is inside a part, and behind a wall:

```text
The goal cannot be reached without touching something. In all 2 postures found there is contact, between 'gripper' and 'part' (2).
  Any of these helps, together with the first one for all the rest, as was tried:
  - move the goal by 1.0 mm along +z
  - allow 'gripper' and 'part' to touch, if they are meant to
  - take away 'part', without which there is a path
Start and goal are fine, but no way between them was found in 300 iterations.
  Any of these helps, together with the first one for all the rest, as was tried:
  - allow 971 iterations
  - take away 'wall', without which there is a path
  - take away 'lid', without which there is a path
```

Motions with the tool upright, spoiled in two of seven ways at once, each of which is enough on
its own: 10 of each of 20 pairs on the example arm (`--double-failures --queries 200 --seed 31`), 5
of each of 14 on the Panda (`--queries 100 --seed 32`), where the wall does not fit beside the
base. Not used to develop this. "Before" is the same with only one thing looked for at a time.

| | Before | Now |
|---|---|---|
| Both reasons told | 187/270 | 252/270 |
| Works with the first suggestions | 231/270 | **268/270** |
| Works with some suggestion | 236/270 | **270/270** |
| Suggestions that work | 787 of 802 | 1060 of 1067 |
| Time, example arm / Panda (median) | 292 / 243 ms | 518 / 278 ms |

- **What it could not help with before:** a goal in contact with the way shut as well, 0 of 25, now 25 of 25.
- **Only one reason told:** mostly where one change puts both right, such as a goal that is moved
  back within reach and turned upright at once.
- **The longest took 4.4 s.** One thing wrong takes as long as before and gives the same suggestions,
  but for a goal out of reach, which takes about twice as long (0.3 s).
- **Limits:** the cases are made up, and nothing was compared with MoveIt. Three things at once were not measured.

### When a task fails

`Task::explain` goes back to the step that the search got no further than, looks at every
way to do it again, and counts what stops each: a grasp or place out of reach, one where
something touches, an object that would be inside another, a straight motion without enough room,
fingers that close on nothing, a start that is still in contact. Then it changes the task a little
at a time, and tries what gets past that step on the whole task.

```text
Step 4 fails: move straight. Of 10 ways
   10: there is room for 13.6 mm of a straight motion of at least 20.0 mm, then 'part' touches 'shelf'
  Any of these helps, as was tried:
  - ask for a straight motion of 6.8 to 10.8 mm in step 4
  - have 'part' elsewhere at first, 2.0 mm along -x from there
  - allow 'part' and 'shelf' to touch, if they are meant to
  - take away 'shelf'
With that there is a plan.
```

For the comparison, tasks of the Panda that work, a box carried across the divider, are spoiled
in one known way each. The Task Constructor gets the same ones, built as in its own demo, and
everything counts that can be read afterwards: its log and the comments of the failures that every
stage keeps when introspection is on. 12 cases of each kind, not used to develop this
(`--task-failures --queries 44 --seed 11`, `12` and `13`):

| What is wrong | Task Constructor tells | **ours** tells | **ours**: a suggestion works | Time, Task Constructor / ours (median) |
|---|---|---|---|---|
| Fingers not opened first | 0, 11 planned | **12** | 12 | 0.5 / 1.1 s |
| Grasps beside the part | 0, 12 planned | **12** | 12 | 0.5 / 1.3 s |
| Place inside the table | 0, 10 planned | **12** | 12 | 0.6 / 0.7 s |
| Start in contact | 0 | **12** | 12 | 0.01 / 0.1 s |
| Part out of reach | 12 | 12 | 12 | 0.8 / 0.5 s |
| Part between others | 12 | 12 | 12 | **0.01** / 2.1 s |
| Shelf just above the part | 12 | 12 | 12 | 2.4 / 1.8 s |
| Longer lift than possible | 12 | 12 | 12 | 6.3 / 2.5 s |
| Place out of reach | 12 | 12 | 12 | 6.0 / 0.7 s |
| Place taken | 12 | 12 | 12 | 1.6 / 1.1 s |

- **What the Task Constructor says well:** for six of the ten kinds its stages tell what is
  wrong, such as "no IK found", "eef in collision: block0 - panda_hand" or "min_distance not
  reached". What it does not say is what to change. A start in contact it calls "in collision",
  without what touches.
- **Planned all the same:** 33 tasks that would not work. As its demo does, the fingers close
  all the way with contacts allowed, so nobody notices that they hold nothing; and
  the part may touch the table while it is put down, however deep.
- **169 of 170 suggestions helped** when tried with other random numbers. With nothing wrong, 12 of
  12 tasks were planned by both.
- **Time** is that of finding the reasons and trying the changes, 5.3 s at most. The Task
  Constructor only plans in its time.
- **Limits:** the cases are made up, and the words to look for were
  chosen by us. The changes tried are of a few kinds (distances, lengths, turns, objects,
  contacts, tilt, effort); two at once at the same step are only tried for grasps. For an
  object too wide for any grasp it says only that there is nothing to try. "Take away" is not
  suggested for what the parts stand on. RViz, which shows the Task Constructor's failures, is not counted.

With two of these things wrong at once, `explain` goes on step by step with its first suggestion,
and takes another one if that leads nowhere. If the fingers are closed and beside the part, or the
right grasp is blocked, no single change helps, so it tries two:

```text
Step 2 fails: grasp 'part'. Of 14 ways
   14: the fingers do not hold it: 0 of 2 touch it when they close
  This helps, as was tried:
  - grasp elsewhere, with the tool 21.0 mm along +z of its own, and open the fingers before step 1
With that there is a plan.
```

246 tasks, six for each of the 41 pairs that go together, not used to develop this
(`export target/parity --double-task-failures --queries 246 --seed 9` with the Panda); each fault
alone spoils its task. The suggestions were tried with other random numbers:

| | Before | Now |
|---|---|---|
| Both told | 241 | 246 |
| Works with the first suggestion for each problem | 210 | 240 |
| Suggestions that work | 215 of 237 | 250 of 254 |
| Time, median / longest | 2.0 / 13.7 s | 2.6 / 15.3 s |

Four of the six left have a suggestion that worked when it was tried but not with other random
numbers. In the other two a start in contact was put right with another start that leads nowhere.
With one thing wrong, 80 of 80 new tasks got a suggestion that works, before 79.

The Task Constructor got 82 more, two of each pair and another unused seed (`--queries 82 --seed 33`, then
`moveit_tasks.py --double --limit 120`), judged as above by the words in its log and comments:

| | Task Constructor | **ours** |
|---|---|---|
| Both told | 13 | **82** |
| One told | 41 | 0 |
| None told | 20 | **0** |
| Planned all the same | 8 | **0** |
| Time, median | **0.7 s** | 3.3 s |

- **Planned all the same:** closed fingers, grasps beside the part or a place inside the table, two at a
  time or with blocks around the part. As above, nobody notices then.
- **It tells most often** that something is out of reach (22 of 28), that blocks or a shelf are in the
  way of the hand (24 of 30), and never that a place is inside the table (0 of 12).
- **A start in contact** it calls "in collision" in all 18, without what touches, which counts as not
  told. If it did count, it would be 13 with both and 59 with one.
- **It is faster**, but only plans in its time, while ours tries what helps: its first suggestions worked for 79 of the 82.
- The Task Constructor crashes now and then; such a task was tried again, up to three times.

A failing plan also ends sooner now: if the lift was forgotten, so that a held part still
touches the table, that took 10.7 s to give up on and takes 0.03 s.

### Looking at it in the browser

A `PlanRecord` holds all that a plan depends on: the chain with its shapes, the scene with
held objects and allowed contacts, start, goal, and the parameters of the planner.

```rust
let record = PlanRecord::new(&scene, &start, Goal::Tool(&goal), ExplainConfig::default());
record.explained()?.write(File::create("plan.rrarm")?)?;
// The same for a task.
TaskRecord::new(&task, &start).explained()?.write(File::create("task.rrtask")?)?;
```

[Plan Replay](https://rsasaki0109.github.io/rust_robotics/playground/?tab=plan) in the
playground opens such a file, by dialog or dropped on the page, and so does
`cargo run --release -p rust_robotics_playground -- plan.rrarm`. It shows the arm in 3D at
the start and in each posture at the goal, what touches there in red, where the goal is and
where it would work, and the joints between their limits. Try it plans again with a
suggestion and moves the arm along the path. Of a task it shows
each thing that stops the failing step, with the fingers and objects where they are by then, and
plays all steps once they work. Nine failing plans and five failing tasks are built in. The page runs the same Rust code; the file is not
sent anywhere, and needs neither the URDF nor its meshes. In Rust, `PlanRecord::read`,
`plan` and `fixed` do the same.

80 plans, 8 of each of ten kinds, good ones among them
(`parity_benchmark export --failures --queries 80 --seed 11`, which also writes the
files), were explained in Chromium with the very same text as natively, in 0.1 s
each (median) and 0.9 s at most. That was the example arm; robots with large meshes were not timed.

The 44 tasks of `--task-failures --seed 11` took 2 to 3 s each in Chromium (median, two at
a time) and 7.4 s at most. 43 had
the same text as natively. For one it suggested another direction to move the place in, as random
searches part ways with the last digit of a sine.

- **Limits:** a file is for the same version of the library. Plans of
  two arms cannot be recorded yet. The limit of time (`max_time`) is left out when a file is planned again, as it
  would mean something else on another computer. The arm moves at an even pace there, not
  as it would with TOPP-RA. If no path was found for want of iterations or of a way, the
  page stands still while it searches; with the reasons in the file, as above, it need not.

`headless_arm_explain` shows seven plans and `headless_arm_task_explain` 14 tasks, and both write them to
files with `-- FOLDER`. To repeat the comparisons see steps 2g and 2i in
[scripts/parity/README.md](../scripts/parity/README.md).

## Next steps

1. Extend the parity benchmark to more scenes and to MoveIt's other planners.
2. Two arms: handing over, and tasks for both at once.
3. Liquids that swing.
