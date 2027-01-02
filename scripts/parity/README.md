# Nav2 / MoveIt parity benchmark

Runs the same problems on RustRobotics and on Nav2 / MoveIt 2, then scores
every result with the same code.

| Step | Where | Command |
|---|---|---|
| 1. Export problems, ROS configs, Rust results | anywhere | `cargo run --release -p rust_robotics --example parity_benchmark -- export target/parity` |
| 2a. Nav2 | ROS 2 Jazzy + Nav2 | `ros2 launch scripts/parity/nav2_bench.launch.py dir:=target/parity` then `python3 scripts/parity/nav2_bench.py target/parity` |
| 2c. Nav2 controllers and bare planner timing | same, plus `ros-jazzy-nav2-regulated-pure-pursuit-controller ros-jazzy-nav2-mppi-controller nlohmann-json3-dev` | see below |
| 2b. MoveIt 2 | ROS 2 Jazzy + MoveIt 2 (`moveit_py`) | `python3 scripts/parity/moveit_bench.py target/parity` (add `--planner RRTstarkConfigDefault` etc. for more rows) |
| 2d. Pick and place | same as 2b, plus `ros-jazzy-moveit-task-constructor-core` | `python3 scripts/parity/moveit_pick_place.py target/parity --ik-time 0.005` |
| 2e. Servo | same as 2b, plus `ros-jazzy-moveit-servo` | build `servo_harness`, then `python3 scripts/parity/moveit_servo.py target/parity`, see the top of that script |
| 2f. Tasks with fingers | same as 2d | `python3 scripts/parity/moveit_tasks.py target/parity --ik-time 0.01` |
| 2g. Plans that fail | same as 2b | `python3 scripts/parity/moveit_failures.py target/parity` |
| 2h. Drives that fail | 2a, plus `ros-jazzy-nav2-bringup` | `python3 scripts/parity/nav2_stranded.py target/parity`, with `--watch` for `why_stopped.py` next to Nav2, and then `watch_score.py target/parity` |
| 2i. Tasks that fail | same as 2d | `python3 scripts/parity/moveit_tasks.py target/parity --failed` |
| 2j. Parameter files | ROS 2 Humble, Jazzy, Kilted or Lyrical with all of Nav2, one at a time or each in a container without network, since they would talk to each other | `nav2_parameters.py` writes the table that `rr-nav --check` compares with; `nav2_check.py OUT.json FILE...` notes what Nav2 makes of files, and `nav2_mistakes.py FOLDER COUNT SEED FILE...` makes some with a mistake each |
| 2k. Behavior trees | same as 2j, and the headers of `nav2_behavior_tree` with a compiler | `nav2_trees.py` writes the table of nodes and ports that the check of trees compares with; `nav2_tree_check.py OUT.json FILE...` notes what Nav2 makes of trees, with `NAV2_TREES_ALONE=1` each in a process of its own |
| 2l. Parameters and trees together | same as 2j | `nav2_pair_check.py OUT.json PARAMS.yaml TREE...` drives 10 cm with the real servers and each tree, and notes whether it is taken and how the drive ends; `-` with `NAV2_DEFAULT_TREES=1` is the tree that Nav2 brings |
| 2m. Files for MoveIt | same as 2b, plus `ros2_control`, `ros2_controllers` and a C++ compiler | `moveit_parameters.py` writes the table that `rr-arm --check` compares with, for the version in `ROS_DISTRO`, as all of these; `moveit_config_check.py OUT.json URDF SRDF FOLDER...` starts MoveIt with the YAML files of each folder and moves; `moveit_config_mistakes.py GOOD OUT COUNT SEED` makes folders with mistakes, and `moveit_check_compare.py RR_ARM URDF SRDF OUT.json` compares |
| 2n. Errands | same as 2a, with `nav2_bringup` | `routine_bench.py WHO TROUBLE SEED FOLDER`: Nav2 fetches a box while something goes wrong, told by `routine.py` or by its own waypoint follower |
| 2o. Errands of an arm | same as 2d, with `moveit-resources-panda-moveit-config` and `moveit-task-constructor-capabilities` | `routine_arm_bench.py WHO TROUBLE SEED FOLDER`: MoveIt puts a box somewhere else while something goes wrong, told by `routine.py` or by the Task Constructor |
| 2p. Errands on wheels with an arm | 2n and 2o together | `routine_mobile_bench.py WHO TROUBLE SEED FOLDER`: Nav2 drives and MoveIt takes a box to a desk, told by one file for `routine.py`, or step by step and from the beginning if one fails. `--driver ours`: `navigator_node` drives, with the same parameter file |
| 2q. Programs for Nav2 | same as 2a, with `nav2_bringup` and `nav2_simple_commander` | `nav2_programs.py PROGRAM FOLDER [--driver nav2\|ours]`: a program that comes with `nav2_simple_commander`, as it is, with Nav2 or `navigator_node` |
| 2r. Driven by hand | same as 2a, with `nav2_bringup` | `teleop_bench.py CASE FOLDER [--driver nav2\|ours] [--seed N] [--without-map]`: somebody steers carelessly, with `AssistedTeleop` of Nav2 or `navigator_node` |
| 2s. Places that cannot be reached | same as 2a, with `nav2_bringup` | `round_bench.py CASE waypoints\|poses\|checked FOLDER [--driver nav2\|ours] [--unreachable refuse\|skip\|try] [--seed N]`: round five rooms, one of which the robot cannot get into, with Nav2 or `navigator_node`; `checked`: with Nav2, asked beforehand by `round_check.py` |
| 2t. Settings that make trouble | same as 2a, with `nav2_bringup` | `settings_bench.py SCENE FOLDER [--set NODE:PARAMETER=VALUE ...] [--tune RR_NAV] [--seed N]`: drives with Nav2 and some parameters changed, by hand or by `rr-nav --tune`. No more than two at a time on four cores, each with its own `ROS_DOMAIN_ID` |
| 2u. The same for MoveIt | `/usr/bin/python3.12` with `moveit_py` | `arm_settings_bench.py make SCENE ROBOT GROUP TIP PROBLEMS.json`, then `run PROBLEMS.json ROBOT OUT [--set FILE:NAME=VALUE ...] [--tune RR_ARM]`: plans with MoveIt and some settings changed, and looks whether the motion goes through something. `ROBOT` is a folder with `robot.urdf`, `robot.srdf` and the YAML files |
| 2v. Motions that fail | 2m, with `ros2_controllers` and `robot_state_publisher` | `arm_stranded.py ROBOT GROUP TIP OUT.jsonl [--controller NAME\|simulated] [--seed N] [--times N] [--only KIND,KIND] [--quiet]`: the real `move_group` and ros2_control are asked for motions with one thing wrong each, next to `why_failed.py`; then `--score OUT.jsonl...`. `ROBOT` as in 2u. No more than three at a time on four cores, each with its own `ROS_DOMAIN_ID` |
| 3. Score | anywhere | `cargo run --release -p rust_robotics --example parity_benchmark -- compare target/parity` |

Run step 1 on the machine that will report timings; copy the directory if
ROS runs elsewhere (timings are then not comparable, quality metrics are).
Another arm for the MoveIt queries, meshes included: `--robot URDF --chain
BASE,TIP`, with `--packages FOLDER` if its `package://` files are not under
`/opt/ros/jazzy/share`. `--scale S` makes the table scene larger, and `--voxels SIZE`
gives the table as two depth cameras see it, to MoveIt as an octomap.
`--jerk K` limits the jerk to K times the acceleration limits, and has MoveIt smooth
with Ruckig. Step 2b then also
checks 5000 random states, and `compare` counts where the two disagree.

`--tasks` in steps 1 and 3 leaves out everything but the tasks of step 2f. They need an
arm with fingers: `--robot /opt/ros/jazzy/share/moveit_resources_panda_description/urdf/panda.urdf
--chain panda_link0,panda_hand`.

`--failures` leaves out everything but the plans that fail, of step 2g; the full export does
not have them.

`--constraint-failures` prints a table of motions with constraints that fail, which has no
counterpart for MoveIt. `--double-failures` does so for motions with two things wrong at once. `--task-failures` likewise leaves out everything but the tasks that fail, of step 2i, with the same
`--robot` and `--chain` as `--tasks`. `--double-task-failures` prints a table of tasks with two
things wrong at once, and needs those two as well; `moveit_tasks.py --double` gives the same ones to
the Task Constructor, and `compare --double-task-failures` counts who tells both.

`--stranded` likewise leaves out everything but the drives that fail, of step 2h, which takes
1 to 3 minutes for each, two at a time. `--double-stranded` prints a table of drives with two
things wrong at once, and works likewise with `nav2_stranded.py --double`. `--zones` is for
drives with places to keep out of or to go slowly in, `nav2_stranded.py --zones` for Nav2's
filters on the same masks, and `--zones --inflate` for them with an inflation layer after the
keepout filter. `--long` is for robots that are not round, `nav2_stranded.py --long` gives
them to Nav2 with their footprint, and `--long --careful` with the planner and settings that
its documentation advises for them. `--long-people` puts such robots among people who do not
give way, also with `--careful`; use `--jobs 1`, since Nav2's control loop slows down otherwise.

`--servo` likewise leaves out everything but the servo tasks. Step 2e also
needs the `moveit` folder of a full export, and runs the velocities in `servo/`, or
with `--goals` the targets in `servo_goals/`. `--servo --upright 3` exports targets
to `servo_upright/` that are to be reached without tilting the tool by more than 3
degrees; run them with `--upright`.

Options for step 1: `--problems N`, `--queries N`, `--repeats N`,
`--seed S` (a different map and query set), `--upright DEG` (arm queries that
keep the tool pointing down the whole way; `moveit_bench.py` then sets a path
constraint, and `--constrained-space` makes OMPL search in its projected
state space).

## Nav2 controllers

`nav2_harness` loads Nav2's plugins as libraries and steps them in lockstep
with a simulator that matches the one in
`crates/rust_robotics/examples/parity_support/control.rs`.

```bash
source /opt/ros/jazzy/setup.bash
cmake -S scripts/parity/nav2_harness -B target/nav2_harness   # add -DPython3_EXECUTABLE=/usr/bin/python3.12 if needed
cmake --build target/nav2_harness   # also builds nav2_smoother (test data) if ros-jazzy-nav2-velocity-smoother is installed
for mode in planners RPP MPPI navigation; do
  target/nav2_harness/nav2_harness target/parity $mode \
    --ros-args --params-file scripts/parity/nav2_harness/params.yaml
done
```

MPPI takes five to ten minutes per problem set. `--runs N` in step 1 sets the runs
per situation (default 12); `compare` also writes `nav2_control/scores.json`
and `nav2_navigation/scores.json` with one entry per run, for paired
statistics. `navigation` runs Nav2's costmap layers, NavFn and MPPI as one
stack on simulated laser scans; its counterpart is
`parity_support/navigation.rs`. Give parallel runs different
`ROS_DOMAIN_ID`s.

## Real maps and recorded scans

Logs come from
<http://ais.informatik.uni-freiburg.de/slamevaluation/datasets.php>. SLAM
takes about ten seconds for these two (`fr079`, `mit-csail`).

```bash
cargo run --release -p rust_robotics --example carmen_lidar_slam --no-default-features --features slam -- \
  fr079.clf fr079.relations --occupancy fr079.pgm --scans fr079_scans.json

# Problems on a random 20 m piece of the map; then nav2_harness and compare as above
cargo run --release -p rust_robotics --example parity_benchmark -- export target/real --map fr079.pgm --seed 1

# The recorded scans through both costmaps
mkdir -p target/replay/nav2_replay
cp fr079.pgm target/replay/nav2_replay/map.pgm
cp fr079_scans.json target/replay/nav2_replay/scans.json
target/nav2_harness/nav2_harness target/replay replay --ros-args --params-file scripts/parity/nav2_harness/params.yaml
cargo run --release -p rust_robotics --example parity_benchmark -- replay target/replay
```

## Exploring without a map

SLAM Toolbox, Nav2 and explore_lite in the buildings of `headless_explore`, next to our `Explorer`. The
robot, its wheels that slip and its scanner are `examples/explore_bench.rs` for both.

```bash
source /opt/ros/jazzy/setup.bash   # with nav2_bringup and slam_toolbox
# explore_lite has no package: build https://github.com/robo-friends/m-explore-ros2 (we took 28efc32) and source it
cargo build --release -p rust_robotics --example explore_bench
python3 scripts/parity/explore_bench.py nav2 1 1 /tmp/nav2_1_1   # ROOMS SEED OUT; about 15 minutes, in real time
python3 scripts/parity/explore_bench.py ours 1 1 /tmp/ours_1_1   # half a minute, the library without ROS
python3 scripts/parity/explore_bench.py node 1 1 /tmp/node_1_1   # our navigator_node, over ROS 2 in real time as Nav2
target/release/examples/explore_bench replay /tmp/nav2_1_1.log   # our SLAM on what the other robot saw
target/release/examples/explore_bench localize /tmp/ours_1_1.log /tmp/ours_1_1.yaml   # its drive again, laid on its map
```

Our numbers are for ROOMS 1 and 2 with the seeds 1, 2 and 3. `--as-shipped` leaves out `blacklist_reached`. Give
drives at the same time different `ROS_DOMAIN_ID`s, and not more of them than the computer has room for: `late`
in the result is by how much the simulation fell behind the clock at most \[s\]. (It counts starting up, too.)

## Nav2 without AMCL and SLAM Toolbox

Nav2 drives in an office of the section above, in real time, and knows where it is from its own SLAM Toolbox or AMCL,
or from our `locator_node`. `map` goes from place to place while the map is made; `place` drives to four places on
the true map. The result has how far off the pose was that Nav2 had at each moment, and the CPU time.

```bash
source /opt/ros/jazzy/setup.bash   # with nav2_bringup and slam_toolbox
cargo build --release -p rust_robotics --example explore_bench
cargo build --release --manifest-path ros2_nodes/navigator_node/Cargo.toml
python3 scripts/parity/locate_bench.py map toolbox 6 1 /tmp/map_toolbox   # or ours; ROOMS SEED OUT
python3 scripts/parity/locate_bench.py place amcl 6 1 /tmp/place_amcl     # or ours
```

One takes about five minutes. Run one at a time: Nav2 gives up a goal when one of its servers is 20 ms late. The script
sends such a goal again, up to three times; `again` counts that.

## Going on with a map after the furniture was moved

A first drive maps one half of a simulated office. Then the furniture is put elsewhere, and a second drive goes
through all of it, past people in the corridors. Ours goes on with the picture of its first map and has to find the
robot on it; SLAM Toolbox goes on with its own pose graph and is given the exact pose, with its usual settings and with
those for "lifelong" mapping. Both get the same scans and odometry, in real time.

```bash
source /opt/ros/jazzy/setup.bash   # with slam_toolbox
cargo build --release -p rust_robotics --example go_on_bench --example recorded_drive
python3 scripts/parity/go_on_bench.py /tmp/go_on           # 20 minutes; --ours runs only ours again
```

[What came of it](../../docs/nav2_parity.md#a-map-that-is-no-longer-right).

## Gazebo

`gazebo/drive.py` starts a headless simulation of Nav2's TurtleBot3 sandbox,
Nav2's map server and AMCL, and either our `navigator_node` or all of Nav2
with the parameters it ships. It sends the same goals to either, adds boxes
the map does not show, and scores each drive from the simulator's true poses.

```bash
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim
source /opt/ros/jazzy/setup.bash
cargo build --release --manifest-path ros2_nodes/navigator_node/Cargo.toml
python3 scripts/parity/gazebo/drive.py rust rust.json --goals 6 --boxes 3 --seed 10
python3 scripts/parity/gazebo/drive.py nav2 nav2.json --goals 6 --boxes 3 --seed 10
```

`--office` drives through 20 m x 20 m of furnished rooms instead, laid out anew
for each seed, with goals at least 5 m apart.

`--movers 2` adds posts that move across the robot's ways, and scores how often
one comes within 3 cm of it. `--wedged` starts the robot squeezed in between a pillar and a box instead.

`memory.py` measures memory and CPU time instead, on maps of any size and
without a simulator: `python3 scripts/parity/gazebo/memory.py rust 200` for
200 m x 200 m. `nav2` starts Nav2 as shipped, `nav2-composed` in one process,
and `rust 200 --tiles` reads the map from disk.

Run one at a time: on four cores, two at once slow Nav2's control loop down.
Give the shell its own `ROS_DOMAIN_ID` if other ROS programs are running.

## What is exported

`target/parity/nav2/`
- `map.pgm`, `map.yaml`: 20 m x 20 m office map at 0.05 m (4 x 4 rooms, doors, furniture), seeded.
- `nav2_params.yaml`: static + inflation layers (radius 0.55, scaling 3.0, robot radius 0.22), planners `Smac2D` (cost_travel_multiplier 2.0, tolerance 0.125) and `NavFn` (A*).
- `problems.json`: start/goal pairs at least 5 m apart in one connected free component.
- `results_rust_costmap_astar.json`: `CostmapPlanner` with the same costmap settings.

`target/parity/moveit/`
- `arm6.urdf`, `arm6.srdf` (group `arm` = base_link to tool0; disabled pairs from our sampled collision matrix), `kinematics.yaml` (KDL), `joint_limits.yaml` (velocity + acceleration limits).
- `scene.json`: floor, table, divider boxes; base_link-floor allowed.
- `queries.json`: tool0 pose goals (FK of random valid configurations), each starting where the previous ended.
- `results_rust_rrtconnect_toppra.json`: IK + RRT-Connect + shortcutting + collision-checked TOPP-RA.

## Results schema

Any `results_*.json` in `nav2/` or `moveit/` is picked up by `compare`, so other planners can be added:

```json
{"kind": "nav2", "planner": "name", "results": [
  {"id": 0, "success": true, "planning_time_ms": [1.2, 1.1], "path": [[x, y], ...]}]}
{"kind": "moveit", "planner": "name", "results": [
  {"id": 0, "success": true, "planning_time_ms": [12.0],
   "times": [...], "positions": [[q1..q6], ...], "velocities": [...], "accelerations": [...]}]}
```

## Metrics (`report.md`)

- Nav2: success count, median planning time, mean path length, mean and worst clearance from an exact distance transform of `map.pgm` (cell-centre distance minus half a cell).
- Arm: success count, median planning time, mean trajectory duration, mean joint-space path length, worst clearance and number of touching trajectories (RustRobotics capsule model, trajectory densified to 0.01 rad), final tool position error, peak velocity and acceleration ratios to the exported limits.
- Lengths, durations and clearances are averaged only over problems every planner solved.

The capsule model contains the URDF geometry, so arm clearances are
conservative for everyone; a MoveIt trajectory can score 0 here while being
collision-free against MoveIt's exact shapes.

The ROS scripts were run on Ubuntu 24.04 with the Jazzy debs of Nav2 1.3.14
and MoveIt 2.12.4; CI does not run them. Packages: `ros-jazzy-nav2-planner
ros-jazzy-nav2-smac-planner ros-jazzy-nav2-navfn-planner
ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager
ros-jazzy-moveit-py ros-jazzy-moveit-planners-ompl
ros-jazzy-moveit-kinematics ros-jazzy-moveit-simple-controller-manager`.
Jazzy needs Python 3.12: if `python3` is another version, call `python3.12`.
Stop the Nav2 launch before starting another one, or two planner servers
answer the same action.
