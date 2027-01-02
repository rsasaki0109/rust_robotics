# ROS2 Integration with `safe_drive`

## Prerequisites

- ROS2 Jazzy installed and sourced before build or run:
  - `source /opt/ros/jazzy/setup.bash`
- `safe_drive` repository available as a sibling checkout (not for `navigator_node`, which takes it from crates.io):
  - `../safe_drive` relative to this repository root
- Rust toolchain (stable) with `cargo`
- Gazebo demo packages installed:
  - `ros-jazzy-turtlebot3-gazebo`
  - `ros-jazzy-turtlebot3-bringup`
  - `ros-jazzy-turtlebot3-description`
  - `ros-jazzy-nav2-bringup`
  - `ros-jazzy-ros-gz`

If `cargo check` or `cargo build` fails with ROS2 type support errors, source ROS2 first and retry.

## Build Instructions

### Cargo (per node)

```bash
source /opt/ros/jazzy/setup.bash

cargo build --release --manifest-path ros2_nodes/path_planner_node/Cargo.toml
cargo build --release --manifest-path ros2_nodes/dwa_planner_node/Cargo.toml
cargo build --release --manifest-path ros2_nodes/slam_node/Cargo.toml
cargo build --release --manifest-path ros2_nodes/ekf_localizer_node/Cargo.toml
cargo build --release --manifest-path ros2_nodes/waypoint_navigator_node/Cargo.toml
cargo build --release --manifest-path ros2_nodes/navigator_node/Cargo.toml
```

### Core library workspace

```bash
cargo build --workspace
cargo test --workspace --lib --tests
```

## Node Descriptions and Topics

### A robot of your own, in one command

With a TurtleBot 3 or 4, or any robot with two driven wheels, a laser and odometry. Its own software has to run; then

```bash
cargo build --release --manifest-path ros2_nodes/navigator_node/Cargo.toml
ros2 launch ros2_nodes/launch/navigator.launch.py robot:=turtlebot3_burger map:=home.yaml check:=move
```

- First [`robot_check.py`](#is-the-robot-ready) looks whether the robot is ready. If not, it says what to put right, and
  the robot stays where it is. `check:=move` lets it drive 0.3 m for that, once with a new robot; without it, it only listens.
- If there is no `home.yaml`, the robot explores, makes it and comes back. After that, and on later days, it takes goals
  on `/goal_pose` ("2D Goal Pose" in RViz), without AMCL. Start it where exploring began, or give its place on `/initialpose`.
- `robot:=` is `turtlebot3_burger`, `turtlebot3_waffle`, `turtlebot3_waffle_pi`, `turtlebot4` or `other`. For another one add
  `radius:=0.25 speed:=0.4`, and `scan:=`, `odom:=`, `cmd:=` if its topics have other names. `memory:=` and `record:=` are files.
- Whether the base wants `Twist` or `TwistStamped`, and whether there is simulated time, the check finds out. Where the laser is
  comes from `/tf_static`. Any `NAVIGATOR_*` variable that is set goes before all this.

**No real robot has driven with this yet.** It was tried with the TurtleBot 3 Burger of Gazebo, where it mapped
`turtlebot3_world` and was back after 81 s, then drove to three goals, and to two more after a new start. The
values for the other robots are from their makers' files. A TurtleBot 4 with a namespace needs its `/tf_static` without one.

#### Is the robot ready?

[`robot_check.py`](../ros2_nodes/launch/robot_check.py) is of use with Nav2 as well. It is one file that needs only `rclpy` and numpy:

```bash
python3 ros2_nodes/launch/robot_check.py            # listens for a few seconds
python3 ros2_nodes/launch/robot_check.py --move     # drives a little to and fro, too: stay next to the robot
python3 ros2_nodes/launch/robot_check.py --watch 30 # looks on while you drive it by hand
python3 ros2_nodes/launch/robot_check.py --bag PATH # looks over a record of `ros2 bag record` instead
```

```text
✗ /tf_static: the laser is turned by 0° on the robot, but /tf_static says 90°.
    Set the yaw of its transform to 0.00 rad (0°): in the URDF, or `--yaw` of static_transform_publisher.
```

- By listening: topics that are missing, silent, or have another name or type; clocks that do not agree; slow or halting messages;
  frames with two parents; no transform for the laser; a laser that sees the robot's own posts; two that send commands.
- By moving: a laser that is turned, upside down, or in another place than its transform says; odometry that counts too
  much, too little or the wrong way round, with the factor for the wheels; time stamps that are off; a robot that does not
  obey. For that it lays the scans on each other and compares their motion with the odometry.
- It ends with 0 if nothing is in the way, 1 if something is, and 2 if it could not check.

"It drove badly yesterday" can be looked into with the record of it, away from the robot:
`ros2 bag record /scan /odom /cmd_vel /tf /tf_static`, then `--bag`. Folders and single `.mcap` or `.db3` files will do.
Up to eight stretches of 20 s in which the robot turns and drives are looked at, and what most of them say counts. If the
record has no `/odom`, the transform from `odom` to the robot is taken.

**With real robots:** [`scripts/recorded_robots`](../scripts/recorded_robots/README.md) runs it on 11 public records of three
robots: a warehouse robot of Magazino with two lasers, both upside down and turned by -45° and 135°, the PR2, and a Pioneer.

| | Seven records that the check was improved with | Four that it had not seen |
|---|---|---|
| As recorded, false alarms | 0 | 0 |
| With one fault put in, named first | 111 of 117 | 46 of 52 |
| Said that it could not check it there | 6 | 6 |
| Missed, or called something else | 0 | 0 |

The records of the Pioneer do have faults, and it found them: its scans are stamped 0.26 s late, a frame has two parents,
and the laser is given 10 cm too far ahead. Motion capture that is in the same records agrees: the odometry is on time to 0.02 s, and
the camera, which the transforms put above the laser, is at 0.00 m and not at 0.10 m. The faults put in
are changed numbers, not broken hardware.

How good it is with made-up robots: [`robot_check_test.py`](../ros2_nodes/launch/robot_check_test.py) makes up robots with one fault each, in rooms
and with lasers of their own. Of 480 robots with one of 24 faults it named the fault first in all 480, and it
found fault with none of 100 that were in order. None of these robots was used while the check was written. These robots are our own idea of a robot, though. On the TurtleBot 3 of
Gazebo it was right about each of four wrong transforms, and content with the right one. It did not meet two faults at once, wheels that slip much, or
glass. Along a corridor it can check the turning only, and says so.

### `navigator_node`

- **Role**: The whole of navigation in one node, in place of Nav2's planner,
  controller, behavior, collision monitor and BT navigator servers. Wraps
  `rust_robotics::navigation::Navigator`. Independent of the other nodes
  below.
- **Subscriptions**:
  - `/map` (`nav_msgs/OccupancyGrid`, transient local; not rotated)
  - `/odom` (`nav_msgs/Odometry`)
  - `/scan` (`sensor_msgs/LaserScan`)
  - `/amcl_pose` (`geometry_msgs/PoseWithCovarianceStamped`): combined with
    the odometry of the same time, which gives what AMCL publishes as the
    `map -> odom` transform. Of TF the node reads only `/tf_static`, for the laser.
  - `/goal_pose` (`geometry_msgs/PoseStamped`, in the map's frame). An
    all-zero orientation means any heading.
  - `/clock` with `NAVIGATOR_USE_SIM_TIME=true`
- **Publications**:
  - `/cmd_vel` (`geometry_msgs/Twist`, or `TwistStamped` with
    `NAVIGATOR_CMD_STAMPED=true`, as TurtleBots want it on Jazzy) at 20 Hz while driving, zeros for a
    second after the end, then nothing
  - `/planned_path` (`nav_msgs/Path`)
  - `/navigation_status` (`std_msgs/String`): `Driving`, `Turning`,
    `Recovering(...)`, `WaitingForSensors`, `Reached`, `Failed`
  - `/navigation_explanation` (`std_msgs/String`): why, when it has failed or
    waited 3 s for sensors, and what would help; also in the log
  - `/tf` (`tf2_msgs/TFMessage`), `map -> odom`, only if it localizes by itself
  - `/amcl_pose`, as AMCL does, if it localizes by itself or the odometry is on the map already
  - `/map`, `/exploration_status` and `/exploration_report` while [exploring](#exploring)
- **Actions**, as Nav2's, for `nav2_simple_commander`, [`routine.py`](#errands-that-go-on-by-themselves) and your own clients. A
  new goal, by any of them or on `/goal_pose`, ends the one before.
  - `/navigate_to_pose`
  - `/navigate_through_poses`: all but the last are passed within 0.5 m along the way, without a stop and in any heading
  - `/follow_waypoints`: stops at each, in its heading. One that cannot be reached is left out and comes back in `missed_waypoints`
  - **Before it sets off** to a goal, through poses or to waypoints, the node looks whether the map and the zones leave a way to each.
    If not, [it says at once which and why](nav2_parity.md#places-that-cannot-be-reached), in `error_msg` and on
    `/navigation_explanation`. Where something that is not on the map is in the way, it goes to see, as that may be gone by then
  - `/follow_path`: along this path and no other, to the heading of its last pose. If it is closed the robot does not look for another
    way, but says where. Orientations on the way matter only for a robot with a `NAVIGATOR_FOOTPRINT`, which goes backwards where they
    look against the way, unless they are all left as they are
  - `/backup`, `/drive_on_heading`, `/spin`: as far as there is room. They stop for what is in the way and give up after 3 s
  - `/assisted_teleop`: somebody steers by `/cmd_vel_teleop` (`Twist`, or `TwistStamped` with `NAVIGATOR_CMD_STAMPED`), and the
    robot [does not run into things](nav2_parity.md#driven-by-hand). It stops 0.5 s after the last that came. `/preempt_teleop`
    (`std_msgs/Empty`) ends it, as does any new goal. This one, `/backup`, `/drive_on_heading` and `/spin` need neither a map
    nor the robot's place on it, and `/behavior_server/get_state` says `active` from the start
  - `/compute_path_to_pose`, `/compute_path_through_poses`: is there a way, and how long is it? The robot does not move, and goes on with
    what it is doing. If there is none, `error_msg` says what closes it
  - `/smooth_path`: the same path with its corners rounded, or an error if it leads through something

  Feedback has the pose, the way left, the time and the recoveries; the time left is not estimated. A drive that
  fails ends with Nav2's error code and, in `error_msg`, [why and what would help](nav2_parity.md#when-a-drive-fails).
  The `behavior_tree` of a goal is ignored, as are the names of planners, controllers, smoothers and checkers: there is one of each.
  Without `nav2_msgs` installed the node runs without the action and
  says so; it is not needed to build
- **Services**: `/bt_navigator/get_state`, and the same of `waypoint_follower`, `planner_server`, `controller_server`
  and `smoother_server`, say `active` once there is a map, and not
  while it explores; `/amcl/get_state`, if it sends `/amcl_pose`, once the place is known too. So
  `waitUntilNav2Active()` waits for the right thing. [These programs](nav2_parity.md#programs-made-for-nav2) ran as they are
- **Configuration** (environment variables):
  - `NAVIGATOR_ACTION` (`navigate_to_pose`): name of the action; empty for none, as next to a Nav2 that runs. The other actions
    and the services are there only if it ends like this
  - `NAVIGATOR_WAYPOINT_PAUSE` (0): seconds to stand at each waypoint. This and `stop_on_failure` are also taken from the
    `waypoint_follower` of the file below
  - `NAVIGATOR_UNREACHABLE`: what to do about poses and waypoints that cannot be reached by the map. `refuse`: not set off.
    `skip`: go to the others. `try`: do not ask before, set off and find out. Not set, as Nav2 ends: waypoints are left out, unless
    `stop_on_failure` is set, and through poses the robot does not set off. A single goal is refused but for `try`
  - `NAVIGATOR_TELEOP_TOPIC` (`/cmd_vel_teleop`), also taken from the file below, and `NAVIGATOR_TELEOP_TIMEOUT` (0.5): for so many
    seconds the last from the stick is good
  - `NAVIGATOR_NAV2_PARAMS`: the `nav2_params.yaml` of the robot. Shape, limits, tolerances, zones
    and the topics of scan and odometry [come from there](nav2_parity.md#with-the-parameters-of-nav2);
    the log says what was taken and what works differently. Whatever is set below goes before it. The
    node ends if the file has zones that cannot be read. `use_sim_time` is not taken
  - `NAVIGATOR_LASER_X`, `_LASER_Y`, `_LASER_YAW`, `_LASER_FLIPPED` (`true` if it is upside
    down): laser on the robot. If none of them is set it is taken from `/tf_static`, and without a
    transform there the robot stands still and says so
  - `NAVIGATOR_MAP`: file of the map. If it is there, the node uses it, shows it on `/map` and localizes
    by itself (`NAVIGATOR_LOCALIZE=false`: with AMCL). If not, it explores and makes it
  - `NAVIGATOR_ROBOT_RADIUS` (0.22), `NAVIGATOR_MAX_SPEED` (0.5),
    `NAVIGATOR_MAX_REVERSE_SPEED` (0.35), `NAVIGATOR_MAX_YAW_RATE` (1.9),
    `NAVIGATOR_MAX_ACCEL` (2.5), `NAVIGATOR_MAX_YAW_ACCEL` (3.2): set these to
    what the base can really do
  - `NAVIGATOR_FOOTPRINT`: corners of a robot that is not round, as Nav2's `footprint`
    has them: `[[0.45, 0.25], [0.45, -0.25], [-0.45, -0.25], [-0.45, 0.25]]`. The radius
    is not used then
  - `NAVIGATOR_COMMAND_DELAY` (0): seconds until the base acts on a command, to
    start from; it is then learned from how the odometry follows the commands
  - `NAVIGATOR_GOAL_TOLERANCE` (0.25), `NAVIGATOR_YAW_TOLERANCE` (0.25)
  - `NAVIGATOR_RECORD`: file to record drives to, about 100 MB an hour for 360
    points 5 times a second. `cargo run --release -p rust_robotics --example
    replay_drive -- FILE` goes through it again, without ROS. Not with
    `NAVIGATOR_MAP_TILES`
  - `NAVIGATOR_ZONES`: a parameter file made for Nav2's keepout and speed filters,
    with its `costmap_filter_info_server`s and the map servers of the masks. File
    and masks (PGM or PNG) are read directly, at the start; those servers need not run
  - `NAVIGATOR_MAP_WINDOW` (50): of a larger map only this many metres around
    the robot are held at full detail
  - `NAVIGATOR_MAP_TILES`: folder of a map cut into tiles with
    `cargo run --release -p rust_robotics --example tile_map -- MAP.yaml FOLDER`.
    They are read from disk as the robot goes, and `/map` is not used.
    `NAVIGATOR_MAP_FRAME` (`map`) is the frame of that map
  - `NAVIGATOR_EXPLORE`, `NAVIGATOR_LOCALIZE`, `NAVIGATOR_MEMORY`: see
    [exploring](#exploring) and [memory](#memory-of-things-and-shut-ways)
  - `NAVIGATOR_MAP_TOPIC`, `_ODOM_TOPIC`, `_SCAN_TOPIC`, `_POSE_TOPIC`,
    `_CMD_TOPIC`. With `NAVIGATOR_POSE_TOPIC=` (empty) the odometry is taken
    to be in the map frame already, as `/slam_odom` is.
- **Not there**: Nav2's other actions (docking, GPS) and its services for
  costmaps and maps, tasks at waypoints, parameters, reading moving transforms. `lifecycleStartup()` and `lifecycleShutdown()` of
  `nav2_simple_commander` find nothing to do and return

It needs a map and a localizer, for example Nav2's, or [neither](#exploring). It corrects the localizer's
pose by laying each scan over the map; the corrected pose is only in its log,
not published:

```bash
ros2 launch nav2_bringup localization_launch.py map:=my_map.yaml
ros2_nodes/navigator_node/target/release/navigator_node
```

[`navigator_zones_test.py`](../ros2_nodes/launch/navigator_zones_test.py) runs the node
with zones, a footprint and parameters of Nav2 on a made-up robot, in half a minute and without Gazebo; CI does so too.
[`navigator_action_test.py`](../ros2_nodes/launch/navigator_action_test.py) sends it goals by the actions, also ones that
cannot be reached, are cancelled or replaced.
[`scripts/parity/gazebo/drive.py`](../scripts/parity/gazebo/drive.py) does
this with a simulated TurtleBot3 and scores the drives, or those of Nav2; see
[its instructions](../scripts/parity/README.md#gazebo).

#### Exploring

A robot in a building that there is no map of needs only its odometry and its laser. Start the node, and it
drives through the building, makes the map and comes back:

```bash
NAVIGATOR_EXPLORE=my_map.yaml ros2_nodes/navigator_node/target/release/navigator_node
```

- `/map` shows what is known so far, every 2 s. The file is written every 30 s, at the end, and when the node
  is stopped. Nav2's `map_server` reads it, too.
- `/exploration_status` (`std_msgs/String`) is `WaitingForSensors`, `Exploring`, `Revisiting`, `Returning` or
  `Finished`. `/exploration_report` says at the end what was seen, what was left out and why.
- After `Finished` it takes goals on `/goal_pose` on its own map at once, without AMCL. Those from before are
  ignored, with a warning.
- The map's origin is where the robot stood at the start. `map -> odom` is on `/tf`.
- `NAVIGATOR_EXPLORE_AREA="x0,y0,x1,y1"`: do not leave this area, in metres from the start.
  `NAVIGATOR_EXPLORE_RANGE` (8): how far to rely on the laser; less if it sees less far.
- It does not start if the file is there already, or together with tiles or zones.
- Somebody can [take over](nav2_parity.md#driven-by-hand) with `/assisted_teleop` meanwhile. The map is made all the same. **After
  that the robot drives on by itself,** also if the time was over or the action was cancelled.

On the next day it goes on with that map, and still without AMCL:

```bash
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=my_map.yaml   # and activate it
NAVIGATOR_LOCALIZE=true ros2_nodes/navigator_node/target/release/navigator_node
```

It takes itself to be at the map's origin, where exploring began. If it stands elsewhere, tell it with
`/initialpose` ("2D Pose Estimate" in RViz). It follows its odometry and lays each scan over the map. It does not
find itself anywhere in a building, and once it is lost it stays lost until it is told;
[`locator_node`](#locator_node) does find itself.

#### Memory of things and shut ways

`NAVIGATOR_MEMORY=memory.txt` keeps from day to day [which ways were shut and where things
were](nav2_parity.md#what-it-remembers-from-one-drive-to-the-next). The ways need nothing else. For things, give it
what your camera's detector finds:

- `/things_seen` (`visualization_msgs/MarkerArray`): a marker for each thing, its name in `text` or `ns`, in the
  map's or the robot's frame. Send an empty array if nothing was seen: that counts, too.
  `NAVIGATOR_CAMERA="1.2, 4.0"` is how wide \[rad\] and how far \[m\] the camera sees.
- `/find_thing` (`std_msgs/String`): a name. The answer on `/thing_places` (`MarkerArray`) has the places in the
  order in which to look, with the chance of each in `text` and `scale.x`. The robot does not go there by itself: send
  one of them as goal.
- `NAVIGATOR_BASE_FRAME`: the robot's frame, if it is not the one in the odometry.

[`navigator_explore_test.py`](../ros2_nodes/launch/navigator_explore_test.py) goes through all this in a small
made-up flat in two minutes; CI does so too, and starts the [launch file](#a-robot-of-your-own-in-one-command) with it. Not tried on a real robot.

### `locator_node`

For those who keep Nav2: it takes only the places of AMCL and of SLAM Toolbox. It makes the map while the robot is
driven, with a joystick or by Nav2, and tells Nav2 where the robot is. It sends no commands and takes no goals.

```bash
cargo build --release --manifest-path ros2_nodes/navigator_node/Cargo.toml
ros2 launch ros2_nodes/launch/locator.launch.py map:=home.yaml                       # next to a Nav2 that runs
ros2 launch ros2_nodes/launch/locator.launch.py map:=home.yaml nav2:=nav2_params.yaml  # starts Nav2 as well
```

Nav2 keeps its parameter file as it is. Only its own localization must not run:
`ros2 launch nav2_bringup bringup_launch.py use_localization:=False ...`; with `nav2:=` that is taken care of.

- **There is no `home.yaml` yet**: it is made. `/map` shows it as it grows, and Nav2 can drive on it at once. The file
  is written every 30 s and, complete, when this is stopped with Ctrl-C.
- **There is one**: the robot is found on it, wherever it stands. "2D Pose Estimate" in RViz is not needed; while
  several places look alike it waits until the robot has moved on and one is left. Until then Nav2 has no
  `map -> odom` and stands still, so drive it a little by hand, or give the pose on `/initialpose`.
- **Without `map:=`** the map comes from `/map`, that is, from your map server.
- When the robot was carried away, or its scans have not fitted the map for 5 s, it says so and searches again.

#### When the building has changed

Shelves were moved, or a wing is missing on the map:

```bash
ros2 launch ros2_nodes/launch/locator.launch.py map:=home.yaml new_map:=home2.yaml
```

goes on with `home.yaml`, whichever program made it, while the robot is driven or does its work under Nav2, and
writes `home2.yaml` (every 30 s, and complete at Ctrl-C). `home.yaml` stays as it is, and a `home2.yaml` that is
there already is not overwritten. The coordinates stay the same, so goals and zones on the old map are still right.

- The robot is found on the old map first; until then the status is `Searching`, and the old map is shown. What it saw
  before that is not lost. If it is never found, nothing is written.
- What is gone is taken off once the laser has looked through it a few times, what is new is drawn once it was seen
  in some scans, and what was not on the map yet is added. People who walk by leave nothing; somebody who stands
  still for long is drawn, until the robot sees the place empty.
- Only what the laser sees again is mended. The rest stays as it was.
- Do not carry the robot about meanwhile.
- Memory and work do not grow with the time: after some hundred metres what was drawn becomes the map to go on with.

| | Topics |
|---|---|
| Reads | `/tf` (`odom` to the robot, whoever sends it: the base or `robot_localization`), `/tf_static` (where the laser is), `/scan`, `/initialpose`, `/map` if it has no file, `/clock` |
| Sends | `/tf` (`map` to `odom`, 20 times a second), `/amcl_pose`, `/map` if it has a file or makes one, `/localization_status` (`WaitingForMap`, `Mapping`, `Searching`, `Found`, `Unsure`, or what it lacks) |

Arguments: `scan:=`, `odom_frame:=`, `base_frame:=`, `use_sim_time:=true`. The node alone takes the same from
`NAVIGATOR_MAP`, `NAVIGATOR_NEW_MAP`, `NAVIGATOR_SCAN_TOPIC`, `NAVIGATOR_ODOM_FRAME`, `NAVIGATOR_BASE_FRAME`,
`NAVIGATOR_USE_SIM_TIME`, and also `NAVIGATOR_MAP_FRAME`, `NAVIGATOR_MAP_TOPIC`, `NAVIGATOR_EXPLORE_RANGE` and `NAVIGATOR_LASER_X`, `_Y`, `_YAW`,
`_FLIPPED`.

What it does not do: its covariance on `/amcl_pose` is a
fixed one. It is no lifecycle node, but `/amcl/get_state` says `active` once it has found the robot, so that
`waitUntilNav2Active()` of `nav2_simple_commander` works. While it makes the map it does not say so.

How well it does next to AMCL and SLAM Toolbox is [measured here](nav2_parity.md#under-nav2-in-place-of-amcl-and-slam-toolbox).
[`locator_test.py`](../ros2_nodes/launch/locator_test.py) maps a made-up flat, starts anew in another room, carries
the robot off and mends a map that is wrong, in three minutes; CI does so too. **Not tried on a real robot**, only on records of three.

### Why the robot does not get on, under Nav2

For those who keep Nav2: "Failed to make progress" or error 105 does not say what is wrong.
[`why_stopped.py`](../ros2_nodes/launch/why_stopped.py) runs next to it and says so while it is happening. Nothing to build or to set:

```bash
source /opt/ros/jazzy/setup.bash
python3 ros2_nodes/launch/why_stopped.py            # until Ctrl-C; silent as long as all goes well; --json for programs
```

```text
    0.3 s  The robot cannot stand at the goal (7.39, 2.24): it is inside something on the map.
             - use (7.38, 1.23), the nearest place that can be reached
    1.7 s  The scan does not fit the map: 14% of its points lie on walls. The robot is not where it is said to be, or the laser or the map is not as given.
             - turn the laser's mounting in /tf_static by -88 deg: 99% of the points fit then
             - tell the localizer that the robot is at (1.48, 2.47) with heading -40 deg: 99% of the points fit there
```

The seconds count from when the robot was sent off. It looks at what all else rests on first:

| | It says |
|---|---|
| Scans | there are none, they have stopped, they carry the time of another clock, nothing tells where the laser is |
| Place | odometry or localizer has stopped or never begun; the scan does not fit the map, and which turn or place would make it fit |
| Base | it does not do what it is told, or turns or drives the other way round |
| Goal and way | off the map, inside something, closed in, hidden behind something; no way, where it is closed and by what, or how wide it is and what the robot needs |
| Nav2 | its controller sticks where the path turns back on itself; its collision monitor holds the robot; one of its servers has ended; it has "arrived", but away from the goal |
| Otherwise | it turns on the spot or goes to and fro, or: "I cannot tell why", with the last words of Nav2 |

- **It sends the robot nothing.** It listens, and asks Nav2 for its costmap. What it says also goes out on `/why_stopped` (`std_msgs/String`).
- **What it advises** was tried on the map and the last scan. Of a turned laser and a wrong pose it
  names both if one scan cannot tell them apart.
- **It needs** a laser for most of this (`--scan`, found by itself if there is one only), and a frame `map` above the odometry. `--cmd` is for
  commands on another topic than `/cmd_vel`.
- A keep-out zone of Nav2 is taken for something that is not on the map.

[Measured with Nav2](nav2_parity.md#next-to-nav2-as-it-is) on drives with a known fault each. Not tried on a real robot.

### Why the arm does not move, under MoveIt

For those who keep MoveIt: a goal in the table, one too far away and one in millimetres all end with the same sentence, and some mistakes end
with "success". [`why_failed.py`](../ros2_nodes/launch/why_failed.py) runs next to it and says what it was. Nothing to build or to set:

```bash
source /opt/ros/jazzy/setup.bash
python3 ros2_nodes/launch/why_failed.py             # until Ctrl-C; silent as long as all goes well; --json for programs
```

```text
   13.5 s  The goal is out of reach: tool0 is to go to (-380.623, -450.997, 461.046) m in world. That looks like millimetres, and MoveIt counts in metres.
             - with (-0.381, -0.451, 0.461) it can be reached
   16.8 s  The goal cannot be reached without touching something. In all 6 postures found there is contact: lamp_279 with wrist_1_link, wrist_2_link and wrist_3_link.
             - move the goal by 15 cm along -x of world: there is a posture without contact
             - if the arm is meant to touch lamp_279, allow the contact in the planning scene; if it is not there any more, take it out
   34.8 s  Start and goal are good, and MoveIt found no way between them in 3 s. wall_1 is in the way.
             - take away wall_1 or move it: then there is a way
```

| | It says |
|---|---|
| Names | a group, link, joint or frame that does not exist, and the one that may be meant |
| Start | joints beyond their limits, what it touches, joint states that are missing, have stopped or carry another clock |
| Goal | joints beyond their limits or in degrees, what it touches, out of reach and by how much, millimetres, an orientation that the arm cannot have there |
| Way | the start or goal breaks the constraints on the way; what is in the way; only the constraints, or only the time, are too tight; the planner stepped through something |
| Straight paths | where they end, and whether by contact, a limit, the reach, or a joint that would have to turn round at once |
| Driving | a controller that is off, missing, switched off on the way, too slow or not following; the arm was moved after planning; something came into the way |

- **The arm gets no command from it.** It listens to `/pipeline_state` and to the log, and asks `move_group` for postures, contacts
  and, to find what is in the way, for plans without one thing or another. These are never driven; RViz may show them (`--no-plans` leaves them out).
  As soon as somebody else wants a motion it stops asking. What it says also goes out on `/why_failed` (`std_msgs/String`).
- **Success that is none.** Of a goal for a link that does not exist MoveIt says that it is reached already. Of joints in degrees it may
  take the nearest limits and **drive there**. Both are told although MoveIt sees no failure, but not prevented.
- **It needs** the `move_group` of Jazzy or Kilted. In Humble MoveIt does not publish what it is asked for, so that only the reasons in the log are left;
  this was read in its source and not tried.
- Programs that plan by themselves, such as those with `moveit_py` or the Task Constructor, are left out, as the latter tries many things that
  fail on its way to a good plan. `--all` takes them in, as far as `move_group` knows the same things in the world.

[Measured with MoveIt](moveit_parity.md#next-to-moveit-as-it-is) on motions with a known fault each. Not tried on a real robot.

### Which places can be reached, before the robot sets off

For those who keep Nav2: its waypoint follower says at the end of the round which places it has missed, and not why.
[`round_check.py`](../ros2_nodes/launch/round_check.py) asks Nav2's planner for all ways first. Nothing to build or to set:

```bash
source /opt/ros/jazzy/setup.bash
python3 ros2_nodes/launch/round_check.py 2.5,6.5 2.5,1.5 7.5,1.5 13,1.5     # only looks; x,y or x,y,heading, or a file
python3 ros2_nodes/launch/round_check.py places.yaml --go                   # then drives to those that can be reached
python3 ros2_nodes/launch/round_check.py places.yaml --go-if-all            # or only if that is all
```

```text
place 1 of 4 can be reached
place 2 of 4 can be reached
place 3 of 4 cannot be reached: the way is closed by something on the map at (4.98, 1.48); the nearest place that can be: (7.48, 3.28)
place 4 of 4 can be reached
```

- **Why** comes from Nav2's own map, costmap and size of the robot: off the map, inside something, too close to it, a way that is
  too narrow (how wide, and what the robot needs), or closed, and where.
- **Shut for now:** if only something that is not on the map is in the way, it says so and goes there all the same.
  A keep-out zone of Nav2 is not on the map either, so it is taken for that.
- **In your own program**, three lines: the beginning of the file shows them, for `nav2_simple_commander`.
- **In an errand:** `routine.py errand.yaml --look-ahead` goes straight on to the next way of a step if nothing leads to its place.
- It tells what Nav2's planner says. A way that the controller cannot drive is found out only on the way.

[Measured with Nav2](nav2_parity.md#with-nav2-as-it-is) in five rooms.

### Errands that go on by themselves

For those who keep Nav2 and MoveIt: [`routine.py`](../ros2_nodes/launch/routine.py) does several steps one after the other, and
if one fails, or what it gave does not last, it tries another way or goes back to where that came from. There is
nothing to build, and no behavior tree or program to write: a file says what each step needs and gives, and how to tell.

```bash
source /opt/ros/jazzy/setup.bash
python3 ros2_nodes/launch/routine.py ros2_nodes/launch/routine_example.yaml --check   # mistakes in the file, no robot needed
python3 ros2_nodes/launch/routine.py ros2_nodes/launch/routine_example.yaml           # once Nav2 is running
```

```yaml
facts:
  loaded: {topic: /load, field: data, is: true}
  at a shelf: {near: [[6.8, 4.8], [6.8, 1.2]], within: 0.5}
steps:
  - name: go to the shelf
    do: {go_to: [6.8, 4.8, 0.0]}
    or: [{name: go to the other shelf, go_to: [6.8, 1.2, 0.0]}]
    gives: at a shelf
    within: 60
  - name: take a box
    needs: at a shelf
    do: {service: /take, type: std_srvs/srv/Trigger}
    gives: loaded
  - name: bring it
    keeps: loaded
    do: {go_to: [1.2, 3.0, 3.14]}
```

From that follows: if the first shelf is empty or cannot be reached, it goes to the other one, and if the box falls off
on the way, it stops Nav2 and fetches another. After 5 new tries (`tries`) it gives up and says what it tried, when, and
why each failed, in words such as `no valid path` instead of Nav2's number 208. What goes on is said on
`/routine/status` too, as JSON.

**With an arm**, `move_arm` is done by MoveIt. It takes a state that the SRDF names,
joint values or a pose, and with `straight: true` goes there in a line:

```yaml
arm:
  holds:
    box: {while: holding}        # MoveIt is told that the box is in the hand, and when it no longer is
facts:
  holding: {topic: /holding, field: data, is: true}
  above it: {near: [0, 0, 0.24], frame: box, robot: panda_hand, within: 0.02}
steps:
  - name: go above the box
    do: {move_arm: [0, 0, 0.24, 3.1416, 0, 0], frame: box}      # `box` from /tf, looked up as the step begins
    gives: above it
  - name: go down
    needs: above it
    do: {move_arm: [0, 0, 0.1234, 3.1416, 0, 0], frame: box, straight: true}
```

If somebody moves the box, the hand goes above it again; if it falls out, the arm stops, MoveIt is told that the hand is
empty, and the box is taken from where it lies; if one place is taken, it goes to the other.
[`routine_arm_example.yaml`](../ros2_nodes/launch/routine_arm_example.yaml) is all of it, for the Panda. Group, tip and the
links of the hand come from the SRDF, which move_group is asked for. The speed is 0.1 of the limits if not given, as in MoveIt.
Where the box is, for /tf and as an object of the planning scene, has to be told by who sees it.

**With both**, a robot on wheels with an arm, one file tells Nav2 and MoveIt what to do:

```yaml
  - name: go to the box
    do: {go_to: [-0.45, 0.0, 0.0], frame: box}                   # so far from where the box is now
    or: [{name: go to the box from the right, go_to: [-0.42, -0.5, 0.85], frame: box}]
    gives: box in reach
  - name: go above the box
    needs: box in reach
    do: {move_arm: [0, 0, 0.24, 3.1416, 0, 0], frame: box}
    or: [{name: with the hand turned, move_arm: [0, 0, 0.24, 3.1416, 0, 1.5708], frame: box}]
    gives: above it
```

If the arm cannot take the box from where the robot stands, with the hand turned neither, the robot drives to another side of it
and tries from there. If the box falls on the floor on the way, it is fetched from there.
[`routine_mobile_example.yaml`](../ros2_nodes/launch/routine_mobile_example.yaml) is all of it. What such a robot needs besides:

- a `virtual_joint` from `map` to the base in the SRDF, so that MoveIt knows where the robot is, and one URDF for both;
- a smaller `xy_goal_tolerance` than the 0.25 m that Nav2 comes with, which is much for an arm: 0.1 was fine here;
- tables that MoveIt knows as objects, and a laser or camera that shows Nav2 a box on the floor.

- `go_to` is Nav2's `NavigateToPose`. Any other action, service or message works with its name and type; the beginning of
  `routine.py` lists all that can be in a file.
- Give `within` to steps that drive: Nav2 may try for minutes to reach a place that something stands on.
- A fact is as good as what says it. One wrong value of a sensor counts as "lost". With `newer_than: SECONDS` a sensor
  that has fallen silent is not believed any more.
- It does not work out steps by itself, and does one at a time.

How it does is measured [with the real Nav2](nav2_parity.md#errands-that-go-on-by-themselves),
[with the real MoveIt](moveit_parity.md#on-top-of-moveit) and [with both at once](nav2_parity.md#with-an-arm-on-it).
[`routine_test.py`](../ros2_nodes/launch/routine_test.py) lets things go wrong for a made-up robot in half a minute; CI
does so too, and holds it against 260 cases of `rust_robotics_core::routine`, whose rules it has. **Not tried on a real robot.**

### `path_planner_node`

- **Role**: Global path planning with A*
- **Subscriptions**:
  - `/goal_pose` (`geometry_msgs/PoseStamped`)
  - `RUST_NAV_ODOM_TOPIC` (`nav_msgs/Odometry`, default `/odom`)
  - `/map` (`nav_msgs/OccupancyGrid`)
- **Publications**:
  - `/planned_path` (`nav_msgs/Path`)
- **Configuration**:
  - `RUST_NAV_ODOM_TOPIC`
  - `DWA_GOAL_THRESHOLD`
  - `DWA_ROBOT_RADIUS`
- **Notes**:
  - Rebuilds its A* planner whenever `/map` updates
  - Converts occupied grid cells into A* obstacles
  - Uses the selected odometry topic pose as the robot start pose
  - Publishes `/planned_path` in the same global frame named by the latest `/map.header.frame_id`

### `dwa_planner_node`

- **Role**: Local trajectory planning and velocity command generation
- **Subscriptions**:
  - `/scan` (`sensor_msgs/LaserScan`)
  - `RUST_NAV_ODOM_TOPIC` (`nav_msgs/Odometry`, default `/odom`)
  - `/planned_path` (`nav_msgs/Path`)
- **Publications**:
  - `/cmd_vel` (`geometry_msgs/Twist`)
- **Configuration**:
  - `RUST_NAV_ODOM_TOPIC`

### `slam_node`

- **Role**: Scan matching and occupancy-grid mapping
- **Subscriptions**:
  - `/scan` (`sensor_msgs/LaserScan`)
  - `SLAM_INPUT_ODOM_TOPIC` (`nav_msgs/Odometry`, default `/odom`)
- **Publications**:
  - `/map` (`nav_msgs/OccupancyGrid`)
  - `/slam_pose` (`geometry_msgs/PoseStamped`) when corrected mode is enabled
  - `/slam_odom` (`nav_msgs/Odometry`) when corrected mode is enabled
- **Configuration**:
  - `SLAM_INPUT_ODOM_TOPIC`
  - `SLAM_OUTPUT_POSE_TOPIC`
  - `SLAM_OUTPUT_ODOM_TOPIC`
  - `SLAM_USE_CORRECTED_FRAME`
  - `SLAM_CORRECTED_FRAME_ID`
- **Notes**:
  - In default mode, the Gazebo demo keeps `/map` in the selected odom frame and integrates scans from raw odom poses
  - In corrected mode, `slam_node` blends odom delta with ICP relative motion, publishes `/slam_pose` plus `/slam_odom`, and integrates `/map` in `SLAM_CORRECTED_FRAME_ID` (`map` by default)

### `ekf_localizer_node`

- **Role**: Filter wheel odometry into a smoother navigation odom stream
- **Subscriptions**:
  - `/odom` (`nav_msgs/Odometry`) by default
- **Publications**:
  - `/ekf_pose` (`geometry_msgs/PoseStamped`)
  - `/ekf_odom` (`nav_msgs/Odometry`)
- **Configuration**:
  - `EKF_INPUT_ODOM_TOPIC`
  - `EKF_OUTPUT_ODOM_TOPIC`
  - `EKF_OUTPUT_POSE_TOPIC`
- **Notes**:
  - Wraps `rust_robotics_localization::EKFLocalizer`
  - Uses raw odometry pose as measurement and raw twist as control input
  - Provides a filtered odom source for the planner / mission nodes

### `waypoint_navigator_node`

- **Role**: Mission-level sequencing of multiple 2D goals
- **Subscriptions**:
  - `RUST_NAV_ODOM_TOPIC` (`nav_msgs/Odometry`, default `/odom`)
- **Publications**:
  - `/goal_pose` (`geometry_msgs/PoseStamped`)
  - `/mission_status` (`std_msgs/String`)
  - `/mission_markers` (`visualization_msgs/MarkerArray`)
- **Configuration**:
  - `RUST_NAV_ODOM_TOPIC`
  - `RUST_NAV_GLOBAL_FRAME`: frame id used for `/goal_pose` and `/mission_markers` headers, default `odom`
  - `WAYPOINT_NAV_WAYPOINTS`: semicolon-delimited `x,y` mission string
  - `WAYPOINT_NAV_FRAME`: `map` or `relative_start`
  - `WAYPOINT_NAV_GOAL_TOLERANCE`: waypoint reach tolerance \[m\]
  - `WAYPOINT_NAV_LOOP`: whether to restart after the last waypoint
- **Notes**:
  - Waits for the selected odometry topic before sending the first goal
  - Republishes the active `/goal_pose` every 2 seconds until the planner reacts
  - `relative_start` resolves waypoints as offsets from the robot pose seen on the first odom sample
  - In the current Gazebo demo, `WAYPOINT_NAV_FRAME=map` means "absolute in the selected global frame", which defaults to `odom`
  - Publishes human-readable mission / recovery summaries on `/mission_status`
  - Publishes RViz markers for the resolved route, active goal, and current mission state on `/mission_markers`

## Navigation Stack Architecture

```text
                    TurtleBot3 Gazebo
                 /scan  /odom  /cmd_vel
                    |      |       ^
                    v      |       |
               +-----------+       |
               | slam_node | ----- +
               +-----------+    /map
                      |
                      v
             +-------------------+
             | path_planner_node | ---> /planned_path
             +-------------------+             |
                ^           ^                  v
                |           |           +--------------+
         /ekf_odom     /goal_pose ---> | dwa_planner |
                ^                      +--------------+
                |                             |
      +----------------------+                v
      | ekf_localizer_node   |             /cmd_vel
      +----------------------+
                ^
                |
      +-------------------------+
      | waypoint_navigator_node |
      +-------------------------+
```

## Gazebo Demo

### Launch the full stack

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42  # recommended if another ROS graph is already active on the machine
export TURTLEBOT3_MODEL=burger

./ros2_nodes/launch/run_gazebo_demo.sh
```

The wrapper script starts [navigation_demo.launch.py](../ros2_nodes/launch/navigation_demo.launch.py), which:

- launches Gazebo server for `turtlebot3_world.world`
- can optionally launch the Gazebo GUI client with `enable_gazebo_gui:=true`
- forwards the upstream TurtleBot3 world spawn defaults (`x=-2.0`, `y=-0.5`) as launch arguments
- adds an extra `ros_gz_bridge` subscription so `/cmd_vel` accepts `geometry_msgs/Twist`
- can optionally publish a legacy identity `map -> odom` static transform with `publish_map_odom_tf:=true`
- can optionally publish a scan-matching `map -> odom` transform with `enable_slam_map_odom_tf:=true`
- waits 5 seconds for Gazebo topics to appear
- starts `slam_node`, `path_planner_node`, and `dwa_planner_node` from `target/release`

If you want RViz alongside Gazebo:

```bash
ENABLE_RVIZ=true ./ros2_nodes/launch/run_gazebo_demo.sh
```

If you need a headless Gazebo server run:

```bash
ENABLE_GAZEBO_GUI=false ./ros2_nodes/launch/run_gazebo_demo.sh
```

If you explicitly want the legacy `map -> odom` alias for RViz:

```bash
PUBLISH_MAP_ODOM_TF=true ./ros2_nodes/launch/run_gazebo_demo.sh
```

If you want the corrected SLAM frame:

```bash
ENABLE_SLAM_CORRECTED_FRAME=true ./ros2_nodes/launch/run_gazebo_demo.sh
```

That switches the planner stack to `/slam_odom`, uses `map` as the global frame, and enables [map_odom_tf_broadcaster.py](../ros2_nodes/launch/map_odom_tf_broadcaster.py) to estimate `map -> odom` from `/slam_odom` against the raw odom stream. In corrected mode, `slam_node` now quality-gates ICP before mixing it into the corrected pose: high-error or outlier matches fall back to raw odom, while borderline matches are attenuated via a reduced blend alpha.

Corrected mode also enables:

- `/slam_diagnostics` (`std_msgs/String`) with per-scan ICP convergence, `icp_error_mean` (mean NN distance in meters per point), `icp_error_median`, `icp_error_p90`, `icp_inlier_ratio_5cm`, `icp_relative_error_reduction`, `blend_alpha`, `gate_reason`, and applied correction deltas
- `/slam_ground_truth_status` (`std_msgs/String`) with relative-start Gazebo ground-truth error metrics computed from `gz topic -e -t /world/default/dynamic_pose/info --json-output`

The ground-truth monitor defaults to `GROUND_TRUTH_ENTITY_NAME=$TURTLEBOT3_MODEL`, subtracts the first world pose sample, and compares `/ekf_odom` plus `/slam_odom` against that relative ground-truth trajectory. Override `GROUND_TRUTH_GZ_POSE_TOPIC` or `GROUND_TRUTH_ENTITY_NAME` if your Gazebo world uses different names.

The RViz layout is stored at [navigation_demo.rviz](../ros2_nodes/launch/navigation_demo.rviz).

Demo video: [gazebo_demo.mp4](./gazebo_demo.mp4)

### Launch the mission demo

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
export TURTLEBOT3_MODEL=burger
export NAV_ODOM_TOPIC=/ekf_odom
export WAYPOINT_NAV_FRAME=relative_start
export WAYPOINT_NAV_WAYPOINTS="0.4,0.0;0.1,0.4"

./ros2_nodes/launch/run_gazebo_mission_demo.sh
```

The mission wrapper uses `WAYPOINT_NAV_FRAME=relative_start` by default, so the demo waypoints above are interpreted as offsets from the first odom pose observed by `waypoint_navigator_node`. Its default mission is a verified two-waypoint route, `(0.4, 0.0) -> (0.1, 0.4)`. `navigation_demo.launch.py` still exposes `spawn_x` / `spawn_y` and forwards the upstream TurtleBot3 world defaults (`x=-2.0`, `y=-0.5`) for reproducibility.

The mission wrapper reuses [navigation_demo.launch.py](../ros2_nodes/launch/navigation_demo.launch.py) and enables `waypoint_navigator_node` with:

- `enable_ekf_localizer:=true`
- `raw_odom_topic:=/ekf_odom`
- `enable_rviz:=true` by default in `run_gazebo_mission_demo.sh` (override with `ENABLE_RVIZ=false`)
- `nav_odom_topic:=/ekf_odom`
- `nav_global_frame:=odom`
- `dwa_goal_threshold:=0.3`
- `waypoint_frame:=relative_start`
- `WAYPOINT_NAV_WAYPOINTS`: semicolon-delimited 2D mission
- `WAYPOINT_NAV_LOOP`: `true` or `false`
- `WAYPOINT_NAV_GOAL_TOLERANCE`: waypoint completion radius

If you want the corrected SLAM frame in the mission demo:

```bash
export ENABLE_SLAM_CORRECTED_FRAME=true
./ros2_nodes/launch/run_gazebo_mission_demo.sh
```

That changes the mission stack to:

- `nav_odom_topic:=/slam_odom`
- `nav_global_frame:=map`
- `enable_slam_map_odom_tf:=true`
- `base_tf_odom_topic:=/ekf_odom`

`waypoint_navigator_node` also watches for stalled progress on the active waypoint. When odom does not move by at least `WAYPOINT_NAV_STUCK_PROGRESS_DISTANCE` within `WAYPOINT_NAV_STUCK_TIMEOUT`, it transitions into a simple recovery sequence: `cancel -> settle -> rotate -> backoff -> reissue goal`.

For observability during the mission demo:

- `/mission_status` reports the current mission state, active waypoint, and recovery phase
- `/mission_markers` visualizes the resolved route, active goal, and a text status overlay in RViz
- `/slam_diagnostics` summarizes ICP health, `blend_alpha`, `gate_reason`, and applied SLAM correction per scan
- `/slam_ground_truth_status` reports raw-vs-corrected odom error against Gazebo ground truth in corrected mode
- `odom_tf_broadcaster.py` republishes `base_tf_odom_topic` as dynamic TF from the raw odom frame to the robot base frame
- by default `/map`, `/planned_path`, `/goal_pose`, and `/mission_markers` all use the same honest global frame, `odom`
- with `ENABLE_SLAM_CORRECTED_FRAME=true`, `/map`, `/planned_path`, `/goal_pose`, and `/mission_markers` switch to `map`, while [map_odom_tf_broadcaster.py](../ros2_nodes/launch/map_odom_tf_broadcaster.py) supplies dynamic `map -> odom`
- `navigation_demo.rviz` therefore uses `odom` as its fixed frame by default

Example looping square:

```bash
export WAYPOINT_NAV_FRAME=relative_start
export WAYPOINT_NAV_WAYPOINTS="0.4,0.0;0.0,0.4;0.4,0.0"
export WAYPOINT_NAV_LOOP=true
./ros2_nodes/launch/run_gazebo_mission_demo.sh
```

### Run the launch smoke test

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=89
export TURTLEBOT3_MODEL=burger
export ENABLE_RVIZ=false
export ENABLE_GAZEBO_GUI=false

./ros2_nodes/launch/run_navigation_smoke_test.sh
```

The smoke script wraps [run_gazebo_mission_demo.sh](../ros2_nodes/launch/run_gazebo_mission_demo.sh) and verifies:

- `waypoint_navigator_node` exposes `/mission_status`
- `/map`, `/planned_path`, and `/mission_markers` share the selected nav odom frame id
- typed `ros2 topic echo /mission_markers visualization_msgs/msg/MarkerArray --once` succeeds
- `tf2_echo odom base_footprint` resolves the dynamic TF mirrored from the selected nav odom topic
- the mission finishes with `mission complete`, `cleared active navigation goal`, `planned path cleared`, and `published stop command after path clear`

The script defaults to `WAYPOINT_NAV_FRAME=relative_start` and the verified two-waypoint route `(0.4, 0.0) -> (0.1, 0.4)`, but it respects the same mission tuning environment variables as `run_gazebo_mission_demo.sh`.

To run the smoke in corrected mode:

```bash
export ENABLE_SLAM_CORRECTED_FRAME=true
./ros2_nodes/launch/run_navigation_smoke_test.sh
```

In corrected mode, the script additionally verifies `tf2_echo map odom`.
When `ENABLE_SLAM_GROUND_TRUTH_MONITOR=true` as well, it also checks that `/slam_ground_truth_status` reaches `status=ok` and includes `slam_xy_error=`.

To verify the corrected-frame ICP gate without Gazebo variance, run the synthetic acceptance smoke:

```bash
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=88 ./ros2_nodes/launch/run_slam_icp_acceptance_test.sh
```

That starts `slam_node` alone, feeds deterministic synthetic odom plus `/scan`, and waits for `/synthetic_slam_diagnostics` to report `status=icp_ok`, `gate_reason=accepted`, and `blend_applied=true`. This is a controlled positive test for clean scan-to-scan matches; it does not replace the Gazebo ground-truth revaluation below.

### Synthetic scan fallback (headless / rootless)

If the host cannot run Gazebo's GPU lidar stack, set `ENABLE_SYNTHETIC_SCAN=true` when launching the full mission demo:

```bash
ENABLE_SYNTHETIC_SCAN=true ./ros2_nodes/launch/run_gazebo_mission_demo.sh
```

The launch file then spawns a TurtleBot3 model with the lidar sensor stripped from its SDF and starts [synthetic_scan_publisher.py](../ros2_nodes/launch/synthetic_scan_publisher.py), which derives a deterministic `/scan` from Gazebo ground-truth pose (against an approximation of the `turtlebot3_world` obstacles) and stamps it with `/clock`. The real `spawn_turtlebot3` path is disabled in this mode. Treat this as a headless smoke fallback; real lidar/Gazebo runs remain the higher-fidelity validation path.

To **re-evaluate** corrected-frame accuracy across several pre-defined waypoint missions, run the matrix script. It starts a fresh Gazebo + navigation stack per scenario and writes one metrics row per scenario to CSV and JSONL.

```bash
source /opt/ros/jazzy/setup.bash
./ros2_nodes/launch/run_navigation_revaluation_matrix.sh
```

By default, generated reports are ignored by git and written under:

```text
reports/slam_revaluation/navigation_revaluation_<UTC timestamp>.csv
reports/slam_revaluation/navigation_revaluation_<UTC timestamp>.jsonl
reports/slam_revaluation/navigation_revaluation_<UTC timestamp>.summary.md
reports/slam_revaluation/navigation_revaluation_<UTC timestamp>_logs/
```

Each row records the scenario, exit code, mission completion flag, waypoint string, last ground-truth metrics (`raw_xy_error`, `slam_xy_error`, RMSE/max fields, `improvement_xy`, `slam_better_xy`), and last SLAM ICP diagnostics (`icp_error_mean`, `icp_error_p90`, `icp_inlier_ratio_5cm`, `icp_relative_error_reduction`, `blend_alpha`, `gate_reason`, plus status/gate counts observed in the captured smoke output). The Markdown summary embeds `scripts/summarize_slam_revaluation.py` output, and the per-run logs preserve the raw smoke output used to derive each row.

Useful overrides:

```bash
ROS_DOMAIN_ID_BASE=210 \
SLAM_REVALUATION_REPORT_DIR=/tmp/rust_robotics_slam_reports \
./ros2_nodes/launch/run_navigation_revaluation_matrix.sh
```

To test whether corrected SLAM can recover from intentionally degraded odom input, enable the biased odom profile set:

```bash
SLAM_REVALUATION_ODOM_PROFILE_SET=biased \
./ros2_nodes/launch/run_navigation_revaluation_matrix.sh
```

That keeps `/ekf_odom` as the raw baseline used by `/slam_ground_truth_status`, but feeds `slam_node` through `/slam_input_odom` for biased profiles. The bundled odom profiles are:

- `raw_realistic`: raw EKF odom as SLAM input
- `odom_xy_scale_1pct`: `ENABLE_SLAM_INPUT_ODOM_BIAS=true SLAM_INPUT_ODOM_XY_SCALE=1.01`
- `odom_xy_scale_3pct`: `ENABLE_SLAM_INPUT_ODOM_BIAS=true SLAM_INPUT_ODOM_XY_SCALE=1.03`
- `odom_yaw_drift_1deg_per_m`: `ENABLE_SLAM_INPUT_ODOM_BIAS=true SLAM_INPUT_ODOM_YAW_BIAS_PER_METER=0.017453292519943295`
- `odom_yaw_drift_3deg_per_m`: `ENABLE_SLAM_INPUT_ODOM_BIAS=true SLAM_INPUT_ODOM_YAW_BIAS_PER_METER=0.05235987755982988`
- `odom_turn_yaw_scale_3pct`: `ENABLE_SLAM_INPUT_ODOM_BIAS=true SLAM_INPUT_ODOM_YAW_SCALE=1.03`

To run a small ICP tuning sweep, enable the `tuning` profile set:

```bash
SLAM_REVALUATION_PROFILE_SET=tuning \
./ros2_nodes/launch/run_navigation_revaluation_matrix.sh
```

That runs each scenario with these profiles:

- `default`: built-in ICP gating defaults
- `low_alpha`: `SLAM_ICP_BLEND_ALPHA=0.10`
- `strict_error`: `SLAM_ICP_REJECT_ERROR=0.011`
- `strict_low_alpha`: `SLAM_ICP_BLEND_ALPHA=0.10 SLAM_ICP_REJECT_ERROR=0.011`

Report rows include `profile`, `profile_description`, and `profile_env`, so tuning runs can be grouped by scenario or by ICP profile.
When odom profiles are enabled, rows also include `odom_profile`, `odom_profile_description`, and `odom_profile_env`.

To summarize a report after a run:

```bash
python3 scripts/summarize_slam_revaluation.py \
  reports/slam_revaluation/navigation_revaluation_<UTC timestamp>.csv
```

The summary prints odom/profile-level mission completion counts, `slam_better_xy` counts, average/min/max `improvement_xy`, scenario winners, and aggregate ICP gate/status counts. It can also read older reports that do not have odom/profile columns; those rows are treated as `odom_profile=raw_realistic` and `profile=default`.

Edit the `SCENARIOS=(...)` list in that script to add routes; very long or four-plus-hop missions may time out the smoke waiter in simulation. Treat this report as measurement data first. Do not turn `improvement_xy` into a hard CI threshold until the scenario variance is understood.

### Send a goal

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 0.5, y: 0.0}, orientation: {w: 1.0}}}"
```

### Expected data flow

1. `slam_node` receives `/scan` and `/odom`, then publishes `/map`.
2. `ekf_localizer_node` converts `/odom` into `/ekf_odom` and `/ekf_pose`.
3. `waypoint_navigator_node` publishes the current mission waypoint on `/goal_pose`.
4. `path_planner_node` rebuilds A* from `/map` and publishes `/planned_path`.
5. `dwa_planner_node` follows `/planned_path` while using `/ekf_odom` for state and publishes `/cmd_vel`.
6. If waypoint progress stalls, `waypoint_navigator_node` clears the active goal, publishes a short recovery maneuver on `/cmd_vel`, and then republishes the same waypoint.
7. TurtleBot3 moves toward the requested goal in Gazebo.

### Verify topic wiring

```bash
ros2 topic list
ros2 topic echo /scan --once
ros2 topic echo /odom --once
ros2 topic echo /ekf_odom --once
ros2 topic echo /map --once
ros2 topic echo /planned_path --qos-durability transient_local --once
ros2 topic echo /mission_status --once
ros2 topic echo /cmd_vel geometry_msgs/msg/Twist --once
```

## Parameters

### `path_planner_node`

- `robot_radius` (default `0.4`): obstacle inflation radius \[m\]
- `map_occupancy_threshold` (compiled default `60`): occupied-cell threshold in the SLAM-produced `OccupancyGrid`
- `map_frame_id` (default `"map"`): output path frame

### `dwa_planner_node`

- `DWA_GOAL_THRESHOLD` (default `0.3`): terminal tolerance \[m\]
- `DWA_ROBOT_RADIUS` (default `0.35`): collision radius \[m\]
- `look_ahead_points` (default `10`): target index offset on global path
- `predict_time`, `dt`, `max_speed`, `max_yaw_rate`: standard DWA tuning terms

### `slam_node`

- `map_resolution` (default `0.2`): occupancy-grid cell size \[m\]
- `map_width` (default `300`): number of cells in x
- `map_height` (default `300`): number of cells in y
- `occupied_log_odds` / `free_log_odds`: Bayesian update weights
- `icp_max_iterations` (from algorithm defaults): ICP optimization limit
- `SLAM_INPUT_ODOM_TOPIC` (default `"/odom"`): odom source used for scan integration and ICP correction
- `SLAM_OUTPUT_POSE_TOPIC` (default `"/slam_pose"`): corrected pose output topic
- `SLAM_OUTPUT_ODOM_TOPIC` (default `"/slam_odom"`): corrected odom output topic
- `SLAM_USE_CORRECTED_FRAME` (default `false`): whether to integrate `/map` and outputs in `SLAM_CORRECTED_FRAME_ID`
- `SLAM_CORRECTED_FRAME_ID` (default `"map"`): corrected global frame name used by `/map`, `/slam_pose`, and `/slam_odom`
- `SLAM_ICP_POINT_STRIDE` (default `1`): use every N-th laser hit for scan-to-scan ICP only (occupancy map still uses the full scan). Values `2`–`16` thin out points to reduce noise and CPU; if the subsampled count would fall below four points, the node falls back to full resolution for that frame.
- **ICP blend gating** (corrected mode only; unset uses built-in defaults): `SLAM_ICP_BLEND_ALPHA`, `SLAM_ICP_FULL_WEIGHT_ERROR`, `SLAM_ICP_REJECT_ERROR`, `SLAM_ICP_FULL_WEIGHT_ITERATIONS`, `SLAM_ICP_REJECT_ITERATIONS`, `SLAM_ICP_FULL_WEIGHT_TRANSLATION_CORRECTION`, `SLAM_ICP_MAX_TRANSLATION_CORRECTION`, `SLAM_ICP_FULL_WEIGHT_YAW_CORRECTION`, `SLAM_ICP_MAX_YAW_CORRECTION`, `SLAM_ICP_FULL_WEIGHT_TRANSLATION_MOTION`, `SLAM_ICP_FULL_WEIGHT_YAW_MOTION`. **`SLAM_ICP_FULL_WEIGHT_ERROR` and `SLAM_ICP_REJECT_ERROR` apply to mean nearest-neighbor ICP error** \[m/point\] (not the legacy sum over all points). The built-in mean-error window is full weight at `0.007` and reject at `0.011`; on startup with corrected mode, `slam_node` logs all resolved numeric values.
- **Tuning note (Gazebo TurtleBot3 burger smoke, 2026-04):** Headless `run_navigation_revaluation_matrix.sh` with `SLAM_REVALUATION_PROFILE_SET=tuning` showed the previous `SLAM_ICP_REJECT_ERROR=0.014` default allowed small attenuated corrections that made corrected SLAM about 4-10 mm worse than raw EKF odom in the bundled scenarios. Tightening the reject threshold to `0.011` made the tested scenarios raw-equivalent by rejecting those weak matches. Loosening the **mean-error** gate far above defaults often increased `slam_xy_error` relative to raw odom—noisy ICP matches were being rejected for a reason. `SLAM_ICP_POINT_STRIDE=2` in the same scenario also tended to worsen `improvement_xy` versus stride `1`. Use small steps and compare `slam_ground_truth_status` (`improvement_xy`, `slam_better_xy`) across several runs before changing shipped defaults.
- **Biased odom note (Gazebo TurtleBot3 burger smoke, 2026-04):** `SLAM_REVALUATION_ODOM_PROFILE_SET=biased` completed 9/9 bundled runs with the current strict ICP gate. The `odom_xy_scale_1pct` profile made corrected SLAM about 1-2 mm worse than raw because ICP was rejected and the biased odom passed through. The `odom_yaw_drift_1deg_per_m` profile stayed raw-equivalent overall and improved `long_two_legs` by about 2 mm. This confirms the bias harness works, but scan-to-scan ICP still needs a controlled acceptance case before claiming raw-better corrected SLAM.
- **Synthetic acceptance smoke:** `run_slam_icp_acceptance_test.sh` starts only `slam_node`, publishes deterministic synthetic odom plus scan data, and requires `status=icp_ok gate_reason=accepted blend_applied=true` on `/synthetic_slam_diagnostics`. Use it as the positive-control check that clean ICP matches can still pass the strict gate.

### `biased_odom_publisher.py`

This launch helper is for evaluation only. It subscribes to `RAW_ODOM_TOPIC`, anchors the first pose, applies drift to relative motion, and republishes the result to `SLAM_INPUT_ODOM_TOPIC` when `ENABLE_SLAM_INPUT_ODOM_BIAS=true`. The ground-truth monitor still compares raw `/ekf_odom` against `/slam_odom`, so the raw baseline remains honest while only SLAM's odom input is degraded.

- `ENABLE_SLAM_INPUT_ODOM_BIAS` (default `false`): start the biased odom helper
- `SLAM_INPUT_ODOM_TOPIC` (default `RAW_ODOM_TOPIC`, or `/slam_input_odom` when bias is enabled): topic consumed by `slam_node`
- `BIASED_SLAM_ODOM_TOPIC` (default `/slam_input_odom`): default biased output topic used by the wrappers
- `SLAM_INPUT_ODOM_XY_SCALE` (default `1.0`): scale relative x/y motion from the initial odom anchor
- `SLAM_INPUT_ODOM_YAW_SCALE` (default `1.0`): scale relative yaw from the initial odom anchor
- `SLAM_INPUT_ODOM_YAW_BIAS_RAD` (default `0.0`): constant yaw offset applied to relative motion
- `SLAM_INPUT_ODOM_YAW_BIAS_PER_METER` (default `0.0`): yaw drift added per meter of relative travel

### `ekf_localizer_node`

- `EKF_INPUT_ODOM_TOPIC` (default `"/odom"`): raw odom input topic
- `EKF_OUTPUT_ODOM_TOPIC` (default `"/ekf_odom"`): filtered odom output topic
- `EKF_OUTPUT_POSE_TOPIC` (default `"/ekf_pose"`): filtered pose output topic

### `waypoint_navigator_node`

- `RUST_NAV_ODOM_TOPIC` (default `"/odom"` unless launch overrides it): mission odom input topic
- `WAYPOINT_NAV_WAYPOINTS` (default `"0.5,0.0;0.5,0.5;0.0,0.5"`): mission waypoints interpreted in the frame selected by `WAYPOINT_NAV_FRAME`
- `WAYPOINT_NAV_FRAME` (default `"map"`): `map` for absolute goals, `relative_start` for offsets from the initial odom pose
- `WAYPOINT_NAV_GOAL_TOLERANCE` (default `0.35`): distance threshold for waypoint completion \[m\]
- `WAYPOINT_NAV_LOOP` (default `false`): restart the mission after the last waypoint
- `WAYPOINT_NAV_STUCK_TIMEOUT` (default `6.0`): no-progress timeout before recovery begins \[s\]
- `WAYPOINT_NAV_STUCK_PROGRESS_DISTANCE` (default `0.05`): minimum odom motion that resets the stuck timer \[m\]
- `WAYPOINT_NAV_MAX_RECOVERY_ATTEMPTS` (default `2`): recovery retries allowed per waypoint before the mission fails
- `WAYPOINT_NAV_RECOVERY_SETTLE_SECONDS` (default `0.5`): stop-and-settle time after sending `navigation_cancel` \[s\]
- `WAYPOINT_NAV_RECOVERY_ROTATE_SECONDS` (default `1.4`): in-place rotation duration \[s\]
- `WAYPOINT_NAV_RECOVERY_BACKOFF_SECONDS` (default `0.9`): reverse-motion duration \[s\]
- `WAYPOINT_NAV_RECOVERY_ROTATE_SPEED` (default `0.7`): angular velocity during the rotate phase \[rad/s\]
- `WAYPOINT_NAV_RECOVERY_BACKOFF_SPEED` (default `0.08`): reverse linear speed magnitude during the backoff phase \[m/s\]

## Troubleshooting

- `run_gazebo_demo.sh` reports missing binaries:
  - Rebuild all ROS2 nodes in release mode. The launch flow intentionally uses `target/release` only.
- Topics appear to come from unrelated robots or old simulations:
  - Set a dedicated `ROS_DOMAIN_ID` before launch, for example `export ROS_DOMAIN_ID=42`.
- `path_planner_node` logs `planner is not ready yet; waiting for /map`:
  - Confirm `slam_node` is running and `/map` is being published.
- `path_planner_node` logs `robot pose from /odom is not available yet`:
  - Confirm the selected odom topic is publishing (`/odom` or `/ekf_odom` depending on launch mode).
- `A* failed for start=... goal=...`:
  - The goal may be outside the current map bounds or inside an occupied cell.
- No robot motion despite `/planned_path`:
  - Check `/cmd_vel` output from `dwa_planner_node` and verify TurtleBot3 Gazebo is subscribed to `/cmd_vel`.
- `ekf_localizer_node` is running but `/ekf_odom` stays silent:
  - Confirm raw `/odom` exists and that `EKF_INPUT_ODOM_TOPIC` matches it.
- Mission demo does not advance to the next waypoint:
  - Check the selected mission odom topic and confirm the robot is entering `WAYPOINT_NAV_GOAL_TOLERANCE` around the active waypoint.
- Mission demo repeatedly logs recovery attempts:
  - Lower `WAYPOINT_NAV_STUCK_TIMEOUT` only if odom is stable enough; otherwise increase it or reduce `WAYPOINT_NAV_STUCK_PROGRESS_DISTANCE` so slow-but-valid motion is not classified as stuck.
- RViz shows `/map` but not the robot or path:
  - Confirm `/map`, `/planned_path`, and the selected nav odom topic share the same frame id and that RViz is using the `odom` fixed frame from [navigation_demo.rviz](../ros2_nodes/launch/navigation_demo.rviz). If you explicitly enabled `PUBLISH_MAP_ODOM_TF=true`, also confirm the alias transform is present.
