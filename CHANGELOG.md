# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- `robot_check.py`: looks over a robot with ROS 2 before it navigates, with Nav2 too, and says what is wrong and
  what to do: topics, types, clocks, frames, and after a little drive the mounting of the laser and the odometry.
- `robot_check.py --bag`: looks over a ROS 2 bag instead of a robot. `scripts/recorded_robots` tries it on public
  records of three real robots.
- `navigator.launch.py`: a robot without a map in one command, with values for TurtleBot 3 and 4.
- `navigator_node`: `NAVIGATOR_MAP`, one file that is made on the first day and used from then on;
  `NAVIGATOR_CMD_STAMPED` for bases that take `TwistStamped`; the place of the laser from `/tf_static`. **Without
  a transform and without `NAVIGATOR_LASER_*` it now stands still**, instead of taking the laser to be in the middle.
- `locator_node` and `locator.launch.py`: in place of AMCL and SLAM Toolbox under Nav2. Makes the map while the robot is
  driven, and finds the robot on it without being told where it is.
- `rust_robotics_manipulation::mobile`: an arm on a base that moves, planned together (`RobotModel::on_moving_base`),
  and `open`, which opens doors, flaps and drawers.
- `rust_robotics_manipulation::find`: finds boxes, buttons, handles and panels of known size in the points of a depth
  camera. `headless_dog_errand` and the Fetch tab look for button, door and box with it; the box can be moved.
  `still_there` tells from a later picture whether something is gone.
- `rust_robotics_core::routine`: steps that are done one after the other, with what each needs and gives. If something
  goes wrong, a `Routine` tries another way or goes back to the step that gives what is missing, and says what it tried
  if it gives up. Without `std` too. `headless_arm_retry` shows it with an arm at a table.
- `routine.py`: the same for ROS 2, from a file, with Nav2, MoveIt (`move_arm`) or any other action or service. Nothing to
  build. `go_to` takes a `frame`, such as the box, and `routine_mobile_example.yaml` is for an arm on wheels.
- `navigator_node` takes goals by Nav2's action `NavigateToPose` as well, so that `nav2_simple_commander`, `routine.py` and other
  clients of Nav2 work with it. A drive that fails says why in `error_msg`.
- `navigator_node`: Nav2's actions `NavigateThroughPoses` and `FollowWaypoints`, and answers for `waitUntilNav2Active()`, so that
  programs made with `nav2_simple_commander` run as they are (all nine that come with it). `locator_node` answers for AMCL.
- `navigator_node`: Nav2's actions `ComputePathToPose`, `ComputePathThroughPoses`, `SmoothPath`, `FollowPath`, `BackUp`, `DriveOnHeading`
  and `Spin`.
- `navigation::orders`: the same for programs in Rust. `Navigator::way` tells the way without driving, or why there is none;
  `follow_path` drives along a path, `make_movement` a little back, on or round, and `smoothed` rounds the corners of a path.
  They are recorded and replayed like goals; earlier versions cannot read a recording that has one.
- `navigation::by_hand`, and `AssistedTeleop` in `navigator_node`: somebody steers, and the robot does not run into things, says what
  holds it back, and stops if nothing comes from the stick any more. `scripts/parity/teleop_bench.py` compares it with Nav2.
- `Navigator::unreachable` tells which of several goals cannot be reached, and why, before the robot sets off, and
  `NoWay::for_good` whether that is so by the map or only for now. `Navigator::end_of_way` only tells whether there is a way, quickly.
- `navigator_node` looks at all goals, poses and waypoints so before it sets off, and refuses or leaves out those that cannot be
  reached (`NAVIGATOR_UNREACHABLE`). `scripts/parity/round_bench.py` compares it with Nav2.
- `why_stopped.py`, for those who keep Nav2: runs next to it, sends the robot nothing, and says why it does not get on while that
  is happening: scans, clocks, pose, map, base, goal, way, collision monitor, and a controller that sticks where the path turns back. Nothing to build.
- `why_failed.py`, for those who keep MoveIt: runs next to it, moves nothing, and says why a motion could not be planned or done: names,
  limits, contacts, reach, units, constraints, what is in the way, straight paths, controllers. Also of goals that MoveIt calls reached
  and that are not. Nothing to build. `scripts/parity/arm_stranded.py` compares it with what MoveIt says.
- `round_check.py`, for those who keep Nav2: asks its planner for the ways to all places before the robot sets off, and says which
  cannot be reached and why. Nothing to build; also for programs with `nav2_simple_commander`, and `routine.py --look-ahead`.
- `Navigator::without_map`: somebody can steer, and the robot can back up, turn and go straight, by odometry and laser alone.
  `navigator_node` does so while there is no map, its place on that is not known, or it explores, and then goes on exploring.
- `EvasiveMonitor::clearance` and `allows`; `Nav2Params::teleop_topic`.
- `RecoveryMotion::done`: how much of it is done.
- `Nav2Params`: `waypoint_pause` and `stop_on_failure`.
- In `headless_dog_errand` and the Fetch tab the robot helps itself: it picks up what it dropped, looks again for a box
  that was moved, frees a door that got stuck, and takes the stairs if the lift does not come. Buttons in the tab, and
  `moves@83`, `drops@100`, `sticks@0` or `no-lift@0` for the example, make these things happen.
- `rust_robotics_planning::walker::Walker`: where a robot on two, four, six or any other number of legs puts its feet,
  on stairs too.
- `rust_robotics_planning::storeys::route`: between storeys on foot or by lift, whichever is sooner.
- `SurfaceMap` finds the steps of stairs, for a `max_step` of 6 cm and more, and `SurfaceMap::foothold` a place for a foot.
- `headless_stairs`, and `headless_dog_errand`: a robot on legs with an arm rides a lift, opens a door, takes a box and
  brings it down the stairs.
- Playground: the **Fetch** tab goes through that errand in the browser and shows what the robot sees (cameras,
  distances, lidar), plans (ways, footholds, the hand) and does (speeds asked for and done, feet, joints).
- `Explorer::going_on`: goes on with an earlier map, whoever made it. Finds the robot on it, adds what was not seen yet,
  takes away what is gone and draws what is new, in the same coordinates. `locator_node` does it with
  `NAVIGATOR_NEW_MAP` (`new_map:=` in the launch file) and leaves the earlier file as it is.
- `LidarGraphSlam::know_pose` and `move_by`: poses of nodes that are known from something else than the scans.
- `scripts/parity/go_on_bench.py`: that next to SLAM Toolbox, in offices whose furniture was moved.
- `rust_robotics::navigation::locate::Locator`: finds a robot on a map from its scans, follows it, and notices when it
  was carried away.
- `scripts/parity/locate_bench.py`: Nav2 with AMCL or SLAM Toolbox, or with `locator_node`, in the same buildings.
- `Explorer::set_sensor`.
- `Explorer::look_on`: makes a map while someone else drives.
- `scripts/recorded_robots/slam.py`: maps and positions from public records of three real robots, next to SLAM Toolbox
  and AMCL.
- `OccupancyGrid::insert_beams`: like `insert_ranges`, with the angle that each beam really had.
- `explore_bench`: our explorer next to SLAM Toolbox, Nav2 and explore_lite in the same simulated offices.
- `rust_robotics_planning::surface_map::SurfaceMap`: finds the ground that a wheeled
  robot can drive on in the points of a 3D map, storeys and bridges included, and
  plans over it.
- `rust_robotics::navigation::terrain::TerrainNavigator`: drives over ramps, below and
  across bridges and between storeys with a 3D sensor. In simulation only so far.
- `SurfaceMap::why_not` and `TerrainNavigator::explain`: why there is no way over the
  ground, with the place, what is there and the limit that would do.
- `rust_robotics_core::point_cloud_file`: reads the points of PCD (ascii, binary and
  compressed), PLY, LAS and text files.
- `SurfaceConfig::scatter` and `SurfaceMap::scatter`: ground whose points scatter by some
  centimetres, as in maps made while driving, is smoothed instead of falling into steps.
  That is measured and done where it is needed, or everywhere by as much as you say.
- `SurfaceMap::faults`, and in `TerrainNavigator::explain`: whether a rough or patchy map is
  the reason that there is no way, and what helps, tried. `SurfaceMap::with_config` also
  makes larger cells.
- `ObstacleLayer`: rays that come in along a wall no longer wipe it out. In front of a long wall
  that the map does not show, the robot could go to and fro for ever; now it gives up and says why.
- `navigation::terrain::record`: `TerrainRecorder` writes a drive in 3D down, and
  `TerrainReplay` does the same again, bit for bit. `replay_drive` and Your 3D Map show it.
- `SurfaceMap::save` and `SurfaceMap::load`; `TerrainNavigator::on` drives on such a map.
- `SurfaceMap::resolution_for`: the size of cells that suits a map.
- `scripts/recorded_maps`: drives in maps that were recorded in a building and in streets.
- `navigation::explore::Explorer`: drives through a place that there is no map of, with
  odometry and laser scans, until everything was seen, and makes the map.
  `MapFile::write` writes it as `map_server` reads it.
- `navigation::memory::SpatialMemory`: remembers from one drive to the next where things
  were and which ways were shut. With `Navigator::set_doubts` the robot takes another way
  where that is expected to be quicker.
- `navigator_node` explores without a map (`NAVIGATOR_EXPLORE`), drives on a map without another
  localizer (`NAVIGATOR_LOCALIZE`) and remembers things and shut ways (`NAVIGATOR_MEMORY`).
- `Navigator::take_correction` and `Recorder::take_correction`: how far the scans say that the
  pose is off, for a robot that has only odometry.
- Playground: Explore. A robot maps a building, and finds the cup in it.
- Playground: Your 3D Map. Drop a file with points: where a robot can drive in it, the way
  between two places, and what is in it where there is none.

### Changed
- `Navigator` gives up sooner if something stands at the goal: after one wait of 5 s, where it also turned and went back for 14 s
  in all, and at once if the map is in the way. Someone seen to walk there gets as much time as before.
- Maps are drawn faster, and with fewer holes between the beams: mapping a long drive takes about a third less time.

### Fixed
- Your Arm in the browser kept the old contents when a corrected file with the same name was dropped again.
- Playground on a phone: in five labs (exploration, belief update, DWA, loop closure, RRT*) the lines above the buttons grew
  and shrank during a replay, and the buttons moved by up to 58 points, so that a tap on Pause could hit End. They stay put.
- `Locator` and `locator_node`: a robot that was carried to a place that looks a little like the one where it was taken to
  be went on in the wrong place for good, in 68 of 200 simulated tries, now in none. After many scans that do not fit it
  now says `Unsure` until others have made up for them.
- `core::routine::Routine` and `routine.py` went to and fro between two steps until all tries were used up. If no way of
  the step before helps, they now go back further.
- `routine.py` could leave the robot driving if Ctrl-C came at a bad moment. It now stops it however it ends.
- `navigator_node` left the robot driving if it was stopped with Ctrl-C on the way: the last command never went out. Whoever sent the goal is
  told that the drive is over, also if it had not begun.
- `Navigator`: near a table or a wall the robot could stop some 20 cm before the goal and turn to and fro for up to
  10 s. It now goes straight there.
- `navigator_node` and `locator_node` ended with an error if Ctrl-C came in the middle of a step.
- `LqrRrtStar`: a node ended short of where it was steered to, so that about 1 in 1,500 plans did not get to the goal.
- Time parameterization failed ("stalled") on motions shorter than its step, such as a turn of 0.05 degrees.
- Time parameterization could give a motion that lasts for days, or run out of memory, when the last segment of a path is
  much shorter than the others.
- `Explorer` put walls in the middle of the sector of a beam, up to 9 cm beside their place at 10 m, and wiped
  out thin things such as legs of chairs that lay between two beams. Seen on records of real robots.
- `LidarGraphSlam` and `ScanToMapMatcher` no longer match one side of a wall with the other, which bent
  maps by up to the thickness of the wall.
- `CollisionMonitor::limit_escape`: a robot that touched something and was told to go on, as when it retraced its
  way, crept into it by about 1 cm a second. Now it stops.
- `Navigator`: when it went back without knowing the way it had come, as just after a new start, it did not mind
  what was beside it and could touch a corner.
- `ScanToMapMatcher`, and with it `LidarGraphSlam` and `Explorer`: in a doorway, where little is in view, a few bad
  points could move the pose along the wall by up to 0.5 m.
- `Navigator` with `align_to_map`: scans were drawn to the far side of thick walls, and along corridors by
  whatever little was seen at their ends.
- `LidarGraphSlam` rejects a nearby loop that corrects more than can have drifted over the way.

## [0.4.0] - 2026-12-29

Navigation and arm planning that take over the jobs of Nav2 and MoveIt 2, compared
with both on the same problems, and that say why something failed. See
[docs/nav2_parity.md](docs/nav2_parity.md) and
[docs/moveit_parity.md](docs/moveit_parity.md). Nothing was tried on a real robot.

New crate: `rust_robotics_manipulation`, which is also the feature `manipulation` of
`rust_robotics`, on by default.

### Breaking
Found by `cargo semver-checks` against 0.3.0:
- `rust_robotics_optimization`: `LinearSolver` has the new variant
  `BlockSparseCholesky`. A `match` without `_` needs an arm for it.
- `rust_robotics_slam`: `LidarGraphSlamConfig` has the new fields
  `loop_drift_rate`, `loop_yaw_drift_rate`, `loop_wide_radius`,
  `loop_wide_min_score`, `loop_wide_max_mean_residual` and `loop_wide_agreement`.
  Where all fields are written out, add `..Default::default()`.

### Changed
- `PoseGraphConfig` defaults to the new `LinearSolver::BlockSparseCholesky`
  instead of a dense solve: the same results, and graph SLAM on the Intel log
  takes 17 s instead of about half an hour.
- `LidarGraphSlam` also finds loops that drift has moved out of reach of the
  local search (`loop_drift_rate`, on by default; 0 turns it off). The ACES
  log's error drops from 0.55 m to 0.047 m.
- A\*, Greedy Best-First, BFS and DFS grid planners keep their closed set in a
  grid bitmap instead of a hash map: the same paths, 1.4–2.5x faster (A\* on
  the 100x100 speed-comparison map: 2.78 ms → 1.54 ms).
- Theta\*, Lazy Theta\*, Enhanced Lazy Theta\* and Bidirectional A\* keep their
  closed sets and g-values in dense per-cell arrays instead of hash maps: the
  same paths, 1.7–2.7x faster for Theta\*, Lazy Theta\* and Bidirectional A\*
  on 200x200 / 400x400 random maps (Enhanced Lazy Theta\*, dominated by
  line-of-sight checks, about 1.1x).
- JPS, Fringe Search, IDA\* and LPA\* do the same: the same paths, 1.3–3.3x
  faster (Fringe Search on a 400x400 random map: 690 ms → 210 ms). ARA\* and
  Bidirectional BFS are unchanged: they iterate their hash maps, so their
  tie-breaking depends on hash order and cannot be compared before and after.
- `calc_spline_course` no longer clones the spline three times per sample
  (about 12x faster).

### Fixed
- `rust_robotics_nearest_neighbor` 0.1.1, which `rust_robotics_slam` uses: building
  the KD-tree never ended and took all memory when points shared a coordinate, such
  as three points at a right angle.
- The playground's PRM uses its seed (`PRMPlanner::with_rng`), so its test no longer fails now and then.
- The ROS 2 demo no longer downloads the ground and the sun from fuel.gazebosim.org at each start, so it also starts when that is down.

### Added
- `explain` and `PlanRecord` also take motions that have to keep a constraint, such as
  a cup carried upright (`ExplainConfig::constraints`): which constraint does not hold and
  by how much, and changes that were tried, such as the tilt that would do. The Plan
  Replay tab has two of them. `ConstrainedRrtConnect` says in its errors what is wrong.
- `explain` copes with several things wrong at once, such as a goal in contact behind a wall:
  a problem for each, whose first fixes together give a path, and `Fix::Together` where only several changes help.
- `Navigator::explain` does so too: a sensor, clock or pose that is wrong no longer hides
  that the goal is blocked or the way too narrow, nor a blocked goal that the way is.
- `Task::explain` goes back to another suggestion if the first one leads nowhere at a later
  step, tries two changes at once for a grasp that nothing else helps (`Change::Together`),
  and prefers suggestions that also work with other random numbers.
- `Navigator::set_zones`: places to keep out of and to go slowly in, from corners, masks or the
  parameter files made for Nav2's keepout and speed filters (`Zones::from_nav2`). They count for
  routes, driving, recordings and `explain`, which tells which zone shuts the way.
  `navigator_node` reads them from `NAVIGATOR_ZONES`, and Drive Replay shows them.
- `Navigator` drives robots that are not round (`NavigatorConfig::footprint`, also from Nav2's
  `footprint` text with `Footprint::from_nav2`): it plans with their heading, turns where there is
  room, backs out of dead ends and into bays. `explain` tells when a corner touches something, the heading
  at the goal does not fit or there is no room to turn, with what helps. `navigator_node` takes
  `NAVIGATOR_FOOTPRINT`, and Drive Replay shows the outline.
- `Nav2Params` (`rust_robotics::navigation::nav2`) reads the `nav2_params.yaml` of a robot into a
  `NavigatorConfig`, and tells what it took, what works differently, what is not used and which names look
  misspelt. The command `rr-nav` prints that and drives a simulated robot with it; `navigator_node`
  takes `NAVIGATOR_NAV2_PARAMS`. The new tab Your Robot does it in the browser, with a file dropped on it.
- `rr-nav --check` and `navigation::nav2::check::Check` tell those who stay with Nav2 what is wrong with their
  `nav2_params.yaml`: settings that keep it from starting, those that it ignores without a word, with the
  right name, and those without effect. [`actions/check-nav2`](actions/check-nav2/README.md) does so on
  GitHub and marks the lines. The names were asked of Nav2 1.3.14; `--parameters` takes those of another.
  `rr-nav --fix OUT.yaml` and `Check::correct` write the file with what is beyond doubt corrected, comments kept.
  Your Robot in the browser shows all this for a dropped file and saves the corrected one.
- `rr-nav --check` and `Check::advice` also name settings that Nav2 takes and that make trouble on the way, each with what was
  measured and a better value; `--tune OUT.yaml` and `Check::take_advice` write these. Also in Your Robot and the action.
- `rr-arm --check` and `moveit_check::Check::advice` name settings that MoveIt takes and that make trouble once the arm moves, such as
  a planner that looks for collisions so seldom that it steps over the boards of a shelf; `--tune FOLDER` and `Config::take_advice`
  write better ones. Also in Your Arm and the action. `scripts/parity/arm_settings_bench.py` plans with MoveIt to measure them.
- `scripts/parity/settings_bench.py`: drives with Nav2 whose parameters differ in one thing.
- All this for Nav2 of ROS 2 Humble, Jazzy, Kilted and Lyrical (`--nav2`, `Known::of`), and what is different before
  one changes over: `rr-nav --upgrade-from jazzy --nav2 lyrical`, `Check::upgrade`, also in the browser and
  as inputs of the action.
- The same for behavior trees of Nav2: `rr-nav tree.xml` and `Check` find nodes, ports, values and variables that Nav2
  of a version refuses or ignores, correct what is beyond doubt, and with `--upgrade-from` (`Check::correct_from`) write
  down what a tree needs to do as before. Your Robot takes a dropped tree, and the action finds those in a repository.
- Both together: `rr-nav nav2_params.yaml tree.xml --check`, `--with` and `Known::with_parameters` find planners, controllers,
  checkers, smoothers and behaviors that a tree asks for and the parameters do not list, and parameters
  that lack what the trees of Nav2 itself need.
- `rr-arm --check` and `moveit_check::Config` look at `kinematics.yaml`, `joint_limits.yaml`, `ompl_planning.yaml`,
  `moveit_controllers.yaml` and `ros2_controllers.yaml` for those who stay with MoveIt: settings that keep it from starting or moving, those that nothing
  reads, and files that do not go together. `--fix FOLDER` and `Config::correct` write them with what is beyond doubt corrected. The
  Your Arm tab and [`actions/check-moveit`](actions/check-moveit/README.md) do so too.
- All this for MoveIt of ROS 2 Humble, Jazzy, Kilted and Lyrical (`--ros`, `Config::distro`), and what is different before one changes over:
  `rr-arm my_moveit_config --ros lyrical --upgrade-from humble`, `Config::upgrade` and `Config::correct_from`, also in the browser and as inputs of the action.
- `rr-nav` and `rr-arm` as programs for Linux (x86_64 and ARM), Mac and Windows that need no Rust, made and tried out by the workflow `Binaries`.
  The actions take them from the release of their version instead of building them, if the sources are the same. `--version` says which one it is.
- `HeadingMask` and `OrientedPlanner`: where a robot fits with which heading, and paths by that.
- `CollisionMonitor::with_outline`, `EvasiveMonitor::with_outline`, `DiffDriveMppi::set_outline` and
  `set_backward`, `CostGrid::with_headings`.
- `MapFile` reads the maps of ROS's `map_server`, PGM and PNG.
- `DiffDriveMppi::set_speed_limit`.
- `rr-arm --upright DEG` keeps the tool from tilting on the way, and `--from` also takes a
  place.
- The Your Arm tab keeps the tool upright as well, and starts from any place.
- `ConstrainedRrtConnect::plan_to_pose` finds goals for arms with fewer than six joints
  (`IkConfig::position_only`), whose inverse kinematics leaves open how the tool is turned.
- [`actions/check-moveit`](actions/check-moveit/README.md), a GitHub Action that
  checks the MoveIt configurations of a repository without ROS and marks the lines
  that are wrong, and `rr-arm --check` and `--strict` for other CI.
- `rr-arm --fix-srdf FOLDER`, `ArmSetup::overlooked` and `MoveItFiles::without`, and a
  button under Your Arm: finds the links anywhere on a robot that an SRDF calls
  `Never` and that do touch, and writes its files, xacro as well, without those
  lines, so that MoveIt checks them. See
  [docs/moveit_parity.md](docs/moveit_parity.md#an-srdf-that-misses-collisions).
- Settings made for MoveIt: `rr-arm`, `ArmSetup::from_moveit` and Your Arm in the
  playground take over the groups, named poses, ignored pairs of links and joint
  limits of a `*_moveit_config`, and say which of the pairs that it calls `Never`
  do touch. In programs also `moveit::Srdf` and `moveit::Limits`. See
  [docs/moveit_parity.md](docs/moveit_parity.md#settings-made-for-moveit).
- Xacro files without ROS and Python: `rr-arm`, `ArmSetup` and Your Arm in the
  playground read them as they are, and `rr-arm FILE --urdf OUT` only converts.
  It says which values an argument can have. In programs: `xacro::from_file`,
  `xacro::from_files` and `SetupConfig::xacro_arguments`. See
  [docs/moveit_parity.md](docs/moveit_parity.md#xacro-without-ros).
- Your Arm in the playground: drop the folder with a URDF and its meshes on the
  page, or a .zip of it, and `ArmSetup` runs in the browser. It shows the arm,
  what is wrong with the file, and plans to wherever the tool is dragged.
  In programs: `Files` and `ArmSetup::from_files`, which need no disk.
- `rr-arm`, a command that needs nothing but the URDF of an arm: it finds the
  joints, the tool and the meshes, works out which links need no collision check
  and where to start from, says what is wrong with the file, tries random goals
  and plans to a given one. It writes a program to start from, an SRDF and a
  file for Plan Replay. In programs: `ArmSetup`, `find_arms`. See
  [docs/moveit_parity.md](docs/moveit_parity.md#from-a-urdf-to-a-plan).
- COLLADA (`.dae`) meshes in URDF files: `Mesh::from_dae`.
- Reasons for drives that fail: `Navigator::explain` says what is wrong with the
  sensors, the pose, the goal, the way or the base, in numbers and places on the
  map, with changes that open a way. `navigator_node` publishes it. Example
  `headless_navigator_explain`, compared with what Nav2 says in
  [docs/nav2_parity.md](docs/nav2_parity.md#when-a-drive-fails).
- Recordings of drives: `navigation::record::Recorder` writes down all that a
  `Navigator` gets, and `Replay` does the same drive again, bit for bit.
  `NAVIGATOR_RECORD` turns it on in `navigator_node`, and the example
  `replay_drive` goes through a file.
- Drive Replay in the playground: open such a recording in the browser, go back
  and forth in it, and see on the map why the robot did not arrive. Four
  failing drives are built in, with suggestions to try. For viewers:
  `Navigator::last_scan` and `Replay::map`.
- Reasons for arm plans that fail: `explain` says what is wrong in numbers, with
  the names of joints, links and objects, and suggests changes that it has tried.
  The errors of `RrtConnect` for invalid states say what is wrong with them.
  Example `headless_arm_explain`, compared with what MoveIt says in
  [docs/moveit_parity.md](docs/moveit_parity.md).
- Reasons for arm tasks that fail: `Task::explain` says which step fails and what
  stops each way to do it, and suggests changes that it has tried on the whole
  task. `TaskRecord` keeps a task in a file, and Plan Replay in the playground
  shows it, with five failing tasks built in. Example `headless_arm_task_explain`,
  compared with the MoveIt Task Constructor in [docs/moveit_parity.md](docs/moveit_parity.md).
  A `Task` gives up at once on free motions from a state in contact, instead
  of searching for seconds.
- Recordings of arm plans: `PlanRecord` writes robot, scene, start, goal and
  parameters of a plan to a file, with the reasons if it failed, and plans it again, also
  with a suggestion followed. `PlanningScene::held_objects` for viewers.
- Plan Replay in the playground: open such a file in the browser and see in 3D
  how the arm stands, what touches and why there is no path. Seven failing plans
  are built in; suggestions can be tried in all.
- Tasks of any steps for arms: `task::Task` plans lists of moves, straight
  motions, grasps, releases and choices between them, with fingers that open and
  close until they touch (`Gripper`, `PlanningScene::move_others`), and can
  return several plans. `PickPlace` is built on it and solves the same tasks;
  its errors now name the step that failed. Example `headless_arm_task`, compared
  with the MoveIt Task Constructor in
  [docs/moveit_parity.md](docs/moveit_parity.md).
- Arms that follow commands moment by moment: `servo::Servo` takes velocities of
  the joints or the tool, or a pose that may move, and answers with the next
  state for the motors. It takes a step only if the arm can still brake after it
  without touching anything or leaving its limits. Example `headless_arm_servo`,
  compared with MoveIt Servo in [docs/moveit_parity.md](docs/moveit_parity.md).
- `Servo` slides along obstacles and joint limits instead of stopping in front of
  them (`ServoConfig::slide`, on by default, and `ServoStatus::Sliding`), with
  every step checked as before.
- `detour::PoseServo`: a `Servo` for a target pose that notices when it is stuck
  in front of an obstacle, plans a way around in a thread of its own, follows it
  and goes on servoing.
- `ServoConfig::constraints`: what the tool keeps to whatever the command, such as
  not to tilt a cup or to stay in a box, also on the detours of `PoseServo`.
- `Load`: a limit on how much something on the tool may be accelerated, so that it does
  not slip off a tray or spill (`set_load` of `KinematicChain` and `PlanningScene`).
  It holds for all timing of an arm's motions and for `Servo`, up to where that stops,
  and only slows down what has to be slower. Example `headless_arm_load`.
- `DetourConfig::search`: `PoseServo` looks for a quicker way around for a moment once
  it has one.
- Limits on the jerk of arm trajectories: `set_jerk_limits` of `KinematicChain`
  and `PlanningScene`, and `parameterize_smooth`. Accelerations build up
  gradually from rest and back to it, and motions take little longer
  ([docs/moveit_parity.md](docs/moveit_parity.md)). `ChainJoint` has a new field
  `max_jerk`, infinite by default.
- Point clouds as obstacles for arms: `VoxelMap` gathers scans in voxels and
  forgets what later ones see through, `Shape::Voxels` puts them into a
  `PlanningScene`, and `PlanningScene::sort_points` leaves out the arm and known
  objects. Example `headless_arm_point_cloud`, compared with MoveIt's octomap in
  [docs/moveit_parity.md](docs/moveit_parity.md).
- Arms and objects made of triangle meshes: `RobotModel::from_urdf_file` reads
  the STL and OBJ files of a URDF, `Shape::Mesh` is for objects, and hollows
  stay hollow. Links off the planned chain, such as fingers, are carried along
  (`chain_with` sets their joints), and `PlanningScene::allow_from_srdf` takes
  over disabled collisions. Example `headless_arm_meshes`, compared with MoveIt
  on four arms in [docs/moveit_parity.md](docs/moveit_parity.md).
- `RrtConnect::plan_to_pose` searches towards all inverse kinematics solutions
  at once if none can be reached directly, and turns joints the shorter way.
- `max_time` of `RrtConnectConfig` and `ConstrainedRrtConnectConfig` limits the
  time for a plan. Shortcuts end once they gain little, and motions are checked
  from the middle outwards: the slowest plans take about a quarter of the time.
- `PlanningScene` checks the boxes and cylinders of a robot as they are, not as
  capsules around them, so arms get closer to things and solve more tasks.
  Shortcuts of `RrtConnect` keep 1 mm on top of the padding.
- Arm plans take about an eighth of the time (median 0.3–0.4 ms on the MoveIt
  comparison, with the same paths): time parameterization, inverse kinematics
  and collision distances were reworked. `PlanningScene::is_path_valid` checks
  a whole path ([docs/moveit_parity.md](docs/moveit_parity.md)).
- `rust_robotics_manipulation::pick_place`: `PickPlace` plans a whole pick and
  place task over many grasps, and `PlanningScene::attach_object` makes an
  object part of the arm while it is held. Example `headless_pick_and_place`,
  compared with the MoveIt Task Constructor in
  [docs/moveit_parity.md](docs/moveit_parity.md).
- `rust_robotics_manipulation::constrained`: `ConstrainedRrtConnect` plans arm
  motions that keep the tool upright, in an orientation or within a box the whole
  way (`ToolConstraint`), with the example `headless_arm_constraints` and a
  comparison with MoveIt ([docs/moveit_parity.md](docs/moveit_parity.md)).
- `DiffDriveMppiConfig::tight_speed` and `tight_weight`: go slowly and keep off
  walls in tight places. Off by default, also in `Navigator`: in Gazebo they
  did not help.
- `NavigatorConfig::align_to_map` (on by default): `Navigator` lays each scan
  over the map and corrects the localizer's pose with it, so walls no longer
  pass for moving obstacles when that pose is some centimetres off.
  `Navigator::pose` tells the corrected pose. `MovingObstacleTracker` counts a
  turn at a known end of an obstacle's line if it was out of sight before.
- `CommandDelay` learns how late a base acts on its commands, from the commands
  sent and the speeds reported. `Navigator` uses it unless
  `NavigatorConfig::learn_command_delay` is off; `command_delay` is now the
  value it starts from. The robot no longer turns on the spot for long on a
  base that acts late.
- Obstacles that go up and down a line: `MovingObstacleTracker` learns where
  they turn back and predicts it (`MovingObstacle::turns`, `at`), and
  `plan_in_time` (`TimedPlannerConfig`) searches a costmap in space and time
  for where to wait and when to go. `Navigator` waits outside their line until
  the way is clear, and prefers ways around it. The way includes the time
  that turns take, and the robot keeps to the one it has chosen
  ([docs/nav2_parity.md](docs/nav2_parity.md)).
- Large maps: `Navigator` holds only the surroundings of the robot at full
  detail when a map is longer or wider than `NavigatorConfig::map_window`
  (50 m), and used to fail to plan across them. `costmap::PackedMap` keeps
  the rest in packed tiles, `TileFiles` leaves them on disk
  (`Navigator::with_tiles`, `tile_map` example), `TiledLayer` draws those
  under a costmap, and `RouteGraph` finds the way to goals beyond it.
  `LayeredCostmap::with_rolling_slack` moves a rolling window only now and
  then.
- `CostmapPlannerConfig::tight_penalty` and `tight_cost`: an extra cost for
  places that barely fit, off by default.
- `NavigatorConfig::goal_approach` and `turn_accel`: `Navigator` drives on to
  within 0.12 m of the goal and turns to its heading gently. Its defaults
  keep further from obstacles and, with `DiffDriveMppiConfig::calm_az_max`,
  turn less abruptly unless a moving obstacle is near. Drives take longer
  than with the earlier defaults.
- `RouteKeeper::given_up`: where the route just left was blocked.
  `Navigator` avoids a place that has turned it back twice, instead of going
  to and fro before a narrow gap. `DiffDriveMppiConfig::moving_temperature`:
  the temperature while a moving obstacle comes near.
- `DiffDriveMppiConfig::moving_alert`: how near the present plan must come to
  a moving obstacle before the limits and weights for quick reactions apply.
  They used to apply to any moving obstacle up to several metres away.
- `RecoverySequence::next_retrace`: `Navigator` goes back at once when it
  stands with no room to move, instead of trying to turn and waiting first.
  It also no longer creeps over the last half metre to a goal.
- `Movement::Retrace`: go back the way the robot came. The default
  `RecoverySequence` uses it instead of backing up 0.3 m, and `Navigator`
  then plans round the place where it got stuck. `limit_escape` of the
  collision monitors lets a robot that touches something move away from it.
- `ros2_nodes/navigator_node`: `Navigator` as a ROS 2 node, and
  `scripts/parity/gazebo/drive.py`, which drives a simulated TurtleBot3 with
  it or with Nav2.
- `rust_robotics::navigation::Navigator`: map, laser scans and goals in,
  velocity commands out. Costmaps, replanning, MPPI, collision monitor and
  recovery behind one type; see the `headless_navigator` example.
- `control::recovery`: progress checker, spin / wait / straight-drive
  movements that stop in front of obstacles, and the order to try them in.
- `control::velocity_smoother`: speed and acceleration limits, a stop when
  commands cease; its answers match Nav2's velocity smoother. Both modules
  build without `std`.
- `EvasiveMonitor`: a collision monitor that plays moving obstacles forward
  and slows down, stops or drives out of the way, whichever puts contact off
  longest. `DiffDriveMppi::set_pending_commands` plans around commands the
  base has not carried out yet.
- Rust vs C++ vs Python comparison: `scripts/speed_comparison.cpp`,
  `scripts/run_speed_comparison.sh` and `scripts/evaluate_implementations.py`
  (result agreement, peak memory, binary size, build time, memory safety).

## [0.3.0] - 2026-11-24

### Added
- Playground **MPPI** tab: a point-mass robot drives to a goal you drag
  among circular obstacles (click to add or remove) and two moving ones,
  with every sampled rollout of every control step drawn and shaded by its
  path-integral weight, plus the weighted plan. Sliders for samples,
  horizon, temperature λ, and noise σ show how each shapes the sample
  cloud; the status line reports the effective sample count. Share links
  keep the settings and the field (`tab=mppi&samples=&horizon=&lambda=&
  sigma=&moving=&start=&goal=&obstacles=`). Landing page tile; the play
  tiles are now a 3 x 3 grid.
- `MppiController2D::plan_with_samples` / `MppiSampledPlan2D`: one MPPI
  step plus every rollout and its normalized weight (same plan as `plan`).
- Playground Controller Arena: **Draw a course**. Drag a stroke on a
  60 x 30 m canvas; it is resampled every 0.5 m and smoothed, and Pure
  Pursuit, Stanley, and LQR Steer race it ("Your course" in the course
  list). Share links carry the course (`course=x,y;...`, 1.5 m key points)
  and replay exactly the same race.
- Playground **Parking** tab: drag out a goal pose in a parking lot and
  Hybrid A* plans a path with forward and reverse segments that the car
  then drives (reverse in orange). Presets: parallel park, back into a slot,
  turn around; the next plan starts where the car stopped; share links keep
  the car and goal poses (`tab=parking&car=x,y,deg&goal=x,y,deg`).
- `HybridAStarPlanner::with_vehicle` + `VehicleFootprint`: collision checks
  with circles covering a rectangular car (on a grid 5x finer than the
  search grid, so corners do not clip obstacles) instead of one circle at
  the rear axle; `HybridAStarPlanner::with_max_expansions` bounds the search (an
  unreachable goal fails fast), and a start or goal pose in collision is
  rejected up front.
- `reeds_shepp_path::reeds_shepp_paths`: every Reeds-Shepp candidate, not
  just the shortest.
- Playground: the Sampling and Parking tabs plan on the first frame they
  are shown instead of at page load.
- Playground **Sampling Planners** tab: RRT, RRT*, Informed RRT* (with its
  sampling ellipse), and PRM on a field of circular obstacles. Click to add
  or remove obstacles, drag the start and goal, watch the tree (or roadmap)
  grow, and compare all four; the field is saved in share links
  (`tab=sampling&planner=&start=&goal=&obstacles=`). Landing page tile.
- Playground Drive map zoom and pan: mouse wheel or pinch zooms around the
  pointer, dragging (or two fingers) pans while zoomed, and +, -, Fit,
  Follow buttons sit in the map's corner. Zoomed in, the view follows the
  robot until you pan. Taps still set navigation goals and wall drawing
  works at any zoom.
- `scripts/capture_playground_thumbs.sh` (+ `scripts/web_smoke/capture_thumbs.mjs`):
  rebuilds the playground and recaptures the landing-page screenshots in
  `docs/assets/playground/`.
- `rust_robotics_slam::dynamic_filter::DynamicPointFilter`: a short-term
  free-space grid that flags LiDAR points landing where recent scans saw free
  space (people walking by), so they stay out of scan matching and the map;
  `OccupancyGrid::log_odds`, and `insert_ranges` skips NaN beams. Playground
  Drive mode uses it by default ("Ignore moving objects", `ignore_moving=` in
  share links): pillar hall with 6 people, worst SLAM error over 6 seeds
  1.18 m → 0.37 m (0.18 m without people).
- CI `web-smoke` job: builds the playground with trunk like Pages does and
  loads every tab (and a phone viewport) in headless Chromium via
  `scripts/web_smoke`, failing on any page error or Rust panic.
- `rust_robotics_slam::frontier_exploration`: frontier clusters on an
  `OccupancyGrid`, wavefront reachability with clearance,
  `next_frontier_goal` (distance vs. cluster size, skips cells near failed
  goals) and `is_frontier_near`.
- `OccupancyGrid::insert_ranges`: integrates a raw 360° range scan, clearing
  free space along beams without a return and filling the angular gaps
  between beams with free-only sub-rays.
- `LidarMcl::scan_match_candidates` (correlative scan matching over the whole
  map: coarse lattice × headings on a wide likelihood field, local
  refinement, distinct candidates) and `LidarMcl::candidates`; candidates seed
  global localization and recovery particles, refreshed in the background a
  slice of the map per update.
- `LidarGraphSlam::background_step` / `background_pending`: with
  `deferred_optimization`, loop verification (registration and the ambiguity
  re-registrations) is queued too and done a small step per call.
- `pose_graph_optimization::optimize_pose_graph_warm` and
  `SolverSummary::final_damping`: continue a Levenberg-Marquardt solve that
  was cut into short calls without restarting its damping.
- `scan_to_map::beam_angle` is public.
- Playground Drive LiDAR SLAM: **Explore (frontiers)** maps the world
  autonomously; **moving people** (0-8, `people=` in share links) that only the
  LiDAR sees, avoided by DWA whenever the Pure Pursuit arc would hit
  something; goals in unexplored space plan, and goals on a wall snap to free
  space; a phone layout (compact header, scrolling content, stacked sliders).
- `rust_robotics_slam::lidar_occupancy`: log-odds `OccupancyGrid` built from
  LiDAR scans at known poses (Bresenham ray tracing), cell / point occupancy
  queries, occupied-cell export for planners, and a chamfer distance field.
- `rust_robotics_slam::lidar_mcl`: `LidarMcl`, Monte Carlo localization on an
  `OccupancyGrid` with a likelihood-field LiDAR model, an odometry motion
  model, weights that accumulate until the effective sample size halves
  (low-variance resampling), global initialization that scores 10× as many
  poses against the first scan, and augmented-MCL / sensor-resetting / a
  small constant injection whose particles are the best of several
  free-space draws — global localization and kidnapped-robot recovery are
  tested.
- `LidarGraphSlamConfig::deferred_optimization` with
  `LidarGraphSlam::optimize_step` / `optimization_pending`: interactive
  callers spread a loop-closure re-optimization over frames.
- Playground **Drive LiDAR SLAM**: an occupancy-grid overlay built from the
  SLAM map; click the map to send the robot to a goal (A\* on the grid, Pure
  Pursuit on the SLAM estimate, periodic replanning while the map grows);
  **Kidnap robot** freezes the map, teleports the robot, and localizes it with
  `LidarMcl` (particles, truth vs estimate, "Kidnap again", "Spread
  particles"); an on-screen joystick for touch screens; re-optimization is
  deferred over frames so loop closures no longer stall a frame.
- `DijkstraPlanner` / `DijkstraConfig` (`rust_robotics_planning::dijkstra`): a
  world-coordinate Dijkstra implementing `PathPlanner` (A\* grid with a zero
  heuristic); `RRTStar` implements `PathPlanner` (and derives `Clone`, `Debug`);
  `Path2D` derives `PartialEq`.
- Tier 1 contract tests driving the planners as `Box<dyn PathPlanner>`, the
  path trackers as `Box<dyn PathTracker>`, and DWA through its inherent API
  (see `docs/api_traits.md`).
- Playground **Pushing** tab: interactive pusher-slider with face-switching
  MPPI (`rust_robotics_control::pusher_slider`) — drag/turn the goal, add
  obstacles, tune pusher friction, presets, contact-mode coloring, and share
  links (`tab=pushing&goal_x=…&mu=…&obstacles=…`).
- `rust_robotics_slam::carmen`: CARMEN log reader (`FLASER`, `ROBOTLASER1`)
  and `FLASER` writer; `rust_robotics_slam::slam_benchmark`: relations parser /
  writer and the Kümmerle et al. relative-pose metric. The
  `carmen_lidar_slam` example runs LiDAR graph SLAM on a log (real or a
  generated 180° front-laser log, CI-gated), scores odometry / scan-to-map /
  graph SLAM against relations, and can write a PNG map.
- `scan_to_map::ray_cast_ranges_fov` for limited field-of-view lasers.
- Perceptual-aliasing guard: `LidarGraphSlamConfig::loop_ambiguity_check`
  (default on) re-registers accepted loop matches from shifted seeds and
  rejects ambiguous ones; `LidarGraphSlam::ambiguous_loop_rejections`.
  `lidar_loop_scenario` gains `CorridorLayout::Periodic`, `start_offset`,
  `aliased_corridor_config`, and ground-truth `is_wrong_loop`. The
  `headless_lidar_aliasing` example (CI-gated) shows 12 false closures and a
  1.81 m node RMSE without the check vs none and 0.032 m with it.
- Playground: aliased-corridor scenarios in the loop-closure replay (false
  loop edges in yellow) and an **Aliased corridor** world plus a "Reject
  ambiguous loops" toggle in Drive LiDAR SLAM.
- `rust_robotics_slam::lidar_loop_scenario`: the deterministic corridor-loop
  scenario (walls, centerline, biased odometry, noisy LiDAR) with per-step
  recording, shared by the headless example, the gallery GIF, and the
  playground.
- Playground SLAM tab **LiDAR Loop Closure** mode: timeline over the corridor
  loop, jump to the first closure, toggle the map between front-end and
  loop-closed poses, shareable links (`algorithm=loop&frontend_map=…`).
- Playground SLAM tab **Drive LiDAR SLAM** mode: drive the corridor loop with
  the arrow keys or auto-drive while `LidarGraphSlam` runs live (block-sparse
  PCG back end), with odometry scale-error / yaw-drift / range-noise sliders,
  wall collisions, and share links (`algorithm=drive&odom_scale=…&auto=…`).
- Drive LiDAR SLAM course editing: world presets (corridor loop, pillar hall,
  empty box), drag-to-draw walls snapped to 0.1 m (undo / clear, up to 64),
  and share links that carry the world (`world=hall&walls=x1,y1,x2,y2;…`).
- Gallery GIF `media/gallery/lidar_loop_closure.gif`
  (`render_gif_lidar_loop_closure`).
- `rust_robotics_slam::lidar_graph_slam`: `LidarGraphSlam` adds pose-graph
  loop closure on top of scan-to-map odometry — distance-spaced nodes,
  coarse-to-fine scan-to-submap loop verification with inlier/residual/
  correction gates, innovation-gated re-optimization, and degeneracy-aware
  odometry edges whose uncertainty grows along directions the front end
  cannot observe. The `headless_lidar_loop_closure` example (CI-gated) cuts
  node RMSE on a 98 m corridor loop from 0.30 m to 0.012 m.
- Scan-to-map degeneracy handling: `ScanToMapConfig::degeneracy_ratio`
  discards Gauss-Newton steps along unobservable translation directions, and
  registrations expose their Hessian (`ScanRegistration::hessian`,
  `translational_observability`). `register_point_to_line` and
  `scan_points_with_normals` are public for one-shot registration.
- `rust_robotics_slam::scan_to_map`: scan-to-map 2D LiDAR odometry with a
  bounded keyframe submap in the corrected world frame, odometry-seeded
  point-to-line Gauss-Newton, distance-gated correspondences, and
  correction/residual gates. A seeded scan-to-scan preset shares the same API.
  The `headless_scan_to_map` example compares raw odometry, scan-to-scan, and
  scan-to-map on a deterministic biased-odometry run and is gated in CI.
- `no_std` support for `rust_robotics_control` Tier 1 controllers (PID, Pure
  Pursuit, Stanley, LQR Steer); the remaining controllers stay behind `std`.
- `rust_robotics_embedded_demo`: EKF + Pure Pursuit / PID closed loop on an
  emulated STM32F405 under QEMU, gated by the `embedded-demo` CI job.
- `meta_control`: deterministic controller switching over Pure Pursuit /
  Stanley / LQR Steer under the shared Controller Arena engine.
- Benchmark regression gate (`scripts/check_benchmark_gate.sh`, `BENCHMARKS.md`)
  over 11 deterministic benchmark examples.
- Playground onboarding and recent-experiment history.
- A streaming EuRoC visual frontend with Shi-Tomasi detection, pyramidal
  Lucas-Kanade tracking, forward/backward checks, IMU-seeded triangulation,
  protected sidecar output, and a PNG CLI.
- MathematicalRobotics-compatible IMU extrinsic/lever-arm transforms,
  navigation-state and bias factor families, EuRoC `imu0` `T_BS` ingestion,
  and visual-pose-constrained state/bias refinement in the VIO pipeline.

### Changed
- One angle-wrapping function, `rust_robotics_core::normalize_angle`,
  replaces 30 private copies (`normalize_angle`, `wrap_angle`, `pi_2_pi`)
  across planning, control, SLAM, the playground, and examples. It returns
  the same values for ordinary angles; the loop-based copies hung on an
  infinite angle. Public paths such as `mpc::normalize_angle` re-export it.
- Stanley, LQR Steer, LQR Speed+Steer, and Rear Wheel Feedback share one
  cubic spline course builder instead of four copies.
- Playground on phones (narrow layout): buttons, chips, checkboxes and
  slider handles are finger-sized (36 px tall, more spacing), including
  the Drive map's zoom buttons; Localization's hint mentions touch.
- Hybrid A* analytic expansion takes the cheapest collision-free
  Reeds-Shepp candidate, counting `switch_back_cost` per gear change (it
  used to take the shortest candidate if it was free and give up
  otherwise). Parking presets: back-in 5 -> 1 gear changes, parallel 4 -> 2.
- Lighter web playground: the WASM that Pages serves goes from 3.47 MB
  (1.61 MB gzipped) to 2.79 MB (1.12 MB gzipped). Most of it is fonts: the
  web build embeds only Ubuntu-Light and egui's icon font instead of all
  four egui default fonts (NotoEmoji and Hack were nearly unused); a test
  checks the two cover every symbol in the UI. Trunk also builds with a new
  `wasm-release` cargo profile (LTO, one codegen unit, `panic = "abort"`).
  The page keeps a spinner until the app is actually running (it used to
  vanish on page load, leaving a blank screen while the WASM downloaded)
  and says so if WebGL is unavailable. Pushing's status says "sliding
  up/down" instead of arrows.
- Playground UX: one dark theme, controls in a resizable side panel (below
  the scene on phones), scenes that fill the window, a compact status line
  under each scene, legends, and long explanations folded into "How it
  works". SLAM opens in live Drive mode; replays share a play/pause +
  timeline bar and advance at a fixed rate regardless of frame rate; the
  Controller Arena reruns as soon as a setting changes. Grid Planners: drag
  to paint or erase walls (solid even on fast drags), drag start/goal
  directly, no edit-mode toggle. Localization: hold the pointer on the map
  to drive there, or let it tour the landmarks (on by default).
- GitHub Pages landing page simplified: short hero with a playground
  screenshot, six "Play in your browser" tiles that open each demo, and a
  compact gallery (12 cards, filter chips, "Show all").
- `OccupancyGrid` updates each cell at most once per scan with a hit winning
  over a miss (grazing beams no longer erase walls), and one miss now marks
  a cell free (`free_threshold` −0.6 → −0.3).
- `LidarMcl`: the estimate is the heaviest particle mode (the spread is still
  over all particles); continuously injected probes start from a small prior
  weight and use scan-matching candidates only while another place explains
  the scan clearly better than the refined estimate; only occupied cells
  penalize a particle.
- `LidarGraphSlamConfig::deferred_optimization` now also defers loop
  detection (drive it with `background_step`); `update` then reports no loop
  closures itself.
- Playground Drive mode frame time (native release, three laps): worst frame
  163 ms (before deferral) → 18 ms, five frames over 16 ms; MCL mode worst
  frame 9 ms. Navigation plans with the live scan near the robot added to the
  map's obstacles and replans once before a stalled goal fails.
- `AStarConfig::heuristic_weight` accepts `0.0` (uniform-cost search).
- Grid-planner obstacle inflation (`GridMap`, used by A\*, Dijkstra, JPS,
  Theta\*, …) stamps each obstacle's neighborhood instead of testing every cell
  against every obstacle: same map, O(obstacles × r²) instead of
  O(cells × obstacles).
- The playground header wraps on narrow screens, and the web canvas disables
  browser touch panning so map and joystick drags work on phones.
- Dev/test builds compile `rust_robotics_slam` and `rust_robotics_optimization`
  with `opt-level = 2`; the SLAM headless examples run 20–50× faster in CI
  (e.g. `headless_lidar_loop_closure` 21 s → 0.6 s) with identical output.

### Removed
- `GridPathPlanner`, `SamplingBasedPlanner`, and `TrajectoryTracker` from
  `rust_robotics_core::traits`: never implemented, and their roles are covered
  by `PathPlanner`, `PathTracker`, and `Controller` (see `docs/api_traits.md`).

### Fixed
- Spline courses of the path-tracking controllers: a repeated waypoint gave
  a zero-length spline interval and NaN everywhere; repeats are now
  dropped.
- LQR Steer: the nearest-point search had no memory and could jump to
  another leg of a hairpin or crossing course; it now walks forward from
  the previous nearest point, like Pure Pursuit and Stanley.
- FastSLAM 1.0: a landmark's first sighting set its position but kept the
  1000·I prior covariance, so every later sighting re-initialized it and
  the EKF update and particle weighting never ran (FastSLAM degenerated to
  dead reckoning). The first sighting now sets Σ = H⁻¹ R H⁻ᵀ.
- ICP (`icp_matching`): the accumulated transform composed steps in the
  wrong order (`H_prev · H_step`), so the returned translation was wrong
  whenever the steps rotated; a step that increased the error was undone
  in the transform but not in the points the diagnostics (median, p90,
  inlier ratio) were measured on, and still reported `converged`; and the
  SVD step could return a reflection (det = -1). All fixed; the docs now say
  the input is 2×N.
- EKF-SLAM with known correspondences: a first-seen landmark got only the
  observation noise as covariance and no correlation with the robot. It now
  uses the same initialization as the unknown-association path,
  `P_ll = G_r P_rr G_rᵀ + G_z R G_zᵀ` with cross terms `G_r P_r·`.
- Scan-to-map `register_point_to_line`: when the iteration cap stopped the
  descent, the correspondences, residual, and Hessian (which callers and
  loop closure gate on) described the pose before the last step; they are
  now measured at the returned pose.
- LiDAR MCL: `initialize_global` / `initialize_at` kept the previous
  "another place explains the scan better" verdict, which could keep
  injecting candidate particles into a freshly seeded filter.
- `OccupancyGrid::insert_ranges` with an infinite `max_range` looped
  (practically) forever; rays are now bounded by the grid's diagonal.
- `LidarGraphSlam` with `loop_min_node_gap: 0` panicked on the first node;
  a gap below 1 is treated as 1.
- Stanley: the steering angle was not limited, so beyond ±90° of heading
  error tan(δ) flipped sign and the vehicle turned away from the path; it
  is now kept within ±84°.
- Pure Pursuit: near the end, a target closer than the look-ahead distance
  still steered for the full look-ahead, so the vehicle circled the goal;
  the nearest-point search jumped to whatever part of a loop or crossing
  course was closest. It now walks forward along the path (new
  `Path2D::nearest_point_index_forward`), as Stanley does too.
- LQR Steer panicked on an empty path (and in `planning` when waypoints
  were closer than `ds`).
- Controller Arena: a run that passed the end more than the goal tolerance
  away drove on until `max_steps`; it now also ends when crossing the line
  through the goal within 5 m of it.
- DWA: a colliding arc's cost (f64::MAX) was scaled by the obstacle gain, so
  with a gain below 1 a colliding arc could win, and when every arc
  collided the fastest one was returned. Colliding arcs are now skipped; an
  all-colliding window stops with cost f64::MAX.
- Particle filter: each update replaced the weights instead of multiplying
  the new likelihood into them, so evidence was lost whenever resampling
  was skipped; resampling is now truly systematic (one offset, one pass)
  and never falls back to particle 0 when the weights sum just below 1.
- EKF: the motion Jacobian was evaluated at the predicted state instead of
  the prior estimate.
- Pusher-slider `two_contact_twist`: when the slider pulls away from one
  pusher, the other alone now drives it (with that contact separated)
  instead of nothing moving.
- JPS planned at a resolution other than 1 m compared path length (meters)
  with search cost (cells), so every query was flagged as an invalid jump
  path and re-planned with A*.
- Dijkstra (`dijkstra_plan`) returned no path when start and goal are the
  same cell.
- Informed RRT*: start equal to goal (or a best path rounding below the
  start-goal distance) produced NaN samples that entered the tree; a
  rewire did not lower its descendants' costs, so later parent choices
  used stale costs.
- PRM: a robot radius of 0 hung the roadmap build; obstacles on one line,
  or none, panicked in sampling; a radius no sample can satisfy looped
  forever; `get_edges` dropped one-way roadmap links, so drawn paths could
  leave the start along an edge that was not shown.
- RRT and RRT* checked only the sample points of an edge, not the segments
  between them, so an edge could cross a thin obstacle.
- Hybrid A*: the direction (+1 forward / -1 reverse) of the final
  Reeds-Shepp segment's points was guessed from the sign of the yaw change,
  so reversing segments were often marked forward; it now uses the
  Reeds-Shepp path's own directions.
- Reeds-Shepp: one candidate with a segment too short to sample discarded
  every candidate (no path at all, which also disabled Hybrid A*'s
  analytic expansion near the goal); now only that candidate is skipped.
  Zero-length segments no longer add a sample marked as reverse.
- The web playground crashed on load: it timed planner and filter runs with
  `std::time::Instant`, which panics on `wasm32-unknown-unknown`; it now uses
  `web-time`. Found by running the WASM build in headless Chromium.
- `PathTracker` impls of Pure Pursuit, Stanley, LQR Steer, LQR Speed-Steer, and
  Rear Wheel Feedback ignored a new path with the same number of points as the
  old one; they now compare path contents.
- Rear Wheel Feedback dropped its lateral-error term whenever the heading error
  was exactly zero (`sin(θe)/θe` evaluated as 0), so a parallel offset was never
  corrected; small-signal denominators also lost their sign.
- `RobustIcp2D::estimate` applied the current transform twice and mixed a
  right-perturbation Jacobian with a left-composed update; non-identity seeds
  did not converge and identity-seeded results were off by up to ~0.2 m.

## [0.2.0] - 2026-07-31

### Added
- **`no_std` localization stack.** `rust_robotics_core` and
  `rust_robotics_localization` build without the standard library (`alloc`
  only), so the EKF / Iterated EKF / UKF / Cubature KF / Square-Root UKF /
  Information Filter / Complementary Filter / Histogram Filter / Adaptive Filter
  cross-compile to bare-metal targets (e.g. `thumbv7em-none-eabihf`). Math is
  routed through `libm`; verified on every commit by the `embedded-check` CI
  job. Sampling-based localizers (PF, MCL, EnKF) stay behind the default `std`
  feature because they need an entropy source.
- **Animated GIF gallery rendered in pure Rust** (`gif` feature) — every gallery
  animation is regenerated by the library with no gnuplot/system dependency via
  `./scripts/generate_gallery_gifs.sh`.
- crates.io publish readiness: docs.rs metadata on all first-release crates, CI
  `package-check` and `wasm-check` jobs, and `.cargo/config.toml` wasm RUSTFLAGS.
- `rust_robotics_playground`: native egui grid-planner demo (A\*, Dijkstra, JPS,
  Theta\*) with click-to-edit obstacles, draggable start/goal, and compare-all
  timing table — first slice of the Phase 2 WASM playground.
- WASM playground deploy: Trunk builds to GitHub Pages at `/playground/` with
  gallery links (**Run in browser**).
- Playground **Localization** tab: arrow-key unicycle driving with Particle
  Filter (120 particles) and EKF tabs, noise slider, trails, and steps/sec.
- Playground **SLAM** tab: canned trajectory replay with timeline scrubber for
  EKF-SLAM, FastSLAM 1.0, and ICP scan matching (landmarks, particles, aligned scans).
- Playground **ADMM Formation** tab: receding-horizon consensus ADMM with four
  agents, stiff vs smoothed overlay, noise slider, and jerk/tracking metrics.
- Reproducible playground links: the selected tab is shareable, and grid-planner
  links preserve the planner, start/goal cells, and complete obstacle map.
- Guarded release workflow for dependency-ordered workspace publishing,
  crates.io propagation checks, tagging, and GitHub Release creation.
- Reusable Lie-group/factor-graph stack inspired by MathematicalRobotics:
  stable SO(2)/SE(2)/SO(3)/SE(3), robust Gauss-Newton/Levenberg-Marquardt,
  g2o pose graphs, bias-aware IMU preintegration, bundle adjustment, and
  point-to-line/point-to-plane ICP.
- Block-sparse PCG and bundle-adjustment Schur-complement linear solvers, with
  analytic SE(3), IMU, and reprojection Jacobians validated against finite
  differences.
- Reproducible factor-graph integration/scaling examples plus pure-Rust SVG/GIF
  gallery assets.
- EuRoC MAV and KITTI odometry loaders, optional pre-extracted EuRoC feature
  sidecars, and an IMU preintegration → Schur BA → block-sparse SE(3) replay.
- Golden-value regression tests against MathematicalRobotics commit
  `79600010f0c86179905a6960e5fce2bb7cc85d77`.
- Convergent 1k/5k/10k pose benchmarks and precomputed block-Jacobi PCG
  preconditioners.

### Fixed
- `RRTPlanner::planning()` now records the search tree so `get_tree()` exposes
  the explored edges (previously returned an empty tree).

## [0.1.0] - 2026-03-23

### Added
- Cargo workspace with 8 domain crates:
  - `rust_robotics_core` — shared types, traits, error handling
  - `rust_robotics_planning` — path planning algorithms (A\*, JPS, Theta\*, RRT, DWA, etc.)
  - `rust_robotics_localization` — EKF, UKF, Particle Filter, Histogram Filter
  - `rust_robotics_control` — path tracking, LQR, MPC, behavior tree, state machine
  - `rust_robotics_mapping` — NDT, Gaussian Grid, Ray Casting
  - `rust_robotics_slam` — EKF-SLAM, FastSLAM, Graph SLAM, ICP
  - `rust_robotics_viz` — Visualizer with gnuplot backend
  - `rust_robotics` — umbrella crate with feature-gated re-exports
- **Dubins Path** planner (6 path types: LSL, RSR, LSR, RSL, RLR, LRL)
- Top-level re-exports for planning (19 types), control (9), localization (7), mapping (3), slam (2)
- Unified planner APIs: `plan_from()` for RRT\*/Informed RRT\*, `plan_with_obstacles()` for Potential Field
- `#[must_use]` on core types (Point2D, Point3D, Pose2D, State2D, ControlInput, GridNode)
- Headless examples (grid planners, localizers, navigation loop)
- Criterion benchmarks for A\* vs JPS vs Theta\*
- Proptest property-based tests for EKF/UKF/PF non-divergence
- 230 unit tests across all crates
- CI pipeline: build, test, clippy (-D warnings), rustdoc (-D warnings), fmt, cargo-deny, cargo-tarpaulin coverage, cargo-semver-checks (PRs)
- GitHub Pages with showcase gallery and API docs
- README badges (CI, codecov, docs)
- CLAUDE.md with build/test/feature documentation
- `deny.toml` for dependency auditing
- Workspace dependency versions for crates.io publish readiness

### Fixed
- Clippy warnings (identical if blocks in ICP, collapsible else-if in JPS)
- Rustdoc warnings (escaped `[m]`/`[rad]` in doc comments, bare URLs)
- Broken README example commands (30 removed, 5 updated with `--features`)
- Showcase `--bin` commands updated to `--example`

### Removed
- Unused `plotlib` dependency from `rust_robotics_viz`
