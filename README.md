# RustRobotics

[![CI](https://github.com/rsasaki0109/rust_robotics/actions/workflows/ci.yml/badge.svg)](https://github.com/rsasaki0109/rust_robotics/actions/workflows/ci.yml)
[![codecov](https://codecov.io/gh/rsasaki0109/rust_robotics/branch/main/graph/badge.svg)](https://codecov.io/gh/rsasaki0109/rust_robotics)
[![crates.io](https://img.shields.io/crates/v/rust_robotics.svg)](https://crates.io/crates/rust_robotics)
[![docs.rs](https://docs.rs/rust_robotics/badge.svg)](https://docs.rs/rust_robotics)
[![Docs](https://img.shields.io/badge/docs-GitHub%20Pages-blue)](https://rsasaki0109.github.io/rust_robotics/)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)

Navigation and arm planning in Rust that say why they failed, and what would help.
No ROS needed, but works with it. Plus localization, SLAM, control and many more algorithms
to try in your browser.

<p align="center">
  <a href="https://rsasaki0109.github.io/rust_robotics/playground/?tab=fetch"><img src="docs/assets/intro.webp" width="900" alt="A simulated building of two storeys. A robot on four legs with an arm presses the button of a lift, rides up, opens a door, takes a box off a table, carries it down the stairs and puts it on a bench. Small displays show what its lidar sees, its plan, its speeds and its steps."></a>
</p>

<p align="center">
  <a href="https://rsasaki0109.github.io/rust_robotics/playground/"><b>Open the playground</b></a>
  ·
  <a href="#quick-start"><b>Run locally</b></a>
  ·
  <a href="#algorithm-gallery"><b>Algorithm gallery</b></a>
  ·
  <a href="https://docs.rs/rust_robotics"><b>API docs</b></a>
</p>

## What hurts with Nav2 and MoveIt 2, and what you get here

| What hurts | Here | Measured |
|---|---|---|
| "Planning failed", and nothing else | [The reason, with changes that were already tried](#when-it-fails-it-says-why) | Reason named for 160 of 160 spoiled arm plans, MoveIt 56 ([more](docs/moveit_parity.md#when-a-plan-fails)) |
| The robot does not arrive, and the log does not say why | The same for drives: sensors, clocks, pose, map, base. [`why_stopped.py`](docs/ros2_integration.md#why-the-robot-does-not-get-on-under-nav2) says it for the Nav2 that you have, while it happens | Next to Nav2: fault named in 40 of 40 drives, Nav2's log 12 ([more](docs/nav2_parity.md#next-to-nav2-as-it-is)) |
| Two things are wrong, and you find them one by one | Both at once, if the robot has met both | Both named: 27 of 40 drives, Nav2 2; 82 of 82 arm tasks, MoveIt 13 (more for [drives](docs/nav2_parity.md#when-two-things-are-wrong-at-once), [tasks](docs/moveit_parity.md#when-a-task-fails)) |
| It happened once on the robot and never again | [One file replays the drive](docs/nav2_parity.md#the-same-drive-again), without robot, simulator or ROS | Two recorded drives gave the same commands bit for bit; [in 3D](docs/nav2_parity.md#the-same-drive-in-3d-again) too |
| Moving off Nav2 means setting up the robot again | [`rr-nav nav2_params.yaml`](docs/nav2_parity.md#with-the-parameters-of-nav2) takes its shape, limits and tolerances over, and lists what it does not | All 35 parameter files of 9 published packages read, 140 of 140 simulated drives with them arrived |
| And writing all programs for it again | [They run as they are](docs/nav2_parity.md#programs-made-for-nav2): one goal, several, waypoints, planning alone, a given path, backing up, driving by hand, `waitUntilNav2Active()` | All 9 programs that come with `nav2_simple_commander`, as fast as with Nav2 |
| One of the waypoints cannot be reached, and you hear it at the end of the round | [Before the robot sets off](docs/nav2_parity.md#places-that-cannot-be-reached): which, why, and it goes to the others or stays, as you like. [`round_check.py`](docs/ros2_integration.md#which-places-can-be-reached-before-the-robot-sets-off) does it for the Nav2 that you have | Said after 0.1 to 0.2 s, or 0.4 to 1.6 s on top of Nav2; Nav2 alone 104 to 133 s (place closed or off the map) |
| Somebody drives by hand, and the robot sticks to a wall or goes on when the radio fails | [Turns away from the wall, stops without the stick, lets people pass](docs/nav2_parity.md#driven-by-hand), and says what holds it back; without a map too | 9 of 9 careless drives went well, Nav2 0 |
| Nav2 ignores a misspelt setting and says nothing | [`rr-nav nav2_params.yaml --check`](docs/nav2_parity.md#staying-with-nav2-is-the-file-right) names the line and the right spelling, `--fix` corrects the file, and [so does this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=nav2) | Each of 35 published files had such a setting, and 15 kept a server of Nav2 1.3.14 from starting; corrected, they start, but for 2 plugins that we did not have |
| The file is right, and the robot still stands around, drives backwards or never gets fast | `--check` also names [settings that make trouble on the way](docs/nav2_parity.md#settings-that-make-trouble-on-the-way), with what we measured and a better value; `--tune` writes them | In a building not used to find them: 89 s became 54 s with `vx_max: 1.0`, 0 of 3 goals became 3. Nav2's own file has two of them, and 15 of 35 published ones at least one |
| A newer ROS 2, and Nav2 does not start with the old file | `rr-nav nav2_params.yaml --upgrade-from jazzy --nav2 lyrical` [shows what is different](docs/nav2_parity.md#another-version-and-before-you-change-over), `--fix` corrects it; Humble to Lyrical | From Jazzy to Lyrical, 30 servers with 16 of those files no longer started; corrected, all 30 did |
| One letter wrong in a behavior tree, or a new ROS 2 | [`rr-nav tree.xml --check`](docs/nav2_parity.md#behavior-trees) names the line, `--fix` corrects it, for four versions; the page does too | Same answer as Nav2 itself for 594 of 600 trees with a mistake never seen before, and for the other 6 once Nav2 was started anew; 12 of 38 trees that come with older Nav2 no longer load in Lyrical, all did once corrected |
| The tree asks for a planner that the parameters call something else | `rr-nav nav2_params.yaml tree.xml --check` [compares the two files](docs/nav2_parity.md#the-tree-and-the-parameters-together) and names both lines; the page and the action too | Same answer as Nav2 in 284 of 288 cases with random pairs, in four versions; none of the 35 published files had it on its own |
| A setup assistant before the first motion | [`rr-arm robot.urdf`](#your-arm-from-nothing-but-its-urdf), and it plans | Right arm chosen on 42 of 44 robots it had never seen, 0.3 s each |
| The SRDF lets the robot hit itself | [It finds the pairs of links and corrects the file](docs/moveit_parity.md#an-srdf-that-misses-collisions), for MoveIt too | 13 of 59 published combinations had this |
| `move_group` ends right after its start, or no motion can be planned | [`rr-arm YOUR_moveit_config --check`](docs/moveit_parity.md#are-your-files-for-moveit-right) names the line in the YAML files, `--fix` corrects them, and [so does this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=urdf) | Same answer as MoveIt itself for 97 of 100 random mistakes never seen before, the other 3 harmless; 2 of 16 published packages could not move the arm |
| The files are right, and MoveIt finds no way, or one through the shelf | `--check` also names [settings that make trouble once the arm moves](docs/moveit_parity.md#settings-that-make-trouble-once-the-arm-moves), with what we measured and a better value; `--tune` writes them | Four arms not used to find them: plans found 79 %, then 94 %; of these through something 49, then 12. 15 of 16 published packages have one |
| A newer ROS 2, and MoveIt or the gripper does not start with the old files | `rr-arm YOUR_moveit_config --ros lyrical --upgrade-from humble` [shows what is different](docs/moveit_parity.md#another-version-of-moveit-and-before-you-change-over), `--fix` corrects it; Humble to Lyrical, on the page and in the action too | All 6 changed over between versions start, plan and move in the real MoveIt; 4 of 16 published packages for Jazzy lose their gripper in Kilted |
| No way up, and nobody says why | [The place, what is there and the limit that would do](docs/nav2_parity.md#why-there-is-no-way): "the slope is 10.9 degrees, the limit is 7.0" | Right cause in 300 of 300 made-up corridors with one, 98 of 100 with two |
| Ramps, bridges and several storeys do not fit on a flat map | [Drop a 3D map on this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=map3d) to see where your robot can drive and what is in its way; or [give it the points of a 3D map](docs/nav2_parity.md#in-3d-ramps-bridges-and-storeys) and a goal with a height | 297 of 300 simulated drives in a two-storey building arrived, none fell or hit the building; 6 met a person who never gives way. In [maps recorded in a building and in streets](docs/nav2_parity.md#on-recorded-maps), 11 of 13 simulated drives arrived. Not compared with Nav2 |
| Stairs, lifts and doors end the drive | [Legs over stairs](docs/nav2_parity.md#on-legs-stairs-lifts-and-doors), the lift where that is sooner, and [an arm that opens doors](docs/moveit_parity.md#an-arm-on-a-base-that-moves) while the body steps aside | 100 of 100 made-up doors opened, planned in 9 ms; the whole errand of the film touched nothing it should not, without physics |
| No map yet, so somebody drives the robot round with a joystick | [It explores by itself](docs/nav2_parity.md#without-a-map), makes the map and says what it could not see; [watch it](https://rsasaki0109.github.io/rust_robotics/playground/?tab=explore) | 6 of 6 simulated offices in 10 minutes on average and back at the start; SLAM Toolbox, Nav2 and explore_lite took 17 and came back from 2 of 6. The robot was off by 0.11 m at most, theirs by 0.15 m, with 1/11 of the CPU time, both over ROS 2 ([how, and what is not fair about it](docs/nav2_parity.md#next-to-slam-toolbox-nav2-and-explore_lite)). On records of real robots its map was the more exact one too, on most drives ([next to SLAM Toolbox and AMCL](docs/nav2_parity.md#on-records-of-real-robots)) |
| Every day it drives to the same shut door, and nobody knows where the cup is | [It remembers](docs/nav2_parity.md#what-it-remembers-from-one-drive-to-the-next) from day to day what was shut and where things were | 193 s became 138 s on days when a door was known to be shut, 121 s became 135 s when it was open after all; 7 % less over 48 simulated days |
| Nav2 says "arrived", but the shelf was empty, or the box fell off on the way | [`routine.py`](docs/ros2_integration.md#errands-that-go-on-by-themselves) on top of Nav2: a file says what each step needs and gives, and it finds out by itself what to do again; nothing to build | With the real Nav2 and a simulated robot 10 of 10 errands ended with the box, 4 and 8 of 10 with Nav2's waypoint follower, which has no eye on the load ([what is not fair about it](docs/nav2_parity.md#errands-that-go-on-by-themselves)). Not tried with a real robot |
| The arm closes its hand on nothing, or loses the part, and MoveIt goes on as planned | [The same `routine.py`](docs/ros2_integration.md#errands-that-go-on-by-themselves) on top of MoveIt: takes the part from where it lies now, and tells MoveIt what is in the hand | With the real MoveIt and a simulated Panda 18 of 18 boxes got to their place, 12 with its Task Constructor started again after each failure, which does not look into the hand. With nothing wrong that one needs 9 s, ours 11 ([more](docs/moveit_parity.md#on-top-of-moveit)) |
| An arm on wheels needs a program between Nav2 and MoveIt, and one more for all that can go wrong | [One file for both](docs/ros2_integration.md#errands-that-go-on-by-themselves): if the arm cannot reach the box, the robot drives to another side of it | With the real Nav2 and MoveIt and a simulated robot 34 of 36 boxes got to the desk, 6 of 18 with the same calls started again after each failure. In the other 2 Nav2 got stuck in a gap; with [`navigator_node`](docs/ros2_integration.md#navigator_node) in place of Nav2 it was 36 of 36, and sooner ([more](docs/nav2_parity.md#with-an-arm-on-it)). Not tried with a real robot |
| The laser is mounted turned or upside down, the wheels count wrong, the clocks differ, and Nav2 just drives badly | [`robot_check.py`](docs/ros2_integration.md#is-the-robot-ready) drives a little, or reads a bag you recorded, and names the cause and the right value, for Nav2 too | Named first with 480 of 480 made-up robots that had a fault, no false alarm with 100 in order; not tried on a real robot |
| Navigation takes a whole computer | One process | 30 MB on a map of 100 m x 100 m, Nav2 347 to 701 MB; 8 % of a core on one of 200 m, Nav2 122 % or more ([more](docs/nav2_parity.md#memory)) |
| The robot is not round, and the stock settings get it stuck | [Its corners, and nothing else to set](docs/nav2_parity.md#robots-that-are-not-round) | Arrived in 50 of 50 drives through narrow doors, dead ends and bays; Nav2 46 with the footprint alone, 49 set up with care |
| People and carts walk into the way | Predicts where they go and keeps clear | 3 hits in 32 drives among moving posts in Gazebo, Nav2 51 ([more](docs/nav2_parity.md#again-after-the-wait-was-added)) |

**What to know before you rely on it**

- **Nothing here was tried on a real robot.** All numbers come from simulation, made-up faults or files,
  and we wrote the tests ourselves. Nav2 had the parameters it is shipped with, only ours were tuned.
- **Where Nav2 is ahead:** it stops closer to the goal, turns a little more smoothly among moving
  obstacles, and keeps more room to walls. It is also as good at naming stopped scans and wrong clocks.
  It has behavior trees in XML, 3-D voxel layers, and robots that do not drive
  like a TurtleBot; [we do not](docs/nav2_parity.md#component-map).
- **Where MoveIt is ahead:** two arms in one task, planners to choose from, and controllers around it.
  Its Task Constructor ends sooner on a task that fails, 0.7 against 3.3 s, as ours also tries what helps.

**Get the two commands,** `rr-nav` and `rr-arm`. They need neither Rust nor ROS:

```bash
curl -L https://github.com/rsasaki0109/rust_robotics/releases/latest/download/rust_robotics-linux-x86_64.tar.gz | tar xz
```

That is for Linux on a PC; [the others are here](https://github.com/rsasaki0109/rust_robotics/releases/latest): Linux on ARM (Jetson, Raspberry Pi), Mac and Windows.
The folder has them and files with mistakes in them to try: `./rr-nav examples/nav2/nav2_params.yaml --check`.

**Try it on your own**

| You have | Do this |
|---|---|
| A URDF, xacro or `*_moveit_config` | [Drop its folder on this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=urdf), nothing to install; or `cargo run --release -p rust_robotics --bin rr-arm -- robot.urdf --to 0.4,0.2,0.4` |
| A robot that you want to keep on MoveIt | `cargo run --release -p rust_robotics --bin rr-arm -- YOUR_moveit_config --check` |
| The `nav2_params.yaml` of a robot, or its behavior trees | [Drop it on this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=nav2), nothing to install; or `cargo run --release -p rust_robotics --bin rr-nav -- nav2_params.yaml`, with `--map map.yaml --from 0,0 --to 5,2` for a drive, no ROS needed |
| A 3D map as PCD, PLY or LAS file | [Drop it on this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=map3d), nothing to install: where a robot of your size can drive, the way, or what is in it |
| Nothing but curiosity | [Look over the shoulder of the robot in the film](https://rsasaki0109.github.io/rust_robotics/playground/?tab=fetch): its cameras, lidar, plans and speeds, worked out in the page. Put the box elsewhere, and it finds it with its camera; make the lift slow, and it takes the stairs; knock the box out of its hand, and it picks it up again |
| Nothing but curiosity, on one floor | [Watch a robot map a building](https://rsasaki0109.github.io/rust_robotics/playground/?tab=explore) that it has never seen, then hide its cup and ask for it |
| A robot with ROS 2, a map, a laser and AMCL | [`navigator_node`](docs/ros2_integration.md#navigator_node) in place of Nav2's servers, with `NAVIGATOR_NAV2_PARAMS=nav2_params.yaml`. Programs that send goals to Nav2 can stay as they are; `NAVIGATOR_RECORD=drive.rrnav` keeps the drive |
| A TurtleBot or another robot with ROS 2 and a laser, but no map | [`ros2 launch ros2_nodes/launch/navigator.launch.py robot:=turtlebot3_burger map:=home.yaml check:=move`](docs/ros2_integration.md#a-robot-of-your-own-in-one-command): it looks over the robot, makes the map, comes back, and takes goals on it without AMCL. In simulation so far |
| A robot that you want to keep on Nav2, without AMCL or SLAM Toolbox | [`ros2 launch ros2_nodes/launch/locator.launch.py map:=home.yaml`](docs/ros2_integration.md#locator_node): makes the map while you drive, and from then on finds the robot on it without "2D Pose Estimate". Under Nav2 in simulation the pose was off by [0.9 cm instead of 14 cm](docs/nav2_parity.md#under-nav2-in-place-of-amcl-and-slam-toolbox) with less CPU time, on records of real robots by 4 to 6 instead of 5 to 8 cm; no real robot has driven with it yet |
| A map that is no longer right, since shelves were moved or a wing is missing | [Add `new_map:=home2.yaml`](docs/ros2_integration.md#when-the-building-has-changed): takes any map, also without a pose graph, and mends it while the robot does its work. In simulated offices 99 % of the moved furniture was gone from its old place, 96 % with SLAM Toolbox, which had to be told where the robot was, but [knew that to 4 instead of 7 cm](docs/nav2_parity.md#a-map-that-is-no-longer-right) |
| A robot that turns walls into spirals, or does not move at all | [`python3 ros2_nodes/launch/robot_check.py --move`](docs/ros2_integration.md#is-the-robot-ready) says what is wrong, for Nav2 too; nothing to build |
| A recorded drive | [Drop it on this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=replay), or look at the ones there first; [in 3D](https://rsasaki0109.github.io/rust_robotics/playground/?tab=map3d&map3d_sample=drive) too |
| None of these yet | `cargo run --release -p rust_robotics --example headless_navigator_explain` |

The commands need a [copy of this repository](#quick-start).

## Try in your browser

Edit a map, move a robot, or inspect an algorithm step by step.
Pause, replay, and share your experiment. No installation or account required.

<table>
  <tr>
    <td align="center"><a href="https://rsasaki0109.github.io/rust_robotics/playground/?tab=grid"><img src="docs/assets/playground/grid-search.png" width="260" alt="Grid planner search replay"/></a><br/><b>Grid planners</b></td>
    <td align="center"><a href="https://rsasaki0109.github.io/rust_robotics/playground/?tab=localization&amp;loc_view=belief&amp;belief_event=resample"><img src="docs/assets/playground/belief-lab.png" width="260" alt="Particle filter belief update"/></a><br/><b>Localization</b></td>
    <td align="center"><a href="https://rsasaki0109.github.io/rust_robotics/playground/?tab=slam&amp;algorithm=loop"><img src="docs/assets/playground/slam-loop.png" width="260" alt="SLAM loop closure comparison"/></a><br/><b>SLAM</b></td>
  </tr>
  <tr>
    <td align="center"><a href="https://rsasaki0109.github.io/rust_robotics/playground/?tab=arena"><img src="docs/assets/playground/arena.png" width="260" alt="Path tracking controller comparison"/></a><br/><b>Controller Arena</b></td>
    <td align="center"><a href="https://rsasaki0109.github.io/rust_robotics/playground/?tab=arm"><img src="docs/assets/playground/arm.png" width="260" alt="Two-link robot arm inverse kinematics"/></a><br/><b>Arm Lab</b></td>
    <td align="center"><a href="https://rsasaki0109.github.io/rust_robotics/playground/?tab=drone&amp;mode=manual&amp;course=climb&amp;cinema=1&amp;intro=1"><img src="docs/assets/playground/drone-v1.png" width="260" alt="Manual drone flight beside an autonomous ghost"/></a><br/><b>Flight Lab</b></td>
  </tr>
</table>

[Explore all experiments](https://rsasaki0109.github.io/rust_robotics/)
· [Playground guide](crates/rust_robotics_playground/README.md)

### Flight Lab

[![Play Flight Lab v1 against an autonomous drone ghost](docs/assets/playground/drone-v1.png)](https://rsasaki0109.github.io/rust_robotics/playground/?tab=drone&mode=manual&course=climb&cinema=1&intro=1)

[Flight recording](docs/assets/drone-manual.mp4) ·
[Course editor](docs/assets/drone-editor.mp4) ·
[Flight photograph](docs/assets/drone-photo-wide.png)

## Your arm, from nothing but its URDF

No setup assistant, no configuration package. Give it the file and a place to go:

```bash
cargo run --release -p rust_robotics --bin rr-arm -- robot.urdf --to 0.4,0.2,0.4 --save my_arm
```

It finds the arm, its tool and the meshes, works out which links can touch, lists what is wrong
with the file (limits in degrees, meshes in millimetres or missing), tries random goals, and
plans. `my_arm` then has a program to start from. On 44 robots it had never seen, from UR and KUKA
arms to robots with two arms, it chose the right arm on 42, took 0.3 s to set one up, and planned
2085 of 2091 random motions, all in simulation
([how this was measured](docs/moveit_parity.md#from-a-urdf-to-a-plan)).

To carry a cup, say from where to where, and how far it may tilt on the way:
`rr-arm robot.urdf --from 0.4,-0.3,0.4 --to 0.4,0.3,0.4 --upright 5`. If that cannot be done, it says
why, and what would help.

To have `rr-arm` as a command, [download it](https://github.com/rsasaki0109/rust_robotics/releases/latest), or build it with
`cargo install --git https://github.com/rsasaki0109/rust_robotics rust_robotics`.

Xacro files work as they are, without ROS and without Python:
`rr-arm ur_description/urdf/ur.urdf.xacro ur_type:=ur10e`. If you leave the type out, it lists the 17
that are there. On 328 real cases it made exactly what the original `xacro` makes
([how it compares](docs/moveit_parity.md#xacro-without-ros)).

Coming from MoveIt? Give it your `*_moveit_config`: `rr-arm ur_moveit_config ur_type:=ur10e --to up`.
Groups, poses, limits and ignored pairs of links are taken over, and checked.

**Staying with MoveIt?** `rr-arm YOUR_moveit_config --check` looks at your YAML files, with the names and kinds of values that
MoveIt and ros2_control of ROS 2 Humble, Jazzy, Kilted or Lyrical read (`--ros`), and `--fix fixed` writes them corrected where there is no doubt
([details](docs/moveit_parity.md#are-your-files-for-moveit-right)). It also looks at your SRDF: MoveIt does not check links that it calls `Never`, and
`rr-arm YOUR_moveit_config --fix-srdf fixed` finds those that do touch and writes the files without these
lines. In 13 of 59 published combinations of a robot and its settings, among them the Panda and 9 KUKA
Agilus, MoveIt took states for good in which the robot touches itself. With the files written here it
finds them ([details](docs/moveit_parity.md#an-srdf-that-misses-collisions)). To have that looked at whenever
your robot changes, without ROS, add a [GitHub Action](actions/check-moveit/README.md):

```yaml
- uses: actions/checkout@v4
- uses: rsasaki0109/rust_robotics/actions/check-moveit@v0.4.0
```

**Staying with Nav2?** The same for its parameters, whose misspelt names it ignores without a word, and its behavior trees:
[drop the file on this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=nav2) and save it corrected, for
Humble, Jazzy, Kilted or Lyrical, also before you change over from one to the other; or add the
[GitHub Action](actions/check-nav2/README.md) `rsasaki0109/rust_robotics/actions/check-nav2@v0.4.0`.

**Nothing to install:** [drop the folder with your URDF or xacro file on this page](https://rsasaki0109.github.io/rust_robotics/playground/?tab=urdf),
and the same happens in the browser. Drag the tool, and the arm plans its way there;
[with a cup in the hand](https://rsasaki0109.github.io/rust_robotics/playground/?tab=urdf&urdf_sample=arm&urdf_upright=5)
it keeps it upright, or says why it cannot. The files stay on your computer.

[![An arm set up from its URDF in the browser, on its way past a box](docs/assets/playground/your-arm.png)](https://rsasaki0109.github.io/rust_robotics/playground/?tab=urdf&urdf_sample=arm&urdf_box=1)

## When it fails, it says why

"Planning failed" is where hours go with robot arms. Here you ask why, and get the
reason together with changes that have already been tried:

```text
The goal cannot be reached without touching something. In all 2 postures found there is contact, between 'gripper' and 'table' (2).
  Any of these helps, as was tried:
  - move the goal by 11.3 mm along +z
  - allow 'gripper' and 'table' to touch, if they are meant to
  - take away 'table', without which there is a path
```

In 160 plans spoiled on purpose it had a suggestion that works for 159. MoveIt 2 names wrong starts
and joint values; for a goal in a table, too far away or in millimetres it says the same sentence
after the 5 s it is given ([how this was measured](docs/moveit_parity.md#when-a-plan-fails)).

```bash
cargo run --release -p rust_robotics --example headless_arm_explain \
  --features manipulation
```

Two things wrong at once, such as a goal in contact behind a wall, get a reason each. In 270 such plans
the first suggestions together led to a path for 268
([how this was measured](docs/moveit_parity.md#when-two-things-are-wrong-at-once)).

A plan that failed goes into a file with robot, scene, start and goal, and can be
[looked at in the browser](https://rsasaki0109.github.io/rust_robotics/playground/?tab=plan) in 3D, without the
robot's URDF or meshes. What was suggested can be tried there with a click:

[![A plan that failed: the gripper inside the table, with the reason and three things that help](docs/assets/playground/plan-replay.png)](https://rsasaki0109.github.io/rust_robotics/playground/?tab=plan)

It works for whole tasks too, such as picking a part and placing it elsewhere: which step fails,
what stops each way to do it, and what helps.

```text
Step 5 fails: put the object down. Of 16 ways
   16: 'part' would be inside 'other'
  Any of these helps, as was tried:
  - move where step 5 leads to by 33.0 mm along -x
  - take away 'other'
```

In 120 tasks spoiled on purpose it named the reason and had a suggestion that works every time.
The MoveIt Task Constructor named it for 72, without saying what to change, and planned 33 that
would not work, such as with fingers that hold nothing
([how this was measured](docs/moveit_parity.md#when-a-task-fails)). In 246 more with two things wrong at
once it named both every time, and following its first suggestions worked for 240.

The same goes for mobile robots. `Navigator::explain` tells why the robot does not arrive:

```text
Scans keep coming, but the time they carry is 4.54 s behind that of the robot's state: the clocks differ, or the wrong one is used.
  - add +4.54 s to the time of the scans, or find what delays them
```

It knows of blocked or narrow ways, wrong clocks, a turned laser, a wrong pose and a base that does not
obey ([how this was measured](docs/nav2_parity.md#when-a-drive-fails)). With two of these at once the
second may only show when the first is put right: of 120 such drives 71 arrived after asking once,
and 44 after asking twice. A recorded drive can be
[looked at in the browser](https://rsasaki0109.github.io/rust_robotics/playground/?tab=replay),
where nothing needs to be installed and the file stays on your computer:

[![A drive that failed: the robot in front of a door closed by a box, with the reason and the place to clear](docs/assets/playground/drive-replay.png)](https://rsasaki0109.github.io/rust_robotics/playground/?tab=replay)

```bash
cargo run --release -p rust_robotics --example headless_navigator_explain \
  --features "planning,control"
```

## Quick Start

Clone the repository and launch the native playground:

```bash
git clone https://github.com/rsasaki0109/rust_robotics.git
cd rust_robotics
cargo run -p rust_robotics_playground
```

### Rust navigation loop

Run planning, localization, and path tracking together without a GUI:

```bash
cargo run -p rust_robotics --example headless_navigation_loop \
  --features "planning,localization,control"
```

<img src="./docs/assets/playground/arena.png" width="900" alt="Controller Arena inspecting Pure Pursuit, Stanley, and LQR Steer at the same simulation time">

[Controller inspector guide](docs/controller_inspector.md)

### Nav2-style navigation

`Navigator` takes a map, laser scans and goals and returns velocity commands;
it replans, avoids unmapped and moving obstacles, and recovers when stuck:

```bash
cargo run --release -p rust_robotics --example headless_navigator \
  --features "planning,control"
```

The parts can also be used one by one. This example combines a
layered costmap (static, obstacle and inflation layers with Nav2 cost
semantics), cost-aware A* and Regulated Pure Pursuit, and replans around an
obstacle that is missing from the prior map:

```bash
cargo run --release -p rust_robotics --example headless_costmap_navigation \
  --features "planning,control"
```

[Nav2 parity status](docs/nav2_parity.md)

### MoveIt-style arm motion planning

URDF, planning scene with a sampled collision matrix, IK pose goals,
RRT-Connect, TOPP-RA time parameterization with optional jerk limits, Cartesian
moves, pick and place and longer tasks with fingers, for arms described by boxes and cylinders or by
meshes, around obstacles that are described or seen by depth cameras. A servo loop
follows a joystick or a camera, slides along obstacles, plans a way around when it
is stuck and brakes before collisions. If a part was moved or dropped, the arm
looks again and takes it anew, without a word about that in your program. A tray can be carried so that nothing on it slips:

```bash
cargo run --release -p rust_robotics --example headless_arm_motion_planning \
  --features manipulation
cargo run --release -p rust_robotics --example headless_pick_and_place \
  --features manipulation
cargo run --release -p rust_robotics --example headless_arm_task \
  --features manipulation
# Someone moves the part, and it slips out of the hand: it goes on by itself
cargo run --release -p rust_robotics --example headless_arm_retry \
  --features manipulation
cargo run --release -p rust_robotics --example headless_arm_servo \
  --features manipulation
```

[MoveIt parity status](docs/moveit_parity.md)

## Use As A Library

```bash
cargo add rust_robotics --git https://github.com/rsasaki0109/rust_robotics
```

This takes 0.4.0 from GitHub. crates.io still has 0.3.0, without the Navigator and arm planning.

```rust
use rust_robotics::planning::{AStarConfig, AStarPlanner};
use rust_robotics::localization::{EKFConfig, EKFLocalizer};
use rust_robotics::control::PurePursuitController;
```

See the [Rust guide](docs/rust_guide.md) for workspace crates, more examples,
build instructions, and benchmarks.

## Embedded / no_std

Core types and Kalman filters support `no_std` with `alloc`:

```bash
rustup target add thumbv7em-none-eabihf
cargo build -p rust_robotics_core -p rust_robotics_localization \
  --no-default-features --target thumbv7em-none-eabihf
```

[Run the embedded demo](docs/embedded_demo.md) with EKF, Pure Pursuit, and PID
on Cortex-M under QEMU.

## Algorithm gallery

Robotics algorithms in action. [Explanations, source, and commands](docs/algorithm_gallery.md).

<table>
  <tr>
    <td align="center"><a href="#rapidly-exploring-random-trees-rrt"><img src="./media/gallery/rrt.gif" width="260" alt="RRT tree growth"/></a><br/><b>RRT</b></td>
    <td align="center"><a href="#dynamic-window-approach"><img src="./media/gallery/dwa.gif" width="260" alt="Dynamic Window Approach"/></a><br/><b>Dynamic Window Approach</b></td>
    <td align="center"><a href="#dijkstra-algorithm"><img src="./media/dijkstra-motion-planner.gif" width="260" alt="Dijkstra motion planner"/></a><br/><b>Dijkstra</b></td>
  </tr>
  <tr>
    <td align="center"><a href="#extended-kalman-filter-localization"><img src="./media/gallery/ekf_localization.gif" width="260" alt="EKF localization"/></a><br/><b>EKF Localization</b></td>
    <td align="center"><a href="#particle-filter-localization"><img src="./media/gallery/particle_filter.gif" width="260" alt="Particle filter localization"/></a><br/><b>Particle Filter</b></td>
    <td align="center"><a href="#pure-pursuit"><img src="./media/gallery/pure_pursuit.gif" width="260" alt="Pure pursuit path tracking"/></a><br/><b>Pure Pursuit</b></td>
  </tr>
  <tr>
    <td align="center"><a href="#ekf-slam"><img src="./media/gallery/ekf_slam.gif" width="260" alt="EKF SLAM"/></a><br/><b>EKF SLAM</b></td>
    <td align="center"><a href="#fastslam-10"><img src="./media/gallery/fastslam.gif" width="260" alt="FastSLAM 1.0"/></a><br/><b>FastSLAM 1.0</b></td>
    <td align="center"><a href="#iterative-closest-point-icp-matching"><img src="./media/gallery/icp_matching.gif" width="260" alt="ICP scan matching"/></a><br/><b>ICP Matching</b></td>
  </tr>
  <tr>
    <td colspan="3" align="center"><a href="#pose-graph-optimization"><img src="./media/gallery/factor_graph_optimization.gif" width="540" alt="Block-sparse factor graph optimization"/></a><br/><b>Block-sparse Factor Graph Optimization</b></td>
  </tr>
  <tr>
    <td colspan="3" align="center"><a href="#loop-closure-lidar-graph-slam"><img src="./media/gallery/lidar_loop_closure.gif" width="540" alt="LiDAR graph SLAM loop closure on a corridor loop"/></a><br/><b>LiDAR Loop Closure (scan-to-map + pose graph)</b></td>
  </tr>
</table>

[Regenerate the animations](scripts/generate_gallery_gifs.sh).

### Localization

#### Extended Kalman Filter Localization

<img src="./media/gallery/ekf_localization.gif" width="640px">

[Source](./crates/rust_robotics_localization/src/ekf.rs) · [Details](docs/algorithm_gallery.md#extended-kalman-filter-localization)

#### Particle Filter Localization

<img src="./media/gallery/particle_filter.gif" width="640px">

[Source](./crates/rust_robotics_localization/src/particle_filter.rs) · [Details](docs/algorithm_gallery.md#particle-filter-localization)

#### Unscented Kalman Filter Localization

<img src="./img/localization/ukf_result.png" width="640px">

[Source](./crates/rust_robotics_localization/src/unscented_kalman_filter.rs) · [Details](docs/algorithm_gallery.md#unscented-kalman-filter-localization)

#### Histogram Filter Localization

<img src="./img/localization/histogram_filter.svg" width="640px">

[Source](./crates/rust_robotics_localization/src/histogram_filter.rs) · [Details](docs/algorithm_gallery.md#histogram-filter-localization)

### Mapping

#### NDT Map

<img src="./img/mapping/ndt.svg" width="640px">

[Source](./crates/rust_robotics_mapping/src/ndt.rs) · [Details](docs/algorithm_gallery.md#ndt-map)

#### Gaussian Grid Map

<img src="./img/mapping/gaussian_grid_map.svg" width="640px">

[Source](./crates/rust_robotics_mapping/src/gaussian_grid_map.rs) · [Details](docs/algorithm_gallery.md#gaussian-grid-map)

#### Ray Casting Grid Map

<img src="./img/mapping/ray_casting_grid_map.svg" width="640px">

[Source](./crates/rust_robotics_mapping/src/ray_casting_grid_map.rs) · [Details](docs/algorithm_gallery.md#ray-casting-grid-map)

### SLAM

#### Iterative Closest Point (ICP) Matching

<img src="./media/gallery/icp_matching.gif" width="640px">

[Source](./crates/rust_robotics_slam/src/icp_matching.rs) · [Details](docs/algorithm_gallery.md#iterative-closest-point-icp-matching)

#### Scan-to-Map LiDAR Odometry

##### Loop Closure (LiDAR Graph SLAM)

<img src="./media/gallery/lidar_loop_closure.gif" width="640px">

[Details](docs/algorithm_gallery.md#loop-closure-lidar-graph-slam)

#### FastSLAM 1.0

<img src="./media/gallery/fastslam.gif" width="640px">

[Source](./crates/rust_robotics_slam/src/fastslam1.rs) · [Details](docs/algorithm_gallery.md#fastslam-10)

#### EKF SLAM

<img src="./media/gallery/ekf_slam.gif" width="640px">

[Source](./crates/rust_robotics_slam/src/ekf_slam.rs) · [Details](docs/algorithm_gallery.md#ekf-slam)

#### Graph-Based SLAM

<img src="./img/slam/graph_based_slam.svg" width="640px">

[Source](./crates/rust_robotics_slam/src/graph_based_slam.rs) · [Details](docs/algorithm_gallery.md#graph-based-slam)

#### Pose Graph Optimization

<img src="./docs/assets/factor-graph-optimization.svg" width="1000px" alt="Pose graph before and after block-sparse optimization">

[Source](./crates/rust_robotics_slam/src/pose_graph_optimization.rs) · [Details](docs/algorithm_gallery.md#pose-graph-optimization)

#### EuRoC / KITTI Dataset Replay

<img src="./docs/assets/euroc-vio-pipeline.svg" width="1000px" alt="EuRoC IMU, bundle adjustment, and SE3 pose graph pipeline">

[Details](docs/algorithm_gallery.md#euroc--kitti-dataset-replay)

### Path Planning

#### A* Algorithm

<img src="./img/path_planning/a_star_result.png" width="640px">

[Source](./crates/rust_robotics_planning/src/a_star.rs) · [Details](docs/algorithm_gallery.md#a-algorithm)

#### Theta* Algorithm

<img src="./img/path_planning/theta_star_result.svg" width="640px">

[Source](./crates/rust_robotics_planning/src/theta_star.rs) · [Details](docs/algorithm_gallery.md#theta-algorithm)

#### Jump Point Search (JPS)

<img src="./img/path_planning/jps_result.svg" width="640px">

[Source](./crates/rust_robotics_planning/src/jps.rs) · [Details](docs/algorithm_gallery.md#jump-point-search-jps)

#### Bezier Path Planning

<img src="./img/path_planning/bezier_path_result.png" width="640px">

[Source](./crates/rust_robotics_planning/src/bezier_path_planning.rs) · [Details](docs/algorithm_gallery.md#bezier-path-planning)

#### Cubic Spline

<img src="./img/path_planning/csp.svg" width="640px">

[Source](./crates/rust_robotics_planning/src/cubic_spline_planner.rs) · [Details](docs/algorithm_gallery.md#cubic-spline)

#### Dynamic Window Approach

<img src="./media/gallery/dwa.gif" width="640px">

[Source](./crates/rust_robotics_planning/src/dwa.rs) · [Details](docs/algorithm_gallery.md#dynamic-window-approach)

#### D* Lite

<img src="./img/path_planning/d_star_lite_result.png" width="640">

[Source](./crates/rust_robotics_planning/src/d_star_lite.rs) · [Details](docs/algorithm_gallery.md#d-lite)

#### Dijkstra Algorithm

<img src="./media/dijkstra-motion-planner.gif" width="640px">

[Source](./crates/rust_robotics_planning/src/dijkstra.rs) · [Details](docs/algorithm_gallery.md#dijkstra-algorithm)

#### Informed RRT*

<img src="./img/path_planning/informed_rrt_star_result.png" width="640px">

[Source](./crates/rust_robotics_planning/src/informed_rrt_star.rs) · [Details](docs/algorithm_gallery.md#informed-rrt)

#### Model Predictive Trajectory Generator

<img src="./img/path_tracking/model_predictive_trajectory_generator.svg" width="640px">

[Source](./crates/rust_robotics_control/src/model_predictive_trajectory_generator.rs) · [Details](docs/algorithm_gallery.md#model-predictive-trajectory-generator)

#### Potential Field Algorithm

<img src="./img/path_planning/potential_field_result.png" width="640px">

[Source](./crates/rust_robotics_planning/src/potential_field.rs) · [Details](docs/algorithm_gallery.md#potential-field-algorithm)

#### Quintic Polynomials

<img src="./img/path_planning/quintic_polynomials_result.png" width="640px">

[Source](./crates/rust_robotics_planning/src/quintic_polynomials.rs) · [Details](docs/algorithm_gallery.md#quintic-polynomials)

#### Rapidly-Exploring Random Trees (RRT)

<img src="./media/gallery/rrt.gif" width="640px">

[Source](./crates/rust_robotics_planning/src/rrt.rs) · [Details](docs/algorithm_gallery.md#rapidly-exploring-random-trees-rrt)

#### RRT*

<img src="./img/path_planning/rrt_star_result.svg" width="640px">

[Source](./crates/rust_robotics_planning/src/rrt_star.rs) · [Details](docs/algorithm_gallery.md#rrt)

#### Hybrid A*

<img src="./docs/assets/playground/parking.png" width="640px" alt="Hybrid A* parking a car in the playground">

[Source](./crates/rust_robotics_planning/src/hybrid_a_star.rs) · [Details](docs/algorithm_gallery.md#hybrid-a)

#### Reeds-Shepp Path

<img src="./img/path_planning/reeds_shepp_result.png" width="640px">

[Source](./crates/rust_robotics_planning/src/reeds_shepp_path.rs) · [Details](docs/algorithm_gallery.md#reeds-shepp-path)

#### PRM (Probabilistic Road-Map)

<img src="./img/path_planning/prm.svg" width="640px">

[Source](./crates/rust_robotics_planning/src/prm.rs) · [Details](docs/algorithm_gallery.md#prm-probabilistic-road-map)

#### Voronoi Road-Map

<img src="./img/path_planning/voronoi_road_map.svg" width="640px">

[Source](./crates/rust_robotics_planning/src/voronoi_road_map.rs) · [Details](docs/algorithm_gallery.md#voronoi-road-map)

#### Frenet Optimal Trajectory

<img src="./img/path_planning/frenet_optimal_trajectory.svg" width="640px">

[Source](./crates/rust_robotics_planning/src/frenet_optimal_trajectory.rs) · [Details](docs/algorithm_gallery.md#frenet-optimal-trajectory)

#### State Lattice Planner

<img src="./img/path_planning/state_lattice_plan.svg" width="640px">

[Source](./crates/rust_robotics_planning/src/state_lattice/) · [Details](docs/algorithm_gallery.md#state-lattice-planner)

### Path Tracking

#### LQR Steer Control

<img src="./img/path_tracking/lqr_steer_control.png" width="640px">

[Source](./crates/rust_robotics_control/src/lqr_steer_control.rs) · [Details](docs/algorithm_gallery.md#lqr-steer-control)

#### Move to Pose

<img src="./img/path_tracking/move_to_pose.png" width="640px">

[Source](./crates/rust_robotics_control/src/move_to_pose.rs) · [Details](docs/algorithm_gallery.md#move-to-pose)

#### Pure Pursuit

<img src="./media/gallery/pure_pursuit.gif" width="640px">

[Source](./crates/rust_robotics_control/src/pure_pursuit.rs) · [Details](docs/algorithm_gallery.md#pure-pursuit)

#### Stanley Control

<img src="./img/path_tracking/stanley_controller.png" width="640px">

[Source](./crates/rust_robotics_control/src/stanley_controller.rs) · [Details](docs/algorithm_gallery.md#stanley-control)

#### Rear Wheel Feedback Control

<img src="./img/path_tracking/rear_wheel_feedback.svg" width="640px">

[Source](./crates/rust_robotics_control/src/rear_wheel_feedback.rs) · [Details](docs/algorithm_gallery.md#rear-wheel-feedback-control)

#### MPC (Model Predictive Control)

<img src="./img/path_tracking/mpc.svg" width="640px">

[Source](./crates/rust_robotics_control/src/mpc.rs) · [Details](docs/algorithm_gallery.md#mpc-model-predictive-control)

### Inverted Pendulum

#### LQR Control

<img src="./img/inverted_pendulum/inverted_pendulum_lqr.png" width="640px">

[Source](./crates/rust_robotics_control/src/lqr_control.rs) · [Details](docs/algorithm_gallery.md#lqr-control)

### Arm Navigation

#### Two Joint Arm Control

<img src="./img/arm_navigation/two_joint_arm_control.png" width="640px">

[Source](./crates/rust_robotics_control/src/two_joint_arm_control.rs) · [Details](docs/algorithm_gallery.md#two-joint-arm-control)

### Mission Planning

#### State Machine

<img src="./img/mission_planning/state_machine_diagram.svg" width="640px">

[Source](./crates/rust_robotics_control/src/state_machine.rs) · [Details](docs/algorithm_gallery.md#state-machine)

## Workspace

```
crates/
├── rust_robotics_core/          — Core types, traits, errors, Lie groups
├── rust_robotics_optimization/  — Factor graphs, robust losses, Gauss-Newton/LM
├── rust_robotics_planning/      — Path planning (A*, DWA, RRT, PRM, etc.)
├── rust_robotics_localization/  — Localization (EKF, UKF, PF, Histogram)
├── rust_robotics_control/       — Control & path tracking (Pure Pursuit, LQR, MPC, etc.)
├── rust_robotics_mapping/       — Mapping (NDT, Gaussian Grid, IMLS)
├── rust_robotics_slam/          — SLAM, pose graphs, IMU, BA, geometric ICP
├── rust_robotics_viz/           — Visualization (gnuplot wrapper)
├── rust_robotics_playground/    — Native and browser playground
└── rust_robotics/               — Umbrella crate (feature-gated re-exports)

ros2_nodes/                     — ROS2 navigation nodes (safe_drive-based)
```

## ROS2 Integration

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
                |
      +----------------------+
      | ekf_localizer_node   |
      +----------------------+
                ^
                |
      +-------------------------+
      | waypoint_navigator_node |
      +-------------------------+
```

[Gazebo demo](docs/gazebo_demo.mp4) · [Setup and topics](docs/ros2_integration.md)

## Documentation

- [Algorithm gallery](docs/algorithm_gallery.md) — animations, source, and commands.
- [Rust guide](docs/rust_guide.md) — library APIs, examples, and benchmarks.
- [Playground guide](crates/rust_robotics_playground/README.md) — controls and browser builds.
- [ROS2 / Gazebo](docs/ros2_integration.md) · [dora-rs](docs/dora_integration.md) · [Nav2 parity](docs/nav2_parity.md) · [MoveIt parity](docs/moveit_parity.md).
- [Datasets and VIO](docs/datasets.md) · [Interfaces](docs/interfaces.md).
- [Pose-observation loss experiment](experiments/pose_observation_loss/README.md).

## Community

[Contributions](CONTRIBUTING.md) and [algorithm requests](.github/ISSUE_TEMPLATE/algorithm_request.yml)
are welcome. See the [security policy](SECURITY.md) and [MIT license](LICENSE).

Inspired by [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) and
[MathematicalRobotics](https://github.com/scomup/MathematicalRobotics).
Attributions are in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
