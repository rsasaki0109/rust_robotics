# Check MoveIt configurations on GitHub

A number without its point in `joint_limits.yaml`, and `move_group` ends right after its start. A misspelt setting, and nobody
is told. This action compares the YAML files for MoveIt and ros2_control with the robot, with each other and with what they are read by.

It also looks at the SRDF. MoveIt does not check links against each other that an SRDF calls `Never`. If the robot, its meshes or
its joint limits changed since the Setup Assistant wrote that, or if it was wrong from the start, a
robot can touch itself and nobody is told. This action looks at that whenever something changes, and
marks the line. It needs no ROS.

```yaml
# .github/workflows/moveit.yml
name: MoveIt configurations
on: [push, pull_request]

permissions:
  contents: read

jobs:
  check:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v4
      - uses: rsasaki0109/rust_robotics/actions/check-moveit@v0.4.0
```

It finds all packages with an SRDF in the repository, and the robots that they are for. `@main` instead of
`@v0.4.0` takes the newest.

```text
config/kinematics.yaml:5: error: arm.kinematics_solver_timeout: has to be a number with a point, like 1.0:
move_group ends right after its start (1 -> 1.0)
config/arm.srdf:14: error: The SRDF says never, but shoulder and wrist do touch, in 5 % of all states,
such as at joint2=2.9181, joint3=1.9797, where MoveIt sees nothing wrong. Take the line out, so that it is
checked. If they cannot touch on the real arm, write reason="User"
```

## What it says

| | |
|---|---|
| Error | links called `Never` that touch in a state that MoveIt takes for a good one; meshes that are missing; joints without a velocity limit; limits in degrees; settings with which MoveIt or a controller does not start, has no inverse kinematics or cannot move, such as missing acceleration limits, controllers that do not go together and values of the wrong kind |
| Warning | the same links where MoveIt sees by others that something is wrong; named poses that are beyond the limits or in collision; joint limits wider than those of the URDF; meshes in millimetres; settings that nothing reads |
| Notice | [settings that MoveIt takes and that make trouble once the arm moves](../../docs/moveit_parity.md#settings-that-make-trouble-once-the-arm-moves), with what was measured and a better value, such as a planner that looks for collisions too seldom. They never let the check fail and are not in `fixed`; `rr-arm --tune` writes them |

Links that cannot touch on the real arm, whatever their shapes say, are left alone with
`reason="User"`, which is the same to MoveIt.

## Settings

| Input | |
|---|---|
| `config` | folders or SRDF files, one a line, with the arguments of their xacro files; everything in the repository by default |
| `packages` | more folders with packages that robots are described in, one a line |
| `ros` | the version of ROS 2 that the YAML files are for: `humble`, `jazzy` (without this), `kilted` or `lyrical` |
| `upgrade-from` | report only what is wrong in the YAML files with `ros` and was not with this version, before you change over |
| `strict` | `true` lets warnings fail as well |

To see what the next version of ROS 2 will not take, without stopping anybody yet:

```yaml
      - uses: rsasaki0109/rust_robotics/actions/check-moveit@v0.4.0
        continue-on-error: true
        with:
          ros: lyrical
          upgrade-from: jazzy
```

The output `fixed` is a folder with the SRDF and YAML files as they should be, as far as there is no doubt. This is a robot whose xacro
file wants to know which one it is and whose description is in another repository, and keeps those files:

```yaml
      - uses: actions/checkout@v4
      - uses: actions/checkout@v4
        with:
          repository: UniversalRobots/Universal_Robots_ROS2_Description
          path: description/ur_description
      - id: moveit
        uses: rsasaki0109/rust_robotics/actions/check-moveit@v0.4.0
        with:
          config: |
            my_moveit_config ur_type:=ur5e
            my_moveit_config ur_type:=ur10e
      - if: always() && steps.moveit.outputs.fixed != ''
        uses: actions/upload-artifact@v4
        with:
          name: moveit-files
          path: ${{ steps.moveit.outputs.fixed }}
```

## Elsewhere

The action takes `rr-arm` from the release. With `@main` instead of a version it may have to build it, which takes about a minute the
first time. Any other CI, or your own computer, can do the same; [there are others for ARM, Mac and Windows](https://github.com/rsasaki0109/rust_robotics/releases/latest):

```bash
curl -L https://github.com/rsasaki0109/rust_robotics/releases/latest/download/rust_robotics-linux-x86_64.tar.gz | tar xz
export PATH="$PWD/rust_robotics-linux-x86_64:$PATH"
rr-arm my_moveit_config --check                      # ends with 1 if something is wrong, with 2 if it cannot be read
rr-arm my_moveit_config --check --fix-srdf fixed --fix fixed    # and writes the files as they should be
rr-arm my_moveit_config --check --tune tuned         # and sets otherwise what makes trouble once the arm moves
rr-arm my_moveit_config --ros lyrical --upgrade-from jazzy      # what will be wrong with a newer ROS 2
```

How it looks, what came of it for 59 published configurations and what it cannot know:
[An SRDF that misses collisions](../../docs/moveit_parity.md#an-srdf-that-misses-collisions) and
[Are your files for MoveIt right?](../../docs/moveit_parity.md#are-your-files-for-moveit-right)
