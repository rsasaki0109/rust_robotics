# Check MoveIt configurations on GitHub

MoveIt does not check links against each other that an SRDF calls `Never`. If the robot, its meshes or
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
      - uses: rsasaki0109/rust_robotics/actions/check-moveit@main
```

It finds all packages with an SRDF in the repository, and the robots that they are for. To stay with one
version, write the hash of a commit instead of `main`.

```text
config/arm.srdf:14: error: The SRDF says never, but shoulder and wrist do touch, in 5 % of all states,
such as at joint2=2.9181, joint3=1.9797, where MoveIt sees nothing wrong. Take the line out, so that it is
checked. If they cannot touch on the real arm, write reason="User"
```

## What it says

| | |
|---|---|
| Error | links called `Never` that touch in a state that MoveIt takes for a good one; meshes that are missing; joints without a velocity limit; limits in degrees |
| Warning | the same links where MoveIt sees by others that something is wrong; named poses that are beyond the limits or in collision; joint limits wider than those of the URDF; meshes in millimetres |

Links that cannot touch on the real arm, whatever their shapes say, are left alone with
`reason="User"`, which is the same to MoveIt.

## Settings

| Input | |
|---|---|
| `config` | folders or SRDF files, one a line, with the arguments of their xacro files; everything in the repository by default |
| `packages` | more folders with packages that robots are described in, one a line |
| `strict` | `true` lets warnings fail as well |

The output `fixed` is a folder with the SRDF files as they should be. This is a robot whose xacro
file wants to know which one it is and whose description is in another repository, and keeps those files:

```yaml
      - uses: actions/checkout@v4
      - uses: actions/checkout@v4
        with:
          repository: UniversalRobots/Universal_Robots_ROS2_Description
          path: description/ur_description
      - id: moveit
        uses: rsasaki0109/rust_robotics/actions/check-moveit@main
        with:
          config: |
            my_moveit_config ur_type:=ur5e
            my_moveit_config ur_type:=ur10e
      - if: always() && steps.moveit.outputs.fixed != ''
        uses: actions/upload-artifact@v4
        with:
          name: srdf
          path: ${{ steps.moveit.outputs.fixed }}
```

## Elsewhere

The action builds `rr-arm`, which takes about a minute the first time and is kept after that. Any other
CI, or your own computer, can do the same with Rust:

```bash
cargo install --git https://github.com/rsasaki0109/rust_robotics rust_robotics
rr-arm my_moveit_config --check                      # ends with 1 if something is wrong, with 2 if it cannot be read
rr-arm my_moveit_config --check --fix-srdf fixed     # and writes the files without those lines
```

How it looks, what came of it for 59 published configurations and what it cannot know:
[An SRDF that misses collisions](../../docs/moveit_parity.md#an-srdf-that-misses-collisions).
