# Check Nav2 parameters on GitHub

Nav2 takes no notice of a setting whose name it does not know: a letter wrong, a name of an older version,
one level too far left, and the robot drives with the default. A value of the wrong kind, `1` for `1.0`,
keeps a server from starting, and the message names neither the file nor the line. This action looks
at that whenever something changes, and marks the line. It needs no ROS.

```yaml
# .github/workflows/nav2.yml
name: Nav2 parameters
on: [push, pull_request]

permissions:
  contents: read

jobs:
  check:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v4
      - uses: rsasaki0109/rust_robotics/actions/check-nav2@main
```

It finds all YAML files in the repository with parameters for a server of Nav2. To stay with one
version, write the hash of a commit instead of `main`.

```text
Nav2 does not start with these:
  line 8, controller_server FollowPath.desired_linear_vel: 1 is a whole number, and it has to be a number with a point: 1.0; the node does not start
Nav2 takes no notice of these, and does not say so:
  line 9, controller_server FollowPath.lookahed_dist: Nav2 has no such setting, it is lookahead_dist
```

## What it says

| | |
|---|---|
| Error | values of the wrong kind, lists of whole numbers and others mixed, names without a value, plugins and critics that there are not, what a section lacks |
| Warning | names that Nav2 does not know, or not in that place; settings that are there twice; nodes with another name than Nav2's |
| Notice | what another setting makes useless: plugins and critics that are not in a list, limits that the velocity smoother cuts off, obstacles that are marked further away than they are cleared |

Plugins that do not come with Nav2 are left alone, and so is what is only filled in at launch, such as `$(var speed)`.

## Settings

| Input | |
|---|---|
| `files` | parameter files, one a line; all in the repository by default |
| `strict` | `true` lets warnings fail as well |
| `parameters` | a table for another version than Nav2 1.3.14 of ROS 2 Jazzy, made where that is installed with [`nav2_parameters.py`](../../scripts/parity/nav2_parameters.py) |

## Elsewhere

The action builds `rr-nav` the first time and keeps it after that. Any other CI, or your own
computer, can do the same with Rust:

```bash
cargo install --git https://github.com/rsasaki0109/rust_robotics rust_robotics
rr-nav nav2_params.yaml --check     # ends with 1 if Nav2 would not start, with 2 if the file cannot be read
rr-nav nav2_params.yaml --fix corrected.yaml   # writes it with what is beyond doubt corrected
rr-nav nav2_params.yaml --strict    # and with 1 if something is ignored
```

How it compares with what Nav2 does with 885 cases, and what came of it for 35 published files:
[Staying with Nav2](../../docs/nav2_parity.md#staying-with-nav2-is-the-file-right).
