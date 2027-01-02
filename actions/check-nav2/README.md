# Check Nav2 parameters and behavior trees on GitHub

Nav2 takes no notice of a setting whose name it does not know: a letter wrong, a name of an older version,
one level too far left, and the robot drives with the default. A value of the wrong kind, `1` for `1.0`,
keeps a server from starting, and the message names neither the file nor the line. In a behavior tree one
letter lets the drive fail, or lets the robot do something else in silence. This action looks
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
      - uses: rsasaki0109/rust_robotics/actions/check-nav2@v0.4.0
        with:
          nav2: jazzy   # or humble, kilted, lyrical
```

It finds all YAML files in the repository with parameters for a server of Nav2, and all XML files with a
tree that plans, drives or recovers with nodes of Nav2, and looks whether the trees ask for planners,
controllers, behaviors and so on that one of the parameter files has. `@main` instead of
`@v0.4.0` takes the newest.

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
| Notice | what another setting makes useless: plugins and critics that are not in a list, limits that the velocity smoother cuts off, obstacles that are marked further away than they are cleared. Also settings that are right and [make trouble on the way](../../docs/nav2_parity.md#settings-that-make-trouble-on-the-way), with what was measured and what to write instead |

In [behavior trees](../../docs/nav2_parity.md#behavior-trees) errors are what Nav2 does not take or what ends a drive: nodes and
ports that are not there, values it refuses, a planner or a behavior that no parameter file lists. If the
repository has trees for robots whose parameters are elsewhere, name the files that belong together in `files`. Warnings are what it does not mention: variables that nothing writes,
numbers read only in part, another tree used instead of yours.

Plugins and nodes that do not come with Nav2 are left alone, and so is what is only filled in at launch, such as `$(var speed)`.

## Before you change over to a newer ROS 2

```yaml
        with:
          upgrade-from: jazzy
          nav2: lyrical
```

This leaves out what is wrong already, and shows only what the new Nav2 no longer starts with or no longer
looks at, settings that mean something else there, and defaults that have changed for what the file does
not say. On your computer, `--fix` corrects what only has another name now:

```bash
rr-nav nav2_params.yaml --upgrade-from jazzy --nav2 lyrical --fix lyrical.yaml
```

## Settings

| Input | |
|---|---|
| `nav2` | the ROS 2 that Nav2 is for: `humble`, `jazzy` (if it is not given), `kilted` or `lyrical` |
| `upgrade-from` | report only what is different with `nav2` than with this one |
| `files` | parameter files and trees, one a line; all in the repository by default |
| `strict` | `true` lets warnings fail as well |
| `parameters` | for parameter files only: a table for a version that is none of these, made where that is installed with [`nav2_parameters.py`](../../scripts/parity/nav2_parameters.py) |

## Elsewhere

The action takes `rr-nav` from the release. With `@main` instead of a version it may have to build it the first time. Any other CI,
or your own computer, can do the same; [there are others for ARM, Mac and Windows](https://github.com/rsasaki0109/rust_robotics/releases/latest):

```bash
curl -L https://github.com/rsasaki0109/rust_robotics/releases/latest/download/rust_robotics-linux-x86_64.tar.gz | tar xz
export PATH="$PWD/rust_robotics-linux-x86_64:$PATH"
rr-nav nav2_params.yaml --check     # ends with 1 if Nav2 would not start, with 2 if the file cannot be read
rr-nav nav2_params.yaml --fix corrected.yaml   # writes it with what is beyond doubt corrected
rr-nav nav2_params.yaml --tune tuned.yaml      # and with what makes trouble on the way set otherwise
rr-nav nav2_params.yaml --strict    # and with 1 if something is ignored
```

How it compares with what Nav2 itself does in each version, and what came of it for 35 published files:
[Staying with Nav2](../../docs/nav2_parity.md#staying-with-nav2-is-the-file-right).
