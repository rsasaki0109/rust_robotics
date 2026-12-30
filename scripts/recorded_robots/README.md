# The check of a robot, on records of real robots

Tries [`robot_check.py --bag`](../../docs/ros2_integration.md#is-the-robot-ready) on records that others made with
real robots and published: as they are, and with one fault put into each. Results are in the link above.

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/recorded_robots/fetch.py FOLDER    # 9 GB go by, 0.9 GB stay; the names of single records can follow
python3 scripts/recorded_robots/judge.py FOLDER    # 3 minutes on 4 cores
python3 scripts/recorded_robots/truth.py FOLDER    # the faults in the records of the Pioneer, by motion capture
```

- 13 faults are put in by changing what the check reads: transforms, odometry, time stamps. For a fault that a record
  cannot show, such as the place of the laser with a robot that only turns on the spot, it has to say that it could not
  check it; that is counted on its own.
- `toru1` to `tum2` were used to improve the check, `pr2d` to `tum4` were looked at only afterwards. They are other
  drives of the same robots, though, not other robots.
- Of the longer records only the first part is read.

The data is not part of this repository:

- `toru`: a robot of Magazino with two lasers, from <https://github.com/magazino/cartographer_magazino>.
- `pr2`: J. Mason, B. Marthi, "An Object-Based Semantic World Model for Long-Term Change Detection and Semantic
  Querying", IROS 2012. Both are listed, with their licences, at
  <https://google-cartographer-ros.readthedocs.io/en/latest/data.html>.
- `tum`: J. Sturm, N. Engelhard, F. Endres, W. Burgard, D. Cremers, "A Benchmark for the Evaluation of RGB-D SLAM
  Systems", IROS 2012, <https://cvg.cit.tum.de/data/datasets/rgbd-dataset>, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
