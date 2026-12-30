# Dataset ingestion and VIO replay

RustRobotics reads the standard extracted layouts of the
[EuRoC MAV datasets](https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets)
and the [KITTI odometry benchmark](https://www.cvlibs.net/datasets/kitti/eval_odometry.php).
Dataset archives are not redistributed by this repository.

## EuRoC

Pass either the sequence directory or its `mav0` directory to
`EurocDataset::load`. The loader reads:

```text
MH_01_easy/
└── mav0/
    ├── cam0/
    │   ├── data.csv
    │   ├── data/*.png
    │   └── sensor.yaml
    ├── imu0/
    │   ├── data.csv
    │   └── sensor.yaml
    └── state_groundtruth_estimate0/data.csv  # optional
```

It validates increasing timestamps, parses camera intrinsics, resolution and
the camera/IMU `T_BS` transforms, and exposes efficient IMU interval slices.
IMU samples are transformed into the body frame before preintegration,
including centripetal and tangential acceleration caused by a non-zero sensor
lever arm. A missing legacy `imu0/sensor.yaml` falls back to an identity
transform. Images remain paths so applications can choose their own decoder.
RustRobotics includes a PNG-based sparse frontend CLI:

```bash
cargo run --release -p rust_robotics \
  --example generate_euroc_feature_tracks \
  --no-default-features --features slam -- \
  /datasets/EuRoC/MH_01_easy
```

The frontend distributes Shi-Tomasi corners, tracks them with pyramidal
Lucas-Kanade optical flow, applies a forward/backward consistency check, and
triangulates persistent tracks from the metric IMU-predicted camera
trajectory. Only the first ground-truth state initializes pose, velocity and
IMU biases. Existing sidecars are never replaced unless `--force` is passed.
Use `--output DIR` to write elsewhere and `--max-features N` to adjust the
per-frame cap.

The offline VIO example consumes generated or externally extracted tracks
from this optional sidecar:

```text
mav0/rust_robotics/
├── landmarks.csv     # landmark_id,x,y,z
└── observations.csv  # timestamp_ns,landmark_id,u,v
```

Landmark IDs must be contiguous and zero-based. Observation timestamps must
match `cam0/data.csv`. A different frontend can export the same interchange
format without coupling the SLAM crate itself to an image library.

```bash
# Checked-in miniature replay
cargo run -p rust_robotics --example headless_euroc_vio \
  --no-default-features --features slam

# Extracted sequence after running generate_euroc_feature_tracks
cargo run --release -p rust_robotics --example headless_euroc_vio \
  --no-default-features --features slam -- /datasets/EuRoC/MH_01_easy
```

The replay uses ground truth only for the initial state and acceptance report.
Later ground-truth states are not optimizer inputs:

```text
EuRoC IMU + T_BS ──> lever-arm correction ──> bias-aware preintegration
feature tracks ─────────────────────────────> camera/landmark BA (Schur)
BA poses + IMU factors ─────────────────────> navigation-state/bias refinement
IMU relative edges + visual closure ────────> block-sparse SE(3) pose graph
```

## KITTI odometry

`KittiOdometryDataset::load(root, "00")` reads the official layout:

```text
dataset/
├── poses/00.txt
└── sequences/00/
    ├── calib.txt
    ├── times.txt
    ├── image_0/ ... image_3/
    └── velodyne/*.bin
```

The API exposes image/LiDAR paths, 3×4 camera projections,
Velodyne-to-camera calibration, timestamps and optional ground-truth poses.
`read_velodyne` decodes the official little-endian `(x, y, z, reflectance)`
float32 tuples.

Checked-in fixtures contain only original synthetic numeric rows in the
official layouts; they do not copy dataset imagery or measurements.

## CARMEN 2D laser logs (SLAM benchmark)

`rust_robotics_slam::carmen` reads the `FLASER` and `ROBOTLASER1` lines of
CARMEN logs, the format of the classic 2D laser datasets (Intel Research Lab,
Freiburg 079 / campus, MIT Killian Court, ACES). `FLASER` has no beam
geometry, so the CARMEN front-laser convention is used (`-π/2`, `π / n`).

`rust_robotics_slam::slam_benchmark` implements the relative-pose metric of
Kümmerle et al., "On measuring the accuracy of SLAM algorithms" (2009): each
relation `t_i t_j x y z roll pitch yaw` is a verified relative pose, and the
error of an estimate is `(x_i⁻¹ ⊕ x_j) ⊖ δ*_ij`, averaged separately for
translation and rotation (absolute and squared). It is frame-independent, so
any trajectory can be scored.

```bash
# Real data: download a log and its relations from the benchmark page
# (http://ais.informatik.uni-freiburg.de/slamevaluation/datasets.php), then
cargo run --release -p rust_robotics --example carmen_lidar_slam \
  --no-default-features --features slam -- intel.clf intel.relations --map intel_map.png

# No arguments: a synthetic 180° front-laser corridor-loop log is generated,
# written as CARMEN text, parsed back, and scored (this runs in CI).
cargo run -p rust_robotics --example carmen_lidar_slam --no-default-features --features slam
```

Synthetic run (978 scans, 61 relations: local 2 m relations plus loop
relations):

| estimator | translation error \[m\] | rotation error \[deg\] |
| --- | ---: | ---: |
| odometry | 2.58 ± 5.05 | 19.9 ± 34.4 |
| scan-to-map | 0.057 ± 0.091 | 0.45 ± 0.64 |
| graph SLAM | 0.015 ± 0.017 | 0.14 ± 0.12 |

Real logs, default configuration, translation error \[m\] / rotation error
\[deg\] (mean absolute):

| log | scans | odometry | scan-to-map | graph SLAM | run time |
| --- | ---: | ---: | ---: | ---: | ---: |
| Freiburg 079 | 4934 | 6.51 / 30.3 | 0.76 / 3.6 | **0.052 / 0.92** | 11 s |
| MIT CSAIL | 1988 | 1.68 / 5.1 | 0.18 / 2.3 | **0.052 / 1.38** | 5 s |
| Intel Research Lab | 13631 | 7.37 / 39.2 | 0.34 / 1.7 | **0.017 / 0.45** | 17 s |
| ACES | 7374 | 0.55 / 2.3 | 0.23 / 1.0 | **0.040 / 0.50** | 4 s |
| MIT Killian Court (not measured again) | 17480 | 50.3 / 9.3 | 15.9 / 7.7 | 7.4 / 5.4 | 60 s |

- ACES used to fail (0.55 / 1.4): after a long round trip the estimate was
  15 to 25 m off, and loops were only looked for within 4 m. The wide search
  (`loop_drift_rate`) finds them. It was developed on ACES. There, heading
  windows (`loop_yaw_drift_rate`) from 0.0025 to 0.008 rad/m give the same
  result; 0.002 misses the loops.
- Killian Court was not looked at until the settings were fixed. The wide
  search halves the error there (15.4 / 8.5 without it; 7.5 / 5.4 on the first
  look, before an ambiguity check was added for `headless_lidar_aliasing`), but the **map is
  still wrong**: some revisits are 90 to 120 m off, beyond
  `loop_wide_radius`. Raising that to 150 m (with
  `loop_drift_rate` 0.15) made the error worse, 13.2 / 9.0.
- Outdoors it does not work: on the Freiburg clinic log (6917 scans of a
  campus with trees and few walls, 40 s) graph SLAM is at 2.35 / 4.6, worse
  than odometry alone (0.63 / 0.6).
- Intel used to take about half an hour and Freiburg 5 minutes. Nearly all of
  it was a dense linear solve in the pose-graph optimizer; the block-sparse
  Cholesky solver that replaced it gives the same errors.

### The other side of a wall

Three faults in the graph SLAM were mended since the first measurements, all found while exploring simulated
offices. The first four logs were measured again after that, Killian Court was not:

| graph SLAM, error as above | before | now |
| --- | ---: | ---: |
| Freiburg 079 | **0.049** / **0.85** | 0.052 / 0.92 |
| MIT CSAIL | **0.036** / **0.91** | 0.052 / 1.38 |
| Intel Research Lab | 0.024 / 0.48 | **0.017** / **0.45** |
| ACES | 0.047 / **0.50** | **0.040** / **0.50** |

- Scans were laid on the nearest wall, whichever side of it had been seen. A room next to the corridor pulled
  the map by up to the thickness of the wall whenever a place was recognized. Now surfaces that face away from
  the scanner are left out.
- A place that looks alike could be taken for one nearby, with a correction of 2.5 m after a few metres of way.
  Now a correction may not be larger than what `loop_drift_rate` allows for the way, and 0.3 m.
- In a doorway, where a scanner that does not see far has little in view, a few bad points decided how far the
  robot had come, wrong by up to 0.5 m. Now the odometry counts for more along the direction that the walls say
  little about.

MIT CSAIL is worse by chance rather than by one of these: with the odometry's weight in the last one between 0 and 1 its error
jumps between 0.036 and 0.057 m, up and down. We left the weight as it came out best in the simulated flat with two rooms.

On five recorded drives through simulated offices the corrected trajectory was off by 0.008 m instead of
0.050 m on average. On every fifth scan of the real Intel log, from
[this repository](https://github.com/1988kramer/intel_dataset), the walls of the map cover 24 % fewer cells of
5 cm (18 % with `deferred_optimization`), and corridors that were on it twice are there once. (Measured before the third.)

It is not better everywhere: on the loop of `headless_lidar_loop_closure`, whose walls have one side only, the
nodes are off by 0.022 m; the gallery said 0.012 m before.

The defaults (0.1–25 m usable range, a scan processed every 0.1 m / 0.05 rad)
are starting points, not tuned values. `--occupancy map.pgm --scans
scans.json` also writes a `map_server`-style map and the scans at their
optimized poses.
