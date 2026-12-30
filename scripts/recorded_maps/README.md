# Drives in recorded 3D maps

Drives a simulated robot through 3D maps that others recorded and published, and compares
with what they say is there. Results: [docs/nav2_parity.md](../../docs/nav2_parity.md#on-recorded-maps).

```bash
python scripts/recorded_maps/run.py fetch FOLDER    # 0.8 GB on disk; took 9 minutes here
python scripts/recorded_maps/run.py drive FOLDER    # 18 drives, 3 minutes on 4 cores
python scripts/recorded_maps/run.py replay FOLDER   # what a real lidar saw along the way of a real robot
python scripts/recorded_maps/run.py kerbs FOLDER    # how much of the kerbs, stairs and road is called free
```

Needs Python with numpy, Rust, and 1 GB of disk and memory. For your own map see the top of
`crates/rust_robotics/examples/headless_recorded_map.rs`.

The data is not part of this repository. Both sets are under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/):

- Streets: J. Balado Frias, L. Díaz Vilariño, P. Arias, H. González-Jorge, "Automatic classification
  of urban ground elements from mobile laser scanning data", <https://zenodo.org/records/23724440>.
- Building and garage: F. Martín Rico and others, "NavMap: dataset and experiments of Representing
  Navigable Surfaces for Mobile Robots", <https://zenodo.org/records/23434551>. The garage is a
  simulation, the building is recorded.
