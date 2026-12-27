# rust_robotics

Umbrella crate for the RustRobotics workspace. It exposes feature-gated re-exports
for planning, localization, mapping, SLAM, control, manipulation, and visualization
crates, and a `Navigator` that takes a map, laser scans and goals and gives velocity
commands (features `planning` and `control`).

```toml
[dependencies]
rust_robotics = { git = "https://github.com/rsasaki0109/rust_robotics" }
```

```rust
use rust_robotics::planning::{AStarConfig, AStarPlanner};
use rust_robotics::localization::{EKFConfig, EKFLocalizer};
```

It comes with `rr-arm`, which sets up motion planning for an arm from its URDF, xacro
or MoveIt configuration, without ROS:

```bash
cargo install --git https://github.com/rsasaki0109/rust_robotics rust_robotics
rr-arm robot.urdf --to 0.4,0.2,0.4
rr-arm my_moveit_config --check
```

Project site: https://rsasaki0109.github.io/rust_robotics/

Repository: https://github.com/rsasaki0109/rust_robotics
