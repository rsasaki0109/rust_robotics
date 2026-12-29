`rr-nav` and `rr-arm` find what is wrong in the files for Nav2 and MoveIt, and correct them. They need neither Rust nor ROS:

```bash
curl -L https://github.com/rsasaki0109/rust_robotics/releases/latest/download/rust_robotics-linux-x86_64.tar.gz | tar xz
cd rust_robotics-linux-x86_64
./rr-nav examples/nav2/nav2_params.yaml --check
./rr-arm examples/moveit/arm_moveit_config --check
```

- `rust_robotics-linux-x86_64.tar.gz` and `rust_robotics-linux-aarch64.tar.gz` (Jetson, Raspberry Pi with 64 bits): Ubuntu 20.04 or newer, and others with glibc 2.28
- `rust_robotics-macos.tar.gz`: Macs of both kinds
- `rust_robotics-windows-x86_64.zip`: Windows 10 or newer

What is new: [CHANGELOG.md](https://github.com/rsasaki0109/rust_robotics/blob/main/CHANGELOG.md). Nothing here was tried on a real robot.
