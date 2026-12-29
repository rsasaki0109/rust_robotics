rr-nav and rr-arm, for robots that drive with Nav2 and arms that move with MoveIt.
They need no ROS and no Rust. https://github.com/rsasaki0109/rust_robotics

What is wrong with your files, before Nav2 or MoveIt ignores it or ends:

  rr-nav nav2_params.yaml --check --fix corrected.yaml
  rr-arm my_moveit_config --check --fix fixed

What will be, with a newer ROS 2 (humble, jazzy, kilted, lyrical):

  rr-nav nav2_params.yaml --upgrade-from jazzy --nav2 lyrical
  rr-arm my_moveit_config --upgrade-from jazzy --ros lyrical

And without them: a plan for an arm, a drive on a map.

  rr-arm robot.urdf --to 0.4,0.2,0.4
  rr-nav nav2_params.yaml --map map.yaml --from 0,0 --to 5,2

rr-nav --help and rr-arm --help tell the rest. The folder examples has files with
mistakes in them to try this with:

  ./rr-nav examples/nav2/nav2_params.yaml --check
  ./rr-arm examples/moveit/arm_moveit_config --check

To have them as commands, copy both to a folder in your PATH, such as ~/.local/bin.
They are not signed. If a Mac refuses to open them after a download with the browser:
xattr -d com.apple.quarantine rr-nav rr-arm

Nothing here was tried on a real robot. LICENSE.txt is the license of the programs, the
other files have those of what they are made of.
