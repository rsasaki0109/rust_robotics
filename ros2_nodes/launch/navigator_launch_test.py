#!/usr/bin/env python3
"""Starts navigator.launch.py for the made-up robot of navigator_explore_test.py.

    source /opt/ros/jazzy/setup.bash
    python3 ros2_nodes/launch/navigator_launch_test.py

In a minute or so:

- good: the check drives a little, finds all in order, and the robot begins to explore
- upside down: /tf_static does not say how the laser is mounted. The check says so, and
  navigator_node is not started
"""

import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import navigator_explore_test as made_up

LAUNCH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "navigator.launch.py")


def start(case, folder):
    import rclpy
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = rclpy.create_node("made_up_robot")
    robot = made_up.Robot(node, None)
    if case == "upside down":
        # The yaw alone, without the half turn about x.
        q = robot.mount.transform.rotation
        q.x, q.y, q.z, q.w = 0.0, 0.0, math.sin(made_up.LASER[2] / 2), math.cos(made_up.LASER[2] / 2)
        robot.fixed.publish(TFMessage(transforms=[robot.mount]))
    env = {k: v for k, v in os.environ.items() if not k.startswith("NAVIGATOR_")}
    log = open(os.path.join(folder, case.replace(" ", "_") + ".log"), "w+")
    process = subprocess.Popen(
        [sys.executable, shutil.which("ros2"), "launch", LAUNCH, "robot:=other", "check:=move", "radius:=0.22",
         f"map:={folder}/{case[0]}.yaml"], env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def said():
        with open(log.name) as f:
            return f.read()

    try:
        end = time.time() + 60
        while process.poll() is None and robot.heard.get("exploration_status") != "Exploring":
            assert time.time() < end, "neither begun nor ended in 60 s"
            rclpy.spin_once(node, timeout_sec=0.02)
        text = said()
        assert robot.touched == 0, "touched a wall"
        if case == "good":
            assert process.poll() is None, "it ended"
            assert "Nothing found that would keep it from navigating" in text
            begun = robot.steps
            while robot.steps < begun + 60:
                rclpy.spin_once(node, timeout_sec=0.02)
            # It is to stop with Ctrl-C and leave the map that far.
            os.killpg(process.pid, signal.SIGINT)
            while process.poll() is None:
                assert time.time() < end + 10, "does not stop"
                rclpy.spin_once(node, timeout_sec=0.02)
            assert "process has died" not in said() and os.path.exists(f"{folder}/g.yaml"), "did not end well"
            return "checked, and exploring"
        assert "the laser turns the wrong way round" in text and "upside down" in text
        assert "navigator_node explores" not in text and "The robot stays where it is" in text
        away = math.hypot(robot.true[0] - made_up.START[0], robot.true[1] - made_up.START[1])
        assert away < 0.15 and not any(robot.wanted), f"{away:.2f} m from where it was"
        return "found, and nothing started"
    except BaseException:
        sys.stderr.write(f"--- log, {case}\n{said()[-4000:]}")
        raise
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)
        process.wait()
        node.destroy_node()
        rclpy.shutdown()


def main():
    with tempfile.TemporaryDirectory(prefix="navigator_launch_") as folder:
        for case in ("good", "upside down"):
            print(f"{case}:", start(case, folder), flush=True)


if __name__ == "__main__":
    main()
