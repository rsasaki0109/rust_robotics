#!/usr/bin/env python3
"""Lets locator_node make a map and find a robot on it, while this test drives the robot.

    source /opt/ros/jazzy/setup.bash
    cargo build --release --manifest-path ros2_nodes/navigator_node/Cargo.toml
    python3 ros2_nodes/launch/locator_test.py

The robot is the one of navigator_explore_test.py: its wheels slip, and its laser hangs upside down. In
about three minutes, by locator.launch.py:

- map: there is none yet. The robot is driven through three rooms, and the map shows them
- place: a new start in another room. Nobody says where the robot is; it is found on the way, is carried
  off to another room, and is found again
- mend: the map lacks a room and shows a shelf that is not there. It is gone on with while the robot is
  driven: the new one is right, and the old one stays as it was. A new map that is there is not overwritten
- server: the map comes from a map server, and somebody says where the robot is
"""

import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

import navigator_explore_test as made_up

LAUNCH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "locator.launch.py")
ROUND = [(2.5, 1.2), (3.2, 1.2), (5.0, 1.3), (6.75, 1.3), (6.75, 3.5), (7.0, 3.8), (6.75, 3.3), (6.75, 1.3),
         (4.6, 1.3), (3.0, 1.3), (3.0, 4.0), (1.2, 4.2)]
SHELF = (2.4, 2.9, 3.2, 3.3)


class Robot(made_up.Robot):
    """Sends its odometry as a transform, and goes where the test says."""

    def __init__(self, node, start):
        from geometry_msgs.msg import PoseWithCovarianceStamped

        self.ready = False
        super().__init__(node, None)
        self.true, self.tf_out = list(start), node.create_publisher(self.fixed.msg_type, "/tf", 100)
        self.reports, self.ready = [], True
        from std_msgs.msg import String
        node.create_subscription(String, "/localization_status",
                                 lambda m: self.on_text("localization_status", m.data), self.maps.qos_profile)
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.reports.append, 10)

    def on_twist(self, m):
        raise AssertionError("locator_node is not to drive")

    def on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == "map":
                assert t.child_frame_id == "odom", t
                self.tf = (t.transform.translation.x, t.transform.translation.y,
                           2 * math.atan2(t.transform.rotation.z, t.transform.rotation.w))

    def tick(self):
        if not self.ready:
            return
        super().tick()
        from geometry_msgs.msg import TransformStamped
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = "odom", "base_link"
        t.transform.translation.x, t.transform.translation.y = self.told[:2]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.told[2] / 2), math.cos(self.told[2] / 2)
        self.tf_out.publish(self.fixed.msg_type(transforms=[t]))

    def go(self, x, y):
        """Towards this place; whether it is there."""
        dx, dy = x - self.true[0], y - self.true[1]
        ahead = math.remainder(math.atan2(dy, dx) - self.true[2], math.tau)
        there = math.hypot(dx, dy) < 0.12
        self.wanted = [0.0, 0.0] if there else [0.4 if abs(ahead) < 0.3 else 0.0, max(-1.2, min(1.2, 2.5 * ahead))]
        return there


def spoil(map_file, to):
    """The map without the room at the upper right, and with a shelf where there is none."""
    cells, origin, res = made_up.read_map(map_file)
    cells = cells.copy()

    def part(x0, y0, x1, y1):
        i = [round((x - made_up.START[0] - origin[0]) / res) for x in (x0, x1)]
        j = [round((y - made_up.START[1] - origin[1]) / res) for y in (y0, y1)]
        return slice(max(j[0], 0), j[1]), slice(max(i[0], 0), i[1])

    cells[part(4.1, 2.65, 9.0, 6.0)] = -1
    cells[part(*SHELF)] = 100
    grey = np.where(cells < 0, 205, np.where(cells > 50, 0, 254)).astype(np.uint8)
    with open(to + ".pgm", "wb") as f:
        f.write(f"P5\n{cells.shape[1]} {cells.shape[0]}\n255\n".encode() + grey[::-1].tobytes())
    with open(to + ".yaml", "w") as f:
        f.write(f"image: {os.path.basename(to)}.pgm\nresolution: {res}\norigin: [{origin[0]}, {origin[1]}, 0.0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    return part


def bytes_of(name):
    return [open(name + end, "rb").read() for end in (".yaml", ".pgm")]


def run(case, folder):
    import rclpy
    from lifecycle_msgs.srv import GetState

    map_file = os.path.join(folder, "flat.yaml")
    old, new = os.path.join(folder, "old"), os.path.join(folder, "new")
    if case == "mend":
        spoil(map_file, old)
        before = bytes_of(old)
    maps = {"server": [], "mend": [f"map:={old}.yaml", f"new_map:={new}.yaml"]}.get(case, [f"map:={map_file}"])
    env = {k: v for k, v in os.environ.items() if not k.startswith("NAVIGATOR_")}
    rclpy.init()
    node = rclpy.create_node("made_up_robot")
    asks = node.create_client(GetState, "/amcl/get_state")
    robot = Robot(node, made_up.START if case in ("map", "mend") else (6.6, 3.6, 2.0))
    log = open(os.path.join(folder, case + ".log"), "w+")
    command = [sys.executable, shutil.which("ros2"), "launch", LAUNCH]
    process = subprocess.Popen(command + maps, env=env, stdout=log,
                               stderr=subprocess.STDOUT, start_new_session=True)

    def until(condition, limit, what):
        end = time.time() + limit
        while not condition():
            assert process.poll() is None, f"it ended with {process.returncode}"
            assert time.time() < end, f"no {what} in {limit} s; {robot.heard} at {robot.true}"
            rclpy.spin_once(node, timeout_sec=0.02)

    def drive(ways):
        for p in ways:
            until(lambda: robot.go(*p), 30, f"arrival at {p}")

    def is_active():
        answer = asks.call_async(GetState.Request())
        until(answer.done, 10, "answer in the place of AMCL")
        return answer.result().current_state.label == "active"

    status = lambda: robot.heard.get("localization_status", "")
    try:
        if case == "map":
            until(lambda: robot.tf is not None, 20, "transform")
            drive(ROUND)
            told = math.hypot(robot.true[0] - made_up.START[0] - robot.told[0],
                              robot.true[1] - made_up.START[1] - robot.told[1])
            assert status() == "Mapping", status()
            worst, said = max(robot.off), f"the odometry was off by {told:.2f} m"
        elif case == "mend":
            until(lambda: status() in ("Searching", "Mapping"), 20, "status")
            drive(ROUND[:3])
            assert status() == "Mapping", status()
            robot.off.clear()
            drive(ROUND[3:])
            worst, said = max(robot.off), "the map was mended"
        elif case == "place":
            until(lambda: "Searching" in status(), 20, "status")
            drive([(6.75, 3.3), (6.75, 1.3), (5.0, 1.3)])
            until(lambda: status() == "Found", 5, "place")
            robot.off.clear()
            drive([(4.6, 1.3), (3.0, 1.3)])
            worst = max(robot.off)
            assert len(robot.reports) > 5 and robot.reports[-1].header.frame_id == "map"
            # Carried off, with its wheels standing.
            robot.true[:] = [6.6, 3.6, 0.3]
            robot.statuses.clear()
            drive([(6.75, 3.3), (6.75, 1.3), (5.0, 1.3), (6.5, 1.3), (5.0, 1.3)])
            assert status() == "Found", status()
            log.seek(0)
            assert "from where it was taken to be" in log.read(), "it did not notice"
            robot.off.clear()
            drive([(4.6, 1.3), (3.0, 1.3)])
            worst = max(worst, *robot.off)
            said = "found, and found again"
        else:
            until(lambda: status() == "WaitingForMap" and asks.service_is_ready(), 20, "status")
            assert not is_active(), "it is ready without a map"
            made_up.publish_map(robot, map_file)
            until(lambda: "Searching" in status() or status() == "Found", 10, "search")
            p = robot.kinds[5]()
            p.header.frame_id = "map"
            p.header.stamp = node.get_clock().now().to_msg()
            p.pose.pose.position.x = robot.true[0] - made_up.START[0] + 0.2  # by hand, so not quite right
            p.pose.pose.position.y = robot.true[1] - made_up.START[1] - 0.1
            yaw = robot.true[2] + 0.1
            p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            robot.poses.publish(p)
            until(lambda: status() == "Found" and robot.tf is not None, 5, "place that was told")
            until(lambda: robot.reports, 5, "/amcl_pose")
            assert is_active(), "it is not ready"
            end = robot.steps + 20
            until(lambda: robot.steps > end, 5, "step")
            robot.off.clear()
            drive([(6.75, 3.3), (6.75, 1.3), (5.0, 1.3)])
            worst, said = max(robot.off), "told"
        assert worst < 0.15, f"off by {worst:.2f} m"
        for topic in ("/cmd_vel", "/planned_path"):
            assert node.count_publishers(topic) == 0, f"it sends {topic}"
        assert node.count_subscribers("/goal_pose") == 0, "it takes goals"
        os.killpg(process.pid, signal.SIGINT)
        process.wait(15)
        if case == "map":
            made_up.check_map(map_file)
        if case == "mend":
            made_up.check_map(new + ".yaml")
            cells, _, _ = made_up.read_map(new + ".yaml")
            left = (cells[spoil(new + ".yaml", os.path.join(folder, "scratch"))(*SHELF)] > 50).mean()
            assert left < 0.02, f"{left:.0%} of the shelf that is gone is still on the map"
            assert bytes_of(old) == before, "the old map has changed"
            again = subprocess.run(command + maps, env=env, capture_output=True, text=True, timeout=30)
            assert "is not overwritten" in again.stdout + again.stderr, again.stdout + again.stderr
        return f"{said}; pose off by {worst:.2f} m at most"
    except BaseException:
        log.seek(0)
        sys.stderr.write(f"--- log, {case}\n{log.read()[-4000:]}")
        raise
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)
        process.wait()
        node.destroy_node()
        rclpy.shutdown()


def main():
    with tempfile.TemporaryDirectory(prefix="locator_test_") as folder:
        for case in ("map", "place", "mend", "server"):
            print(f"{case}:", run(case, folder), flush=True)


if __name__ == "__main__":
    main()
