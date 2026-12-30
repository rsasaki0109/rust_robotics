"""Memory and CPU time of our navigator_node or of Nav2 on maps of any size.

    python3 memory.py (rust|nav2|nav2-composed) SIDE [--seconds N] [--node FILE]

SIDE is the side of the square map in metres, a multiple of 20 m. Its cells
of 5 cm show the furnished offices of drive.py, one next to the other. No
simulator: a point robot follows /cmd_vel exactly and scans the map. It is
sent to the opposite corner and measured while it drives there.

Counted is everything between a localizer and /cmd_vel. `nav2-composed` runs
Nav2's servers in one process, its own way to save memory. Memory is the
proportional set size: pages shared by several processes count once.
"""

import argparse
import array
import json
import math
import os
import statistics
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from drive import NAV2, OFFICE, REPO, Processes, office

RES = 0.05
BEAMS, REACH = 360, 3.5
# Servers of navigation_launch.py that our node has no part for.
EXTRA = {"route_server", "opennav_docking", "waypoint_follower"}


def big_map(side):
    """Offices without their outer walls, inside one wall."""
    n = round(side / (OFFICE * RES))
    rows = []
    for j in range(n):
        row = []
        for i in range(n):
            tile = np.zeros((OFFICE, OFFICE), np.int8)
            for x0, y0, x1, y1 in office(100 + (j * n + i) % 16)[4:]:
                tile[y0:y1, x0:x1] = 100
            # A way around every office.
            tile[:16] = tile[-16:] = 0
            tile[:, :16] = tile[:, -16:] = 0
            row.append(tile)
        rows.append(np.hstack(row))
    cells = np.vstack(rows)
    cells[:2] = cells[-2:] = 100
    cells[:, :2] = cells[:, -2:] = 100
    return cells


def tiles(folder, cells):
    """The map in a folder of tiles, by way of files for map_server."""
    with open(os.path.join(folder, "map.pgm"), "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % cells.shape[::-1])
        f.write(np.where(cells[::-1] > 0, 0, 254).astype(np.uint8).tobytes())
    with open(os.path.join(folder, "map.yaml"), "w") as f:
        f.write(f"image: map.pgm\nmode: trinary\nresolution: {RES}\norigin: [0.0, 0.0, 0.0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    subprocess.run(["cargo", "run", "-q", "--release", "-p", "rust_robotics", "--example", "tile_map", "--",
                    os.path.join(folder, "map.yaml"), os.path.join(folder, "tiles")], cwd=REPO, check=True,
                   stdout=subprocess.DEVNULL)
    return os.path.join(folder, "tiles")


class World(Node):
    def __init__(self, cells):
        super().__init__("memory_driver")
        self.cells, self.pose, self.command, self.way = cells, [0.4, 0.4, 0.7], (0.0, 0.0), 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Twist, "/cmd_vel", self.on_command, 10)
        self.map = self.create_publisher(OccupancyGrid, "/map", latched)
        self.odom = self.create_publisher(Odometry, "/odom", 10)
        self.scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.amcl = self.create_publisher(PoseWithCovarianceStamped, "/amcl_pose", latched)
        self.goal = self.create_publisher(PoseStamped, "/goal_pose", 1)
        self.action = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf, self.fixed = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        self.fixed.sendTransform([self.transform("map", "odom", 0.0, 0.0, 0.0),
                                  self.transform("base_footprint", "base_link", 0.0, 0.0, 0.0),
                                  self.transform("base_link", "base_scan", 0.0, 0.0, 0.0)])
        m = OccupancyGrid()
        m.header.frame_id, m.info.resolution = "map", RES
        m.info.height, m.info.width = cells.shape
        m.info.origin.orientation.w = 1.0
        m.data = array.array("b", cells.tobytes())
        self.map.publish(m)
        self.create_timer(0.05, self.move)
        self.create_timer(0.2, self.look)

    def transform(self, parent, child, x, y, yaw):
        t = TransformStamped()
        t.header.frame_id, t.header.stamp, t.child_frame_id = parent, self.get_clock().now().to_msg(), child
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    def on_command(self, msg):
        self.command = (msg.linear.x, msg.angular.z)

    def move(self):
        (v, w), p = self.command, self.pose
        p[0] += 0.05 * v * math.cos(p[2])
        p[1] += 0.05 * v * math.sin(p[2])
        p[2] += 0.05 * w
        self.way += abs(0.05 * v)
        t = self.transform("odom", "base_footprint", *p)
        self.tf.sendTransform(t)
        o = Odometry(header=t.header, child_frame_id="base_footprint")
        o.pose.pose.position.x, o.pose.pose.position.y = p[:2]
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        self.odom.publish(o)

    def look(self):
        a = np.linspace(0, 2 * math.pi, BEAMS, endpoint=False)
        r = np.arange(0.12, REACH, RES / 2)
        x = self.pose[0] + np.outer(np.cos(a + self.pose[2]), r)
        y = self.pose[1] + np.outer(np.sin(a + self.pose[2]), r)
        h, w = self.cells.shape
        hit = self.cells[np.clip(y / RES, 0, h - 1).astype(int), np.clip(x / RES, 0, w - 1).astype(int)] > 0
        s = LaserScan(angle_min=0.0, angle_max=float(a[-1]), angle_increment=float(a[1]), range_min=0.12,
                      range_max=REACH, scan_time=0.2)
        s.header.frame_id, s.header.stamp = "base_scan", self.get_clock().now().to_msg()
        s.ranges = [float(v) for v in np.where(hit.any(1), r[hit.argmax(1)], math.inf)]
        self.scan.publish(s)
        m = PoseWithCovarianceStamped()
        m.header.frame_id, m.header.stamp = "map", s.header.stamp
        m.pose.pose.position.x, m.pose.pose.position.y = self.pose[:2]
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(self.pose[2] / 2), math.cos(self.pose[2] / 2)
        self.amcl.publish(m)

    def spin(self, seconds, condition=lambda: False):
        end = time.time() + seconds
        while time.time() < end and not condition():
            rclpy.spin_once(self, timeout_sec=0.02)
        return condition()


def usage(groups):
    """{pid: (name, PSS in MB, CPU seconds)} of the processes in the groups."""
    found = {}
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            if os.getpgid(int(pid)) not in groups:
                continue
            with open(f"/proc/{pid}/cmdline") as f:
                command = f.read().split("\0")
            name = os.path.basename(command[0])
            if name.startswith("python"):  # ros2 launch only waits
                continue
            with open(f"/proc/{pid}/smaps_rollup") as f:
                pss = next(int(line.split()[1]) for line in f if line.startswith("Pss:")) / 1024
            with open(f"/proc/{pid}/stat") as f:
                stat = f.read().rsplit(")", 1)[1].split()
            found[pid] = (name, pss, (int(stat[11]) + int(stat[12])) / os.sysconf("SC_CLK_TCK"))
        except (OSError, StopIteration):
            pass
    return found


def main():
    args = argparse.ArgumentParser()
    args.add_argument("stack", choices=("rust", "nav2", "nav2-composed"))
    args.add_argument("side", type=int)
    args.add_argument("--tiles", action="store_true", help="our node reads the map from disk, tile by tile")
    args.add_argument("--seconds", type=float, default=30)
    args.add_argument("--node", default=os.path.join(REPO, "ros2_nodes/navigator_node/target/release/navigator_node"))
    args = args.parse_args()
    folder = tempfile.mkdtemp(prefix=f"memory_{args.stack}_")
    print("logs in", folder, file=sys.stderr)
    pro, world = Processes(folder), None
    try:
        rclpy.init()
        world = World(big_map(args.side))
        ros2 = subprocess.check_output(["which", "ros2"], text=True).strip()
        if args.stack == "rust":
            settings = {"NAVIGATOR_ROBOT_RADIUS": "0.25", "NAVIGATOR_LASER_X": "0"}
            if args.tiles:
                settings["NAVIGATOR_MAP_TILES"] = tiles(folder, world.cells)
            pro.start("navigator", [args.node], settings)
            ready = world.spin(60, lambda: world.goal.get_subscription_count() > 0)
        else:
            extra = []
            if args.stack == "nav2-composed":
                pro.start("container", [os.path.join(os.path.dirname(os.path.dirname(ros2)), "lib",
                          "rclcpp_components", "component_container_isolated"), "--ros-args",
                          "-r", "__node:=nav2_container",
                          "--params-file", os.path.join(NAV2, "params", "nav2_params.yaml")])
                world.spin(3)
                extra = ["use_composition:=True", "container_name:=nav2_container"]
            pro.start("nav2", [sys.executable, ros2, "launch", "nav2_bringup", "navigation_launch.py",
                               "use_sim_time:=false", *extra])
            ready = world.spin(60, world.action.server_is_ready)
        if not ready:
            raise RuntimeError("the stack did not come up")
        world.spin(15)
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.pose.position.x = goal.pose.position.y = args.side - 0.4
        goal.pose.orientation.w = 1.0
        groups, samples, first = {p.pid for p in pro.running}, [], None
        for _ in range(20):
            if args.stack == "rust":
                world.goal.publish(goal)
            else:
                world.action.send_goal_async(NavigateToPose.Goal(pose=goal))
            if world.spin(10, lambda: world.way > 0.1):
                break
        else:
            raise RuntimeError("the robot does not move")
        world.way, begin, first = 0.0, time.time(), usage(groups)
        while time.time() < begin + args.seconds:
            world.spin(2)
            samples.append(usage(groups))
        cpu = {name: 100 * (samples[-1][p][2] - s) / (time.time() - begin) for p, (name, _, s) in first.items()}
        pss = {name: statistics.median(s[p][1] for s in samples) for p, (name, _, _) in first.items()}
        needed = [n for n in pss if n not in EXTRA]
        print(json.dumps({
            "stack": args.stack + " tiles" * args.tiles, "side": args.side, "processes": len(pss), "metres": round(world.way, 1),
            "MB": round(sum(pss.values()), 1), "MB without extras": round(sum(pss[n] for n in needed), 1),
            "MB at most": round(max(sum(v[1] for v in s.values()) for s in samples), 1),
            "CPU %": round(sum(cpu.values()), 1), "CPU % without extras": round(sum(cpu[n] for n in needed), 1)}))
    finally:
        pro.stop()
        if world:
            world.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
