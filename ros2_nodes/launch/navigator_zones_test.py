#!/usr/bin/env python3
"""Runs navigator_node with zones, a footprint and parameters made for Nav2, on a made-up robot in ROS 2.

    source /opt/ros/jazzy/setup.bash
    cargo build --release --manifest-path ros2_nodes/navigator_node/Cargo.toml
    python3 ros2_nodes/launch/navigator_zones_test.py

Six drives at the same time, each in a ROS domain of its own:

- none: without zones the robot goes straight on, so that the others mean something
- zones: it goes round a zone to keep out of (a PNG mask), whole, and keeps to the
  limit in a slow one (a PGM mask), braking before it
- closed: a zone shuts the way; the robot stays out and says which zone it is
- long: a robot 1 m long goes through a door 0.7 m wide, which is too narrow for it
  across, and no corner touches a wall
- nav2: the same robot, from nothing but a nav2_params.yaml: its corners, its limit of
  0.3 m/s and the topics of its scans and odometry are in there
- broken: a mask is missing; the node ends instead of driving
"""

import argparse
import math
import os
import signal
import struct
import subprocess
import sys
import tempfile
import time
import zlib

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
NODE = os.path.join(REPO, "ros2_nodes/navigator_node/target/release/navigator_node")
RES, WIDTH, HEIGHT = 0.05, 160, 80  # 8 m x 4 m
RADIUS, DT, BEAMS, RANGE = 0.22, 0.05, 360, 8.0
START, GOAL = (1.0, 2.0, 0.0), (7.0, 2.0)
KEEP_OUT = (2.6, 1.6, 3.4, 3.95)
SLOW, LIMIT = (4.6, 0.0, 6.0, 4.0), 0.2  # 40 % of 0.5 m/s
CLOSED = (3.0, 0.0, 3.6, 4.0)
DOOR, WALL_X = (1.0, 1.7), (3.8, 4.0)
FOOTPRINT = [[0.5, 0.2], [0.5, -0.2], [-0.5, -0.2], [-0.5, 0.2]]
CASES = ["none", "zones", "closed", "long", "nav2", "broken"]
NAV2_LIMIT, NAV2_ODOM, NAV2_SCAN = 0.3, "/wheels/odom", "/front/scan"
NAV2_PARAMS = f"""
bt_navigator:
  ros__parameters:
    odom_topic: {NAV2_ODOM}
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      vx_max: 0.5
      critics: [
        "ConstraintCritic", "CostCritic"]
velocity_smoother:
  ros__parameters:
    max_velocity: [{NAV2_LIMIT}, 0.0, 1.0]
local_costmap:
  local_costmap:
    ros__parameters:
      footprint: "{FOOTPRINT}"
      plugins: ["obstacle_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        observation_sources: scan
        scan:
          topic: {NAV2_SCAN}
          data_type: "LaserScan"
"""


def inside(area):
    x, y = np.meshgrid((np.arange(WIDTH) + 0.5) * RES, (np.arange(HEIGHT) + 0.5) * RES)
    return (x >= area[0]) & (y >= area[1]) & (x < area[2]) & (y < area[3])


def write_mask(folder, name, area, shade, kind):
    """The image, 255 outside, the YAML of the map server, and the two nodes for Nav2."""
    pixels = np.where(inside(area), shade, 255).astype(np.uint8)[::-1]
    image = os.path.join(folder, name + (".png" if kind == 0 else ".pgm"))
    with open(image, "wb") as f:
        if kind == 0:
            def chunk(tag, data):
                return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))

            size = struct.pack(">IIBBBBB", WIDTH, HEIGHT, 8, 0, 0, 0, 0)
            rows = b"".join(b"\0" + row.tobytes() for row in pixels)
            f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", size) + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))
        else:
            f.write(b"P5\n%d %d\n255\n" % (WIDTH, HEIGHT) + pixels.tobytes())
    with open(os.path.join(folder, name + ".yaml"), "w") as f:
        f.write(f"image: {os.path.basename(image)}\nmode: scale\nresolution: {RES}\norigin: [0.0, 0.0, 0.0]\n"
                "negate: 0\noccupied_thresh: 1.0\nfree_thresh: 0.0\n")
    return f"""
{name}_info_server:
  ros__parameters:
    type: {kind}
    filter_info_topic: "/{name}_info"
    mask_topic: "/{name}_mask"
    base: 0.0
    multiplier: 1.0
{name}_mask_server:
  ros__parameters:
    topic_name: "/{name}_mask"
    yaml_filename: "{name}.yaml"
"""


def drive(case, node_path):
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    with tempfile.TemporaryDirectory(prefix="navigator_zones_") as folder:
        text = ""
        if case in ("zones", "broken"):
            text = write_mask(folder, "keepout", KEEP_OUT, 0, 0) + write_mask(folder, "speed", SLOW, 153, 1)
        if case == "closed":
            text = write_mask(folder, "keepout", CLOSED, 0, 0)
        if case == "broken":
            os.remove(os.path.join(folder, "speed.pgm"))
        env = {**os.environ, "NAVIGATOR_LASER_X": "0"}
        env.pop("NAVIGATOR_ZONES", None)
        env.pop("NAVIGATOR_FOOTPRINT", None)
        env.pop("NAVIGATOR_NAV2_PARAMS", None)
        if case == "nav2":
            env["NAVIGATOR_NAV2_PARAMS"] = os.path.join(folder, "nav2_params.yaml")
            with open(env["NAVIGATOR_NAV2_PARAMS"], "w") as f:
                f.write(NAV2_PARAMS)
        if case == "long":
            env["NAVIGATOR_FOOTPRINT"] = str(FOOTPRINT)
        if text:
            env["NAVIGATOR_ZONES"] = os.path.join(folder, "params.yaml")
            with open(env["NAVIGATOR_ZONES"], "w") as f:
                f.write(text)
        log = open(os.path.join(folder, "log"), "w+b")
        process = subprocess.Popen([node_path], env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            if case == "broken":
                code = process.wait(10)
                log.seek(0)
                said = log.read().decode()
                assert code != 0 and "speed.pgm" in said, f"ended with {code}: {said}"
                return "ended at once and named the file"
            rclpy.init()
            return follow(case, process, rclpy, PoseStamped, PoseWithCovarianceStamped, Twist, OccupancyGrid,
                          Odometry, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), LaserScan, String)
        except BaseException:
            log.seek(0)
            sys.stderr.write(f"--- log of navigator_node, {case}\n" + log.read().decode(errors="replace")[-3000:])
            raise
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


def follow(case, process, rclpy, PoseStamped, PoseWithCovariance, Twist, OccupancyGrid, Odometry, latched,
           LaserScan, String):
    walls = np.zeros((HEIGHT, WIDTH), bool)
    walls[:2] = walls[-2:] = walls[:, :2] = walls[:, -2:] = True
    if case in ("long", "nav2"):
        walls |= inside((WALL_X[0], 0.0, WALL_X[1], 4.0)) & ~inside((WALL_X[0], DOOR[0], WALL_X[1], DOOR[1]))
    pose, speed, wanted = list(START), [0.0, 0.0], [0.0, 0.0]
    heard = {"status": "", "why": ""}
    track, turns = [], []
    node = rclpy.create_node("made_up_robot")
    maps = node.create_publisher(OccupancyGrid, "/map", latched)
    poses = node.create_publisher(PoseWithCovariance, "/amcl_pose", latched)
    odometry = node.create_publisher(Odometry, NAV2_ODOM if case == "nav2" else "/odom", 10)
    scans = node.create_publisher(LaserScan, NAV2_SCAN if case == "nav2" else "/scan", 10)
    goals = node.create_publisher(PoseStamped, "/goal_pose", 10)
    node.create_subscription(Twist, "/cmd_vel", lambda m: wanted.__setitem__(slice(None), [m.linear.x, m.angular.z]), 10)
    node.create_subscription(String, "/navigation_status", lambda m: heard.update(status=m.data), latched)
    node.create_subscription(String, "/navigation_explanation", lambda m: heard.update(why=m.data), latched)

    m = OccupancyGrid()
    m.header.frame_id = "map"
    m.info.resolution, m.info.width, m.info.height = RES, WIDTH, HEIGHT
    m.info.origin.orientation.w = 1.0
    m.data = np.where(walls, 100, 0).astype(np.int8).flatten().tolist()
    maps.publish(m)
    angles = np.arange(BEAMS) * 2 * math.pi / BEAMS
    reach = np.arange(1, int(RANGE / 0.02)) * 0.02
    step = [0]

    def tick():
        for i, most in enumerate((0.125, 0.16)):
            speed[i] += min(max(wanted[i] - speed[i], -most), most)
        yaw = pose[2] + 0.5 * speed[1] * DT
        pose[0] += speed[0] * DT * math.cos(yaw)
        pose[1] += speed[0] * DT * math.sin(yaw)
        pose[2] += speed[1] * DT
        track.append((pose[0], pose[1], speed[0]))
        turns.append(pose[2])
        now = node.get_clock().now().to_msg()
        # Odometry begins at zero, as on a robot.
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, "odom", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = pose[0] - START[0], pose[1] - START[1]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = speed
        odometry.publish(o)
        if step[0] % 10 == 0:
            p = PoseWithCovariance()
            p.header.stamp, p.header.frame_id = now, "map"
            p.pose.pose.position.x, p.pose.pose.position.y = pose[0], pose[1]
            p.pose.pose.orientation = o.pose.pose.orientation
            poses.publish(p)
        if step[0] % 4 == 0:
            way = pose[2] + angles
            i = np.clip(((pose[0] + np.outer(np.cos(way), reach)) / RES).astype(int), 0, WIDTH - 1)
            j = np.clip(((pose[1] + np.outer(np.sin(way), reach)) / RES).astype(int), 0, HEIGHT - 1)
            hit = walls[j, i]
            s = LaserScan()
            s.header.stamp, s.header.frame_id = now, "base_scan"
            s.angle_increment = 2 * math.pi / BEAMS
            s.angle_max = s.angle_increment * (BEAMS - 1)
            s.range_min, s.range_max, s.scan_time = 0.05, RANGE, 4 * DT
            s.ranges = np.where(hit.any(1), reach[hit.argmax(1)], math.inf).astype(np.float32).tolist()
            scans.publish(s)
        step[0] += 1

    node.create_timer(DT, tick)

    def until(condition, limit, what):
        end = time.time() + limit
        while not condition():
            assert process.poll() is None, f"navigator_node ended with {process.returncode}"
            assert time.time() < end, f"{what} not in {limit} s; status '{heard['status']}' at {pose}"
            rclpy.spin_once(node, timeout_sec=0.02)

    until(lambda: goals.get_subscription_count() > 0 and step[0] > 20, 20, "the node was")
    g = PoseStamped()
    g.header.frame_id = "map"
    g.pose.position.x, g.pose.position.y = GOAL
    g.pose.orientation.w = 0.0  # any heading
    goals.publish(g)
    until(lambda: heard["status"] in ("Reached", "Failed"), 90, "the end came")
    until(lambda: heard["status"] == "Reached" or heard["why"], 5, "an explanation came")

    def gap(area):
        """How far the robot's body stayed away from an area, less than 0 inside."""
        return min(math.hypot(max(area[0] - x, 0, x - area[2]), max(area[1] - y, 0, y - area[3])) for x, y, _ in track) - RADIUS

    if case in ("long", "nav2"):
        # The body as points 1 cm apart, against the walls.
        bx, by = (a.ravel() for a in np.meshgrid(np.linspace(-0.5, 0.5, 101), np.linspace(-0.2, 0.2, 41)))
        touched = 0
        for (x, y, _), yaw in zip(track, turns):
            i = ((x + bx * math.cos(yaw) - by * math.sin(yaw)) / RES).astype(int)
            j = ((y + bx * math.sin(yaw) + by * math.cos(yaw)) / RES).astype(int)
            touched += bool(walls[j, i].any())
        off = math.hypot(pose[0] - GOAL[0], pose[1] - GOAL[1])
        said = f"{heard['status']}, {off:.2f} m off, touched a wall in {touched} of {len(track)} steps, " \
               f"at most {max(v for _, _, v in track):.2f} m/s; {heard['why']}"
        assert heard["status"] == "Reached" and off < 0.3 and touched == 0, said
        assert case == "long" or 0.25 < max(v for _, _, v in track) <= NAV2_LIMIT + 0.01, said
        node.destroy_node()
        rclpy.shutdown()
        return said

    within = [v for x, y, v in track if SLOW[0] <= x < SLOW[2]]
    fastest, before = max(within, default=0.0), max((v for x, _, v in track if x < SLOW[0]), default=0.0)
    said = f"{heard['status']}, {gap(CLOSED if case == 'closed' else KEEP_OUT):.2f} m from the zone, at most " \
           f"{before:.2f} m/s before the slow zone and {fastest:.2f} m/s in it; {heard['why']}"
    if case == "closed":
        assert heard["status"] == "Failed" and gap(CLOSED) >= 0, said
        assert "closed by a zone to keep out of" in heard["why"] and "take away the zone" in heard["why"], said
    else:
        off = math.hypot(pose[0] - GOAL[0], pose[1] - GOAL[1])
        assert heard["status"] == "Reached" and off < 0.3 and before > 0.4, f"{said}, {off:.2f} m off"
        if case == "zones":
            assert gap(KEEP_OUT) >= 0 and fastest <= LIMIT + 0.02, said
        else:
            assert gap(KEEP_OUT) < 0 and fastest > 0.4, "it would have kept to the zones anyway: " + said
    node.destroy_node()
    rclpy.shutdown()
    return said


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--node", default=NODE)
    parser.add_argument("--case", choices=CASES)
    args = parser.parse_args()
    if args.case:
        print(f"{args.case}: {drive(args.case, args.node)}", flush=True)
        return 0
    first = int(os.environ.get("ROS_DOMAIN_ID", "70"))
    running = [subprocess.Popen([sys.executable, os.path.abspath(__file__), "--node", args.node, "--case", case],
                                env={**os.environ, "ROS_DOMAIN_ID": str(first + k)}) for k, case in enumerate(CASES)]
    failed = [case for case, process in zip(CASES, running) if process.wait() != 0]
    print("failed: " + ", ".join(failed) if failed else "all as expected")
    return bool(failed)


if __name__ == "__main__":
    sys.exit(main())
