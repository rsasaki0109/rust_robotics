#!/usr/bin/env python3
"""Lets navigator_node map a small flat that it has no map of, on a made-up robot in ROS 2.

    source /opt/ros/jazzy/setup.bash
    cargo build --release --manifest-path ros2_nodes/navigator_node/Cargo.toml
    python3 ros2_nodes/launch/navigator_explore_test.py

One after the other, as on two days, in about two minutes:

- explore: the robot, whose wheels slip, goes through three rooms and comes back. Its map
  shows them, and `map -> odom` follows the true pose. On the way somebody drives it by
  hand for a while, and it goes on from there. Then it drives to a goal with no
  other localizer. Its camera sees a cup on the way
- again: a new start with that map and that memory. It says where the cup was, is wrong
  about its pose until told, and drives there; the cup is gone, which it remembers
- map: with `NAVIGATOR_MAP` it shows the map that it has made and takes goals on it
- refuse: told to explore to a file that is there, it ends instead of writing over it

The laser is upside down and turned, which only /tf_static says, and the base takes only
stamped commands, as TurtleBots do.
"""

import argparse
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
NODE = os.path.join(REPO, "ros2_nodes/navigator_node/target/release/navigator_node")
RES, WIDTH, HEIGHT = 0.05, 160, 100  # 8 m x 5 m
RADIUS, DT, BEAMS, RANGE = 0.22, 0.05, 360, 6.0
START, CUP = (1.0, 1.2, 0.0), (7.2, 4.2)
# How wrong the odometry is: too far by this share, and turned by this much for each metre.
SLIP, SKEW = 0.03, 0.02
CAMERA = (1.2, 3.0)
# The laser on the robot: x, y and yaw. It hangs upside down.
LASER = (-0.04, 0.03, math.pi / 2)


def flat():
    walls = np.zeros((HEIGHT, WIDTH), bool)
    walls[:2] = walls[-2:] = walls[:, :2] = walls[:, -2:] = True
    walls[:, 78:81] = True
    walls[15:36, 78:81] = False  # a door
    walls[49:52, 81:] = True
    walls[49:52, 125:145] = False
    walls[60:75, 20:35] = True  # a cupboard
    return walls


class Robot:
    def __init__(self, node, cup):
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, TwistStamped
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage
        from visualization_msgs.msg import Marker, MarkerArray

        self.kinds = (Odometry, LaserScan, MarkerArray, Marker, PoseStamped, PoseWithCovarianceStamped, String)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node, self.cup, self.walls = node, cup, flat()
        self.true, self.told, self.speed, self.wanted = list(START), [0.0] * 3, [0.0, 0.0], [0.0, 0.0]
        self.heard, self.statuses, self.steps, self.touched, self.off = {}, [], 0, 0, []
        self.tf, self.places = None, None
        self.odometry = node.create_publisher(Odometry, "/odom", 10)
        self.scans = node.create_publisher(LaserScan, "/scan", 10)
        self.things = node.create_publisher(MarkerArray, "/things_seen", 10)
        self.goals = node.create_publisher(PoseStamped, "/goal_pose", 10)
        self.poses = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.questions = node.create_publisher(String, "/find_thing", 10)
        self.maps = node.create_publisher(OccupancyGrid, "/map", latched) if cup is None else None
        node.create_subscription(TwistStamped, "/cmd_vel", self.on_twist, 10)
        self.fixed = node.create_publisher(TFMessage, "/tf_static", latched)
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = "base_link", "base_scan"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = LASER[0], LASER[1], 0.2
        # Half a turn about x, then the yaw.
        t.transform.rotation.x, t.transform.rotation.y = math.cos(LASER[2] / 2), math.sin(LASER[2] / 2)
        t.transform.rotation.w = 0.0
        self.mount = t
        self.fixed.publish(TFMessage(transforms=[t]))
        for topic in ("exploration_status", "exploration_report", "navigation_status", "navigation_explanation"):
            node.create_subscription(String, "/" + topic, lambda m, t=topic: self.on_text(t, m.data), latched)
        node.create_subscription(TFMessage, "/tf", self.on_tf, 10)
        node.create_subscription(MarkerArray, "/thing_places", lambda m: setattr(self, "places", m.markers), latched)
        node.create_timer(DT, self.tick)
        self.free = np.argwhere(~self.walls)
        self.solid = (np.argwhere(self.walls)[:, ::-1] + 0.5) * RES

    def on_twist(self, m):
        self.wanted = [m.twist.linear.x, m.twist.angular.z]

    def on_text(self, topic, text):
        self.heard[topic] = text
        self.statuses.append(text)

    def on_tf(self, m):
        t = m.transforms[0]
        assert (t.header.frame_id, t.child_frame_id) == ("map", "odom"), t
        self.tf = (t.transform.translation.x, t.transform.translation.y,
                   2 * math.atan2(t.transform.rotation.z, t.transform.rotation.w))

    def believed(self):
        """By what the node says; the map begins where the robot did."""
        x, y, yaw = self.tf
        ox, oy, _ = self.told
        return (x + math.cos(yaw) * ox - math.sin(yaw) * oy + START[0],
                y + math.sin(yaw) * ox + math.cos(yaw) * oy + START[1])

    def error(self):
        x, y = self.believed()
        return math.hypot(x - self.true[0], y - self.true[1])

    def sees(self, p):
        x, y, yaw = self.true
        far, way = math.hypot(p[0] - x, p[1] - y), math.atan2(p[1] - y, p[0] - x)
        aside = abs(math.remainder(way - yaw, math.tau))
        if far > CAMERA[1] or aside > CAMERA[0] / 2:
            return False
        r = np.arange(0.0, far, 0.02)
        return not self.walls[((y + r * math.sin(way)) / RES).astype(int), ((x + r * math.cos(way)) / RES).astype(int)].any()

    def tick(self):
        Odometry, LaserScan, MarkerArray, Marker = self.kinds[:4]
        for i, most in enumerate((0.125, 0.16)):
            self.speed[i] += min(max(self.wanted[i] - self.speed[i], -most), most)
        v, w = self.speed
        for pose, v, w in ((self.true, v, w), (self.told, v * (1 + SLIP), w + SKEW * abs(v))):
            yaw = pose[2] + 0.5 * w * DT
            pose[0] += v * DT * math.cos(yaw)
            pose[1] += v * DT * math.sin(yaw)
            pose[2] += w * DT
        x, y, yaw = self.true
        self.touched += int(np.hypot(self.solid[:, 0] - x, self.solid[:, 1] - y).min() < RADIUS - 0.05)
        if self.tf and self.steps % 4 == 0:
            self.off.append(self.error())
        now = self.node.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, "odom", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = self.told[:2]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.told[2] / 2), math.cos(self.told[2] / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.speed
        self.odometry.publish(o)
        if self.steps % 4 == 0:
            angles = np.arange(BEAMS) * 2 * math.pi / BEAMS
            way, reach = yaw + LASER[2] - angles, np.arange(1, int(RANGE / 0.02)) * 0.02
            x += math.cos(yaw) * LASER[0] - math.sin(yaw) * LASER[1]
            y += math.sin(yaw) * LASER[0] + math.cos(yaw) * LASER[1]
            i = np.clip(((x + np.outer(np.cos(way), reach)) / RES).astype(int), 0, WIDTH - 1)
            j = np.clip(((y + np.outer(np.sin(way), reach)) / RES).astype(int), 0, HEIGHT - 1)
            hit = self.walls[j, i]
            s = LaserScan()
            s.header.stamp, s.header.frame_id = now, "base_scan"
            s.angle_increment = 2 * math.pi / BEAMS
            s.angle_max = s.angle_increment * (BEAMS - 1)
            s.range_min, s.range_max, s.scan_time = 0.05, RANGE, 4 * DT
            s.ranges = np.where(hit.any(1), reach[hit.argmax(1)], math.inf).astype(np.float32).tolist()
            self.scans.publish(s)
            x, y, yaw = self.true
        if self.steps % 10 == 0:
            # In the robot's frame, as a camera has it. Nothing is an answer, too.
            seen = MarkerArray()
            if self.cup and self.sees(self.cup):
                m = Marker()
                m.header.stamp, m.header.frame_id, m.text = now, "base_link", "cup"
                dx, dy = self.cup[0] - x, self.cup[1] - y
                m.pose.position.x = math.cos(yaw) * dx + math.sin(yaw) * dy
                m.pose.position.y = math.cos(yaw) * dy - math.sin(yaw) * dx
                m.pose.orientation.w = 1.0
                seen.markers.append(m)
            self.things.publish(seen)
        self.steps += 1

    def drive_to(self, p, until, yaw=None):
        g = self.kinds[4]()
        g.header.frame_id = "map"
        g.pose.position.x, g.pose.position.y = p[0] - START[0], p[1] - START[1]
        # Without one any heading will do.
        z, w = (0.0, 0.0) if yaw is None else (math.sin(yaw / 2), math.cos(yaw / 2))
        g.pose.orientation.z, g.pose.orientation.w = z, w
        self.statuses.clear()
        self.goals.publish(g)
        until(lambda: "Reached" in self.statuses or "Failed" in self.statuses, 60, "the end of a drive")
        assert "Reached" in self.statuses, self.heard
        off = math.hypot(self.true[0] - p[0], self.true[1] - p[1])
        assert off < 0.35, f"{off:.2f} m off the goal"

    def ask(self, name, until):
        self.places = None
        self.questions.publish(self.kinds[6](data=name))
        until(lambda: self.places is not None, 5, "an answer")
        return [(m.pose.position.x + START[0], m.pose.position.y + START[1], m.scale.x, m.text) for m in self.places]


def by_hand(node, robot, until):
    """Somebody takes over while it explores, drives at a wall, and lets it go on."""
    from geometry_msgs.msg import TwistStamped
    from nav2_msgs.action import AssistedTeleop
    from rclpy.action import ActionClient
    from std_msgs.msg import Empty

    stick = node.create_publisher(TwistStamped, "/cmd_vel_teleop", 1)
    let_go = node.create_publisher(Empty, "/preempt_teleop", 1)
    teleop = ActionClient(node, AssistedTeleop, "assisted_teleop")
    until(lambda: teleop.server_is_ready() and robot.speed[0] > 0.1, 30, "setting off")
    goal = teleop.send_goal_async(AssistedTeleop.Goal())
    until(goal.done, 5, "answer")
    assert goal.result().accepted
    result = goal.result().get_result_async()
    # Nobody touches the stick: it stands still.
    end = robot.steps + 30
    until(lambda: robot.steps > end, 5, "step")
    assert robot.speed == [0.0, 0.0], robot.speed
    end, last = robot.steps + 160, [0]

    def steered():
        if robot.steps != last[0]:
            last[0] = robot.steps
            off = math.remainder(-math.pi / 2 - robot.true[2], math.tau)
            t = TwistStamped()
            t.twist.linear.x = 0.4 if abs(off) < 0.3 else 0.0
            t.twist.angular.z = max(-1.0, min(1.0, 2.0 * off))
            stick.publish(t)
        return robot.steps > end

    until(steered, 20, "wall")
    gap = robot.true[1] - 0.1 - RADIUS
    assert 0.0 < gap < 0.15 and abs(robot.speed[0]) < 0.05, (robot.true, robot.speed)
    why = robot.heard.get("navigation_explanation", "")
    assert "held back by something at" in why, robot.heard
    assert robot.heard.get("exploration_status") == "Exploring", robot.heard
    let_go.publish(Empty())
    until(result.done, 5, "end")
    assert result.result().status == 4, result.result()
    until(lambda: abs(robot.speed[0]) > 0.1, 10, "going on by itself")
    return f"driven by hand to {gap:.2f} m before a wall"


def day(node_path, folder, number):
    import rclpy

    env = {k: v for k, v in os.environ.items() if not k.startswith("NAVIGATOR_")}
    map_file, memory = os.path.join(folder, "flat.yaml"), os.path.join(folder, "flat.memory")
    env.update(NAVIGATOR_MEMORY=memory, NAVIGATOR_CAMERA=f"{CAMERA[0]}, {CAMERA[1]}")
    env["NAVIGATOR_CMD_STAMPED"] = "true"
    env.update({"NAVIGATOR_MAP": map_file} if number == 1 else {"NAVIGATOR_LOCALIZE": "true"})
    log = open(os.path.join(folder, f"log{number}"), "w+b")
    process = subprocess.Popen([node_path], env=env, stdout=log, stderr=subprocess.STDOUT)
    rclpy.init()
    node = rclpy.create_node("made_up_robot")
    robot = Robot(node, CUP if number == 1 else None)

    def until(condition, limit, what):
        end = time.time() + limit
        while not condition():
            assert process.poll() is None, f"navigator_node ended with {process.returncode}"
            assert time.time() < end, f"no {what} in {limit} s; {robot.heard} at {robot.true}"
            rclpy.spin_once(node, timeout_sec=0.02)

    try:
        if number == 1:
            took_over = by_hand(node, robot, until)
            until(lambda: robot.heard.get("exploration_status") == "Finished", 150, "map")
            until(lambda: "exploration_report" in robot.heard, 5, "report")
            back = math.hypot(robot.true[0] - START[0], robot.true[1] - START[1])
            assert back < 0.4, f"{back:.2f} m from where it started"
            told = math.hypot(robot.told[0], robot.told[1])
            until(lambda: robot.goals.get_subscription_count() > 0 and robot.steps % 40 == 0, 5, "goal topic")
            robot.drive_to((1.2, 4.3), until)
            found = robot.ask("cup", until)
            assert len(found) == 1 and math.hypot(found[0][0] - CUP[0], found[0][1] - CUP[1]) < 0.3, found
            said = f"{took_over}; back {back:.2f} m from the start, where the odometry says {told:.2f} m; {found[0][3]}; " \
                   + robot.heard["exploration_report"].splitlines()[0]
        else:
            publish_map(robot, map_file)
            until(lambda: robot.tf is not None and robot.steps > 20, 20, "transform")
            found = robot.ask("cup", until)
            assert len(found) == 1 and found[0][2] > 0.8, found
            # It has been carried a little way.
            robot.true[0] += 1.0
            robot.true[2] += 0.5
            p = robot.kinds[5]()
            p.header.frame_id = "map"
            p.header.stamp = node.get_clock().now().to_msg()
            p.pose.pose.position.x = 1.2  # by hand, so not quite right
            p.pose.pose.position.y = 0.1
            p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(0.3), math.cos(0.3)
            robot.poses.publish(p)
            end = robot.steps + 40
            until(lambda: robot.steps > end, 5, "step")
            robot.off.clear()
            robot.drive_to((6.6, 3.6), until, math.pi / 4)
            end = robot.steps + 60
            robot.statuses.clear()
            until(lambda: robot.steps > end, 6, "step")
            now = robot.ask("cup", until)
            assert robot.sees(CUP), "it looks elsewhere"
            assert now[0][2] < 0.2, f"the cup is gone, but {now}"
            assert robot.ask("spoon", until) == []
            said = f"{found[0][3]}, and after looking there {now[0][3]}"
        assert robot.touched == 0, f"touched a wall in {robot.touched} steps"
        worst = max(robot.off)
        assert worst < 0.15, f"off by {worst:.2f} m"
        process.send_signal(signal.SIGINT)
        process.wait(5)
        text = open(memory).read()
        assert "cup" in text, text
        if number == 1:
            check_map(map_file)
        return f"{said}; pose off by {worst:.2f} m at most"
    except BaseException:
        log.seek(0)
        sys.stderr.write(f"--- log of navigator_node, day {number}\n" + log.read().decode(errors="replace")[-3000:])
        raise
    finally:
        if process.poll() is None:
            process.kill()
        process.wait()
        node.destroy_node()
        rclpy.shutdown()


def read_map(map_file):
    text = dict(line.split(": ", 1) for line in open(map_file).read().splitlines())
    data = open(os.path.join(os.path.dirname(map_file), text["image"]), "rb").read()
    _, size, _, pixels = data.split(b"\n", 3)
    w, h = map(int, size.split())
    image = np.frombuffer(pixels, np.uint8).reshape(h, w)[::-1]
    origin = [float(v) for v in text["origin"].strip("[]").split(",")]
    return np.where(image < 50, 100, np.where(image > 250, 0, -1)).astype(np.int8), origin, float(text["resolution"])


def check_map(map_file):
    cells, origin, res = read_map(map_file)
    ys, xs = np.argwhere(~flat()).T
    i = np.round(((xs + 0.5) * RES - START[0] - origin[0]) / res - 0.5).astype(int)
    j = np.round(((ys + 0.5) * RES - START[1] - origin[1]) / res - 0.5).astype(int)
    inside = (i >= 0) & (j >= 0) & (i < cells.shape[1]) & (j < cells.shape[0])
    share = (cells[j[inside], i[inside]] == 0).sum() / len(xs)
    assert share > 0.9, f"only {share:.0%} of the floor is on the map"


def publish_map(robot, map_file):
    from nav_msgs.msg import OccupancyGrid

    cells, origin, res = read_map(map_file)
    m = OccupancyGrid()
    m.header.frame_id = "map"
    m.info.resolution, m.info.height, m.info.width = res, *cells.shape
    m.info.origin.position.x, m.info.origin.position.y = origin[:2]
    m.info.origin.orientation.w = 1.0
    m.data = cells.flatten().tolist()
    robot.maps.publish(m)


def shows_its_map(node_path, folder):
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile

    map_file = os.path.join(folder, "flat.yaml")
    env = {**os.environ, "NAVIGATOR_MAP": map_file}
    process = subprocess.Popen([node_path], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rclpy.init()
    node = rclpy.create_node("onlooker")
    try:
        maps = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/map", maps.append, latched)
        end = time.time() + 20
        while not (maps and node.count_subscribers("/goal_pose")):
            assert process.poll() is None and time.time() < end, "no map"
            rclpy.spin_once(node, timeout_sec=0.05)
        cells, origin, _ = read_map(map_file)
        info = maps[0].info
        assert (info.height, info.width) == cells.shape and maps[0].data.tolist() == cells.flatten().tolist()
        assert math.dist((info.origin.position.x, info.origin.position.y), origin[:2]) < 1e-6
        return f"{info.width} x {info.height} cells"
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(5)
        node.destroy_node()
        rclpy.shutdown()


def refuse(node_path, folder):
    env = {**os.environ, "NAVIGATOR_EXPLORE": os.path.join(folder, "flat.yaml")}
    done = subprocess.run([node_path], env=env, capture_output=True, text=True, timeout=10)
    said = done.stdout + done.stderr
    assert done.returncode != 0 and "is there already" in said, said
    return "ended at once"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--node", default=NODE)
    parser.add_argument("--keep", help="folder for the map, the memory and the logs")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="navigator_explore_") as folder:
        folder = args.keep or folder
        print("explore:", day(args.node, folder, 1), flush=True)
        print("again:", day(args.node, folder, 2), flush=True)
        print("map:", shows_its_map(args.node, folder), flush=True)
        print("refuse:", refuse(args.node, folder), flush=True)


if __name__ == "__main__":
    main()
