#!/usr/bin/env python3
"""Runs why_stopped.py next to a made-up Nav2.

    source /opt/ros/jazzy/setup.bash
    python3 ros2_nodes/launch/why_stopped_test.py

First its judgement without ROS: scans laid on a map, ways, and what a base does. Then a made-up robot and
Nav2 send it what the real ones would, with one thing wrong each, or nothing. How it fares
with the real Nav2 is for scripts/parity/nav2_stranded.py --watch.
"""

import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

from why_stopped import Ground, Things, Walls, angle, base, beside, restless, turns_back, way, without

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "why_stopped.py")
RES, RADIUS = 0.05, 0.22
# Two rooms with a door between them, and furniture so that no place looks like another.
WALLS = np.zeros((100, 160), bool)
WALLS[:2] = WALLS[-2:] = WALLS[:, :2] = WALLS[:, -2:] = True
WALLS[:, 79:81] = True
WALLS[40:60, 79:81] = False
WALLS[2:20, 30:45] = WALLS[70:85, 10:22] = WALLS[60:75, 110:125] = WALLS[2:12, 130:140] = True
# In the door.
BOX = WALLS.copy()
BOX[38:62, 82:88] = True
START, GOAL = (2.5, 2.5, 0.3), (6.5, 2.5)


def scan(blocked, at, beams=180, reach=6.0):
    """Points as a laser there sees them, and the ends of beams that meet nothing."""
    angles = np.arange(beams) * 2 * math.pi / beams
    r = np.arange(1, int(reach / 0.02)) * 0.02
    x, y = at[0] + np.outer(np.cos(at[2] + angles), r), at[1] + np.outer(np.sin(at[2] + angles), r)
    j, i = np.clip((y / RES).astype(int), 0, blocked.shape[0] - 1), np.clip((x / RES).astype(int), 0, blocked.shape[1] - 1)
    full = blocked[j, i]
    return np.where(full.any(1), r[full.argmax(1)], np.inf)


def points(ranges):
    angles = np.arange(len(ranges)) * 2 * math.pi / len(ranges)
    good = np.isfinite(ranges)
    return np.stack((np.cos(angles), np.sin(angles)), 1)[good] * ranges[good, None]


def judgement():
    walls = Walls(WALLS, RES, (0.0, 0.0))
    seen = points(scan(WALLS, START))
    assert walls.off(START, seen, START) is None
    # It may be a little wrong.
    assert walls.off((START[0] + 0.1, START[1] - 0.1, START[2] + 0.05), seen, START) is None
    for turn in (-90, 45, 180):
        told = angle(START[2] + math.radians(turn))
        why = walls.off((*START[:2], told), seen, (*START[:2], told))
        by = float(why.fixes[0].split(" by ")[1].split(" deg")[0])
        assert why.kind == "off_map" and abs(math.degrees(angle(math.radians(by + turn)))) < 4, (turn, str(why))
    told = (START[0] + 1.2, START[1] - 0.7, START[2] + 0.9)
    why = walls.off(told, seen, told)
    assert "tell the localizer that the robot is at (2.5" in str(why) or "(2.4" in str(why), why
    why = walls.off(START, seen * (1, -1), START)
    assert "upside down" in why.fixes[0], why
    print("ok    scans on the map")

    known, things = Ground(WALLS, RES, (0.0, 0.0), RADIUS), Things(walls)
    now = lambda: Ground(WALLS | things.there(), RES, (0.0, 0.0), RADIUS)
    assert way(known, now(), START[:2], GOAL) is None
    place = lambda at, p: np.stack((at[0] + math.cos(at[2]) * p[:, 0] - math.sin(at[2]) * p[:, 1],
                                    at[1] + math.sin(at[2]) * p[:, 0] + math.cos(at[2]) * p[:, 1]), 1)
    none = np.zeros((0, 2))
    for _ in range(2):
        things.add(START, place(START, points(scan(BOX, START, 720))), none)
    why = way(known, now(), START[:2], GOAL)
    assert why.kind in ("shut", "narrow") and "not on the map" in why.what and "there is a way then" in why.fixes[0], why
    # It is taken away, which the next scan shows.
    things.add(START, place(START, points(scan(WALLS, START, 720))), none)
    assert way(known, now(), START[:2], GOAL) is None and not things.there().any()
    small = WALLS.copy()
    small[46:54, 79:81] = False
    small[40:46, 79:81] = small[54:60, 79:81] = True
    why = way(Ground(small, RES, (0.0, 0.0), RADIUS), None, START[:2], GOAL)
    assert why.kind == "narrow" and "the robot needs 0.44 m" in why.what, why
    assert way(known, None, START[:2], (1.8, 0.5)).kind == "goal_on_map"
    assert way(known, None, START[:2], (9.0, 0.5)).kind == "goal_off_map"
    # So near to the edge of something that Nav2 drives up to it.
    why = beside(known, None, START[:2], (2.15, 0.7))
    assert why.kind == "goal_on_map" and "inside something on the map" in why.what, why
    assert beside(known, None, START[:2], GOAL) is None
    # Only the sides of a box are seen.
    shell = WALLS.copy()
    shell[43:58, 122:137] = True
    shell[44:57, 123:136] = False
    why = way(known, Ground(shell, RES, (0.0, 0.0), RADIUS), START[:2], GOAL) or beside(
        known, Ground(shell, RES, (0.0, 0.0), RADIUS), START[:2], GOAL)
    assert why.kind == "goal_seen" and "closes it in" in why.what, why
    # And only from one side.
    there, box = (5.4, 2.5, 0.0), WALLS.copy()
    box[43:58, 122:137] = True
    things = Things(walls)
    for _ in range(2):
        things.add(there, place(there, points(scan(box, there, 720))), none)
    assert things.hides(there[:2], GOAL) and things.hides(there[:2], (5.9, 4.0)) is None
    assert without(np.zeros((3, 3), bool), (1, 1), RES) is None
    print("ok    ways")

    def drive(does, told=lambda t: (0.2, 0.5 * math.sin(t)), late=0.3):
        commands = [(t, *told(t)) for t in np.arange(0, 8, 0.05)]
        poses, x, y, yaw = [], 0.0, 0.0, 0.0
        for t in np.arange(0, 8, 0.05):
            v, w = does(*told(t - late)) if t > late else (0.0, 0.0)
            x, y, yaw = x + v * 0.05 * math.cos(yaw), y + v * 0.05 * math.sin(yaw), yaw + w * 0.05
            poses.append((t, x, y, yaw))
        return base(commands, poses)

    assert drive(lambda v, w: (v, w)) is None
    assert drive(lambda v, w: (0.6 * v, 0.6 * w)) is None
    assert drive(lambda v, w: (v, w), lambda t: (0.0, 0.0)) is None
    assert drive(lambda v, w: (v, w), lambda t: (0.0, 1.0 if t % 2 < 1 else -1.0)) is None
    assert drive(lambda v, w: (0.0, 0.0)).kind == "base_dead"
    assert drive(lambda v, w: (v, -w)).kind == "turns_reversed"
    assert drive(lambda v, w: (-v, w)).kind == "drives_reversed"
    times = np.arange(0, 60, 0.1)
    assert restless([(t, 0.0, 0.0, 0.5 * t) for t in times])[0] == "turns"
    assert restless([(t, 0.5 * math.sin(t), 0.0, 0.0) for t in times])[0] == "to_and_fro"
    assert restless([(t, 0.3 * t, 0.0, 0.0) for t in times]) is None
    assert restless([(t, 0.0, 0.0, 0.0) for t in times]) is None
    print("ok    the base")
    there_and_back = [(0.05 * k, 0.0) for k in range(41)] + [(2.0 - 0.05 * k, 0.05) for k in range(60)]
    (x, _), far = turns_back(there_and_back, (1.2, 0.0))
    assert abs(x - 2.0) < 0.11 and abs(far - 0.8) < 0.35, (x, far)
    assert turns_back(there_and_back, (0.1, 0.0)) is None
    round_a_corner = [(0.05 * k, 0.0) for k in range(41)] + [(2.0, 0.05 * k) for k in range(40)]
    assert turns_back(round_a_corner, (1.2, 0.0)) is None
    print("ok    paths")


# What is wrong, and what has to be said by when; nothing else may be.
CASES = {
    "nothing": ({}, None),
    "scans stop": ({"scans_until": 2.0}, "scans_stop"),
    "no scans": ({"scans_until": -99.0}, "no_scans"),
    "clock": ({"shift": -5.0}, "clock"),
    "localizer": ({"map_until": 2.0}, "pose_stops"),
    "nobody tells where it is": ({"map_until": -99.0}, "no_pose"),
    "laser turned": ({"laser": math.pi / 2}, "off_map"),
    "box in the door": ({"world": BOX, "no_plan": True}, "shut narrow"),
    "base": ({"speed": 0.0}, "base_dead"),
    "held": ({"held": True}, "held"),
    "sticks": ({"idle": True}, "turns_back"),
    "ended": ({"dies": True}, "gone"),
    "gives up": ({"gives_up": True}, "gave_up unknown"),
    "upside down, as told": ({"rolled": True}, None),
}


def world(name):
    import rclpy
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from geometry_msgs.msg import TransformStamped, TwistStamped
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid, Path
    from rcl_interfaces.msg import Log
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    wrong, expected = CASES[name]
    rclpy.init()
    node = Node("bt_navigator")
    other, costmap = Node("controller_server"), Node("global_costmap", namespace="/global_costmap")
    costmap.declare_parameter("robot_radius", RADIUS)
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tf, fixed = node.create_publisher(TFMessage, "/tf", 10), node.create_publisher(TFMessage, "/tf_static", latched)
    scans, commands = node.create_publisher(LaserScan, "/scan", 10), node.create_publisher(TwistStamped, "/cmd_vel", 10)
    wanted = node.create_publisher(TwistStamped, "/cmd_vel_smoothed", 10)
    maps, log = node.create_publisher(OccupancyGrid, "/map", latched), node.create_publisher(Log, "/rosout", 10)
    goals = node.create_publisher(GoalStatusArray, "/navigate_to_pose/_action/status", latched)
    plans = node.create_publisher(GoalStatusArray, "/compute_path_to_pose/_action/status", latched)
    paths, heard = node.create_publisher(Path, "/plan", 10), []
    node.create_subscription(String, "/why_stopped", lambda m: heard.append(m.data), 10)

    def link(parent, child, x=0.0, y=0.0, yaw=0.0, roll=False):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = node.get_clock().now().to_msg(), parent, child
        t.transform.translation.x, t.transform.translation.y = x, y
        if roll:
            t.transform.rotation.x, t.transform.rotation.w = 1.0, 0.0
        else:
            t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    fixed.publish(TFMessage(transforms=[link("base_link", "laser", roll=wrong.get("rolled", False))]))
    m = OccupancyGrid()
    m.header.frame_id, m.info.resolution, m.info.origin.orientation.w = "map", RES, 1.0
    m.info.height, m.info.width = WALLS.shape
    m.data = np.where(WALLS, 100, 0).astype(np.int8).ravel().tolist()
    maps.publish(m)
    began = time.monotonic() + 3.0
    goal = GOAL if expected else (START[0] + 9.0 * 0.15, START[1])
    x, step, blocked = START[0], 0, wrong.get("world", WALLS)

    def status(publisher, number, what):
        s = GoalStatus(status=what)
        s.goal_info.goal_id.uuid = [number] * 16
        publisher.publish(GoalStatusArray(status_list=[s]))

    with tempfile.TemporaryFile("w+") as said:
        p = subprocess.Popen([sys.executable, SCRIPT, "--json"], stdout=said, stderr=subprocess.STDOUT)
        sent = ended = False
        lasts = 11.0 if wrong.get("idle") else 8.0 if expected else 12.0
        while time.monotonic() < began + lasts:
            t = time.monotonic() - began
            if t > 0 and not sent:
                status(goals, 1, 2)
                log.publish(Log(level=20, name="bt_navigator", msg="Begin navigating from current location "
                                f"({START[0]:.2f}, {START[1]:.2f}) to ({goal[0]:.2f}, {goal[1]:.2f})"))
                sent = True
            if wrong.get("no_plan") and 0 < t and step % 20 == 0:
                # It tries again and again.
                status(plans, step // 20, 6)
            if t > 3.0 and not ended and (wrong.get("gives_up") or not expected and t > 9.0):
                status(goals, 1, 6 if expected else 4)
                ended = True
            if wrong.get("idle") and 0 < t and step % 20 == 0:
                # Past the robot to 3.5 m, and back.
                path = Path()
                for px in [*np.arange(x, 3.5, 0.05), *np.arange(3.5, 1.0, -0.05)]:
                    path.poses.append(PoseStamped())
                    path.poses[-1].pose.position.x, path.poses[-1].pose.position.y = float(px), START[1]
                paths.publish(path)
            if wrong.get("dies") and other and t > 1.0:
                other.destroy_node()
                other = None
            v = 0.15 if 0 < t < 9.0 and not (wrong.get("no_plan") or wrong.get("idle")) and not ended else 0.0
            go = v * wrong.get("speed", 1.0) * (not wrong.get("held"))
            x += go * 0.05
            links = [link("odom", "base_link", x, START[1], 0.0)]
            if t < wrong.get("map_until", 99.0):
                links.append(link("map", "odom"))
            tf.publish(TFMessage(transforms=links))
            c = TwistStamped()
            c.twist.linear.x = v
            wanted.publish(c)
            c.twist.linear.x = 0.0 if wrong.get("held") else v
            commands.publish(c)
            step += 1
            if step % 4 == 0 and t < wrong.get("scans_until", 99.0):
                ranges = scan(blocked, (x, START[1], wrong.get("laser", 0.0)))
                if wrong.get("rolled"):
                    ranges = np.concatenate((ranges[:1], ranges[:0:-1]))
                s = LaserScan()
                s.header.frame_id = "laser"
                s.header.stamp = rclpy.time.Time(nanoseconds=node.get_clock().now().nanoseconds + int(wrong.get("shift", 0) * 1e9)).to_msg()
                s.angle_increment, s.range_min, s.range_max = 2 * math.pi / len(ranges), 0.05, 6.0
                s.ranges = ranges.astype(np.float32).tolist()
                scans.publish(s)
            end = time.monotonic() + 0.045
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.01)
                rclpy.spin_once(costmap, timeout_sec=0.0)
        p.send_signal(signal.SIGINT)
        assert p.wait(10) == 0, p.returncode
        said.seek(0)
        text = said.read()
    print(text, end="")
    lines = [json.loads(line) for line in text.splitlines()]
    kinds = [line["kind"] for line in lines]
    if expected is None:
        assert not kinds and not heard, kinds
    else:
        want = expected.split()
        assert kinds and set(kinds) <= set(want), kinds
        assert kinds[0] in want and ("gave_up" not in want or kinds == want), kinds
        assert len(heard) == len(kinds) and heard[0].startswith(lines[0]["what"]), heard
    os._exit(0)


def main():
    if len(sys.argv) > 1:
        return world(sys.argv[1])
    judgement()
    first, failed = int(os.environ.get("ROS_DOMAIN_ID", "46")), 0
    left, busy = list(CASES), {}
    while left or busy:
        for k in range(3):
            if k in busy and busy[k][1].poll() is not None:
                name, p, out = busy.pop(k)
                out.seek(0)
                print(f"{'ok   ' if p.returncode == 0 else 'FAIL '} {name}")
                failed += p.returncode != 0
                print("".join(f"      {line}" for line in out), end="", flush=True)
            if k not in busy and left:
                name, out = left.pop(0), tempfile.TemporaryFile("w+")
                busy[k] = name, subprocess.Popen([sys.executable, os.path.abspath(__file__), name], stdout=out, stderr=out,
                                                 env=dict(os.environ, ROS_DOMAIN_ID=str(first + k))), out
        time.sleep(0.1)
    return 1 if failed else 0


if __name__ == "__main__":
    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    sys.exit(main())
