#!/usr/bin/env python3
"""Runs round_check.py with a made-up Nav2.

    source /opt/ros/jazzy/setup.bash
    python3 ros2_nodes/launch/round_check_test.py

First without ROS: what it says about places on small maps, and where the robot fits, held against
counting it out cell by cell. Then it asks a made-up planner, which finds its ways on the same flat:
one room has no door, and the door of another is shut, though not on the map. It only looks, drives to
those that can be reached, does not drive as one cannot, is stopped on the way, hears nothing from
the map, is used in a program, and there is no Nav2 at all.
"""

import importlib.util
import os
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

from round_check import CannotAsk, Ground, connected, inscribed, places_of, why_not

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "round_check.py")
RES, RADIUS = 0.05, 0.22
# Four rooms of 3 m in a row: a door of 1 m, one that is shut, and none.
WALLS = np.zeros((60, 240), bool)
WALLS[:2] = WALLS[-2:] = WALLS[:, :2] = WALLS[:, -2:] = True
for k in (60, 120, 180):
    WALLS[:, k - 1:k + 1] = True
WALLS[20:40, 59:61] = WALLS[20:40, 119:121] = False
SEEN = WALLS.copy()
SEEN[20:40, 119:121] = True
PROGRAM = """
import os, rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator
from round_check import Round
rclpy.init()
navigator, poses = BasicNavigator(), [(1.5, 1.5), (4.5, 1.5), (7.5, 1.5), (10.5, 1.5)]
found = Round(navigator).look(poses)
os._exit([f.worth_a_try for f in found] != [True, True, True, False] or [f.reached for f in found][1:3] != [True, False])
"""
ROOMS = [(1.5, 1.5), (4.5, 1.5), (7.5, 1.5), (10.5, 1.5)]


def reasons():
    for seed in range(40):
        free = np.random.default_rng(seed).random((7, 9)) < 0.55
        parts, counted = connected(free), np.zeros(free.shape, int)
        for number, first in enumerate(np.argwhere(free), 1):
            todo = [tuple(first)]
            while todo:
                j, i = todo.pop()
                if 0 <= j < 7 and 0 <= i < 9 and free[j, i] and not counted[j, i]:
                    counted[j, i] = number
                    todo += [(j + 1, i), (j - 1, i), (j, i + 1), (j, i - 1)]
        pairs = set(zip(parts.ravel().tolist(), counted.ravel().tolist()))
        assert len(pairs) == len({a for a, _ in pairs}) == len({b for _, b in pairs}), (free, parts, counted)
        assert ((parts > 0) == free).all()
    blocked = np.random.default_rng(1).random((30, 40)) < 0.02
    ground, walls = Ground(blocked, RES, (1.0, 2.0), RADIUS), np.argwhere(blocked)
    for c in np.ndindex(blocked.shape):
        assert ground.fits[c] == (np.hypot(*(walls - c).T).min() * RES > RADIUS + 1e-9), c
    assert ground.cell(*ground.point((4, 7))) == (4, 7)

    known, now = Ground(WALLS, RES, (0.0, 0.0), RADIUS), Ground(SEEN, RES, (0.0, 0.0), RADIUS)
    assert why_not(known, now, ROOMS[0], ROOMS[1]) is None
    why, for_now, nearest = why_not(known, now, ROOMS[0], ROOMS[2])
    assert for_now and "closed by something that is not on the map at (5.9" in why and nearest[0] < 5.75, (why, nearest)
    assert why_not(known, None, ROOMS[0], ROOMS[2]) is None
    why, for_now, nearest = why_not(known, now, ROOMS[2], ROOMS[3])
    assert not for_now and "closed by something on the map at (8.9" in why and 8.6 < nearest[0] < 8.8, (why, nearest)
    for goal, said in (((20.0, 1.5), "off the map"), ((1.5, -0.1), "off the map")):
        assert said in why_not(known, now, ROOMS[0], goal)[0], goal
    thick = WALLS.copy()
    thick[10:50, 70:110] = True
    why = why_not(Ground(thick, RES, (0.0, 0.0), RADIUS), None, ROOMS[0], ROOMS[1])
    assert why[0] == "it is inside something on the map" and why[2], why
    why = why_not(Ground(thick, RES, (0.0, 0.0), RADIUS), None, ROOMS[1], ROOMS[0])[0]
    assert why == "the robot itself has no room at (4.50, 1.50), for something on the map", why
    # Posts everywhere leave it no room, though it is not in one.
    posts = WALLS.copy()
    posts[2:58:6, 62:118:6] = True
    why = why_not(Ground(posts, RES, (0.0, 0.0), RADIUS), None, ROOMS[0], ROOMS[1])[0]
    assert "something on the map is 0." in why and "needs 0.22 m" in why, why
    narrow = WALLS.copy()
    narrow[20:27, 59:61] = narrow[33:40, 59:61] = True
    why = why_not(Ground(narrow, RES, (0.0, 0.0), RADIUS), None, ROOMS[0], ROOMS[1])[0]
    assert "the widest way is 0.3" in why or "the widest way is 0.2" in why, why
    assert "needs 0.44 m" in why, why
    assert inscribed("[[0.3, 0.2], [0.3, -0.2], [-0.3, -0.2], [-0.3, 0.2]]", 0.1) == 0.2
    assert inscribed("", 0.3) == inscribed("[]", 0.3) == inscribed("nonsense", 0.3) == 0.3

    assert places_of(["1,2", " -1,2,0.5"]) == ([(None, [1.0, 2.0]), (None, [-1.0, 2.0, 0.5])], "map")
    with tempfile.TemporaryDirectory(prefix="round_") as folder:
        name = os.path.join(folder, "places.yaml")
        for text, said in (("places: [[1, 2], {name: shelf, at: [3, 4, 0.5]}]", None), ("places: [[1]]", "place 1 has to be"),
                           ("[1, 2]", "a list `places:`"), ("places: []", "has to be a place"),
                           ("places: [[1, .inf]]", "finite"), ("places: [{at: [1, yes]}]", "place 1 has to be")):
            with open(name, "w") as f:
                f.write(text)
            try:
                found = places_of([name])
                assert said is None and found[0] == [(None, [1, 2]), ("shelf", [3, 4, 0.5])], (text, found)
            except CannotAsk as e:
                assert said and said in str(e), (text, str(e))
    for wrong in (["1,2", "x"], ["1,nan"]):
        try:
            places_of(wrong)
        except CannotAsk:
            continue
        raise AssertionError(f"{wrong} was taken")
    print("ok    reasons")


def asks():
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav2_msgs.action import ComputePathToPose, FollowWaypoints
    from nav2_msgs.msg import MissedWaypoint
    from nav2_msgs.srv import GetCostmap
    from nav_msgs.msg import OccupancyGrid
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from tf2_ros import StaticTransformBroadcaster

    rclpy.init()
    node, costmap = Node("world"), Node("global_costmap", namespace="/global_costmap")
    costmap.declare_parameter("robot_radius", RADIUS)
    ground, began = Ground(SEEN, RES, (0.0, 0.0), RADIUS), time.monotonic()
    asked, sent, cancelled = [], [], []
    group = ReentrantCallbackGroup()

    def plan(handle):
        goal, result = handle.request, ComputePathToPose.Result()
        at = lambda p: (p.pose.position.x, p.pose.position.y)
        start = at(goal.start) if goal.use_start else ROOMS[0]
        asked.append((start, at(goal.goal)))
        why = why_not(ground, None, start, at(goal.goal))
        if why:
            result.error_code = 204 if "off the map" in why[0] else 208
            handle.abort()
        else:
            result.path.poses = [PoseStamped(), goal.goal]
            handle.succeed()
        return result

    def follow(handle):
        sent.append([round(p.pose.position.x, 1) for p in handle.request.poses])
        result = FollowWaypoints.Result()
        for k, pose in enumerate(handle.request.poses):
            handle.publish_feedback(FollowWaypoints.Feedback(current_waypoint=k))
            for _ in range(10):
                if handle.is_cancel_requested:
                    cancelled.append(True)
                    handle.canceled()
                    return result
                time.sleep(0.05)
            # The door is still shut.
            if pose.pose.position.x > 6.0:
                result.missed_waypoints.append(MissedWaypoint(index=k, goal=pose, error_code=208))
        handle.succeed()
        return result

    def costs(_, answer):
        m = answer.map.metadata
        m.size_y, m.size_x, m.resolution = *SEEN.shape, RES
        answer.map.data = np.where(SEEN, 254, 0).astype(np.uint8).ravel().tolist()
        return answer

    servers = [ActionServer(node, ComputePathToPose, "compute_path_to_pose", plan, callback_group=group,
                            # Not active yet, as while it starts.
                            goal_callback=lambda _: GoalResponse.REJECT if time.monotonic() < began + 4.0
                            else GoalResponse.ACCEPT),
               ActionServer(node, FollowWaypoints, "follow_waypoints", follow, callback_group=group,
                            cancel_callback=lambda _: CancelResponse.ACCEPT)]
    costmap.create_service(GetCostmap, "get_costmap", costs)
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id, t.transform.rotation.w = "map", "base_link", 1.0
    t.transform.translation.x, t.transform.translation.y = ROOMS[0]
    fixed = StaticTransformBroadcaster(node)
    fixed.sendTransform(t)
    executor = MultiThreadedExecutor(4)
    executor.add_node(node)
    executor.add_node(costmap)

    def run(*args, stop=False):
        began = time.monotonic()
        with tempfile.TemporaryFile("w+") as said:
            p = subprocess.Popen([sys.executable, SCRIPT, *args], stdout=said, stderr=subprocess.STDOUT)
            while p.poll() is None:
                assert time.monotonic() < began + 40, "it does not end"
                executor.spin_once(timeout_sec=0.05)
                if stop and sent:
                    p.send_signal(signal.SIGINT)
                    stop = False
            said.seek(0)
            text = said.read()
        print("".join(f"      {line}\n" for line in text.splitlines()), end="")
        return p.returncode, text

    flat = [f"{x},{y}" for x, y in ROOMS]
    # There is no map yet, which makes the reasons poorer, but not the answers.
    code, text = run(*flat)
    assert code == 1 and text.count("can be reached\n") == 2 and "does not show why" in text, (code, text)
    maps = node.create_publisher(OccupancyGrid, "/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    m = OccupancyGrid()
    m.header.frame_id, m.info.resolution, m.info.origin.orientation.w = "map", RES, 1.0
    m.info.height, m.info.width = WALLS.shape
    m.data = np.where(WALLS, 100, 0).astype(np.int8).ravel().tolist()
    maps.publish(m)
    del asked[:]
    code, text = run(*flat, "-9,1.5")
    lines = text.splitlines()
    assert code == 1 and len(lines) == 5 and not sent, (code, text, sent)
    assert "place 3 of 5 is shut for now: the way is closed by something that is not on the map at (5.9" in lines[2], text
    assert "place 4 of 5 cannot be reached: the way is closed by something on the map" in lines[3], text
    assert "place 5 of 5 cannot be reached: it is off the map" in lines[4], text
    # Each from the last that could be reached.
    assert [round(a[0], 1) for a, _ in asked] == [1.5, 1.5, 4.5, 4.5, 4.5], asked
    print("ok    only asked")
    code, text = run(*flat, "--go")
    assert code == 1 and sent == [[1.5, 4.5, 7.5]] and "place 3 of 4 was missed" in text and "2 of 4 places" in text, (text, sent)
    print("ok    to those that can be reached")
    del sent[:]
    assert run(*flat, "--go-if-all")[0] == 1 and not sent, sent
    assert run(*flat[:2], "--go-if-all")[0] == 0 and sent == [[1.5, 4.5]], sent
    print("ok    only if all can be reached")
    del sent[:]
    assert run(*flat, "--go", stop=True)[0] == 1
    for _ in range(20):
        executor.spin_once(timeout_sec=0.05)
    assert cancelled == [True], "the robot goes on"
    print("ok    stopped")
    if importlib.util.find_spec("nav2_simple_commander") is None:
        print("      nav2_simple_commander is not installed")
    else:
        program = subprocess.Popen([sys.executable, "-c", PROGRAM], env=dict(os.environ, PYTHONPATH=os.pathsep.join(
            [HERE, os.environ.get("PYTHONPATH", "")])))
        while program.poll() is None:
            executor.spin_once(timeout_sec=0.05)
        assert program.returncode == 0, program.returncode
        print("ok    in a program with nav2_simple_commander")
    for server in servers:
        server.destroy()
    sys.stdout.flush()


def nobody():
    env = dict(os.environ, ROS_DOMAIN_ID=str(int(os.environ.get("ROS_DOMAIN_ID", "40")) + 1))
    done = subprocess.run([sys.executable, SCRIPT, "1,1"], env=env, capture_output=True, text=True, timeout=60)
    assert done.returncode == 2 and "is Nav2 running" in done.stderr, done
    print("ok    no Nav2")


if __name__ == "__main__":
    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    reasons()
    nobody()
    asks()
    # Threads of the executor are left alone.
    os._exit(0)
