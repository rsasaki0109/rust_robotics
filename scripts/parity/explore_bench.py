"""Lets SLAM Toolbox, Nav2 and explore_lite map the buildings of our explorer.

    python3 explore_bench.py nav2 ROOMS SEED OUT [--limit SECONDS] [--as-shipped]
    python3 explore_bench.py node ROOMS SEED OUT [--limit SECONDS]
    python3 explore_bench.py ours ROOMS SEED OUT

The robot, the building, the scanner and the wheels that slip are the same: the
example `explore_bench` moves all. `nav2` needs ROS 2 Jazzy with nav2_bringup and
slam_toolbox, and explore_lite built from source, sourced; see README.md. `node` is our
navigator_node, by the same topics in real time; once the map is ready it is sent to
six places without any other localizer. `ours` is the library without ROS.
Prints one line of JSON.
"""

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TOOL = os.path.join(
    os.environ.get("CARGO_TARGET_DIR", os.path.join(REPO, "target")),
    "release", "examples", "explore_bench")
STEP = 0.02
SCAN_RANGE = 8.0
# Nothing of theirs has finished if the robot has stood still for so long [s].
STANDS = 120.0
NODE = os.path.join(REPO, "ros2_nodes", "navigator_node", "target", "release", "navigator_node")
# Where our node goes on its map: to these shares of the way that it has driven.
VISITS = (0.25, 0.6, 0.45, 0.8, 0.1, 0.7)


def tool(*args):
    out = subprocess.run([TOOL, *map(str, args)], check=True, capture_output=True, text=True)
    return json.loads(out.stdout)


def score(rooms, seed, out, result):
    if os.path.exists(out + ".yaml"):
        result.update(tool("score", rooms, seed, out + ".yaml"))
    print(json.dumps(result), flush=True)


def ours(rooms, seed, out):
    score(rooms, seed, out, {"who": "ours", "rooms": rooms, "seed": seed,
                             **tool("ours", rooms, seed, out)})


def errors(off):
    if not off:
        return {}
    return {"pose_rms": round(math.sqrt(sum(d * d for d in off) / len(off)), 4),
            "pose_max": round(max(off), 4)}


def cpu_of(group):
    """Seconds of CPU that each living process of the group has used, by name."""
    tick = os.sysconf("SC_CLK_TCK")
    used = {}
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            with open(f"/proc/{pid}/stat") as f:
                name, rest = f.read().split("(", 1)[1].rsplit(")", 1)
        except (OSError, IndexError):
            continue
        rest = rest.split()
        if int(rest[2]) == group:
            used[f"{name}:{pid}"] = (int(rest[11]) + int(rest[12])) / tick
    return used


def by_ros(who, rooms, seed, out, limit, as_shipped):
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import (Buffer, StaticTransformBroadcaster, TransformBroadcaster,
                         TransformListener)

    if who == "nav2":
        from ament_index_python.packages import get_package_share_directory
        from explore_lite_msgs.msg import ExploreStatus

    logs = open(out + ".ros.txt", "w")

    def ros2(*command):
        # By this Python, whatever `python3` is.
        command = [sys.executable, shutil.which("ros2"), *command]
        return subprocess.Popen(command, stdout=logs, stderr=logs, start_new_session=True)

    rclpy.init()
    node = Node("explore_bench")
    told = [0.0, 0.0]
    status = [None]

    def on_twist(m):
        # Nav2 sends either kind, by its parameters.
        t = getattr(m, "twist", m)
        told[:] = [t.linear.x, t.angular.z]

    node.create_subscription(Twist, "/cmd_vel", on_twist, 10)
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    history = []

    def on_status(m):
        status[0] = m.status
        history.append(m.status)

    if who == "nav2":
        node.create_subscription(ExploreStatus, "/explore/status", on_status, latched)

    def on_text(m):
        status[0] = m.data
        history.append(m.data)

    if who == "node":
        # The latter only comes with goals, that is, afterwards.
        node.create_subscription(String, "/exploration_status", on_text, latched)
        node.create_subscription(String, "/navigation_status", on_text, latched)
    clock = node.create_publisher(Clock, "/clock", 10)
    scans = node.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
    odometry = node.create_publisher(Odometry, "/odom", 10)
    tf, fixed = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    buffer = Buffer()
    TransformListener(buffer, node)

    def transform(parent, child, stamp, x=0.0, y=0.0, yaw=0.0):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    base = subprocess.Popen([TOOL, "serve", str(rooms), str(seed), out + ".log"],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    zero = Time(seconds=1000).to_msg()
    fixed.sendTransform([transform("base_footprint", "base_link", zero),
                         transform("base_link", "base_scan", zero)])
    state = {"steps": 0, "late": 0.0, "touched": 0, "way": 0.0}
    waiting = []  # poses to look up once the transform is there
    off = []
    track = []

    def stamp_of(t):
        return Time(nanoseconds=round((1000.0 + t) * 1e9)).to_msg()

    def step():
        base.stdin.write(f"{told[0]} {told[1]}\n")
        v = [float(n) for n in base.stdout.readline().split()]
        speed, turn, state["way"], state["touched"], t, x, y, yaw, tx, ty, _ = v[:11]
        state["time"] = t
        state["steps"] += 1
        stamp = stamp_of(t)
        clock.publish(Clock(clock=stamp))
        tf.sendTransform(transform("odom", "base_footprint", stamp, x, y, yaw))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = speed, turn
        odometry.publish(o)
        if len(v) > 11:
            m = LaserScan()
            m.header.stamp, m.header.frame_id = stamp, "base_scan"
            m.angle_min, m.angle_increment = -math.pi, math.radians(1.0)
            m.angle_max = m.angle_min + 359 * m.angle_increment
            m.scan_time, m.range_min, m.range_max = STEP * 10, 0.02, SCAN_RANGE
            m.ranges = v[11:]
            scans.publish(m)
            waiting.append((t, tx, ty))
        while waiting and t - waiting[0][0] > 0.5:
            at, tx, ty = waiting.pop(0)
            try:
                p = buffer.lookup_transform("map", "base_footprint", Time.from_msg(stamp_of(at)))
                track.append((p.transform.translation.x, p.transform.translation.y))
                off.append(math.hypot(p.transform.translation.x - tx, p.transform.translation.y - ty))
            except Exception:  # not yet a map
                pass

    began = time.monotonic()

    def drive_until(done, most):
        """Real time, as their timers partly go by the clock on the wall."""
        end = state.get("time", 0.0) + most
        while state.get("time", 0.0) < end and not done():
            step()
            ahead = began + state["steps"] * STEP
            while (left := ahead - time.monotonic()) > 0:
                rclpy.spin_once(node, timeout_sec=left)
            rclpy.spin_once(node, timeout_sec=0)
            state["late"] = max(state["late"], -left)
        return done()

    groups, used = [], {}
    result = {"who": "nav2", "rooms": rooms, "seed": seed}
    if who == "node":
        result["who"] = "node"
        for old in (out + ".yaml", out + ".pgm"):
            if os.path.exists(old):
                os.remove(old)
        try:
            env = {**os.environ, "NAVIGATOR_EXPLORE": out + ".yaml", "NAVIGATOR_USE_SIM_TIME": "true",
                   "NAVIGATOR_LASER_X": "0"}
            groups.append(subprocess.Popen([NODE], env=env, stdout=logs, stderr=logs, start_new_session=True))
            if not drive_until(lambda: "Exploring" in history, 20.0):
                raise RuntimeError("navigator_node did not begin, see " + out + ".ros.txt")
            start, complete = state["time"], []

            def finished():
                if status[0] in ("Returning", "Finished") and not complete:
                    complete.append(state["time"] - start)
                return status[0] == "Finished" or groups[0].poll() is not None

            result["finished"] = drive_until(finished, limit)
            result["explored_after"] = round(complete[0], 1) if complete else None
            result["time"] = round(state["time"] - start, 1)
            result["way"] = round(state["way"], 1)
            result["back"] = bool(track) and math.hypot(*track[-1]) < 0.5
            used = cpu_of(groups[0].pid)
            result["cpu"] = round(sum(used.values()), 1)
            result["cpu_share"] = round(result["cpu"] / result["time"], 3)
            result["late"] = round(state["late"], 3)
            result.update(errors(off))
            # Now with goals, and by nothing but its own map.
            goals = node.create_publisher(PoseStamped, "/goal_pose", 10)
            drive_until(lambda: goals.get_subscription_count() > 0, 10.0)
            off.clear()
            reached = 0
            for share in VISITS:
                g = PoseStamped()
                g.header.frame_id = "map"
                g.pose.position.x, g.pose.position.y = track[int(share * result["time"] * 5)]
                g.pose.orientation.w = 0.0
                history.clear()
                goals.publish(g)
                drive_until(lambda: "Reached" in history or "Failed" in history, 180.0)
                reached += "Reached" in history
            result["visits"] = f"{reached} of {len(VISITS)}"
            result.update({"visits_" + k: v for k, v in errors(off).items()})
            result["touched"] = int(state["touched"])
        finally:
            for g in groups:
                if g.poll() is None:
                    os.killpg(g.pid, signal.SIGINT)
                    g.wait(timeout=10)
            base.stdin.close()
            base.wait(timeout=10)
        return score(rooms, seed, out, result)
    try:
        groups.append(ros2("launch", "nav2_bringup", "bringup_launch.py", "slam:=True",
                             "use_sim_time:=True"))
        up = drive_until(
            lambda: groups[0].poll() is not None or buffer.can_transform("map", "base_footprint", Time())
            and node.count_publishers("/global_costmap/costmap") > 0
            and node.count_subscribers("/goal_pose") > 0, 90.0)
        drive_until(lambda: False, 10.0)
        if not up or groups[0].poll() is not None:
            raise RuntimeError("Nav2 did not come up, see " + out + ".ros.txt")
        start, way = state["time"], state["way"]
        cpu = {}
        for g in groups:
            cpu.update(cpu_of(g.pid))
        groups.append(ros2(
            "run", "explore_lite", "explore", "--ros-args", "--params-file",
            os.path.join(get_package_share_directory("explore_lite"), "config", "params.yaml"),
            "-p", "use_sim_time:=true", "-p", f"blacklist_reached:={str(not as_shipped).lower()}"))
        S = ExploreStatus
        still = {"way": way, "since": start}
        complete = []

        def done():
            if S.EXPLORATION_COMPLETE in history and not complete:
                complete.append(state["time"] - start)
            if state["way"] - still["way"] > 0.1:
                still.update(way=state["way"], since=state["time"])
            return status[0] == S.RETURNED_TO_ORIGIN or state["time"] - still["since"] > STANDS

        drive_until(done, limit)
        result["back"] = status[0] == S.RETURNED_TO_ORIGIN
        result["finished"] = bool(complete)
        result["explored_after"] = complete[0] if complete else None
        ended = state["time"] if result["back"] else (
            still["since"] if state["time"] - still["since"] > STANDS else state["time"])
        result["time"] = round(ended - start, 1)
        result["way"] = round(state["way"] - way, 1)
        result["touched"] = int(state["touched"])
        for g in groups:
            for name, seconds in cpu_of(g.pid).items():
                used[name] = seconds - cpu.get(name, 0.0)
        lived = state["time"] - start
        result["cpu"] = round(sum(used.values()), 1)
        result["cpu_share"] = round(sum(used.values()) / lived, 3)
        result["cpu_of"] = {n.split(":")[0]: round(s, 1) for n, s in used.items() if s > 1}
        result["late"] = round(state["late"], 3)
        result.update(errors(off))
        saver = ros2("run", "nav2_map_server", "map_saver_cli", "-f", out,
                       "--ros-args", "-p", "map_subscribe_transient_local:=true", "-p",
                       "save_map_timeout:=20.0")
        groups.append(saver)
        # Its map is drawn anew every 5 s.
        drive_until(lambda: saver.poll() is not None, 40.0)
    finally:
        for g in groups:
            for sig in (signal.SIGINT, signal.SIGKILL):
                try:
                    os.killpg(g.pid, sig)
                except ProcessLookupError:
                    break
                time.sleep(3 if sig == signal.SIGINT else 0)
        base.stdin.close()
        base.wait(timeout=10)
    score(rooms, seed, out, result)


def main():
    a = argparse.ArgumentParser()
    a.add_argument("who", choices=["nav2", "node", "ours"])
    a.add_argument("rooms", type=int)
    a.add_argument("seed", type=int)
    a.add_argument("out")
    a.add_argument("--limit", type=float, default=3600.0)
    a.add_argument("--as-shipped", action="store_true",
                   help="without blacklist_reached, which explore_lite's README advises "
                        "against exploring for ever")
    a = a.parse_args()
    if a.who == "ours":
        ours(a.rooms, a.seed, a.out)
    else:
        by_ros(a.who, a.rooms, a.seed, a.out, a.limit, a.as_shipped)


if __name__ == "__main__":
    sys.exit(main())
