"""Nav2 drives, and only who tells it where it is differs: AMCL or SLAM Toolbox, or our locator_node.

    python3 locate_bench.py map    toolbox|ours ROOMS SEED OUT   # makes the map while Nav2 drives
    python3 locate_bench.py place  amcl|ours    ROOMS SEED OUT   # on the true map

The robot, the building, the scanner and the wheels that slip are those of explore_bench.py. Needs ROS 2
Jazzy with nav2_bringup and slam_toolbox, sourced, locator_node and the example `explore_bench`. Nav2 has the
parameters it comes with, and
goes from place to place in real time. Prints one line of JSON.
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

from explore_bench import REPO, SCAN_RANGE, STEP, TOOL, cpu_of, errors, tool

NODE = os.path.join(REPO, "ros2_nodes", "navigator_node", "target", "release", "locator_node")
# Where Nav2 is sent on the map: to these shares of the way that our explorer takes in this building.
VISITS = (0.25, 0.6, 0.45, 0.8)
# To make the map it follows the beginning of that way, as Nav2 takes no goal off the map: so far each
# time, and all together [m].
STRIDE, WAY = 3.0, 60.0
MOST = 120.0
TRIES = 4


def places(what, rooms, seed, folder):
    way = f"{folder}/way_{rooms}_{seed}"
    if not os.path.exists(way + ".log"):
        tool("ours", rooms, seed, way)
    with open(way + ".log") as f:
        way = [tuple(map(float, line.split(" ", 7)[4:6])) for line in f]
    if what == "map":
        goals, gone, since = [], 0.0, 0.0
        for a, b in zip(way, way[1:]):
            gone, since = gone + math.dist(a, b), since + math.dist(a, b)
            if since >= STRIDE and gone < WAY:
                goals.append(b)
                since = 0.0
        return goals
    return [way[int(share * len(way))] for share in VISITS]


def run(what, who, rooms, seed, out):
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformListener

    goals = places(what, rooms, seed, os.path.dirname(out))
    logs = open(out + ".ros.txt", "w")
    for old in (out + ".yaml", out + ".pgm"):
        if os.path.exists(old):
            os.remove(old)
    if what == "place":
        subprocess.run([TOOL, "floor", str(rooms), str(seed), out + ".true.yaml"], check=True)

    def ros2(*command):
        # By this Python, whatever `python3` is.
        command = [sys.executable, shutil.which("ros2"), *command]
        return subprocess.Popen(command, stdout=logs, stderr=logs, start_new_session=True)

    rclpy.init()
    node = Node("locate_bench")
    # `rclpy.spin_once(node)` begins anew each time, and the answers to services never have their turn.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    told = [0.0, 0.0]

    def on_twist(m):
        t = getattr(m, "twist", m)
        told[:] = [t.linear.x, t.angular.z]

    node.create_subscription(Twist, "/cmd_vel", on_twist, 10)
    clock = node.create_publisher(Clock, "/clock", 10)
    scans = node.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
    odometry = node.create_publisher(Odometry, "/odom", 10)
    said = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    tf, fixed = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    buffer = Buffer()
    TransformListener(buffer, node)
    client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    # It turns goals down until it is active.
    state_of = node.create_client(GetState, "/bt_navigator/get_state")
    asked = []

    def active():
        if asked and asked[-1].done():
            if asked[-1].result().current_state.label == "active":
                return True
            asked.clear()
        if not asked and state_of.service_is_ready():
            asked.append(state_of.call_async(GetState.Request()))
        return False

    def transform(parent, child, stamp, x=0.0, y=0.0, yaw=0.0):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    base = subprocess.Popen([TOOL, "serve", str(rooms), str(seed), out + ".log"],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    # From near zero: a node that hears the clock late takes the jump for time that it has waited.
    stamp_of = lambda t: Time(nanoseconds=round((1.0 + t) * 1e9)).to_msg()
    fixed.sendTransform([transform("base_footprint", "base_link", stamp_of(0.0)),
                         transform("base_link", "base_scan", stamp_of(0.0))])
    state = {"steps": 0, "late": 0.0, "touched": 0, "way": 0.0, "time": 0.0}
    waiting, off, turned = [], [], []

    def step():
        base.stdin.write(f"{told[0]} {told[1]}\n")
        v = [float(n) for n in base.stdout.readline().split()]
        speed, turn, state["way"], state["touched"], t, x, y, yaw, tx, ty, tyaw = v[:11]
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
        if state["steps"] % 5 == 0:
            waiting.append((t, tx, ty, tyaw))
        # What Nav2 knows at that moment, not what is known of it afterwards.
        while waiting and t - waiting[0][0] > 0.1:
            at, tx, ty, tyaw = waiting.pop(0)
            try:
                p = buffer.lookup_transform("map", "base_footprint", Time.from_msg(stamp_of(at))).transform
            except Exception:  # not yet
                continue
            yaw = 2 * math.atan2(p.rotation.z, p.rotation.w)
            off.append(math.hypot(p.translation.x - tx, p.translation.y - ty))
            turned.append(math.degrees(abs(math.remainder(yaw - tyaw, math.tau))))

    began = time.monotonic()

    def go_on(done, most):
        """Real time, as their timers partly go by the clock on the wall."""
        end = state["time"] + most
        while state["time"] < end and not done():
            step()
            ahead = began + state["steps"] * STEP
            while (left := ahead - time.monotonic()) > 0:
                executor.spin_once(timeout_sec=left)
            executor.spin_once(timeout_sec=0)
            state["late"] = max(state["late"], -left)
        return done()

    result = {"what": what, "who": who, "rooms": rooms, "seed": seed}
    groups = []
    try:
        more = {"NAVIGATOR_USE_SIM_TIME": "true", "NAVIGATOR_MAP": out + (".true.yaml" if what == "place" else ".yaml")}
        args = ["use_sim_time:=True", "use_composition:=False"]
        if who == "ours":
            groups.append(subprocess.Popen([NODE], env={**os.environ, **more}, stdout=logs, stderr=logs,
                                           start_new_session=True))
            args.append("use_localization:=False")
        elif what == "map":
            args.append("slam:=True")
        else:
            args.append("map:=" + out + ".true.yaml")
        groups.append(ros2("launch", "nav2_bringup", "bringup_launch.py", *args))
        if what == "place":
            # Until it is taken: Nav2 does not wait for ever, and AMCL does not listen at once.
            for _ in range(60):
                m = PoseWithCovarianceStamped()
                m.header.frame_id = "map"
                m.header.stamp = stamp_of(state["time"])
                m.pose.pose.orientation.w = 1.0
                m.pose.covariance[0] = m.pose.covariance[7] = 0.25
                m.pose.covariance[35] = 0.07
                said.publish(m)
                if go_on(lambda: buffer.can_transform("map", "base_footprint", Time()), 1.0):
                    break
        up = go_on(lambda: buffer.can_transform("map", "base_footprint", Time())
                   and client.server_is_ready() and active(), 90.0)
        go_on(lambda: False, 5.0)
        if not up:
            raise RuntimeError("Nav2 did not come up, see " + out + ".ros.txt")
        off.clear()
        turned.clear()
        used = {}
        for g in groups:
            used.update(cpu_of(g.pid))
        start, way = state["time"], state["way"]
        reached = again = 0
        for x, y in goals:
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.w = 1.0
            # On a busy computer Nav2 gives up when one of its servers is 20 ms late. One would send it again.
            for attempt in range(TRIES):
                again += attempt > 0
                sent = client.send_goal_async(goal)
                if not go_on(sent.done, 10.0) or not sent.result().accepted:
                    continue
                ended = sent.result().get_result_async()
                if not go_on(ended.done, MOST):
                    sent.result().cancel_goal_async()
                    go_on(ended.done, 10.0)
                    break
                if ended.result().status == GoalStatus.STATUS_SUCCEEDED:
                    reached += 1
                    break
        result["again"] = again
        result.update({"reached": f"{reached} of {len(goals)}", "touched": int(state["touched"]),
                       "time": round(state["time"] - start, 1), "way": round(state["way"] - way, 1)})
        result.update(errors(off))
        if off:
            result["pose_95"] = round(sorted(off)[int(0.95 * len(off))], 4)
            result["yaw_mean"] = round(sum(turned) / len(turned), 2)
        now = {}
        for g in groups:
            now.update(cpu_of(g.pid))
        spent = {n: s - used.get(n, 0.0) for n, s in now.items()}
        mine = ("locator_node", "amcl", "async_slam_tool", "sync_slam_toolb")
        result["cpu"] = round(sum(s for n, s in spent.items() if n.split(":")[0] in mine), 1)
        result["cpu_all"] = round(sum(spent.values()), 1)
        result["late"] = round(state["late"], 3)
        if what == "map":
            if who == "ours":
                groups[0].send_signal(signal.SIGINT)
                go_on(lambda: groups[0].poll() is not None, 20.0)
            else:
                saver = ros2("run", "nav2_map_server", "map_saver_cli", "-f", out, "--ros-args", "-p",
                             "map_subscribe_transient_local:=true", "-p", "save_map_timeout:=20.0")
                groups.append(saver)
                # Its map is drawn anew every 5 s.
                go_on(lambda: saver.poll() is not None, 40.0)
            result.update(tool("score", rooms, seed, out + ".yaml"))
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
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("what", choices=["map", "place"])
    a.add_argument("who", choices=["toolbox", "amcl", "ours"])
    a.add_argument("rooms", type=int)
    a.add_argument("seed", type=int)
    a.add_argument("out")
    a = a.parse_args()
    if a.who == ("amcl" if a.what == "map" else "toolbox"):
        sys.exit(f"{a.who} does not do that")
    run(a.what, a.who, a.rooms, a.seed, os.path.abspath(a.out))
