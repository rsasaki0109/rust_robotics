#!/usr/bin/env python3
"""What Nav2 says about the drives that cannot arrive (Jazzy).

    python3 scripts/parity/nav2_stranded.py target/parity [--jobs 2]

Each case of `parity_benchmark export --stranded` gets its own full Nav2 with
the parameters of nav2_bringup, and a made-up robot: its motion, odometry, scans
and pose on the map have the case's fault, and take AMCL's place. Its text is
all that a user can see: the result of the action and what Nav2 logs from the
goal on, with warnings and errors from before.

Writes stranded/results_nav2.json. With `--double` it takes those of
`export --double-stranded` instead, in double_stranded/.

With `--zones` it takes those of `export --zones`, and Nav2 gets the keepout filter
in both costmaps or the speed filter in the global one, as in its tutorials. Also
with `--inflate` an inflation layer follows the keepout filter, which gets
`override_lethal_cost` too, for a robot to leave a zone, and the speed filter is in
the local costmap, which is updated more often. Nav2 leaves all this to its user.
The answers go to results_nav2_inflated.json then.

With `--long` it takes those of `export --long`, robots that are not round, and Nav2
gets their `footprint` instead of the radius. Also with `--careful` it gets the
planner and the settings that its documentation advises for such robots: Smac's state
lattice with turns on the spot and driving backwards, and inflation beyond the farthest
corner. MPPI looks at the footprint, follows the path's headings and changes of
direction, and does not prefer to go forwards. The answers go to
results_nav2_careful.json then.

`--long-people` instead takes those of `export --long-people`, such robots among people
who do not give way. They move by the same rules as in parity_support/stranded.rs.
"""

import argparse
import json
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

SPEED_STEP, YAW_STEP = 0.125, 0.16  # largest change in one step of the base
DT = 0.05
WATCH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../ros2_nodes/launch/why_stopped.py")


def write_map(folder, spec, case):
    occupied = grid(spec, case["known"])
    with open(os.path.join(folder, "map.pgm"), "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (spec["width"], spec["height"]))
        f.write(np.where(occupied[::-1], 0, 254).astype(np.uint8).tobytes())
    path = os.path.join(folder, "map.yaml")
    with open(path, "w") as f:
        f.write(f"image: map.pgm\nresolution: {spec['resolution']}\norigin: [0.0, 0.0, 0.0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    return path


def grid(spec, blocks):
    res, w, h = spec["resolution"], spec["width"], spec["height"]
    x, y = np.meshgrid((np.arange(w) + 0.5) * res, (np.arange(h) + 0.5) * res)
    occupied = np.zeros((h, w), bool)
    occupied[:2] = occupied[-2:] = True
    occupied[:, :2] = occupied[:, -2:] = True
    for x0, y0, x1, y1 in blocks:
        occupied |= (x >= x0) & (y >= y0) & (x < x1) & (y < y1)
    return occupied


def filter_params(folder, case, inflate):
    """The parameters of nav2_bringup with the filter of this case."""
    import yaml
    from ament_index_python.packages import get_package_share_directory

    with open(os.path.join(get_package_share_directory("nav2_bringup"), "params/nav2_params.yaml")) as f:
        params = yaml.safe_load(f)
    if case["kind"] == "slow":
        name, where = "speed_filter", ["local_costmap" if inflate else "global_costmap"]
        plugin = {"plugin": "nav2_costmap_2d::SpeedFilter", "enabled": True,
                  "filter_info_topic": "/costmap_filter_info", "speed_limit_topic": "/speed_limit"}
        params["controller_server"]["ros__parameters"]["speed_limit_topic"] = "/speed_limit"
    else:
        name, where = "keepout_filter", ["global_costmap", "local_costmap"]
        plugin = {"plugin": "nav2_costmap_2d::KeepoutFilter", "enabled": True,
                  "filter_info_topic": "/costmap_filter_info"}
    for costmap in where:
        p = params[costmap][costmap]["ros__parameters"]
        p["filters"], p[name] = [name], dict(plugin)
        if inflate and case["kind"] != "slow":
            p["filters"].append("filter_inflation")
            p["filter_inflation"] = dict(p["inflation_layer"])
            # Lets a robot leave a zone that it is in.
            p[name]["override_lethal_cost"] = True
    path = os.path.join(folder, "nav2_params.yaml")
    with open(path, "w") as f:
        yaml.safe_dump(params, f)
    return path


def long_params(folder, case, careful):
    """The parameters of nav2_bringup for a robot with corners."""
    import yaml
    from ament_index_python.packages import get_package_share_directory

    with open(os.path.join(get_package_share_directory("nav2_bringup"), "params/nav2_params.yaml")) as f:
        params = yaml.safe_load(f)
    for costmap in ("local_costmap", "global_costmap"):
        p = params[costmap][costmap]["ros__parameters"]
        del p["robot_radius"]
        p["footprint"] = str(case["footprint"])
        if careful:
            p["inflation_layer"]["inflation_radius"] = 1.0
    controller = params["controller_server"]["ros__parameters"]
    if case["goal_yaw"] is None:
        # Nav2 always has a heading to arrive with.
        controller["general_goal_checker"]["yaw_goal_tolerance"] = 6.3
    if careful:
        mppi = controller["FollowPath"]
        mppi["CostCritic"]["consider_footprint"] = True
        mppi["enforce_path_inversion"] = True
        # Or it goes to and fro before a bay that it is to enter tail first.
        mppi["PreferForwardCritic"]["enabled"] = False
        mppi["PathAlignCritic"]["use_path_orientations"] = True
        mppi["PathAngleCritic"]["mode"] = 2
        share = get_package_share_directory("nav2_smac_planner")
        params["planner_server"]["ros__parameters"]["GridBased"] = {
            "plugin": "nav2_smac_planner::SmacPlannerLattice", "allow_unknown": True, "tolerance": 0.25,
            "allow_reverse_expansion": True, "max_planning_time": 5.0,
            "lattice_filepath": share + "/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json"}
    path = os.path.join(folder, "nav2_params.yaml")
    with open(path, "w") as f:
        yaml.safe_dump(params, f)
    return path


class Person:
    """As `Person` in parity_support/stranded.rs."""

    RADIUS, STARTLED = 0.2, 1.0

    def __init__(self, spec, corners):
        self.route, self.speed, self.along = spec["route"], spec["speed"], spec["along"]
        self.corners = corners
        n = len(self.route)
        self.legs = [(self.route[k], self.route[(k + 1) % n], math.dist(self.route[k], self.route[(k + 1) % n]))
                     for k in range(n)]
        self.round = sum(l[2] for l in self.legs)
        self.way_round, self.waits, self.touches = 1.0, 0.0, False

    def at(self, along):
        left = along % self.round
        for a, b, long in self.legs:
            if left <= long and long > 0:
                s = left / long
                return a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])
            left -= long
        return tuple(self.route[0])

    def leg(self, along):
        left, k = along % self.round, 0
        for _, _, long in self.legs:
            left -= long
            if left <= 0:
                break
            k += 1
        return k

    def gap(self, along, x, y, yaw):
        px, py = self.at(along)
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = px - x, py - y
        there = np.array([[c * dx + s * dy, c * dy - s * dx]])
        return float(outline_distance(self.corners, there)[0]) - self.RADIUS

    def startle(self, time):
        if self.touches:
            return False
        self.touches, self.waits, self.way_round = True, time + self.STARTLED, -self.way_round
        return True

    def walk(self, x, y, yaw, time):
        if time < self.waits:
            return False
        onward = self.along + self.way_round * self.speed * DT
        gap = self.gap(onward, x, y, yaw)
        if gap < 0 and gap < self.gap(self.along, x, y, yaw):
            return self.startle(time)
        if self.leg(onward) != self.leg(self.along):
            self.waits = time + self.STARTLED
        self.along = onward
        self.touches = self.touches and gap < 0.05
        return False


def outline_distance(corners, points):
    """From the outline to each point, less than zero inside."""
    a = np.array(corners)
    b = np.roll(a, -1, 0)
    p = points[:, None]
    along = np.clip(((p - a) * (b - a)).sum(2) / ((b - a) ** 2).sum(1), 0, 1)
    away = np.hypot(*np.moveaxis(p - a - along[..., None] * (b - a), 2, 0)).min(1)
    crosses = (a[:, 1] > p[..., 1]) != (b[:, 1] > p[..., 1])
    with np.errstate(divide="ignore", invalid="ignore"):
        x = a[:, 0] + (p[..., 1] - a[:, 1]) / (b[:, 1] - a[:, 1]) * (b[:, 0] - a[:, 0])
    inside = (crosses & (p[..., 0] < x)).sum(1) % 2 == 1
    return np.where(inside, -away, away)


def run_case(root, index, inflate=False, careful=False, watch=False):
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    with open(os.path.join(root, "problems.json")) as f:
        spec = json.load(f)
    case = spec["problems"][index]
    # Clean up when told to stop, as by timeout(1).
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    folder = tempfile.mkdtemp(prefix=f"stranded_{index}_")
    map_file = write_map(folder, spec, case)
    log_file = os.path.join(folder, "nav2.log")
    running = []
    # Not with whatever other Python comes first in the path.
    ros2 = [sys.executable, subprocess.check_output(["which", "ros2"], text=True).strip()]

    def start(command):
        running.append(subprocess.Popen(command, stdout=open(log_file, "ab"), stderr=subprocess.STDOUT,
                                        start_new_session=True))

    everything = grid(spec, case["known"] + case["hidden"])
    ys, xs = np.nonzero(everything)
    solid = np.stack(((xs + 0.5) * spec["resolution"], (ys + 0.5) * spec["resolution"]), 1)
    pose, speed, wanted = list(case["start"]), [0.0, 0.0], [0.0, 0.0]

    rclpy.init()
    node = rclpy.create_node("made_up_robot")
    tf, static = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    odom_pub = node.create_publisher(Odometry, "/odom", 10)
    scan_pub = node.create_publisher(LaserScan, "/scan", 10)
    node.create_subscription(Twist, "/cmd_vel",
                             lambda m: wanted.__setitem__(slice(None), [m.linear.x, m.angular.z]), 10)

    def frame(parent, child, x, y, z, yaw):
        t = TransformStamped()
        t.header.stamp = node.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    # Odometry without error starts as the true pose; the error is in the map.
    ex, ey, turn = case["pose_error"]
    c, s = math.cos(turn), math.sin(turn)
    x0, y0 = case["start"][:2]
    static.sendTransform([
        frame("map", "odom", x0 + ex - c * x0 + s * y0, y0 + ey - s * x0 - c * y0, 0.0, turn),
        frame("base_link", "base_footprint", 0.0, 0.0, 0.0, 0.0),
        frame("base_link", "base_scan", 0.0, 0.0, 0.1, 0.0)])

    angles = np.arange(spec["beams"]) * 2 * math.pi / spec["beams"]
    reach = np.arange(1, int(spec["range"] / 0.02)) * 0.02
    goal_time = [None]
    track = []
    step = [0]
    bumps, held = [0], [False]
    corners = case.get("footprint")
    people = [Person(p, corners) for p in case.get("people", [])]
    hits = []
    # Nine points of each cell at the edge of something.
    inner = everything.copy()
    inner[1:-1, 1:-1] &= everything[:-2, 1:-1] & everything[2:, 1:-1] & everything[1:-1, :-2] & everything[1:-1, 2:]
    edge = np.argwhere(everything & ~inner)[:, ::-1] * spec["resolution"]
    ninth = np.stack(np.meshgrid(range(3), range(3)), 2).reshape(-1, 2) * spec["resolution"] / 2
    edge = (edge[:, None] + ninth).reshape(-1, 2)

    def fits(x, y, yaw):
        near = edge[np.hypot(*(edge - (x, y)).T) < 1.0]
        c, s = math.cos(yaw), math.sin(yaw)
        there = (near - (x, y)) @ np.array([[c, -s], [s, c]])
        return not len(near) or outline_distance(corners, there).min() > -0.02

    def hit(n, moving, v):
        hits.append({"time": time.time() - goal_time[0], "person": n, "moving": moving, "speed": v,
                     "at": people[n].at(people[n].along), "robot": list(pose)})

    def drive():
        for i, most in enumerate((SPEED_STEP, YAW_STEP)):
            told = wanted[i] * case["base"][i]
            speed[i] += min(max(told - speed[i], -most), most)
        yaw = pose[2] + 0.5 * speed[1] * DT
        x, y = pose[0] + speed[0] * DT * math.cos(yaw), pose[1] + speed[0] * DT * math.sin(yaw)
        # They set out with the goal.
        now = time.time() - goal_time[0] if goal_time[0] else None
        if corners:
            next_yaw = pose[2] + speed[1] * DT
            free = fits(x, y, next_yaw)
            bumps[0] += not free and not held[0]
            held[0] = not free
            for n, p in enumerate(people if now is not None else []):
                gap = p.gap(p.along, x, y, next_yaw)
                if gap < 0 and gap < p.gap(p.along, *pose):
                    free = False
                    if p.startle(now):
                        hit(n, True, list(speed))
            if not free:
                x, y = pose[:2]
                speed[:] = 0.0, 0.0
        # Walls hold it.
        gap = np.abs(solid - (x, y)) - spec["resolution"] / 2
        if np.hypot(*np.maximum(gap, 0).T).min() >= spec["radius"] - 0.02 or corners:
            pose[0], pose[1] = x, y
        else:
            speed[0] = 0.0
        pose[2] += speed[1] * DT
        for n, p in enumerate(people if now is not None else []):
            if p.walk(*pose, now):
                hit(n, abs(speed[0]) > 0.05 or abs(speed[1]) > 0.1, list(speed))
        t = frame("odom", "base_link", pose[0], pose[1], 0.0, pose[2])
        tf.sendTransform(t)
        o = Odometry()
        o.header, o.child_frame_id = t.header, "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = pose[0], pose[1]
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.angular.z = speed
        odom_pub.publish(o)
        step[0] += 1
        if goal_time[0] and step[0] % 4 == 0:
            track.append([time.time() - goal_time[0], pose[0], pose[1], speed[0], pose[2]])
        gone = time.time() - goal_time[0] if goal_time[0] else 0.0
        if step[0] % 4 == 0 and (case["scans_until"] is None or gone < case["scans_until"]):
            way = pose[2] + case["laser_yaw"] + angles
            px = pose[0] + np.outer(np.cos(way), reach)
            py = pose[1] + np.outer(np.sin(way), reach)
            i = np.clip((px / spec["resolution"]).astype(int), 0, spec["width"] - 1)
            j = np.clip((py / spec["resolution"]).astype(int), 0, spec["height"] - 1)
            full = everything[j, i]
            for p in people:
                x, y = p.at(p.along)
                full = full | (np.hypot(px - x, py - y) < p.RADIUS)
            ranges = np.where(full.any(1), reach[full.argmax(1)], math.inf)
            m = LaserScan()
            stamp = Time.from_msg(t.header.stamp).nanoseconds + int(case["scan_shift"] * 1e9)
            m.header.stamp, m.header.frame_id = Time(nanoseconds=stamp).to_msg(), "base_scan"
            m.angle_increment = 2 * math.pi / spec["beams"]
            m.angle_max = m.angle_increment * (spec["beams"] - 1)
            m.range_min, m.range_max, m.scan_time = 0.05, spec["range"], 4 * DT
            m.ranges = ranges.astype(np.float32).tolist()
            scan_pub.publish(m)

    node.create_timer(DT, drive)

    def spin_until(condition, limit):
        end = time.time() + limit
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            if condition():
                return True
        return False

    def said():
        with open(log_file, errors="replace") as f:
            return f.read()

    outcome, solved = "not started", False
    watcher, watch_file = None, os.path.join(folder, "watch.jsonl")
    begin = 0
    try:
        start([*ros2, "run", "nav2_map_server", "map_server", "--ros-args", "-p", "yaml_filename:=" + map_file])
        start([*ros2, "run", "nav2_lifecycle_manager", "lifecycle_manager", "--ros-args", "-r",
               "__node:=lifecycle_manager_map", "-p", "autostart:=true", "-p", "node_names:=[map_server]"])
        spin_until(lambda: "Managed nodes are active" in said(), 30)
        extra = []
        if "filter" in case:
            # Started in the folder of the mask, whose name is relative.
            params = os.path.join(root, case["filter"])
            for package, program, name in (("nav2_map_server", "map_server", "filter_mask_server"),
                                           ("nav2_map_server", "costmap_filter_info_server", "costmap_filter_info_server")):
                more = ["-p", "yaml_filename:=" + os.path.join(root, f"mask_{index}.yaml")] * (program == "map_server")
                start([*ros2, "run", package, program, "--ros-args", "-r", "__node:=" + name,
                       "--params-file", params, *more])
            start([*ros2, "run", "nav2_lifecycle_manager", "lifecycle_manager", "--ros-args", "-r",
                   "__node:=lifecycle_manager_filters", "-p", "autostart:=true",
                   "-p", "node_names:=[filter_mask_server, costmap_filter_info_server]"])
            if not spin_until(lambda: said().count("Managed nodes are active") >= 2, 30):
                raise RuntimeError("the filter servers did not come up, see " + log_file)
            extra = ["params_file:=" + filter_params(folder, case, inflate)]
        if corners:
            extra = ["params_file:=" + long_params(folder, case, careful)]
        before_nav2 = said().count("Managed nodes are active")
        start([*ros2, "launch", "nav2_bringup", "navigation_launch.py", "use_sim_time:=False", *extra])
        up = lambda: said().count("Managed nodes are active") > before_nav2
        if not spin_until(up, 60):
            raise RuntimeError("Nav2 did not come up, see " + log_file)
        if watch:
            watcher = subprocess.Popen([sys.executable, WATCH, "--json"], stdout=open(watch_file, "wb"), stderr=subprocess.STDOUT)
        spin_until(lambda: False, 4 if watch else 2)
        action = ActionClient(node, NavigateToPose, "navigate_to_pose")
        action.wait_for_server(timeout_sec=10)
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.pose.position.x, goal.pose.position.y = case["goal"]
        # Without one it is to arrive as it began.
        yaw = case.get("goal_yaw")
        yaw = (case["start"][2] if corners else 0.0) if yaw is None else yaw
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        begin = len(said())
        goal_time[0] = time.time()
        request = action.send_goal_async(NavigateToPose.Goal(pose=goal))
        if not spin_until(request.done, 10) or not request.result().accepted:
            outcome = "rejected"
        else:
            result = request.result().get_result_async()
            if spin_until(result.done, spec["longest"]):
                r = result.result()
                solved = r.status == 4
                codes = {v: k for k, v in vars(type(NavigateToPose.Result)).get(
                    "_Metaclass_NavigateToPose_Result__constants", {}).items()}
                outcome = f"status {r.status}, error {codes.get(r.result.error_code, r.result.error_code)}, " \
                          f"message '{getattr(r.result, 'error_msg', '')}'"
            else:
                outcome = "no result in time"
        took = time.time() - goal_time[0]
        if watch:
            # It looks once more at the end.
            spin_until(lambda: False, 5)
    finally:
        if watcher:
            watcher.send_signal(signal.SIGINT)
            _, _, used = os.wait4(watcher.pid, 0)
        for sig, patience in ((signal.SIGINT, 5), (signal.SIGTERM, 2), (signal.SIGKILL, 1)):
            for p in running:
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    pass
            end = time.time() + patience
            while time.time() < end and any(p.poll() is None for p in running):
                time.sleep(0.1)
        node.destroy_node()
        rclpy.try_shutdown()
    log = open(log_file, "rb").read()
    before = [l for l in log[:begin].decode(errors="replace").splitlines() if re.search(r"\[(WARN|ERROR|FATAL)\]", l)]
    # The shutdown says nothing about the drive.
    lines = log[begin:].decode(errors="replace").split("signal_handler(")[0].split("[launch]: user interrupted")[0].splitlines()
    clean, seen = [], set()
    for line in before + lines:
        line = re.sub(r"^\[[^\]]*-\d+\] ", "", line)
        line = re.sub(r"\[\d+\.\d+\] ", "", line)
        if line and line not in seen:
            seen.add(line)
            clean.append(line)
    answer = {"id": index, "solved": solved, "text": outcome + "\n" + "\n".join(clean), "time_ms": took * 1e3}
    if corners:
        answer["bumps"] = bumps[0]
        answer["hits"] = [h for h in hits if h["time"] <= took]
    if "filter" in case or corners:
        answer["track"] = [[round(v, 3) for v in t] for t in track if t[0] <= took]
    if watch:
        with open(watch_file, errors="replace") as f:
            lines = f.read().splitlines()
        answer["watch"] = [json.loads(line) for line in lines if line[:1] == "{"]
        answer["watch_errors"] = [line for line in lines if line[:1] != "{"]
        answer["watch_cpu"] = (used.ru_utime + used.ru_stime) / (took + 9)
        answer["pose"] = pose
        print("\n".join(f"#{index}   {w['seconds']} {w['kind']}: {w['what']} {w['fixes']}" for w in answer["watch"]))
        print("\n".join(answer["watch_errors"][-12:]))
    with open(os.path.join(root, f"nav2_{'inflated_' * inflate}{'careful_' * careful}{index}.json"), "w") as f:
        json.dump(answer, f)
    print(f"#{index} {' + '.join(f['kind'] for f in case.get('both', [case]))}: {outcome}", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dir", nargs="?", default="target/parity")
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--case", type=int)
    parser.add_argument("--double", action="store_true", help="the drives with two things wrong")
    parser.add_argument("--zones", action="store_true", help="the drives with zones")
    parser.add_argument("--inflate", action="store_true", help="and Nav2 set up with more care")
    parser.add_argument("--long", action="store_true", help="the drives of robots that are not round")
    parser.add_argument("--long-people", action="store_true", help="such robots among people")
    parser.add_argument("--careful", action="store_true", help="and Nav2 set up for them")
    parser.add_argument("--watch", action="store_true", help="with why_stopped.py next to Nav2")
    parser.add_argument("--only", help="ids of the drives to do, with commas; keeps the other answers")
    args = parser.parse_args()
    kind = "long_people" if args.long_people else "long" if args.long else "zones" if args.zones else "double_stranded" if args.double else "stranded"
    root = os.path.join(os.path.abspath(args.dir), kind)
    if args.case is not None:
        return run_case(root, args.case, args.inflate, args.careful, args.watch)
    with open(os.path.join(root, "problems.json")) as f:
        left = [p["id"] for p in json.load(f)["problems"]]
    name = "nav2_inflated" if args.inflate else "nav2_careful" if args.careful else "nav2"
    answers = {i: os.path.join(root, f"{name}_{i}.json") for i in left}
    if args.only:
        left = [int(i) for i in args.only.split(",")]
    for path in (answers[i] for i in left):
        if os.path.exists(path):
            os.remove(path)
    busy = {}
    while left or busy:
        for domain in range(60, 60 + args.jobs):
            if domain in busy and busy[domain].poll() is not None:
                del busy[domain]
            if domain not in busy and left:
                busy[domain] = subprocess.Popen(
                    [sys.executable, os.path.abspath(__file__), args.dir, "--case", str(left.pop(0))]
                    + ["--double"] * args.double + ["--zones"] * args.zones + ["--inflate"] * args.inflate
                    + ["--long"] * args.long + ["--long-people"] * args.long_people + ["--careful"] * args.careful
                    + ["--watch"] * args.watch,
                    env={**os.environ, "ROS_DOMAIN_ID": str(domain)})
        time.sleep(0.5)
    results = [json.load(open(p)) for p in answers.values() if os.path.exists(p)]
    with open(os.path.join(root, f"results_{name}.json"), "w") as f:
        title = "Nav2, set up with care" if args.inflate or args.careful else "Nav2" if args.zones or args.long or args.long_people else "Nav2, result and log"
        json.dump({"planner": title, "results": results}, f, indent=1)


if __name__ == "__main__":
    main()
