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


def run_case(root, index, inflate=False):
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

    def drive():
        for i, most in enumerate((SPEED_STEP, YAW_STEP)):
            told = wanted[i] * case["base"][i]
            speed[i] += min(max(told - speed[i], -most), most)
        yaw = pose[2] + 0.5 * speed[1] * DT
        x, y = pose[0] + speed[0] * DT * math.cos(yaw), pose[1] + speed[0] * DT * math.sin(yaw)
        # Walls hold it.
        gap = np.abs(solid - (x, y)) - spec["resolution"] / 2
        if np.hypot(*np.maximum(gap, 0).T).min() >= spec["radius"] - 0.02:
            pose[0], pose[1] = x, y
        else:
            speed[0] = 0.0
        pose[2] += speed[1] * DT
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
            track.append([time.time() - goal_time[0], pose[0], pose[1], speed[0]])
        gone = time.time() - goal_time[0] if goal_time[0] else 0.0
        if step[0] % 4 == 0 and (case["scans_until"] is None or gone < case["scans_until"]):
            way = pose[2] + case["laser_yaw"] + angles
            px = pose[0] + np.outer(np.cos(way), reach)
            py = pose[1] + np.outer(np.sin(way), reach)
            i = np.clip((px / spec["resolution"]).astype(int), 0, spec["width"] - 1)
            j = np.clip((py / spec["resolution"]).astype(int), 0, spec["height"] - 1)
            hit = everything[j, i]
            ranges = np.where(hit.any(1), reach[hit.argmax(1)], math.inf)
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
        before_nav2 = said().count("Managed nodes are active")
        start([*ros2, "launch", "nav2_bringup", "navigation_launch.py", "use_sim_time:=False", *extra])
        up = lambda: said().count("Managed nodes are active") > before_nav2
        if not spin_until(up, 60):
            raise RuntimeError("Nav2 did not come up, see " + log_file)
        spin_until(lambda: False, 2)
        action = ActionClient(node, NavigateToPose, "navigate_to_pose")
        action.wait_for_server(timeout_sec=10)
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.pose.position.x, goal.pose.position.y = case["goal"]
        goal.pose.orientation.w = 1.0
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
    finally:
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
    if "filter" in case:
        answer["track"] = [[round(v, 3) for v in t] for t in track if t[0] <= took]
    with open(os.path.join(root, f"nav2_{'inflated_' * inflate}{index}.json"), "w") as f:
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
    args = parser.parse_args()
    kind = "zones" if args.zones else "double_stranded" if args.double else "stranded"
    root = os.path.join(os.path.abspath(args.dir), kind)
    if args.case is not None:
        return run_case(root, args.case, args.inflate)
    with open(os.path.join(root, "problems.json")) as f:
        left = [p["id"] for p in json.load(f)["problems"]]
    name = "nav2_inflated" if args.inflate else "nav2"
    answers = {i: os.path.join(root, f"{name}_{i}.json") for i in left}
    for path in answers.values():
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
                    + ["--double"] * args.double + ["--zones"] * args.zones + ["--inflate"] * args.inflate,
                    env={**os.environ, "ROS_DOMAIN_ID": str(domain)})
        time.sleep(0.5)
    results = [json.load(open(p)) for p in answers.values() if os.path.exists(p)]
    with open(os.path.join(root, f"results_{name}.json"), "w") as f:
        title = "Nav2, set up with care" if args.inflate else "Nav2" if args.zones else "Nav2, result and log"
        json.dump({"planner": title, "results": results}, f, indent=1)


if __name__ == "__main__":
    main()
