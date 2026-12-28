#!/usr/bin/env python3
"""What Nav2 itself makes of parameter files, to compare with `rr-nav --check`.

    source /opt/ros/jazzy/setup.bash      # or of another version
    python3 scripts/parity/nav2_check.py OUT.json FILE...

Starts and configures every server that a file has parameters for, and activates the controller server. Writes, for each file and node,
whether that worked, for its costmap as well, which a server does not tell of, the last errors if not, and the parameters that the node was given but never
declared, which are those that it ignores without a word.
"""

import json
import os
import re
import signal
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

import yaml

SERVERS = {
    "controller_server": ("nav2_controller", "controller_server", ["controller_server", "local_costmap"]),
    "planner_server": ("nav2_planner", "planner_server", ["planner_server", "global_costmap"]),
    "smoother_server": ("nav2_smoother", "smoother_server", ["smoother_server"]),
    "behavior_server": ("nav2_behaviors", "behavior_server", ["behavior_server"]),
    "bt_navigator": ("nav2_bt_navigator", "bt_navigator", ["bt_navigator"]),
    "waypoint_follower": ("nav2_waypoint_follower", "waypoint_follower", ["waypoint_follower"]),
    "velocity_smoother": ("nav2_velocity_smoother", "velocity_smoother", ["velocity_smoother"]),
    "collision_monitor": ("nav2_collision_monitor", "collision_monitor", ["collision_monitor"]),
    "docking_server": ("opennav_docking", "opennav_docking", ["docking_server"]),
    "amcl": ("nav2_amcl", "amcl", ["amcl"]),
}
ONE = """
import json, sys
import rclpy
sys.path.insert(0, sys.argv[1])
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.srv import ListParameters
from nav2_parameters import call, change, publish_frames
rclpy.init()
node = rclpy.create_node("asks_for_parameters")
frames = publish_frames(node)
request = ChangeState.Request()
request.transition.id = 1
found = {"configured": False, "declared": {}}
try:
    found["configured"] = call(node, ChangeState, f"/{sys.argv[2]}/change_state", request, 25.0).success
    for of in sys.argv[3:]:
        name = f"{of}/{of}" if of.endswith("costmap") else of
        state = call(node, GetState, f"/{name}/get_state", GetState.Request(), 5.0).current_state.label
        found["configured"] &= state == "inactive"
    if sys.argv[2] == "controller_server" and found["configured"]:
        # Some plugins only look at their settings now.
        found["configured"] = change(node, sys.argv[2], 3, 15.0)
    for of in sys.argv[3:]:
        name = f"{of}/{of}" if of.endswith("costmap") else of
        found["declared"][of] = list(call(node, ListParameters, f"/{name}/list_parameters", ListParameters.Request(), 5.0).result.names)
except RuntimeError as e:
    found["error"] = str(e)
print(json.dumps(found))
"""


def flat(values, prefix=""):
    for k, v in (values or {}).items():
        if isinstance(v, dict):
            yield from flat(v, f"{prefix}{k}.")
        else:
            yield prefix + str(k)


def look(path, server, domain):
    package, executable, nodes = SERVERS[server]
    environment = {**os.environ, "ROS_DOMAIN_ID": str(domain), "ROS_LOCALHOST_ONLY": "1"}
    with tempfile.TemporaryFile() as log:
        process = subprocess.Popen(
            [f"/opt/ros/{os.environ['ROS_DISTRO']}/lib/{package}/{executable}", "--ros-args", "--params-file", path],
            stdout=log, stderr=subprocess.STDOUT, env=environment)
        ask = subprocess.Popen([sys.executable, "-c", ONE, os.path.dirname(os.path.abspath(__file__)), server, *nodes],
                               stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, env=environment, text=True)
        while ask.poll() is None:
            try:
                ask.wait(0.5)
            except subprocess.TimeoutExpired:
                if process.poll() is not None:
                    ask.kill()
        answer = ask.stdout.read().strip().splitlines()
        found = json.loads(answer[-1]) if answer else {"configured": False, "declared": {}, "died": True}
        process.send_signal(signal.SIGINT)
        try:
            process.wait(5)
        except subprocess.TimeoutExpired:
            process.kill()
        log.seek(0)
        text = log.read().decode(errors="replace").splitlines()
    try:
        with open(path) as f:
            given = yaml.safe_load(f)
    except yaml.YAMLError:
        given = {}
    ignored = {}
    for of, declared in found.pop("declared").items():
        inside = given.get(of) or {}
        inside = (inside.get(of) or {}) if of.endswith("costmap") else inside
        names = flat(inside.get("ros__parameters"))
        ignored[of] = sorted(n for n in names if n not in declared and n != "use_sim_time")
    found["ignored"] = ignored
    # The waypoint follower goes on without what it cannot load.
    found["configured"] &= not any("[FATAL]" in line for line in text)
    found["errors"] = [re.sub(r"\[[0-9.]+\] ", "", line)[:400] for line in text if re.search(r"ERROR|FATAL|what\(\)|rror:", line)][:6]
    return found


def main():
    out, files = sys.argv[1], sys.argv[2:]
    jobs = []
    for path in files:
        with open(path) as f:
            text = f.read()
        jobs += [(path, s) for s in SERVERS if re.search(rf"^{s}:", text, re.M) or any(
            re.search(rf"^{n}:", text, re.M) for n in SERVERS[s][2])]
    # Each in a domain of its own, so that they do not see each other.
    with ThreadPoolExecutor(3) as pool:
        done = list(pool.map(lambda j: look(*j[1], 1 + j[0] % 100), enumerate(jobs)))
    results = {}
    for (path, server), found in zip(jobs, done):
        results.setdefault(path, {})[server] = found
    with open(out, "w") as f:
        json.dump(results, f, indent=1)


if __name__ == "__main__":
    main()
