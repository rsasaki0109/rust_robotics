#!/usr/bin/env python3
"""Run the exported Nav2 problems through planner_server.

    ros2 launch scripts/parity/nav2_bench.launch.py dir:=target/parity   # terminal 1
    python3 scripts/parity/nav2_bench.py target/parity                    # terminal 2

Writes nav2/results_nav2_<planner>.json for each planner plugin, in the
schema `parity_benchmark compare` reads. Planning time is the server's own
`planning_time` (pure planner time, like the Rust side), not round-trip time.
"""

import argparse
import json
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.node import Node

PLANNERS = {
    "Smac2D": "Nav2 SmacPlanner2D (cost_travel_multiplier 2.0)",
    "NavFn": "Nav2 NavfnPlanner (A*)",
}


def pose(node, frame, xy):
    msg = PoseStamped()
    msg.header.frame_id = frame
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.position.x = float(xy[0])
    msg.pose.position.y = float(xy[1])
    msg.pose.orientation.w = 1.0
    return msg


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dir", nargs="?", default="target/parity")
    parser.add_argument("--planners", nargs="*", default=list(PLANNERS))
    parser.add_argument("--timeout", type=float, default=30.0)
    args = parser.parse_args()

    nav2_dir = os.path.join(args.dir, "nav2")
    with open(os.path.join(nav2_dir, "problems.json")) as f:
        spec = json.load(f)

    rclpy.init()
    node = Node("parity_nav2_bench")
    client = ActionClient(node, ComputePathToPose, "compute_path_to_pose")
    if not client.wait_for_server(timeout_sec=args.timeout):
        sys.exit("compute_path_to_pose is not available: is nav2_bench.launch.py running?")
    time.sleep(2.0)  # let the static layer receive the map

    for planner_id in args.planners:
        results = []
        for problem in spec["problems"]:
            times, path, ok, error = [], [], False, ""
            for _ in range(spec.get("repeats", 5)):
                goal = ComputePathToPose.Goal()
                goal.goal = pose(node, spec["frame"], problem["goal"])
                goal.start = pose(node, spec["frame"], problem["start"])
                goal.use_start = True
                goal.planner_id = planner_id
                send = client.send_goal_async(goal)
                rclpy.spin_until_future_complete(node, send, timeout_sec=args.timeout)
                handle = send.result()
                if handle is None or not handle.accepted:
                    error = "goal rejected"
                    break
                done = handle.get_result_async()
                rclpy.spin_until_future_complete(node, done, timeout_sec=args.timeout)
                response = done.result()
                if response is None:
                    error = "timeout"
                    break
                result = response.result
                t = result.planning_time
                times.append(t.sec * 1e3 + t.nanosec * 1e-6)
                ok = len(result.path.poses) >= 2
                if not ok:
                    error = f"error_code {getattr(result, 'error_code', '?')}"
                    break
                path = [[p.pose.position.x, p.pose.position.y] for p in result.path.poses]
            entry = {"id": problem["id"], "success": ok, "planning_time_ms": times}
            if ok:
                entry["path"] = path
            else:
                entry["error"] = error
            results.append(entry)
            print(f"{planner_id} #{problem['id']}: {'ok' if ok else error}", flush=True)
        out = os.path.join(nav2_dir, f"results_nav2_{planner_id.lower()}.json")
        with open(out, "w") as f:
            json.dump({"kind": "nav2", "planner": PLANNERS.get(planner_id, planner_id), "results": results}, f)
        print(f"wrote {out}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
