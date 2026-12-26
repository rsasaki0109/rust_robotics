#!/usr/bin/env python3
"""What MoveIt 2 says about the motions that cannot be planned (moveit_py, Jazzy).

    python3 scripts/parity/moveit_failures.py target/parity

Each case of `parity_benchmark export --failures` is planned once with OMPL's
RRTConnect and the default adapters. Its text is all that a user can see: the
error code of the answer and what MoveIt logs meanwhile, at the default level.

Writes failures/results_moveit.json.
"""

import argparse
import json
import os
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit_msgs.msg import CollisionObject, MoveItErrorCodes

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from moveit_bench import collision_objects, config_dict  # noqa: E402

CODES = {v: k for k, v in vars(type(MoveItErrorCodes)).get("_Metaclass_MoveItErrorCodes__constants", {}).items()}


class Said:
    """Everything written to the terminal, the C++ side included."""

    def __init__(self):
        self.file = tempfile.TemporaryFile()
        sys.stdout.flush()
        self.terminal = os.dup(1)
        os.dup2(self.file.fileno(), 1)
        os.dup2(self.file.fileno(), 2)

    def since(self, start):
        sys.stdout.flush()
        self.file.flush()
        end = os.lseek(self.file.fileno(), 0, os.SEEK_CUR)
        return os.pread(self.file.fileno(), end - start, start).decode(errors="replace")

    def now(self):
        return os.lseek(self.file.fileno(), 0, os.SEEK_CUR)

    def tell(self, text):
        os.write(self.terminal, (text + "\n").encode())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dir", nargs="?", default="target/parity")
    args = parser.parse_args()
    root = os.path.abspath(args.dir)
    moveit_dir = os.path.join(root, "moveit")
    with open(os.path.join(root, "failures", "problems.json")) as f:
        spec = json.load(f)
    with open(os.path.join(moveit_dir, "scene.json")) as f:
        scene_spec = json.load(f)

    planner = "RRTConnectkConfigDefault"
    said = Said()
    rclpy.init()
    moveit = MoveItPy(node_name="parity_moveit_failures", config_dict=config_dict(moveit_dir, planner))
    model = moveit.get_robot_model()
    monitor = moveit.get_planning_scene_monitor()

    def allow_floor(allowed):
        with monitor.read_write() as scene:
            for a, b in scene_spec["allowed_collisions"]:
                scene.allowed_collision_matrix.set_entry(a, b, allowed)

    def change(walls, operation):
        with monitor.read_write() as scene:
            for co in collision_objects({"frame": scene_spec["frame"], "objects": walls}):
                co.operation = operation
                scene.apply_collision_object(co)
            scene.current_state.update()

    change(scene_spec["objects"], CollisionObject.ADD)
    allow_floor(True)
    arm = moveit.get_planning_component("arm")
    params = PlanRequestParameters(moveit, "parity")
    params.planning_pipeline = "ompl"
    params.planner_id = planner
    params.planning_attempts = 1
    params.planning_time = 5.0
    results = []
    for case in spec["problems"]:
        change(case["walls"], CollisionObject.ADD)
        if case["kind"] == "matrix":
            allow_floor(False)
        start = RobotState(model)
        start.set_joint_group_positions("arm", case["start"])
        start.update()
        before = said.now()
        t0 = time.perf_counter()
        arm.set_start_state(robot_state=start)
        goal = case["goal"]
        if "joints" in goal:
            state = RobotState(model)
            state.set_joint_group_positions("arm", goal["joints"])
            state.update()
            arm.set_goal_state(robot_state=state)
        else:
            pose = PoseStamped()
            pose.header.frame_id = scene_spec["frame"]
            p, o = pose.pose.position, pose.pose.orientation
            p.x, p.y, p.z = goal["position"]
            o.x, o.y, o.z, o.w = goal["orientation_xyzw"]
            arm.set_goal_state(pose_stamped_msg=pose, pose_link=spec["goal_link"])
        answer = arm.plan(single_plan_parameters=params)
        took = (time.perf_counter() - t0) * 1e3
        time.sleep(0.05)
        text = ""
        if not answer:
            code = answer.error_code
            text = f"{CODES.get(code.val, code.val)} {getattr(code, 'message', '')} {getattr(code, 'source', '')}\n"
            text += said.since(before)
        results.append({"id": case["id"], "solved": bool(answer), "text": text, "time_ms": took})
        with open(os.path.join(root, "failures", "results_moveit.json"), "w") as f:
            json.dump({"planner": "MoveIt 2, error code and log", "results": results}, f, indent=1)
        said.tell(f"#{case['id']} {case['kind']}: {'planned' if answer else text.splitlines()[0]}")
        change(case["walls"], CollisionObject.REMOVE)
        if case["kind"] == "matrix":
            allow_floor(True)
    # moveit_py 2.12 segfaults while tearing down; everything is on disk.
    os._exit(0)


if __name__ == "__main__":
    main()
