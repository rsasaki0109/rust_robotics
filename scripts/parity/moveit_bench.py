#!/usr/bin/env python3
"""Run the exported arm queries through MoveIt 2 (moveit_py, Jazzy).

    python3 scripts/parity/moveit_bench.py target/parity [--planner RRTConnectkConfigDefault]

No MoveIt config package is needed: the robot, SRDF, kinematics, joint
limits and OMPL pipeline all come from the files `parity_benchmark export`
wrote. Each query plans a tool0 pose goal from the given start state with
OMPL + the default response adapters (time-optimal parameterization), and
the wall-clock time of `plan()` is recorded, which is also what the Rust
side measures (IK + RRT-Connect + smoothing + TOPP-RA).

Writes moveit/results_moveit_<planner>.json.
"""

import argparse
import json
import math
import os
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Pose, PoseStamped
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy, PlanRequestParameters
from octomap_msgs.msg import Octomap
from moveit_msgs.msg import CollisionObject, Constraints, OrientationConstraint
from shape_msgs.msg import SolidPrimitive


def read(path):
    with open(path) as f:
        return f.read()


def config_dict(moveit_dir, planner, constrained_space=False):
    with open(os.path.join(moveit_dir, "queries.json")) as f:
        joints = json.load(f)["joint_names"]
    joint_limits = yaml.safe_load(read(os.path.join(moveit_dir, "joint_limits.yaml")))
    kinematics = yaml.safe_load(read(os.path.join(moveit_dir, "kinematics.yaml")))
    # ROS parameters are strictly typed: "2" in YAML is an integer.
    for limits in joint_limits.get("joint_limits", {}).values():
        for key in ("max_velocity", "max_acceleration", "max_jerk"):
            if key in limits:
                limits[key] = float(limits[key])
    jerk = any(limits.get("has_jerk_limits") for limits in joint_limits.get("joint_limits", {}).values())
    return {
        "robot_description": read(os.path.join(moveit_dir, "arm6.urdf")),
        "robot_description_semantic": read(os.path.join(moveit_dir, "arm6.srdf")),
        "robot_description_kinematics": kinematics,
        "robot_description_planning": joint_limits,
        "planning_scene_monitor_options": {
            "name": "planning_scene_monitor",
            "robot_description": "robot_description",
            "joint_state_topic": "/joint_states",
            "attached_collision_object_topic": "/attached_collision_object",
            "publish_planning_scene_topic": "/publish_planning_scene",
            "monitored_planning_scene_topic": "/monitored_planning_scene",
            "wait_for_initial_state_timeout": 0.0,
        },
        "planning_pipelines": {"pipeline_names": ["ompl"]},
        "ompl": {
            "planning_plugins": ["ompl_interface/OMPLPlanner"],
            "request_adapters": [
                "default_planning_request_adapters/ResolveConstraintFrames",
                "default_planning_request_adapters/ValidateWorkspaceBounds",
                "default_planning_request_adapters/CheckStartStateBounds",
                "default_planning_request_adapters/CheckStartStateCollision",
            ],
            "response_adapters": [
                "default_planning_response_adapters/AddTimeOptimalParameterization",
                *(["default_planning_response_adapters/AddRuckigTrajectorySmoothing"] if jerk else []),
                "default_planning_response_adapters/ValidateSolution",
            ],
            "start_state_max_bounds_error": 0.1,
            "planner_configs": {
                "RRTConnectkConfigDefault": {"type": "geometric::RRTConnect", "range": 0.0},
                "RRTstarkConfigDefault": {"type": "geometric::RRTstar", "range": 0.0},
                "BiTRRTkConfigDefault": {"type": "geometric::BiTRRT", "range": 0.0},
            },
            "arm": {
                "default_planner_config": planner,
                "planner_configs": ["RRTConnectkConfigDefault", "RRTstarkConfigDefault", "BiTRRTkConfigDefault"],
                "projection_evaluator": f"joints({joints[0]},{joints[1]})",
                "longest_valid_segment_fraction": 0.005,
                "enforce_constrained_state_space": constrained_space,
            },
        },
        "parity": {"plan_request_params": {
            "planning_attempts": 1,
            "planning_pipeline": "ompl",
            "planner_id": planner,
            "planning_time": 5.0,
            "max_velocity_scaling_factor": 1.0,
            "max_acceleration_scaling_factor": 1.0,
        }},
        "moveit_manage_controllers": False,
        "trajectory_execution": {"allowed_execution_duration_scaling": 1.2},
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {"controller_names": ["unused_controller"], "unused_controller": {"type": "FollowJointTrajectory", "action_ns": "follow_joint_trajectory", "default": True, "joints": joints}},
    }


def collision_objects(scene_spec):
    for obj in scene_spec["objects"]:
        co = CollisionObject()
        co.header.frame_id = scene_spec["frame"]
        co.id = obj["name"]
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [float(v) for v in obj["size"]]
        p = Pose()
        p.position.x, p.position.y, p.position.z = (float(v) for v in obj["position"])
        q = obj["orientation_xyzw"]
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in q)
        co.primitives.append(box)
        co.primitive_poses.append(p)
        co.operation = CollisionObject.ADD
        yield co


def octomap(scene_spec):
    """The voxels of the scene as a binary octomap message."""
    size = scene_spec["voxels"]["size"]
    root = {}
    for centre in scene_spec["voxels"]["centres"]:
        key = [math.floor(v / size) + 32768 for v in centre]
        node = root
        for bit in range(15, -1, -1):
            child = sum((key[i] >> bit & 1) << i for i in range(3))
            node = node.setdefault(child, {})
    data = bytearray()

    def write(node):
        # Two bits per child: 3 for one with children, 2 for an occupied leaf.
        bits = sum((3 if child else 2) << 2 * i for i, child in node.items())
        data.extend(bits.to_bytes(2, "little"))
        for i in sorted(node):
            if node[i]:
                write(node[i])

    write(root)
    msg = Octomap(binary=True, id="OcTree", resolution=size)
    msg.header.frame_id = scene_spec["frame"]
    msg.data = [b - 256 if b > 127 else b for b in data]
    return msg


def check_states(moveit_dir, robot_model, monitor, group):
    """Check the exported random states for collisions."""
    with open(os.path.join(moveit_dir, "states.json")) as f:
        positions = json.load(f)["states"]
    states = []
    for q in positions:
        state = RobotState(robot_model)
        state.set_joint_group_positions(group, q)
        state.update()
        states.append(state)
    with monitor.read_only() as scene:
        t0 = time.perf_counter()
        valid = [not scene.is_state_colliding(state, group) for state in states]
        each_us = (time.perf_counter() - t0) * 1e6 / len(states)
    with open(os.path.join(moveit_dir, "states_moveit.json"), "w") as f:
        json.dump({"valid": valid, "each_us": each_us}, f)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dir", nargs="?", default="target/parity")
    parser.add_argument("--planner", default="RRTConnectkConfigDefault")
    parser.add_argument("--constrained-space", action="store_true",
                        help="search with path constraints in OMPL's projected state space")
    args = parser.parse_args()

    moveit_dir = os.path.join(os.path.abspath(args.dir), "moveit")
    with open(os.path.join(moveit_dir, "queries.json")) as f:
        spec = json.load(f)
    with open(os.path.join(moveit_dir, "scene.json")) as f:
        scene_spec = json.load(f)

    rclpy.init()
    moveit = MoveItPy(node_name="parity_moveit_bench", config_dict=config_dict(moveit_dir, args.planner, args.constrained_space))
    robot_model = moveit.get_robot_model()
    monitor = moveit.get_planning_scene_monitor()
    with monitor.read_write() as scene:
        for co in collision_objects(scene_spec):
            scene.apply_collision_object(co)
        for a, b in scene_spec.get("allowed_collisions", []):
            scene.allowed_collision_matrix.set_entry(a, b, True)
        if scene_spec.get("voxels"):
            scene.process_octomap(octomap(scene_spec))
        scene.current_state.update()

    check_states(moveit_dir, robot_model, monitor, spec["group"])
    arm = moveit.get_planning_component(spec["group"])
    params = PlanRequestParameters(moveit, "parity")
    params.planning_pipeline = "ompl"
    params.planner_id = args.planner
    params.planning_attempts = 1
    params.planning_time = 5.0
    params.max_velocity_scaling_factor = 1.0
    params.max_acceleration_scaling_factor = 1.0
    upright = spec.get("upright_tolerance")
    if upright:
        # Free about the tool's z axis, which points down.
        keep = OrientationConstraint()
        keep.header.frame_id, keep.link_name = scene_spec["frame"], spec["queries"][0]["goal_link"]
        keep.orientation.x, keep.orientation.w = 1.0, 0.0
        keep.absolute_x_axis_tolerance = keep.absolute_y_axis_tolerance = upright
        keep.absolute_z_axis_tolerance, keep.weight = 3.2, 1.0
        arm.set_path_constraints(path_constraints=Constraints(orientation_constraints=[keep]))
    results = []
    for query in spec["queries"]:
        times, best, error = [], None, ""
        for _ in range(spec.get("repeats", 5)):
            start = RobotState(robot_model)
            start.set_joint_group_positions(spec["group"], query["start"])
            start.update()
            arm.set_start_state(robot_state=start)
            goal = PoseStamped()
            goal.header.frame_id = scene_spec["frame"]
            goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = query["goal_position"]
            o = query["goal_orientation_xyzw"]
            goal.pose.orientation.x, goal.pose.orientation.y = o[0], o[1]
            goal.pose.orientation.z, goal.pose.orientation.w = o[2], o[3]
            arm.set_goal_state(pose_stamped_msg=goal, pose_link=query["goal_link"])
            t0 = time.perf_counter()
            result = arm.plan(single_plan_parameters=params)
            times.append((time.perf_counter() - t0) * 1e3)
            if not result:
                error = "planning failed"
                continue
            if best is None:
                best = result.trajectory.get_robot_trajectory_msg().joint_trajectory
        entry = {"id": query["id"], "success": best is not None, "planning_time_ms": times}
        if best is not None:
            order = [best.joint_names.index(name) for name in spec["joint_names"]]
            pts = best.points
            entry["times"] = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in pts]
            for key in ("positions", "velocities", "accelerations"):
                entry[key] = [[list(getattr(p, key))[i] for i in order] if getattr(p, key) else [] for p in pts]
        else:
            entry["error"] = error
        results.append(entry)
        print(f"#{query['id']}: {'ok' if best is not None else error}", flush=True)

    name = args.planner.replace("kConfigDefault", "").lower()
    name += "_projected" * args.constrained_space
    out = os.path.join(moveit_dir, f"results_moveit_{name}.json")
    with open(out, "w") as f:
        json.dump(
            {"kind": "moveit", "planner": f"MoveIt 2 OMPL {args.planner}{" (projected)" * args.constrained_space} + TOTG", "results": results}, f
        )
    print(f"wrote {out}")
    # moveit_py 2.12 segfaults while tearing down; everything is on disk.
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
