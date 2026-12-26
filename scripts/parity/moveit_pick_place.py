#!/usr/bin/env python3
"""Run the exported pick and place tasks through the MoveIt Task Constructor.

    sudo apt install ros-jazzy-moveit-task-constructor-core
    python3 scripts/parity/moveit_pick_place.py target/parity

The stages are those of its own pick and place demo without the ones that
move fingers, which this arm does not have. Every grasp of a task is an
alternative. Planning stops at the first solution, as on the Rust side.

Writes pick_place/results_mtc_<ik time>.json.
"""

import argparse
import json
import os
import sys
import tempfile
import time

import rclcpp
import yaml
from geometry_msgs.msg import Pose, PoseStamped, Vector3Stamped
from moveit.core.planning_scene import PlanningScene
from moveit.task_constructor import core, stages

from moveit_bench import collision_objects, config_dict

PLANNER = "RRTConnectkConfigDefault"
ARM, TOOL, PART, TABLE = "arm", "tool0", "part", "table"


def stamped(frame, values):
    pose = PoseStamped()
    pose.header.frame_id = frame
    p, o = pose.pose.position, pose.pose.orientation
    p.x, p.y, p.z, o.x, o.y, o.z, o.w = (float(v) for v in values)
    return pose


def times(a, b):
    """Pose `a` applied to pose `b`, both as x y z qx qy qz qw."""
    def quat(p, q):
        (a, b, c, d), (e, f, g, h) = p, q
        return [d * e + a * h + b * g - c * f, d * f - a * g + b * h + c * e,
                d * g + a * f - b * e + c * h, d * h - a * e - b * f - c * g]
    turn = a[3:]
    moved = quat(quat(turn, [*b[:3], 0.0]), [-turn[0], -turn[1], -turn[2], turn[3]])
    return [a[k] + moved[k] for k in range(3)] + quat(turn, b[3:])


def along(name, planner, frame, z, distances, tool=TOOL):
    stage = stages.MoveRelative(name, planner)
    stage.group = ARM
    stage.ik_frame = stamped(tool, [0, 0, 0, 0, 0, 0, 1])
    stage.min_distance, stage.max_distance = distances
    direction = Vector3Stamped()
    direction.header.frame_id = frame
    direction.vector.z = z
    stage.setDirection(direction)
    return stage


def reachable(name, generator, frame, seconds):
    """Arm postures that bring `frame` to the poses of the generator."""
    ik = stages.ComputeIK(name, generator)
    ik.group = ARM
    ik.ik_frame = stamped(frame, [0, 0, 0, 0, 0, 0, 1])
    ik.max_ik_solutions = 8
    ik.timeout = seconds
    ik.min_solution_distance = 0.01
    ik.properties.configureInitFrom(core.Stage.PropertyInitializerSource.INTERFACE, ["target_pose"])
    return ik


def allow(name, first, second, allowed=True):
    stage = stages.ModifyPlanningScene(name)
    stage.allowCollisions(first, second, allowed)
    return stage


def build(node, spec, problem, scene, ik_time):
    task = core.Task("", False)
    task.name = "pick_place"
    task.loadRobotModel(node)
    ompl = core.PipelinePlanner(node, "ompl", PLANNER)
    straight = core.CartesianPath()

    current = stages.FixedState("current")
    current.setState(scene)
    task.add(current)
    # The hand may touch the part at the grasp, but not on the way there.
    task.add(allow("allow hand", [PART], spec["hand"]))
    task.add(allow("forbid hand", [PART], spec["hand"], False))
    task.add(stages.Connect("reach", [(ARM, ompl)]))

    pick = core.SerialContainer("pick")
    pick.insert(allow("allow hand again", [PART], spec["hand"]))
    pick.insert(along("approach", straight, TOOL, 1.0, spec["approach"]))
    grasps = core.Alternatives("grasps")
    for k, grasp in enumerate(problem["grasps"]):
        generator = stages.GeneratePose(f"grasp {k}")
        generator.pose = stamped("base_link", times(problem["from"], grasp))
        generator.setMonitoredStage(task["allow hand"])
        grasps.insert(reachable(f"grasp ik {k}", generator, TOOL, ik_time))
    pick.insert(grasps)
    pick.insert(allow("allow table", [PART], [TABLE]))
    attach = stages.ModifyPlanningScene("attach")
    attach.attachObject(PART, TOOL)
    pick.insert(attach)
    pick.insert(along("lift", straight, "base_link", 1.0, spec["lift"]))
    pick.insert(allow("forbid table", [PART], [TABLE], False))
    task.add(pick)
    task.add(stages.Connect("transfer", [(ARM, ompl)]))

    place = core.SerialContainer("place")
    place.insert(allow("allow table again", [PART], [TABLE]))
    place.insert(along("lower", straight, "base_link", -1.0, spec["lift"]))
    generator = stages.GeneratePlacePose("place pose")
    generator.object = PART
    generator.pose = stamped("base_link", problem["to"])
    generator.setMonitoredStage(task["pick"]["attach"])
    place.insert(reachable("place ik", generator, PART, ik_time))
    detach = stages.ModifyPlanningScene("detach")
    detach.detachObject(PART, TOOL)
    place.insert(detach)
    place.insert(along("retreat", straight, TOOL, -1.0, spec["approach"]))
    task.add(place)
    return task


def part_object(problem):
    spec = {"frame": "base_link", "objects": [{
        "name": PART, "size": problem["size"],
        "position": problem["from"][:3], "orientation_xyzw": problem["from"][3:]}]}
    return next(collision_objects(spec))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dir", nargs="?", default="target/parity")
    parser.add_argument("--only", type=int, help="run just this task and explain it")
    parser.add_argument("--ik-time", type=float, default=0.05,
                        help="for the postures of one grasp or place [s]")
    args = parser.parse_args()
    moveit_dir = os.path.join(os.path.abspath(args.dir), "moveit")
    out_dir = os.path.join(os.path.abspath(args.dir), "pick_place")
    with open(os.path.join(out_dir, "problems.json")) as f:
        spec = json.load(f)
    with open(os.path.join(moveit_dir, "scene.json")) as f:
        scene_spec = json.load(f)
    with open(os.path.join(moveit_dir, "queries.json")) as f:
        joints = json.load(f)["joint_names"]

    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        yaml.safe_dump({"/**": {"ros__parameters": config_dict(moveit_dir, PLANNER)}}, f)
    rclcpp.init(["parity", "--ros-args", "--params-file", f.name])
    options = rclcpp.NodeOptions()
    options.automatically_declare_parameters_from_overrides = True
    node = rclcpp.Node("parity_mtc", options)
    model = core.Task("", False)
    model.loadRobotModel(node)

    results = []
    for problem in spec["problems"]:
        if args.only not in (None, problem["id"]):
            continue
        scene = PlanningScene(model.getRobotModel())
        for box in collision_objects(scene_spec):
            scene.apply_collision_object(box)
        scene.apply_collision_object(part_object(problem))
        for a, b in scene_spec["allowed_collisions"]:
            scene.allowed_collision_matrix.set_entry(a, b, True)
        scene.current_state.set_joint_group_positions(ARM, spec["start"])
        scene.current_state.update()
        took, best, error = [], None, ""
        for _ in range(spec["repeats"]):
            task = build(node, spec, problem, scene, args.ik_time)
            t0 = time.perf_counter()
            try:
                task.plan(1)
            except core.InitStageError as e:
                raise SystemExit(f"task {problem['id']}: {e}")
            took.append((time.perf_counter() - t0) * 1e3)
            if best is None and len(task.solutions):
                best = task.solutions[0].toMsg()
        entry = {"id": problem["id"], "success": best is not None, "planning_time_ms": took}
        if best is not None:
            entry["stages"] = [found for sub in best.sub_trajectory if (found := motion(sub, joints))]
        results.append(entry)
        print(f"#{problem['id']}: {'ok' if best is not None else 'no solution'} {took[0]:.0f} ms", flush=True)
        if args.only is not None:
            for stage in (task["place"]["place ik"], task["pick"]["lift"]):
                print(stage.name, {f.comment for f in stage.failures})
            print([len(s["positions"]) for s in entry.get("stages", [])])
    if args.only is None:
        out = os.path.join(out_dir, f"results_mtc_{args.ik_time:g}.json")
        with open(out, "w") as f:
            json.dump({"planner": f"MoveIt Task Constructor (IK {1e3 * args.ik_time:g} ms)", "results": results}, f)
        print(f"wrote {out}")
    # Like moveit_py, this may crash while tearing down.
    sys.stdout.flush()
    os._exit(0)


def motion(sub, joints):
    trajectory = sub.trajectory.joint_trajectory
    if not trajectory.points:
        return None
    order = [trajectory.joint_names.index(name) for name in joints]
    end = trajectory.points[-1].time_from_start
    return {
        "duration": end.sec + end.nanosec * 1e-9,
        "positions": [[p.positions[i] for i in order] for p in trajectory.points],
    }


if __name__ == "__main__":
    main()
