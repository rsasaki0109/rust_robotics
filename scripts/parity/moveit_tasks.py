#!/usr/bin/env python3
"""Run the exported tasks with fingers through the MoveIt Task Constructor.

    sudo apt install ros-jazzy-moveit-task-constructor-core
    python3 scripts/parity/moveit_tasks.py target/parity

Each move has the stages of its own pick and place demo, one after the other
in one task. As there, the fingers close all the way with contacts allowed,
and every grasp of a part is an alternative. Planning stops at the first
solution. Each task runs in a process of its own, which is stopped after
`--limit` seconds, as this version of the Task Constructor has no limit.

Writes tasks/results_mtc_<ik time>.json.

With `--failed` it runs those of `export --task-failures`, which are spoiled in
one known way, and also keeps all that can be read about why they fail: the
log and the comments of the failures that each stage keeps. They are in
task_failures/. `--double` does so with those of `export --double-task-failures`,
with two things wrong at once, in double_task_failures/.
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor

import rclcpp
import yaml
from moveit.core.planning_scene import PlanningScene
from moveit.task_constructor import core, stages

from moveit_bench import collision_objects, config_dict
from moveit_pick_place import ARM, PLANNER, TABLE, allow, along, reachable, stamped, times

HAND = "hand"


def fingers(name, spec, at):
    stage = stages.MoveTo(name, core.JointInterpolationPlanner())
    stage.group = HAND
    stage.setGoal({spec["finger"]: at})
    return stage


def build(node, spec, base, problem, scene, ik_time):
    # Failures are only kept for introspection.
    task = core.Task("", "kind" in problem)
    task.name = "tasks"
    task.loadRobotModel(node)
    ompl = core.PipelinePlanner(node, "ompl", PLANNER)
    straight = core.CartesianPath()
    tool, hand = spec["hand_link"], spec["hand"]

    current = stages.FixedState("current")
    current.setState(scene)
    task.add(current)
    if problem.get("open_first", True):
        task.add(fingers("open", spec, spec["open"]))
    lift = problem.get("lift", spec["lift"])
    at = {p["name"]: p["pose"] for p in problem["parts"]}
    for k, move in enumerate(problem["moves"]):
        part = problem["parts"][move["part"]]
        name = part["name"]
        # The hand may touch the part at the grasp, but not on the way there.
        task.add(allow(f"allow hand {k}", [name], hand))
        task.add(allow(f"forbid hand {k}", [name], hand, False))
        task.add(stages.Connect(f"reach {k}", [(ARM, ompl)]))

        pick = core.SerialContainer(f"pick {k}")
        pick.insert(allow("allow hand again", [name], hand))
        pick.insert(along("approach", straight, tool, 1.0, spec["approach"], tool))
        grasps = core.Alternatives("grasps")
        for n, grasp in enumerate(part["grasps"]):
            generator = stages.GeneratePose(f"grasp {n}")
            # A box looks the same however it was put down.
            generator.pose = stamped(base, times(at[name], grasp))
            generator.setMonitoredStage(task[f"allow hand {k}"])
            grasps.insert(reachable(f"grasp ik {n}", generator, tool, ik_time))
        pick.insert(grasps)
        pick.insert(fingers("close", spec, 0.0))
        pick.insert(allow("allow table", [name], [TABLE]))
        attach = stages.ModifyPlanningScene("attach")
        attach.attachObject(name, tool)
        pick.insert(attach)
        pick.insert(along("lift", straight, base, 1.0, lift, tool))
        pick.insert(allow("forbid table", [name], [TABLE], False))
        task.add(pick)
        task.add(stages.Connect(f"transfer {k}", [(ARM, ompl)]))

        place = core.SerialContainer(f"place {k}")
        place.insert(allow("allow table again", [name], [TABLE]))
        place.insert(along("lower", straight, base, -1.0, spec["lift"], tool))
        generator = stages.GeneratePlacePose("place pose")
        generator.object = name
        generator.pose = stamped(base, move["to"])
        generator.setMonitoredStage(task[f"pick {k}"]["attach"])
        place.insert(reachable("place ik", generator, name, ik_time))
        detach = stages.ModifyPlanningScene("detach")
        detach.detachObject(name, tool)
        place.insert(detach)
        place.insert(fingers("open", spec, spec["open"]))
        place.insert(along("retreat", straight, tool, -1.0, spec["approach"], tool))
        place.insert(allow("forbid hand", [name], hand, False))
        task.add(place)
        at[name] = move["to"]
    return task


def motion(sub, joints, finger):
    trajectory = sub.trajectory.joint_trajectory
    points, names = trajectory.points, trajectory.joint_names
    if not points:
        return None
    end = points[-1].time_from_start
    duration = end.sec + end.nanosec * 1e-9
    if finger in names:
        k = names.index(finger)
        return {"fingers": [points[0].positions[k], points[-1].positions[k]], "duration": duration}
    order = [names.index(name) for name in joints]
    return {"arm": [[p.positions[i] for i in order] for p in points], "duration": duration}


def solve(moveit_dir, spec, problem, ik_time):
    """Plan for one task."""
    with open(os.path.join(moveit_dir, "scene.json")) as f:
        scene_spec = json.load(f)
    with open(os.path.join(moveit_dir, "queries.json")) as f:
        joints = json.load(f)["joint_names"]
    base, finger, speed = spec["robot"]["base"], spec["finger"], spec["finger_speed"]

    config = config_dict(moveit_dir, PLANNER)
    # As the Rust side: twice the speed limit as acceleration.
    config["robot_description_planning"]["joint_limits"][finger] = {
        "has_velocity_limits": True, "max_velocity": speed,
        "has_acceleration_limits": True, "max_acceleration": 2.0 * speed}
    key = "robot_description_semantic"
    group = f'<group name="{HAND}"><joint name="{finger}"/></group>'
    config[key] = config[key].replace("</robot>", group + "</robot>")
    with tempfile.NamedTemporaryFile("w", suffix=".yaml") as f:
        yaml.safe_dump({"/**": {"ros__parameters": config}}, f)
        f.flush()
        rclcpp.init(["parity", "--ros-args", "--params-file", f.name])
        options = rclcpp.NodeOptions()
        options.automatically_declare_parameters_from_overrides = True
        node = rclcpp.Node("parity_tasks", options)
    model = core.Task("", False)
    model.loadRobotModel(node)

    scene = PlanningScene(model.getRobotModel())
    for box in collision_objects(scene_spec):
        scene.apply_collision_object(box)
    parts = {"frame": base, "objects": [
        {"name": p["name"], "size": p["size"], "position": p["pose"][:3],
         "orientation_xyzw": p["pose"][3:]} for p in problem["parts"] + problem.get("boxes", [])]}
    for part in collision_objects(parts):
        scene.apply_collision_object(part)
    for a, b in scene_spec["allowed_collisions"]:
        scene.allowed_collision_matrix.set_entry(a, b, True)
    scene.current_state.set_joint_group_positions(ARM, problem.get("start", spec["start"]))
    scene.current_state.set_joint_group_positions(HAND, [0.0])
    scene.current_state.update()

    task = build(node, spec, base, problem, scene, ik_time)
    t0 = time.perf_counter()
    error = ""
    try:
        task.plan(1)
    except Exception as e:  # a start in contact, for example
        error = str(e)
    took = (time.perf_counter() - t0) * 1e3
    entry = {"id": problem["id"], "success": len(task.solutions) > 0, "planning_time_ms": [took]}
    if entry["success"]:
        best = task.solutions[0].toMsg()
        entry["motions"] = [m for sub in best.sub_trajectory if (m := motion(sub, joints, finger))]
    elif "kind" in problem:
        entry["comments"] = [error] + comments(task)
    return entry


def comments(stage):
    """Why each stage inside this one failed."""
    said = [f"{stage.name}: {text}" for text in sorted({s.comment for s in stage.failures}) if text]
    try:
        children = list(stage)
    except TypeError:
        return said
    return said + [text for child in children for text in comments(child)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dir", nargs="?", default="target/parity")
    parser.add_argument("--ik-time", type=float, default=0.05,
                        help="for the postures of one grasp or place [s]")
    parser.add_argument("--limit", type=float, default=60.0, help="for one task [s]")
    parser.add_argument("--jobs", type=int, default=2, help="tasks at the same time")
    parser.add_argument("--only", type=int, help="run just this task and write it to --out")
    parser.add_argument("--out")
    parser.add_argument("--failed", action="store_true", help="the tasks that are spoiled")
    parser.add_argument("--double", action="store_true", help="those spoiled in two ways, implies --failed")
    args = parser.parse_args()
    args.failed |= args.double
    moveit_dir = os.path.join(os.path.abspath(args.dir), "moveit")
    out_dir = os.path.join(os.path.abspath(args.dir), "double_task_failures" if args.double
                           else "task_failures" if args.failed else "tasks")
    with open(os.path.join(out_dir, "problems.json")) as f:
        spec = json.load(f)

    if args.only is not None:
        entry = solve(moveit_dir, spec, spec["problems"][args.only], args.ik_time)
        with open(args.out or f"task{args.only}.json", "w") as f:
            json.dump(entry, f)
        # Like moveit_py, this may crash while tearing down.
        sys.stdout.flush()
        os._exit(0)

    def run(problem, tries=3):
        k = problem["id"]
        with tempfile.TemporaryDirectory() as folder:
            out = os.path.join(folder, "result.json")
            command = [sys.executable, os.path.abspath(__file__), args.dir, "--only", str(k),
                       "--out", out, "--ik-time", str(args.ik_time)] + ["--failed"] * args.failed \
                + ["--double"] * args.double
            log = os.path.join(folder, "log")
            try:
                with open(log, "w") as f:
                    # Two seconds more to start up.
                    subprocess.run(command, stdout=f, stderr=f, timeout=args.limit + 2, check=True)
            except subprocess.TimeoutExpired:
                entry = {"id": k, "success": False, "planning_time_ms": [args.limit * 1e3]}
                if args.failed:
                    with open(log) as f:
                        entry |= {"solved": False, "text": f.read(), "time_ms": args.limit * 1e3}
            except subprocess.CalledProcessError:
                # It crashes now and then, and works the next time.
                if tries > 1:
                    return run(problem, tries - 1)
                with open(log) as f:
                    raise SystemExit(f"task {k} failed:\n{f.read()[-3000:]}")
            else:
                with open(out) as f:
                    entry = json.load(f)
            if args.failed:
                with open(log) as f:
                    said = f.read()
                entry["text"] = "\n".join([said] + entry.pop("comments", []))
                entry["solved"] = entry["success"]
                entry["time_ms"] = entry["planning_time_ms"][0]
        print(f"#{k}: {'ok' if entry['success'] else 'no solution'} {entry['planning_time_ms'][0]:.0f} ms", flush=True)
        return entry

    with ThreadPoolExecutor(args.jobs) as pool:
        results = list(pool.map(run, spec["problems"]))
    out = os.path.join(out_dir, f"results_mtc_{args.ik_time:g}.json")
    with open(out, "w") as f:
        json.dump({"planner": f"MoveIt Task Constructor (IK {1e3 * args.ik_time:g} ms)", "results": results}, f)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
