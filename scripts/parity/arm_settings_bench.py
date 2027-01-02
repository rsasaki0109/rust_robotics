#!/usr/bin/env python3
"""How an arm moves with MoveIt when one of its settings is another.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/parity/arm_settings_bench.py make SCENE ROBOT GROUP TIP PROBLEMS.json [--seed N]
    python3 scripts/parity/arm_settings_bench.py run PROBLEMS.json ROBOT OUT [--set FILE:NAME=VALUE]... [--tune RR_ARM]

ROBOT is a folder with robot.urdf, robot.srdf and the YAML files of a *_moveit_config. `make` looks for places that
the arm can reach in a scene (shelf, rods, table, bin, carry or free) and keeps those that MoveIt finds a way to. `run` plans
all of them with the files as they are, with --set as in `--set kinematics:GROUP.kinematics_solver_timeout=0.05`
(`=none` takes it out), and with --tune with what `rr-arm --check --tune` makes of them. What was used is in OUT.

It prints one line of JSON: how many ways were found, how long the search took and the motion takes, how far the
joints turn, and how many motions go through something, looked at every 0.01 rad of the curve that the controller drives.
Without a default_velocity_scaling_factor in the file it plans at full speed, other than MoveGroupInterface.
"""

import argparse
import json
import math
import os
import random
import shutil
import statistics
import subprocess
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Pose, PoseStamped
from moveit.core.collision_detection import CollisionRequest, CollisionResult
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit_msgs.msg import CollisionObject, Constraints, OrientationConstraint
from shape_msgs.msg import SolidPrimitive

FILES = ("kinematics", "joint_limits", "ompl_planning")
DEFAULTS = "/opt/ros/jazzy/share/moveit_configs_utils/default_configs"
NAME = "arm_settings_bench"
KEYS = ("positions", "velocities", "accelerations")


def load(path):
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        return yaml.safe_load(f) or {}


def text(path):
    with open(path) as f:
        return f.read()


def change(tree, name, value):
    """Sets a.b.c, or takes it out. The names of planners have no dots."""
    *way, last = name.split(".")
    for part in way:
        tree = tree.setdefault(part, {})
    if value == "none":
        tree.pop(last, None)
    else:
        tree[last] = yaml.safe_load(value)


def doubles(tree):
    """ROS takes 2 for an integer where MoveIt wants 2.0; what is wrong about that is not looked at here."""
    for key, value in tree.items():
        if isinstance(value, dict):
            doubles(value)
        elif key.startswith(("max_", "min_")) and key != "max_nearest_neighbors" and isinstance(value, int) and not isinstance(value, bool):
            tree[key] = float(value)


def parameters(folder):
    """As moveit_configs_utils gives them to MoveIt."""
    ompl = load(f"{folder}/ompl_planning.yaml") or load(f"{DEFAULTS}/ompl_planning.yaml")
    if "planner_configs" not in ompl:
        ompl.update(load(f"{DEFAULTS}/ompl_defaults.yaml"))
    limits = load(f"{folder}/joint_limits.yaml")
    doubles(limits)
    all = {
        "robot_description": text(f"{folder}/robot.urdf"),
        "robot_description_semantic": text(f"{folder}/robot.srdf"),
        "robot_description_kinematics": load(f"{folder}/kinematics.yaml"),
        "robot_description_planning": limits,
        "planning_scene_monitor_options": {
            "name": "planning_scene_monitor", "robot_description": "robot_description",
            "joint_state_topic": "/joint_states", "attached_collision_object_topic": "/attached_collision_object",
            "publish_planning_scene_topic": "/publish_planning_scene",
            "monitored_planning_scene_topic": "/monitored_planning_scene", "wait_for_initial_state_timeout": 0.0,
        },
        "planning_pipelines": {"pipeline_names": ["ompl"]},
        "ompl": ompl,
        "moveit_manage_controllers": False,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {"controller_names": ["none"], "none": {
            "type": "FollowJointTrajectory", "action_ns": "follow_joint_trajectory", "default": True, "joints": ["none"]}},
    }
    return all


def turned(roll, pitch, yaw):
    """x, y, z, w."""
    cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy]


def scene_of(kind, reach, chance):
    """Boxes (name, size, middle), and a function for places of the tool: where it is and how it is turned."""
    r = reach
    floor = ("floor", [3 * r, 3 * r, 0.02], [0, 0, -0.04])
    down = lambda: turned(math.pi, 0, chance.uniform(-math.pi, math.pi))
    if kind == "free":
        def place():
            a, d = chance.uniform(-2.6, 2.6), chance.uniform(0.45, 0.75) * r
            return [d * math.cos(a), d * math.sin(a), chance.uniform(0.25, 0.7) * r], down()
        return [floor], place
    if kind in ("table", "carry"):
        boxes = [("table", [0.8 * r, 1.6 * r, 0.03], [0.65 * r, 0, 0.1 * r])]
        for k in range(5):
            tall = chance.uniform(0.15, 0.4) * r
            at = [chance.uniform(0.35, 0.95) * r, (k - 2) * 0.28 * r, 0.1 * r + 0.015 + tall / 2]
            boxes.append((f"box{k}", [0.08 * r, 0.08 * r, tall], at))

        def place():
            at = [chance.uniform(0.4, 0.75) * r, chance.uniform(-0.65, 0.65) * r, chance.uniform(0.35, 0.5) * r]
            return at, down()
        return [floor, *boxes], place
    if kind == "rods":
        boxes = []
        for k in range(7):
            a = -1.35 + k * 0.45 + chance.uniform(-0.1, 0.1)
            d = chance.uniform(0.5, 0.6) * r
            boxes.append((f"rod{k}", [0.01, 0.01, 1.2 * r], [d * math.cos(a), d * math.sin(a), 0.6 * r]))

        def place():
            a, d = chance.uniform(-1.5, 1.5), chance.uniform(0.5, 0.75) * r
            return [d * math.cos(a), d * math.sin(a), chance.uniform(0.3, 0.7) * r], down()
        return [floor, *boxes], place
    if kind == "shelf":
        x, deep, wide, board = 0.66 * r, 0.3 * r, 1.0 * r, 0.02
        boxes = [(f"board{k}", [deep, wide, board], [x, 0, (0.15 + 0.35 * k) * r]) for k in range(4)]
        boxes += [(f"side{k}", [deep, board, 1.07 * r], [x, (k - 1) * wide / 2, 0.68 * r]) for k in range(3)]

        def place():
            level, half = chance.randrange(3), chance.choice((-1, 1))
            at = [x - deep / 2 + chance.uniform(-0.05, 0.03) * r, half * chance.uniform(0.15, 0.35) * r,
                  (0.15 + 0.35 * level + chance.uniform(0.13, 0.22)) * r]
            # Forwards, turned about its own axis by any angle.
            turn, half = chance.uniform(-math.pi, math.pi) / 2, math.sqrt(0.5)
            return at, [half * math.sin(turn), half * math.cos(turn), half * math.sin(turn), half * math.cos(turn)]
        return [floor, *boxes], place
    if kind == "bin":
        boxes, wide, high, wall = [], 0.45 * r, 0.25 * r, 0.015
        for k, side in enumerate((-1, 1)):
            x, y = 0.55 * r, side * 0.3 * r
            for n, (dx, dy) in enumerate(((1, 0), (-1, 0), (0, 1), (0, -1))):
                size = [wall if dx else wide, wall if dy else wide, high]
                boxes.append((f"wall{k}{n}", size, [x + dx * wide / 2, y + dy * wide / 2, high / 2]))

        def place():
            side = chance.choice((-1, 1))
            at = [(0.55 + chance.uniform(-0.08, 0.08)) * r, (side * 0.3 + chance.uniform(-0.08, 0.08)) * r,
                  0.25 * r + chance.uniform(0.0, 0.08)]
            return at, down()
        return [floor, *boxes], place
    sys.exit(f"there is no scene {kind}")


def between(a, b, long, part):
    """Where a joint_trajectory_controller is between two points: on the curve with their speeds and accelerations."""
    s, joints = part, []
    for p, v, q, p2, v2, q2 in zip(*a, *b):
        v, v2, q, q2 = v * long, v2 * long, q * long * long / 2, q2 * long * long / 2
        d = p2 - p - v - q
        e = v2 - v - 2 * q
        f = q2 - q
        joints.append(p + v * s + q * s**2 + (10 * d - 4 * e + f) * s**3 + (-15 * d + 7 * e - 2 * f) * s**4 + (6 * d - 3 * e + f) * s**5)
    return joints


class Arm:
    def __init__(self, folder, group, tip, boxes):
        rclpy.init()
        self.group, self.tip = group, tip
        self.moveit = MoveItPy(node_name=NAME, config_dict=parameters(folder))
        self.model = self.moveit.get_robot_model()
        self.part = self.moveit.get_planning_component(group)
        self.monitor = self.moveit.get_planning_scene_monitor()
        self.frame = self.model.model_frame
        with self.monitor.read_write() as scene:
            for name, size, at in boxes:
                thing = CollisionObject(id=name, operation=CollisionObject.ADD)
                thing.header.frame_id = self.frame
                thing.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size]))
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = (float(v) for v in at)
                thing.primitive_poses.append(pose)
                scene.apply_collision_object(thing)
            scene.current_state.set_to_default_values()
            scene.current_state.update()
        limits = load(f"{folder}/joint_limits.yaml")
        # Full speed if the file does not say; programs with MoveGroupInterface get a tenth then.
        self.speed = float(limits.get("default_velocity_scaling_factor", 1.0))
        self.push = float(limits.get("default_acceleration_scaling_factor", 1.0))
        self.planner = (load(f"{folder}/ompl_planning.yaml").get(group) or {}).get("default_planner_config", "")

    def state(self, joints=None):
        state = RobotState(self.model)
        state.set_to_default_values()
        if joints:
            state.set_joint_group_positions(self.group, joints)
        state.update()
        return state

    def hits(self, state):
        with self.monitor.read_only() as scene:
            return scene.is_state_colliding(state, self.group)

    def goes_through(self, joints):
        """With the links as they are, also if the settings have them larger."""
        ask, said = CollisionRequest(), CollisionResult()
        ask.joint_model_group_name = self.group
        with self.monitor.read_only() as scene:
            scene.check_collision_unpadded(ask, said, self.state(joints))
        return said.collision

    def reach(self, at, turn, tries):
        """Joints for a place, without touching anything."""
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = at
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = turn
        for _ in range(tries):
            state = RobotState(self.model)
            state.set_to_default_values()
            state.set_to_random_positions(self.model.get_joint_model_group(self.group))
            state.update()
            if state.set_from_ik(self.group, pose, self.tip, 0.02):
                state.update()
                # The same pose, without the turns that a joint may have made before.
                joints = [float(v) for v in state.get_joint_group_positions(self.group)]
                joints = [math.remainder(v, 2 * math.pi) if abs(v) > math.pi else v for v in joints]
                if not self.hits(self.state(joints)):
                    return joints
        return None

    def plan(self, problem, seconds=5.0):
        self.part.set_start_state(robot_state=self.state(problem["start"]))
        goal = PoseStamped()
        goal.header.frame_id = self.frame
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = problem["at"]
        o = goal.pose.orientation
        o.x, o.y, o.z, o.w = problem["turn"]
        self.part.set_goal_state(pose_stamped_msg=goal, pose_link=self.tip)
        if problem.get("tilt"):
            keep = OrientationConstraint(link_name=self.tip, weight=1.0)
            keep.header.frame_id = self.frame
            keep.orientation.x, keep.orientation.w = 1.0, 0.0
            keep.absolute_x_axis_tolerance = keep.absolute_y_axis_tolerance = problem["tilt"]
            keep.absolute_z_axis_tolerance = 3.2
            self.part.set_path_constraints(path_constraints=Constraints(orientation_constraints=[keep]))
        ask = PlanRequestParameters(self.moveit, "")
        ask.planning_pipeline, ask.planner_id = "ompl", self.planner
        ask.planning_attempts, ask.planning_time = 1, seconds
        ask.max_velocity_scaling_factor, ask.max_acceleration_scaling_factor = self.speed, self.push
        start = time.perf_counter()
        result = self.part.plan(single_plan_parameters=ask)
        took = time.perf_counter() - start
        if not result:
            return {"ok": False, "search": took, "code": result.error_code.val if result else None}
        way = result.trajectory.get_robot_trajectory_msg().joint_trajectory
        names = list(self.model.get_joint_model_group(self.group).active_joint_model_names)
        order = [way.joint_names.index(n) for n in names]
        points = [[list(getattr(p, key))[i] for i in order] for p in way.points for key in KEYS]
        points = [points[k:k + 3] for k in range(0, len(points), 3)]
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in way.points]
        last = way.points[-1].time_from_start
        return {"ok": True, "search": took, "motion": last.sec + last.nanosec * 1e-9, **self.look(points, times, problem)}

    def look(self, points, times, problem):
        turns, inside, seen = 0.0, 0, 0
        for a, b, since, until in zip(points, points[1:], times, times[1:]):
            steps = max(1, math.ceil(max(abs(x - y) for x, y in zip(a[0], b[0])) / 0.01))
            turns += sum(abs(x - y) for x, y in zip(a[0], b[0]))
            for k in range(steps):
                seen += 1
                inside += self.goes_through(between(a, b, until - since, k / steps))
        end = self.state(points[-1][0]).get_global_link_transform(self.tip)
        q = problem["turn"]
        away = [[1 - 2 * (q[1] ** 2 + q[2] ** 2), 2 * (q[0] * q[1] - q[2] * q[3]), 2 * (q[0] * q[2] + q[1] * q[3])],
                [2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[0] ** 2 + q[2] ** 2), 2 * (q[1] * q[2] - q[0] * q[3])],
                [2 * (q[0] * q[2] - q[1] * q[3]), 2 * (q[1] * q[2] + q[0] * q[3]), 1 - 2 * (q[0] ** 2 + q[1] ** 2)]]
        trace = sum(float(end[i][k]) * away[i][k] for i in range(3) for k in range(3))
        return {"turns": turns, "inside": inside, "share": inside / max(seen, 1), "points": len(points),
                "askew": math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1) / 2))))}


def make(args):
    chance = random.Random(args.seed)
    boxes, place = scene_of(args.scene, args.reach, chance)
    # Careful, so that the problems are not those that suit the files as they are.
    args.out, args.tune = f"{args.problems}.d", None
    args.set = [f"ompl_planning:{args.group}.longest_valid_segment_fraction=0.001", "ompl_planning:totg.path_tolerance=0.01",
                f"kinematics:{args.group}.kinematics_solver_timeout=0.05"]
    prepare(args)
    arm = Arm(args.out, args.group, args.tip, boxes)
    problems, start, begun = [], None, time.time()
    while len(problems) < args.count and time.time() - begun < args.most:
        at, turn = place()
        joints = arm.reach(at, turn, 8)
        if not joints:
            continue
        if start:
            problem = {"start": start, "at": at, "turn": turn}
            if args.scene == "carry":
                problem["tilt"] = 0.15
            if any(arm.plan(problem)["ok"] for _ in range(2)):
                problems.append(problem)
        start = joints
    with open(args.problems, "w") as f:
        json.dump({"scene": args.scene, "group": args.group, "tip": args.tip, "boxes": boxes, "problems": problems}, f)
    print(json.dumps({"problems": len(problems), "seconds": round(time.time() - begun)}), flush=True)


def prepare(args):
    os.makedirs(args.out, exist_ok=True)
    for name in os.listdir(args.robot):
        shutil.copy(os.path.join(args.robot, name), args.out)
    for one in args.set:
        file, _, rest = one.partition(":")
        name, _, value = rest.partition("=")
        path = f"{args.out}/{file}.yaml"
        tree = load(path)
        change(tree, name, value)
        with open(path, "w") as f:
            yaml.safe_dump(tree, f, sort_keys=False)
    if args.tune:
        better = f"{args.out}/better"
        shutil.rmtree(better, ignore_errors=True)
        subprocess.run([args.tune, f"{args.out}/robot.urdf", "--moveit", f"{args.out}/robot.srdf", "--check", "--tune", better],
                       stdout=subprocess.DEVNULL)
        for folder, _, names in os.walk(better):
            for name in names:
                shutil.copy(os.path.join(folder, name), args.out)


def run(args):
    with open(args.problems) as f:
        spec = json.load(f)
    prepare(args)
    begun = time.time()
    arm = Arm(args.out, spec["group"], spec["tip"], spec["boxes"])
    found, all = [], []
    for _ in range(args.repeats):
        for problem in spec["problems"]:
            if time.time() - begun > args.most:
                break
            all.append(arm.plan(problem))
    with open(f"{args.out}/results.json", "w") as f:
        json.dump(all, f)
    found = [r for r in all if r["ok"]]
    half = lambda key: round(statistics.median(r[key] for r in found), 3) if found else None
    search = sorted(r["search"] for r in all)
    print(json.dumps({
        "robot": os.path.basename(args.robot.rstrip("/")), "scene": spec["scene"], "set": args.set + ["TUNE"] * bool(args.tune),
        "found": len(found), "of": len(all), "search": round(statistics.median(search), 3),
        "search90": round(search[int(0.9 * (len(search) - 1))], 3), "motion": half("motion"), "turns": half("turns"),
        "motion90": round(sorted(r["motion"] for r in found)[int(0.9 * (len(found) - 1))], 2) if found else None,
        "through": sum(r["inside"] > 0 for r in found), "worst": round(max([r["share"] for r in found], default=0), 3),
        "points": half("points"), "askew": round(max([r["askew"] for r in found], default=0), 1),
    }), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    what = parser.add_subparsers(dest="what", required=True)
    one = what.add_parser("make")
    for name in ("scene", "robot", "group", "tip", "problems"):
        one.add_argument(name)
    one.add_argument("--seed", type=int, default=1)
    one.add_argument("--reach", type=float, default=0.85, help="of the arm [m]; the scene is made to go with it")
    one.add_argument("--count", type=int, default=20)
    two = what.add_parser("run")
    for name in ("problems", "robot", "out"):
        two.add_argument(name)
    two.add_argument("--set", action="append", default=[])
    two.add_argument("--tune")
    two.add_argument("--repeats", type=int, default=3)
    for each in (one, two):
        each.add_argument("--most", type=float, default=150, help="seconds")
    args = parser.parse_args()
    (make if args.what == "make" else run)(args)
    # moveit_py 2.12 falls over while it ends; all is written.
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
