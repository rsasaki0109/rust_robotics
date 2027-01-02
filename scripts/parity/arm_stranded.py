#!/usr/bin/env python3
"""MoveIt with one thing wrong at a time: what it says itself, and what why_failed.py next to it says.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/parity/arm_stranded.py ROBOT GROUP TIP OUT.jsonl [--seed N] [--times N] [--only KIND,KIND] [--quiet]

ROBOT is a folder with robot.urdf, robot.srdf and the YAML files of a *_moveit_config, ros2_controllers.yaml among them,
and a URDF with simulated hardware; `--controller simulated` adds both to a copy. The real move_group and ros2_control are
started with it once, and motions are asked for that work, each of them spoiled in one known way. A line of JSON for each: what
was wrong, the code and the log of MoveIt, and what the watcher said (without --quiet). `arm_stranded.py --score OUT.jsonl...` counts who told the reason.
"""

import argparse
import json
import math
import os
import random
import re
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WATCH = os.path.join(HERE, "..", "..", "ros2_nodes", "launch", "why_failed.py")

# What is said has to have one of these to count as the reason; {x} is filled in from the case.
TOLD = {
    "start beyond a limit": ["(?i){joint}.*(limit|bound)", "(?i)(limit|bound).*{joint}"],
    "start in contact": ["(?s){thing}"],
    "goal in degrees": ["(?i){joint}.*(limit|bound)", "(?i)(limit|bound).*{joint}", "(?i)degrees"],
    "goal state in contact": ["{thing}"],
    "goal pose in contact": ["{thing}"],
    "out of reach": ["(?i)reach"],
    "millimetres": ["(?i)millimet"],
    "cannot turn that way": ["(?i)turn it|orientation (can|is not)"],
    "closed in": ["wall_"],
    "start tilted": ["(?i)tilt|orientation constraint"],
    "goal tilted": ["(?i)tilt|orientation constraint"],
    "no such link": ["{thing}"],
    "no such group": ["{thing}"],
    "no such frame": ["{thing}"],
    "controller off": ["(?i)controller"],
    "stopped on the way": ["(?i)controller|did not follow|cancel|goal.*abort"],
    "put into the way": ["{thing}"],
    "straight into a thing": ["{thing}"],
    # On the way out a joint may have to turn round before the end of the reach.
    "straight out of reach": ["(?i)reach|at the limit|at once"],
    "no joint states": ["(?i)joint.?states?|state of the robot|robot state"],
    "nothing": [],
    # While the watcher looks why there is no way, somebody asks for another motion. How long does that take?
    "cutting in": [],
}


def told(kind, case, said):
    """Whether the reason is in the text, or None if there is none to tell."""
    if "failed" in case:
        return None
    wanted = [w.format(**{k: re.escape(str(v)) for k, v in case.items()}) for w in TOLD[kind]]
    return any(re.search(w, said) for w in wanted) if wanted else None


def score(files):
    table = {}
    for file in files:
        for line in open(file):
            d = json.loads(line)
            if "failed" in d["case"]:
                continue
            row = table.setdefault(d["kind"], [0, 0, 0, 0, []])
            if d["kind"] == "cutting in":
                row[4].append(d["case"]["seconds"])
                continue
            if d["kind"] == "nothing":
                row[0] += 1
                row[1] += bool(d["moved"])
                row[2] += bool(d["moved"] and d["watch"])
                continue
            row[0] += 1
            row[1] += bool(told(d["kind"], d["case"], d["moveit"]))
            row[2] += bool(told(d["kind"], d["case"], d["watch"]))
            row[3] += bool(d["moved"])
            if d.get("after") is not None:
                row[4].append(d["after"])
    print(f"{'what is wrong':24} cases  MoveIt  watcher  done all the same  said after [s], median")
    for kind, (n, m, w, moved, after) in table.items():
        if kind == "cutting in":
            print(f"{kind:24} {len(after):5}  the motion was planned after {sorted(after)[len(after) // 2]:.2f} s, at most {max(after):.2f} s")
        elif kind == "nothing":
            print(f"{kind:24} {n:5}  done {m}, and the watcher spoke all the same {w}")
        else:
            print(f"{kind:24} {n:5}  {m:6}  {w:7}  {moved:17}  {sorted(after)[len(after) // 2] if after else '-'}")
    rows = [r for k, r in table.items() if k not in ("nothing", "cutting in")]
    print(f"{'all':24} {sum(r[0] for r in rows):5}  {sum(r[1] for r in rows):6}  {sum(r[2] for r in rows):7}")


def simulated(folder, out, group, tip):
    """A copy for a robot whose files do not have simulated hardware."""
    import shutil

    import yaml
    from xml.etree import ElementTree

    to = os.path.abspath(out) + ".robot"
    shutil.rmtree(to, ignore_errors=True)
    shutil.copytree(folder, to)
    tree = ElementTree.parse(f"{to}/robot.urdf")
    robot = tree.getroot()
    for old in robot.findall("ros2_control"):
        robot.remove(old)
    parents = {j.find("child").get("link"): j for j in robot.findall("joint")}
    semantic = ElementTree.parse(f"{to}/robot.srdf").getroot()
    states = {j.get("name"): float(j.get("value").split()[0]) for s in semantic.findall("group_state") if s.get("group") == group for j in s.findall("joint")}
    arm, at = [], tip
    while at in parents:
        if parents[at].get("type") in ("revolute", "continuous", "prismatic"):
            arm.append(parents[at].get("name"))
        at = parents[at].find("parent").get("link")
    arm.reverse()
    moving = [j.get("name") for j in robot.findall("joint") if j.get("type") in ("revolute", "continuous", "prismatic") and j.find("mimic") is None]
    control = ElementTree.SubElement(robot, "ros2_control", name="simulated", type="system")
    ElementTree.SubElement(ElementTree.SubElement(control, "hardware"), "plugin").text = "mock_components/GenericSystem"
    for name in moving:
        joint = ElementTree.SubElement(control, "joint", name=name)
        ElementTree.SubElement(joint, "command_interface", name="position")
        state = ElementTree.SubElement(joint, "state_interface", name="position")
        ElementTree.SubElement(state, "param", name="initial_value").text = str(states.get(name, 0.0))
        ElementTree.SubElement(joint, "state_interface", name="velocity")
    tree.write(f"{to}/robot.urdf")
    with open(f"{to}/ros2_controllers.yaml", "w") as f:
        yaml.dump({
            "controller_manager": {"ros__parameters": {
                "update_rate": 100,
                "arm_controller": {"type": "joint_trajectory_controller/JointTrajectoryController"},
                "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"}}},
            "arm_controller": {"ros__parameters": {
                "joints": arm, "command_interfaces": ["position"], "state_interfaces": ["position", "velocity"]}}}, f)
    with open(f"{to}/moveit_controllers.yaml", "w") as f:
        yaml.dump({
            "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
            "moveit_simple_controller_manager": {
                "controller_names": ["arm_controller"],
                "arm_controller": {"type": "FollowJointTrajectory", "action_ns": "follow_joint_trajectory", "default": True, "joints": arm}}}, f)
    return to


def run(args):
    import rclpy
    from controller_manager_msgs.srv import SwitchController
    from geometry_msgs.msg import Pose, PoseStamped
    from moveit_msgs.action import ExecuteTrajectory, MoveGroup
    from moveit_msgs.msg import (BoundingVolume, CollisionObject, Constraints, JointConstraint, OrientationConstraint,
                                 PlanningScene, PositionConstraint, RobotState)
    from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionFK, GetPositionIK, GetStateValidity
    from rcl_interfaces.msg import Log
    from rclpy.action import ActionClient
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import String
    from xml.etree import ElementTree

    sys.path.insert(0, HERE)
    import moveit_config_check as base

    chance = random.Random(args.seed)
    group, tip = args.group, args.tip

    class Work(base.Check):
        def drive(self, found):
            node = self.node
            self.log, self.heard = [], []
            node.create_subscription(Log, "/rosout", self.on_log, 100)
            node.create_subscription(String, "/why_failed", lambda m: self.heard.append((time.time(), m.data)), 10)
            self.client = ActionClient(node, MoveGroup, "/move_action")
            self.execute = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")
            self.client.wait_for_server(10.0)
            self.scene = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
            self.valid_ = node.create_client(GetStateValidity, "/check_state_validity")
            self.fk_ = node.create_client(GetPositionFK, "/compute_fk")
            self.ik_ = node.create_client(GetPositionIK, "/compute_ik")
            self.switch = node.create_client(SwitchController, "/controller_manager/switch_controller")
            self.line_ = node.create_client(GetCartesianPath, "/compute_cartesian_path")
            self.scene.wait_for_service(10.0)
            tree = ElementTree.fromstring(self.urdf)
            parents = {j.find("child").get("link"): j for j in tree.findall("joint")}
            self.joints, at, self.reach = [], tip, 0.0
            while at in parents:
                joint = parents[at]
                origin = joint.find("origin")
                self.reach += math.hypot(*map(float, origin.get("xyz", "0 0 0").split())) if origin is not None else 0.0
                if joint.get("type") in ("revolute", "continuous"):
                    limit = joint.find("limit")
                    low, high = (-3.1, 3.1) if joint.get("type") == "continuous" else (float(limit.get("lower")), float(limit.get("upper")))
                    self.joints.append((joint.get("name"), max(low, -3.1), min(high, 3.1)))
                at = joint.find("parent").get("link")
            self.joints.reverse()
            self.root = at
            self.links = [l.get("name") for l in tree.findall("link")]
            # As the launch files of a robot do it.
            extra = [["robot_state_publisher", "robot_state_publisher", f"{folder}/robot.urdf"]]
            for virtual in ElementTree.fromstring(self.srdf).findall("virtual_joint"):
                extra.append(["tf2_ros", "static_transform_publisher", "--frame-id", virtual.get("parent_frame"), "--child-frame-id", virtual.get("child_link")])
            self.extra = [subprocess.Popen([f"{base.ROOT}/lib/{p}/{e}", *a], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) for p, e, *a in extra]
            watch = None
            if not args.quiet:
                out = open(args.out + ".watch", "a")
                watch = subprocess.Popen([sys.executable, WATCH, "--json"], stdout=out, stderr=out)
                self.pause(4.0)
            try:
                kinds = [k for k in TOLD if (k in args.only.split(",") if args.only else k != "cutting in")]
                with open(args.out, "a") as out:
                    for _ in range(args.times):
                        for kind in kinds:
                            d = self.one(kind)
                            out.write(json.dumps(d) + "\n")
                            out.flush()
                            print(kind, "|", d["case"], "|", d["code"], "| MoveIt:", told(kind, d["case"], d["moveit"]), "| watcher:", told(kind, d["case"], d["watch"]), flush=True)
            finally:
                for process in [*self.extra, *([watch] if watch else [])]:
                    process.send_signal(signal.SIGINT)
                for process in [*self.extra, *([watch] if watch else [])]:
                    try:
                        process.wait(5.0)
                    except subprocess.TimeoutExpired:
                        process.kill()

        def on_log(self, m):
            if "move_group" in m.name or "controller" in m.name or "moveit" in m.name:
                self.log.append((time.time(), m.level, m.msg))

        def pause(self, seconds):
            import rclpy
            end = time.time() + seconds
            while time.time() < end:
                rclpy.spin_once(self.node, timeout_sec=0.05)

        def ask(self, client, request, seconds=10.0):
            return self.wait(client.call_async(request), seconds)

        # The scene and the arm.

        def state(self, q):
            s = RobotState(is_diff=True)
            s.joint_state.name, s.joint_state.position = [j[0] for j in self.joints], [float(v) for v in q]
            return s

        def valid(self, q):
            a = self.ask(self.valid_, GetStateValidity.Request(robot_state=self.state(q), group_name=group))
            return bool(a and a.valid)

        def fk(self, q, link=tip):
            return self.ask(self.fk_, GetPositionFK.Request(fk_link_names=[link], robot_state=self.state(q))).pose_stamped[0].pose

        def random_q(self, room=0.15):
            for _ in range(500):
                q = [chance.uniform(a + room, b - room) for _, a, b in self.joints]
                if self.valid(q) and self.fk(q).position.z > 0.25:
                    return q
            raise RuntimeError("no valid state")

        def things(self, objects, operation=CollisionObject.ADD):
            scene = PlanningScene(is_diff=True)
            scene.robot_state.is_diff = True
            for name, size, pose in objects:
                thing = CollisionObject(id=name, operation=operation)
                thing.header.frame_id = self.root
                if operation == CollisionObject.ADD:
                    thing.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size])]
                    thing.primitive_poses = [pose]
                scene.world.collision_objects.append(thing)
            self.ask(self.scene, ApplyPlanningScene.Request(scene=scene))

        @staticmethod
        def at(x, y, z):
            p = Pose()
            p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
            return p

        # Requests.

        def goal(self, constraints, start=None, **more):
            goal = MoveGroup.Goal()
            r = goal.request
            r.group_name, r.allowed_planning_time, r.num_planning_attempts = group, 3.0, 1
            r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = 0.4
            r.start_state = start or RobotState(is_diff=True)
            r.goal_constraints = [constraints]
            for key, value in more.items():
                setattr(r, key, value)
            goal.planning_options.planning_scene_diff.is_diff = True
            goal.planning_options.planning_scene_diff.robot_state.is_diff = True
            return goal

        def to_joints(self, q):
            return Constraints(joint_constraints=[
                JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0)
                for (n, _, _), v in zip(self.joints, q)])

        def to_pose(self, pose, link=tip, frame=None):
            """As MoveGroupInterface does it for setPoseTarget."""
            frame = frame or self.root
            where = PositionConstraint(link_name=link, weight=1.0)
            where.header.frame_id = frame
            where.constraint_region = BoundingVolume(primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[1e-3])],
                                                     primitive_poses=[self.at(pose.position.x, pose.position.y, pose.position.z)])
            return Constraints(position_constraints=[where], orientation_constraints=[self.turned(pose, 1e-2, 1e-2, link, frame)])

        def turned(self, pose, tilt, about, link=tip, frame=None):
            how = OrientationConstraint(link_name=link, orientation=pose.orientation, weight=1.0)
            how.header.frame_id = frame or self.root
            how.absolute_x_axis_tolerance = how.absolute_y_axis_tolerance = tilt
            how.absolute_z_axis_tolerance = about
            return how

        def send(self, goal, meanwhile=None):
            """The code, and whether it was done. `meanwhile` is called once the arm moves."""
            handle = self.wait(self.client.send_goal_async(goal), 10.0)
            if not handle or not handle.accepted:
                return "refused"
            future, began = handle.get_result_async(), time.time()
            while not future.done() and time.time() < began + 30.0:
                self.pause(0.02)
                if meanwhile and any("Starting trajectory execution" in m for _, _, m in self.log):
                    self.pause(0.15)
                    meanwhile()
                    meanwhile = None
            return future.result().result.error_code.val if future.done() else "no answer"

        def one(self, kind):
            began = time.time()
            for _ in range(150):
                if time.time() > began + 60.0:
                    return {"kind": kind, "case": {"failed": "could not be made"}, "code": None, "moved": False, "moveit": "", "watch": ""}
                try:
                    made = self.make(kind)
                except RuntimeError:
                    made = None
                if made:
                    break
            else:
                return {"kind": kind, "case": {"failed": "could not be made"}, "code": None, "moved": False, "moveit": "", "watch": ""}
            case, act, undo = made
            # What was said about the attempts before is not about this.
            self.pause(1.5)
            self.log.clear()
            self.heard.clear()
            code = act()
            ended = time.time()
            if kind == "closed in" and code == 1:
                undo()
                return {"kind": kind, "case": {"failed": "there was a way"}, "code": code, "moved": True, "moveit": "", "watch": ""}
            if kind in ("stopped on the way", "put into the way") and not any("Starting trajectory execution" in m for _, _, m in self.log):
                undo()
                return {"kind": kind, "case": {"failed": "it never moved"}, "code": code, "moved": False, "moveit": "", "watch": ""}
            # It may look round for a while.
            most = 2.0 if kind in ("nothing", "cutting in") else 25.0
            while not args.quiet and time.time() < ended + most and not self.heard:
                self.pause(0.1)
            self.pause(1.0)
            log = "\n".join(m for _, level, m in self.log if level >= 20)
            result = {"kind": kind, "case": case, "code": code, "moved": code == 1, "moveit": log,
                      "watch": "\n".join(t for _, t in self.heard),
                      "after": round(self.heard[0][0] - ended, 2) if self.heard else None}
            undo()
            return result

        def make(self, kind):
            """What was done, how to ask, and how to take it back; None if it did not come out as meant."""
            none = lambda: None
            names = [j[0] for j in self.joints]
            number = chance.randrange(1000)
            thing = f"{chance.choice(('box', 'tray', 'lamp', 'crate'))}_{number}"
            clear = lambda *all: (lambda: self.things([(n, None, None) for n in all], CollisionObject.REMOVE))
            to = self.random_q()
            if kind in ("closed in", "cutting in", "straight into a thing") and chance.random() < 0.1:
                # Where it stands may be no place for this.
                self.send(self.goal(self.to_joints(to)))
                return None
            if kind == "nothing":
                # Joints, a pose, a pose with the tool kept as it is, and a straight line.
                how = chance.choice(("joints", "pose", "kept", "straight"))
                here = self.fk(self.now())
                if how in ("kept", "straight"):
                    here.position.z += chance.choice((-0.08, 0.08))
                    if self.line(here)[0] < 0.999:
                        return None
                if how == "straight":
                    return {"how": how}, lambda: 1 if self.line(here)[0] > 0.999 else 0, none
                path = Constraints(orientation_constraints=[self.turned(here, 0.3, 3.2)]) if how == "kept" else Constraints()
                goal = self.to_joints(to) if how == "joints" else self.to_pose(here if how == "kept" else self.fk(to))
                return {"how": how}, lambda: self.send(self.goal(goal, path_constraints=path)), none
            if kind == "start beyond a limit":
                k = chance.randrange(len(names))
                start = self.random_q()
                start[k] = self.joints[k][2] + 0.3 if self.joints[k][2] < 3.09 else 6.9
                return {"joint": names[k]}, lambda: self.send(self.only_plan(self.goal(self.to_joints(to), self.state(start)))), none
            if kind == "start in contact":
                start = self.now()
                self.things([(thing, (0.12, 0.12, 0.12), self.fk(start))])
                if self.valid(start) or not self.valid(to):
                    clear(thing)()
                    return None
                return {"thing": thing}, lambda: self.send(self.goal(self.to_joints(to))), clear(thing)
            if kind == "goal in degrees":
                k = max(range(len(to)), key=lambda k: abs(to[k]))
                return {"joint": names[k]}, lambda: self.send(self.goal(self.to_joints([math.degrees(v) for v in to]))), none
            if kind in ("goal state in contact", "goal pose in contact"):
                pose = self.fk(to)
                self.things([(thing, (0.14, 0.14, 0.14), pose)])
                how = self.to_joints(to) if "state" in kind else self.to_pose(pose)
                return {"thing": thing}, lambda: self.send(self.goal(how)), clear(thing)
            if kind in ("out of reach", "millimetres"):
                pose = self.fk(to)
                p = pose.position
                by = 1000.0 if kind == "millimetres" else (self.reach + chance.uniform(0.1, 0.6)) / math.hypot(p.x, p.y, p.z)
                p.x, p.y, p.z = p.x * by, p.y * by, p.z * by
                return {}, lambda: self.send(self.goal(self.to_pose(pose))), none
            if kind == "cannot turn that way":
                # Near the end of its reach, and turned back to the base.
                best = max((self.random_q() for _ in range(25)), key=lambda q: math.hypot(*[getattr(self.fk(q).position, a) for a in "xyz"]))
                pose = self.fk(best)
                p, q = pose.position, pose.orientation
                x, y, z, w = q.x, q.y, q.z, q.w
                # Half a turn about the x axis of the tool.
                q.x, q.y, q.z, q.w = w, z, -y, -x
                if self.ask(self.ik_, self.ik(pose)).error_code.val == 1:
                    return None
                return {}, lambda: self.send(self.goal(self.to_pose(pose))), none
            if kind in ("closed in", "cutting in"):
                # Two walls from the base outwards, one on each way round.
                now = self.now()
                here, there = self.fk(now).position, self.fk(to).position
                a, b = math.atan2(here.y, here.x), math.atan2(there.y, there.x)
                apart = (b - a + math.pi) % (2 * math.pi) - math.pi
                if abs(apart) < 1.2 or math.hypot(here.x, here.y) < 0.35 or math.hypot(there.x, there.y) < 0.35:
                    if chance.random() < 0.3:
                        self.send(self.goal(self.to_joints(to)))
                    return None
                walls = []
                for name, angle in (("wall_1", a + apart / 2), ("wall_2", a + apart / 2 + math.pi)):
                    far = 0.14 + 0.8 * self.reach
                    pose = self.at(far * math.cos(angle), far * math.sin(angle), 1.2)
                    pose.orientation.z, pose.orientation.w = math.sin(angle / 2), math.cos(angle / 2)
                    walls.append((name, (1.6 * self.reach, 0.02, 3.0), pose))
                self.things(walls)
                names = [n for n, _, _ in walls]
                if not self.valid(to) or not self.valid(now) or any(self.send(self.only_plan(self.goal(self.to_joints(to)))) == 1 for _ in range(3)):
                    clear(*names)()
                    return None
                case = {}
                if kind == "cutting in":
                    def act():
                        self.send(self.goal(self.to_joints(to)))
                        self.pause(chance.uniform(0.7, 4.0))
                        began = time.time()
                        near = [v + 0.1 for v in now]
                        code = self.send(self.only_plan(self.goal(self.to_joints(near))))
                        case["seconds"] = round(time.time() - began, 3)
                        return code
                    return case, act, clear(*names)
                return case, lambda: self.send(self.goal(self.to_joints(to))), clear(*names)
            if kind in ("start tilted", "goal tilted"):
                here, there = self.fk(self.now()), self.fk(to)
                keep = here if kind == "goal tilted" else there
                q, r = here.orientation, there.orientation
                # How far the tool is tilted from one to the other.
                if abs(q.x * r.x + q.y * r.y + q.z * r.z + q.w * r.w) > 0.9:
                    return None
                path = Constraints(orientation_constraints=[self.turned(keep, 0.3, 0.3)])
                return {}, lambda: self.send(self.goal(self.to_joints(to), path_constraints=path)), none
            if kind == "no such link":
                return {"thing": "tool_0"}, lambda: self.send(self.goal(self.to_pose(self.fk(to), "tool_0"))), none
            if kind == "no such group":
                return {"thing": "manipulatr"}, lambda: self.send(self.goal(self.to_joints(to), group_name="manipulatr")), none
            if kind == "no such frame":
                return {"thing": "table_top"}, lambda: self.send(self.goal(self.to_pose(self.fk(to), frame="table_top"))), none
            if kind == "controller off":
                self.controllers(False)
                return {}, lambda: self.send(self.goal(self.to_joints(to))), lambda: self.controllers(True)
            if kind == "stopped on the way":
                if max(abs(a - b) for a, b in zip(to, self.now())) < 1.0:
                    return None
                return {}, lambda: self.send(self.goal(self.to_joints(to)), lambda: self.controllers(False)), lambda: self.controllers(True)
            if kind == "put into the way":
                now = self.now()
                if max(abs(a - b) for a, b in zip(to, now)) < 1.5:
                    return None
                return {"thing": thing}, lambda: self.send(self.goal(self.to_joints(to)), lambda: self.things([(thing, (0.14, 0.14, 0.14), self.fk(to))])), clear(thing)
            if kind in ("straight into a thing", "straight out of reach"):
                here = self.fk(self.now())
                p = here.position
                end = self.fk(self.now())
                if kind == "straight into a thing":
                    way = [chance.gauss(0, 1) for _ in range(3)]
                    far = 0.3 / math.hypot(*way)
                    e = end.position
                    e.x, e.y, e.z = p.x + way[0] * far, p.y + way[1] * far, p.z + way[2] * far
                    if self.line(end)[0] < 0.999:
                        return None
                    self.things([(thing, (0.06, 0.06, 0.06), self.at(e.x, e.y, e.z))])
                    if not self.valid(self.now()) or self.line(end)[0] > 0.999:
                        clear(thing)()
                        return None
                else:
                    by = (self.reach + 0.2) / math.hypot(p.x, p.y, p.z)
                    e = end.position
                    e.x, e.y, e.z = p.x * by, p.y * by, p.z * by
                return {"thing": thing}, lambda: f"{100 * self.line(end)[0]:.0f} %", clear(thing)
            if kind == "no joint states":
                self.broadcaster(False)
                return {}, lambda: self.send(self.goal(self.to_joints(to))), lambda: self.broadcaster(True)
            raise ValueError(kind)

        def now(self):
            """Where the arm is."""
            from sensor_msgs.msg import JointState
            got = {}
            sub = self.node.create_subscription(JointState, "/joint_states", lambda m: got.update(zip(m.name, m.position)), 10)
            end = time.time() + 3.0
            while len([1 for j in self.joints if j[0] in got]) < len(self.joints) and time.time() < end:
                self.pause(0.05)
            self.node.destroy_subscription(sub)
            if len(got) < len(self.joints):
                raise RuntimeError("no joint states")
            return [got[j[0]] for j in self.joints]

        @staticmethod
        def only_plan(goal):
            goal.planning_options.plan_only = True
            return goal

        def ik(self, pose):
            r = GetPositionIK.Request()
            r.ik_request.group_name, r.ik_request.ik_link_name = group, tip
            r.ik_request.pose_stamped = PoseStamped(pose=pose)
            r.ik_request.pose_stamped.header.frame_id = self.root
            r.ik_request.robot_state.is_diff = True
            r.ik_request.timeout.nanosec = 500_000_000
            return r

        def line(self, end):
            r = GetCartesianPath.Request(group_name=group, link_name=tip, waypoints=[end], max_step=0.01, avoid_collisions=True)
            r.start_state.is_diff = True
            r.header.frame_id = self.root
            a = self.ask(self.line_, r, 20.0)
            return (a.fraction, a.solution) if a else (0.0, None)

        def controllers(self, on):
            r = SwitchController.Request(strictness=2)
            (r.activate_controllers if on else r.deactivate_controllers).extend(args.controller.split(","))
            self.ask(self.switch, r)
            self.pause(0.5)

        def broadcaster(self, on):
            r = SwitchController.Request(strictness=2)
            (r.activate_controllers if on else r.deactivate_controllers).append("joint_state_broadcaster")
            self.ask(self.switch, r)
            self.pause(1.5)

    rclpy.init()
    folder = simulated(os.path.abspath(args.robot), args.out, group, tip) if args.controller == "simulated" else os.path.abspath(args.robot)
    if args.controller == "simulated":
        args.controller = "arm_controller"
    args.out = os.path.abspath(args.out)
    work = Work(f"{folder}/robot.urdf", f"{folder}/robot.srdf")
    found = work.run(folder, "")
    if not found.get("started"):
        sys.exit("MoveIt did not come up:\n" + "\n".join(found.get("move_group said", [])))
    os._exit(0)


def main():
    if "--score" in sys.argv:
        return score([a for a in sys.argv[1:] if a != "--score"])
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("robot")
    parser.add_argument("group")
    parser.add_argument("tip")
    parser.add_argument("out")
    parser.add_argument("--controller", default="panda_arm_controller")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--times", type=int, default=1)
    parser.add_argument("--only", default="")
    parser.add_argument("--quiet", action="store_true", help="without the watcher")
    run(parser.parse_args())


if __name__ == "__main__":
    main()
