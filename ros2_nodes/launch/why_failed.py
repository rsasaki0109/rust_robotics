#!/usr/bin/env python3
"""Runs next to MoveIt and says why a motion could not be planned or done, as soon as that happens.

    source /opt/ros/jazzy/setup.bash
    python3 why_failed.py                   # until Ctrl-C; says nothing as long as all goes well
    python3 why_failed.py --json            # a line of JSON for each thing it says
    python3 why_failed.py --no-plans        # without the plans that it asks MoveIt for to try something

The arm gets no command from it. It hears what MoveIt is asked for (/pipeline_state) and what it logs, and then asks
move_group: does this state touch something, is there a posture for this pose, is there a way without that
box? Such a way is planned and never driven (RViz may show it, as it shows all plans; --no-plans leaves them out), and it
stops asking as soon as somebody else wants something from MoveIt. Nothing has to be built or set: this file, rclpy and the
messages of MoveIt are all it takes. What it says also goes out on /why_failed (std_msgs/String).

What it advises with a number was tried with MoveIt itself, unless it says otherwise. It works with everything that plans
by move_group, such as MoveGroupInterface, RViz and routine.py. Programs that plan by themselves, such as those with moveit_py
or the Task Constructor, are left out, as the latter fails at many things on its way to a good plan; --all takes them in, as
far as move_group knows the same things in the world. Made for MoveIt 2.12 (ROS 2 Jazzy).
"""

import argparse
import difflib
import json
import math
import random
import re
import sys
import time
import uuid
from types import SimpleNamespace
from xml.etree import ElementTree

OK, NOT_YET = 1, 99999
# As long as no other attempt follows for this time, a request has failed [s].
QUIET = 0.6
# For all that is tried after one failure [s], for one plan, and for one posture.
MOST, PLAN, POSTURE = 20.0, 2.0, 0.05
SEEDS = 8
# No user asks for exactly this time, so that the plans asked for here are known again [s].
OURS = 0.0009765625
ROBOT, THING, HELD = 0, 1, 2


# Quaternions are (x, y, z, w).
def times(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def back(q):
    return (-q[0], -q[1], -q[2], q[3])


def about(axis, angle):
    s = math.sin(angle / 2)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(angle / 2))


def turned(q, v):
    return times(times(q, (*v, 0.0)), back(q))[:3]


def unit(q):
    n = math.sqrt(sum(v * v for v in q))
    return tuple(v / n for v in q) if n > 1e-6 else (0.0, 0.0, 0.0, 1.0)


def angles(q):
    """About x, y and z, in this order, and the angle of it all [rad]."""
    x, y, z, w = q if q[3] >= 0 else tuple(-v for v in q)
    a = math.atan2(-2 * (y * z - x * w), 1 - 2 * (x * x + y * y))
    b = math.asin(max(-1.0, min(1.0, 2 * (x * z + y * w))))
    c = math.atan2(-2 * (x * y - z * w), 1 - 2 * (y * y + z * z))
    return (a, b, c), 2 * math.acos(min(1.0, w))


def add(a, b, by=1.0):
    return tuple(x + by * y for x, y in zip(a, b))


def length(v):
    return math.sqrt(sum(x * x for x in v))


def listed(names, most=4):
    names = list(dict.fromkeys(names))
    if len(names) > most:
        names = names[:most] + [f"{len(names) - most} more"]
    return names[0] if len(names) == 1 else ", ".join(names[:-1]) + " and " + names[-1] if names else "nothing"


def place(p):
    return "({:.3f}, {:.3f}, {:.3f})".format(*p)


def distance(v):
    return f"{v * 100:.0f} cm" if v < 0.995 else f"{v:.2f} m"


class Reason:
    """`kind` is for programs, `what` for people, and `fixes` what would help."""

    def __init__(self, kind, what, *fixes):
        self.kind, self.what, self.fixes = kind, what, [f for f in fixes if f]

    def __str__(self):
        return "\n".join([self.what] + [f"  - {f}" for f in self.fixes])


class Model:
    """Joints, links and groups, from the URDF and the SRDF."""

    def __init__(self, urdf, srdf, limits=None):
        tree = ElementTree.fromstring(urdf)
        self.links = [link.get("name") for link in tree.findall("link")]
        self.limits, self.parent, self.turning, self.step, self.kind = {}, {}, {}, {}, {}
        for joint in tree.findall("joint"):
            name, kind = joint.get("name"), joint.get("type")
            origin, limit, soft = joint.find("origin"), joint.find("limit"), joint.find("safety_controller")
            at = tuple(map(float, origin.get("xyz", "0 0 0").split())) if origin is not None else (0.0,) * 3
            self.parent[joint.find("child").get("link")] = (name, joint.find("parent").get("link"))
            self.step[name], self.kind[name] = length(at), kind
            self.turning[name] = kind in ("revolute", "continuous")
            if kind in ("revolute", "prismatic") and limit is not None:
                low, high = float(limit.get("lower", 0)), float(limit.get("upper", 0))
                if soft is not None and soft.get("soft_lower_limit") and soft.get("soft_upper_limit"):
                    low, high = max(low, float(soft.get("soft_lower_limit"))), min(high, float(soft.get("soft_upper_limit")))
                own = (limits or {}).get(name, (None, None))
                self.limits[name] = (own[0] if own[0] is not None else low, own[1] if own[1] is not None else high)
                if kind == "prismatic":
                    self.step[name] += max(abs(low), abs(high))
        children = set(self.parent)
        self.root = next((link for link in self.links if link not in children), "")
        self.groups = {}
        tree = ElementTree.fromstring(srdf) if srdf else None
        self.names = [] if tree is None else [g.get("name") for g in tree.findall("group")]
        for name in self.names:
            self.groups[name] = self.joints_of(tree, name, set())
        self.tips = {} if tree is None else {
            g.get("name"): g.find("chain").get("tip_link") for g in tree.findall("group") if g.find("chain") is not None}

    def up(self, link, end=None):
        """Joints from a link up to another one, or to the root."""
        joints = []
        while link in self.parent and link != end:
            joint, link = self.parent[link]
            joints.append(joint)
        return joints

    def joints_of(self, tree, name, seen):
        group = next((g for g in tree.findall("group") if g.get("name") == name), None)
        if group is None or name in seen:
            return []
        seen.add(name)
        joints = [j.get("name") for j in group.findall("joint")]
        for link in group.findall("link"):
            joints += [self.parent[link.get("name")][0]] if link.get("name") in self.parent else []
        for chain in group.findall("chain"):
            joints += reversed(self.up(chain.get("tip_link"), chain.get("base_link")))
        for other in group.findall("group"):
            joints += self.joints_of(tree, other.get("name"), seen)
        moves = lambda j: self.kind.get(j) in ("revolute", "continuous", "prismatic")
        return [j for j in dict.fromkeys(joints) if moves(j)]

    def arm(self, group, link):
        """The link that the arm starts from, and how far it gets from there at most [m]."""
        own, far, base, seen = set(self.groups.get(group, [])), 0.0, None, 0.0
        while link in self.parent:
            joint, link = self.parent[link]
            far += self.step[joint]
            if joint in own:
                # Its own origin is where it turns.
                base, seen = (link, joint), far - self.step[joint]
        return (base, seen) if base else (None, 0.0)

    def beyond(self, joint, value, by=1e-3):
        low, high = self.limits.get(joint, (-math.inf, math.inf))
        return value < low - by or value > high + by

    def value(self, joint, v):
        return f"{v:.3f} rad ({math.degrees(v):.0f}°)" if self.turning.get(joint) else f"{v:.3f} m"


class Wanted:
    """A pose that a link is to come to, taken from a goal of MoveIt."""

    def __init__(self, constraints):
        p = constraints.position_constraints[0] if constraints.position_constraints else None
        o = constraints.orientation_constraints[0] if constraints.orientation_constraints else None
        one = p or o
        self.link, self.frame = one.link_name, one.header.frame_id
        self.turn = unit((o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)) if o else None
        self.at = None
        if p:
            region = p.constraint_region
            poses = list(region.primitive_poses) or list(region.mesh_poses)
            if poses:
                at = poses[0].position
                off = (p.target_point_offset.x, p.target_point_offset.y, p.target_point_offset.z)
                self.at = add((at.x, at.y, at.z), turned(self.turn or (0, 0, 0, 1), off), -1.0)


class Why:
    """Looks for what keeps a request from being planned. `ask` answers as MoveIt does, see Asks."""

    def __init__(self, model, ask, plans=True, most=MOST):
        self.model, self.ask, self.plans, self.most = model, ask, plans, most
        self.chance = random.Random(1)

    def left(self):
        return 0.0 if self.ask.stopped else self.until - time.monotonic()

    def look(self, request, now, code=None, trajectory=None):
        """All reasons found. `now` is where the joints are, by name, or None."""
        self.until = time.monotonic() + self.most
        self.ask.stopped, self.ask.attached = False, list(request.start_state.attached_collision_objects)
        found = self.names(request)
        if found:
            return found
        start = dict(now or {})
        start.update(zip(request.start_state.joint_state.name, request.start_state.joint_state.position))
        group = request.group_name
        if not all(j in start for j in self.model.groups.get(group, [])):
            missing = [j for j in self.model.groups[group] if j not in start]
            return [Reason("joints", f"Nothing says where {listed(missing)} {'is' if len(missing) == 1 else 'are'}: no joint states on "
                           "/joint_states, and the request does not say it.", "start the driver, or the joint_state_broadcaster of ros2_control")]
        found = self.state("start", group, start, None)
        found += self.keeps("start", request, start)
        goals, good = [], []
        for goal in request.goal_constraints:
            reasons, states = self.goal(request, goal, start)
            goals += reasons
            good += states
        # One that can be reached is enough.
        if not good:
            found += goals
        if found:
            return found
        if trajectory is not None and trajectory.points and code == -2:
            return self.through(request, trajectory)
        return self.no_way(request, start)

    def beyond(self, request):
        """A goal beyond the limits of the joints: all goals for joints have to be so."""
        found = []
        for goal in request.goal_constraints:
            asked = {j.joint_name: j.position for j in goal.joint_constraints}
            out = [j for j in asked if self.model.beyond(j, asked[j])]
            if not out:
                return None
            small = {j: math.radians(v) if self.model.turning.get(j) else v for j, v in asked.items()}
            degrees = max(abs(asked[j]) for j in out) > 7.0 and not any(self.model.beyond(j, v) for j, v in small.items())
            limits = self.model.limits
            said = [f"{j} at {self.model.value(j, asked[j])}, allowed {limits[j][0]:.3f} to {limits[j][1]:.3f}" for j in out[:4]]
            what = (f"The goal is beyond the limits of {'a joint' if len(out) == 1 else 'some joints'}: " + "; ".join(said)
                    + ". MoveIt puts the limits in their place, and goes there if it can.")
            found.append(Reason("goal_limit", what, *(["the numbers look like degrees: give radians"] if degrees else
                                [f"set {j} to {min(max(asked[j], limits[j][0]), limits[j][1]):.3f}" for j in out[:3]])))
        return found[0] if found else None

    def names(self, request):
        """Groups, links, joints and frames that do not exist."""
        model, found = self.model, []

        def nearest(name, all):
            near = difflib.get_close_matches(name, all, 1, 0.6)
            return f"it may be meant to be '{near[0]}'" if near else f"there {'is' if len(all) == 1 else 'are'}: {listed(all, 8)}" if all else None

        if model.names and request.group_name not in model.names:
            found.append(Reason("name", f"There is no group '{request.group_name}' in the SRDF.", nearest(request.group_name, model.names)))
        frames = self.ask.frames()
        for constraints in [*request.goal_constraints, request.path_constraints]:
            for joint in constraints.joint_constraints:
                if joint.joint_name.split("/")[0] not in model.kind and joint.joint_name not in frames:
                    found.append(Reason("name", f"The robot has no joint '{joint.joint_name}'.", nearest(joint.joint_name, list(model.kind))))
            for one in [*constraints.position_constraints, *constraints.orientation_constraints]:
                if one.link_name not in model.links and one.link_name not in frames:
                    found.append(Reason("name", f"The robot has no link '{one.link_name}'. MoveIt leaves that part of the goal out, and "
                                        "may say that it is done.", nearest(one.link_name, model.links)))
                frame = one.header.frame_id
                if frame and frame.lstrip("/") not in model.links and frame.lstrip("/") not in frames:
                    found.append(Reason("frame", f"Nobody knows the frame '{frame}': it is no link, no object and not on /tf. MoveIt takes "
                                        f"the goal as if it were in '{model.root}'.", nearest(frame, sorted({*model.links, *frames}))))
        return list({r.what: r for r in found}.values())

    def state(self, which, group, state, asked):
        """Limits and contacts at the start or the goal. `asked` are the joints that the goal names."""
        model = self.model
        joints = [j for j in state if j in model.limits and (asked is None or j in asked)]
        out = [j for j in joints if model.beyond(j, state[j])]
        if out:
            fixes = [f"set {j} to {min(max(state[j], model.limits[j][0]), model.limits[j][1]):.3f}" for j in out[:3]]
            said = [f"{j} at {model.value(j, state[j])}, allowed {model.limits[j][0]:.3f} to {model.limits[j][1]:.3f}" for j in out[:4]]
            return [Reason(f"{which}_limit", f"The {which} is beyond the limits of {'a joint' if len(out) == 1 else 'some joints'}: " + "; ".join(said) + ".", *fixes)]
        touching = self.ask.contacts(group, state)
        if not touching:
            return []
        fixes = []
        near = self.beside(group, state)
        if near:
            fixes.append(("first move the arm away by hand, such as " if which == "start" else "go to ")
                         + ", ".join(f"{j} {near[j]:.2f}" for j in near if abs(near[j] - state[j]) > 5e-3))
        return [Reason(f"{which}_contact", f"The {which} touches something: {self.pairs([touching])}.", *fixes, *self.allow([touching]))]

    @staticmethod
    def pairs(states):
        """Each thing with the links that touch it, the most frequent first."""
        with_, count = {}, {}
        for touching in states:
            for a, ka, b, kb in touching:
                if ka != ROBOT and kb == ROBOT or ka == HELD and kb == THING:
                    a, b = b, a
                # The thing in front, or one of two links.
                with_.setdefault(b, {}).setdefault(a, 0)
                with_[b][a] += 1
                count[b] = count.get(b, 0) + 1
        most = sorted(count, key=lambda n: -count[n])
        return "; ".join(f"{n} with {listed(sorted(with_[n], key=lambda a: -with_[n][a]), 3)}" for n in most[:3]) + ("; and others" if len(most) > 3 else "")

    @staticmethod
    def allow(states):
        """What would help if each of these states touches the same thing, and nothing but things."""
        things = [{n for a, ka, b, kb in t for n, k in ((a, ka), (b, kb)) if k == THING} for t in states]
        only = all(THING in (ka, kb) for t in states for _, ka, _, kb in t)
        same = sorted(set.intersection(*things)) if things else []
        if "<octomap>" in same:
            return ["what the camera sees is in the way: if nothing is there, call /clear_octomap"]
        if not same or not only:
            return []
        return [f"if the arm is meant to touch {same[0]}, allow the contact in the planning scene; if it is not there any more, take it out"]

    def beside(self, group, state):
        joints = self.model.groups.get(group, [])
        for k in range(60):
            if self.left() < self.most * 0.6:
                break
            by = 0.05 + 0.6 * k / 60
            near = dict(state)
            for j in joints:
                low, high = self.model.limits.get(j, (-math.inf, math.inf))
                near[j] = min(max(state[j] + self.chance.uniform(-by, by) * (1.0 if self.model.turning.get(j) else 0.1), low), high)
            if not self.ask.contacts(group, near):
                # As few joints as will do.
                for j in joints:
                    less = {**near, j: state[j]}
                    if not self.ask.contacts(group, less):
                        near = less
                return near
        return None

    def broken(self, constraints, state):
        """What does not hold in a state, in words."""
        found = []
        for j in constraints.joint_constraints:
            v = state.get(j.joint_name)
            if v is not None and not -j.tolerance_below - 1e-4 <= v - j.position <= j.tolerance_above + 1e-4:
                found.append(f"{j.joint_name} is at {self.model.value(j.joint_name, v)}, {abs(v - j.position):.3f} from where it has to stay")
        for o in constraints.orientation_constraints:
            at = self.ask.fk(o.link_name, state, o.header.frame_id)
            if not at:
                continue
            wanted = unit((o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w))
            (a, b, c), whole = angles(times(back(wanted), at[1]))
            allowed = (o.absolute_x_axis_tolerance, o.absolute_y_axis_tolerance, o.absolute_z_axis_tolerance)
            out = [(n, v, t) for n, v, t in zip("xyz", (a, b, c), allowed) if abs(v) > t + 1e-4]
            if out:
                parts = [f"{abs(math.degrees(v)):.0f}° about {n} ({math.degrees(t):.0f}° allowed)" for n, v, t in out]
                found.append(f"{o.link_name} is tilted from its orientation constraint by " + " and ".join(parts))
        for p in constraints.position_constraints:
            at = self.ask.fk(p.link_name, state, p.header.frame_id)
            region = p.constraint_region
            if not at or len(region.primitives) != 1 or region.meshes:
                continue
            pose = region.primitive_poses[0]
            q = unit((pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w))
            off = (p.target_point_offset.x, p.target_point_offset.y, p.target_point_offset.z)
            inside = turned(back(q), add(add(at[0], turned(at[1], off)), (pose.position.x, pose.position.y, pose.position.z), -1.0))
            shape = region.primitives[0]
            if shape.type == 1:
                out = max(abs(v) - d / 2 for v, d in zip(inside, shape.dimensions))
            elif shape.type == 2:
                out = length(inside) - shape.dimensions[0]
            else:
                continue
            if out > 1e-4:
                found.append(f"{p.link_name} is {distance(out)} outside of the region that it has to stay in")
        return found

    def keeps(self, which, request, state):
        broken = self.broken(request.path_constraints, state)
        if not broken:
            return []
        return [Reason(f"{which}_constraint", f"The {which} breaks the constraints on the way, so that no way can keep them: " + "; ".join(broken) + ".",
                       "go to a start that keeps them first" if which == "start" else "take a goal that keeps them",
                       "or allow more, or plan this motion without them")]

    def goal(self, request, goal, start):
        """Reasons why it cannot be reached, and states that are fine."""
        group = request.group_name
        if goal.joint_constraints:
            beyond = self.beyond(SimpleNamespace(goal_constraints=[goal]))
            if beyond:
                return [beyond], []
            asked = {j.joint_name: j.position for j in goal.joint_constraints}
            state = {**start, **asked}
            found = self.state("goal", group, state, set(asked)) + self.keeps("goal", request, state)
            return found, [] if found else [state]
        if not goal.position_constraints and not goal.orientation_constraints:
            return [Reason("empty", "The goal is empty: no joints and no pose.")], []
        return self.pose(request, Wanted(goal), start)

    def postures(self, group, want, start, at=None, turn=None, seeds=SEEDS):
        """States in which the link is there, whatever they touch."""
        found = []
        turns = [turn or want.turn] if turn or want.turn else [about(a, v) for v in (0.0, 1.57, 3.14, -1.57) for a in ((1, 0, 0), (0, 1, 0))]
        for k in range(seeds):
            seed = start if k == 0 else {**start, **self.any(group)}
            state = self.ask.ik(group, want.link, want.frame, at or want.at, turns[k % len(turns)], seed)
            if isinstance(state, dict):
                found.append({**start, **state})
            elif state == "no solver":
                return None
            if self.left() < 1.0:
                break
        return found

    def any(self, group):
        limits = lambda j: self.model.limits.get(j, (-math.pi, math.pi))
        return {j: self.chance.uniform(max(limits(j)[0], -math.pi), min(limits(j)[1], math.pi)) for j in self.model.groups.get(group, [])}

    def pose(self, request, want, start):
        group = request.group_name
        if want.at is None:
            return [], [start]  # only an orientation: hardly ever the reason
        found = self.postures(group, want, start)
        if found is None:
            return [Reason("solver", f"The group '{group}' has no inverse kinematics, so that it cannot go to a pose: kinematics.yaml does not name a solver "
                           "for it, or that did not load.", "rr-arm YOUR_moveit_config --check names the line")], []
        if not found:
            return [self.nowhere(group, want, start)], []
        touching = [self.ask.contacts(group, s) for s in found]
        free = [s for s, t in zip(found, touching) if not t]
        if not free:
            n = len(found)
            what = (f"The goal cannot be reached without touching something. In all {n} postures found there is contact: " if n > 1 else
                    "The goal cannot be reached without touching something: ") + self.pairs(touching) + "."
            return [Reason("goal_contact", what, self.nudged(group, want, start), *self.allow(touching))], []
        kept = [s for s in free if not self.broken(request.path_constraints, s)]
        return ([], kept) if kept else (self.keeps("goal", request, free[0]), [])

    def works(self, group, want, start, at=None, turn=None, free=True, seeds=3):
        states = self.postures(group, want, start, at, turn, seeds) or []
        return any(not free or not self.ask.contacts(group, s) for s in states)

    def nudged(self, group, want, start):
        frame = want.frame or self.model.root
        for by in (0.01, 0.02, 0.05, 0.1, 0.15, 0.2):
            for axis, v in (("+z", (0, 0, 1)), ("+x", (1, 0, 0)), ("-x", (-1, 0, 0)), ("+y", (0, 1, 0)), ("-y", (0, -1, 0)), ("-z", (0, 0, -1))):
                if self.left() < self.most * 0.4:
                    return None
                if self.works(group, want, start, add(want.at, v, by)):
                    return f"move the goal by {by * 100:.0f} cm along {axis} of {frame}: there is a posture without contact"
        return None

    def nowhere(self, group, want, start):
        """Why there is no posture at all."""
        model = self.model
        small = tuple(v / 1000 for v in want.at)
        base, most = model.arm(group, want.link)
        at, away = None, None
        if base:
            got = self.ask.fk(base[0], start, want.frame)
            inner = self.ask.fk(next((c for c, (j, _) in model.parent.items() if j == base[1]), base[0]), start, want.frame) or got
            if inner:
                at, away = inner[0], length(add(want.at, inner[0], -1.0))
        frame = want.frame or model.root
        if length(want.at) > 10.0 and (not at or length(add(small, at, -1.0)) < most):
            works = self.works(group, want, start, small, free=False, seeds=3 * SEEDS)
            return Reason("reach", f"The goal is out of reach: {want.link} is to go to {place(want.at)} m in {frame}. That looks like millimetres, and MoveIt counts in metres.",
                          f"with {place(small)} it can be reached" if works else f"give {place(small)}; whether that can be reached with this orientation is not sure")
        if at and away > most:
            what = (f"The goal is out of reach: {distance(away)} from where the arm begins ({base[1]}), and {want.link} gets "
                    f"{distance(most)} away from there at most.")
            return Reason("reach", what, *self.nearer(group, want, start, at))
        # Another way round?
        for angle in (10, 20, 30, 45, 60, 90, 120, 150, 180):
            for name, axis in (("x", (1, 0, 0)), ("y", (0, 1, 0)), ("z", (0, 0, 1))):
                for sign in (1, -1) if angle < 180 else (1,):
                    if want.turn is None or self.left() < self.most * 0.25:
                        break
                    if self.works(group, want, start, None, times(want.turn, about(axis, math.radians(sign * angle))), seeds=2):
                        return Reason("turn", f"{want.link} can get to {place(want.at)} in {frame}, but not with this orientation: the arm cannot turn it that way there.",
                                      f"turn the goal by {sign * angle}° about its own {name} axis: there is a posture without contact")
        what = f"The goal is out of reach: no posture of '{group}' brings {want.link} to {place(want.at)} in {frame}"
        what += f", {distance(away)} from where the arm begins." if at else "."
        return Reason("reach", what, *(self.nearer(group, want, start, at) if at else []))

    def nearer(self, group, want, start, at):
        """The nearest place on the line to the arm that works, turned as it is or in another way."""
        found = []
        for turn, said in ((want.turn, ""), (None, ", if it may be turned in another way")):
            if turn is None and want.turn is None:
                break
            free = Wanted.__new__(Wanted)
            free.link, free.frame, free.at, free.turn = want.link, want.frame, want.at, turn
            good, bad = None, 1.0
            for share in (0.95, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3):
                if self.left() < self.most * 0.2:
                    break
                if self.works(group, free, start, add(at, add(want.at, at, -1.0), share), seeds=8 if turn is None else 3):
                    good = share
                    break
                bad = share
            if good is None:
                continue
            for _ in range(3):
                middle = (good + bad) / 2
                if self.works(group, free, start, add(at, add(want.at, at, -1.0), middle), seeds=8 if turn is None else 3):
                    good = middle
                else:
                    bad = middle
            new = add(at, add(want.at, at, -1.0), good)
            by = length(add(want.at, new, -1.0))
            # Turned in another way it has to be worth it.
            if not found or by < 0.7 * found[0][0]:
                found.append((by, f"bring it nearer by {distance(by)}, to {place(new)}{said}: there is a posture without contact"))
            if by < 0.1 * length(add(want.at, at, -1.0)):
                break
        return [f for _, f in found]

    def through(self, request, trajectory):
        """MoveIt planned a way and then found that it goes through something."""
        touching = []
        for point in trajectory.points[:: max(1, len(trajectory.points) // 60)]:
            hits = self.ask.contacts(request.group_name, dict(zip(trajectory.joint_names, point.positions)))
            if hits:
                touching.append(hits)
        what = "MoveIt found a way and refused it, as it goes through something" + (f": {self.pairs(touching)}." if touching else ".")
        fixes = ["its planner looks for collisions too seldom: set longest_valid_segment_fraction in ompl_planning.yaml to about 0.001 "
                 "(rr-arm YOUR_moveit_config --check says how much for your arm, --tune writes it)"]
        if self.plans:
            good = sum(self.ask.plan(request, PLAN) == OK for _ in range(4))
            fixes.append(f"or ask again: {good} of 4 more plans worked" if good else None)
        return [Reason("through", what, *fixes)]

    def no_way(self, request, start):
        """Start and goal are good, and no way was found between them."""
        seconds = request.allowed_planning_time or 5.0
        what = f"Start and goal are good, and MoveIt found no way between them in {seconds:g} s"
        if not self.plans:
            return [Reason("way", what + ". What is in the way was not tried (--no-plans).")]
        kept = request.path_constraints
        constrained = kept.joint_constraints or kept.orientation_constraints or kept.position_constraints
        if constrained and self.ask.plan(request, PLAN, free=True) == OK:
            return [Reason("constraint", what + " that keeps the constraints. Without them there is one.",
                           "allow more in path_constraints, or a longer allowed_planning_time",
                           "or go by a place between, in two motions")]
        things = self.ask.things()
        if things and self.ask.plan(request, PLAN, without=things) == OK:
            alone = [t for t in things[:12] if self.left() > 3.0 and self.ask.plan(request, PLAN / 2, without=[t]) == OK] if len(things) > 1 else things
            if alone:
                return [Reason("way", what + f". {listed(alone)} {'is' if len(alone) == 1 else 'are'} in the way.",
                               f"take away {alone[0]}" + (", or any other of them," if len(alone) > 1 else "") + " or move it: then there is a way")]
            out = list(things)
            for t in things:
                if self.left() < 2.0 or len(out) == 1:
                    break
                less = [o for o in out if o != t]
                if self.ask.plan(request, PLAN / 2, without=less) == OK:
                    out = less
            return [Reason("way", what + f". {listed(out)} are in the way together.", f"take away {listed(out)}: then there is a way")]
        if self.ask.plan(request, 3 * PLAN) == OK:
            return [Reason("time", what + ". There is one, and it takes longer to find.",
                           f"a longer allowed_planning_time, such as {max(2 * seconds, 10.0):g} s, or more num_planning_attempts")]
        return [Reason("way", what + (", nor did it with all things taken away" if things else "") + ". The arm itself may be in its own way.",
                       "go by a place between, in two motions")]


class Asks:
    """Asks move_group. Nothing here moves the arm."""

    def __init__(self, node, prefix=""):
        from moveit_msgs.action import MoveGroup
        from moveit_msgs.srv import GetPlanningScene, GetPositionFK, GetPositionIK, GetStateValidity
        from rclpy.action import ActionClient

        self.node, self.asking, self.goals = node, False, set()
        # Somebody else wants something from MoveIt.
        self.stopped, self.attached = False, []
        client = lambda kind, name: node.create_client(kind, prefix + name)
        self.valid, self.fk_ = client(GetStateValidity, "check_state_validity"), client(GetPositionFK, "compute_fk")
        self.ik_, self.scene = client(GetPositionIK, "compute_ik"), client(GetPlanningScene, "get_planning_scene")
        self.action = ActionClient(node, MoveGroup, prefix + "move_action")
        self.heard_frames = set()

    def wait(self, future, seconds=3.0):
        import rclpy

        until = time.monotonic() + seconds
        while not future.done() and time.monotonic() < until and not (self.asking and self.stopped):
            rclpy.spin_once(self.node, timeout_sec=0.02)
        return future.result() if future.done() else None

    def call(self, client, request, seconds=3.0):
        if not client.service_is_ready() and not client.wait_for_service(1.0):
            return None
        return self.wait(client.call_async(request), seconds)

    def state(self, joints):
        from moveit_msgs.msg import RobotState

        state = RobotState(is_diff=True, attached_collision_objects=self.attached)
        state.joint_state.name, state.joint_state.position = list(joints), [float(v) for v in joints.values()]
        return state

    def contacts(self, group, joints):
        from moveit_msgs.srv import GetStateValidity

        a = self.call(self.valid, GetStateValidity.Request(robot_state=self.state(joints), group_name=group))
        if not a or a.valid:
            return []
        return [(c.contact_body_1, c.body_type_1, c.contact_body_2, c.body_type_2) for c in a.contacts]

    def ik(self, group, link, frame, at, turn, seed):
        """Joints by name, None, or "no solver"."""
        from moveit_msgs.srv import GetPositionIK

        r = GetPositionIK.Request()
        q = r.ik_request
        q.group_name, q.ik_link_name, q.avoid_collisions = group, link, False
        q.pose_stamped.header.frame_id = frame
        p, o = q.pose_stamped.pose.position, q.pose_stamped.pose.orientation
        p.x, p.y, p.z = map(float, at)
        o.x, o.y, o.z, o.w = map(float, turn)
        q.robot_state = self.state(seed)
        q.timeout.nanosec = int(POSTURE * 1e9)
        a = self.call(self.ik_, r)
        if a and a.error_code.val == OK:
            return dict(zip(a.solution.joint_state.name, a.solution.joint_state.position))
        return "no solver" if a and a.error_code.val == -15 else None

    def fk(self, link, joints, frame=""):
        from moveit_msgs.srv import GetPositionFK

        r = GetPositionFK.Request(fk_link_names=[link], robot_state=self.state(joints))
        r.header.frame_id = frame
        a = self.call(self.fk_, r)
        if not a or not a.pose_stamped:
            return None
        p, o = a.pose_stamped[0].pose.position, a.pose_stamped[0].pose.orientation
        return (p.x, p.y, p.z), (o.x, o.y, o.z, o.w)

    def parts(self, what):
        from moveit_msgs.srv import GetPlanningScene

        r = GetPlanningScene.Request()
        r.components.components = what
        a = self.call(self.scene, r)
        return a.scene if a else None

    def things(self):
        scene = self.parts(8)
        return [o.id for o in scene.world.collision_objects] if scene else []

    def frames(self):
        """Besides the links: what is on /tf, the things, and what the arm holds."""
        found = set(self.heard_frames)
        scene = self.parts(8 | 4 | 16 | 64)
        if scene:
            found.update(t.child_frame_id for t in scene.fixed_frame_transforms)
            found.update(t.header.frame_id for t in scene.fixed_frame_transforms)
            things = [*scene.world.collision_objects, *(a.object for a in scene.robot_state.attached_collision_objects)]
            for o in things:
                found.add(o.id)
                found.update(f"{o.id}/{s}" for s in o.subframe_names)
        return found

    def plan(self, request, seconds, without=(), free=False):
        """The code of a plan that is never driven."""
        from copy import deepcopy

        from moveit_msgs.action import MoveGroup
        from moveit_msgs.msg import CollisionObject, Constraints
        from unique_identifier_msgs.msg import UUID

        if self.stopped or not self.action.server_is_ready():
            return None
        goal = MoveGroup.Goal(request=deepcopy(request))
        goal.request.allowed_planning_time, goal.request.num_planning_attempts = seconds + OURS, 1
        if free:
            goal.request.path_constraints = Constraints()
        options = goal.planning_options
        options.plan_only = True
        options.planning_scene_diff.is_diff = options.planning_scene_diff.robot_state.is_diff = True
        options.planning_scene_diff.world.collision_objects = [CollisionObject(id=n, operation=CollisionObject.REMOVE) for n in without]
        self.asking, name = True, UUID(uuid=list(uuid.uuid4().bytes))
        self.goals.add(bytes(name.uuid))
        try:
            handle = self.wait(self.action.send_goal_async(goal, goal_uuid=name))
            if not handle or not handle.accepted:
                return None
            result = self.wait(handle.get_result_async(), seconds + 5.0)
            if not result:
                handle.cancel_goal_async()
            return result.result.error_code.val if result else None
        finally:
            self.asking = False


def ours(request):
    return abs(request.allowed_planning_time % 0.5 - OURS) < 1e-7


class Ears:
    """Hears MoveIt, and says what Why and the log tell."""

    def __init__(self, node, args):
        from action_msgs.msg import GoalStatusArray
        from control_msgs.action import FollowJointTrajectory
        from moveit_msgs.msg import DisplayTrajectory, PipelineState
        from rcl_interfaces.msg import Log
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage

        self.node, self.args = node, args
        self.prefix = args.namespace.rstrip("/") + "/" if args.namespace else ""
        self.ask, self.why = Asks(node, self.prefix), None
        self.joints, self.came, self.stamp = {}, None, None
        self.asked = None  # not looked at yet
        self.request, self.failed, self.last, self.began = None, None, 0.0, time.monotonic()
        self.log, self.todo, self.said, self.wayline, self.asked_line = [], [], set(), None, 0.0
        self.behind, self.Feedback = {}, FollowJointTrajectory.Impl.FeedbackMessage
        self.feedback, self.goals = {}, {}
        self.next_graph = 0.0
        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.says = node.create_publisher(String, "why_failed", 10)
        hear = node.create_subscription
        hear(PipelineState, self.prefix + "pipeline_state", self.on_stage, 100)
        hear(Log, "/rosout", self.on_log, 500)
        hear(JointState, self.prefix + "joint_states", self.on_joints, qos_profile_sensor_data)
        hear(DisplayTrajectory, self.prefix + "display_planned_path", self.on_way, 10)
        for action in ("move_action", "execute_trajectory"):
            hear(GoalStatusArray, f"{self.prefix}{action}/_action/status", self.on_goal, latched)
        hear(TFMessage, "/tf", self.on_tf, 100)
        hear(TFMessage, "/tf_static", self.on_tf, latched)

    def on_tf(self, m):
        for t in m.transforms:
            self.ask.heard_frames.update((t.header.frame_id, t.child_frame_id))

    def on_joints(self, m):
        self.joints.update(zip(m.name, m.position))
        self.came, self.stamp = time.monotonic(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_way(self, m):
        if m.trajectory and not self.ask.asking:
            self.wayline = (time.monotonic(), m.trajectory[-1].joint_trajectory)

    def on_stage(self, m):
        if ours(m.request):
            return
        self.last, self.ask.stopped = time.monotonic(), True
        code = m.response.error_code.val
        if not m.pipeline_stage:
            self.request, self.failed, self.asked = m.request, None, m.request
        elif code not in (OK, NOT_YET):
            self.failed = (self.request or m.request, code, m.pipeline_stage, m.response.trajectory.joint_trajectory, dict(self.joints))

    def on_goal(self, m):
        """Goals of others."""
        for s in m.status_list:
            name = bytes(s.goal_info.goal_id.uuid)
            if name in self.ask.goals or self.goals.get(name) == s.status:
                continue
            self.goals[name] = s.status
            if s.status in (1, 2):
                self.ask.stopped = True
            elif s.status == 4:
                # One of several planners, or one of several attempts, was good enough.
                self.failed = None

    RULES = [
        # As it says itself that the goal was reached.
        (r"Link '(.+)' not found in model|link model (?:for link name )?(\S+?)(?: not found|$)", "link"),
        (r"getFrameTransform\(\) did not find a frame with name (.+?)\.?$", "frame"),
        (r"Cannot find planning configuration for group '(.+)'(?! using)", "group"),
        (r"Planning pipeline '?(\S+?)'? does not exist|Pipeline '(.+)' does not exist|Cannot retrieve planner because '(.+)' does not exist", "pipeline"),
        (r"Failed to send trajectory part \d+ of \d+ to controller (\S+)", "refused"),
        (r"Action client not connected to action server: (\S+?)/", "refused"),
        (r"No controller handle for controller '(.+)'", "refused"),
        (r"Controller handle (\S+) reports status ABORTED|Controller '(.+?)' failed with error", "aborted"),
        (r"Unable to identify any set of controllers that can actuate the specified joints: \[ ?(.*?) ?\]", "nobody"),
        (r"start point deviates from current robot state more than (\S+) at joint '(.+?)'", "moved"),
        (r"Controller is taking too long to execute trajectory", "slow"),
        (r"Didn't receive robot state \(joint angles\)", "joints"),
        (r"No acceleration limit was defined for joint ([^!\s]+)", "acceleration"),
        (r"Trajectory component '.+' is invalid after scene update", "changed"),
        (r"Computed Cartesian path with \d+ points \(followed ([\d.]+)% of requested", "line"),
        (r"Error encountered transforming waypoints to frame '(.+)'", "transform"),
    ]

    def on_log(self, m):
        mine = "move_group" in m.name.split(".")
        if not mine and "controller" not in m.name and not (self.args.all and "moveit" in m.name):
            return
        now = time.monotonic()
        self.log.append((now, m.level, m.name, m.msg))
        del self.log[:-400]
        if "Received request to compute Cartesian path" in m.msg:
            self.asked_line = now
        if "Received request" in m.msg or "Execution request received" in m.msg:
            if not self.ask.asking:
                self.said.clear()
        for rule, kind in self.RULES:
            found = re.search(rule, m.msg)
            if found and not (self.ask.asking and kind in ("link", "frame", "group", "pipeline", "acceleration", "joints")):
                self.todo.append((now, kind, [g for g in found.groups() if g]))

    def graph(self):
        """Controllers that tell how well they follow."""
        for name, kinds in self.node.get_topic_names_and_types():
            if name.endswith("/follow_joint_trajectory/_action/feedback") and name not in self.feedback:
                who = name.split("/follow_joint_trajectory")[0].split("/")[-1]
                self.feedback[name] = self.node.create_subscription(self.Feedback, name, lambda m, w=who: self.behind.__setitem__(w, m.feedback), 10)

    def model(self):
        """What move_group itself was given."""
        from rcl_interfaces.srv import GetParameters

        if self.why:
            return self.why
        servers = [n for n, kinds in self.node.get_service_names_and_types() if "rcl_interfaces/srv/GetParameters" in kinds and n.endswith("/move_group/get_parameters")]
        if not servers:
            return None
        client = self.node.create_client(GetParameters, next((s for s in servers if s.startswith("/" + self.prefix.lstrip("/"))), servers[0]))
        get = lambda names: self.ask.call(client, GetParameters.Request(names=names), 5.0)
        both = get(["robot_description", "robot_description_semantic"])
        if not both or not both.values or not both.values[0].string_value:
            return None
        urdf, srdf = (v.string_value for v in both.values)
        model = Model(urdf, srdf)
        joints = list(model.limits)
        names = [f"robot_description_planning.joint_limits.{j}.{what}" for j in joints for what in ("min_position", "max_position")]
        numbers = get(names) if names else None
        if numbers and len(numbers.values) == len(names):
            value = lambda v: v.double_value if v.type == 3 else None
            own = {j: (value(numbers.values[2 * k]), value(numbers.values[2 * k + 1])) for k, j in enumerate(joints)}
            model = Model(urdf, srdf, own)
        self.node.destroy_client(client)
        self.why = Why(model, self.ask, not self.args.no_plans)
        return self.why

    def tell(self, reason):
        from std_msgs.msg import String

        # Of these one thing at a time is enough.
        key = reason and (reason.kind if reason.kind in ("joints", "controller", "line", "changed", "goal_limit") else reason.what)
        if reason is None or key in self.said:
            return
        self.said.add(key)
        text, seconds = str(reason), time.monotonic() - self.began
        if self.args.json:
            print(json.dumps({"seconds": round(seconds, 1), "kind": reason.kind, "what": reason.what, "fixes": reason.fixes}), flush=True)
        else:
            lines = text.splitlines()
            print("\n".join([f"{seconds:7.1f} s  {lines[0]}"] + [" " * 11 + line for line in lines[1:]]), flush=True)
        self.says.publish(String(data=text))

    def turn(self):
        now = time.monotonic()
        if now > self.next_graph:
            self.next_graph = now + 2.0
            self.graph()
            self.model()
        if self.asked:
            request, self.asked = self.asked, None
            why = self.model()
            # MoveIt may do this, and call it a success.
            self.tell(why and why.beyond(request))
        if self.todo and now > self.todo[0][0] + 0.4:
            todo, self.todo = self.todo, []
            kinds = {}
            for _, kind, words in todo:
                kinds.setdefault(kind, words)
            for kind, words in kinds.items():
                self.tell(self.logged(kind, words, set(kinds)))
        if self.failed and now > self.last + QUIET:
            (request, code, stage, way, joints), self.failed = self.failed, None
            if not self.args.all and not any(t > self.last - 2.0 and "move_group" in name.split(".") and re.search(r"(?i)plann.*failed|failed.*plann", text)
                                             for t, _, name, text in self.log):
                return  # another program, which may be trying out many things
            why = self.model()
            if not why:
                return self.tell(Reason("unknown", f"MoveIt gave up at {stage}, and move_group does not say what robot it has."))
            if not request.start_state.joint_state.name and (self.came is None or time.monotonic() - self.came > 1.0):
                return self.tell(self.silent())
            found = why.look(request, joints, code, way)
            # What was tried in a hurry says little.
            for reason in [r for r in found if not (self.ask.stopped and r.kind in ("way", "time"))]:
                self.tell(reason)

    def words(self, most=3):
        """The last that was not good."""
        since = time.monotonic() - 6.0
        bad = [m for t, level, _, m in self.log if t > since and level >= 30 and "not yet known" not in m and "planning volume" not in m and "planner_id" not in m]
        return list(dict.fromkeys(bad))[-most:]

    def controllers(self):
        """State and joints of each, by name."""
        try:
            from controller_manager_msgs.srv import ListControllers
        except ImportError:
            return None
        for name, kinds in self.node.get_service_names_and_types():
            if "controller_manager_msgs/srv/ListControllers" in kinds:
                client = self.node.create_client(ListControllers, name)
                a = self.ask.call(client, ListControllers.Request())
                self.node.destroy_client(client)
                if a:
                    return {c.name: (c.state, {i.split("/")[0] for i in c.claimed_interfaces} or {i.split("/")[0] for i in c.required_command_interfaces}) for c in a.controller}
        return None

    def logged(self, kind, words, others):
        name = words[0] if words else ""
        why = self.model()
        model = why.model if why else None
        near = lambda all: next((f"it may be meant to be '{n}'" for n in difflib.get_close_matches(name, all, 1, 0.5)), f"there are: {listed(list(all), 8)}" if all else None)
        if kind == "link":
            return Reason("name", f"The robot has no link '{name}'. MoveIt leaves that part of the goal out, and may say that it is done without moving.",
                          near(model.links) if model else None)
        if kind == "frame":
            return Reason("frame", f"Nobody knows the frame '{name}': it is no link, no object and not on /tf. MoveIt takes the goal as if it were "
                          f"in '{model.root if model else 'the root of the robot'}', and may say that it is done.",
                          near(sorted({*model.links, *self.ask.frames()})) if model else None)
        if kind == "group":
            return Reason("name", f"There is no group '{name}' in the SRDF.", near(model.names)) if model and name not in model.names else None
        if kind == "pipeline":
            return Reason("name", f"move_group has no planning pipeline '{name}'.", "planning_pipelines of move_group lists those that it has")
        if kind in ("refused", "aborted"):
            return self.controller(name, kind)
        if kind == "nobody":
            joints = name.split()
            all = self.controllers() or {}
            fits = [n for n, (_, own) in all.items() if set(joints) <= own]
            return Reason("controller", f"No controller that MoveIt knows moves {listed(joints)}, so that it plans but cannot drive.",
                          f"ros2_control has {fits[0]} for that: name it in moveit_controllers.yaml" if fits else "add one to moveit_controllers.yaml and ros2_controllers.yaml",
                          "rr-arm YOUR_moveit_config --check compares these files")
        if kind == "moved":
            return Reason("moved", f"{words[1]} is more than {float(words[0]):g} from where the plan begins: the arm was moved after planning, or the joint "
                          "states are late.", "plan anew right before driving", "if the arm stood still: compare the clocks, or allow more in trajectory_execution.allowed_start_tolerance")
        if kind == "slow":
            return Reason("slow", "The controller took longer than MoveIt waits, and was stopped." + self.lagging(None),
                          "if the robot is slowed down on purpose, by its panel or by speed scaling, raise trajectory_execution.allowed_execution_duration_scaling",
                          "otherwise lower the velocity and acceleration of the plan")
        if kind == "joints":
            return self.silent()
        if kind == "acceleration":
            return Reason("acceleration", f"{name} has no acceleration limit, so that MoveIt plans no motion with it.",
                          f"in joint_limits.yaml: {name} with has_acceleration_limits: true and max_acceleration (rr-arm --check lists all)")
        if kind == "changed":
            pairs = [re.search(r"contact between '(.+?)' \(type '.+?'\) and '(.+?)'", m) for t, _, _, m in self.log if t > time.monotonic() - 6.0]
            pair = next((p for p in reversed(pairs) if p), None)
            hit = f": {pair[1]} and {pair[2]} would touch" if pair else ""
            return Reason("changed", f"MoveIt stopped the arm on its way, as something new is in it{hit}.",
                          "plan again from where it stands: with replan in the planning options MoveIt does so by itself")
        if kind == "line":
            return self.line(float(name))
        if kind == "transform":
            return Reason("frame", f"MoveIt cannot tell where the waypoints are in '{name}': the frame that they are given in is not connected to it on /tf.",
                          f"start robot_state_publisher, and publish '{name}' if the SRDF has a virtual joint to it")
        return None

    def silent(self):
        if self.came is None:
            there = self.node.count_publishers(self.prefix + "joint_states")
            what = "No joint states have come" + (": nobody publishes /joint_states." if not there else ", although somebody publishes them.")
        elif time.monotonic() - self.came > 1.0:
            what = f"No joint states for {time.monotonic() - self.came:.0f} s, so that MoveIt does not know where the arm is."
        else:
            late = self.node.get_clock().now().nanoseconds * 1e-9 - self.stamp
            if abs(late) > 0.5:
                return Reason("joints", f"The joint states are {abs(late):.1f} s {'old' if late > 0 else 'in the future'} by their stamps: MoveIt does not take them as the state of now.",
                              "set the clocks of both computers by the same time server, or use_sim_time everywhere")
            model = self.why.model if self.why else None
            missing = [j for j in model.limits if j not in self.joints] if model else []
            if not missing:
                return Reason("joints", "MoveIt waited in vain for joint states; they come again now.")
            what = f"The joint states do not have {listed(missing)}, so that MoveIt waits for them."
        return Reason("joints", what, "look at the driver, or at the joint_state_broadcaster: ros2 control list_controllers")

    def lagging(self, who):
        worst = None
        for name, f in self.behind.items():
            if who in (None, name):
                for j, e in zip(f.joint_names, f.error.positions):
                    if worst is None or abs(e) > abs(worst[1]):
                        worst = (j, e)
        return f" {worst[0]} was {abs(worst[1]):.2f} behind." if worst and abs(worst[1]) > 0.02 else ""

    def controller(self, name, kind):
        all = self.controllers()
        words = [m for m in self.words() if "controller" not in m.lower() or "toleran" in m.lower()]
        on_way = kind == "aborted"
        if all is None:
            return Reason("controller", f"The controller {name} {'gave up on the way' if on_way else 'did not take the motion'}." + self.lagging(name) + (f" The log says: {words[-1]}" if words else ""),
                          "there is no ros2_control to ask: look whether the driver runs")
        if name not in all:
            joints = [n for n, (_, own) in all.items() if own]
            return Reason("controller", f"MoveIt wants to drive with the controller {name}, and ros2_control has none of this name.",
                          f"load it, or name one of those in moveit_controllers.yaml: {listed(joints)}" if joints else "load it: ros2 run controller_manager spawner " + name)
        state = all[name][0]
        if state != "active":
            what = f"The controller {name} was switched off while the arm moved" if on_way else f"The controller {name} is switched off ({state}), so that the arm does not move"
            return Reason("controller", what + ".", f"switch it on: ros2 control set_controller_state {name} active")
        text = " ".join(m for t, _, _, m in self.log if t > time.monotonic() - 6.0)
        if on_way:
            tight = "TOLERANCE" in text.upper()
            what = f"The controller {name} gave up on the way" + (": the arm did not follow closely enough." if tight else ".") + self.lagging(name)
            return Reason("controller", what + (f" The log says: {words[-1]}" if words and not tight else ""),
                          "look whether the arm touches something or is slowed down" if tight else None,
                          "if not, lower the velocity and acceleration of the plan, or allow more in constraints of this controller" if tight else None)
        return Reason("controller", f"The controller {name} is on and did not take the motion." + (f" The log says: {words[-1]}" if words else ""))

    def line(self, share):
        """A straight path that ends before its end."""
        if share > 99.9:
            return None
        text = [m for t, _, _, m in self.log if t > time.monotonic() - 6.0]
        follow = next((m for m in map(lambda x: re.search(r"for link '(.+?)' using a step of ([\d.]+) m", x), reversed(text)) if m), None)
        why = self.model()
        what = f"The straight path ends after {share:.0f} % of its way"
        if not follow or not why:
            return Reason("line", what + ".")
        link, step, model = follow[1], max(float(follow[2]), 0.005), why.model
        why.until = time.monotonic() + why.most
        # The topic may be a little before the log.
        way = self.wayline[1] if self.wayline and self.wayline[0] > self.asked_line - 0.1 and len(self.wayline[1].points) else None
        states = [{**self.joints, **dict(zip(way.joint_names, p.positions))} for p in way.points] if way else [dict(self.joints)]
        last, moved = states[-1], set(way.joint_names) if way else None
        fits = [g for g, joints in model.groups.items() if joints and (moved <= set(joints) if moved else link in model.links and set(joints) & set(model.up(link)))]
        group = min(fits, key=lambda g: len(model.groups[g]), default=None)
        end = self.ask.fk(link, last)
        if not end or not group:
            return Reason("line", what + ".")
        before = next((b for b in (self.ask.fk(link, s) for s in reversed(states[:-1][-200:])) if b and length(add(end[0], b[0], -1.0)) > 0.3 * step), None)
        if before:
            on = add(end[0], before[0], -1.0)
            stop = self.stop(why, group, link, last, end, tuple(v / length(on) for v in on), step)
            return Reason("line", what + (f": {stop[0]}." if stop else ", for a reason that was not found."), *(stop[1:] if stop else []))
        # It did not get anywhere, and MoveIt does not publish where it was to go.
        shut = {}
        for name, on in (("+x", (1, 0, 0)), ("-x", (-1, 0, 0)), ("+y", (0, 1, 0)), ("-y", (0, -1, 0)), ("+z", (0, 0, 1)), ("-z", (0, 0, -1))):
            stop = self.stop(why, group, link, last, end, on, step)
            if stop:
                shut.setdefault(stop[0], []).append(name)
        if not shut:
            return Reason("line", what + ". From where it stands the arm could go a little in all directions, so look at the first waypoint: its orientation, and its frame.")
        said = "; ".join(f"along {', '.join(names)} {reason}" for reason, names in shut.items())
        return Reason("line", f"{what}. From where it stands, {link} cannot go straight everywhere: {said} (axes of {model.root}).", "begin with the arm in another posture, or go there with a plan")

    def stop(self, why, group, link, last, end, on, step):
        """What ends a straight way in this direction, and what helps; None if nothing does."""
        model = why.model
        for k in (1, 2, 3):
            seed = self.ask.ik(group, link, "", add(end[0], on, k * step), end[1], last)
            if not isinstance(seed, dict):
                at = [j for j in model.groups[group] if j in model.limits and min(last[j] - model.limits[j][0], model.limits[j][1] - last[j]) < 0.05]
                if at:
                    return f"{listed(at)} {'is' if len(at) == 1 else 'are'} at the limit there", "begin with the arm in another posture, or go there with a plan"
                return f"{link} cannot reach any further in that direction with this orientation", "a goal nearer to the arm, or another orientation"
            far = max(model.groups[group], key=lambda j: abs(seed.get(j, last[j]) - last[j]))
            if abs(seed.get(far, last[far]) - last[far]) > 0.5:
                return f"the arm would have to turn {far} by {model.value(far, abs(seed[far] - last[far]))} at once there", "begin with the arm in another posture, or go there with a plan"
            touching = self.ask.contacts(group, {**last, **seed})
            if touching:
                return (f"{k * step * 100:.1f} cm further there is contact, {why.pairs([touching])}", *why.allow([touching]), "or go round it with a plan instead of a straight line")
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--namespace", default="", help="that move_group is in, if it is in one")
    parser.add_argument("--no-plans", action="store_true", help="only ask for postures and contacts, and for no plans")
    parser.add_argument("--all", action="store_true", help="also explain what other programs than move_group could not plan")
    parser.add_argument("--json", action="store_true", help="a line of JSON for each thing")
    args, ros = parser.parse_known_args()
    import signal

    try:
        import rclpy
        from moveit_msgs.msg import PipelineState  # noqa: F401
        from rclpy.signals import SignalHandlerOptions
    except ImportError as e:
        print(f"{e}: source ROS 2 first, such as `source /opt/ros/jazzy/setup.bash`", file=sys.stderr)
        return 2
    rclpy.init(args=[sys.argv[0], *ros], signal_handler_options=SignalHandlerOptions.NO)
    stopped = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.append(True))
    node = rclpy.create_node("why_failed")
    ears = Ears(node, args)
    while not stopped:
        rclpy.spin_once(node, timeout_sec=0.05)
        ears.turn()
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
