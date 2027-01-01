#!/usr/bin/env python3
"""Lets Nav2, MoveIt or anything else with ROS 2 actions and services do several steps one after
the other, and goes on by itself if one of them fails or its result does not last.

    source /opt/ros/jazzy/setup.bash
    python3 routine.py errand.yaml           # does it, once Nav2 is running
    python3 routine.py errand.yaml --check   # only looks over the file, without ROS
    python3 routine.py errand.yaml --look-ahead   # asks Nav2 for all ways before it begins

Nothing has to be built: this one file, rclpy and PyYAML are all it takes. In the file are
facts, with how to tell whether they are true, and steps, with which of them each needs and
gives. What to do after a failure is not written down, it follows from that:

    facts:
      loaded: {topic: /load, field: data, is: true}
    steps:
      - name: go to the shelf
        do: {go_to: [6.0, 2.0, 0.0]}             # x, y and heading on the map, by Nav2
        or: [{name: go to the other shelf, go_to: [6.0, 5.0, 0.0]}]
      - name: take the box
        do: {service: /take, type: std_srvs/srv/Trigger}
        gives: loaded
      - name: bring it
        do: {go_to: [1.0, 2.0, 0.0]}
        keeps: loaded

- A step that fails, takes longer than `within` or is done without what it `gives` is done in
  the next of its ways (`or`), and through all of them as often as `rounds` says.
- If something that a step `needs` when it begins, or `keeps` all the time, is not true, it
  goes back to the step that gives it, and on from there.
- After all ways have failed it goes back to the step that gave what this one needs, and does
  that in its next way: if one shelf is empty, it goes to the other.
- If it still fails after all ways of that one, it goes back further, to what that one needs:
  what the hand cannot reach in any way is reached for from another place.
- After so many new `tries`, 5 if not given, it gives up and says what it tried and why.

A step does one of these:

    go_to: [x, y, heading]                       # NavigateToPose of Nav2, in `frame`, or map
    move_arm: NAME                               # by MoveIt, to a named state of the SRDF,
    move_arm: {JOINT: VALUE, ...}                # to these joint values,
    move_arm: [x, y, z, roll, pitch, yaw]        # or the tip to here, in `frame`, or the arm's base
    action: NAME, type: PACKAGE/action/NAME, goal: {...}
    service: NAME, type: PACKAGE/srv/NAME, request: {...}
    say: TOPIC, type: PACKAGE/msg/NAME, message: {...}
    wait: SECONDS

A service has failed if its answer has a `success` that is false. A GripperCommand that stalls
is done, since that is how a gripper closes on something; let a fact tell whether it did.

`frame` can be anything that /tf has, such as what the camera finds; it is looked up when the step
begins, so a box that has been moved is found where it is, by wheels and by hand. With
`straight: true` the tip goes to a pose in a line. What holds for the whole arm can be said once, beside `steps`. All of it can be
left out if the SRDF has one arm, and each move_arm can have a group, link and speed of its own:

    arm:
      group: panda_arm
      link: panda_link8                          # which one goes to the poses, or the tip
      speed: 0.3                                 # of its limits, or 0.1
      holds:                                     # what MoveIt is told to be in the hand,
        box: {while: holding}                    # as long as this fact is true

`touch: [LINK, ...]` with an object names the links that may touch it, if the SRDF does not list
those of the hand, and `link` the one that it hangs on. The object itself is told to MoveIt by who
sees it. A fact is one of these:

    topic: NAME, field: a.b.c, and one of is: VALUE, above: NUMBER, below: NUMBER
        (and newer_than: SECONDS, or a sensor that has died is still believed)
    near: [x, y], within: METRES                 # where /tf says that the robot is; or [[x, y], ...]
        (with `robot` and `frame` for something else than base_link and map, and [x, y, z] in 3D)

With --look-ahead, which needs round_check.py beside this file, a `go_to` on the map that cannot be
reached is not tried: that step goes straight on to its next way, or to what its failure means.

What goes on is printed and said on /routine/status. Exit code: 0 if all is done, 1 if it gave
up, 2 if it could not begin. The rules are those of `rust_robotics_core::routine`.
"""

import argparse
import difflib
import json
import math
import sys

BUSY, DONE, GAVE_UP = "busy", "done", "gave up"


class Step:
    def __init__(self, name, ways=None, needs=(), keeps=(), gives=(), rounds=1, within=math.inf, unless_so=False):
        self.name, self.ways = name, ways or [name]
        self.needs, self.keeps, self.gives = list(needs), list(keeps), list(gives)
        self.rounds, self.within, self.unless_so = max(rounds, 1), within, unless_so


class Attempt:
    """What is to be done now: a step, by its number, in which of its ways."""

    def __init__(self, step, way, name, begins, before, after):
        self.step, self.way, self.name = step, way, name
        self.begins, self.before, self.after = begins, before, after


class Setback:
    def __init__(self, time, step, way, why, then):
        self.time, self.step, self.way, self.why, self.then = time, step, way, why, then

    def __str__(self):
        way = "" if self.way == self.step else f" ({self.way})"
        then = f"went on with: {self.then}" if self.then is not None else "gave up"
        return f"{self.time:.1f} s, {self.step}{way}: {self.why}; {then}"


class Routine:
    """The same as in crates/rust_robotics_core/src/routine.rs, which says more about it. Both
    are held against the cases in crates/rust_robotics_core/tests/routine_cases.json.

    A performer has `is_true(fact)`, `go_on(attempt)`, which gives BUSY, DONE or why it failed
    as ("failed", why), `stop(attempt)` and `describe(fact)`."""

    def __init__(self, steps, tries=5):
        self.steps, self.tries = steps, tries
        self.at = self.failures = self.failed = 0
        self.first = [0] * len(steps)
        self.since, self.anew = None, False
        self.begun, self.sent = [0] * len(steps), [0] * len(steps)
        self.setbacks, self.outcome = [], BUSY

    def go_on(self, performer, time):
        if self.outcome != BUSY:
            return self.outcome
        while self.since is None and self.at < len(self.steps):
            step = self.steps[self.at]
            if self.anew or not step.unless_so or not all(performer.is_true(f) for f in step.gives):
                break
            self._begin(self.at + 1, False)
        if self.at == len(self.steps):
            self.outcome = DONE
            return self.outcome
        step, begins = self.steps[self.at], self.since is None
        missing = self._missing((step.needs if begins else []) + step.keeps, performer)
        if missing is not None:
            if not begins:
                performer.stop(self.attempt(False))
            why, to = performer.describe(missing), self._giver(self.at, missing)
            if begins and self.anew and to is not None:
                # Still on the way back, so this is not another failure.
                self._begin(to, True)
                self._say_then()
                return self.outcome
            return self._set_back(time, why, to)
        if begins:
            self.since = time
        elif time - self.since > step.within:
            performer.stop(self.attempt(False))
            return self._try_anew(performer, time, f"not done after {step.within:g} s")
        progress = performer.go_on(self.attempt(begins))
        if begins:
            self.begun[self.at] += 1
        if progress == DONE:
            missing = self._missing(step.gives, performer)
            if missing is not None:
                return self._try_anew(performer, time, performer.describe(missing))
            self.sent[self.at] = 0
            self._begin(self.at + 1, False)
            if self.at == len(self.steps):
                self.outcome = DONE
        elif progress != BUSY:
            return self._try_anew(performer, time, progress[1])
        return self.outcome

    def attempt(self, begins):
        step = self.steps[self.at]
        way = self._way()
        after = self.setbacks[-1].why if self.setbacks and self.at <= self.failed else None
        return Attempt(self.at, way, step.ways[way], begins, self.begun[self.at] - (not begins), after)

    def why(self):
        if self.outcome != GAVE_UP:
            return None
        said = f"{self.setbacks[-1].step}: {self.setbacks[-1].why}"
        if len(self.setbacks) > 1:
            said += f", after {len(self.setbacks) - 1} more tries:"
            said += "".join(f"\n  - {s}" for s in self.setbacks)
        return said

    @staticmethod
    def _missing(facts, performer):
        return next((f for f in facts if not performer.is_true(f)), None)

    def _begin(self, at, anew):
        self.first[self.at] = self._way()
        self.at, self.failures, self.since, self.anew = at, 0, None, anew

    def _way(self):
        return (self.first[self.at] + self.failures) % len(self.steps[self.at].ways)

    def _giver(self, at, fact):
        return next((k for k in reversed(range(at)) if fact in self.steps[k].gives), None)

    def _source(self, at):
        facts = self.steps[at].needs + self.steps[at].keeps
        return max([g for g in (self._giver(at, f) for f in facts) if g is not None], default=None)

    def _back_from(self, at):
        to = self._source(at)
        self.first[at] += 1
        while True:
            self.first[to] += 1
            self.sent[at] += 1
            further = self._source(to)
            if further is None or self.sent[at] < max(len(self.steps[to].ways), 2):
                return to
            self.sent[at] = 0
            at, to = to, further

    def _try_anew(self, performer, time, why):
        step = self.steps[self.at]
        facts = step.needs + step.keeps
        missing = self._missing(facts, performer)
        if missing is not None:
            said = performer.describe(missing)
            why = why if said == why else f"{why}; {said}"
            return self._set_back(time, why, self._giver(self.at, missing))
        at, first, failures = self.at, self.first[self.at], self.failures + 1
        if failures < len(step.ways) * step.rounds:
            outcome = self._set_back(time, why, at)
            self.first[at], self.failures = first, failures
            self._say_then()
            return outcome
        outcome = self._set_back(time, why, self._source(at))
        if outcome == BUSY:
            self.at = self._back_from(at)
            self._say_then()
        return outcome

    def _set_back(self, time, why, to):
        if len(self.setbacks) >= self.tries:
            to = None
        step = self.steps[self.at]
        self.failed = self.at
        self.setbacks.append(Setback(time, step.name, step.ways[self._way()], why, None))
        if to is None:
            self.outcome = GAVE_UP
        else:
            self._begin(to, True)
            self._say_then()
        return self.outcome

    def _say_then(self):
        if self.setbacks and self.outcome == BUSY:
            self.setbacks[-1].then = self.steps[self.at].ways[self._way()]


class Wrong(Exception):
    """All that is wrong with a file."""


# What each may have: which of these it has to have, and which it can.
WAYS = {
    "go_to": ({}, {"frame": str}),
    "move_arm": ({}, {"frame": str, "group": str, "link": str, "speed": float, "straight": bool}),
    "action": ({"type": str}, {"goal": dict}),
    "service": ({"type": str}, {"request": dict}),
    "say": ({"type": str}, {"message": dict}),
    "wait": ({}, {}),
}
FACTS = {
    "topic": ({"field": str}, {"type": str, "is": None, "above": float, "below": float, "newer_than": float}),
    "near": ({"within": float}, {"frame": str, "robot": str}),
}
STEP = {"name": str, "do": dict, "or": list, "needs": None, "keeps": None, "gives": None, "rounds": int,
        "within": float, "unless_so": bool}
ARM = {"group": str, "link": str, "speed": float, "holds": dict}
HELD = {"while": str, "link": str, "touch": list}
KINDS = {str: "text", dict: "a mapping {...}", list: "a list [...]", int: "a whole number", float: "a number",
         bool: "true or false"}


def fits(value, kind):
    if kind is None:
        return True
    if kind is float:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    return isinstance(value, kind) and not (kind is int and isinstance(value, bool))


def look_over(data):
    """The steps, the facts, the number of tries and the arm in a file, or `Wrong` with all that is."""
    wrong = []

    def names(where, found, known):
        for name in found:
            if name not in known:
                near = difflib.get_close_matches(str(name), known, 1)
                wrong.append(f"{where}: there is no '{name}'" + (f", did you mean '{near[0]}'?" if near else
                                                                 f"; there is {', '.join(known)}"))

    def take(where, found, known):
        """Whether what is there is of the right kind."""
        good = True
        for name, kind in known.items():
            if name in found and not fits(found[name], kind):
                wrong.append(f"{where}: '{name}' has to be {KINDS[kind]}, not {found[name]!r}")
                good = False
        return good

    def numbers(where, name, value, count, what):
        if not (isinstance(value, list) and len(value) == count and all(fits(v, float) for v in value)):
            wrong.append(f"{where}: '{name}' has to be {what}, not {value!r}")

    def speed(where, found):
        if fits(found.get("speed", 1), float) and not 0 < found.get("speed", 1) <= 1:
            wrong.append(f"{where}: 'speed' has to be more than 0 and at most 1, not {found['speed']!r}")

    def one_of(where, found, kinds, more=()):
        kind = [k for k in kinds if k in found]
        if len(kind) != 1:
            names(where, found, [*kinds, *more])
            wrong.append(f"{where}: has to have one of {', '.join(kinds)}, and has {' and '.join(kind) or 'none'}")
            return None
        kind = kind[0]
        must, can = kinds[kind]
        names(where, found, [kind, *must, *can, *more])
        take(where, found, {**must, **can})
        for name in must:
            if name not in found:
                wrong.append(f"{where}: '{name}' is missing")
        if kind not in ("go_to", "move_arm", "near", "wait"):
            take(where, found, {kind: str})
        return kind

    if not isinstance(data, dict):
        raise Wrong("there are no steps in it")
    names("the file", data, ["facts", "steps", "tries", "arm"])
    take("the file", data, {"facts": dict, "steps": list, "tries": int, "arm": dict})
    if isinstance(data.get("tries"), int) and data["tries"] < 0:
        wrong.append("the file: 'tries' has to be 0 or more")
    facts = {str(k): v for k, v in data["facts"].items()} if isinstance(data.get("facts"), dict) else {}
    for name, fact in facts.items():
        where = f"fact '{name}'"
        if not isinstance(fact, dict):
            wrong.append(f"{where}: has to be {KINDS[dict]}")
            continue
        kind = one_of(where, fact, FACTS)
        if kind == "near":
            places = fact["near"]
            for place in places if isinstance(places, list) and places and isinstance(places[0], list) else [places]:
                if not (isinstance(place, list) and len(place) == 3 and all(fits(v, float) for v in place)):
                    numbers(where, "near", place, 2, "[x, y] or [x, y, z], or several of them in a list")
        elif kind == "topic" and sum(k in fact for k in ("is", "above", "below")) != 1:
            wrong.append(f"{where}: has to have one of is, above and below")

    def known_fact(where, what, fact):
        if fact in facts:
            return True
        near = difflib.get_close_matches(fact, list(facts), 1)
        wrong.append(f"{where}: {what} '{fact}', which is not one of the facts"
                     + (f", did you mean '{near[0]}'?" if near else ""))
        return False

    arm = data["arm"] if isinstance(data.get("arm"), dict) else {}
    names("arm", arm, list(ARM))
    take("arm", arm, ARM)
    speed("arm", arm)
    for name, held in (arm["holds"].items() if isinstance(arm.get("holds"), dict) else ()):
        where = f"arm, holds '{name}'"
        if not isinstance(held, dict):
            wrong.append(f"{where}: has to be {KINDS[dict]}")
            continue
        names(where, held, list(HELD))
        if take(where, held, HELD) and "while" in held:
            known_fact(where, "while", held["while"])
        elif "while" not in held:
            wrong.append(f"{where}: 'while' is missing")

    steps = []
    listed = data.get("steps") if isinstance(data.get("steps"), list) else []
    if not listed:
        wrong.append("the file: there are no steps in it")
    given = set()
    for k, step in enumerate(listed):
        where = f"step {k + 1}"
        if not isinstance(step, dict):
            wrong.append(f"{where}: has to be {KINDS[dict]}")
            continue
        if isinstance(step.get("name"), str):
            where += f" '{step['name']}'"
            if any(s.name == step["name"] for s in steps):
                wrong.append(f"{where}: another step is called the same")
        else:
            wrong.append(f"{where}: has no name")
        names(where, step, list(STEP))
        good = take(where, step, STEP)
        ways, called = [], []
        if "do" not in step:
            wrong.append(f"{where}: 'do' is missing")
        elif good:
            for n, way in enumerate([step["do"], *step.get("or", [])]):
                there = where if n == 0 else f"{where}, 'or' number {n}"
                if not isinstance(way, dict):
                    wrong.append(f"{there}: has to be {KINDS[dict]}")
                    continue
                kind = one_of(there, way, WAYS, ["name"])
                if kind == "go_to":
                    numbers(there, "go_to", way["go_to"], 3, "[x, y, heading]")
                if kind == "move_arm":
                    to = way["move_arm"]
                    if isinstance(to, list):
                        numbers(there, "move_arm", to, 6, "[x, y, z, roll, pitch, yaw]")
                    elif isinstance(to, dict):
                        for joint, value in to.items():
                            if not fits(value, float):
                                wrong.append(f"{there}: '{joint}' has to be a number, not {value!r}")
                    elif not isinstance(to, str):
                        wrong.append(f"{there}: 'move_arm' has to be a named state, {{JOINT: VALUE}} or "
                                     f"[x, y, z, roll, pitch, yaw], not {to!r}")
                    if not isinstance(to, list) and (way.get("straight") or "frame" in way):
                        wrong.append(f"{there}: 'straight' and 'frame' are for [x, y, z, roll, pitch, yaw] only")
                    speed(there, way)
                if kind == "wait" and not (fits(way["wait"], float) and way["wait"] >= 0):
                    wrong.append(f"{there}: 'wait' has to be a number of seconds, not {way['wait']!r}")
                ways.append(way)
                called.append(str(way.get("name", step.get("name") if n == 0 else f"way {n + 1}")))
        of = {}
        for what in ("needs", "keeps", "gives"):
            value = step.get(what, [])
            of[what] = [str(v) for v in (value if isinstance(value, list) else [value])]
            for fact in of[what]:
                if known_fact(where, what, fact) and what != "gives" and fact not in given:
                    print(f"note: {where} {what} '{fact}', which no step before gives: "
                          "if it is not true, there is nothing to go back to", file=sys.stderr)
        given.update(map(str, of["gives"]))
        if step.get("unless_so") is True and not of["gives"]:
            wrong.append(f"{where}: 'unless_so' leaves it out if what it gives is true, but it gives nothing")
        if good:
            if step.get("rounds", 1) < 1 or step.get("within", 1) <= 0:
                wrong.append(f"{where}: 'rounds' and 'within' have to be more than 0")
            made = Step(str(step.get("name")), called, **of, rounds=step.get("rounds", 1),
                        within=step.get("within", math.inf), unless_so=step.get("unless_so", False))
            made.does = ways
            steps.append(made)
    if wrong:
        raise Wrong("\n".join(wrong))
    return steps, facts, data.get("tries", 5), arm


def field_of(message, path):
    """`a.b[0].c` of a message."""
    for part in path.replace("[", ".").replace("]", "").split("."):
        message = message[int(part)] if part.lstrip("-").isdigit() else getattr(message, part)
    return message


def fill(message, values, where):
    from rosidl_runtime_py import set_message_fields

    try:
        set_message_fields(message, values)
    except Exception as e:  # each kind of mistake has its own
        raise Wrong(f"{where}: {e}") from None
    return message


def reason(result):
    """What an action says about its failure. Nav2 passes on numbers whose names are with its other actions,
    MoveIt has a message of its own for them."""
    code = getattr(result, "error_code", 0)
    text = getattr(result, "error_msg", "") or getattr(result, "error_string", "")
    kinds = [type(result)]
    if hasattr(code, "val"):
        kinds, text, code = [type(code)], text or getattr(code, "message", ""), code.val
    elif type(result).__module__.startswith("nav2_msgs"):
        from nav2_msgs import action

        kinds += [getattr(action, n).Result for n in dir(action) if hasattr(getattr(action, n), "Result")]
    if not code:
        return text
    for kind in kinds:
        for name in dir(type(kind)):
            if name.isupper() and getattr(kind, name) == code:
                return ": ".join(filter(None, [name.lower().replace("_", " "), text]))
    return f"error {code}" + (f": {text}" if text else "")


class Doer:
    """Does the steps and tells about the facts, with ROS."""

    PATIENCE = 10.0  # for a server to be there and to take a goal: Nav2 turns all down until it is active [s]
    AGAIN = 0.5  # until it asks once more [s]
    SETTLE = 1.0  # for what a step gives to be heard, after it is done [s]

    def __init__(self, node, steps, facts, arm=None):
        from rclpy.action import ActionClient
        from rosidl_runtime_py.utilities import get_action, get_message, get_service

        self.node, self.steps, self.facts = node, steps, facts
        self.heard, self.listens, self.buffer = {}, {}, None
        self.does, self.sent, self.goal, self.got, self.ended = [], None, None, None, None
        self.work = self.arm = None
        # Ways that drive to where nothing leads, by their id, and why.
        self.shut = {}

        def of_type(get, name, where):
            try:
                return get(name)
            except Exception as e:
                raise Wrong(f"{where}: no type '{name}' here, is its package built and sourced? ({e})") from None

        for name, fact in facts.items():
            if "near" in fact:
                self._hear_places()
            if "type" in fact:
                self._listen(fact["topic"], of_type(get_message, fact["type"], f"fact '{name}'"))
        for step in steps:
            made = []
            for way in step.does:
                where = f"step '{step.name}'"
                if "move_arm" in way:
                    if self.arm is None:
                        self.arm = Arm(self, arm or {})
                    self.arm.ways.append((where, way))
                    if "frame" in way:
                        self._hear_places()
                    made.append(("move_arm", None, way))
                elif "go_to" in way:
                    from nav2_msgs.action import NavigateToPose

                    if way.get("frame", "map") != "map":
                        self._hear_places()
                    made.append(("go_to", self._client(ActionClient, NavigateToPose, "navigate_to_pose"), way))
                elif "action" in way:
                    kind = of_type(get_action, way["type"], where)
                    goal = fill(kind.Goal(), way.get("goal", {}), where)
                    made.append(("action", self._client(ActionClient, kind, way["action"]), goal))
                elif "service" in way:
                    kind = of_type(get_service, way["type"], where)
                    request = fill(kind.Request(), way.get("request", {}), where)
                    made.append(("service", node.create_client(kind, way["service"]), request))
                elif "say" in way:
                    kind = of_type(get_message, way["type"], where)
                    message = fill(kind(), way.get("message", {}), where)
                    made.append(("say", node.create_publisher(kind, way["say"], 10), message))
                else:
                    made.append(("wait", None, way["wait"]))
            self.does.append(made)

    def _hear_places(self):
        if self.buffer is None:
            from tf2_ros import Buffer, TransformListener

            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self.node)

    def _client(self, make, kind, name):
        self.clients = getattr(self, "clients", {})
        if name not in self.clients:
            self.clients[name] = make(self.node, kind, name)
        return self.clients[name]

    def _listen(self, topic, kind):
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        if topic in self.listens:
            return
        # It hears those that do not repeat themselves too, and those that may lose something.
        infos = self.node.get_publishers_info_by_topic(topic)
        sure = infos and all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE for i in infos)
        kept = infos and all(i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for i in infos)
        qos = QoSProfile(depth=1,
                         reliability=ReliabilityPolicy.RELIABLE if sure else ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL if kept else DurabilityPolicy.VOLATILE)

        def hear(message):
            self.heard[topic] = (message, self.now())

        self.listens[topic] = self.node.create_subscription(kind, topic, hear, qos)

    def find_topics(self):
        """Listens to those topics that somebody says something on. Whether that is all of them."""
        from rosidl_runtime_py.utilities import get_message

        wanted = {f["topic"]: n for n, f in self.facts.items() if "topic" in f and f["topic"] not in self.listens}
        for topic, name in wanted.items():
            infos = self.node.get_publishers_info_by_topic(topic)
            if infos:
                try:
                    self._listen(topic, get_message(infos[0].topic_type))
                except Exception as e:
                    raise Wrong(f"fact '{name}': no type '{infos[0].topic_type}' here ({e})") from None
        topics = {f["topic"] for f in self.facts.values() if "topic" in f}
        return topics <= set(self.heard)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _value(self, name):
        """What it knows about a fact: whether it is true, and what to say if not."""
        fact = self.facts[name]
        if "near" in fact:
            from rclpy.time import Time

            frame, robot = fact.get("frame", "map"), fact.get("robot", "base_link")
            try:
                p = self.buffer.lookup_transform(frame, robot, Time()).transform.translation
            except Exception as e:
                return False, f"it is not known where the robot is ({e})"
            places = fact["near"] if isinstance(fact["near"][0], list) else [fact["near"]]
            away = min(math.dist((p.x, p.y, p.z)[:len(place)], place) for place in places)
            return away <= fact["within"], f"{'the robot' if robot == 'base_link' else robot} is {away:.2f} m away"
        topic, field = fact["topic"], fact["field"]
        if topic not in self.heard:
            return False, f"nothing was heard on {topic}"
        message, when = self.heard[topic]
        age = self.now() - when
        if age > fact.get("newer_than", math.inf):
            return False, f"nothing was heard on {topic} for {age:.1f} s"
        try:
            value = field_of(message, field)
        except (AttributeError, IndexError, TypeError, ValueError):
            return False, f"there is no '{field}' in what is said on {topic}"
        said = f"{field} of {topic} is {value}"
        if "is" in fact:
            return value == fact["is"], said
        try:
            return (value > fact["above"] if "above" in fact else value < fact["below"]), said
        except TypeError:
            return False, f"{said}, which is no number"

    def is_true(self, fact):
        return bool(self._value(fact)[0])

    def describe(self, fact):
        return f"not {fact}, {self._value(fact)[1]}"

    def go_on(self, attempt):
        """A gripper is closed a moment before its sensor says that it holds something."""
        if attempt.begins:
            self.ended = None
        if self.ended is None:
            progress = self._go_on(attempt)
            if progress != DONE:
                return progress
            self.ended = self.now()
        so = all(map(self.is_true, self.steps[attempt.step].gives))
        return DONE if so or self.now() - self.ended > self.SETTLE else BUSY

    def _go_on(self, attempt):
        if attempt.begins:
            self.sent = self.goal = self.got = None
            self.work = self._work(*self.does[attempt.step][attempt.way])
        try:
            next(self.work)
            return BUSY
        except StopIteration as end:
            return end.value

    def _work(self, kind, client, what):
        """One way of a step; it goes on each time that it is asked to, and returns how it ended."""
        if kind == "wait":
            since = self.now()
            while self.now() - since < what:
                yield
        elif kind == "say":
            client.publish(what)
        elif kind == "move_arm":
            return (yield from self.arm.move(what))
        elif kind == "go_to":
            from nav2_msgs.action import NavigateToPose

            if id(what) in self.shut:
                return "failed", self.shut[id(what)]
            x, y, yaw = map(float, what["go_to"])
            frame, (x, y, _), (a, b, c, d) = self.seen_from("map", what.get("frame", "map"), (x, y, 0.0),
                                                            of_rpy(0.0, 0.0, yaw))
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = frame
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            # Level, whatever the frame is like.
            half = 0.5 * math.atan2(2.0 * (d * c + a * b), 1.0 - 2.0 * (b * b + c * c))
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(half), math.cos(half)
            return (yield from self.act(client, goal))[0]
        elif kind == "action":
            return (yield from self.act(client, what))[0]
        else:
            answer, why = yield from self.call(client, what)
            if why:
                return "failed", why
            if getattr(answer, "success", True) is False:
                more = getattr(answer, "message", "")
                return "failed", f"{client.srv_name} said no" + (f": {more}" if more else "")
        return DONE

    def look_ahead(self, spin):
        """Asks Nav2 whether it can get to each place on the map. Gives the names of those to which it
        cannot, and why."""
        try:
            from round_check import CannotAsk, Round
        except ImportError as e:
            raise Wrong(f"--look-ahead needs round_check.py beside routine.py ({e})") from None
        drives = [(step.ways[k], what) for step, made in zip(self.steps, self.does)
                  for k, (kind, _, what) in enumerate(made)
                  if kind == "go_to" and what.get("frame", "map") == "map"]
        if not drives:
            return []
        try:
            found = Round(self.node, spin).look([what["go_to"] for _, what in drives], in_turn=False)
        except CannotAsk as e:
            return [("Nav2", f"was not asked for the ways: {e}")]
        for (_, what), f in zip(drives, found):
            if not f.worth_a_try:
                self.shut[id(what)] = str(f)
        return [(name, str(f)) for (name, _), f in zip(drives, found) if not f.reached]

    def seen_from(self, base, frame, at, turn):
        """A place and a turn in `frame`, as they are now in `base`; or as they were, if /tf does not know."""
        from rclpy.time import Time

        if frame == base:
            return base, at, turn
        try:
            found = self.buffer.lookup_transform(base, frame, Time()).transform
        except Exception:
            return frame, at, turn
        p, o = found.translation, found.rotation
        o = (o.x, o.y, o.z, o.w)
        return base, tuple(a + b for a, b in zip((p.x, p.y, p.z), rotate(o, at))), times(o, turn)

    def _there(self, ready):
        since = self.now()
        while not ready():
            if self.now() - since > self.PATIENCE:
                return False
            yield
        return True

    def call(self, client, request):
        """The answer of a service, or None and why there is none."""
        if not (yield from self._there(client.service_is_ready)):
            return None, f"there is no service {client.srv_name}"
        self.sent = client.call_async(request)
        while not self.sent.done():
            yield
        return self.sent.result(), None

    def act(self, client, goal):
        """How an action ended, and its result."""
        from action_msgs.msg import GoalStatus

        name = client._action_name
        if not (yield from self._there(client.server_is_ready)):
            return ("failed", f"there is no action {name}"), None
        since = self.now()
        while True:
            if hasattr(goal, "pose") and hasattr(goal.pose, "header"):
                goal.pose.header.stamp = self.node.get_clock().now().to_msg()
            self.sent = client.send_goal_async(goal)
            while not self.sent.done():
                yield
            handle = self.sent.result()
            if handle.accepted:
                break
            if self.now() - since > self.PATIENCE:
                return ("failed", f"{name} did not take the goal"), None
            self.sent, again = None, self.now() + self.AGAIN
            while self.now() < again:
                yield
        self.goal, self.got = handle, handle.get_result_async()
        while not self.got.done():
            yield
        ended = self.got.result()
        # A gripper that closes on something does not get to where it was told to.
        if ended.status == GoalStatus.STATUS_SUCCEEDED or getattr(ended.result, "stalled", False):
            return DONE, ended.result
        how = "was cancelled" if ended.status == GoalStatus.STATUS_CANCELED else "gave up"
        why = reason(ended.result)
        return ("failed", f"{name} {how}" + (f": {why}" if why else "")), ended.result

    def stop(self, _attempt=None):
        """Nothing that it began goes on."""
        if self.goal is not None:
            if self.got is not None and not self.got.done():
                self.goal.cancel_goal_async()
        elif self.sent is not None and hasattr(self.sent, "add_done_callback"):
            # Not taken yet, so as soon as it is.
            def cancel(sent):
                goal = sent.result()
                if hasattr(goal, "cancel_goal_async") and goal.accepted:
                    goal.cancel_goal_async()

            self.sent.add_done_callback(cancel)
        self.sent = self.goal = self.got = self.work = None


class Arm:
    """Moves an arm with the move_group of MoveIt."""

    STEP = 0.005  # between two points of a straight way [m]
    JUMP = 0.5  # of a joint between two of them; more is another posture [rad]

    def __init__(self, doer, says):
        from moveit_msgs.action import ExecuteTrajectory, MoveGroup
        from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
        from rcl_interfaces.srv import GetParameters
        from rclpy.action import ActionClient

        self.doer, self.says, self.ways, self.told = doer, says, [], {}
        self.groups = None
        node = doer.node
        self.ask = node.create_client(GetParameters, "move_group/get_parameters")
        self.scene = node.create_client(ApplyPlanningScene, "apply_planning_scene")
        self.straight = node.create_client(GetCartesianPath, "compute_cartesian_path")
        self.plan = ActionClient(node, MoveGroup, "move_action")
        self.follow = ActionClient(node, ExecuteTrajectory, "execute_trajectory")

    def learn(self):
        """Reads the SRDF that MoveIt has, and looks whether the file goes with it. Why it could not, or None."""
        from rcl_interfaces.srv import GetParameters
        from xml.etree import ElementTree

        if self.groups is not None:
            return None
        answer, why = yield from self.doer.call(self.ask, GetParameters.Request(names=["robot_description_semantic"]))
        if why:
            return "MoveIt is not running, " + why
        try:
            srdf = ElementTree.fromstring(answer.values[0].string_value)
        except (IndexError, ElementTree.ParseError):
            return "move_group has no SRDF"
        groups = {}
        for group in srdf.findall("group"):
            chain = group.find("chain")
            groups[group.get("name")] = {
                "base": chain.get("base_link") if chain is not None else None,
                "tip": chain.get("tip_link") if chain is not None else None,
                "links": [link.get("name") for link in group.findall("link")], "states": {}, "touch": []}
        for state in srdf.findall("group_state"):
            groups.get(state.get("group"), {"states": {}})["states"][state.get("name")] = {
                j.get("name"): float(j.get("value").split()[0]) for j in state.findall("joint")}
        for hand in srdf.findall("end_effector"):
            if hand.get("parent_group") in groups and hand.get("group") in groups:
                groups[hand.get("parent_group")]["touch"] = groups[hand.get("group")]["links"]
        wrong = [f"{where}: {why}" for where, way in self.ways if (why := self._look(groups, way))]
        if wrong:
            raise Wrong("\n".join(wrong))
        self.groups = groups
        return None

    def _group(self, groups, way):
        name = way.get("group", self.says.get("group"))
        arms = [g for g in groups if groups[g]["tip"]]
        return name if name or len(arms) != 1 else arms[0]

    def _look(self, groups, way):
        """What does not go with the SRDF."""
        def unknown(what, name, known):
            near = difflib.get_close_matches(name, known, 1)
            return f"there is no {what} '{name}' in the SRDF" + (
                f", did you mean '{near[0]}'?" if near else f"; there is {', '.join(known) or 'none'}")

        name, to = self._group(groups, way), way["move_arm"]
        if name is None:
            return f"which 'group' is to move? There is {', '.join(groups) or 'none in the SRDF'}"
        if name not in groups:
            return unknown("group", name, list(groups))
        group = groups[name]
        if isinstance(to, str) and to not in group["states"]:
            return unknown(f"state of {name}", to, list(group["states"]))
        if isinstance(to, list):
            if not (way.get("link", self.says.get("link")) or group["tip"]):
                return f"'link' is missing: the group {name} is no chain, so which one goes there?"
            if not ("frame" in way or group["base"]):
                return f"'frame' is missing: the group {name} is no chain, so from where is it measured?"
        for thing, held in self.says.get("holds", {}).items():
            if not (held.get("link", self.says.get("link")) or group["tip"]):
                return f"arm, holds '{thing}': 'link' is missing, the one that it hangs on"
            if not (held.get("touch") or group["touch"]):
                return f"arm, holds '{thing}': 'touch' is missing, the SRDF does not list the links of the hand"
        return None

    def _tell_held(self, group, wait):
        """Lets MoveIt know what is in the hand, and what no longer is. Why it could not, or None."""
        from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
        from moveit_msgs.srv import ApplyPlanningScene

        for name, held in self.says.get("holds", {}).items():
            so = self.doer.is_true(held["while"])
            before = self.told.get(name)
            if so == before:
                continue
            thing = AttachedCollisionObject()
            thing.link_name = held.get("link", self.says.get("link")) or group["tip"]
            thing.object.id = str(name)
            thing.object.operation = CollisionObject.ADD if so else CollisionObject.REMOVE
            if so:
                thing.touch_links = [str(link) for link in held.get("touch") or group["touch"]]
            request = ApplyPlanningScene.Request()
            request.scene.is_diff = request.scene.robot_state.is_diff = True
            request.scene.robot_state.attached_collision_objects = [thing]
            answer, why = yield from self.doer.call(self.scene, request)
            if why:
                return why
            # That it is not in the hand may be no news to MoveIt.
            if so and not answer.success:
                return f"MoveIt knows no object '{name}' to hold"
            self.told[name] = so
            if before and wait:
                # Now it is where the hand was. Who sees it gets a moment to say where it is.
                since = self.doer.now()
                while self.doer.now() - since < self.doer.SETTLE:
                    yield
        return None

    def _pose(self, way, group):
        """Where the tip is to go, in the frame of the arm if /tf knows the way there."""
        from geometry_msgs.msg import PoseStamped

        x, y, z, *turn = map(float, way["move_arm"])
        frame, at, q = way.get("frame", group["base"]), (x, y, z), of_rpy(*turn)
        if group["base"]:
            # What /tf does not know may be one of MoveIt's objects. If not, it says so.
            frame, at, q = self.doer.seen_from(group["base"], frame, at, q)
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = at
        o = pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        return pose

    def move(self, way):
        from moveit_msgs.action import ExecuteTrajectory, MoveGroup
        from moveit_msgs.msg import (BoundingVolume, Constraints, JointConstraint, OrientationConstraint,
                                     PositionConstraint)
        from moveit_msgs.srv import GetCartesianPath
        from shape_msgs.msg import SolidPrimitive

        why = yield from self.learn()
        if why:
            return "failed", why
        name = self._group(self.groups, way)
        group = self.groups[name]
        why = yield from self._tell_held(group, not way.get("straight"))
        if why:
            return "failed", why
        to = way["move_arm"]
        link = way.get("link", self.says.get("link")) or group["tip"]
        speed = float(way.get("speed", self.says.get("speed", 0.1)))
        if way.get("straight"):
            pose = self._pose(way, group)
            request = GetCartesianPath.Request()
            request.header, request.waypoints = pose.header, [pose.pose]
            request.start_state.is_diff = True
            request.group_name, request.link_name = name, link
            request.max_step, request.avoid_collisions = self.STEP, True
            for field, value in (("revolute_jump_threshold", self.JUMP), ("max_velocity_scaling_factor", speed),
                                 ("max_acceleration_scaling_factor", speed)):
                if hasattr(request, field):  # not in Humble
                    setattr(request, field, value)
            answer, why = yield from self.doer.call(self.straight, request)
            if why:
                return "failed", why
            if answer.fraction < 0.999:
                more = reason(answer) if answer.fraction < 0 else ""
                return "failed", ("there is no straight way" + (f": {more}" if more else "") if answer.fraction <= 0
                                  else f"the straight way is free for {100 * answer.fraction:.0f} % only")
            return (yield from self.doer.act(self.follow, ExecuteTrajectory.Goal(trajectory=answer.solution)))[0]
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name, r.num_planning_attempts, r.allowed_planning_time = name, 1, 5.0
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = speed
        r.start_state.is_diff = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        wanted = Constraints()
        if isinstance(to, list):
            pose = self._pose(way, group)
            place = PositionConstraint(header=pose.header, link_name=link, weight=1.0)
            place.constraint_region = BoundingVolume(
                primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[1e-4])], primitive_poses=[pose.pose])
            turn = OrientationConstraint(header=pose.header, link_name=link, weight=1.0)
            turn.orientation = pose.pose.orientation
            turn.absolute_x_axis_tolerance = turn.absolute_y_axis_tolerance = turn.absolute_z_axis_tolerance = 1e-3
            wanted.position_constraints, wanted.orientation_constraints = [place], [turn]
        else:
            joints = group["states"][to] if isinstance(to, str) else to
            wanted.joint_constraints = [
                JointConstraint(joint_name=str(joint), position=float(value), tolerance_above=1e-4,
                                tolerance_below=1e-4, weight=1.0) for joint, value in joints.items()]
        r.goal_constraints = [wanted]
        return (yield from self.doer.act(self.plan, goal))[0]


def times(a, b):
    """Two turns after each other, as x, y, z, w."""
    (ax, ay, az, aw), (bx, by, bz, bw) = a, b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def rotate(q, v):
    return times(times(q, (*v, 0.0)), (-q[0], -q[1], -q[2], q[3]))[:3]


def of_rpy(roll, pitch, yaw):
    """As in a URDF: about x, then y, then z, of the frame."""
    half = [(math.sin(a / 2), math.cos(a / 2)) for a in (roll, pitch, yaw)]
    x = (half[0][0], 0.0, 0.0, half[0][1])
    y = (0.0, half[1][0], 0.0, half[1][1])
    z = (0.0, 0.0, half[2][0], half[2][1])
    return times(z, times(y, x))


def run(steps, facts, tries, arm, args, out=print, look_ahead=False):
    import signal

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    # It has to say stop to Nav2 and MoveIt when it is told to stop itself.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # Only noted, as an exception from within rclpy may come out as another one, or not at all.
    asked = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: asked.append(True))
    node = Node("routine")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status = node.create_publisher(String, "routine/status", latched)
    routine, doer = Routine(steps, tries), None

    def tell(time, now, **more):
        status.publish(String(data=json.dumps({"time": round(time, 2), "now": now, **more})))

    def once(seconds):
        executor.spin_once(timeout_sec=seconds)
        if asked:
            raise KeyboardInterrupt

    def spin(seconds):
        # Everything that is there, and then until the time is up.
        end = node.get_clock().now().nanoseconds + seconds * 1e9
        once(seconds)
        while node.get_clock().now().nanoseconds < end:
            before = node.get_clock().now().nanoseconds
            once(max((end - before) * 1e-9, 0.0))

    try:
        doer = Doer(node, steps, facts, arm)
        while doer.now() == 0.0:  # simulated, and not begun yet
            once(0.1)
        since = doer.now()
        while not doer.find_topics() and doer.now() - since < 5.0:
            spin(0.1)
        # A name that the SRDF does not have is told before anything moves.
        learning = doer.arm.learn() if doer.arm else iter(())
        for _ in learning:
            spin(0.05)
        if look_ahead:
            for name, why in doer.look_ahead(once):
                out(f"    0.0 s  {name}: {why}", flush=True)
                tell(0.0, "looking ahead: " + name, why=why)
        start = doer.now()
        while True:
            doer.find_topics()
            time = doer.now() - start
            known = len(routine.setbacks)
            now = routine.attempt(True) if routine.since is None and routine.at < len(steps) else None
            outcome = routine.go_on(doer, time)
            if now and routine.since is not None and routine.at == now.step:
                out(f"{time:7.1f} s  {now.name}", flush=True)
                tell(time, now.name)
            for setback in routine.setbacks[known:]:
                out(f"{time:7.1f} s    {setback.why}", flush=True)
                tell(time, "went wrong: " + setback.step, why=setback.why)
            if outcome != BUSY:
                break
            spin(0.05)
        out(f"{time:7.1f} s  {outcome}" + (f": {routine.why()}" if routine.why() else ""), flush=True)
        tell(time, outcome, **({"why": routine.why()} if routine.why() else {}))
        spin(0.3)
        return 0 if outcome == DONE else 1
    except BaseException as e:
        # Whatever it is, the robot is not to go on by itself.
        if doer is not None:
            doer.stop()
            for _ in range(10):
                executor.spin_once(timeout_sec=0.05)
        if not isinstance(e, KeyboardInterrupt):
            raise
        out("stopped", flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("file")
    parser.add_argument("--check", action="store_true", help="only look over the file")
    parser.add_argument("--look-ahead", action="store_true", help="ask Nav2 for all ways before it begins")
    args, ros = parser.parse_known_args()
    import yaml

    try:
        with open(args.file) as f:
            steps, facts, tries, arm = look_over(yaml.safe_load(f))
        if args.check:
            print(f"{args.file}: {len(steps)} steps, {len(facts)} facts, nothing wrong")
            return 0

        return run(steps, facts, tries, arm, [sys.argv[0], *ros], look_ahead=args.look_ahead)
    except (Wrong, OSError, yaml.YAMLError) as e:
        print(f"{args.file}: {e}" if not isinstance(e, Wrong) else
              "\n".join(f"{args.file}: {line}" for line in str(e).split("\n")), file=sys.stderr)
        return 2
    except ImportError as e:
        print(f"{e}: source ROS 2 first, such as `source /opt/ros/jazzy/setup.bash`", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
