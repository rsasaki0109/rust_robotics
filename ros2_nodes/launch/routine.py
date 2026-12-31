#!/usr/bin/env python3
"""Lets Nav2, or anything else with ROS 2 actions and services, do several steps one after the
other, and goes on by itself if one of them fails or its result does not last.

    source /opt/ros/jazzy/setup.bash
    python3 routine.py errand.yaml           # does it, once Nav2 is running
    python3 routine.py errand.yaml --check   # only looks over the file, without ROS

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
- After so many new `tries`, 5 if not given, it gives up and says what it tried and why.

A step does one of these:

    go_to: [x, y, heading]                       # NavigateToPose of Nav2, in `frame`, or map
    action: NAME, type: PACKAGE/action/NAME, goal: {...}
    service: NAME, type: PACKAGE/srv/NAME, request: {...}
    say: TOPIC, type: PACKAGE/msg/NAME, message: {...}
    wait: SECONDS

A service has failed if its answer has a `success` that is false. A fact is one of these:

    topic: NAME, field: a.b.c, and one of is: VALUE, above: NUMBER, below: NUMBER
        (and newer_than: SECONDS, or a sensor that has died is still believed)
    near: [x, y], within: METRES                 # where /tf says that the robot is; or [[x, y], ...]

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
        self.begun = [0] * len(steps)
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
            why, to = performer.describe(missing), self._giver(missing)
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

    def _giver(self, fact):
        return next((k for k in reversed(range(self.at)) if fact in self.steps[k].gives), None)

    def _try_anew(self, performer, time, why):
        step = self.steps[self.at]
        facts = step.needs + step.keeps
        missing = self._missing(facts, performer)
        if missing is not None:
            said = performer.describe(missing)
            why = why if said == why else f"{why}; {said}"
            return self._set_back(time, why, self._giver(missing))
        at, first, failures = self.at, self.first[self.at], self.failures + 1
        if failures < len(step.ways) * step.rounds:
            outcome = self._set_back(time, why, at)
            self.first[at], self.failures = first, failures
            self._say_then()
            return outcome
        to = max([g for g in map(self._giver, facts) if g is not None], default=None)
        outcome = self._set_back(time, why, to)
        if to is not None and outcome == BUSY:
            # Both in another way than the one that led here.
            self.first[at] += 1
            self.first[to] += 1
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
KINDS = {str: "text", dict: "a mapping {...}", list: "a list [...]", int: "a whole number", float: "a number",
         bool: "true or false"}


def fits(value, kind):
    if kind is None:
        return True
    if kind is float:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    return isinstance(value, kind) and not (kind is int and isinstance(value, bool))


def look_over(data):
    """The steps, the facts and the number of tries in a file, or `Wrong` with all that is."""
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
        if kind not in ("go_to", "near", "wait"):
            take(where, found, {kind: str})
        return kind

    if not isinstance(data, dict):
        raise Wrong("there are no steps in it")
    names("the file", data, ["facts", "steps", "tries"])
    take("the file", data, {"facts": dict, "steps": list, "tries": int})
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
                numbers(where, "near", place, 2, "[x, y], or several of them in a list")
        elif kind == "topic" and sum(k in fact for k in ("is", "above", "below")) != 1:
            wrong.append(f"{where}: has to have one of is, above and below")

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
                if kind == "wait" and not (fits(way["wait"], float) and way["wait"] >= 0):
                    wrong.append(f"{there}: 'wait' has to be a number of seconds, not {way['wait']!r}")
                ways.append(way)
                called.append(str(way.get("name", step.get("name") if n == 0 else f"way {n + 1}")))
        of = {}
        for what in ("needs", "keeps", "gives"):
            value = step.get(what, [])
            of[what] = [str(v) for v in (value if isinstance(value, list) else [value])]
            for fact in of[what]:
                if fact not in facts:
                    near = difflib.get_close_matches(str(fact), list(map(str, facts)), 1)
                    wrong.append(f"{where}: {what} '{fact}', which is not one of the facts"
                                 + (f", did you mean '{near[0]}'?" if near else ""))
                elif what != "gives" and fact not in given:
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
    return steps, facts, data.get("tries", 5)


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

    def __init__(self, node, steps, facts):
        from rclpy.action import ActionClient
        from rosidl_runtime_py.utilities import get_action, get_message, get_service

        self.node, self.steps, self.facts = node, steps, facts
        self.heard, self.listens, self.buffer = {}, {}, None
        self.does, self.sent, self.goal, self.since, self.wait_until = [], None, None, 0.0, 0.0
        self.got = self.ended = None

        def of_type(get, name, where):
            try:
                return get(name)
            except Exception as e:
                raise Wrong(f"{where}: no type '{name}' here, is its package built and sourced? ({e})") from None

        for name, fact in facts.items():
            if "near" in fact and self.buffer is None:
                from tf2_ros import Buffer, TransformListener

                self.buffer = Buffer()
                self.listener = TransformListener(self.buffer, node)
            if "type" in fact:
                self._listen(fact["topic"], of_type(get_message, fact["type"], f"fact '{name}'"))
        for step in steps:
            made = []
            for way in step.does:
                where = f"step '{step.name}'"
                if "go_to" in way:
                    from nav2_msgs.action import NavigateToPose

                    x, y, yaw = way["go_to"]
                    goal = NavigateToPose.Goal()
                    goal.pose.header.frame_id = way.get("frame", "map")
                    goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
                    goal.pose.pose.orientation.z = math.sin(0.5 * yaw)
                    goal.pose.pose.orientation.w = math.cos(0.5 * yaw)
                    made.append(("action", self._client(ActionClient, NavigateToPose, "navigate_to_pose"), goal))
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
            away = min(math.dist((p.x, p.y), place) for place in places)
            return away <= fact["within"], f"the robot is {away:.2f} m away"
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
        from action_msgs.msg import GoalStatus

        kind, client, what = self.does[attempt.step][attempt.way]
        if attempt.begins:
            self.sent = self.goal = self.got = None
            self.since = self.wait_until = self.now()
        if kind == "wait":
            return DONE if self.now() - self.since >= what else BUSY
        if kind == "say":
            client.publish(what)
            return DONE
        name = client._action_name if kind == "action" else client.srv_name
        if self.sent is None:
            if self.now() < self.wait_until:
                return BUSY
            there = client.server_is_ready() if kind == "action" else client.service_is_ready()
            if there:
                if hasattr(what, "pose") and hasattr(what.pose, "header"):
                    what.pose.header.stamp = self.node.get_clock().now().to_msg()
                self.sent = client.send_goal_async(what) if kind == "action" else client.call_async(what)
            elif self.now() - self.since > self.PATIENCE:
                return "failed", f"there is no {kind} {name}"
            return BUSY
        if not self.sent.done():
            return BUSY
        if kind == "service":
            answer = self.sent.result()
            if getattr(answer, "success", True) is False:
                return "failed", f"{name} said no" + (f": {answer.message}" if getattr(answer, "message", "") else "")
            return DONE
        if self.goal is None:
            goal = self.sent.result()
            if not goal.accepted:
                if self.now() - self.since > self.PATIENCE:
                    return "failed", f"{name} did not take the goal"
                self.sent, self.wait_until = None, self.now() + self.AGAIN
                return BUSY
            self.goal = goal
            self.got = self.goal.get_result_async()
        if not self.got.done():
            return BUSY
        ended = self.got.result()
        if ended.status == GoalStatus.STATUS_SUCCEEDED:
            return DONE
        how = "was cancelled" if ended.status == GoalStatus.STATUS_CANCELED else "gave up"
        why = reason(ended.result)
        return "failed", f"{name} {how}" + (f": {why}" if why else "")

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
        self.sent = self.goal = self.got = None


def run(steps, facts, tries, args, out=print):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    # It has to say stop to Nav2 when it is told to stop itself.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Node("routine")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status = node.create_publisher(String, "routine/status", latched)
    routine, doer = Routine(steps, tries), None

    def tell(time, now, **more):
        status.publish(String(data=json.dumps({"time": round(time, 2), "now": now, **more})))

    def spin(seconds):
        # Everything that is there, and then until the time is up.
        end = node.get_clock().now().nanoseconds + seconds * 1e9
        executor.spin_once(timeout_sec=seconds)
        while node.get_clock().now().nanoseconds < end:
            before = node.get_clock().now().nanoseconds
            executor.spin_once(timeout_sec=max((end - before) * 1e-9, 0.0))

    try:
        doer = Doer(node, steps, facts)
        while doer.now() == 0.0:  # simulated, and not begun yet
            executor.spin_once(timeout_sec=0.1)
        since = doer.now()
        while not doer.find_topics() and doer.now() - since < 5.0:
            spin(0.1)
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
    except KeyboardInterrupt:
        out("stopped", flush=True)
        if doer is not None:
            doer.stop()
            spin(0.5)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("file")
    parser.add_argument("--check", action="store_true", help="only look over the file")
    args, ros = parser.parse_known_args()
    import signal

    import yaml

    try:
        with open(args.file) as f:
            steps, facts, tries = look_over(yaml.safe_load(f))
        if args.check:
            print(f"{args.file}: {len(steps)} steps, {len(facts)} facts, nothing wrong")
            return 0

        def end(*_):
            raise KeyboardInterrupt

        signal.signal(signal.SIGTERM, end)
        return run(steps, facts, tries, [sys.argv[0], *ros])
    except (Wrong, OSError, yaml.YAMLError) as e:
        print(f"{args.file}: {e}" if not isinstance(e, Wrong) else
              "\n".join(f"{args.file}: {line}" for line in str(e).split("\n")), file=sys.stderr)
        return 2
    except ImportError as e:
        print(f"{e}: source ROS 2 first, such as `source /opt/ros/jazzy/setup.bash`", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
