#!/usr/bin/env python3
"""Asks Nav2, before the robot sets off, whether it can get to each of several places, and says
which it cannot, why, and what would help.

    source /opt/ros/jazzy/setup.bash
    python3 round_check.py 2.5,6.5 2.5,1.5 7.5,1.5       # x,y or x,y,heading on the map; only looks
    python3 round_check.py places.yaml                   # the same from a file
    python3 round_check.py places.yaml --go              # and then to those that can be reached
    python3 round_check.py places.yaml --go-if-all       # or only if that is all of them

By itself Nav2 finds out on the way: its waypoint follower says at the end of the round which it has
missed, and no more than a number about why. Nothing has to be built or set for this: this one file,
rclpy and numpy are all it takes (and PyYAML for a file), once Nav2 is running. The file:

    places:
      - [2.5, 6.5]                          # x, y, and the heading if it matters
      - {name: kitchen, at: [7.5, 1.5, 0.0]}

Nav2's planner is asked for the way to each place from the one before that can be reached, and the
robot does not move. If there is none, the map and the costmap of Nav2 tell why. A place that only
something in the way closes, which is not on the map, may be open by the time that the robot is
there: that is said, but it is not left out. In a program with nav2_simple_commander:

    from round_check import Round
    found = Round(navigator).look([(2.5, 6.5), (2.5, 1.5), (7.5, 1.5)])
    poses = [pose for pose, f in zip(poses, found) if f.worth_a_try]

Exit code: 0 if all can be reached, or were with --go; 1 if not; 2 if it could not ask.
"""

import argparse
import heapq
import math
import sys
import time

import numpy as np

# Nav2's planner may end this far from a goal that is taken [m], and its robot stops so far from one.
NEAR, STOPS = 0.5, 0.25
# Room is looked at up to this far beyond the robot [m].
MORE = 0.3
SAYS = {1: "an unknown error", 2: "the transform of the robot is not known", 3: "the robot is off the map",
        4: "the place is off the map", 5: "the robot stands in something", 6: "something is at the place",
        7: "it took too long", 8: "no valid path"}


class Ground:
    """Where a round robot fits, on a grid of what is occupied."""

    def __init__(self, blocked, resolution, origin, radius):
        self.blocked, self.res, self.origin, self.radius = blocked, resolution, origin, radius
        reach = math.ceil((radius + MORE) / resolution)
        most = (reach + 1) ** 2
        # Squares of the distances to the nearest occupied cell: first along the columns.
        height, width = blocked.shape
        up = np.where(blocked, 0, reach + 1).astype(np.int32)
        for j in range(1, height):
            np.minimum(up[j], up[j - 1] + 1, out=up[j])
        for j in range(height - 2, -1, -1):
            np.minimum(up[j], up[j + 1] + 1, out=up[j])
        up = np.minimum(up, reach + 1) ** 2
        room = up.copy()
        for d in range(1, min(reach, width - 1) + 1):
            np.minimum(room[:, d:], up[:, :-d] + d * d, out=room[:, d:])
            np.minimum(room[:, :-d], up[:, d:] + d * d, out=room[:, :-d])
        self.room = np.minimum(room, most)
        self.fits = self.room > (radius / resolution) ** 2 + 1e-9
        self.parts = connected(self.fits)

    def cell(self, x, y):
        i, j = math.floor((x - self.origin[0]) / self.res), math.floor((y - self.origin[1]) / self.res)
        return (j, i) if 0 <= j < self.fits.shape[0] and 0 <= i < self.fits.shape[1] else None

    def point(self, cell):
        return self.origin[0] + (cell[1] + 0.5) * self.res, self.origin[1] + (cell[0] + 0.5) * self.res

    def nearest(self, cell, good, within=math.inf):
        jj, ii = np.nonzero(good)
        if not len(jj):
            return None
        far = (jj - cell[0]) ** 2 + (ii - cell[1]) ** 2
        k = int(far.argmin())
        return (int(jj[k]), int(ii[k])) if math.sqrt(far[k]) * self.res <= within else None

    def part(self, cell):
        """The cells that the robot can get to from about there."""
        near = self.nearest(cell, self.fits, NEAR)
        return None if near is None else self.parts == self.parts[near]

    def closed_at(self, a, b, walls=None):
        """Where the way from a to b is closed at the fewest places: that cell, and how wide it is
        there, 0 if something is right on it. Rather not through `walls`, which will not go away."""
        by = max(1, math.ceil(math.sqrt(self.room.size / 4e5)))
        room = self.room
        if walls is not None and walls.shape == room.shape:
            room = np.where(walls, -1, room)
        if by > 1:
            # So large a map is looked at more coarsely.
            shape = [math.ceil(n / by) * by for n in room.shape]
            padded = np.zeros(shape, room.dtype)
            padded[:room.shape[0], :room.shape[1]] = room
            room = padded.reshape(shape[0] // by, by, shape[1] // by, by).min(axis=(1, 3))
        least = (self.radius / self.res) ** 2 + 1e-9
        height, width = room.shape
        room = room.ravel().tolist()
        cost = [1.0 if r > least else 1e7 if r < 0 else 100.0 if r else 5000.0 for r in room]
        start, end = (c[0] // by * width + c[1] // by for c in (a, b))
        best, back, queue = {start: 0.0}, {}, [(0.0, start)]
        while queue:
            so_far, c = heapq.heappop(queue)
            if c == end:
                break
            if so_far > best[c]:
                continue
            x = c % width
            for n, inside in ((c - 1, x > 0), (c + 1, x < width - 1), (c - width, c >= width),
                              (c + width, c + width < height * width)):
                if inside and so_far + cost[n] < best.get(n, math.inf):
                    best[n], back[n] = so_far + cost[n], c
                    heapq.heappush(queue, (best[n], n))
        way = [end]
        while way[-1] != start:
            way.append(back[way[-1]])
        way.reverse()
        # Not where it begins or ends, which may be close to something as well.
        tightest = min((c for c in way if c not in (start, end)), key=lambda c: room[c], default=start)
        at = (min(tightest // width * by + by // 2, self.room.shape[0] - 1),
              min(tightest % width * by + by // 2, self.room.shape[1] - 1))
        # To the edges of the cells.
        return at, max(0.0, 2 * math.sqrt(room[tightest]) - 1) * self.res if room[tightest] > 0 else 0.0


def connected(free):
    """Numbers for the cells, the same for those that hang together, and 0 for those not free."""
    height, width = free.shape
    edges = np.diff(np.pad(free.astype(np.int8), ((0, 0), (1, 1))), axis=1)
    row, begins = np.nonzero(edges == 1)
    _, ends = np.nonzero(edges == -1)
    group = list(range(len(row)))

    def root(k):
        while group[k] != k:
            group[k] = group[group[k]]
            k = group[k]
        return k

    first = np.searchsorted(row, np.arange(height + 1)).tolist()
    b, e = begins.tolist(), ends.tolist()
    for j in range(1, height):
        k, n = first[j - 1], first[j]
        while k < first[j] and n < first[j + 1]:
            if b[k] < e[n] and b[n] < e[k]:
                group[root(n)] = root(k)
            if e[k] < e[n]:
                k += 1
            else:
                n += 1
    marks = np.zeros((height, width + 1), np.int64)
    number = np.array([root(k) + 1 for k in range(len(row))], np.int64)
    marks[row, begins] += number
    marks[row, ends] -= number
    return np.cumsum(marks, axis=1)[:, :width]


def why_not(known, now, start, goal):
    """Why there is no way, by the map alone (`known`) or with what Nav2 has seen too (`now`, if it is
    known). Gives the reason, whether that is only for now, and the nearest place that can be reached;
    nothing if both leave a way."""
    at = known.cell(*goal)
    if at is None:
        height, width = known.fits.shape
        (x, y), res = known.origin, known.res
        return (f"it is off the map, which goes from ({x:.2f}, {y:.2f}) to ({x + width * res:.2f}, {y + height * res:.2f})",
                False, None)
    for ground, for_now in ((known, False), (now, True)):
        if ground is None or ground.cell(*goal) is None or ground.cell(*start) is None:
            continue
        here, there = ground.cell(*start), ground.cell(*goal)
        what = "something that is not on the map" if for_now else "something on the map"
        part = ground.part(here)
        if part is None:
            return f"the robot itself has no room at ({start[0]:.2f}, {start[1]:.2f}), for {what}", for_now, None
        if ground.nearest(there, part, NEAR) is not None:
            continue
        nearest = ground.point(ground.nearest(there, part))
        if ground.nearest(there, ground.fits, NEAR) is None:
            blocked = ground.nearest(there, ground.blocked)
            if blocked == there:
                return f"it is inside {what}", for_now, nearest
            far = math.dist(ground.point(blocked), goal)
            return (f"{what} is {far:.2f} m from it, at ({ground.point(blocked)[0]:.2f}, {ground.point(blocked)[1]:.2f}), "
                    f"and the robot needs {ground.radius:.2f} m"), for_now, nearest
        cell, width = ground.closed_at(here, there, known.blocked if for_now else None)
        x, y = ground.point(cell)
        if width > 0:
            return (f"the widest way is {width:.2f} m wide at ({x:.2f}, {y:.2f}), next to {what}, and the robot needs "
                    f"{2 * ground.radius:.2f} m"), for_now, nearest
        return f"the way is closed by {what} at ({x:.2f}, {y:.2f})", for_now, nearest
    return None


class Found:
    """What was found out about one place."""

    def __init__(self, reached, why="", for_now=False, nearest=None, short=0.0):
        # `short`: how far from the place the way ends [m].
        self.reached, self.why, self.for_now, self.nearest, self.short = reached, why, for_now, nearest, short

    @property
    def worth_a_try(self):
        return self.reached or self.for_now

    def __str__(self):
        if self.reached:
            return f"can be reached, to {self.short:.2f} m" if self.short > STOPS else "can be reached"
        near = f"; the nearest place that can be: ({self.nearest[0]:.2f}, {self.nearest[1]:.2f})" if self.nearest else ""
        return ("is shut for now: " if self.for_now else "cannot be reached: ") + self.why + near


class CannotAsk(Exception):
    pass


def inscribed(footprint, radius):
    """How far all of the robot's outline is from its middle at least."""
    import ast

    try:
        corners = [(float(x), float(y)) for x, y in ast.literal_eval(footprint.strip() or "[]")]
    except (ValueError, SyntaxError, TypeError):
        corners = []
    if len(corners) < 3:
        return radius
    least = math.inf
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        dx, dy = bx - ax, by - ay
        t = min(1.0, max(0.0, -(ax * dx + ay * dy) / max(dx * dx + dy * dy, 1e-12)))
        least = min(least, math.hypot(ax + t * dx, ay + t * dy))
    return least


class Round:
    """Asks Nav2 by the node `node`. `spin(seconds)` is how that gets its messages, if it has an
    executor of its own."""

    def __init__(self, node, spin=None):
        import rclpy
        from nav2_msgs.action import ComputePathToPose
        from nav2_msgs.srv import GetCostmap
        from nav_msgs.msg import OccupancyGrid
        from rcl_interfaces.srv import GetParameters, ListParameters
        from rclpy.action import ActionClient
        from rclpy.qos import DurabilityPolicy, QoSProfile

        self.node, self.spin = node, spin or (lambda seconds: rclpy.spin_once(node, timeout_sec=seconds))
        self.planner = ActionClient(node, ComputePathToPose, "compute_path_to_pose")
        self.costs = node.create_client(GetCostmap, "global_costmap/get_costmap")
        self.settings = node.create_client(GetParameters, "global_costmap/global_costmap/get_parameters")
        self.names = node.create_client(ListParameters, "global_costmap/global_costmap/list_parameters")
        self.map = self.ground = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "map", lambda m: setattr(self, "map", m), latched)

    def wait(self, done, most):
        end = time.monotonic() + most
        while not done() and time.monotonic() < end:
            self.spin(0.05)
        return done()

    def call(self, client, request, most=5.0):
        if not self.wait(client.service_is_ready, 1.0):
            return None
        answer = client.call_async(request)
        return answer.result() if self.wait(answer.done, most) else None

    def way(self, goal, start, frame, most):
        """Nav2's answer: the code of what went wrong, 0 if nothing did, its words, and the way."""
        from nav2_msgs.action import ComputePathToPose

        asked = ComputePathToPose.Goal()
        asked.goal = self.pose(goal, frame)
        if start is not None:
            asked.start, asked.use_start = self.pose(start, frame), True
        end = time.monotonic() + most
        if not self.wait(self.planner.server_is_ready, most):
            raise CannotAsk("there is no /compute_path_to_pose: is Nav2 running?")
        while True:
            sent = self.planner.send_goal_async(asked)
            if self.wait(sent.done, 5.0) and sent.result().accepted:
                break
            if time.monotonic() > end:
                raise CannotAsk("Nav2's planner takes no questions: is it active?")
            self.wait(lambda: False, 0.5)
        got = sent.result().get_result_async()
        if not self.wait(got.done, 30.0):
            raise CannotAsk("Nav2's planner gave no answer in 30 s")
        status, result = got.result().status, got.result().result
        way = [(p.pose.position.x, p.pose.position.y) for p in result.path.poses]
        # Humble has no codes.
        code = getattr(result, "error_code", 0)
        if status != 4 or not way:
            code = code or 1
        return code, getattr(result, "error_msg", ""), way

    def pose(self, place, frame):
        from geometry_msgs.msg import PoseStamped

        p = PoseStamped()
        p.header.frame_id = frame
        p.pose.position.x, p.pose.position.y = float(place[0]), float(place[1])
        yaw = float(place[2]) if len(place) > 2 else 0.0
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def by_map(self):
        """Where Nav2's robot fits on its map, and whether Nav2 has told how large it is."""
        from rcl_interfaces.srv import GetParameters, ListParameters

        names = ["robot_radius", "footprint", "static_layer.lethal_cost_threshold"]
        # To ask for one that is not declared leaves a warning in Nav2's log, and no answer about the others.
        there = self.call(self.names, ListParameters.Request(prefixes=names, depth=0))
        asked = [n for n in names if there and n in there.result.names]
        answer = self.call(self.settings, GetParameters.Request(names=asked)) if asked else None
        found = dict.fromkeys(names) | dict(zip(asked, answer.values if answer else []))
        radius = found["robot_radius"].double_value if found["robot_radius"] else 0.0
        radius = inscribed(found["footprint"].string_value if found["footprint"] else "", radius or 0.1)
        threshold = found["static_layer.lethal_cost_threshold"]
        threshold = threshold.integer_value if threshold and threshold.integer_value else 100
        info = self.map.info
        cells = np.array(self.map.data, np.int16).reshape(info.height, info.width)
        known = Ground(cells >= threshold, info.resolution, (info.origin.position.x, info.origin.position.y), radius)
        return known, bool(found["robot_radius"])

    def grounds(self):
        """By the map, and with all that Nav2 knows at present, if it tells."""
        from nav2_msgs.srv import GetCostmap

        if not self.wait(lambda: self.map is not None, 3.0):
            return None, None
        if self.ground is None or self.ground[0] is not self.map:
            known, sure = self.by_map()
            # Nav2 may not have told its size yet.
            self.ground = (self.map, known) if sure else None
        else:
            known = self.ground[1]
        radius = known.radius
        now = self.call(self.costs, GetCostmap.Request())
        if now is not None and len(now.map.data):
            m = now.map.metadata
            cells = np.array(now.map.data, np.uint8).reshape(m.size_y, m.size_x)
            now = Ground(cells == 254, m.resolution, (m.origin.position.x, m.origin.position.y), radius)
        else:
            now = None
        return known, now

    def here(self, frame, most=3.0):
        """Where the robot is, by a way to where it may be: Nav2 begins each there."""
        import rclpy.time
        from tf2_ros import Buffer, TransformException, TransformListener

        if not hasattr(self, "places"):
            self.places = Buffer()
            self.listener = TransformListener(self.places, self.node)
        found = []

        def look():
            for base in ("base_link", "base_footprint"):
                try:
                    t = self.places.lookup_transform(frame, base, rclpy.time.Time()).transform.translation
                    found.append((t.x, t.y))
                    return True
                except TransformException:
                    pass
            return False

        return found[-1] if self.wait(look, most) else None

    def look(self, places, frame="map", in_turn=True, most=20.0):
        """A `Found` for each of `places`, as (x, y) or (x, y, heading), each from the one before, or
        all from where the robot is if not `in_turn`. Waits for Nav2 so long at first [s]."""
        found, at, grounds = [], None, None
        for place in places:
            code, said, way = self.way(place, at, frame, most)
            if code == 0:
                found.append(Found(True, short=math.dist(way[-1], place[:2])))
                if in_turn:
                    at = place if found[-1].short <= STOPS else way[-1]
                continue
            kind = code % 100
            if kind in (2, 3, 5) and at is None:
                # It is the robot, so that nothing can be said about the places.
                raise CannotAsk(f"Nav2 finds no way from where the robot is: {said or SAYS[kind]}")
            if grounds is None:
                grounds = self.grounds()
            start = at or self.here(frame)
            why = why_not(*grounds, start, place[:2]) if grounds[0] and start else None
            if why is None:
                # Both maps leave a way for a round robot.
                why = (f"Nav2 says: {said or SAYS.get(kind, 'error')} ({code}); the map does not show why", False, None)
            found.append(Found(False, *why))
        return found


def places_of(args):
    """The names and places that are given, and their frame."""
    def one(text):
        parts = text.split(",")
        try:
            return [float(p) for p in parts] if len(parts) in (2, 3) else None
        except ValueError:
            return None

    given = [one(a) for a in args]
    if all(given):
        found, frame = [(None, g) for g in given], "map"
    elif len(args) == 1:
        import yaml

        with open(args[0]) as f:
            data = yaml.safe_load(f)
        if not isinstance(data, dict) or not isinstance(data.get("places"), list):
            raise CannotAsk(f"{args[0]}: there has to be a list `places:` in it")
        found, frame = [], data.get("frame", "map")
        for k, p in enumerate(data["places"], 1):
            name, at = (p.get("name"), p.get("at")) if isinstance(p, dict) else (None, p)
            if not (isinstance(at, list) and len(at) in (2, 3) and all(type(v) in (int, float) for v in at)):
                raise CannotAsk(f"{args[0]}: place {k} has to be [x, y] or [x, y, heading], or {{name: NAME, at: [x, y]}}")
            found.append((name, at))
    else:
        bad = next(a for a, g in zip(args, given) if not g)
        raise CannotAsk(f"'{bad}' has to be x,y or x,y,heading, or the only one, a file")
    if not found or not all(math.isfinite(v) for _, at in found for v in at):
        raise CannotAsk("there has to be a place, and all numbers finite")
    return found, frame


def go(check, places, names, frame, stopped):
    """To these places by Nav2's waypoint follower. Gives the numbers of those that it has missed, or
    nothing if it did not get to an end."""
    from nav2_msgs.action import FollowWaypoints
    from rclpy.action import ActionClient

    client = ActionClient(check.node, FollowWaypoints, "follow_waypoints")
    if not check.wait(client.server_is_ready, 10.0):
        raise CannotAsk("there is no /follow_waypoints")
    at = []

    def hear(message):
        now = message.feedback.current_waypoint
        if now < len(names) and (not at or at[-1] != now):
            at.append(now)
            print(f"on the way to {names[now]}", flush=True)

    sent = client.send_goal_async(FollowWaypoints.Goal(poses=[check.pose(p, frame) for p in places]), feedback_callback=hear)
    if not check.wait(sent.done, 10.0) or not sent.result().accepted:
        raise CannotAsk("Nav2's waypoint follower does not take them: is it active?")
    got = sent.result().get_result_async()
    while not got.done():
        check.spin(0.05)
        if stopped:
            # The robot is not to go on without who sent it.
            check.wait(sent.result().cancel_goal_async().done, 3.0)
            print("stopped", flush=True)
            return None
    missed = [getattr(m, "index", m) for m in got.result().result.missed_waypoints]
    return missed if got.result().status == 4 else missed or None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("places", nargs="+", help="x,y or x,y,heading for each, or a file")
    parser.add_argument("--go", action="store_true", help="drive to those that can be reached")
    parser.add_argument("--go-if-all", action="store_true", help="drive if all can be reached")
    # A place may begin with a minus.
    args = [" " + a if a[:1] == "-" and a[1:2].isdigit() else a for a in sys.argv[1:]]
    args, ros = parser.parse_known_args(args)
    import signal

    try:
        import rclpy
        from rclpy.signals import SignalHandlerOptions

        named, frame = places_of(args.places)
        rclpy.init(args=[sys.argv[0], *ros], signal_handler_options=SignalHandlerOptions.NO)
    except (CannotAsk, OSError) as e:
        print(e, file=sys.stderr)
        return 2
    except ImportError as e:
        print(f"{e}: source ROS 2 first, such as `source /opt/ros/jazzy/setup.bash`", file=sys.stderr)
        return 2
    stopped = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.append(True))
    node = rclpy.create_node("round_check")
    try:
        def spin(seconds):
            rclpy.spin_once(node, timeout_sec=seconds)
            if stopped and not driving:
                raise CannotAsk("stopped")

        driving = False
        check = Round(node, spin)
        names = [f"place {k} of {len(named)}" + (f" ({name})" if name else "") for k, (name, _) in enumerate(named, 1)]
        found = check.look([at for _, at in named], frame)
        for name, f in zip(names, found):
            print(f"{name} {f}", flush=True)
        good = all(f.reached for f in found)
        kept = [k for k, f in enumerate(found) if f.worth_a_try]
        if not (args.go or args.go_if_all):
            return 0 if good else 1
        if not kept or args.go_if_all and not good:
            print("the robot stays where it is", flush=True)
            return 1
        driving = True
        missed = go(check, [named[k][1] for k in kept], [names[k] for k in kept], frame, stopped)
        if missed is None:
            return 1
        for k in missed:
            print(f"{names[kept[k]]} was missed on the way", flush=True)
        print(f"{len(kept) - len(missed)} of {len(named)} places reached", flush=True)
        return 0 if good and not missed else 1
    except CannotAsk as e:
        print(e, file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
