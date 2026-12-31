#!/usr/bin/env python3
"""Maps and positions from records of real robots: ours next to SLAM Toolbox and AMCL.

    source /opt/ros/jazzy/setup.bash
    cargo build --release -p rust_robotics --example recorded_drive
    python3 scripts/recorded_robots/fetch.py FOLDER
    python3 scripts/recorded_robots/slam.py map FOLDER OUT [--only NAME ...]
    python3 scripts/recorded_robots/slam.py localize FOLDER OUT

All get the same: the scans, and the odometry at their times. SLAM Toolbox and AMCL run as ROS
nodes with the settings they come with, in the record's own time. A pose is what was known
before the next scan came. How far off it is comes

- for the Pioneer from motion capture, after laying the whole track on that as well as it goes;
- for all by places that the robot came back to: scans half a minute or more apart are laid on
  each other, and the motion between them is compared with that between the poses.
"""

import argparse
import math
import os
import signal
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros2_nodes/launch"))
sys.path.insert(0, str(Path(__file__).parent))
import robot_check as rc  # noqa: E402

TOOL = ROOT / "target/release/examples/recorded_drive"
# What robot_check.py finds wrong with the Pioneer: scans stamped late [s], and the laser elsewhere.
PIONEER = (0.26, (-0.01, 0.0, 0.0))
AS_IT_IS = (0.0, None)
DRIVES = {  # name: record, laser, corrections
    "tum1": ("tum1", "/scan", PIONEER), "tum2": ("tum2", "/scan", PIONEER),
    "tum3": ("tum3", "/scan", PIONEER), "tum4": ("tum4", "/scan", PIONEER),
    "tum1 as it is": ("tum1", "/scan", AS_IT_IS), "tum2 as it is": ("tum2", "/scan", AS_IT_IS),
    "tum3 as it is": ("tum3", "/scan", AS_IT_IS), "tum4 as it is": ("tum4", "/scan", AS_IT_IS),
    "toru1 front": ("toru1", "/scan_front", AS_IT_IS), "toru1 rear": ("toru1", "/scan_rear", AS_IT_IS),
    "toru2 front": ("toru2", "/scan_front", AS_IT_IS), "toru2 rear": ("toru2", "/scan_rear", AS_IT_IS),
    "pr2a": ("pr2a", "/base_scan", AS_IT_IS), "pr2b": ("pr2b", "/base_scan", AS_IT_IS), "pr2c": ("pr2c", "/base_scan", AS_IT_IS),
    "pr2d": ("pr2d", "/base_scan", AS_IT_IS), "pr2e": ("pr2e", "/base_scan", AS_IT_IS),
}
RANGE = 20.0  # what SLAM Toolbox takes by itself [m]
# Of the marker of the motion capture on the Pioneer: x, y, yaw (truth.py).
MARKER = (0.01, -0.005, math.radians(97.5))


def times(a, b):
    """a, then b"""
    a, b = np.asarray(a, float), np.asarray(b, float)
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([a[..., 0] + c * b[..., 0] - s * b[..., 1], a[..., 1] + s * b[..., 0] + c * b[..., 1],
                     a[..., 2] + b[..., 2]], -1)


def back(a):
    a = np.asarray(a, float)
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([-c * a[..., 0] - s * a[..., 1], s * a[..., 0] - c * a[..., 1], -a[..., 2]], -1)


def make_log(folder, out, name):
    """What all of them get, and beside it what the motion capture says."""
    record, topic, (late, laser) = DRIVES[name]
    path = Path(out) / f"{name}.log"
    if path.exists():
        return
    r = rc.Record(str(Path(folder) / record), rc.Asked(scan=topic))
    seen = r.read()
    x, y, yaw, flipped, _ = rc.mount_of(seen.frames(), seen.odometry[-1].child, seen.scans[-1].frame)
    t = np.array([o.stamp for o in seen.odometry])
    order = np.argsort(t, kind="stable")
    t, pose = t[order], np.array([o.pose for o in seen.odometry])[order]
    pose[:, 2] = np.unwrap(pose[:, 2])
    x, y, yaw = laser or (x, y, yaw)
    scans = [s for s in seen.scans if t[0] < s.stamp - late < t[-1]]
    # The laser of the Pioneer sends 181 and 180 ranges in turn, half a step apart. SLAM Toolbox
    # knows only the kind that came first.
    same = lambda s: (len(s.ranges), round(s.angles[0], 4)) == (len(scans[0].ranges), round(scans[0].angles[0], 4))
    scans = [s for s in scans if same(s)]
    rate = (len(scans) - 1) / (scans[-1].stamp - scans[0].stamp)
    scans = scans[::max(1, round(rate / 15))]
    lines = [f"{x:.4f} {y:.4f} {yaw:.5f}"]
    for s in scans:
        at = s.stamp - late
        first, step, ranges = s.angles[0], s.angles[1], s.ranges
        if flipped:
            # From right to left again: SLAM Toolbox cannot do with steps below zero.
            first, ranges = -(first + step * (len(ranges) - 1)), ranges[::-1]
        o = [np.interp(at, t, pose[:, k]) for k in range(3)]
        lines.append(f"{at - scans[0].stamp + 100:.4f} {o[0]:.5f} {o[1]:.5f} {o[2]:.6f} {first:.7f} {step:.9f} "
                     f"{s.limits[0]:.3f} {s.limits[1]:.3f} " + " ".join(f"{v:.3f}" for v in ranges))
    if record.startswith("tum"):
        from truth import track

        real, _ = track(Path(folder) / record, "world", "kinect")
        at = np.array([s.stamp - late for s in scans]) if late else np.array([s.stamp for s in scans])
        near = np.searchsorted(real[:, 0], at).clip(1, len(real) - 1)
        gap = real[near, 0] - real[near - 1, 0]
        p = np.stack([np.interp(at, real[:, 0], real[:, k]) for k in (1, 2, 3)], 1)
        p[(gap > 0.1) | (at < real[0, 0]) | (at > real[-1, 0])] = np.nan
        np.save(path.with_suffix(".truth.npy"), times(p, back(MARKER)))
    path.write_text("\n".join(lines) + "\n")


def read_log(path):
    lines = Path(path).read_text().splitlines()
    return np.array(lines[0].split(), float), [np.array(v.split(), float) for v in lines[1:]]


def ours(log, out, *how):
    """how: map RANGE, go_on RANGE MAP, or localize MAP X Y YAW"""
    args = ["localize", log, *how[1:]] if how[0] == "localize" else [how[0], log, out + ".yaml", *how[1:]]
    done = subprocess.run([TOOL, *map(str, args)], capture_output=True, text=True, check=True)
    Path(out + ".poses").write_text(done.stdout)
    return float(done.stderr.split()[2])


def theirs(log, out, *how):
    """how: map RANGE, go_on RANGE GRAPH X Y YAW sync|lifelong, or localize MAP X Y YAW. The
    graph is what SLAM Toolbox keeps of its own map: OUT.graph. Runs in a process of its own,
    for the domain."""
    import rclpy
    import yaml
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    rclpy.init()
    node = rclpy.create_node("player", parameter_overrides=[Parameter("use_sim_time", value=False)])
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    clock, scans = node.create_publisher(Clock, "/clock", 10), node.create_publisher(LaserScan, "/scan", 10)
    moving, fixed = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    state = {"on_map": None, "map": None}

    def on_tf(m):
        for t in m.transforms:
            if t.header.frame_id == "map":
                p, q = t.transform.translation, t.transform.rotation
                state["on_map"] = (p.x, p.y, 2 * math.atan2(q.z, q.w))

    node.create_subscription(TFMessage, "/tf", on_tf, 100)
    node.create_subscription(OccupancyGrid, "/map", lambda m: state.update(map=m), latched)
    laser, lines = read_log(log)

    def transform(parent, child, t, p):
        m = TransformStamped()
        m.header.stamp, m.header.frame_id, m.child_frame_id = t, parent, child
        m.transform.translation.x, m.transform.translation.y = float(p[0]), float(p[1])
        m.transform.rotation.z, m.transform.rotation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
        return m

    stamp = lambda t: Time(nanoseconds=round(t * 1e9)).to_msg()
    text = open(out + ".ros.txt", "w")
    share = "/opt/ros/jazzy/share/"
    if how[0] != "localize":
        kind = how[6] if how[0] == "go_on" else "sync"
        file = {"sync": "online_sync", "lifelong": "lifelong"}[kind]
        config = yaml.safe_load(open(share + f"slam_toolbox/config/mapper_params_{file}.yaml"))
        config["slam_toolbox"]["ros__parameters"].update(use_sim_time=True, max_laser_range=float(how[1]))
        if how[0] == "go_on":
            config["slam_toolbox"]["ros__parameters"].update(map_file_name=how[2], map_start_pose=[*map(float, how[3:6])])
        run = ["slam_toolbox", f"{kind}_slam_toolbox_node"]
        name = "slam_toolbox"
    else:
        config = {"amcl": yaml.safe_load(open(share + "nav2_bringup/params/nav2_params.yaml"))["amcl"]}
        config["amcl"]["ros__parameters"].update(use_sim_time=True, set_initial_pose=True, initial_pose={
            "x": float(how[2]), "y": float(how[3]), "z": 0.0, "yaw": float(how[4])})
        run, name = ["nav2_amcl", "amcl"], "amcl"
    Path(out + ".params.yaml").write_text(yaml.safe_dump(config))
    groups = [subprocess.Popen(["/opt/ros/jazzy/lib/" + "/".join(run), "--ros-args", "-r", f"__node:={name}",
                                "--params-file", out + ".params.yaml"], stdout=text, stderr=text)]
    poses = []
    try:
        zero = stamp(lines[0][0])
        fixed.sendTransform([transform("base_footprint", "laser", zero, laser)])
        if how[0] == "localize":
            grid = node.create_publisher(OccupancyGrid, "/map", latched)
            grid.publish(read_map(how[1], zero))
        begin = time.monotonic()
        while time.monotonic() < begin + 4:
            clock.publish(Clock(clock=zero))
            moving.sendTransform(transform("odom", "base_footprint", zero, lines[0][1:4]))
            rclpy.spin_once(node, timeout_sec=0.05)
        calls = [subprocess.Popen(["/usr/bin/env", "python3", "-c", LIFECYCLE, name], stdout=text, stderr=text)]
        while calls[0].poll() is None:
            clock.publish(Clock(clock=zero))
            moving.sendTransform(transform("odom", "base_footprint", zero, lines[0][1:4]))
            rclpy.spin_once(node, timeout_sec=0.02)
        begin = time.monotonic()
        for k, v in enumerate(lines):
            t = stamp(v[0])
            clock.publish(Clock(clock=t))
            moving.sendTransform(transform("odom", "base_footprint", t, v[1:4]))
            m = LaserScan()
            m.header.stamp, m.header.frame_id = t, "laser"
            m.angle_min, m.angle_increment = float(v[4]), float(v[5])
            m.angle_max = m.angle_min + m.angle_increment * (len(v) - 9)
            m.range_min, m.range_max = float(v[6]), float(v[7])
            m.ranges = v[8:].astype(np.float32).tolist()
            scans.publish(m)
            until = begin + (lines[k + 1][0] if k + 1 < len(lines) else v[0] + 1) - lines[0][0]
            while (left := until - time.monotonic()) > 0:
                rclpy.spin_once(node, timeout_sec=min(left, 0.01))
            if state["on_map"]:
                poses.append((v[0], *times(state["on_map"], v[1:4])))
        used = sum(cpu(p.pid) for p in groups)
        if how[0] != "localize":
            end = time.monotonic() + 12
            while time.monotonic() < end:
                clock.publish(Clock(clock=stamp(lines[-1][0] + 13 - (end - time.monotonic()))))
                rclpy.spin_once(node, timeout_sec=0.02)
            write_map(state["map"], out)
            keep = [sys.executable, "-c", SERIALIZE, os.path.abspath(out) + ".graph"]
            subprocess.run(keep, stdout=text, stderr=text, timeout=60)
    finally:
        for p in groups:
            p.send_signal(signal.SIGINT)
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()
        rclpy.shutdown()
    Path(out + ".poses").write_text("".join(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f} {p[3]:.5f}\n" for p in poses))
    return used


LIFECYCLE = """
import sys, rclpy
from lifecycle_msgs.srv import ChangeState
rclpy.init(); node = rclpy.create_node('starter'); to = node.create_client(ChangeState, f'/{sys.argv[1]}/change_state')
assert to.wait_for_service(20)
for k in (1, 3):
    r = ChangeState.Request(); r.transition.id = k; f = to.call_async(r); rclpy.spin_until_future_complete(node, f, timeout_sec=20)
    print(k, f.result())
"""


SERIALIZE = """
import sys, rclpy
from slam_toolbox.srv import SerializePoseGraph
rclpy.init(); node = rclpy.create_node('keeper'); to = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
assert to.wait_for_service(20)
f = to.call_async(SerializePoseGraph.Request(filename=sys.argv[1])); rclpy.spin_until_future_complete(node, f, timeout_sec=30)
print(f.result())
"""


def cpu(pid):
    parts = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    return (int(parts[11]) + int(parts[12])) / os.sysconf("SC_CLK_TCK")


def write_map(m, out):
    cells = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
    grey = np.where(cells < 0, 205, np.where(cells >= 65, 0, np.where(cells <= 25, 254, 205))).astype(np.uint8)
    Path(out + ".pgm").write_bytes(f"P5\n{m.info.width} {m.info.height}\n255\n".encode() + grey[::-1].tobytes())
    p = m.info.origin.position
    Path(out + ".yaml").write_text(
        f"image: {Path(out).name}.pgm\nresolution: {m.info.resolution:.4f}\norigin: [{p.x}, {p.y}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")


def load_map(path):
    """Cells as in ROS, resolution, origin."""
    import yaml

    about = yaml.safe_load(Path(path).read_text())
    data = (Path(path).parent / about["image"]).read_bytes()
    head = data.split(maxsplit=4)
    width, height = int(head[1]), int(head[2])
    grey = np.frombuffer(data[-width * height:], np.uint8).reshape(height, width)[::-1]
    return np.where(grey < 90, 100, np.where(grey > 230, 0, -1)), about["resolution"], about["origin"][:2]


def read_map(path, stamp):
    from nav_msgs.msg import OccupancyGrid

    cells, resolution, origin = load_map(path)
    m = OccupancyGrid()
    m.header.stamp, m.header.frame_id = stamp, "map"
    m.info.height, m.info.width = cells.shape
    m.info.resolution = float(resolution)
    m.info.origin.position.x, m.info.origin.position.y = map(float, origin)
    m.info.origin.orientation.w = 1.0
    m.data = cells.astype(int).ravel().tolist()
    return m


def laid(poses, truth):
    """The pose that takes `poses` onto `truth` best."""
    a, b = poses[:, :2], truth[:, :2]
    p, q = a - a.mean(0), b - b.mean(0)
    yaw = math.atan2((p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]).sum(), (p * q).sum())
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([*(b.mean(0) - np.array([[c, -s], [s, c]]) @ a.mean(0)), yaw])


def summary(off):
    off = np.sort(off)
    return f"{100 * off.mean():5.1f} {100 * off[int(0.95 * len(off))]:5.1f} {100 * off[-1]:5.1f}" if len(off) else "    -     -     -"


def poses_of(path, lines):
    """One for each line of the log; none where there was none."""
    got = {round(float(v[0]), 3): v[1:] for v in np.loadtxt(path, ndmin=2)}
    return np.array([got.get(round(v[0], 3), (np.nan,) * 3) for v in lines])


def by_truth(poses, truth, onto=None):
    ok = np.isfinite(poses).all(1) & np.isfinite(truth).all(1)
    onto = laid(poses[ok], truth[ok]) if onto is None else onto
    at = times(onto, poses[ok])
    return np.hypot(*(at[:, :2] - truth[ok, :2]).T), onto


def map_by_truth(path, lines, truth, laser):
    """The pose that takes the map onto the truth: its walls to where the scans saw them."""
    poses = poses_of(path + ".poses", lines)
    onto = by_truth(poses, truth)[1]
    cells, resolution, origin = load_map(path + ".yaml")
    y, x = np.nonzero(cells == 100)
    walls = np.stack([origin[0] + (x + 0.5) * resolution, origin[1] + (y + 0.5) * resolution], 1)
    seen = []
    for k in np.flatnonzero(np.isfinite(truth).all(1))[::12]:
        r = lines[k][8:]
        ok = np.isfinite(r) & (r > 0.3) & (r < 10)
        a = (lines[k][4] + lines[k][5] * np.arange(len(r)))[ok]
        seen.append(times(times(truth[k], laser), np.stack([r[ok] * np.cos(a), r[ok] * np.sin(a), 0 * a], 1)))
    seen = np.concatenate(seen)[::3]
    for limit in (0.4, 0.3, 0.2, 0.15, 0.15, 0.15, 0.15, 0.15, 0.15, 0.15):
        at = times(back(onto), seen)[:, :2]
        off = ((at[:, None] - walls[None]) ** 2).sum(2)
        j = off.argmin(1)
        use = off[np.arange(len(j)), j] < limit ** 2
        onto = laid(walls[j[use]], seen[use])
    return onto


def by_revisits(tracks, laser, lines, most=150):
    """For each track, how far the motion between two scans of one place is off."""
    t = np.array([v[0] for v in lines])
    n = len(lines)
    clouds = {}

    def cloud(k):
        if k not in clouds:
            v = lines[k]
            r = v[8:]
            ok = np.isfinite(r) & (r >= v[6]) & (r <= min(v[7], 15.0))
            a = v[4] + v[5] * np.arange(len(r)) + laser[2]
            clouds[k] = np.stack([laser[0] + r * np.cos(a), laser[1] + r * np.sin(a)], 1)[ok]
        return clouds[k]

    every = np.arange(0, n, max(1, n // 400))
    pairs = set()
    for p in tracks:
        q = p[every]
        d = np.hypot(q[:, None, 0] - q[None, :, 0], q[:, None, 1] - q[None, :, 1])
        i, j = np.nonzero((d < 1.0) & (t[every][None, :] - t[every][:, None] > 30))
        pairs |= {(every[a], every[b]) for a, b in zip(i, j)}
    pairs = sorted(pairs)
    pairs = [pairs[k] for k in np.linspace(0, len(pairs) - 1, min(most, len(pairs))).astype(int)] if pairs else []
    off = [[] for _ in tracks]
    for i, j in pairs:
        ref = rc.reference(cloud(i))
        if ref is None or len(ref[0]) < 40 or len(cloud(j)) < 60:
            continue
        guesses = [times(back(p[i]), p[j]) for p in tracks]
        if not np.isfinite(guesses).all():
            continue
        p = cloud(j)
        fits = [rc.lay(p[::max(1, len(p) // 300)], ref, tuple(g)) for g in guesses]
        best = max(fits, key=lambda f: f[3])
        # One answer only, and one that the walls hold.
        if best[3] < 0.8 or best[4] < 0.05:
            continue
        for o, g in zip(off, guesses):
            o.append(math.hypot(best[0] - g[0], best[1] - g[1]))
    return [np.array(o) for o in off]


def isolated(job):
    """A drive for the ROS nodes, away from the others."""
    kind, k, args = job
    env = {**os.environ, "ROS_DOMAIN_ID": str(100 + k), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
    done = subprocess.run([sys.executable, __file__, "_" + kind, *map(str, args)], env=env, capture_output=True, text=True)
    if done.returncode:
        print(done.stderr[-2000:], file=sys.stderr)
    return float(done.stdout.split()[-1]) if done.returncode == 0 else math.nan


def report(name, who, tracks, lines, laser, truth, cpu_, onto=None):
    odometry = np.array([v[1:4] for v in lines])
    again = by_revisits(tracks, laser, lines)
    print(f"\n{name}: {np.hypot(*np.diff(odometry[::5, :2], axis=0).T).sum():.0f} m, {lines[-1][0] - lines[0][0]:.0f} s, "
          f"{len(again[0])} pairs of scans of one place")
    print("                 off by motion capture    off at places seen again    CPU [s]")
    print("                  mean   95%  most [cm]       mean   95%  most [cm]")
    for w, p, a, c in zip(who, tracks, again, cpu_):
        by = summary(by_truth(p, truth, onto and onto[w])[0]) if truth is not None else summary([])
        print(f"  {w:14} {by}          {summary(a)}         {c:6.1f}")
    sys.stdout.flush()


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "_theirs":
        print(theirs(*sys.argv[2:]))
        return 0
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", choices=["map", "localize"])
    parser.add_argument("folder")
    parser.add_argument("out")
    parser.add_argument("--only", nargs="*", help="drives whose name begins so")
    parser.add_argument("--range", default=str(RANGE), help="that is used [m]")
    parser.add_argument("--ours", action="store_true", help="run only ours again; the others as they were")
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    names = [n for n in DRIVES if not args.only or any(n.startswith(o) for o in args.only)]
    names = [n for n in names if (Path(args.folder) / DRIVES[n][0]).is_dir()]
    with ProcessPoolExecutor(4) as pool:
        list(pool.map(make_log, [args.folder] * len(names), [args.out] * len(names), names))
    log = lambda n: str(out / f"{n}.log")
    if args.what == "map":
        where = lambda n, w: str(out / f"{n}.{w}")
        with ThreadPoolExecutor(4) as pool:
            if args.ours:
                cpu_b = [float((out / f"{n}.toolbox.cpu").read_text()) for n in names]
            else:
                cpu_b = list(pool.map(isolated, [("theirs", k, (log(n), where(n, "toolbox"), "map", args.range))
                                                 for k, n in enumerate(names)]))
                for n, c in zip(names, cpu_b):
                    (out / f"{n}.toolbox.cpu").write_text(str(c))
            cpu_a = list(pool.map(lambda n: ours(log(n), where(n, "ours"), "map", args.range), names))
        for n, a, b in zip(names, cpu_a, cpu_b):
            laser, lines = read_log(log(n))
            truth = out / f"{n}.truth.npy"
            tracks = [np.array([v[1:4] for v in lines])] + [poses_of(where(n, w) + ".poses", lines) for w in ("ours", "toolbox")]
            report(n, ["odometry", "ours", "SLAM Toolbox"], tracks, lines, laser,
                   np.load(truth) if truth.exists() else None, [0, a, b])
    else:
        on_maps(args, out, log)
    return 0


def on_maps(args, out, log):
    """The next days: other drives of the Pioneer on a map of its first one. Its place on the
    map is known from the motion capture, which had the same frame every day."""
    first, others = "tum2", ["tum1", "tum3", "tum4"]
    _, lines = read_log(log(first))
    truth = np.load(out / f"{first}.truth.npy")
    # Where a map lies is told by its walls. The poses it was made with do not know of what was
    # put right in it at the end.
    maps = {w: map_by_truth(str(out / f"{first}.{w}"), lines, truth, read_log(log(first))[0]) for w in ("ours", "toolbox")}
    jobs, titles = [], []
    for n in others:
        _, lines = read_log(log(n))
        real = np.load(out / f"{n}.truth.npy")
        k = int(np.flatnonzero(np.isfinite(real).all(1))[0])
        begin = times(back(np.array([v[1:4] for v in lines])[k]), np.array(lines[0][1:4]))
        for w, onto in maps.items():
            # A little wrong, as when someone points at the place in RViz.
            start = times(times(back(onto), times(real[k], begin)), (0.15, 0.1, 0.1))
            how = ("localize", str(out / f"{first}.{w}.yaml"), *(f"{v:.4f}" for v in start))
            jobs.append((log(n), str(out / f"{n} on {w}"), *how))
            titles.append((n, w, onto, real))
    print({w: [round(float(v), 3) for v in p] for w, p in maps.items()})
    with ThreadPoolExecutor(4) as pool:
        cpu_a = list(pool.map(lambda j: ours(j[0], j[1] + ".ours", *j[2:]), jobs))
        if args.ours:
            cpu_b = [math.nan] * len(jobs)
        else:
            cpu_b = list(pool.map(isolated, [("theirs", 40 + k, (j[0], j[1] + ".amcl", *j[2:]))
                                             for k, j in enumerate(jobs)]))
    print(f"On maps of {first}, off by motion capture, from the third second on.\nIn brackets: the part that is always the same way, x and y\n"
          "                               mean   95%  most [cm]   CPU [s]")
    for (n, w, onto, real), j, a, b in zip(titles, jobs, cpu_a, cpu_b):
        _, lines = read_log(j[0])
        late = np.array([v[0] for v in lines]) > lines[0][0] + 3
        for who, c in (("ours", a), ("amcl", b)):
            p = poses_of(j[1] + f".{who}.poses", lines)
            off, _ = by_truth(p[late], real[late], onto)
            same = np.nanmean((times(back(onto), real) - p)[late, :2], 0) * 100
            print(f"  {n}, map of {w:8} {who:5} {summary(off)}      {c:6.1f}     ({same[0]:.1f}, {same[1]:.1f})")


if __name__ == "__main__":
    sys.exit(main())
