#!/usr/bin/env python3
"""Fetches public records of real robots and makes ROS 2 bags of them.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/recorded_robots/fetch.py FOLDER [NAME ...]

They are ROS 1 bags, most of them full of camera pictures. Those are thrown away as they
come in, so that only the laser, odometry, commands and transforms get to the disk, with the
names, stamps and values that the robots gave them. Where they come from is in README.md.
"""

import bz2
import struct
import sys
import urllib.request
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import rosbag2_py
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

CARTOGRAPHER = "https://storage.googleapis.com/cartographer-public-data/bags/"
TUM = "https://cvg.cit.tum.de/rgbd/dataset/freiburg2/rgbd_dataset_freiburg2_"
RECORDS = {  # name: address, how much of it is read [MB]
    "toru1": (CARTOGRAPHER + "toru/hallway_return.bag", None),
    "toru2": (CARTOGRAPHER + "toru/hallway_localization.bag", None),
    "pr2a": (CARTOGRAPHER + "pr2/2011-08-04-23-46-28.bag", 900),
    "pr2b": (CARTOGRAPHER + "pr2/2011-08-24-15-01-39.bag", 900),
    "pr2c": (CARTOGRAPHER + "pr2/2011-09-06-13-20-36.bag", 900),
    "tum1": (TUM + "pioneer_360.bag", None),
    "tum2": (TUM + "pioneer_slam.bag", 1200),
    # These were looked at only after the check was finished.
    "pr2d": (CARTOGRAPHER + "pr2/2011-08-12-22-46-34.bag", 900),
    "pr2e": (CARTOGRAPHER + "pr2/2011-09-15-08-32-46.bag", 900),
    "tum3": (TUM + "pioneer_slam2.bag", 1200),
    "tum4": (TUM + "pioneer_slam3.bag", 1200),
}


class Fields:
    """Reads the fields of a ROS 1 message one after the other."""

    def __init__(self, data):
        self.data, self.at = data, 0

    def get(self, kind):
        values = struct.unpack_from("<" + kind, self.data, self.at)
        self.at += struct.calcsize("<" + kind)
        return values

    def text(self):
        n = self.get("I")[0]
        self.at += n
        return self.data[self.at - n:self.at].decode()

    def header(self, h):
        _, h.stamp.sec, h.stamp.nanosec = self.get("III")
        h.frame_id = self.text()

    def vector(self, v):
        v.x, v.y, v.z = self.get("3d")

    def quaternion(self, q):
        q.x, q.y, q.z, q.w = self.get("4d")


def scan(f):
    m = LaserScan()
    f.header(m.header)
    (m.angle_min, m.angle_max, m.angle_increment, m.time_increment, m.scan_time, m.range_min,
     m.range_max) = f.get("7f")
    m.ranges = list(f.get(f"{f.get('I')[0]}f"))
    return m


def odometry(f):
    m = Odometry()
    f.header(m.header)
    m.child_frame_id = f.text()
    f.vector(m.pose.pose.position)
    f.quaternion(m.pose.pose.orientation)
    m.pose.covariance = list(f.get("36d"))
    f.vector(m.twist.twist.linear)
    f.vector(m.twist.twist.angular)
    return m


def transforms(f):
    m = TFMessage()
    for _ in range(f.get("I")[0]):
        t = TransformStamped()
        f.header(t.header)
        t.child_frame_id = f.text()
        f.vector(t.transform.translation)
        f.quaternion(t.transform.rotation)
        m.transforms.append(t)
    return m


def twist(f):
    m = Twist()
    f.vector(m.linear)
    f.vector(m.angular)
    return m


KINDS = {
    "sensor_msgs/LaserScan": ("sensor_msgs/msg/LaserScan", scan),
    "nav_msgs/Odometry": ("nav_msgs/msg/Odometry", odometry),
    "tf/tfMessage": ("tf2_msgs/msg/TFMessage", transforms),
    "tf2_msgs/TFMessage": ("tf2_msgs/msg/TFMessage", transforms),
    "geometry_msgs/Twist": ("geometry_msgs/msg/Twist", twist),
}


def fields(data):
    out, i = {}, 0
    while i < len(data):
        n = struct.unpack_from("<I", data, i)[0]
        key, _, value = data[i + 4:i + 4 + n].partition(b"=")
        out[key.decode()] = value
        i += 4 + n
    return out


def inside(chunk):
    i = 0
    while i < len(chunk):
        n = struct.unpack_from("<I", chunk, i)[0]
        m = struct.unpack_from("<I", chunk, i + 4 + n)[0]
        yield fields(chunk[i + 4:i + 4 + n]), chunk[i + 8 + n:i + 8 + n + m]
        i += 8 + n + m


def messages(stream, most):
    """(topic, type, nanoseconds, message) of a ROS 1 bag, as it comes in."""
    def read(n):
        data = stream.read(n)
        if len(data) < n:
            raise EOFError
        return data

    if read(13) != b"#ROSBAG V2.0\n":
        raise ValueError("not a ROS 1 bag")
    connections, done = {}, 0
    try:
        while most is None or done < most:
            head = fields(read(struct.unpack("<I", read(4))[0]))
            data = read(struct.unpack("<I", read(4))[0])
            done += len(data)
            if head["op"] != b"\x05":
                continue
            packing = head["compression"]
            if packing not in (b"none", b"bz2"):
                raise ValueError(f"packed with {packing}")
            for h, d in inside(bz2.decompress(data) if packing == b"bz2" else data):
                if h["op"] == b"\x07":
                    connections[h["conn"]] = h["topic"].decode(), fields(d)["type"].decode()
                elif h["op"] == b"\x02":
                    seconds, rest = struct.unpack("<II", h["time"])
                    yield *connections[h["conn"]], seconds * 10**9 + rest, d
    except EOFError:
        pass


def fetch(folder, name):
    address, most = RECORDS[name]
    to = Path(folder) / name
    if to.exists():
        return f"{name}: is there already"
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(to), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    topics, count = set(), 0
    request = urllib.request.Request(address, headers={"User-Agent": "curl/8"})
    with urllib.request.urlopen(request, timeout=60) as stream:
        for topic, kind, when, data in messages(stream, most and most * 10**6):
            if kind not in KINDS:
                continue
            topic = "/" + topic.lstrip("/")
            kind, read = KINDS[kind]
            if topic not in topics:
                writer.create_topic(rosbag2_py.TopicMetadata(
                    id=len(topics), name=topic, type=kind, serialization_format="cdr"))
                topics.add(topic)
            writer.write(topic, serialize_message(read(Fields(data))), when)
            count += 1
    return f"{name}: {count} messages, {', '.join(sorted(topics))}"


def main():
    if len(sys.argv) < 2 or not set(sys.argv[2:]) <= set(RECORDS):
        print(__doc__, "\nNames:", " ".join(RECORDS), file=sys.stderr)
        return 2
    folder = sys.argv[1]
    Path(folder).mkdir(parents=True, exist_ok=True)
    names = sys.argv[2:] or list(RECORDS)
    with ProcessPoolExecutor(3) as pool:
        for line in pool.map(fetch, [folder] * len(names), names):
            print(line, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
