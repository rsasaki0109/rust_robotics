"""Drives and checks in 3D maps that were recorded in the real world. See README.md.

    python scripts/recorded_maps/run.py fetch FOLDER
    python scripts/recorded_maps/run.py drive FOLDER
    python scripts/recorded_maps/run.py replay FOLDER
    python scripts/recorded_maps/run.py kerbs FOLDER

Needs numpy, and Rust for all but the first."""

import concurrent.futures
import os
import struct
import subprocess
import sys
import tarfile
import urllib.request
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ZENODO = "https://zenodo.org/api/records/{}/files/{}/content"
STREETS = ["CS1.las", "CS2.las", "CS3.las", "CS4.las"]
# In the archive of NavMap, by the names they get here.
NAVMAP = {
    "real/two_floors_carved.pcd": "house.pcd",
    "real/two_floors_bonxai.pcd": "house_thin.pcd",
    "clouds/parking_garage_lidar_full.pcd": "garage.pcd",
    "real/poses_03.npz": "poses.npz",
    "real/scans_03.npz": "scans.npz",
}
# Name, map, settings, from, to. The building has no kerbs, but the map of it is rough.
ROUGH = {"SCATTER": "0.04"}
DRIVES = [
    ("building, down to the other storey", "house.pcd", ROUGH, "0,0,-0.1", "0,-0.6,-4.1"),
    ("building, up again", "house.pcd", ROUGH, "0,-0.6,-4.1", "0,0,-0.1"),
    ("the same, smoothed only where it scatters", "house.pcd", {}, "0,0,-0.1", "0,-0.6,-4.1"),
    ("building, from the far end", "house.pcd", ROUGH, "25,2.5,-0.3", "25,1,-4.75"),
    ("building, thin map, down", "house_thin.pcd", ROUGH, "0,0,-0.1", "0,-0.6,-4.1"),
    ("building, thin map, up", "house_thin.pcd", ROUGH, "0,-0.6,-4.1", "0,0,-0.1"),
    ("street 1", "CS1.las", {}, "-17.35,10.15,-1.90", "-16.75,-0.85,-2.01"),
    ("street 1, second", "CS1.las", {}, "14.15,6.35,-2.20", "-15.45,5.35,-2.08"),
    ("street 2", "CS2.las", {}, "-21.55,3.75,-2.59", "17.85,5.65,-1.40"),
    ("street 2, second", "CS2.las", {}, "-25.15,-7.75,-3.08", "14.05,6.95,-1.39"),
    ("street 3", "CS3.las", {}, "-19.75,6.55,-1.40", "-18.35,-1.65,-2.16"),
    ("street 3, second", "CS3.las", {}, "-15.55,6.15,-1.72", "-15.35,2.65,-2.03"),
    ("street 4", "CS4.las", {}, "-28.35,-18.85,-3.73", "26.85,0.45,-3.11"),
    ("street 4, second", "CS4.las", {}, "-22.55,-9.05,-3.52", "26.85,5.65,-3.06"),
    ("garage (simulated), up two storeys", "garage.pcd", {}, "-13,-0.6,0", "12.15,-0.85,4.69"),
    ("the same, cells of 0.15 m", "garage.pcd", {"CELL": "0.15"}, "-13,-0.6,0", "12.15,-0.85,4.69"),
    ("the same, cells of 0.2 m", "garage.pcd", {"CELL": "0.2"}, "-13,-0.6,0", "12.15,-0.85,4.69"),
    ("the same, down again", "garage.pcd", {"CELL": "0.2"}, "12.15,-0.85,4.69", "-13,-0.6,0"),
]
KINDS = ["pavement", "road", "ramp", "kerb", "riser", "tread"]


def download(record, name):
    request = urllib.request.Request(
        ZENODO.format(record, name), headers={"User-Agent": "curl/8"}
    )
    return urllib.request.urlopen(request)


def save(source, path):
    part = path.with_name(path.name + ".part")
    with open(part, "wb") as file:
        while block := source.read(1 << 20):
            file.write(block)
    part.rename(path)
    print(path, flush=True)


def fetch(folder):
    folder.mkdir(parents=True, exist_ok=True)
    for name in STREETS:
        if not (folder / name).exists():
            save(download(23724440, name), folder / name)
    wanted = {k: v for k, v in NAVMAP.items() if not (folder / v).exists()}
    if wanted:
        # 2.2 GB, of which only the beginning is read.
        source = download(23434551, "navmap_paper_data.tar.gz")
        with tarfile.open(fileobj=source, mode="r|gz") as archive:
            for member in archive:
                name = wanted.pop(member.name.removeprefix("./"), None)
                if name and member.isfile():
                    save(archive.extractfile(member), folder / name)
                if not wanted:
                    break
    if not (folder / "scans.bin").exists():
        write_scans(folder)


def write_scans(folder):
    """What the lidar saw, in the coordinates of the map, for `replay`."""
    poses = np.load(folder / "poses.npz")
    scans = np.load(folder / "scans.npz")
    points, sizes = scans["points"], scans["sizes"]
    ends = np.cumsum(sizes)
    with open(folder / "scans.bin", "wb") as file:
        file.write(struct.pack("<Q", len(sizes)))
        for time, pose, end, n in zip(poses["stamps"], poses["poses"], ends, sizes):
            seen = points[end - n : end] @ pose[:3, :3].T + pose[:3, 3]
            seen = seen[np.isfinite(seen).all(axis=1)]
            yaw = np.arctan2(pose[1, 0], pose[0, 0])
            time -= poses["stamps"][0]
            file.write(struct.pack("<5dQ", time, *pose[:3, 3], yaw, len(seen)))
            file.write(seen.astype("<f4").tobytes())


def build():
    example = ["--example", "headless_recorded_map", "--features", "planning,control"]
    command = ["cargo", "build", "--release", "-q", "-p", "rust_robotics", *example]
    subprocess.run(command, cwd=ROOT, check=True)
    target = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target"))
    return ROOT / target / "release" / "examples" / "headless_recorded_map"


def run(program, *args, settings):
    env = os.environ | settings
    done = subprocess.run(
        [program, *map(str, args)], env=env, capture_output=True, text=True
    )
    return done.stdout + done.stderr


def drive(folder):
    program = build()

    def one(job):
        _, name, settings, start, goal = job
        return run(program, folder / name, "drive", start, goal, settings=settings)

    with concurrent.futures.ThreadPoolExecutor(max(1, (os.cpu_count() or 2) - 1)) as pool:
        for job, out in zip(DRIVES, pool.map(one, DRIVES)):
            print(f"== {job[0]}: {'arrived' if 'Reached' in out else 'DID NOT ARRIVE'}")
            lines = out.splitlines()
            print("\n".join(f"   {line}" for line in lines if " s  (" not in line))


def read_las(path):
    """Points and their classes."""
    data = path.read_bytes()
    (offset,) = struct.unpack_from("<I", data, 96)
    _, length, n = struct.unpack_from("<BHI", data, 104)
    rows = np.frombuffer(data, np.uint8, n * length, offset).reshape(n, length)
    scale = np.array(struct.unpack_from("<6d", data, 131))
    return rows[:, :12].copy().view("<i4") * scale[:3] + scale[3:], rows[:, 15]


def kerbs(folder):
    """How much of what people marked as kerb, road and so on is free ground."""
    program = build()
    for name in STREETS:
        out = folder / (name + ".ground.txt")
        run(program, folder / name, "ground", out, settings={"CELL": "0.1"})
        points, kinds = read_las(folder / name)
        free = defaultdict(list)
        for x, y, z, is_free in np.loadtxt(out):
            if is_free:
                free[int(x // 0.1), int(y // 0.1)].append(z)
        random = np.random.default_rng(1)
        shares = []
        for kind, title in enumerate(KINDS):
            some = points[kinds == kind]
            if len(some) == 0:
                continue
            some = some[random.integers(0, len(some), 5000)]
            on = [
                any(abs(z - p[2]) < 0.1 for z in free.get((int(p[0] // 0.1), int(p[1] // 0.1)), ()))
                for p in some
            ]
            shares.append(f"{title} {100 * np.mean(on):.1f} %")
        print(f"{name}: free are " + ", ".join(shares), flush=True)


def replay(folder):
    scans = folder / "scans.bin"
    print(run(build(), folder / "house.pcd", "replay", scans, settings=ROUGH))


if __name__ == "__main__":
    parts = {"fetch": fetch, "drive": drive, "replay": replay, "kerbs": kerbs}
    if len(sys.argv) != 3 or sys.argv[1] not in parts:
        sys.exit(__doc__)
    parts[sys.argv[1]](Path(sys.argv[2]).resolve())
