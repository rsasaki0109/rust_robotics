#!/usr/bin/env python3
"""Compare the Rust, C++ and Python benchmark implementations beyond speed.

Uses the same three programs as the speed comparison:

  - crates/rust_robotics/examples/speed_comparison.rs
  - scripts/speed_comparison.cpp
  - scripts/speed_comparison.py   (needs PythonRobotics in /tmp/PythonRobotics)

and reports, as Markdown:

  1. Result agreement  -- the computed outputs (path length, final EKF state,
                          spline samples, ...) side by side, checked against Rust
  2. Peak memory       -- max RSS of a process that runs one benchmark
  3. Artifact size     -- stripped executable size
  4. Build time        -- C++ compile vs Rust rebuild of the example
                          (and, with --cold-build, Rust from scratch incl. deps)
  5. Memory safety     -- C++ under AddressSanitizer + UBSan, and the number of
                          `unsafe` blocks in the Rust algorithm modules

Usage:
    python3 scripts/evaluate_implementations.py [--cold-build] [--output report.md]

Environment: CXX (default g++), EIGEN_INCLUDE (default /usr/include/eigen3).
"""

import argparse
import csv
import io
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CXX = os.environ.get("CXX", "g++")
EIGEN = os.environ.get("EIGEN_INCLUDE", "/usr/include/eigen3")
CPP_SRC = ROOT / "scripts" / "speed_comparison.cpp"
PY_SRC = ROOT / "scripts" / "speed_comparison.py"
RUST_BIN = ROOT / "target" / "release" / "examples" / "speed_comparison"
ALGORITHMS = ["a_star", "rrt", "ekf", "cubic_spline"]
# Rust modules that implement the benchmarked algorithms.
RUST_MODULES = [
    "crates/rust_robotics_planning/src/a_star.rs",
    "crates/rust_robotics_planning/src/grid.rs",
    "crates/rust_robotics_planning/src/rrt.rs",
    "crates/rust_robotics_localization/src/ekf.rs",
    "crates/rust_robotics_planning/src/cubic_spline_planner.rs",
]
# RRT uses unseeded random sampling, so its metrics are statistics over 200
# trials and are compared with a loose tolerance.
STATISTICAL = {"rrt"}


def log(msg):
    print(msg, file=sys.stderr, flush=True)


def run(cmd, **kw):
    return subprocess.run(cmd, cwd=ROOT, check=True, text=True, capture_output=True, **kw)


def timed(cmd, env=None):
    start = time.perf_counter()
    subprocess.run(cmd, cwd=ROOT, check=True, env=env, stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL)
    return time.perf_counter() - start


# Forking from Python would charge the interpreter's memory to the child, so a
# tiny C helper does fork + exec + wait4 and prints the child's max RSS (KiB).
RSS_HELPER_SRC = r"""
#include <stdio.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
#include <fcntl.h>
int main(int argc, char **argv) {
    pid_t pid = fork();
    if (pid == 0) {
        int null = open("/dev/null", O_WRONLY);
        dup2(null, 1); dup2(null, 2);
        execvp(argv[1], argv + 1);
        _exit(127);
    }
    int status; struct rusage ru;
    wait4(pid, &status, 0, &ru);
    printf("%ld\n", ru.ru_maxrss);
    return WIFEXITED(status) ? WEXITSTATUS(status) : 1;
}
"""


def build_rss_helper(workdir):
    src = Path(workdir) / "peak_rss.c"
    src.write_text(RSS_HELPER_SRC)
    exe = Path(workdir) / "peak_rss"
    cc = os.environ.get("CC", "cc")
    subprocess.run([cc, "-O2", str(src), "-o", str(exe)], check=True)
    return exe


def peak_rss_mb(helper, cmd):
    """Run cmd and return the max RSS of that one process, in MiB."""
    out = subprocess.run([str(helper)] + cmd, cwd=ROOT, check=True, text=True,
                         capture_output=True).stdout
    return int(out.strip()) / 1024.0  # Linux reports KiB


def stripped_size_kb(path, workdir):
    copy = Path(workdir) / (Path(path).name + ".stripped")
    shutil.copy(path, copy)
    subprocess.run(["strip", str(copy)], check=True)
    return copy.stat().st_size / 1024.0


def parse_results(text):
    out = {}
    for row in csv.DictReader(io.StringIO(text)):
        out[(row["algorithm"], row["metric"])] = float(row["value"])
    return out


def fmt(v):
    if v == int(v) and abs(v) < 1e6:
        return str(int(v))
    return f"{v:.6f}"


def agreement(algo, base, other):
    if other is None:
        return "N/A"
    diff = abs(other - base)
    scale = max(abs(base), 1e-12)
    if algo in STATISTICAL:
        return "≈ (random)" if diff / scale <= 0.05 else f"differs ({diff / scale:.1%})"
    if diff <= 1e-9 * max(1.0, abs(base)):
        return "exact"
    return f"**differs** (Δ={diff:.4g})"


def count_rust_unsafe():
    total = 0
    for rel in RUST_MODULES:
        text = (ROOT / rel).read_text()
        total += len(re.findall(r"\bunsafe\b", text))
    return total


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cold-build", action="store_true",
                        help="also time a from-scratch Rust build (all deps, several minutes)")
    parser.add_argument("--output", help="write the Markdown report to this file too")
    args = parser.parse_args()

    work = tempfile.mkdtemp(prefix="impl_eval_")
    cpp_bin = Path(work) / "cpp_bench"
    have_python = Path("/tmp/PythonRobotics").is_dir()
    if not have_python:
        log("PythonRobotics not found in /tmp/PythonRobotics: skipping Python columns")

    # --- build -------------------------------------------------------------
    log("Building Rust example (release)...")
    run(["cargo", "build", "-q", "-p", "rust_robotics", "--example", "speed_comparison",
         "--features", "full", "--release"])
    log("Timing Rust rebuild of the example...")
    (ROOT / "crates/rust_robotics/examples/speed_comparison.rs").touch()
    rust_rebuild_s = timed(["cargo", "build", "-q", "-p", "rust_robotics", "--example",
                            "speed_comparison", "--features", "full", "--release"])
    rust_cold_s = None
    if args.cold_build:
        log("Timing cold Rust build (fresh target dir, all dependencies)...")
        env = dict(os.environ, CARGO_TARGET_DIR=str(Path(work) / "cold_target"))
        rust_cold_s = timed(["cargo", "build", "-q", "-p", "rust_robotics", "--example",
                             "speed_comparison", "--features", "full", "--release"], env=env)
        shutil.rmtree(Path(work) / "cold_target", ignore_errors=True)
    log(f"Timing C++ build ({CXX} -O3)...")
    cpp_build_s = timed([CXX, "-std=c++17", "-O3", "-DNDEBUG", f"-I{EIGEN}", str(CPP_SRC),
                         "-o", str(cpp_bin)])

    impls = {"Rust": [str(RUST_BIN)], "C++": [str(cpp_bin)]}
    if have_python:
        impls["Python"] = [sys.executable, str(PY_SRC)]

    # --- 1. result agreement ------------------------------------------------
    log("Collecting results...")
    results = {name: parse_results(run(cmd + ["--results"]).stdout) for name, cmd in impls.items()}

    # --- 2. peak memory -----------------------------------------------------
    log("Measuring peak memory...")
    helper = build_rss_helper(work)
    rss = {name: {a: peak_rss_mb(helper, cmd + ["--only", a]) for a in ALGORITHMS}
           for name, cmd in impls.items()}
    rss_floor = peak_rss_mb(helper, ["true"])

    # --- 3. size ------------------------------------------------------------
    sizes = {"Rust": stripped_size_kb(RUST_BIN, work), "C++": stripped_size_kb(cpp_bin, work)}

    # --- 5. safety ----------------------------------------------------------
    log("Running C++ under AddressSanitizer + UndefinedBehaviorSanitizer...")
    asan_bin = Path(work) / "cpp_bench_asan"
    run([CXX, "-std=c++17", "-O1", "-g", "-fsanitize=address,undefined",
         "-fno-sanitize-recover=all", f"-I{EIGEN}", str(CPP_SRC), "-o", str(asan_bin)])
    asan = subprocess.run([str(asan_bin)], cwd=ROOT, text=True, capture_output=True)
    asan_ok = asan.returncode == 0 and "runtime error" not in asan.stderr
    rust_unsafe = count_rust_unsafe()

    # --- report -------------------------------------------------------------
    names = list(impls)
    others = [n for n in names if n != "Rust"]
    lines = []
    w = lines.append
    w("## Implementation evaluation (Rust vs C++ vs Python)\n")
    w(f"rustc: `{run(['rustc', '--version']).stdout.strip()}` · "
      f"{CXX}: `{run([CXX, '--version']).stdout.splitlines()[0]}` · "
      f"python: `{sys.version.split()[0]}`\n")

    w("### 1. Result agreement (Rust as reference)\n")
    head = "| Algorithm | Metric | " + " | ".join(names) + " | " + \
        " | ".join(f"{o} vs Rust" for o in others) + " |"
    w(head)
    w("|" + "---|" * (2 + len(names) + len(others)))
    for (algo, metric), base in results["Rust"].items():
        vals = [fmt(results[n].get((algo, metric), float("nan"))) for n in names]
        verdicts = [agreement(algo, base, results[o].get((algo, metric))) for o in others]
        w(f"| {algo} | {metric} | " + " | ".join(vals) + " | " + " | ".join(verdicts) + " |")
    w("")
    w("RRT samples randomly (unseeded) in every language, so its rows are statistics over "
      "200 trials and only need to be close.\n")

    w("### 2. Peak memory (max RSS of a process running one benchmark, MiB)\n")
    w("| Algorithm | " + " | ".join(names) + " |")
    w("|---|" + "---:|" * len(names))
    for a in ALGORITHMS:
        w(f"| {a} | " + " | ".join(f"{rss[n][a]:.1f}" for n in names) + " |")
    w("")
    w(f"Includes each runtime's baseline (Python interpreter + NumPy, C++ libstdc++, Rust std); "
      f"an empty process (`true`) measures {rss_floor:.1f} MiB with the same method.\n")

    w("### 3. Executable size (stripped)\n")
    w("| | Rust | C++ |")
    w("|---|---:|---:|")
    w(f"| size (KiB) | {sizes['Rust']:.0f} | {sizes['C++']:.0f} |")
    w("")
    w("Rust links its standard library statically; the C++ binary links libstdc++ dynamically "
      "(a shared library of about 2.5 MiB that is not counted here).\n")

    w("### 4. Build time (seconds)\n")
    w("| Build | Time (s) |")
    w("|---|---:|")
    w(f"| C++: compile `speed_comparison.cpp` (`{CXX} -O3`, header-only Eigen) | {cpp_build_s:.1f} |")
    w(f"| Rust: rebuild the example after editing it (deps already built) | {rust_rebuild_s:.1f} |")
    if rust_cold_s is not None:
        w(f"| Rust: from scratch, all workspace crates + dependencies | {rust_cold_s:.1f} |")
    w("")

    w("### 5. Memory safety\n")
    w("| Check | Result |")
    w("|---|---|")
    w(f"| C++ under ASan + UBSan (all four benchmarks) | "
      f"{'clean' if asan_ok else '**errors reported**'} |")
    w(f"| `unsafe` in the Rust algorithm modules ({len(RUST_MODULES)} files) | {rust_unsafe} |")
    w("")
    if not asan_ok:
        w("```\n" + asan.stderr[-2000:] + "\n```\n")

    report = "\n".join(lines)
    print(report)
    if args.output:
        Path(args.output).write_text(report + "\n")
    shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    main()
