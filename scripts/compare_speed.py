#!/usr/bin/env python3
"""Compare Rust benchmark results against other implementations (C++, Python).

Reads CSV files (algorithm,<lang>_ms,runs) produced by:

  - crates/rust_robotics/examples/speed_comparison.rs  (rust_ms)
  - scripts/speed_comparison.cpp                       (cpp_ms)
  - scripts/speed_comparison.py                        (python_ms)

The first CSV is the baseline (normally Rust). For every other CSV the table
shows its time and the ratio `other / baseline` (>1 means the baseline is
faster).

Usage:
    # Easiest: build + run everything with medians over several repeats
    ./scripts/run_speed_comparison.sh

    # Manual:
    cargo run -p rust_robotics --example speed_comparison --features full --release > /tmp/rust_bench.csv
    g++ -std=c++17 -O3 -DNDEBUG -I/usr/include/eigen3 scripts/speed_comparison.cpp -o /tmp/cpp_bench
    /tmp/cpp_bench > /tmp/cpp_bench.csv
    python3 scripts/speed_comparison.py > /tmp/python_bench.csv
    python3 scripts/compare_speed.py /tmp/rust_bench.csv /tmp/cpp_bench.csv /tmp/python_bench.csv
"""

import csv
import sys

LABELS = {"rust": "Rust", "cpp": "C++", "python": "Python"}


def read_csv(path):
    results = {}
    lang = None
    with open(path) as f:
        reader = csv.DictReader(f)
        ms_key = [k for k in reader.fieldnames if k.endswith("_ms")][0]
        lang = ms_key[: -len("_ms")]
        for row in reader:
            algo = row.get("algorithm", "").strip()
            results[algo] = (float(row[ms_key]), int(row["runs"]))
    return LABELS.get(lang, lang), results


def main():
    if len(sys.argv) < 3:
        print(
            f"Usage: {sys.argv[0]} <baseline_csv> <other_csv> [<other_csv> ...]",
            file=sys.stderr,
        )
        sys.exit(1)

    base_label, base = read_csv(sys.argv[1])
    others = [read_csv(p) for p in sys.argv[2:]]

    cols = [f"{'Algorithm':<16}", f"{base_label + ' (ms)':>12}"]
    for label, _ in others:
        cols.append(f"{label + ' (ms)':>12}")
        cols.append(f"{label + '/' + base_label:>13}")
    cols.append(f"{'Runs':>6}")
    header = " | ".join(cols)
    sep = "-" * len(header)

    print()
    print(sep)
    print(header)
    print(sep)
    for algo, (base_ms, runs) in base.items():
        cells = [f"{algo:<16}", f"{base_ms:>12.3f}"]
        for _, res in others:
            if algo in res:
                ms = res[algo][0]
                ratio = f"{ms / base_ms:.2f}x" if base_ms > 0 else "inf"
                cells += [f"{ms:>12.3f}", f"{ratio:>13}"]
            else:
                cells += [f"{'N/A':>12}", f"{'N/A':>13}"]
        cells.append(f"{runs:>6}")
        print(" | ".join(cells))
    print(sep)
    print()


if __name__ == "__main__":
    main()
