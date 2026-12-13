#!/usr/bin/env bash
# Build and run the Rust / C++ (/ Python) speed comparison and print a table.
#
# Each implementation is run REPEATS times (default 7) and the per-algorithm
# median is reported, which keeps the numbers stable on noisy machines.
#
#   ./scripts/run_speed_comparison.sh            # Rust vs C++ (+ Python if available)
#   REPEATS=11 CXX=clang++ ./scripts/run_speed_comparison.sh
#
# Requirements: a C++17 compiler and Eigen 3 (e.g. `apt install libeigen3-dev`).
# Python results are included when PythonRobotics is cloned to /tmp/PythonRobotics
# (see scripts/speed_comparison.py); set SKIP_PYTHON=1 to skip them.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

REPEATS="${REPEATS:-7}"
CXX="${CXX:-g++}"
EIGEN_INCLUDE="${EIGEN_INCLUDE:-/usr/include/eigen3}"
OUT="${OUT_DIR:-$(mktemp -d)}"
mkdir -p "$OUT"

echo "Building Rust (release)..." >&2
cargo build -q -p rust_robotics --example speed_comparison --features full --release
RUST_BIN="$ROOT/target/release/examples/speed_comparison"

echo "Building C++ ($CXX -O3)..." >&2
"$CXX" -std=c++17 -O3 -DNDEBUG -I"$EIGEN_INCLUDE" scripts/speed_comparison.cpp -o "$OUT/cpp_bench"

LANGS=(rust cpp)
CMDS=("$RUST_BIN" "$OUT/cpp_bench")
if [[ "${SKIP_PYTHON:-0}" != "1" && -d /tmp/PythonRobotics ]]; then
    LANGS+=(python)
    CMDS+=("python3 scripts/speed_comparison.py")
else
    echo "Skipping Python (clone PythonRobotics to /tmp/PythonRobotics to include it)" >&2
fi

# Interleave the implementations (rust, cpp, [python], rust, cpp, ...) so
# machine-load drift affects all of them equally, then take per-algorithm medians.
for lang in "${LANGS[@]}"; do : >"$OUT/${lang}_raw.csv"; done
for ((i = 1; i <= REPEATS; i++)); do
    echo "  round $i/$REPEATS" >&2
    for j in "${!LANGS[@]}"; do
        ${CMDS[$j]} 2>/dev/null | tail -n +2 >>"$OUT/${LANGS[$j]}_raw.csv"
    done
done

CSVS=()
for lang in "${LANGS[@]}"; do
    python3 - "$OUT/${lang}_raw.csv" "$lang" >"$OUT/${lang}_bench.csv" <<'PY'
import statistics, sys
from collections import OrderedDict
rows = OrderedDict()
for line in open(sys.argv[1]):
    algo, ms, runs = line.strip().split(",")
    rows.setdefault(algo, ([], runs))[0].append(float(ms))
print(f"algorithm,{sys.argv[2]}_ms,runs")
for algo, (vals, runs) in rows.items():
    print(f"{algo},{statistics.median(vals):.6f},{runs}")
PY
    CSVS+=("$OUT/${lang}_bench.csv")
done

echo "rustc: $(rustc --version)  |  $CXX: $("$CXX" --version | head -n1)" >&2
python3 scripts/compare_speed.py "${CSVS[@]}"
echo "CSV files: $OUT" >&2
