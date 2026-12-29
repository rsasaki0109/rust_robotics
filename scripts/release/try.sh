#!/usr/bin/env bash
# Tries out what build.sh packed, on a computer that needs neither Rust nor ROS:
#   bash scripts/release/try.sh target/dist/rust_robotics-linux-x86_64
# RUN is put before the programs, such as "arch -x86_64".
set -euo pipefail

folder="$(cd "${1:?which folder}" && pwd)"
cd "$(mktemp -d)"
cp -R "$folder/examples" .

# expect CODE TEXT PROGRAM ARGUMENTS...
expect() {
  local code=0 said want="$1" text="$2" program="$folder/$3"
  shift 3
  # shellcheck disable=SC2086
  said="$(${RUN:-} "$program" "$@" 2>&1)" || code=$?
  if [[ "$code" != "$want" || "$said" != *"$text"* ]]; then
    echo "$said"
    echo "WRONG: ended with $code, not $want, or without '$text': $program $*"
    exit 1
  fi
  echo "ok   $(basename "$program") $*"
}

expect 0 "rr-arm " rr-arm --version
expect 0 "rr-nav " rr-nav --version

moveit=examples/moveit/arm_moveit_config
packages=(--packages examples/moveit)
expect 1 "error" rr-arm "$moveit" "${packages[@]}" --check --fix-srdf fixed --fix fixed
cp -R fixed/. examples/moveit/
expect 0 "errors: 0, warnings: 0" rr-arm "$moveit" "${packages[@]}" --check
expect 0 "Planned in" rr-arm examples/moveit/arm_description/urdf/arm.urdf --to 0.3,0.15,0 --tries 5 --save arm
test -s arm/plan.rrarm

expect 1 "Stop it: 1, ignored: 2" rr-nav examples/nav2/nav2_params.yaml --check
expect 0 "right.yaml written" rr-nav examples/nav2/nav2_params.yaml --check --fix right.yaml
expect 0 "" rr-nav right.yaml --strict

# A room of 6 m x 3 m.
{
  echo "P2 60 30 255"
  for ((y = 0; y < 30; y++)); do
    for ((x = 0; x < 60; x++)); do
      if ((x == 0 || y == 0 || x == 59 || y == 29)); then echo 0; else echo 255; fi
    done
  done
} > map.pgm
printf '%s\n' "image: map.pgm" "resolution: 0.1" "origin: [0, 0, 0]" "negate: 0" \
  "occupied_thresh: 0.65" "free_thresh: 0.25" > map.yaml
expect 0 "Arrived at" rr-nav right.yaml --map map.yaml --from 1,1 --to 5,1 --save drive.rr
test -s drive.rr
