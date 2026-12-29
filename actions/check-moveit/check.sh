#!/usr/bin/env bash
# The steps of action.yml, and of the one in check-nav2. To try them anywhere:
#   CHECK_CONFIG=my_moveit_config RR_ARM=path/to/rr-arm bash check.sh check
#   CHECK_FILES=nav2_params.yaml RR_NAV=path/to/rr-nav bash check.sh check-nav2
set -euo pipefail

# Not a path from GitHub's expressions, which is a wrong one in containers.
repository="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
name="${CHECK_PROGRAM:-rr-arm}"
if [[ "$name" == "rr-nav" ]]; then
  program="${RR_NAV:-$HOME/.cache/rr-nav/rr-nav}"
  features="planning,control"
  crates=(rust_robotics{,_core,_planning,_control,_optimization})
else
  program="${RR_ARM:-$HOME/.cache/rr-arm/rr-arm}"
  features="manipulation"
  crates=(rust_robotics{,_core,_manipulation,_optimization})
fi
output="${GITHUB_OUTPUT:-/dev/null}"

# The Bash of macOS is an old one, and has no sha256sum on some machines.
sums() {
  if command -v sha256sum > /dev/null; then sha256sum "$@"; else shasum -a 256 "$@"; fi
}

# What the program is made of.
sources() {
  (
    cd "$repository"
    find Cargo.toml Cargo.lock "${crates[@]/#/crates/}" \
      \( -name '*.rs' -o -name '*.tsv' -o -name 'Cargo.*' \) -type f | LC_ALL=C sort | while IFS= read -r file; do
        echo "$file"
        cat "$file"
      done
  ) | sums | cut -c1-16
}

# That, and the system that it is made for.
version() {
  local key
  key="$({ sources; cat /etc/os-release 2>/dev/null || uname -a; } | sums | cut -c1-16)"
  echo "key=$key" >> "$output"
  if command -v cargo > /dev/null; then
    echo "cargo=true" >> "$output"
  fi
}

# Takes the program from the release of this version, if it is there, was made of
# the same sources and runs here. Not on Windows. Otherwise it has to be built.
fetch() {
  if fetch_released; then
    echo "fetched=true" >> "$output"
  else
    echo "$name has to be built"
  fi
}

fetch_released() {
  local archive release temporary number
  case "$(uname -s)-$(uname -m)" in
    Linux-x86_64) archive=rust_robotics-linux-x86_64 ;;
    Linux-aarch64) archive=rust_robotics-linux-aarch64 ;;
    Darwin-*) archive=rust_robotics-macos ;;
    *) return 1 ;;
  esac
  command -v curl > /dev/null || return 1
  number="$(sed -n 's/^version = "\(.*\)"/\1/p' "$repository/Cargo.toml" | head -n 1)"
  release="${RR_RELEASES:-https://github.com/rsasaki0109/rust_robotics/releases/download}/v$number"
  temporary="$(mktemp -d)" || return 1
  curl -fsSL --retry 2 -o "$temporary/SOURCES" "$release/SOURCES" || return 1
  if ! grep -qx "$name $(sources)" "$temporary/SOURCES"; then
    echo "The one of v$number was made of other sources"
    return 1
  fi
  curl -fsSL --retry 2 -o "$temporary/SHA256SUMS" "$release/SHA256SUMS" || return 1
  curl -fsSL --retry 2 -o "$temporary/$archive.tar.gz" "$release/$archive.tar.gz" || return 1
  (cd "$temporary" && grep " $archive.tar.gz\$" SHA256SUMS > sum && sums -c sum) || return 1
  tar -xzf "$temporary/$archive.tar.gz" -C "$temporary" || return 1
  "$temporary/$archive/$name" --version || return 1
  mkdir -p "$(dirname "$program")" || return 1
  cp "$temporary/$archive/$name" "$program" || return 1
}

build() {
  local target="${RUNNER_TEMP:-/tmp}/$name-build"
  (
    cd "$repository"
    CARGO_TARGET_DIR="$target" cargo build --release --locked -p rust_robotics --bin "$name" \
      --no-default-features --features "$features"
  )
  mkdir -p "$(dirname "$program")"
  find "$target/release" -maxdepth 1 -name "$name*" -type f ! -name '*.d' ! -name '*.pdb' \
    -exec cp {} "$(dirname "$program")/" \;
}

# Whether colcon was told to look elsewhere, as in what it has built itself.
ignored() {
  local dir="$1"
  while [[ "$dir" == "$workspace"/* ]]; do
    [[ -e "$dir/COLCON_IGNORE" ]] && return 0
    dir="$(dirname "$dir")"
  done
  return 1
}

# The folders of files with such names, without those that are ignored.
folders_of() {
  local file
  while IFS= read -r -d '' file; do
    ignored "$(dirname "$file")" || dirname "$file"
  done < <(find "$workspace" -name .git -prune -o \( "$@" \) -type f -print0 | LC_ALL=C sort -z)
}

check() {
  workspace="$(cd "${GITHUB_WORKSPACE:-.}" && pwd)"
  cd "$workspace"
  local options=(--check)
  [[ "${CHECK_STRICT:-false}" == "true" ]] && options=(--strict)
  local fixed="${RUNNER_TEMP:-/tmp}/rr-arm-fixed"
  rm -rf "$fixed"
  options+=(--fix-srdf "$fixed" --fix "$fixed")
  [[ -n "${CHECK_ROS:-}" ]] && options+=(--ros "$CHECK_ROS")
  [[ -n "${CHECK_UPGRADE_FROM:-}" ]] && options+=(--upgrade-from "$CHECK_UPGRADE_FROM")

  # Everything in the workspace that has a package next to it.
  local dir
  while IFS= read -r dir; do
    options+=(--packages "$dir")
  done < <(folders_of -name package.xml | while IFS= read -r dir; do dirname "$dir"; done | sort -u)
  while IFS= read -r dir; do
    [[ -n "${dir// /}" ]] && options+=(--packages "$dir")
  done <<< "${CHECK_PACKAGES:-}"

  local configs=() line given="${CHECK_CONFIG:-}"
  if [[ -n "${given//[[:space:]]/}" ]]; then
    while IFS= read -r line; do
      [[ -n "${line//[[:space:]]/}" ]] && configs+=("$line")
    done <<< "$given"
  else
    # Packages that have an SRDF somewhere.
    local found=()
    while IFS= read -r dir; do
      while [[ "$dir" == "$workspace"/* && ! -e "$dir/package.xml" ]]; do
        dir="$(dirname "$dir")"
      done
      found+=("$dir")
    done < <(folders_of -name '*.srdf' -o -name '*.srdf.xacro')
    if [[ ${#found[@]} -eq 0 ]]; then
      echo "::error title=rr-arm::There is no .srdf and no .srdf.xacro in the workspace. Was it checked out?"
      exit 2
    fi
    while IFS= read -r dir; do
      configs+=("$dir")
    done < <(printf '%s\n' "${found[@]}" | sort -u)
  fi

  local worst=0 code words
  for line in "${configs[@]}"; do
    if [[ -e "$line" ]]; then
      words=("$line")
    else
      read -r -a words <<< "$line"
    fi
    echo "::group::${words[*]}"
    code=0
    "$program" "${words[@]}" "${options[@]}" || code=$?
    echo "::endgroup::"
    ((code > worst)) && worst=$code
  done
  if [[ -d "$fixed" ]]; then
    echo "fixed=$fixed" >> "$output"
    echo "Files as they should be are in $fixed"
  fi
  exit "$worst"
}

check_nav2() {
  workspace="$(cd "${GITHUB_WORKSPACE:-.}" && pwd)"
  cd "$workspace"
  local options=(--check)
  [[ "${CHECK_STRICT:-false}" == "true" ]] && options=(--strict)
  [[ -n "${CHECK_NAV2:-}" ]] && options+=(--nav2 "$CHECK_NAV2")
  [[ -n "${CHECK_UPGRADE_FROM:-}" ]] && options+=(--upgrade-from "$CHECK_UPGRADE_FROM")
  [[ -n "${CHECK_PARAMETERS:-}" ]] && options+=(--parameters "$CHECK_PARAMETERS")
  local files=() file given="${CHECK_FILES:-}"
  if [[ -n "${given//[[:space:]]/}" ]]; then
    while IFS= read -r file; do
      [[ -n "${file//[[:space:]]/}" ]] && files+=("$file")
    done <<< "$given"
  else
    # Those with parameters for a server of Nav2.
    local servers='(controller|planner|smoother|behavior|recoveries|route|docking)_server|bt_navigator'
    servers+='|(local|global)_costmap|velocity_smoother|collision_monitor|waypoint_follower'
    while IFS= read -r -d '' file; do
      ignored "$(dirname "$file")" && continue
      grep -Eq "^[[:space:]]*/?($servers):" "$file" && grep -q "ros__parameters" "$file" && files+=("${file#"$workspace"/}")
    done < <(find "$workspace" -name .git -prune -o \( -name '*.yaml' -o -name '*.yml' \) -type f -print0 | LC_ALL=C sort -z)
    # Behavior trees that drive somewhere. There is no table of nodes for other versions.
    local nodes='ComputePath(ToPose|ThroughPoses)|FollowPath|SmoothPath|NavigateT(oPose|hroughPoses)'
    nodes+='|Compute(AndTrack)?Route|ClearEntireCostmap|DriveOnHeading|BackUp'
    while [[ -z "${CHECK_PARAMETERS:-}" ]] && IFS= read -r -d '' file; do
      ignored "$(dirname "$file")" && continue
      grep -q "<BehaviorTree" "$file" && grep -Eq "(<| ID=\")($nodes)[[:space:]\"/>]" "$file" && files+=("${file#"$workspace"/}")
    done < <(find "$workspace" -name .git -prune -o -name '*.xml' -type f -print0 | LC_ALL=C sort -z)
    if [[ ${#files[@]} -eq 0 ]]; then
      echo "::error title=rr-nav::There are no parameters and no behavior trees of Nav2 in the workspace. Was it checked out?"
      exit 2
    fi
  fi
  "$program" "${files[@]}" "${options[@]}"
}

case "${1:-}" in
  sources | version | fetch | build | check) "$1" ;;
  check-nav2) check_nav2 ;;
  *) echo "Usage: check.sh sources|version|fetch|build|check|check-nav2" >&2; exit 2 ;;
esac
