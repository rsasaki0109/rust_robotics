#!/usr/bin/env bash
set -euo pipefail

mode="${1:---check}"
case "$mode" in
  --check|--publish) ;;
  *) echo "usage: $0 [--check|--publish]" >&2; exit 2 ;;
esac

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"

cargo_bin="${CARGO:-cargo}"
if ! command -v "$cargo_bin" >/dev/null 2>&1; then
  if [[ -x "$HOME/.cargo/bin/cargo.exe" ]]; then
    cargo_bin="$HOME/.cargo/bin/cargo.exe"
  else
    echo "cargo was not found; set CARGO to its executable path" >&2
    exit 1
  fi
fi

version="$(sed -n '/^\[workspace.package\]/,/^\[/s/^version = "\([^"]*\)"/\1/p' Cargo.toml | head -n 1)"
if [[ -z "$version" ]]; then
  echo "could not read workspace.package.version" >&2
  exit 1
fi

# Has a version of its own, and is not a member of the workspace.
vendored=rust_robotics_nearest_neighbor
vendored_manifest=vendor/nearest_neighbor/Cargo.toml
vendored_version="$(sed -n 's/^version = "\([^"]*\)"/\1/p' "$vendored_manifest" | head -n 1)"

packages=(
  rust_robotics_core
  rust_robotics_optimization
  rust_robotics_planning
  rust_robotics_localization
  rust_robotics_control
  rust_robotics_mapping
  rust_robotics_viz
  rust_robotics_slam
  rust_robotics_manipulation
  rust_robotics
)

# Asks the index that cargo uses; the web API of crates.io turns plain curl away.
is_published() {
  local reply status
  reply="$(curl --silent --show-error --location --write-out '\n%{http_code}' \
    "https://index.crates.io/${1:0:2}/${1:2:2}/$1")" || exit 1
  status="${reply##*$'\n'}"
  case "$status" in
    200) grep -qF "\"vers\":\"$2\"" <<<"$reply" ;;
    404) return 1 ;;
    *) echo "could not look up $1 on crates.io: HTTP $status" >&2; exit 1 ;;
  esac
}

# A version on crates.io cannot be changed. If the source here is another one,
# users would get the old source.
check_vendored_source() {
  is_published "$vendored" "$vendored_version" || return 0
  local dir
  dir="$(mktemp -d)"
  curl --fail --silent --show-error --location \
    "https://static.crates.io/crates/${vendored}/${vendored}-${vendored_version}.crate" |
    tar -xz -C "$dir"
  if ! diff -r "$dir/${vendored}-${vendored_version}/src" vendor/nearest_neighbor/src >/dev/null; then
    echo "${vendored} ${vendored_version} on crates.io has another source; raise its version" >&2
    return 1
  fi
}

wait_for_version() {
  local package="$1"
  local version="${2:-$version}"
  local attempts=30
  for ((i = 1; i <= attempts; i++)); do
    if is_published "$package" "$version"; then
      echo "${package} ${version} is visible on crates.io"
      return 0
    fi
    echo "waiting for ${package} ${version} to reach crates.io (${i}/${attempts})"
    sleep 10
  done
  echo "timed out waiting for ${package} ${version}" >&2
  return 1
}

echo "validating RustRobotics ${version}"
check_vendored_source
"$cargo_bin" fmt --all -- --check
"$cargo_bin" check -p rust_robotics --all-features
"$cargo_bin" test -p rust_robotics --lib
"$cargo_bin" package --manifest-path vendor/nearest_neighbor/Cargo.toml --allow-dirty
"$cargo_bin" package -p rust_robotics_core --allow-dirty
"$cargo_bin" package --workspace --no-verify --allow-dirty --exclude rust_robotics_playground

if [[ "$mode" == "--check" ]]; then
  echo "release preflight passed; no crates were published"
  exit 0
fi

: "${CARGO_REGISTRY_TOKEN:?CARGO_REGISTRY_TOKEN is required for --publish}"

if is_published "$vendored" "$vendored_version"; then
  echo "skipping ${vendored} ${vendored_version}; already published"
else
  "$cargo_bin" publish --manifest-path "$vendored_manifest"
  wait_for_version "$vendored" "$vendored_version"
fi

for package in "${packages[@]}"; do
  if is_published "$package" "$version"; then
    echo "skipping ${package} ${version}; already published"
    continue
  fi
  "$cargo_bin" publish -p "$package"
  wait_for_version "$package"
done

echo "all RustRobotics ${version} crates are published"
