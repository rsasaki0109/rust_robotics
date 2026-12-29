#!/usr/bin/env bash
# Builds rr-arm and rr-nav for the computer that this runs on, and packs them with an
# example and all licenses, for those who have no Rust:
#   bash scripts/release/build.sh target/dist
# On Linux it needs Docker, and what it builds runs with glibc 2.28 or later (Ubuntu 20.04).
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../.."
mkdir -p "${1:?where to}"
out="$(cd "$1" && pwd)"
build="$PWD/target/release-build"

RUST_ROBOTICS_COMMIT="$(git rev-parse --short=9 HEAD)"
export RUST_ROBOTICS_COMMIT CARGO_PROFILE_RELEASE_STRIP=true CARGO_TARGET_DIR="$build"
arguments=(build --release --locked -p rust_robotics --bins
  --no-default-features --features "planning,control,manipulation")

end="" pack="tar.gz"
case "$(uname -s)" in
  Linux)
    name="rust_robotics-linux-$(uname -m)"
    targets=("$(uname -m)-unknown-linux-gnu")
    # The old libraries of the image, and the Rust of this computer.
    image="${MANYLINUX:-quay.io/pypa/manylinux_2_28_$(uname -m):2026.12.26-1}"
    rust="$(rustc --print sysroot)"
    cargo_home="${CARGO_HOME:-$HOME/.cargo}"
    cargo fetch --locked --target "${targets[0]}"
    mkdir -p "$build"
    docker run --rm --network none --user "$(id -u):$(id -g)" \
      -v "$PWD:$PWD" -v "$rust:$rust:ro" -v "$cargo_home:$cargo_home" -w "$PWD" \
      -e HOME=/tmp -e PATH="$rust/bin:/opt/rh/gcc-toolset-14/root/usr/bin:/usr/local/bin:/usr/bin:/bin" \
      -e CARGO_HOME="$cargo_home" -e CARGO_TARGET_DIR -e CARGO_PROFILE_RELEASE_STRIP -e RUST_ROBOTICS_COMMIT \
      "$image" cargo "${arguments[@]}" --offline --target "${targets[0]}"
    ;;
  Darwin)
    name="rust_robotics-macos"
    targets=(aarch64-apple-darwin x86_64-apple-darwin)
    for target in "${targets[@]}"; do cargo "${arguments[@]}" --target "$target"; done
    ;;
  *)
    name="rust_robotics-windows-x86_64" end=".exe" pack="zip"
    targets=(x86_64-pc-windows-msvc)
    # Without this, it asks for the runtime of Visual C++.
    RUSTFLAGS="-C target-feature=+crt-static" cargo "${arguments[@]}" --target "${targets[0]}"
    ;;
esac

folder="$out/$name"
rm -rf "$folder"
mkdir -p "$folder/examples"
for program in rr-arm rr-nav; do
  made=()
  for target in "${targets[@]}"; do made+=("$build/$target/release/$program$end"); done
  if [[ ${#made[@]} -gt 1 ]]; then
    lipo -create "${made[@]}" -output "$folder/$program"
  else
    cp "${made[0]}" "$folder/"
  fi
done
cp LICENSE "$folder/LICENSE.txt"
cp THIRD_PARTY_NOTICES.md scripts/release/README.txt "$folder/"
cp "$(rustc --print sysroot)/share/doc/rust/COPYRIGHT-library.html" "$folder/LICENSES-rust.html"
cp -R actions/check-moveit/example "$folder/examples/moveit"
cp -R actions/check-nav2/example "$folder/examples/nav2"
python="$(command -v python3 || command -v python)"
"$python" -I scripts/release/licenses.py "${targets[@]}" > "$folder/LICENSES-crates.txt"

cd "$out"
if [[ "$pack" == "zip" ]]; then
  "$python" -I -c 'import shutil, sys; shutil.make_archive(sys.argv[1], "zip", ".", sys.argv[1])' "$name"
else
  tar -czf "$name.tar.gz" "$name"
fi
ls -l "$out" "$folder"
