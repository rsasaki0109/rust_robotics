#!/usr/bin/env bash
# Puts next to what build.sh packed what the actions ask for: the checksums, and which
# sources the programs were made of.
#   bash scripts/release/collect.sh target/dist
set -euo pipefail

repository="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "${1:?which folder}"
for program in rr-arm rr-nav; do
  echo "$program $(CHECK_PROGRAM=$program bash "$repository/actions/check-moveit/check.sh" sources)"
done > SOURCES
sha256sum -- *.tar.gz *.zip SOURCES > SHA256SUMS
cat SHA256SUMS SOURCES
