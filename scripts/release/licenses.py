#!/usr/bin/env python3
"""Writes the licenses of all crates that rr-arm and rr-nav are built from.

    python3 scripts/release/licenses.py x86_64-unknown-linux-gnu > LICENSES-crates.txt

Ends with 1 if a crate comes without the text of its license, unless that is one that is
the same for all.
"""

import json
import pathlib
import subprocess
import sys

NAMES = ("LICENSE", "LICENCE", "COPYING", "COPYRIGHT", "NOTICE", "UNLICENSE")
FEATURES = "planning,control,manipulation"


def crates(target):
    """Those that end up in the programs or help to build them."""
    text = subprocess.run(
        ["cargo", "metadata", "--locked", "--format-version", "1", "--filter-platform", target]
        + ["--manifest-path", "crates/rust_robotics/Cargo.toml"]
        + ["--no-default-features", "--features", FEATURES],
        check=True,
        capture_output=True,
        encoding="utf-8",
    ).stdout
    data = json.loads(text)
    nodes = {node["id"]: node for node in data["resolve"]["nodes"]}
    root = data["resolve"]["root"]
    found, left = set(), [root]
    while left:
        now = left.pop()
        if now in found:
            continue
        found.add(now)
        for dep in nodes[now]["deps"]:
            if any(kind["kind"] != "dev" for kind in dep["dep_kinds"]):
                left.append(dep["pkg"])
    return [p for p in data["packages"] if p["id"] in found and p["source"]]


def main():
    every = {(p["name"], p["version"]): p for target in sys.argv[1:] for p in crates(target)}
    texts = {}
    bad = False
    for (name, version), package in sorted(every.items()):
        folder = pathlib.Path(package["manifest_path"]).parent
        files = sorted(f for f in folder.iterdir() if f.is_file() and f.name.upper().startswith(NAMES))
        if not files and "Apache-2.0" not in (package["license"] or ""):
            print(f"{name} {version} comes without its license: {package['license']}", file=sys.stderr)
            bad = True
        said = "\n\n".join(f.read_text(encoding="utf-8", errors="replace").strip() for f in files)
        said = said or "Used under the Apache License, Version 2.0, whose text is with other crates here."
        texts.setdefault(said, []).append(
            f"{name} {version}, {package['license']}, {package['repository'] or 'https://crates.io/crates/' + name}"
        )
    out = ["rr-arm and rr-nav are built from these crates, too:\n"]
    for said, names in texts.items():
        out += ["=" * 80, *names, "-" * 80, said, ""]
    sys.stdout.reconfigure(encoding="utf-8", newline="\n")
    print("\n".join(out))
    return int(bad or not every)


if __name__ == "__main__":
    sys.exit(main())
