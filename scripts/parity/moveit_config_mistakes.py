#!/usr/bin/env python3
"""Makes mistakes in a good configuration, to see what MoveIt and `rr-arm --check` make of them.

    python3 scripts/parity/moveit_config_mistakes.py GOOD_CONFIG OUT COUNT [SEED]

Writes COUNT folders with one or two mistakes each, and what they are to OUT/mistakes.json: a letter in a name or a
word that is missing, twice, swapped or another, a number without its point or in quotes, a line that is missing, or an
item of a list that is.
"""

import json
import os
import random
import re
import shutil
import sys

FILES = ["kinematics.yaml", "joint_limits.yaml", "ompl_planning.yaml", "moveit_controllers.yaml", "ros2_controllers.yaml"]
LETTERS = "abcdefghijklmnopqrstuvwxyz"


def misspelt(word, chance):
    """With one letter wrong."""
    at = [k for k, c in enumerate(word) if c.isalpha()]
    if len(at) < 3:
        return None
    k = chance.choice(at[1:])
    return chance.choice(
        [
            word[:k] + word[k + 1 :],
            word[:k] + word[k] + word[k:],
            word[: k - 1] + word[k] + word[k - 1] + word[k + 1 :],
            word[:k] + chance.choice(LETTERS) + word[k + 1 :],
        ]
    )


def mistake(lines, chance):
    """Changes one line. Returns what was done, or nothing if it did not work out."""
    k = chance.randrange(len(lines))
    line = lines[k]
    code = line.split(" #")[0].rstrip()
    if not code.strip() or code.strip().startswith("#"):
        return None
    match = re.match(r"^(\s*(?:- )?)([^:\s]+(?:::[^:\s]+)?)(:?)(?:\s+(.*))?$", code)
    if not match:
        return None
    space, name, colon, value = match.groups()
    kind = chance.choice(["name", "name", "name", "value", "value", "gone"])
    if kind == "name":
        new = misspelt(name, chance)
        if not new or new == name:
            return None
        lines[k] = f"{space}{new}{colon}{' ' + value if value else ''}"
    elif kind == "value" and value:
        if re.fullmatch(r"-?\d+\.\d*", value):
            new = chance.choice([str(max(1, round(float(value)))), f'"{value}"'])
        elif value in ("true", "false"):
            new = chance.choice([f'"{value}"', "false" if value == "true" else "true"])
        else:
            new = misspelt(value, chance)
        if not new or new == value:
            return None
        lines[k] = f"{space}{name}{colon} {new}"
    elif kind == "gone" and (value or not colon):
        lines[k] = ""
    else:
        return None
    return f"{k + 1}: {line.strip()} -> {lines[k].strip()}"


def main():
    good, out, count, *seed = sys.argv[1:]
    chance = random.Random(int(seed[0]) if seed else 1)
    all = {}
    while len(all) < int(count):
        texts = {name: open(f"{good}/{name}").read().split("\n") for name in FILES}
        # The settings of planners are most of the lines, and each does little.
        ompl = texts["ompl_planning.yaml"]
        done = []
        for _ in range(chance.choice([1, 1, 2])):
            name = chance.choice(FILES)
            lines = texts[name]
            if name == "ompl_planning.yaml" and chance.random() < 0.6:
                part = ompl[:14]
                what = mistake(part, chance)
                ompl[:14] = part
            else:
                what = mistake(lines, chance)
            if what:
                done.append(f"{name}:{what}")
        if not done:
            continue
        folder = f"{out}/{len(all):03}"
        shutil.rmtree(folder, ignore_errors=True)
        os.makedirs(folder)
        for name, lines in texts.items():
            with open(f"{folder}/{name}", "w") as f:
                f.write("\n".join(lines))
        all[folder] = done
    with open(f"{out}/mistakes.json", "w") as f:
        json.dump(all, f, indent=1)


if __name__ == "__main__":
    main()
