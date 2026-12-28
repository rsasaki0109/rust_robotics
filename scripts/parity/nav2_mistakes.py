#!/usr/bin/env python3
"""Parameter files with one mistake each, for nav2_check.py and `rr-nav --check`.

    python3 scripts/parity/nav2_mistakes.py FOLDER COUNT SEED FILE...

Takes the part for one server of Nav2 from one of the files, and does one thing to a line of it that
people do: a letter wrong, a number without its point, a value in quotes or without one, a line that is
missing or too far left, another word. The first line of each new file says what was done.
"""

import os
import random
import re
import sys

from nav2_check import SERVERS


def blocks(text):
    """The parts of a file by the names at its left."""
    found, name = {}, None
    for line in text.splitlines():
        if m := re.match(r"([\w/*]+):\s*(#.*)?$", line):
            name = m[1]
        if name:
            found.setdefault(name, []).append(line)
    return found


def typo(r, word):
    k = r.randrange(1, len(word))
    return r.choice([word[:k] + word[k + 1:], word[:k] + word[k] + word[k:], word[:k] + r.choice("aeost_") + word[k + 1:],
                     word[:k - 1] + word[k] + word[k - 1] + word[k + 1:]])


def spoil(r, lines):
    """The lines with a mistake, and what it is; nothing if the line does not go with it."""
    k = r.randrange(2, len(lines))
    m = re.match(r"(\s+)([\w.]+):( *)([^#\n]*?)(\s+#.*)?$", lines[k])
    if not m or "$(" in lines[k]:
        return None
    space, name, _, value, _ = m.groups()
    how = r.choice(["name", "kind", "quotes", "empty", "gone", "left", "word"])
    new = lines[:]
    if how == "name" and len(name) > 3:
        new[k] = f"{space}{typo(r, name)}: {value}"
    elif how == "kind" and re.fullmatch(r"-?\d+\.0*", value):
        new[k] = f"{space}{name}: {value.split('.')[0]}"
    elif how == "kind" and re.fullmatch(r"-?\d+", value):
        new[k] = f"{space}{name}: {value}.0"
    elif how == "kind" and value.lower() in ("true", "false"):
        new[k] = f"{space}{name}: {int(value.lower() == 'true')}"
    elif how == "kind" and re.fullmatch(r"\[.*\.0\b.*\]", value):
        new[k] = f"{space}{name}: {re.sub(r'[.]0*', '', value, count=1)}"
    elif how == "quotes" and value and value[0] not in "\"'[":
        new[k] = f'{space}{name}: "{value}"'
    elif how == "empty" and value and value[0] != "[":
        new[k] = f"{space}{name}:"
    elif how == "gone" and value:
        del new[k]
    elif how == "left" and len(space) >= 6 and value:
        # All of the way to the settings of the node.
        first = re.match(r"\s*", next(x for x in lines[2:] if x.strip() and not x.strip().startswith("#")))[0]
        new.pop(k)
        new.append(f"{first}{name}: {value}")
    elif how == "word" and re.search(r"[a-z]{4}", value) and value.lower() not in ("true", "false"):
        words = [m for m in re.finditer(r"[A-Za-z_]{4,}", value)]
        w = r.choice(words)
        new[k] = f"{space}{name}: {value[:w.start()]}{typo(r, w[0])}{value[w.end():]}"
    else:
        return None
    return new, f"{how}, line {k + 2}: {lines[k].strip()}"


def main():
    folder, count, seed = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
    r = random.Random(seed)
    os.makedirs(folder, exist_ok=True)
    files = []
    for path in sys.argv[4:]:
        with open(path) as f:
            files.append((path, blocks(f.read())))
    made = 0
    while made < count:
        path, parts = r.choice(files)
        server = r.choice(list(SERVERS))
        names = [n for n in SERVERS[server][2] if n in parts]
        if not names:
            continue
        name = r.choice(names)
        if len(parts[name]) < 5 or not (done := spoil(r, parts[name])):
            continue
        lines, what = done
        with open(os.path.join(folder, f"{made:03}.yaml"), "w") as f:
            f.write(f"# {what} ({os.path.basename(path)})\n" + "\n".join(lines) + "\n")
            for other in names:
                if other != name:
                    f.write("\n".join(parts[other]) + "\n")
        made += 1


if __name__ == "__main__":
    main()
