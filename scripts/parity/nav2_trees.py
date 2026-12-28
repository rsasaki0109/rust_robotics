#!/usr/bin/env python3
"""The nodes that Nav2 has for behavior trees, with their ports, for `rr-nav --check` on trees.

    source /opt/ros/jazzy/setup.bash      # or of another version
    python3 scripts/parity/nav2_trees.py crates/rust_robotics/src/navigation/nav2/parameters/jazzy.tsv \
        > crates/rust_robotics/src/navigation/nav2/trees/jazzy.tsv

Needs g++, ros-*-nav2-bt-navigator and ros-*-opennav-docking-bt. nav2_trees.cpp asks the libraries that are in the
table of parameters. What a node cannot do without is found by leaving it out and asking a running bt_navigator.

Lines: node, "", kind, library, "extra" if Nav2 does not load that by itself, ports without which it does
not load, ports without which each drive ends there, and what a subtree has to be given for it (key);
and node, port, direction, type, default.
"""

import json
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
MISSING = [r"[Mm]issing (?:required )?(?:input )?(?:port|parameter|input) ['\[](\w+)['\]]", r"^\[(\w+)\] not found", r": \[(queue)\] not found"]
SAMPLES = {"service_name": "/a_service", "queue": "1;2", "entry": "{unused}", "if": "true", "else": "SUCCESS", "code": "a := 1"}


def short(kind):
    kind = re.sub(r", std::allocator<.*", "", kind.replace("std::__cxx11::basic_string<char, std::char_traits<char>", "std::string"))
    kind = kind.replace("std::chrono::duration<long, std::ratio<1l, 1000l> >", "std::chrono::milliseconds").replace("_<std::allocator<void> >", "").replace("::msg::", "/")
    kind = re.sub(r"std::vector<(.*)", r"\1[]", kind)
    return kind.replace("std::string", "string").replace("std::chrono::milliseconds", "milliseconds").replace("BT::", "")


def value(text, kind):
    if m := re.match(r'json:.*"ms":(\d+)}$', text):
        return m[1]
    if kind == "bool":
        return {"1": "true", "0": "false"}.get(text, text)
    try:
        return repr(float(text)) if kind in ("double", "float") else text
    except ValueError:
        return text


def main():
    distro = os.environ["ROS_DISTRO"]
    root = f"/opt/ros/{distro}"
    with open(sys.argv[1]) as f:
        version = f.readline().split(",")[0].split("Nav2 ")[1]
        names = [line.rstrip("\n").split("\t")[1] for line in f if line.startswith("bt_library\t")]
    names += [n for n in ("opennav_dock_action_bt_node", "opennav_undock_action_bt_node") if n not in names]
    work = tempfile.mkdtemp()
    include = [f"-I{root}/include/{d}" for d in os.listdir(f"{root}/include")]
    library = "behaviortree_cpp_v3" if distro == "humble" else "behaviortree_cpp"
    subprocess.run(["g++", "-std=c++20", "-O0", *include, f"-I{root}/include", f"{HERE}/nav2_trees.cpp", "-o", f"{work}/dump",
                    f"-L{root}/lib", f"-l{library}", "-Wl,--unresolved-symbols=ignore-in-shared-libs"], check=True)
    dumped = subprocess.run([f"{work}/dump", *(f"{root}/lib/lib{n}.so" for n in names)], check=True, text=True, stdout=subprocess.PIPE).stdout
    nodes, ports = {}, {}
    for line in dumped.splitlines():
        name, port, *rest = line.split("\t")
        if port:
            ports[name, port] = [rest[0], short(rest[1]), value(rest[3], short(rest[1])) if rest[2] == "1" else ""]
        else:
            nodes[name] = {"kind": rest[0], "library": rest[1], "extra": False, "keys": [], "load": [], "run": []}

    def tree(name, below):
        node = nodes[name]
        children = {"Decorator": 1, "Control": 2}.get(node["kind"], 0)
        if m := re.match(r"Switch(\d)", name):
            children = int(m[1]) + 1
        given = "".join(f' {p}="{SAMPLES.get(p, 1)}"' for p in dict.fromkeys(node["load"] + node["run"]))
        it = f"<{name}{given}>{'<AlwaysSuccess/>' * children}</{name}>"
        keys = "".join(f' {k}="{{{k}}}"' for k in node["keys"])
        top = f'<SubTree ID="Other"{keys}/></BehaviorTree><BehaviorTree ID="Other">{it}' if below else it
        file = f"{work}/{name}_{int(below)}.xml"
        with open(file, "w") as f:
            f.write(f'<root BTCPP_format="4" main_tree_to_execute="MainTree"><BehaviorTree ID="MainTree">{top}</BehaviorTree></root>')
        return file

    def ask(names, below=False):
        files = {tree(n, below): n for n in names}
        subprocess.run([sys.executable, f"{HERE}/nav2_tree_check.py", f"{work}/out.json", *files], check=True, stdout=subprocess.DEVNULL)
        with open(f"{work}/out.json") as f:
            return {files[k]: v for k, v in json.load(f).items()}

    left = [n for n, x in nodes.items() if x["kind"] != "SubTree"]
    for _ in range(4):
        more = []
        for name, answer in ask(left).items():
            said, node = [re.sub(r"^.*(?:from ID|from file|loading BT|error_msg): ", "", s) for s in answer["said"]], nodes[name]
            if any(f"ot recognized: {name}" in s for s in said):
                node["extra"] = True
            found = [m[1] for s in said for e in MISSING for m in [re.search(e, s)] if m and (name, m[1]) in ports]
            if any("ervice name" in s and ("empty" in s or "not provided" in s) for s in said):
                found += [p for n, p in ports if n == name and p.endswith("service_name")]
            if any("parent frame" in s for s in said):
                found += ["child", "parent"]
            if name == "SetBlackboard" and any("::at" in s for s in said):
                found.append("value")
            found = [p for p in dict.fromkeys(found) if p not in node["load"] + node["run"]]
            node["run" if answer["loaded"] else "load"] += found
            if found:
                more.append(name)
        left = more
        if not left:
            break
    left = [n for n, x in nodes.items() if x["kind"] != "SubTree" and not x["extra"]]
    while left:
        more = []
        for name, answer in ask(left, below=True).items():
            missing = [m[1] for s in answer["said"] for m in [re.search(r"Missing key \[(\w+)\]", s)] if m]
            if missing and missing[0] not in nodes[name]["keys"]:
                nodes[name]["keys"].append(missing[0])
                more.append(name)
        left = more

    print(f"# Nodes of Nav2 {version}, by scripts/parity/nav2_trees.py: node, port, kind or direction, library or type, default or what it needs")
    for name in sorted(nodes):
        x = nodes[name]
        needs = ["extra"] * x["extra"] + [f"load:{p}" for p in x["load"]] + [f"run:{p}" for p in x["run"]] + [f"key:{k}" for k in x["keys"]]
        print(name, "", x["kind"], x["library"], ",".join(needs), sep="\t")
        for (node, port), rest in sorted(ports.items()):
            if node == name:
                print(name, port, *rest, sep="\t")


if __name__ == "__main__":
    main()
