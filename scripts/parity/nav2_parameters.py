#!/usr/bin/env python3
"""Asks Nav2 itself which parameters it has, for `rr-nav --check`.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/parity/nav2_parameters.py > crates/rust_robotics/src/navigation/nav2/parameters/jazzy.tsv

The same for humble, kilted and lyrical, each where it is installed. Nothing else with ROS may run beside it
in the same ROS_DOMAIN_ID.

Starts, configures and activates every server of Nav2 with all of the plugins that come with it, and lists the
parameters that these declared: owner (a node or a plugin), name, type, default, and the range or
the choices if Nav2 states them. What a server only declares in some cases has to be made to happen in SERVERS.
"""

import os
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import yaml
import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import DescribeParameters, GetParameters, ListParameters
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage

SHARE = f"/opt/ros/{os.environ['ROS_DISTRO']}/share"
HUMBLE = os.environ["ROS_DISTRO"] == "humble"
SECOND = "the shim again"
SQUARE = "[[0.3, 0.3], [0.3, -0.3], [-0.3, -0.3], [-0.3, 0.3]]"
TYPES = {1: "bool", 2: "int", 3: "double", 4: "string", 5: "bytes", 6: "bools", 7: "ints", 8: "doubles", 9: "strings"}
VALUES = ["", "bool_value", "integer_value", "double_value", "string_value", "byte_array_value",
          "bool_array_value", "integer_array_value", "double_array_value", "string_array_value"]


class Plain(yaml.SafeDumper):
    """Without references, which ROS does not read."""

    def ignore_aliases(self, data):
        return True


def plugins(package, file):
    """Plugins as {id: type}, from the file that announces them."""
    found = {}
    for c in ET.parse(os.path.join(SHARE, package, file)).getroot().iter("class"):
        kind = c.get("name") or c.get("type")
        PLUGINS.add(kind)
        found["P" + kind.split("::")[-1].split("/")[-1]] = kind
    return found


def with_plugins(found, **more):
    return {**{k: {"plugin": v} for k, v in found.items()}, **more}


PLUGINS = set()
SOURCES = {"observation_sources": "scan points", "scan": {"topic": "/scan", "data_type": "LaserScan"},
           "points": {"topic": "/points", "data_type": "PointCloud2"}}


def small_map():
    folder = tempfile.mkdtemp()
    with open(folder + "/map.pgm", "w") as f:
        f.write("P2\n2 2\n255\n255 255 255 255\n")
    with open(folder + "/map.yaml", "w") as f:
        f.write("image: map.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return folder + "/map.yaml"


def costmap():
    layers = plugins("nav2_costmap_2d", "costmap_plugins.xml")
    filters = {k: v for k, v in layers.items() if v.endswith("Filter")}
    layers = {k: v for k, v in layers.items() if k not in filters}
    p = with_plugins({**layers, **filters}, plugins=list(layers), filters=list(filters), footprint=SQUARE)
    p["PObstacleLayer"].update(SOURCES)
    p["PVoxelLayer"].update(SOURCES)
    p["PRangeSensorLayer"].update(topics=["/range"])
    for f in filters:
        p[f]["filter_info_topic"] = "/info"
    owners = {**layers, **filters}
    for layer in ("PObstacleLayer", "PVoxelLayer"):
        for source in ("scan", "points"):
            owners[f"{layer}.{source}"] = "observation_source"
    return p, owners


def servers():
    """package, executable, node, {node: parameters}, {name before the parameters: owner}"""
    layers, layer_owners = costmap()
    checkers = plugins("nav2_controller", "plugins.xml")
    goal = {k: v for k, v in checkers.items() if v.endswith("GoalChecker")}
    progress = {k: v for k, v in checkers.items() if v.endswith("ProgressChecker")}
    paths = {k: v for k, v in checkers.items() if v.endswith("PathHandler")}
    critics = [v.split("::")[-1] for v in plugins("nav2_mppi_controller", "critics.xml").values()]
    dwb = [v.split("::")[-1].removesuffix("Critic") for v in plugins("dwb_critics", "default_critics.xml").values()]
    controllers = {
        "PMppi": "nav2_mppi_controller::MPPIController",
        "PDwb": "dwb_core::DWBLocalPlanner",
        "PRpp": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        "PGraceful": "nav2_graceful_controller::GracefulController",
        "PShim": "nav2_rotation_shim_controller::RotationShimController",
    }
    PLUGINS.update(controllers.values())
    c = with_plugins({**controllers, **checkers}, controller_plugins=list(controllers),
                     goal_checker_plugins=list(goal), progress_checker_plugins=list(progress))
    if paths:
        c["path_handler_plugins"] = list(paths)
    if "PCompositeProgressChecker" in progress:
        c["PCompositeProgressChecker"].update(progress_checker_plugins=["inner"],
                                              inner={"plugin": "nav2_controller::SimpleProgressChecker"})
    # Since Lyrical these are plugins.
    file = next((f for f in os.listdir(SHARE + "/nav2_mppi_controller") if "motion_model" in f), None)
    models = {f"PMppi{k}": v for k, v in plugins("nav2_mppi_controller", file).items()} if file else {}
    if HUMBLE:
        c["progress_checker_plugin"] = c.pop("progress_checker_plugins")[0]
    c["PMppi"].update(critics=critics, motion_model="Ackermann", visualize=True)
    c["PDwb"].update(critics=dwb, trajectory_generator_name="dwb_plugins::LimitedAccelGenerator")
    # The shim lists those of the other as well, so take what it has with either.
    nested = bool(models)

    def primary(kind):
        return {"plugin": kind} if nested else kind

    c["PShim"]["primary_controller"] = primary(controllers["PRpp"])
    c["PShim2"] = {"plugin": controllers["PShim"], "primary_controller": primary(controllers["PGraceful"])}
    c["controller_plugins"].append("PShim2")
    controllers["PShim2"] = SECOND
    if nested:
        checkers["PCompositeProgressChecker.inner"] = SECOND
        controllers.update({"PShim.primary_controller": SECOND, "PShim2.primary_controller": SECOND})
    # One controller for each of the models.
    for k, v in models.items():
        c[k] = {**c["PMppi"], "motion_model": "Model", "Model": {"plugin": v}}
        name = "Model"
        if "DiffDrive" in v:
            # The one that is taken if none is named.
            name = "diff_drive"
            c[k].pop("motion_model")
            c[k][name] = c[k].pop("Model")
        c["controller_plugins"].append(k)
        controllers.update({k: controllers["PMppi"], f"{k}.{name}": v})
    if models:
        c["controller_plugins"].remove("PMppi")
        c.pop("PMppi")
    yield ("nav2_controller", "controller_server", "controller_server",
           {"controller_server": c, "local_costmap": layers}, {**controllers, **checkers}, layer_owners)

    planners = {}
    for package, file in [("nav2_navfn_planner", "global_planner_plugin.xml"), ("nav2_smac_planner", "smac_plugin_2d.xml"),
                          ("nav2_smac_planner", "smac_plugin_hybrid.xml"), ("nav2_smac_planner", "smac_plugin_lattice.xml"),
                          ("nav2_theta_star_planner", "theta_star_planner.xml")]:
        planners.update(plugins(package, file))
    p = with_plugins(planners, planner_plugins=list(planners))
    p["PSmacPlannerHybrid"].update(smooth_path=True, downsample_costmap=True)
    p["PSmacPlanner2D"].update(downsample_costmap=True)
    yield ("nav2_planner", "planner_server", "planner_server", {"planner_server": p, "global_costmap": layers},
           planners, layer_owners)

    smoothers = {**plugins("nav2_smoother", "plugins.xml"),
                 **plugins("nav2_constrained_smoother", "nav2_constrained_smoother.xml")}
    yield ("nav2_smoother", "smoother_server", "smoother_server",
           {"smoother_server": with_plugins(smoothers, smoother_plugins=list(smoothers))}, smoothers, {})
    behaviors = plugins("nav2_behaviors", "behavior_plugin.xml")
    yield ("nav2_behaviors", "behavior_server", "behavior_server",
           {"behavior_server": with_plugins(behaviors, behavior_plugins=list(behaviors))}, behaviors, {})
    # Those of Humble are no plugins.
    has = os.path.exists(SHARE + "/nav2_bt_navigator/navigator_plugins.xml")
    navigators = plugins("nav2_bt_navigator", "navigator_plugins.xml") if has else {}
    yield ("nav2_bt_navigator", "bt_navigator", "bt_navigator",
           {"bt_navigator": with_plugins(navigators, navigators=list(navigators)) if has else {}}, navigators, {})
    for task, kind in plugins("nav2_waypoint_follower", "plugins.xml").items():
        yield ("nav2_waypoint_follower", "waypoint_follower", "waypoint_follower",
               {"waypoint_follower": {"waypoint_task_executor_plugin": task, task: {"plugin": kind}}}, {task: kind}, {})
    yield ("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother", {"velocity_smoother": {}}, {}, {})
    yield ("nav2_amcl", "amcl", "amcl", {"amcl": {}}, {}, {})
    yield ("nav2_map_server", "map_server", "map_server", {"map_server": {"yaml_filename": small_map()}}, {}, {})
    yield ("nav2_map_server", "map_saver_server", "map_saver", {"map_saver": {}}, {}, {})
    yield ("nav2_map_server", "costmap_filter_info_server", "costmap_filter_info_server",
           {"costmap_filter_info_server": {}}, {}, {})
    yield ("nav2_lifecycle_manager", "lifecycle_manager", "lifecycle_manager",
           {"lifecycle_manager": {"autostart": False, "node_names": ["nobody"]}}, {}, {})

    def areas(actions):
        p, owners = {}, {}
        for action in actions:
            p["A" + action] = {"type": "polygon", "points": SQUARE, "action_type": action}
            if action == "approach":
                p["A" + action] = {"type": "polygon", "action_type": action, "footprint_topic": "/footprint"}
            owners["A" + action] = "polygon"
        p["Circle"] = {"type": "circle", "radius": 0.5, "action_type": actions[0]}
        p["Topic"] = {"type": "polygon", "polygon_sub_topic": "/area", "action_type": actions[0]}
        p["CircleTopic"] = {"type": "circle", "polygon_sub_topic": "/circle", "action_type": actions[0]}
        p["Moving"] = {"type": "velocity_polygon", "action_type": actions[0], "holonomic": True, "velocity_polygons": ["ahead"],
                       "ahead": {"points": SQUARE, "linear_min": 0.0, "linear_max": 1.0, "theta_min": -1.0, "theta_max": 1.0,
                                 "direction_start_angle": -1.0, "direction_end_angle": 1.0}}
        owners.update({k: "polygon" for k in ("Circle", "Topic", "CircleTopic", "Moving")}, **{"Moving.ahead": "velocity_polygon"})
        sources = {"scan": "scan", "cloud": "pointcloud", "range": "range", "outline": "polygon"}
        if HUMBLE:
            sources.pop("outline")
            for k in ("Topic", "CircleTopic", "Moving", "Moving.ahead"):
                p.pop(k, None)
                owners.pop(k)
        for area in p.values():
            area["visualize"] = True
            if HUMBLE and "points" in area:
                area["points"] = [0.3, 0.3, 0.3, -0.3, -0.3, -0.3, -0.3, 0.3]
        p.update(polygons=[k for k in p], observation_sources=list(sources))
        p.update({k: {"type": v, "topic": "/" + k} for k, v in sources.items()})
        owners.update({k: "collision_source" for k in sources})
        return p, owners

    p, owners = areas(["stop", "slowdown", "approach"] if HUMBLE else ["stop", "slowdown", "limit", "approach"])
    yield "nav2_collision_monitor", "collision_monitor", "collision_monitor", {"collision_monitor": p}, owners, {}
    if not HUMBLE:
        p, owners = areas(["none"])
        if os.path.exists(SHARE + "/nav2_mppi_controller/motion_models.xml"):
            # Since Lyrical the detector does not take this kind.
            p["polygons"].remove("Moving")
            p.pop("Moving")
        yield "nav2_collision_monitor", "collision_detector", "collision_detector", {"collision_detector": p}, owners, {}

    docks = {k: v for k, v in plugins("opennav_docking", "plugins.xml").items() if "Test" not in v}
    p = with_plugins(docks, dock_plugins=list(docks), docks=["home"],
                     home={"type": list(docks)[0], "frame": "map", "pose": [0.0, 0.0, 0.0], "id": "1"})
    yield "opennav_docking", "opennav_docking", "docking_server", {"docking_server": p}, {**docks, "home": "dock"}, {}

    route = plugins("nav2_route", "plugins.xml")
    scorers = [k for k, v in route.items() if v.endswith("Scorer")]
    loaders = [k for k in route if "GraphFile" in k]
    operations = [k for k in route if k not in scorers and k not in loaders]
    p = with_plugins(route, edge_cost_functions=scorers, operations=operations,
                     graph_filepath=SHARE + "/nav2_route/graphs/aws_graph.geojson")
    yield "nav2_route", "route_server", "route_server", {"route_server": p}, route, {}


def call(node, kind, name, request, wait=20.0):
    client = node.create_client(kind, name)
    if not client.wait_for_service(wait):
        raise RuntimeError(f"no service {name}")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=wait)
    node.destroy_client(client)
    if future.result() is None:
        raise RuntimeError(f"no answer from {name}")
    return future.result()


def publish_frames(node):
    """What a robot's transforms would be, without which no costmap is activated."""
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(TFMessage, "/tf_static", latched)
    message = TFMessage()
    for parent, child in [("map", "odom"), ("odom", "base_link"), ("base_link", "base_footprint")]:
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.rotation.w = 1.0
        message.transforms.append(t)
    publisher.publish(message)
    return publisher


def change(node, name, transition, wait):
    request = ChangeState.Request()
    request.transition.id = transition
    return call(node, ChangeState, f"/{name}/change_state", request, wait).success


def short_float(v):
    """Some are only 32 bits wide."""
    short = float(f"{v:.6g}")
    return repr(short if abs(v - short) <= 1e-7 * abs(v) else v)


def shown(value):
    v = getattr(value, VALUES[value.type]) if value.type else ""
    if isinstance(v, bool):
        return str(v).lower()
    if isinstance(v, (int, float, str)):
        return short_float(v) if isinstance(v, float) else str(v)
    return "[" + ", ".join(str(x) for x in v) + "]"


def limits(d):
    for r in list(d.floating_point_range) + list(d.integer_range):
        return f"{r.from_value} to {r.to_value}"
    return ""


def ask(node, name):
    names = sorted(call(node, ListParameters, f"/{name}/list_parameters", ListParameters.Request()).result.names)

    def values_of(names):
        return call(node, GetParameters, f"/{name}/get_parameters", GetParameters.Request(names=names)).values

    values = values_of(names)
    if len(values) != len(names):
        # One without a value leaves out all.
        values = [(values_of([n]) or [ParameterValue()])[0] for n in names]
    about = call(node, DescribeParameters, f"/{name}/describe_parameters", DescribeParameters.Request(names=names)).descriptors
    if not len(names) == len(values) == len(about) or not names:
        raise RuntimeError(f"{len(names)} names, {len(values)} values, {len(about)} descriptions from {name}")
    return [(n, TYPES.get(d.type or v.type, "any"), v, d) for n, v, d in zip(names, values, about)]


def main():
    rclpy.init()
    node = rclpy.create_node("asks_for_parameters")
    # The lifecycle manager waits until there is a node to manage.
    node.create_service(GetState, "/nobody/get_state", lambda _, answer: answer)
    node.create_service(ChangeState, "/nobody/change_state", lambda _, answer: answer)
    frames = publish_frames(node)
    rows, failed = {}, []
    every = [(True, s) for s in servers()]
    # Again with nothing given, for the names of the plugins that are taken then.
    every += [(False, (*s[:3], {k: {} for k in s[3]}, {}, {})) for s in map(list, servers())
              if not s[2].startswith(("collision", "docking", "map_server", "costmap_filter", "lifecycle"))]
    for full, (package, executable, name, parameters, owners, layer_owners) in every:
        # Something that nobody knows, to see that only those that are declared are listed.
        for values in parameters.values() if full else []:
            for section in [values, *(v for v in values.values() if isinstance(v, dict))]:
                section["nobody_knows_this"] = 1
        text = {}
        for of, values in parameters.items():
            inner = {"ros__parameters": values}
            text[of] = {of: inner} if of.endswith("costmap") else inner
        given = {}

        def flat(prefix, values):
            for k, v in values.items():
                if isinstance(v, dict):
                    flat(f"{prefix}{k}.", v)
                else:
                    given[prefix + k] = v
        with tempfile.NamedTemporaryFile("w", suffix=".yaml") as file:
            yaml.dump(text, file, Plain, default_flow_style=None)
            file.flush()
            command = [f"{SHARE}/../lib/{package}/{executable}", "--ros-args", "--params-file", file.name, "-r", f"__node:={name}"]
            if len(parameters) > 1:
                # Else the node inside gets the name as well.
                command = command[:-2]
            process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            try:
                if name != "lifecycle_manager":
                    configured = change(node, name, 1, 40.0)
                    if not configured and full:
                        failed.append(executable + " " + ",".join(owners))
                    if configured and name not in ("map_server", "costmap_filter_info_server"):
                        # Some plugins only say what they have now. Not all of it has to work.
                        try:
                            if not change(node, name, 3, 8.0):
                                sys.stderr.write(f"{name} was not activated\n")
                        except RuntimeError:
                            sys.stderr.write(f"{name} did not become active in time\n")
                for of in parameters:
                    given.clear()
                    flat("", parameters[of])
                    costmap = of.endswith("costmap")
                    under = layer_owners if costmap else owners
                    for parameter, kind, value, about in ask(node, f"{of}/{of}" if costmap else of):
                        before = [p for p in under if parameter.startswith(p + ".")]
                        prefix = max(before, key=len, default="")
                        owner = under[prefix] if prefix else "costmap" if costmap else of
                        short = parameter[len(prefix) + 1:] if prefix else parameter
                        # Given here, so not the default.
                        default = "" if parameter in given else shown(value).replace(SHARE, "")
                        if short.endswith("nobody_knows_this"):
                            # The BT navigator lists all that it is given, which is nothing else here.
                            if of != "bt_navigator":
                                failed.append(f"{of} lists what it does not know: {parameter}")
                            continue
                        if not full and "." in short and not short.endswith(".plugin"):
                            continue
                        if short.startswith("qos_overrides") or short == "use_sim_time":
                            continue
                        row = rows.setdefault((owner, short), [kind, default, limits(about), about.description])
                        row[1] = row[1] or default
            except RuntimeError as e:
                failed.append(f"{executable}: {e}")
            finally:
                process.send_signal(signal.SIGINT)
                try:
                    out = process.communicate(timeout=5)[0]
                except subprocess.TimeoutExpired:
                    process.kill()
                    out = process.communicate()[0]
                if failed and failed[-1].startswith(executable):
                    sys.stderr.write(f"--- {failed[-1]}\n" + out.decode(errors="replace")[-1500:] + "\n")
    second = {name for owner, name in rows if owner == SECOND}
    rows = {k: v for k, v in rows.items() if k[0] != SECOND and not ("RotationShim" in k[0] and k[1] not in second)}
    # What the BT navigator loads by itself.
    for file in os.listdir(SHARE + "/../lib"):
        own = file.startswith("libnav2_") and "_condition" in file or "_bt_node" in file
        # Those for docking are left to the file.
        if own and file.endswith(".so") and "dock_action" not in file:
            rows["bt_library", file[3:-3]] = ["", "", "", ""]
    if any("MotionModel" in p for p in PLUGINS):
        rows["nav2_rotation_shim_controller::RotationShimController", "primary_controller.plugin"] = ["string", "", "", ""]
    rows.update({("plugin", name): ["", "", "", ""] for name in PLUGINS})
    version = ET.parse(SHARE + "/nav2_controller/package.xml").getroot().findtext("version")
    print(f"# Parameters of Nav2 {version} of ROS 2 {os.environ['ROS_DISTRO']}, by scripts/parity/nav2_parameters.py: owner, name, type, default, range")
    for (owner, name), row in sorted(rows.items()):
        print("\t".join([owner, name, row[0], *(x.replace("\n", " ").replace("\t", " ") for x in row[1:3])]).rstrip("\t"))
    node.destroy_publisher(frames)
    sys.stderr.write(f"{len(rows)} parameters; failed: {failed}\n")
    return bool(failed)


if __name__ == "__main__":
    sys.exit(main())
