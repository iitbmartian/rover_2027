"""The files alone: plugin names, behavior trees and the geometry the settings must fit."""

import ast
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from nav2_common.launch import RewrittenYaml
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader
from rover_drive_kinematics.swerve.swerve_limits import SwerveLimits
from rover_nav2.rover_values import capped, capped_file, limits, rewrites

pytestmark = pytest.mark.unit

SHARE = Path(get_package_share_directory("rover_nav2"))
PARAMS = ["nav2_params.yaml", "nav2_params_sim.yaml"]
TREES = sorted((SHARE / "behavior_trees").glob("*.xml"))
COSTMAPS = ["local_costmap", "global_costmap"]


def rendered(name):
    """The parameter file as the launch file hands it to Nav2."""
    return RewrittenYaml(
        source_file=str(SHARE / "config" / name), param_rewrites=rewrites(), convert_types=True
    ).perform(LaunchContext())


def load(name):
    return yaml.safe_load(Path(rendered(name)).read_text())


def strings(tree):
    if isinstance(tree, dict):
        tree = list(tree.values())
    if isinstance(tree, list):
        return [s for item in tree for s in strings(item)]
    return [tree] if isinstance(tree, str) else []


def installed_plugins():
    """The class names of every pluginlib description installed beside Nav2."""
    index = Path(get_package_share_directory("nav2_core")).parent / "ament_index"
    names = set()
    for kind in (index / "resource_index").glob("*__pluginlib__plugin"):
        for package in kind.iterdir():
            for line in package.read_text().split():
                xml = Path(get_package_share_directory("nav2_core")).parents[1] / line
                for found in ET.parse(xml).getroot().iter("class"):
                    names.add(found.get("name") or found.get("type"))
    return names


@pytest.mark.parametrize("name", PARAMS)
def test_every_plugin_name_is_installed(name):
    params = load(name)
    wanted = {s for s in strings(params) if "::" in s}
    critics = params["controller_server"]["ros__parameters"]["FollowPath"]["critics"]
    wanted |= {f"mppi::critics::{c}" for c in critics}
    assert wanted - installed_plugins() == set()


@pytest.mark.parametrize("name", PARAMS)
def test_every_listed_id_has_its_block(name):
    params = load(name)
    blocks = [params[n]["ros__parameters"] for n in params if n not in COSTMAPS]
    blocks += [params[n][n]["ros__parameters"] for n in COSTMAPS]
    suffixes = ("_plugins", "polygons", "navigators", "filters", "plugins", "critics")
    for block in blocks:
        for key, ids in block.items():
            if key.endswith(suffixes) or key in ("operations", "edge_cost_functions"):
                assert [i for i in ids if i not in block] == [], key
            if key == "observation_sources":
                ids = ids.split() if isinstance(ids, str) else ids
                assert [i for i in ids if i not in block] == []
        for layer in block.values():
            if isinstance(layer, dict) and "observation_sources" in layer:
                assert [i for i in layer["observation_sources"].split() if i not in layer] == []


@pytest.mark.parametrize("name", PARAMS)
@pytest.mark.parametrize("tree", TREES, ids=lambda p: p.stem)
def test_the_ids_a_behavior_tree_uses_exist(name, tree):
    params = load(name)

    def listed(node, key):
        return params[node]["ros__parameters"][key]

    nodes = list(ET.parse(tree).getroot().iter())
    for node in nodes:
        if "default_controller" in node.attrib:
            assert node.get("default_controller") in listed(
                "controller_server", "controller_plugins"
            )
        if "default_planner" in node.attrib:
            assert node.get("default_planner") in listed("planner_server", "planner_plugins")
        if node.tag == "ClearEntireCostmap":
            assert node.get("service_name").split("/")[0] in COSTMAPS
    tags = {node.tag for node in nodes}
    assert {"BackUp", "Wait"} <= tags and "Spin" not in tags
    assert {"backup", "wait"} <= set(listed("behavior_server", "behavior_plugins"))


def test_the_sim_file_names_both_installed_trees():
    block = load("nav2_params_sim.yaml")["bt_navigator"]["ros__parameters"]
    named = {
        Path(block[key].replace("$(find-pkg-share rover_nav2)", str(SHARE)))
        for key in ("default_nav_to_pose_bt_xml", "default_nav_through_poses_bt_xml")
    }
    assert named == set(TREES)


def outline_half_extents():
    """How far the wheels reach from the centre at any steering angle, along x and y."""
    geometry = GeometryLoader.load(GeometryLoader.default_path())
    with open(GeometryLoader.default_path()) as f:
        width = yaml.safe_load(f)["rover"]["geometry"]["wheel_width"]
    sweep = math.hypot(geometry.wheel_radius, width / 2)
    return (
        max(abs(s.x) for s in geometry.stations) + sweep,
        max(abs(s.y) for s in geometry.stations) + sweep,
    )


@pytest.mark.parametrize("name", PARAMS)
@pytest.mark.parametrize("costmap", COSTMAPS)
def test_the_footprint_and_inflation_cover_the_rover(name, costmap):
    block = load(name)[costmap][costmap]["ros__parameters"]
    corners = ast.literal_eval(block["footprint"])
    half_x, half_y = outline_half_extents()
    assert min(x for x, _ in corners) <= -half_x and max(x for x, _ in corners) >= half_x
    assert min(y for _, y in corners) <= -half_y and max(y for _, y in corners) >= half_y
    padding = block["footprint_padding"]
    radius = max(math.hypot(abs(x) + padding, abs(y) + padding) for x, y in corners)
    assert block["inflation_layer"]["inflation_radius"] >= radius


def test_the_filled_in_values_are_the_ones_tuned_with():
    outline = [[0.55, 0.45], [0.55, -0.45], [-0.55, -0.45], [-0.55, 0.45]]
    for name in PARAMS:
        params = load(name)
        for costmap in COSTMAPS:
            assert (
                ast.literal_eval(params[costmap][costmap]["ros__parameters"]["footprint"])
                == outline
            )
    params = load("nav2_params_sim.yaml")
    follow = params["controller_server"]["ros__parameters"]["FollowPath"]
    planner = params["planner_server"]["ros__parameters"]["GridBased"]
    assert follow["AckermannConstraints"]["min_turning_r"] == 0.8
    assert planner["minimum_turning_radius"] == 0.8
    assert SwerveLimits().min_turn_radius == 0.8
    # the real rover file has no turning radius and gets none
    assert "minimum_turning_radius" not in Path(rendered("nav2_params.yaml")).read_text()


@pytest.mark.parametrize("name", PARAMS)
def test_navigation_asks_for_no_more_speed_than_the_rover_has(name, tmp_path):
    slow = tmp_path / "slow.yaml"
    slow.write_text("/**: {ros__parameters: {max_speed: 0.2, max_yaw_rate: 0.5}}\n")
    for override, speed, yaw in (("", 1.0, 1.0), (str(slow), 0.2, 0.5)):
        params = yaml.safe_load(
            Path(capped_file(str(SHARE / "config" / name), override)).read_text()
        )
        follow = params["controller_server"]["ros__parameters"]["FollowPath"]
        smoother = params["velocity_smoother"]["ros__parameters"]
        assert follow["vx_max"] <= speed and -speed <= follow["vx_min"]
        assert follow["wz_max"] <= yaw
        assert smoother["max_velocity"][0] <= speed and -speed <= smoother["min_velocity"][0]
        assert smoother["max_velocity"][2] <= yaw and -yaw <= smoother["min_velocity"][2]


def test_a_target_can_only_tighten_the_limits(tmp_path):
    fast = tmp_path / "fast.yaml"
    fast.write_text("/**: {ros__parameters: {max_speed: 9.0, min_turn_radius: 0.1}}\n")
    assert limits(str(fast)) == limits()


@pytest.mark.parametrize("name", PARAMS)
def test_behaviors_turn_no_faster_than_the_rover_spins(name):
    params = yaml.safe_load(Path(capped_file(str(SHARE / "config" / name))).read_text())
    behavior = params["behavior_server"]["ros__parameters"]
    top = min(limits()["max_yaw_rate"], limits()["max_spin_rate"])
    assert behavior["max_rotational_vel"] <= top and behavior["min_rotational_vel"] <= top


@pytest.mark.parametrize("params", [{}, {"controller_server": {"ros__parameters": {}}}])
def test_a_params_file_may_leave_blocks_out(params):
    assert capped(dict(params), limits()) == params


@pytest.mark.parametrize("node", ["/**", "swerve_kinematics"])
def test_a_target_limit_on_the_driving_caps_navigation(node, tmp_path):
    slow = tmp_path / "slow.yaml"
    slow.write_text(f'"{node}": {{ros__parameters: {{max_speed: 0.3}}}}\n')
    assert limits(str(slow))["max_speed"] == 0.3


def test_a_teleop_limit_does_not_slow_navigation(tmp_path):
    slow = tmp_path / "slow.yaml"
    slow.write_text("teleop_rover: {ros__parameters: {max_speed: 0.3}}\n")
    assert limits(str(slow)) == limits()


def test_the_capped_file_is_deleted_when_the_launch_ends(monkeypatch):
    import atexit

    exits = []
    monkeypatch.setattr(atexit, "register", lambda f, *a: exits.append((f, a)))
    path = Path(capped_file(str(SHARE / "config" / PARAMS[0])))
    assert path.exists() and exits
    for func, args in exits:
        func(*args)
    assert not path.exists()
