"""Config, worlds, models and the generated marsyard world."""

import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_gazebo.kinematics import DriveLimits

pytestmark = pytest.mark.unit

SHARE = Path(get_package_share_directory("rover_gazebo"))
WORLDS = sorted(p.name for p in (SHARE / "worlds").glob("*.sdf"))


def load(name):
    return yaml.safe_load((SHARE / "config" / name).read_text())


# -- config
def test_every_config_file_loads():
    for p in (SHARE / "config").glob("*.yaml"):
        assert yaml.safe_load(p.read_text()) is not None, p.name


def test_mimic_controllers_differ_only_in_the_rocker_joint_list():
    base, mimic = load("controllers.yaml"), load("controllers_mimic.yaml")
    base_rockers = base["rocker_coupling_controller"]["ros__parameters"].pop("joints")
    mimic_rockers = mimic["rocker_coupling_controller"]["ros__parameters"].pop("joints")
    assert base == mimic
    assert base_rockers == ["FLS_joint", "BLS_joint", "BRS_joint", "FRS_joint"]
    assert mimic_rockers == ["FLS_joint"]  # mimic holds the other three in the physics engine


def test_driving_limits_in_the_yaml_match_the_code_defaults():
    # one source for the numbers: if someone changes one side only, this says so
    declared = load("rover_control.yaml")["rover_kinematics"]["ros__parameters"]
    defaults = DriveLimits()
    for name, value in declared.items():
        if hasattr(defaults, name):
            assert value == pytest.approx(getattr(defaults, name)), name


def test_rover_control_yaml_only_sets_parameters_the_nodes_declare():
    declared = {
        "rover_kinematics": {
            "kinematics_file",
            "controller_manager",
            "update_rate",
            "command_timeout",
            "mode",
            "use_sim_time",
            *DriveLimits.__dataclass_fields__,
        },
        "rocker_coupling": {
            "kinematics_file",
            "stiffness",
            "damping",
            "max_torque",
            "update_rate",
            "capture_rest",
            "rest_capture_delay",
            "max_torque_rate",
            "velocity_filter_tau",
            "use_sim_time",
        },
        "rocker_hold": {
            "stiffness",
            "damping",
            "max_torque",
            "update_rate",
            "capture_rest",
            "rest_capture_delay",
            "max_torque_rate",
            "velocity_filter_tau",
            "pre_capture_hold",
            "use_sim_time",
        },
    }
    for node, block in load("rover_control.yaml").items():
        if node in declared:
            unknown = set(block["ros__parameters"]) - declared[node]
            assert not unknown, f"{node}: {sorted(unknown)} are not declared by the node"


def test_bridge_entries_are_complete():
    entries = load("bridge.yaml")
    assert len(entries) >= 9
    for e in entries:
        assert {
            "ros_topic_name",
            "gz_topic_name",
            "ros_type_name",
            "gz_type_name",
            "direction",
        } <= set(e)
    assert {e["ros_topic_name"] for e in entries} >= {"/clock", "/odom", "/imu/data"}


# -- worlds
@pytest.mark.parametrize("name", WORLDS)
def test_each_world_is_well_formed_and_named_after_its_file(name):
    world = ET.parse(SHARE / "worlds" / name).getroot().find("world")
    assert world is not None
    assert world.get("name") == name.removesuffix(".sdf")


def test_the_expected_worlds_exist():
    assert set(WORLDS) == {"bars.sdf", "empty_world.sdf", "flat.sdf", "ledge.sdf", "marsyard.sdf"}


def physics_block(name):
    world = ET.parse(SHARE / "worlds" / name).getroot().find("world")
    physics = world.find("physics")
    systems = sorted((p.get("filename"), p.get("name")) for p in world.findall("plugin"))
    return (
        physics.get("type"),
        physics.findtext("max_step_size"),
        world.findtext("gravity"),
        systems,
    )


def test_every_world_shares_the_same_physics_and_systems():
    # the physics step and engine are repeated in each world file, this stops them drifting apart
    reference = physics_block("flat.sdf")
    assert reference[0] == "dart" and reference[1] == "0.001"
    for name in WORLDS:
        kind, step, gravity, systems = physics_block(name)
        assert step == reference[1], name
        assert systems == reference[3] or name == "empty_world.sdf", name


# -- the generated marsyard
def test_marsyard_is_generated_with_its_texture():
    world = SHARE / "worlds" / "marsyard.sdf"
    texture = SHARE / "models" / "MarsyardGround" / "materials" / "textures" / "regolith.png"
    assert world.is_file() and texture.is_file()
    text = world.read_text()
    assert len(re.findall(r'<model name="rock_', text)) == 110
    assert "model://MarsyardGround/materials/textures/regolith.png" in text
    from PIL import Image

    assert Image.open(texture).size == (1024, 1024)


def test_the_resource_hook_puts_models_on_the_gazebo_path():
    lines = (SHARE / "environment" / "resource_paths.dsv").read_text().splitlines()
    assert "prepend-non-duplicate;GZ_SIM_RESOURCE_PATH;share/rover_gazebo/models" in lines
    assert (SHARE / "models" / "MarsyardGround" / "model.config").is_file()  # what model:// finds


def test_no_personal_path_is_shipped():
    for path in SHARE.rglob("*"):
        if path.is_file() and path.suffix in {".sdf", ".yaml", ".md", ".config"}:
            assert "/home/" not in path.read_text(errors="replace"), path
