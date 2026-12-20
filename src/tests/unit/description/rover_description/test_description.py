"""The model expands, its link tree is sound, and the geometry data matches it."""

import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_test_utils.frames import tree_problems

pytestmark = pytest.mark.unit

SHARE = Path(get_package_share_directory("rover_description"))
VARIANTS = {
    "default": [],
    "no_ros2_control": ["ros2_control:=false"],
    "mesh_collision": ["mesh_collision:=true"],
}


def expand(*args):
    command = ["xacro", str(SHARE / "urdf" / "rover.urdf.xacro"), *args]
    out = subprocess.run(command, capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stderr
    return ET.fromstring(out.stdout)


@pytest.fixture(scope="module")
def model():
    return expand()


@pytest.mark.parametrize("variant", VARIANTS)
def test_every_variant_expands(variant):
    assert expand(*VARIANTS[variant]).get("name") == "rover"


def test_the_link_tree_has_one_root_and_no_loops(model):
    edges = [
        (j.find("parent").get("link"), j.find("child").get("link")) for j in model.findall("joint")
    ]
    assert tree_problems(edges, root="base_footprint") == []


def test_every_mesh_exists(model):
    meshes = {m.get("filename") for m in model.iter("mesh")}
    assert meshes
    for uri in meshes:
        assert uri.startswith("file://") and Path(uri[len("file://") :]).is_file(), uri


def test_every_moving_joint_has_a_force_and_speed_limit(model):
    moving = [j for j in model.findall("joint") if j.get("type") in ("revolute", "continuous")]
    assert moving
    for joint in moving:
        limit = joint.find("limit")
        assert float(limit.get("effort")) > 0 and float(limit.get("velocity")) > 0, joint.get(
            "name"
        )


def test_the_geometry_joints_exist_in_the_model(model):
    names = {j.get("name") for j in model.findall("joint")}
    geometry = yaml.safe_load((SHARE / "config" / "rover_kinematics.yaml").read_text())["rover"]
    wheels = geometry["wheels"]
    assert set(wheels) == {"FL", "FR", "BL", "BR"}
    assert {f"{w}_{kind}" for w in ("fl", "fr", "bl", "br") for kind in ("steer", "drive")} <= names
    assert not any("_joint" in key for wheel in wheels.values() for key in wheel)


def test_the_wheel_joints_are_those_of_joint_states_and_fixed_rockers_stop_the_suspension():
    fixed = expand("fixed_rockers:=true", "ros2_control:=false")
    types = {j.get("name"): j.get("type") for j in fixed.findall("joint")}
    assert all(types[f"{w}S_joint"] == "fixed" for w in ("FL", "FR", "BL", "BR"))
    assert types["fl_steer"] == "revolute" and types["fl_drive"] == "continuous"
    default = expand()
    assert {j.get("name"): j.get("type") for j in default.findall("joint")}[
        "FLS_joint"
    ] == "revolute"


def test_the_geometry_file_names_no_home_folder():
    assert "/home/" not in (SHARE / "config" / "rover_kinematics.yaml").read_text()
