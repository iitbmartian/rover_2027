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
    for wheel in wheels.values():
        assert {wheel["steer_joint"], wheel["drive_joint"]} <= names


def test_the_geometry_file_names_no_home_folder():
    assert "/home/" not in (SHARE / "config" / "rover_kinematics.yaml").read_text()


def wheel_cylinders(root):
    """{wheel link: (width of its collision cylinder, its offset along the axle)}"""
    out = {}
    for name in ("FLD", "FRD", "BLD", "BRD"):
        collision = root.find(f"link[@name='{name}']/collision")
        length = float(collision.find("geometry/cylinder").get("length"))
        out[name] = (length, float(collision.find("origin").get("xyz").split()[2]))
    return out


def test_the_wheel_collision_is_as_wide_as_the_wheel_unless_told_otherwise(model):
    width = yaml.safe_load((SHARE / "config" / "rover_kinematics.yaml").read_text())["rover"][
        "geometry"
    ]["wheel_width"]
    wide = wheel_cylinders(model)
    narrow = wheel_cylinders(expand("wheel_collision_width:=0.01"))
    for name, (length, centre) in wide.items():
        assert length == pytest.approx(width)
        # a narrower one stays in the middle of the wheel, so the track does not change
        assert narrow[name] == (pytest.approx(0.01), centre)
