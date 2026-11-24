"""The robot description expands, validates, and keeps its promises."""

import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_test_utils.frames import tree_problems

pytestmark = pytest.mark.unit

SHARE = Path(get_package_share_directory("rover_description"))
XACRO = str(SHARE / "urdf" / "rover.urdf.xacro")
CONTROLLERS = "controllers_file:=/tmp/controllers.yaml"
VARIANTS = {
    "default": [CONTROLLERS],
    "mimic": [CONTROLLERS, "suspension:=mimic"],
    "half_mass": [CONTROLLERS, "mass_scale:=0.5"],
    "no_ros2_control": ["ros2_control:=false"],
    "mesh_collision": [CONTROLLERS, "mesh_collision:=true"],
    "fortress": [CONTROLLERS, "sim:=fortress"],
}
WHEELS = ["FL", "FR", "BL", "BR"]


def expand(*args):
    out = subprocess.run(["xacro", XACRO, *args], capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stderr
    assert out.stderr.strip() == ""
    return out.stdout


@pytest.fixture(scope="module")
def default_urdf():
    return ET.fromstring(expand(*VARIANTS["default"]))


@pytest.mark.parametrize("name", VARIANTS)
def test_every_variant_expands_to_well_formed_xml(name):
    root = ET.fromstring(expand(*VARIANTS[name]))
    assert root.tag == "robot" and root.get("name") == "rover"


@pytest.mark.skipif(shutil.which("check_urdf") is None, reason="check_urdf not installed")
def test_urdf_parser_accepts_the_default_model(tmp_path):
    path = tmp_path / "rover.urdf"
    path.write_text(expand(*VARIANTS["default"]))
    out = subprocess.run(["check_urdf", str(path)], capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stdout + out.stderr
    assert "root Link: base_footprint" in out.stdout


def test_ros2_control_can_be_left_out():
    assert ET.fromstring(expand(*VARIANTS["no_ros2_control"])).find("ros2_control") is None
    assert ET.fromstring(expand(*VARIANTS["default"])).find("ros2_control") is not None


def test_every_mesh_the_model_uses_exists(default_urdf):
    meshes = {m.get("filename") for m in default_urdf.iter("mesh")}
    assert meshes
    for uri in meshes:
        match = re.fullmatch(r"file://(.+)", uri)
        assert match, uri
        assert Path(match.group(1)).is_file(), uri


def test_the_link_tree_is_sound_with_base_footprint_as_root(default_urdf):
    edges = [
        (j.find("parent").get("link"), j.find("child").get("link"))
        for j in default_urdf.findall("joint")
    ]
    assert tree_problems(edges, root="base_footprint") == []


def test_no_link_shares_a_name_with_a_joint(default_urdf):
    links = {e.get("name") for e in default_urdf.findall("link")}
    joints = {e.get("name") for e in default_urdf.findall("joint")}
    assert not links & joints  # sdformat refuses a model where they match


def test_every_moving_joint_has_a_real_force_and_speed_limit(default_urdf):
    for joint in default_urdf.findall("joint"):
        if joint.get("type") == "fixed":
            continue
        limit = joint.find("limit")
        assert limit is not None, joint.get("name")
        assert float(limit.get("effort")) > 0.0, joint.get("name")  # exporter wrote zero
        assert float(limit.get("velocity")) > 0.0, joint.get("name")


SENSORS = {"imu_link", "lidar3d_link", "camera_link"}


def link_masses(root):
    return {
        link.get("name"): float(link.find("inertial/mass").get("value"))
        for link in root.findall("link")
        if link.find("inertial/mass") is not None
    }


def test_mass_scale_scales_every_body_mass_and_leaves_the_sensors():
    full = link_masses(ET.fromstring(expand(*VARIANTS["default"])))
    half = link_masses(ET.fromstring(expand(*VARIANTS["half_mass"])))
    assert set(full) == set(half) and SENSORS <= set(full)
    for name in full:
        want = full[name] if name in SENSORS else 0.5 * full[name]
        assert half[name] == pytest.approx(want, rel=1e-6), name
    assert 100.0 < sum(full.values()) < 115.0  # about 108 kg, CAD default density, a placeholder


def test_ground_sits_below_the_chassis_origin_as_recorded(default_urdf):
    joint = next(j for j in default_urdf.findall("joint") if j.get("name") == "base_joint")
    assert joint.find("origin").get("xyz") == "0 0 0.7225"


def test_suspension_mode_changes_the_rocker_joints():
    torque = ET.fromstring(expand(*VARIANTS["default"]))
    mimic = ET.fromstring(expand(*VARIANTS["mimic"]))
    assert torque.findall(".//joint/mimic") == []
    assert len(mimic.findall(".//joint/mimic")) == 3  # BLS, BRS, FRS follow FLS


# -- geometry data
@pytest.fixture(scope="module")
def geometry():
    return yaml.safe_load((SHARE / "config" / "rover_kinematics.yaml").read_text())["rover"]


def test_geometry_has_four_wheels_with_every_field(geometry):
    assert sorted(geometry["wheels"]) == sorted(WHEELS)
    for w in geometry["wheels"].values():
        assert set(w) >= {"steer_joint", "drive_joint", "x", "y", "steer_sign", "drive_sign"}
        assert abs(w["steer_sign"]) == 1.0 and abs(w["drive_sign"]) == 1.0


def test_wheel_stations_match_wheelbase_and_track(geometry):
    g, w = geometry["geometry"], geometry["wheels"]
    for name in WHEELS:
        assert abs(w[name]["x"]) == pytest.approx(
            g["wheelbase"] / 2, abs=0.002
        )  # CAD is 1.2 mm off
        assert abs(w[name]["y"]) == pytest.approx(g["track"] / 2, abs=1e-6)
    assert w["FL"]["x"] > 0 > w["BL"]["x"] and w["FL"]["y"] > 0 > w["FR"]["y"]


def test_geometry_joints_exist_in_the_model(geometry, default_urdf):
    names = {j.get("name") for j in default_urdf.findall("joint")}
    for w in geometry["wheels"].values():
        assert w["steer_joint"] in names and w["drive_joint"] in names


def test_geometry_file_names_no_personal_path():
    text = (SHARE / "config" / "rover_kinematics.yaml").read_text()
    assert "/home/" not in text


def test_generators_say_they_need_the_cad_export():
    for tool in ("derive_ratios.py", "generate_description.py"):
        out = subprocess.run(
            ["python3", str(SHARE.parents[1] / "lib" / "rover_description" / tool)],
            capture_output=True,
            text=True,
            timeout=30,
        )
        assert out.returncode != 0
        assert "--urdf" in out.stderr
