"""The v8.2 rover model is sound, and its geometry file matches it."""

import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_test_utils.frames import tree_problems

pytestmark = pytest.mark.unit

SHARE = Path(get_package_share_directory("rover_description"))
MODEL = SHARE / "urdf" / "v82" / "rover_v82.urdf"
GEOMETRY = SHARE / "config" / "v82" / "rover_kinematics.yaml"
MESHES = "package://rover_description/"
IMU_HEIGHT = 0.52  # m above the ground, as RoverImu.cs and the Gazebo model have it


@pytest.fixture(scope="module")
def model():
    out = subprocess.run(["xacro", str(MODEL)], capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stderr
    return ET.fromstring(out.stdout)


@pytest.fixture(scope="module")
def geometry():
    return yaml.safe_load(GEOMETRY.read_text())["rover"]


def origins(model):
    """{child link: (parent link, xyz)} of every joint."""
    found = {}
    for joint in model.findall("joint"):
        xyz = [float(v) for v in joint.find("origin").get("xyz").split()]
        found[joint.find("child").get("link")] = (joint.find("parent").get("link"), xyz)
    return found


def position(model, link, root="base_link"):
    """Where a link is from root with every joint at zero. No joint on the way is turned."""
    joints, total = origins(model), [0.0, 0.0, 0.0]
    while link != root:
        link, xyz = joints[link]
        total = [a + b for a, b in zip(total, xyz, strict=True)]
    return total


def test_the_link_tree_has_one_root_and_no_loops(model):
    edges = [
        (j.find("parent").get("link"), j.find("child").get("link")) for j in model.findall("joint")
    ]
    assert tree_problems(edges, root="base_footprint") == []


def test_every_mesh_exists(model):
    meshes = {m.get("filename") for m in model.iter("mesh")}
    assert meshes
    for uri in meshes:
        assert uri.startswith(MESHES) and (SHARE / uri[len(MESHES) :]).is_file(), uri


@pytest.mark.parametrize("wheel", ["FL", "FR", "BL", "BR"])
def test_every_wheel_station_is_the_wheel_centre_of_the_model(model, geometry, wheel):
    station = geometry["wheels"][wheel]
    x, y, _ = position(model, station["drive_joint"].removesuffix("_joint"))
    assert (station["x"], station["y"]) == pytest.approx((x, y), abs=1e-4)


def test_wheelbase_and_track_are_the_means_of_the_stations(geometry):
    w, shape = geometry["wheels"], geometry["geometry"]
    wheelbase = (w["FL"]["x"] + w["FR"]["x"] - w["BL"]["x"] - w["BR"]["x"]) / 2
    track = (w["FL"]["y"] + w["BL"]["y"] - w["FR"]["y"] - w["BR"]["y"]) / 2
    assert (shape["wheelbase"], shape["track"]) == pytest.approx((wheelbase, track), abs=1e-4)


def test_positive_is_left_and_forward_on_every_wheel(model, geometry):
    axes = {j.get("name"): j.find("axis") for j in model.findall("joint")}
    for wheel in geometry["wheels"].values():
        assert axes[wheel["steer_joint"]].get("xyz") == "0 0 1" and wheel["steer_sign"] == 1.0
        assert axes[wheel["drive_joint"]].get("xyz") == "0 1 0" and wheel["drive_sign"] == 1.0


def test_the_imu_is_where_unity_puts_it(model):
    height = position(model, "imu_link", root="base_footprint")[2]
    assert height == pytest.approx(IMU_HEIGHT, abs=1e-3)


def test_the_camera_frames_exist(model):
    assert {"camera_link", "camera_optical_frame"} <= set(origins(model))
