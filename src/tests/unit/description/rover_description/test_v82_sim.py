"""The v8.2 model carries the arm of the Unity rover and expands into a simulator model."""

import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory

pytestmark = pytest.mark.unit

SHARE = Path(get_package_share_directory("rover_description"))
MODEL = SHARE / "urdf" / "v82" / "rover_v82.urdf"
ARM_LINKS = [
    "linear_carriage_link",
    "upper_arm_link",
    "forearm_link",
    "wrist_pitch_link",
    "gripper_base_link",
    "gripper_moving_jaw_link",
    "wrist_left_worm_link",
    "wrist_right_worm_link",
]
FOLLOWERS = ["FRS_joint", "BLS_joint", "BRS_joint"]
DRIVEN = [f"{w}{kind}_joint" for w in ("FL", "FR", "BL", "BR") for kind in ("E", "D")]


def expand(*arguments):
    out = subprocess.run(
        ["xacro", str(MODEL), *arguments], capture_output=True, text=True, timeout=120
    )
    assert out.returncode == 0, out.stderr
    return ET.fromstring(out.stdout)


@pytest.fixture(scope="module")
def plain():
    return expand()


@pytest.fixture(scope="module")
def sim():
    return expand("sim_parts:=true", "drive_back_emf:=2.0", "steer_back_emf:=3.0")


def joint(model, name):
    return model.find(f"joint[@name='{name}']")


def numbers(element, key):
    return [float(v) for v in element.get(key).split()]


def test_the_arm_is_on_the_carriage_and_held_still(plain):
    links = {link.get("name") for link in plain.findall("link")}
    assert set(ARM_LINKS) <= links
    for child in ARM_LINKS:
        holder = next(j for j in plain.findall("joint") if j.find("child").get("link") == child)
        assert holder.get("type") == "fixed", child


def test_the_rover_with_its_arm_weighs_what_the_unity_rover_does(plain):
    mass = sum(float(m.get("value")) for m in plain.iter("mass"))
    assert mass == pytest.approx(64.52, abs=0.01)  # the sum in rover_v82_arm.urdf


def test_the_camera_points_as_unity_points_it(plain):
    origin = joint(plain, "camera_joint").find("origin")
    assert numbers(origin, "xyz") == pytest.approx([-0.070, 0.009, 0.460], abs=1e-3)
    roll, pitch, yaw = (math.degrees(v) for v in numbers(origin, "rpy"))
    assert (pitch, yaw) == pytest.approx((-4.1, 4.9), abs=0.2)  # up and left
    assert abs(roll) < 1.5


def test_the_plain_model_has_no_simulator_parts(plain):
    assert plain.find("ros2_control") is None
    assert plain.find("gazebo") is None
    assert [j for j in FOLLOWERS if joint(plain, j).find("mimic") is None] == []


def test_the_simulator_gets_every_driven_and_rocker_joint(sim):
    held = {j.get("name") for j in sim.find("ros2_control").findall("joint")}
    assert held == {*DRIVEN, "FLS_joint", *FOLLOWERS}


def test_the_simulator_holds_the_rockers_itself_not_by_mimic(sim):
    assert [j for j in FOLLOWERS if joint(sim, j).find("mimic") is not None] == []


def test_the_simulator_has_the_sensors(sim):
    found = {
        g.get("reference"): g.find("sensor").get("type")
        for g in sim.findall("gazebo")
        if g.find("sensor") is not None
    }
    assert found == {"imu_link": "imu", "camera_link": "rgbd_camera", "lidar3d_link": "gpu_lidar"}


def test_the_back_emf_of_the_motors_is_joint_damping(sim):
    assert float(joint(sim, "FLD_joint").find("dynamics").get("damping")) == pytest.approx(2.05)
    assert float(joint(sim, "FLE_joint").find("dynamics").get("damping")) == pytest.approx(4.0)


def test_the_simulator_reads_meshes_from_files(sim):
    meshes = {m.get("filename") for m in sim.iter("mesh")}
    assert meshes and all(m.startswith("file://") for m in meshes)
    assert all(Path(m.removeprefix("file://")).is_file() for m in meshes)
