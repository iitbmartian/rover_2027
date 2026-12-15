"""The v8.2 rover's settings agree across the Unity scene, the model and the motor values."""

import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

pytestmark = pytest.mark.unit

ROOT = Path(__file__).resolve().parents[4]
SCENE = ROOT / "simulation/rover_unity/project/Assets/Scenes/mars_1.unity"
MOTORS = get_package_share_directory("rover_description") + "/config/rover_motors.yaml"
MODEL = get_package_share_directory("rover_description") + "/urdf/v82/rover_v82.urdf"
SETTINGS = get_package_share_directory("rover_unity") + "/config/unity_drive_v82.yaml"


def motor_block():
    """The serialized MobilityBridge of the v8.2 rover: the one that sets a steerKt."""
    blocks = [b for b in SCENE.read_text().split("\n--- ") if re.search(r"^  steerKt: ", b, re.M)]
    assert len(blocks) == 1
    return {k: float(v) for k, v in re.findall(r"^  (\w+): (-?[\d.]+)$", blocks[0], re.M)}


@pytest.mark.parametrize("axis", ["steer", "drive"])
def test_the_motors_of_v82_are_those_of_the_rover(axis):
    motor = yaml.safe_load(Path(MOTORS).read_text())["rover_motors"][f"{axis}_motor"]
    scene = motor_block()
    # Unity's model has no gearbox efficiency: it is folded into the torque constant
    assert scene[f"{axis}Kt"] == pytest.approx(motor["kt"] * motor["efficiency"], rel=1e-3)
    assert scene[f"{axis}Ke"] == pytest.approx(motor["ke"])
    assert scene[f"{axis}Resistance"] == pytest.approx(motor["resistance"])
    assert scene[f"{axis}GearRatio"] == pytest.approx(motor["gear_ratio"])
    assert scene[f"{axis}MaxTorque"] == pytest.approx(motor["max_torque"])
    assert scene["busVoltage"] == pytest.approx(motor["v_bus"])


def test_the_model_joints_of_v82_are_all_its_joints_but_the_wheels():
    listed = yaml.safe_load(Path(SETTINGS).read_text())["model_joints"]["ros__parameters"]
    moving = {
        j.get("name")
        for j in ET.parse(MODEL).getroot().findall("joint")
        if j.get("type") != "fixed"
    }
    wheels = {f"{w}{k}_joint" for w in ("FL", "FR", "BL", "BR") for k in "ED"}
    assert set(listed["suspension_joints"]) == moving - wheels
    assert len(listed["suspension_rest"]) == len(listed["suspension_joints"])
