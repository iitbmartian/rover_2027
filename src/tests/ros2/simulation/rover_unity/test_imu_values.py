"""RoverImu.cs carries the same IMU as the robot model: mount, rate and noise. The noise
values are those of rover_localization_base, which the simulator launch puts into the model."""

import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

pytestmark = pytest.mark.ros

ROOT = Path(__file__).resolve().parents[4]
CS = (ROOT / "simulation/rover_unity/project/Assets/Scripts/CoupledDiff/RoverImu.cs").read_text()


def cs(name):
    match = re.search(rf"\b{name} = (-?[0-9.]+)f?\b", CS)
    assert match, name
    return float(match.group(1))


def model():
    share = Path(get_package_share_directory("rover_description"))
    return ET.parse(share / "urdf" / "rover_sensors.xacro").getroot()


def settings_imu():
    """The IMU noise the simulator launch gives the model, from the localisation settings."""
    share = Path(get_package_share_directory("rover_localization_base"))
    return yaml.safe_load((share / "config" / "localization_base.yaml").read_text())["imu"]


def test_the_rate_equals_the_model_and_the_noise_the_settings():
    sensor = next(s for s in model().iter("sensor") if s.get("type") == "imu")
    assert cs("rateHz") == float(sensor.findtext("update_rate"))
    noise = settings_imu()
    for prefix in ("gyro", "accel"):
        assert cs(f"{prefix}Std") == float(noise[f"{prefix}_noise_stddev"])
        assert cs(f"{prefix}BiasMean") == float(noise[f"{prefix}_bias_mean"])
        assert cs(f"{prefix}BiasStd") == float(noise[f"{prefix}_bias_stddev"])


def test_the_mount_equals_the_model():
    joint = next(j for j in model().iter("joint") if j.get("name") == "imu_joint")
    height = float(joint.find("origin").get("xyz").split()[1])  # chassis_link: y is up
    mount = re.search(r"mountFLU = new Vector3\(0f, 0f, (-?[0-9.]+)f\)", CS)
    assert mount and float(mount.group(1)) == height


def test_unity_sends_what_the_adapter_reads():
    share = Path(get_package_share_directory("rover_unity"))
    text = (share / "config" / "unity_drive.yaml").read_text()
    for field, key in (("imuTopic", "imu_topic_in"), ("groundTruthTopic", "odom_topic_in")):
        topic = re.search(rf'{field} = "/([a-z_/]+)"', CS).group(1)
        assert re.search(rf"{key}: {topic}\b", text), key
