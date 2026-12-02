"""A value that two files must agree on has one home, and the other copy is proved equal to it."""

import re
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from rover_ros_utils.wheels import CAN_ORDER, WHEELS

pytestmark = pytest.mark.unit

ACTUATION = Path(get_package_share_directory("rover_actuation"))
CAN = Path(get_package_share_directory("rover_can"))
SRC = Path(__file__).resolve().parents[3]  # the src folder of the repository


def config(name):
    return yaml.safe_load((ACTUATION / "config" / name).read_text())


def params(name, node):
    return config(name)[node]["ros__parameters"]


def can_bus():
    return yaml.safe_load((CAN / "config" / "can_bus.yaml").read_text())["can_bus"][
        "ros__parameters"
    ]


def test_wheel_orders_of_the_targets():
    assert params("gazebo_mobility.yaml", "gazebo_adapter")["command_order"] == list(WHEELS)
    assert params("unity.yaml", "unity_adapter")["command_order"] == list(WHEELS)
    assert params("real_drive.yaml", "can_adapter")["command_order"] == list(CAN_ORDER)


def test_the_can_files_list_the_wheels_in_the_can_order():
    assert list(params("wheels.yaml", "wheel")["node_id"]) == list(CAN_ORDER)
    assert can_bus()["devices"][:4] == list(CAN_ORDER)
    assert list(can_bus()["device"])[:4] == list(CAN_ORDER)


def test_the_cpp_node_has_the_can_order():
    hpp = (SRC / "hardware/rover_actuation/include/rover_actuation/wheel_logic.hpp").read_text()
    names = re.search(r"kWheelNames\{([^}]*)\}", hpp).group(1)
    assert re.findall(r'"(\w+)"', names) == list(CAN_ORDER)


# the motors, plants and encoders: rover_motors.yaml is their one home


def motors_yaml():
    path = Path(get_package_share_directory("rover_description")) / "config" / "rover_motors.yaml"
    return yaml.safe_load(path.read_text())["rover_motors"]


def test_the_motor_constants_of_the_code_are_those_of_the_file():
    from dataclasses import asdict

    from rover_actuation.can_adapter_node import DEFAULTS
    from rover_actuation.fake_wheels_node import PARAMETERS
    from rover_actuation.motor import (
        DRIVE_MOTOR,
        DRIVE_PLANT,
        STEER_MOTOR,
        STEER_PLANT,
        MotorParams,
    )

    file = motors_yaml()
    assert asdict(DRIVE_MOTOR) == file["drive_motor"] == asdict(MotorParams())
    assert asdict(STEER_MOTOR) == file["steer_motor"]
    for plant, name in ((DRIVE_PLANT, "drive_plant"), (STEER_PLANT, "steer_plant")):
        assert {k: getattr(plant, k) for k in file[name]} == file[name]
    enc = file["encoders"]
    assert DEFAULTS["steer.mag_counts_per_rev"] == enc["steer_mag_counts_per_rev"]
    assert DEFAULTS["steer.quad_counts_per_rev"] == enc["steer_quad_counts_per_rev"]
    assert DEFAULTS["steer.imu_scale"] == enc["steer_imu_scale"]
    assert DEFAULTS["drive.ticks_per_rev"] == enc["drive_ticks_per_rev"]
    assert PARAMETERS["mag_counts_per_rev"] == enc["steer_mag_counts_per_rev"]
    assert PARAMETERS["quad_counts_per_rev"] == enc["steer_quad_counts_per_rev"]
    assert PARAMETERS["imu_scale"] == enc["steer_imu_scale"]
    assert PARAMETERS["ticks_per_rev"] == enc["drive_ticks_per_rev"]
    assert PARAMETERS["steer_motor.gear_ratio"] == file["steer_motor"]["gear_ratio"]
    assert PARAMETERS["drive_plant.coulomb"] == file["drive_plant"]["coulomb"]


@pytest.mark.parametrize(
    "name", ["mock.yaml", "gazebo_mobility.yaml", "unity.yaml", "real_drive.yaml"]
)
def test_a_target_file_does_not_repeat_the_motors(name):
    text = (ACTUATION / "config" / name).read_text()
    for key in (
        "drive_motor:",
        "steer_motor:",
        "_plant:",
        "counts_per_rev",
        "ticks_per_rev",
        "imu_scale:",
    ):
        assert not [ln for ln in text.splitlines() if key in ln and not ln.lstrip().startswith("#")]


# the PWM scale: the 8 bit field of the wheel boards, protocol.PWM_FIELD_MAX


def test_the_pwm_scale_has_one_value_and_the_others_follow():
    from rover_actuation.can_adapter_node import DEFAULTS
    from rover_actuation.fake_wheels_node import PARAMETERS
    from rover_actuation.protocol import PWM_FIELD_MAX, duty_to_dir_pwm

    assert PWM_FIELD_MAX == 255
    assert DEFAULTS["pwm_max"] == PARAMETERS["pwm_max"] == PWM_FIELD_MAX
    assert duty_to_dir_pwm(1.0) == (True, PWM_FIELD_MAX)
    real = config("real_drive.yaml")
    assert real["can_adapter"]["ros__parameters"]["pwm_max"] <= PWM_FIELD_MAX
    assert (
        real["elec_fake_wheels"]["ros__parameters"]["pwm_max"]
        == real["can_adapter"]["ros__parameters"]["pwm_max"]
    )
    # the board's protocol: the pwm byte is uint8, and the C++ node checks the same width
    wheel = params("wheels.yaml", "wheel")
    for message in ("drive_pwm", "steer_pwm"):
        assert wheel[message]["pwm"]["type"] == "uint8"
    cpp = (SRC / "hardware/rover_actuation/src/wheel_node.cpp").read_text()
    assert int(re.search(r"kPwmField = (\d+)", cpp).group(1)) == PWM_FIELD_MAX
