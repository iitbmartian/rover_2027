"""A value that two files must agree on has one home, and the other copy is proved equal to it."""

import re
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from board_files import board_files
from configs_values import DRIVER_FILE, every_bus, merged, node_values
from rover_node_kit.values.wheels import CAN_ORDER, WHEELS

pytestmark = pytest.mark.unit

ACTUATION = Path(get_package_share_directory("rover_actuators"))
CAN = Path(get_package_share_directory("rover_can"))
SRC = Path(__file__).resolve().parents[5]  # the src folder of the repository


def share_of(package):
    return Path(get_package_share_directory(package))


def config(name):
    if name in ("wheels.yaml", "arm.yaml"):  # a board may be split over both packages
        return board_files(share_of, name)
    return yaml.safe_load((ACTUATION / "config" / name).read_text())


def params(name, node):
    return config(name)[node]["ros__parameters"]


def reading(name):
    """The settings file of the reading half, in rover_sensors."""
    return share_of("rover_sensors") / "config" / name


def can_bus():
    """The driver settings with the boards and classes of every bus, from configs/."""
    settings = yaml.safe_load((DRIVER_FILE).read_text())["can_bus"]
    return merged(settings["ros__parameters"], every_bus("can_bus"))


def test_wheel_orders_of_the_targets():
    assert params("gazebo_mobility.yaml", "gazebo_adapter")["command_order"] == list(WHEELS)
    assert params("unity.yaml", "unity_adapter")["command_order"] == list(WHEELS)
    assert params("real_drive.yaml", "drive_actuator")["command_order"] == list(CAN_ORDER)


def test_the_can_files_list_the_wheels_in_the_can_order():
    assert list(params("wheels.yaml", "wheel")["node_id"]) == list(CAN_ORDER)
    assert can_bus()["devices"][:4] == list(CAN_ORDER)
    assert list(can_bus()["device"])[:4] == list(CAN_ORDER)


def test_the_cpp_node_has_the_can_order():
    hpp = (SRC / "hardware/bus/rover_can/include/rover_can/codec/wheels.hpp").read_text()
    names = re.search(r"kWheelNames\{([^}]*)\}", hpp).group(1)
    assert re.findall(r'"(\w+)"', names) == list(CAN_ORDER)


# the motors, plants and encoders: rover_motors.yaml is their one home


def motors_yaml():
    path = Path(get_package_share_directory("rover_description")) / "config" / "rover_motors.yaml"
    return yaml.safe_load(path.read_text())["rover_motors"]


def test_the_motor_constants_of_the_code_are_those_of_the_file():
    from dataclasses import asdict

    from rover_actuators.fake_wheels_node import PARAMETERS
    from rover_drive_adapter.motor.motor_settings import (
        DRIVE_MOTOR,
        DRIVE_PLANT,
        STEER_MOTOR,
        STEER_PLANT,
        MotorParams,
    )
    from rover_sensors.drive_sensor_node import DEFAULTS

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
    if name == "real_drive.yaml":
        text += "\n" + reading(name).read_text()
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
    from rover_actuators.drive_actuator_node import DEFAULTS
    from rover_actuators.fake_wheels_node import PARAMETERS
    from rover_actuators.protocol import PWM_FIELD_MAX, duty_to_dir_pwm

    assert PWM_FIELD_MAX == 255
    assert DEFAULTS["pwm_max"] == PARAMETERS["pwm_max"] == PWM_FIELD_MAX
    assert duty_to_dir_pwm(1.0) == (True, PWM_FIELD_MAX)
    real = {
        node: {"ros__parameters": node_values(node)}
        for node in ("drive_actuator", "elec_fake_wheels")
    }
    assert real["drive_actuator"]["ros__parameters"]["pwm_max"] <= PWM_FIELD_MAX
    assert (
        real["elec_fake_wheels"]["ros__parameters"]["pwm_max"]
        == real["drive_actuator"]["ros__parameters"]["pwm_max"]
    )
    # the board's protocol: the pwm byte is uint8, and the C++ node checks the same width
    wheel = params("wheels.yaml", "wheel")
    for message in ("drive_pwm", "steer_pwm"):
        assert wheel[message]["pwm"]["type"] == "uint8"
    cpp = (SRC / "hardware/drive/rover_actuators/src/wheel_actuator_node.cpp").read_text()
    assert int(re.search(r"kPwmField = (\d+)", cpp).group(1)) == PWM_FIELD_MAX


# the CAN node ids and the board table: configs/ gives them to the drivers and to the board nodes;
# these checks guard what the builder hands to each


def board_table():
    bus = can_bus()
    return {
        name: (bus["device"][name]["node_id"], bus["device"][name]["class"])
        for name in bus["devices"]
    }


def wire(bus_class, message):
    spec = can_bus()["class"][bus_class][message]
    return spec["type"], spec["length"]


def test_the_wheel_node_ids_are_those_of_the_board_table():
    table = board_table()
    ids = params("wheels.yaml", "wheel")["node_id"]
    assert {w: table[w][0] for w in CAN_ORDER} == ids
    assert {table[w][1] for w in CAN_ORDER} == {"wheel_legacy"}
    assert sorted(ids.values()) == [1, 2, 3, 4]


def test_the_arm_node_ids_are_those_of_the_board_table():
    table = board_table()
    arm = config("arm.yaml")
    for board in ("wrist", "base", "gripper"):
        assert arm[board]["ros__parameters"]["node_id"] == table[board][0]
    odrive = arm["odrive"]["ros__parameters"]
    assert odrive["node_ids"] == [table[d][0] for d in odrive["devices"]]
    assert [table[d][1] for d in odrive["devices"]] == ["odrive", "odrive"]
    assert len({node for node, _ in table.values()}) == len(table)  # no id twice


def test_the_board_ids_are_those_of_the_boards():
    table = board_table()
    # the link base firmware also uses 9 today: one of the two has to change on the board
    assert (table["wrist"][0], table["gripper"][0], table["base"][0]) == (9, 10, 8)
    assert (table["shoulder"][0], table["elbow"][0]) == (6, 7)


def test_the_frame_types_and_lengths_sent_are_those_of_the_driver():
    wheel = params("wheels.yaml", "wheel")
    for message, bus_name in (
        ("drive_pwm", "drive_pwm"),
        ("steer_pwm", "steer_pwm"),
        ("heartbeat", "heartbeat"),
        ("sensor_check_request", "sensor_check"),
    ):
        assert (wheel[message]["type"], wheel[message]["length"]) == wire("wheel_legacy", bus_name)
    arm = config("arm.yaml")
    for board, messages in (
        ("wrist", ("command", "heartbeat")),
        ("base", ("command", "heartbeat")),
        ("gripper", ("command", "heartbeat", "start", "sensor_check")),
    ):
        node = arm[board]["ros__parameters"]
        for message in messages:
            bus_name = "motors" if message == "command" else message
            assert (node[message]["type"], node[message]["length"]) == wire(board, bus_name)
    odrive = arm["odrive"]["ros__parameters"]
    for message in ("axis_state", "controller_mode", "input_pos", "input_vel"):
        assert (odrive[message]["type"], odrive[message]["length"]) == wire("odrive", message)


def test_the_gripper_holds_its_servo_before_the_driver_gives_up():
    gripper = params("arm.yaml", "gripper")
    hold, timeout = gripper["hold"], can_bus()["command_timeout"]
    assert hold["after"] + hold["tick"] < timeout and hold["period"] + hold["tick"] < timeout


def test_the_safe_frames_of_the_arm_boards_give_no_pwm():
    arm = config("arm.yaml")
    for board in ("wrist", "base", "gripper"):
        command = arm[board]["ros__parameters"]["command"]
        safe = can_bus()["class"][board]["motors"]["safe"]
        motors = [v for v in command.values() if isinstance(v, dict) and "pwm" in v]
        assert motors and all(safe[m["pwm"]["offset"]] == 0 for m in motors)


def test_the_test_helpers_use_the_same_ids():
    from wheel_common import NODES

    assert NODES == params("wheels.yaml", "wheel")["node_id"]
