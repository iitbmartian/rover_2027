"""A value that two files must agree on has one home, and the other copy is proved equal to it."""

import re
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from board_files import board_files
from configs_values import DRIVER_FILE, every_bus, merged
from rover_configs import ConfigFiles
from rover_node_kit.values.wheels import CAN_ORDER, WHEELS

pytestmark = pytest.mark.unit

ACTUATION = Path(get_package_share_directory("rover_actuators"))
CAN = Path(get_package_share_directory("rover_can"))
SRC = Path(__file__).resolve().parents[4]  # the src folder of the repository


def share_of(package):
    return Path(get_package_share_directory(package))


def config(name):
    if name in ("wheels.yaml", "arm.yaml"):  # a board may be split over both packages
        return board_files(share_of, name)
    return yaml.safe_load((ACTUATION / "config" / name).read_text())


def params(name, node):
    return config(name)[node]["ros__parameters"]


def can_bus():
    """The driver settings with the boards and classes of every bus, from configs/."""
    settings = yaml.safe_load((DRIVER_FILE).read_text())["can_bus"]
    return merged(settings["ros__parameters"], every_bus("can_bus"))


def test_wheel_orders_of_the_targets():
    for package, node, file in (
        ("rover_gazebo", "gazebo_adapter", "gazebo_drive.yaml"),
        ("rover_unity", "unity_adapter", "unity_drive.yaml"),
    ):
        text = (share_of(package) / "config" / file).read_text()
        assert yaml.safe_load(text)[node]["ros__parameters"]["command_order"] == list(WHEELS)


def test_the_can_files_list_the_wheels_in_the_can_order():
    ids = [params("wheels.yaml", w)["node_id"] for w in CAN_ORDER]  # one node per wheel board
    assert ids == sorted(ids)
    assert can_bus()["devices"][:4] == list(CAN_ORDER)
    assert list(can_bus()["device"])[:4] == list(CAN_ORDER)


def test_the_cpp_node_has_the_can_order():
    hpp = (SRC / "hardware/can_bus/rover_can/include/rover_can/codec/wheels.hpp").read_text()
    names = re.search(r"kWheelNames\{([^}]*)\}", hpp).group(1)
    assert re.findall(r'"(\w+)"', names) == list(CAN_ORDER)


# the motors and encoders: rover_motors.yaml is their one home, the plants are in joint_plants.yaml


def motors_yaml():
    path = Path(get_package_share_directory("rover_description")) / "config" / "rover_motors.yaml"
    return yaml.safe_load(path.read_text())["rover_motors"]


def plants_yaml():
    path = Path(get_package_share_directory("rover_motor_model")) / "config" / "joint_plants.yaml"
    return yaml.safe_load(path.read_text())["joint_plants"]


def test_the_motor_constants_of_the_code_are_those_of_the_file():
    from dataclasses import asdict

    from rover_motor_model.motor_settings import (
        DRIVE_MOTOR,
        DRIVE_PLANT,
        STEER_MOTOR,
        STEER_PLANT,
        MotorParams,
    )

    file, plants = motors_yaml(), plants_yaml()
    assert asdict(DRIVE_MOTOR) == file["drive_motor"] == asdict(MotorParams())
    assert asdict(STEER_MOTOR) == file["steer_motor"]
    for plant, name in ((DRIVE_PLANT, "drive_plant"), (STEER_PLANT, "steer_plant")):
        assert {k: getattr(plant, k) for k in plants[name]} == plants[name]


def test_the_plants_left_the_motors_file():
    assert not {"drive_plant", "steer_plant"} & set(motors_yaml())


@pytest.mark.parametrize(
    "package, name",
    [
        ("rover_fakes", "mock_drive.yaml"),
        ("rover_gazebo", "gazebo_drive.yaml"),
        ("rover_unity", "unity_drive.yaml"),
        ("configs", "mobility/targets/real_drive.yaml"),
    ],
)
def test_a_target_file_does_not_repeat_the_motors(package, name):
    if package == "configs":
        text = ConfigFiles().path(name).read_text()
    else:
        text = (share_of(package) / "config" / name).read_text()
    for key in (
        "drive_motor:",
        "steer_motor:",
        "_plant:",
        "counts_per_rev",
        "ticks_per_rev",
        "imu_scale:",
    ):
        assert not [ln for ln in text.splitlines() if key in ln and not ln.lstrip().startswith("#")]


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
    ids = {w: params("wheels.yaml", w)["node_id"] for w in CAN_ORDER}
    assert {w: table[w][0] for w in CAN_ORDER} == ids
    assert {table[w][1] for w in CAN_ORDER} == {"wheel"}
    assert sorted(ids.values()) == [1, 2, 3, 4]


def test_the_arm_node_ids_are_those_of_the_board_table():
    table = board_table()
    arm = config("arm.yaml")
    for board in ("wrist", "base", "gripper"):
        assert arm[board]["ros__parameters"]["node_id"] == table[board][0]
    for board in ("shoulder", "elbow"):  # one node per ODrive
        assert arm[board]["ros__parameters"]["node_id"] == table[board][0]
        assert table[board][1] == "odrive"
    assert len({node for node, _ in table.values()}) == len(table)  # no id twice


def test_the_board_ids_are_those_of_the_boards():
    table = board_table()
    # the link base firmware also uses 9 today: one of the two has to change on the board
    assert (table["wrist"][0], table["gripper"][0], table["base"][0]) == (9, 10, 8)
    assert (table["shoulder"][0], table["elbow"][0]) == (6, 7)


def test_the_frame_types_and_lengths_sent_are_those_of_the_driver():
    for board in CAN_ORDER:  # one node per wheel board
        wheel = params("wheels.yaml", board)
        for message in ("motors", "heartbeat"):
            assert (wheel[message]["type"], wheel[message]["length"]) == wire("wheel", message)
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
    for board in ("shoulder", "elbow"):  # one node per ODrive
        odrive = arm[board]["ros__parameters"]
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

    assert {w: params("wheels.yaml", w)["node_id"] for w in CAN_ORDER} == NODES
