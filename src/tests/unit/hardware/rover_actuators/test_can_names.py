"""rover_can's can_topics.yaml holds every topic and service name of the CAN nodes, once."""

import runpy
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import DRIVER_FILE, MANAGER_FILE
from rover_actuators.stm32_blackpill.drive_actuator_node import DriveActuatorNode
from rover_can_supervisor.can_supervisor_node import CanSupervisorNode
from rover_configs import ConfigFiles
from rover_fakes.wheels.fake_wheels_node import FakeWheelsNode
from rover_sensors.stm32_blackpill.drive_sensor_node import DriveSensorNode
from rover_test_utils import yaml_parameters

CAN = Path(get_package_share_directory("rover_can"))
ACTUATION = Path(get_package_share_directory("rover_actuators"))


SENSORS = Path(get_package_share_directory("rover_sensors"))
TOPICS_FILE = CAN / "config" / "can_topics.yaml"


TOPICS = yaml.safe_load(TOPICS_FILE.read_text())
SHARED = TOPICS["/**"]["ros__parameters"]


# the driver and manager of can1 (configs/can/buses.yaml): the nodes of can0, named after their bus
ALIASES = {"can_bus_can1": "can_bus_can0", "can_manager_can1": "can_manager_can0"}
NODES = [name for name in TOPICS if name != "/**" and name not in ALIASES]
# ROS names the lifecycle services after the driver's node, so these follow it and not the file
FIXED = ("get_state_service", "change_state_service")
# node -> (package, executable, settings file, whether it reads the shared board patterns)
CPP = {
    "can_bus_can0": ("rover_can", "can_bus", DRIVER_FILE, True),
    "wheel_sensor": (
        "rover_sensors",
        "board_sensor_node",
        SENSORS / "config" / "wheels.yaml",
        True,
    ),
    "wheel_actuator": (
        "rover_actuators",
        "board_actuator_node",
        ACTUATION / "config" / "wheels.yaml",
        True,
    ),
    "wrist_sensor": (
        "rover_sensors",
        "board_sensor_node",
        SENSORS / "config" / "arm.yaml",
        True,
    ),
    "wrist_actuator": (
        "rover_actuators",
        "board_actuator_node",
        ACTUATION / "config" / "arm.yaml",
        True,
    ),
    "base_sensor": (
        "rover_sensors",
        "board_sensor_node",
        SENSORS / "config" / "arm.yaml",
        True,
    ),
    "base_actuator": (
        "rover_actuators",
        "board_actuator_node",
        ACTUATION / "config" / "arm.yaml",
        True,
    ),
    "gripper_sensor": (
        "rover_sensors",
        "board_sensor_node",
        SENSORS / "config" / "arm.yaml",
        True,
    ),
    "gripper_actuator": (
        "rover_actuators",
        "board_actuator_node",
        ACTUATION / "config" / "arm.yaml",
        True,
    ),
    "odrive_sensor": (
        "rover_sensors",
        "board_sensor_node",
        SENSORS / "config" / "arm.yaml",
        True,
    ),
    "odrive_actuator": (
        "rover_actuators",
        "board_actuator_node",
        ACTUATION / "config" / "arm.yaml",
        True,
    ),
    "can_manager_can0": ("rover_can", "can_manager", MANAGER_FILE, False),
}
SENSORS = Path(get_package_share_directory("rover_sensors"))


PYTHON = {
    "drive_sensor": DriveSensorNode,
    "drive_actuator": DriveActuatorNode,
    "fake_wheels": FakeWheelsNode,
    "can_supervisor": CanSupervisorNode,
}


def names_of(node):
    return TOPICS[node]["ros__parameters"]


def is_name(key):
    return key.endswith(("_topic", "_topics", "_service"))


@pytest.mark.unit
def test_every_can_node_has_a_block_and_only_names():
    assert sorted(NODES) == sorted([*CPP, *PYTHON])
    assert sorted(SHARED) == ["rx_topic", "tx_topic"]
    for node in NODES:
        assert all(is_name(k) for k in names_of(node)), node
        assert not set(SHARED) & set(names_of(node)), f"{node} repeats a shared pattern"


@pytest.mark.unit
def test_each_bus_has_the_names_of_can0_with_its_own_bus_name():
    for alias, node in ALIASES.items():
        assert sorted(names_of(alias)) == sorted(names_of(node)), alias
        for key, name in names_of(node).items():
            assert names_of(alias)[key] == name.replace("can0", "can1"), f"{alias}: {key}"


# Settings that end in _topic and belong to other homes: `joints` lists joint names. `brake_topic`
# is the placeholder of the brake that every guarded node of the rover reads (rover_node_kit
# BRAKE, safety/brake). configs/mobility/names.yaml renames it with the drive stack. A second home
# in the CAN names file would leave drive_actuator on the old name in the renaming test.
NOT_CAN_NAMES = ("joints", "brake_topic")


@pytest.mark.unit
def test_no_other_settings_file_holds_a_name():
    files = [f for share in (CAN, ACTUATION, SENSORS) for f in (share / "config").glob("*.yaml")]
    for path in files:
        if path.name == TOPICS_FILE.name:
            continue
        blocks = yaml.safe_load(path.read_text()) or {}  # a skeleton file holds comments only
        for node in NODES:
            if node not in blocks:
                continue
            given = yaml_parameters(path, node)
            names = [k for k in given if is_name(k) and k not in NOT_CAN_NAMES]
            assert names == [], f"{path.name}: {node}"


@pytest.mark.unit
def test_the_brake_placeholder_is_the_one_name_of_the_brake():
    """The settings of every guarded node give the brake name that configs/mobility/names.yaml
    renames, so the guard and drive_actuator stay on one topic."""
    renamed = yaml.safe_load(ConfigFiles().path("mobility/names.yaml").read_text())["names"]
    for path in (ACTUATION / "config" / "arm.yaml", ACTUATION / "config" / "wheels.yaml"):
        for node, block in yaml.safe_load(path.read_text()).items():
            if "brake_topic" in block["ros__parameters"]:
                assert block["ros__parameters"]["brake_topic"] in renamed, f"{path.name}: {node}"


@pytest.mark.unit
def test_the_two_ends_of_a_name_agree():
    def pick(node, key):
        return names_of(node)[key]

    # {w} of the drive's four topics is the {device} of each wheel board node: the boards are named
    # after their wheels
    for sender in ("drive_actuator", "fake_wheels"):
        duty = pick(sender, "duty_topic")
        assert "{w}" in duty
        assert duty.replace("{w}", "{device}") == pick("wheel_actuator", "duty_topic")
    assert pick("fake_wheels", "health_topic") == pick("can_manager_can0", "health_topic")
    managers = [pick(m, "health_topic") for m in ("can_manager_can0", "can_manager_can1")]
    for consumer in ("drive_sensor", "wheel_actuator"):
        assert pick(consumer, "health_topics") == managers
    for reader in ("drive_sensor", "fake_wheels"):
        state = pick(reader, "state_topic").replace("{w}", "{device}")
        assert state == pick("wheel_sensor", "state_topic")
    applied = "applied_effort_topic"
    assert pick("drive_sensor", applied) == pick("drive_actuator", applied)
    assert pick("gripper_actuator", "readings_topic") == pick("gripper_sensor", "readings_topic")
    assert pick("odrive_actuator", "status_topic") == pick("odrive_sensor", "status_topic")
    for bus in ("can0", "can1"):
        manager, driver = f"can_manager_{bus}", f"can_bus_{bus}"
        assert pick(manager, "set_boards_service") == pick(driver, "set_boards_service")
    diagnostics = {n: names_of(n)["diagnostics_topic"] for n in CPP}
    assert len(set(diagnostics.values())) == 1, diagnostics


def renamed(folder, prefix="moved/"):
    """A copy of the file with every name that can change moved under a prefix."""
    tree = yaml.safe_load(TOPICS_FILE.read_text())
    for block in tree.values():
        values = block["ros__parameters"]
        for key in values:
            if key not in FIXED:
                given = values[key]
                moved = isinstance(given, list)
                values[key] = [prefix + n for n in given] if moved else prefix + given
    path = folder / "can_topics.yaml"
    path.write_text(yaml.safe_dump(tree))
    return path


@pytest.mark.unit
def test_the_shell_command_reads_the_service_name_from_the_file(tmp_path, monkeypatch):
    (tmp_path / "config").mkdir()
    renamed(tmp_path / "config")
    monkeypatch.setattr(
        "ament_index_python.packages.get_package_share_directory", lambda package: str(tmp_path)
    )
    script = Path(get_package_prefix("rover_can")) / "lib" / "rover_can" / "can_control"
    assert runpy.run_path(str(script))["service_name"]() == "moved/can/can0/control"
