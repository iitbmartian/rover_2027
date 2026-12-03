"""Every topic and service name of the CAN nodes is in rover_can's can_topics.yaml, once: the code
defaults are those of that file, and renaming a name there is enough."""

import runpy
import signal
import time
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from firmware_boards import FirmwareBoards
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import Parameter
from rover_actuators.drive_actuator_node import DriveActuatorNode
from rover_actuators.fake_wheels_node import FakeWheelsNode
from rover_msgs.msg import (
    BaseReadings,
    CanHealth,
    GripperReadings,
    OdriveStatus,
    WheelEncoders,
    WristReadings,
)
from rover_msgs.srv import CanControl
from rover_sensors.drive_sensor_node import DriveSensorNode
from rover_test_utils import NodeProcess, Probe, wait_for, yaml_parameters
from std_msgs.msg import Int8MultiArray

# firmware_boards put the folder of the driver's tests on the path
from can_boards import NO_CHANNEL, require_bus  # isort: skip

CAN = Path(get_package_share_directory("rover_can"))
ACTUATION = Path(get_package_share_directory("rover_actuators"))
SENSORS = Path(get_package_share_directory("rover_sensors"))
TOPICS_FILE = CAN / "config" / "can_topics.yaml"
TOPICS = yaml.safe_load(TOPICS_FILE.read_text())
SHARED = TOPICS["/**"]["ros__parameters"]
NODES = [name for name in TOPICS if name != "/**"]
# ROS names the lifecycle services after the driver's node, so these follow it and not the file
FIXED = ("get_state_service", "change_state_service")
WHEELS = ("fl", "fr", "bl", "br")

# node -> (package, executable, settings file, whether it reads the shared board patterns)
CPP = {
    "can_bus": ("rover_can", "can_bus", CAN / "config" / "can_bus.yaml", True),
    "wheel_sensor": (
        "rover_sensors",
        "wheel_sensor_node",
        SENSORS / "config" / "wheels.yaml",
        True,
    ),
    "wheel_actuator": (
        "rover_actuators",
        "wheel_actuator_node",
        ACTUATION / "config" / "wheels.yaml",
        True,
    ),
    "wrist_sensor": (
        "rover_sensors",
        "wrist_sensor_node",
        SENSORS / "config" / "arm.yaml",
        True,
    ),
    "wrist_actuator": (
        "rover_actuators",
        "wrist_actuator_node",
        ACTUATION / "config" / "arm.yaml",
        True,
    ),
    "base_sensor": (
        "rover_sensors",
        "base_sensor_node",
        SENSORS / "config" / "arm.yaml",
        True,
    ),
    "base_actuator": (
        "rover_actuators",
        "base_actuator_node",
        ACTUATION / "config" / "arm.yaml",
        True,
    ),
    "gripper_sensor": (
        "rover_sensors",
        "gripper_sensor_node",
        SENSORS / "config" / "arm.yaml",
        True,
    ),
    "gripper_actuator": (
        "rover_actuators",
        "gripper_actuator_node",
        ACTUATION / "config" / "arm.yaml",
        True,
    ),
    "odrive_sensor": (
        "rover_sensors",
        "odrive_sensor_node",
        SENSORS / "config" / "arm.yaml",
        True,
    ),
    "odrive_actuator": (
        "rover_actuators",
        "odrive_actuator_node",
        ACTUATION / "config" / "arm.yaml",
        True,
    ),
    "can_manager": ("rover_can", "can_manager", CAN / "config" / "can_manager.yaml", False),
}
SENSORS = Path(get_package_share_directory("rover_sensors"))
PYTHON = {
    "drive_sensor": DriveSensorNode,
    "drive_actuator": DriveActuatorNode,
    "elec_fake_wheels": FakeWheelsNode,
}


def names_of(node):
    return TOPICS[node]["ros__parameters"]


def is_name(key):
    return key.endswith(("_topic", "_service"))


@pytest.mark.unit
def test_every_can_node_has_a_block_and_only_names():
    assert sorted(NODES) == sorted([*CPP, *PYTHON])
    assert sorted(SHARED) == ["rx_topic", "tx_topic"]
    for node in NODES:
        assert all(is_name(k) for k in names_of(node)), node
        assert not set(SHARED) & set(names_of(node)), f"{node} repeats a shared pattern"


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
            assert [k for k in given if is_name(k) and k != "joints"] == [], f"{path.name}: {node}"


@pytest.mark.unit
def test_the_two_ends_of_a_name_agree():
    def pick(node, key):
        return names_of(node)[key]

    for sender in ("drive_actuator", "elec_fake_wheels"):
        assert pick(sender, "command_topic") == pick("wheel_actuator", "command_topic")
    for reader in ("drive_sensor", "elec_fake_wheels"):
        assert pick(reader, "feedback_topic") == pick("wheel_sensor", "encoder_topic")
        assert pick(reader, "sensor_check_topic") == pick("wheel_sensor", "sensor_check_topic")
    assert pick("drive_sensor", "limit_switch_topic") == pick("wheel_sensor", "limit_switch_topic")
    applied = "applied_effort_topic"
    assert pick("drive_sensor", applied) == pick("drive_actuator", applied)
    assert pick("wheel_actuator", "health_topic") == pick("can_manager", "health_topic")
    assert pick("gripper_actuator", "readings_topic") == pick("gripper_sensor", "readings_topic")
    assert pick("odrive_actuator", "status_topic") == pick("odrive_sensor", "status_topic")
    assert pick("can_manager", "set_boards_service") == pick("can_bus", "set_boards_service")
    diagnostics = {n: names_of(n)["diagnostics_topic"] for n in CPP}
    assert len(set(diagnostics.values())) == 1, diagnostics


def value(v):
    assert v.type == 4, "a name is a string parameter"
    return v.string_value


def ask(client, names, what):
    """The answer to a GetParameters call. One can be lost while the node has not yet discovered
    the new client, so it is asked again."""
    asked = []

    def answered():
        if not asked or time.monotonic() - asked[-1][0] > 3.0:
            request = GetParameters.Request(names=list(names))
            asked.append((time.monotonic(), client.call_async(request)))
        return any(f.done() for _, f in asked)

    wait_for(answered, 20.0, what)
    return next(f for _, f in asked if f.done())


@pytest.mark.ros
@pytest.mark.limit(120)
def test_the_defaults_in_the_code_are_those_of_the_file(ros, tmp_path):
    probe = Probe("names")
    with ros.running(probe):
        for node, (package, executable, settings, shared) in CPP.items():
            patterns = dict(SHARED if shared else {})
            # a node that only reads a board has no tx pattern, one that only sends no rx pattern
            if node.endswith("_sensor"):
                del patterns["tx_topic"]
            if node.endswith("_actuator"):
                del patterns["rx_topic"]
            wanted = {**patterns, **names_of(node)}
            command = [str(Path(get_package_prefix(package)) / "lib" / package / executable)]
            command += ["--ros-args", "--params-file", str(settings)]
            if node in ("can_bus", "can_manager"):
                command += ["-p", f"channel:={NO_CHANNEL}"]
            with NodeProcess(command, env={"HOME": str(tmp_path)}) as process:
                client = probe.create_client(GetParameters, f"{node}/get_parameters")
                assert client.wait_for_service(timeout_sec=15.0), process.output()
                future = ask(client, wanted, f"the parameters of {node}")
                got = dict(zip(wanted, map(value, future.result().values), strict=True))
                probe.destroy_client(client)
                process.stop()
            assert got == wanted, node


@pytest.mark.ros
@pytest.mark.parametrize("name", PYTHON)
def test_the_defaults_of_the_python_nodes_are_those_of_the_file(ros, name):
    given = {"parameter_overrides": [Parameter("backend", value="dryrun")]}
    node = PYTHON[name](**(given if name.startswith("drive_") else {}))
    try:
        got = {key: node.get_parameter(key).value for key in names_of(name)}
        assert got == names_of(name)
    finally:
        node.destroy_node()


def renamed(folder, prefix="moved/"):
    """A copy of the file with every name that can change moved under a prefix."""
    tree = yaml.safe_load(TOPICS_FILE.read_text())
    for block in tree.values():
        values = block["ros__parameters"]
        for key in values:
            if key not in FIXED:
                values[key] = prefix + values[key]
    path = folder / "can_topics.yaml"
    path.write_text(yaml.safe_dump(tree))
    return path


def expanded():
    """Every topic and service name the file gives by default, patterns filled in."""
    boards = yaml_parameters(CAN / "config" / "can_bus.yaml", "can_bus")["devices"]
    out = set()
    for block in TOPICS.values():
        for key, name in block["ros__parameters"].items():
            if key in FIXED:
                continue
            if "{device}" in name:
                out |= {name.format(device=d) for d in boards}
            elif "{" in name:
                out |= {name.format(w=w, W=w.upper()) for w in WHEELS}
            else:
                out.add(name)
    return {"/" + name for name in out}


def graph(probe):
    names = [*probe.get_topic_names_and_types(), *probe.get_service_names_and_types()]
    return {name for name, _ in names}


@pytest.mark.ros
@pytest.mark.limit(110)
def test_renaming_in_this_file_alone_moves_the_whole_chain(ros, tmp_path):
    require_bus()
    topics = renamed(tmp_path)
    launch = ["ros2", "launch", "rover_bringup", "can_hardware.launch.py", "channel:=vcan0"]
    launch.append(f"topics:={topics}")
    lib = Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators"
    limits = Path(get_package_share_directory("rover_description")) / "config" / "rover_limits.yaml"
    readers = Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors"
    drive_programs = []
    for program, share in (
        (lib / "drive_actuator", ACTUATION),
        (readers / "drive_sensor", SENSORS),
    ):
        command = [str(program), "--ros-args"]
        for path in (topics, limits, share / "config" / "real_drive.yaml"):
            command += ["--params-file", str(path)]
        drive_programs.append(command)
    actuator, sensor = drive_programs

    probe = Probe("moved")
    probe.listen("moved/encoder_data_FL", WheelEncoders, 100)
    probe.listen("moved/sensor_check_fr", Int8MultiArray, 100)
    probe.listen("moved/wrist_readings", WristReadings, 100)
    probe.listen("moved/base_readings", BaseReadings, 100)
    probe.listen("moved/gripper_readings", GripperReadings, 100)
    probe.listen("moved/odrive_status", OdriveStatus, 100)
    probe.listen("moved/can/health", CanHealth, 10)
    control = probe.create_client(CanControl, "moved/can/control")
    boards = FirmwareBoards()
    home = {"HOME": str(tmp_path)}
    try:
        with ros.running(probe), NodeProcess(launch, env=home) as stack:
            with NodeProcess(actuator) as drive, NodeProcess(sensor) as feedback:
                for topic in ("moved/encoder_data_FL", "moved/sensor_check_fr"):
                    probe.wait_for_messages(topic, timeout=30.0)
                for board in ("wrist", "base", "gripper"):
                    probe.wait_for_messages(f"moved/{board}_readings", timeout=20.0)

                # healthy needs the heartbeats to pass both ways on the moved rx and tx topics
                def healthy():
                    messages = probe.messages("moved/can/health", 1)
                    states = {b.name: b.state for b in messages[0].boards} if messages else {}
                    wanted = (*WHEELS, "wrist", "base", "gripper")
                    return all(states.get(n) == 1 for n in wanted)

                wait_for(healthy, 20.0, "every fake board healthy")

                def command(action):
                    assert control.wait_for_service(timeout_sec=10.0)
                    future = control.call_async(CanControl.Request(action=action, boards=["fr"]))
                    wait_for(future.done, 10.0, action)
                    assert future.result().success, future.result().message

                command("stop")  # through the moved gate service of the driver
                command("start")

                def both_ends():  # discovered one after the other
                    topic = "moved/drive_command"
                    return probe.count_publishers(topic) == probe.count_subscribers(topic) == 1

                wait_for(both_ends, 10.0, "drive_actuator and wheel_actuator")
                for w in WHEELS:
                    assert probe.count_subscribers(f"moved/encoder_data_{w.upper()}") >= 1
                assert sorted(graph(probe) & expanded()) == [], "names that did not move"
                moved = {n.replace("/", "/moved/", 1) for n in expanded()}
                wait_for(lambda: moved <= graph(probe), 10.0, "every moved name")
                assert drive.alive(), drive.output()
                assert feedback.alive(), feedback.output()
            assert stack.alive(), stack.output()
            stack.stop(signal.SIGINT, 20.0)
    finally:
        boards.close()


@pytest.mark.ros
def test_the_bench_wheels_follow_a_renamed_file(ros, tmp_path):
    tree = yaml.safe_load(renamed(tmp_path).read_text())["elec_fake_wheels"]["ros__parameters"]
    node = FakeWheelsNode(parameter_overrides=[Parameter(k, value=v) for k, v in tree.items()])
    try:
        assert node.count_publishers("moved/encoder_data_FL") == 1
        assert node.count_publishers("moved/sensor_check_bl") == 1
        assert node.count_subscribers("moved/drive_command") == 1
        assert node.count_publishers("encoder_data_FL") == 0
    finally:
        node.destroy_node()


@pytest.mark.unit
def test_the_shell_command_reads_the_service_name_from_the_file(tmp_path, monkeypatch):
    (tmp_path / "config").mkdir()
    renamed(tmp_path / "config")
    monkeypatch.setattr(
        "ament_index_python.packages.get_package_share_directory", lambda package: str(tmp_path)
    )
    script = Path(get_package_prefix("rover_can")) / "lib" / "rover_can" / "can_control"
    assert runpy.run_path(str(script))["service_name"]() == "moved/can/control"
