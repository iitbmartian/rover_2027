"""The two halves of the real adapter and the fake wheels together over the real message types."""

import signal
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rover_actuators.stm32_blackpill.drive_actuator_node import DriveActuatorNode
from rover_configs import ConfigFiles
from rover_drive_joints.joint_names import JOINTS
from rover_fakes.wheels.fake_wheels_node import FakeWheelsNode
from rover_msgs.msg import WheelFeedback
from rover_sensors.stm32_blackpill.drive_sensor_node import DriveSensorNode
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    contract_problems,
    file_overrides,
    load_contract,
    wait_for,
)
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_actuators"))
SENSORS = Path(get_package_share_directory("rover_sensors"))
SCRIPT = str(
    Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators" / "drive_actuator"
)


CAN_TOPICS = ConfigFiles().path("can/names.yaml")
# the board health pair of its one owner, and the real target's one file
DRIVE_FILES = [
    ConfigFiles().path(f"mobility/{name}")
    for name in ("board_health.yaml", "targets/real_drive.yaml")
]


def adapters():
    """The two halves with the files the launch gives them."""
    nodes = []
    for make, name in ((DriveActuatorNode, "drive_actuator"), (DriveSensorNode, "drive_sensor")):
        files = (CAN_TOPICS, *DRIVE_FILES)
        nodes.append(make(parameter_overrides=file_overrides(name, *files)))
    return nodes


def fake_wheels():
    return FakeWheelsNode(parameter_overrides=file_overrides("fake_wheels", CAN_TOPICS))


def test_the_nodes_match_the_contract(ros):
    watcher = Probe("contract_watcher")
    nodes = [*adapters(), fake_wheels()]
    with ros.running(watcher, *nodes):
        contracts = [load_contract(share / "contract.yaml", by="all") for share in (SHARE, SENSORS)]
        own = {
            side: [e for c in contracts for e in c[side] or [] if e.get("by") == "adapter"]
            for side in ("subscribes", "publishes")
        }
        names = ["drive_actuator", "drive_sensor", "fake_wheels"]
        assert contract_problems(watcher, own, names, timeout=30) == []


def test_an_effort_turns_the_fake_wheels(ros):
    probe = Probe("controller")
    nodes = [*adapters(), fake_wheels()]
    probe.listen("mobility/wheel_feedback", WheelFeedback, 100)
    effort = probe.create_publisher(JointState, "mobility/effort_cmd", 10)
    u = [0.5 if j.endswith("_drive") else 0.0 for j in JOINTS]
    probe.create_timer(0.02, lambda: effort.publish(JointState(name=list(JOINTS), effort=u)))

    def moving():
        rows = probe.messages("mobility/wheel_feedback")
        return (
            rows
            and len(rows[-1].modules) == 4
            and all(
                m.drive_velocity > 1.0 and m.drive_position > 0.1 and m.drive_effort == 0.5
                for m in rows[-1].modules
            )
        )

    with ros.running(probe, *nodes):
        wait_for(moving, 20, "the wheels to turn")


def test_the_program_sends_zero_duty_on_exit(ros):
    probe = Probe("can_side")
    probe.listen("hw/drive/bl/duty", JointState, 200)
    command = [SCRIPT, "--ros-args", "--params-file", str(CAN_TOPICS)]
    for path in DRIVE_FILES:
        command += ["--params-file", str(path)]
    with ros.running(probe), NodeProcess(command) as node:
        wait_for(lambda: probe.count("hw/drive/bl/duty") > 5, 40, "commands")
        code = node.stop(signal.SIGINT)
        last = probe.messages("hw/drive/bl/duty", 1)
    assert_clean_exit(code, node.output())
    assert list(last[-1].effort) == [0.0] * 2
