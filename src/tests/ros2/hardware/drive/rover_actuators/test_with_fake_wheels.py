"""The two halves of the real adapter and the fake wheels together over the real message types."""

import math
import signal
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.parameter import Parameter
from rover_actuators.drive_actuator_node import DriveActuatorNode
from rover_actuators.fake_wheels_node import FakeWheelsNode
from rover_msgs.msg import DriveCommand, WheelEncoders, WheelFeedback
from rover_node_kit.values.wheels import WHEELS
from rover_sensors.drive_sensor_node import DriveSensorNode
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    contract_problems,
    load_contract,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import Int8MultiArray

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_actuators"))
SENSORS = Path(get_package_share_directory("rover_sensors"))
SCRIPT = str(
    Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators" / "drive_actuator"
)
JOINTS = [f"{w}_{k}" for k in ("steer", "drive") for w in WHEELS]


def fast_boot():
    return FakeWheelsNode(parameter_overrides=[Parameter("boot_delay", value=0.3)])


def test_the_nodes_match_the_contract(ros):
    watcher = Probe("contract_watcher")
    watcher.create_publisher(DriveCommand, "unused", 1)
    for w in WHEELS:
        watcher.create_publisher(JointState, f"unused_{w}", 1)
    # the limit switches come from rover_actuators only
    for w in WHEELS:
        watcher.create_publisher(Int8MultiArray, f"ls_{w}", 1)
    nodes = [DriveActuatorNode(), DriveSensorNode(), fast_boot()]
    with ros.running(watcher, *nodes):
        contracts = [load_contract(share / "contract.yaml", by="all") for share in (SHARE, SENSORS)]
        # the contracts also list the C++ board nodes; the limit switches come from them
        own = {
            side: [e for c in contracts for e in c[side] or [] if e.get("by") == "adapter"]
            for side in ("subscribes", "publishes")
        }
        encoders = {
            e["topic"]: e
            for c in contracts
            for e in c["publishes"] or []
            if e["topic"].startswith(("encoder_data", "sensor_check"))
        }
        own["publishes"] += encoders.values()
        names = ["drive_actuator", "drive_sensor", "elec_fake_wheels"]
        assert contract_problems(watcher, own, names, timeout=30) == []


def test_an_effort_turns_the_fake_wheels(ros):
    probe, fake = Probe("controller"), fast_boot()
    actuator, sensor = DriveActuatorNode(), DriveSensorNode()
    probe.listen("mobility/wheel_feedback", WheelFeedback, 100)
    probe.listen("drive_command", DriveCommand, 100)
    effort = probe.create_publisher(JointState, "mobility/effort_cmd", 10)
    u = [0.0] * 4 + [0.5] * 4
    probe.create_timer(0.02, lambda: effort.publish(JointState(name=JOINTS, effort=u)))

    def moving():
        rows = probe.messages("mobility/wheel_feedback")
        return (
            rows
            and len(rows[-1].modules) == 4
            and all(m.drive_velocity > 1.0 for m in rows[-1].modules)
        )

    def said():
        """The feedback carries exactly the effort that was sent."""
        rows = probe.messages("mobility/wheel_feedback")
        return rows and all(
            m.steer_effort == 0.0 and m.drive_effort == 0.5 for m in rows[-1].modules
        )

    with ros.running(probe, actuator, sensor, fake):
        wait_for(moving, 20, "the wheels to turn")
        wait_for(said, 10, "the applied effort in the feedback")
        command = probe.messages("drive_command")[-1]
    assert list(command.drive_pwm) == [121] * 4 and list(command.drive_direction) == [True] * 4
    assert list(command.explicit_pwm) == [0] * 4


def test_the_fake_wheels_send_the_two_parts_separately(ros):
    probe, fake = Probe("adapter_side"), fast_boot()
    probe.listen("encoder_data_FL", WheelEncoders, 100)
    with ros.running(probe, fake):
        wait_for(lambda: any(m.drive_quad for m in probe.messages("encoder_data_FL")), 20, "data")
        rows = probe.messages("encoder_data_FL")
    assert all(m.has_motor != m.has_sensor for m in rows)
    assert {m.has_motor for m in rows} == {True, False}
    assert all(m.header.stamp.sec > 0 for m in rows)


def test_the_fake_wheels_settings_are_declared_and_checked(ros):
    node = FakeWheelsNode()
    try:
        params = yaml_parameters(SHARE / "config" / "real_drive.yaml", "elec_fake_wheels")
        assert params and unknown_parameters(node, params) == []
    finally:
        node.destroy_node()
    with pytest.raises(ValueError, match="publish_rate"):
        FakeWheelsNode(parameter_overrides=[Parameter("publish_rate", value=0.0)])
    with pytest.raises(ValueError, match="ticks_per_rev"):
        FakeWheelsNode(parameter_overrides=[Parameter("ticks_per_rev", value=math.nan)])


def test_the_program_sends_zero_commands_on_exit(ros):
    probe = Probe("can_side")
    probe.listen("drive_command", DriveCommand, 200)
    with ros.running(probe), NodeProcess([SCRIPT]) as node:
        wait_for(lambda: probe.count("drive_command") > 5, 40, "commands")
        before = probe.count("drive_command")
        code = node.stop(signal.SIGINT)
        wait_for(lambda: probe.count("drive_command") >= before + 3, 10, "the last commands")
        last = probe.messages("drive_command", 3)
    assert_clean_exit(code, node.output())
    assert all(list(m.drive_pwm) == [0] * 4 and list(m.explicit_pwm) == [0] * 4 for m in last)
