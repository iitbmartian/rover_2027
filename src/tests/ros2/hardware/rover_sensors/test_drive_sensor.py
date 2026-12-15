"""The reading half of the real rover's drive adapter, without the CAN side."""

import math
import signal
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.time import Time
from rover_configs import ConfigFiles
from rover_drive_joints.joint_names import JOINTS
from rover_msgs.msg import BoardHealth, CanHealth, WheelBoardState, WheelModuleState
from rover_node_kit.node.parameters import OVERRIDABLE
from rover_node_kit.values.wheels import WHEELS
from rover_sensors.stm32_blackpill.drive_sensor_node import DriveSensorNode
from rover_test_utils import (
    NodeProcess,
    assert_clean_exit,
    file_overrides,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_sensors"))
SCRIPT = str(Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors" / "drive_sensor")


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


# the files the launch gives the node: the CAN topic names, the board health pair of its one owner,
# then the real target's one file
REAL_DRIVE = ConfigFiles().path("mobility/targets/real_drive.yaml")
FILES = (
    Path(get_package_share_directory("rover_can")) / "config" / "can_topics.yaml",
    ConfigFiles().path("mobility/board_health.yaml"),
    REAL_DRIVE,
)
ARGS = ["--ros-args", *(a for path in FILES for a in ("--params-file", str(path)))]


# the template of rover_can config/can_topics.yaml, given here so these tests do not wait for it
STATE_TOPIC = "hw/drive/{w}/wheel_state"


def adapter(**values):
    values = {"backend": "dryrun", "require_health": False, "state_topic": STATE_TOPIC, **values}
    node = DriveSensorNode(parameter_overrides=file_overrides("drive_sensor", *FILES, **values))
    node.backend = "elec"  # report the health flags, with nothing subscribed
    node.feedback_pub, node.joint_pub = Sink(), Sink()
    return node


def subscribed(**values):
    """An adapter reading its topics, with {topic: callback} of its wheel state subscriptions."""
    node = adapter(backend="elec", **values)
    states = {
        s.topic_name.lstrip("/"): s.callback
        for s in node.subscriptions
        if s.msg_type is WheelBoardState
    }
    return node, states


def state(wheel, now):
    msg = WheelBoardState(wheel=wheel, flags=WheelBoardState.READY, drive_velocity=1.0)
    msg.steer_angle, msg.drive_current, msg.steer_current = 0.2, 0.0, 0.0
    msg.header.stamp = Time(nanoseconds=now).to_msg()
    return msg


def feed(node, age=0.0, wheels=WHEELS, flags=WheelBoardState.READY, speed=2.0, angle=0.3, now=None):
    """States stamped `age` s before `now` (ns; default: the node clock)."""
    if now is None:
        now = node.get_clock().now().nanoseconds
    for wheel in wheels:
        msg = WheelBoardState(wheel=wheel, flags=flags, drive_velocity=speed, steer_angle=angle)
        msg.drive_current, msg.steer_current = 1.5, math.nan
        msg.header.stamp = Time(nanoseconds=now - int(age * 1e9)).to_msg()
        node.on_state(msg)


def modules(node):
    return {m.wheel: m for m in node.feedback_pub.msgs[-1].modules}


def test_states_become_feedback_with_an_integrated_wheel_angle(ros):
    node = adapter()
    try:
        now = node.get_clock().now().nanoseconds  # one reading: the stamps are 0.05 s apart
        feed(node, age=0.05, now=now)
        feed(node, now=now)
        got = modules(node)["fl"]
        assert got.steer_position == pytest.approx(0.3)
        assert got.drive_velocity == pytest.approx(2.0)
        assert got.drive_position == pytest.approx(0.1, abs=1e-3)
        assert got.drive_current == pytest.approx(1.5) and math.isnan(got.steer_current)
        assert got.flags & WheelModuleState.DRIVE_VALID
    finally:
        node.destroy_node()


def test_a_set_is_built_from_the_four_wheel_topics(ros):
    node, states = subscribed(feedback_on_complete=True)
    try:
        assert sorted(states) == sorted(f"hw/drive/{w}/wheel_state" for w in WHEELS)
        now = node.get_clock().now().nanoseconds
        for wheel in WHEELS[:-1]:
            states[f"hw/drive/{wheel}/wheel_state"](state(wheel, now))
        assert node.feedback_pub.msgs == []  # not complete yet
        states[f"hw/drive/{WHEELS[-1]}/wheel_state"](state(WHEELS[-1], now))
        assert len(node.feedback_pub.msgs) == 1
        assert set(modules(node)) == set(WHEELS)
    finally:
        node.destroy_node()


def test_with_one_wheel_silent_the_timer_publishes(ros):
    node, states = subscribed(feedback_on_complete=True)
    try:
        now = node.get_clock().now().nanoseconds
        for wheel in WHEELS[:-1]:
            states[f"hw/drive/{wheel}/wheel_state"](state(wheel, now))
        assert node.feedback_pub.msgs == [] and node.last_set is None  # no complete set
        node.step()  # the timer
        assert len(node.feedback_pub.msgs) == 1
        got = modules(node)
        assert WHEELS[-1] not in got  # the silent wheel: nothing fresh
        assert got[WHEELS[0]].drive_velocity == pytest.approx(1.0)
    finally:
        node.destroy_node()


def test_a_state_on_another_wheels_topic_is_dropped(ros):
    node, states = subscribed()
    try:
        now = node.get_clock().now().nanoseconds
        states["hw/drive/fr/wheel_state"](state("fl", now))
        assert "fl" not in node.new_wheels and "fr" not in node.new_wheels
    finally:
        node.destroy_node()


def test_limit_flags_reach_the_feedback(ros):
    node = adapter()
    try:
        feed(node, flags=WheelBoardState.READY | WheelBoardState.LIMIT_RIGHT)
        flags = modules(node)["br"].flags
        assert flags & WheelModuleState.LIMIT_RIGHT and flags & WheelModuleState.LIMIT_SWITCH
        assert not flags & WheelModuleState.LIMIT_LEFT
    finally:
        node.destroy_node()


def test_a_wheel_is_left_out_when_not_ready_or_not_healthy(ros):
    node = adapter(require_health=True)
    try:
        feed(node)
        assert node.feedback_pub.msgs == []
        healthy = [BoardHealth(name=w, state=BoardHealth.HEALTHY) for w in WHEELS if w != "bl"]
        node.on_health(CanHealth(boards=healthy))
        feed(node)
        assert not any(n.startswith("bl_") for n in node.joint_pub.msgs[-1].name)
        assert len(node.joint_pub.msgs[-1].name) == 6
        feed(node, wheels=("fr",), flags=0)
        node.publish_feedback()
        assert not any(n.startswith("fr_") for n in node.joint_pub.msgs[-1].name)
    finally:
        node.destroy_node()


@pytest.mark.parametrize("age", [1.0, -1.0])
def test_a_sample_stamped_far_from_the_clock_is_dropped(ros, age):
    node = adapter()
    try:
        feed(node, age=age)
        assert node.late == 4 and node.feedback_pub.msgs == []
    finally:
        node.destroy_node()


def test_an_implausible_speed_is_not_published(ros):
    node = adapter()
    try:
        feed(node, speed=1e4)
        assert math.isnan(modules(node)["fl"].drive_velocity)
    finally:
        node.destroy_node()


def test_every_key_of_the_settings_file_is_declared(ros, monkeypatch):
    # only what the code declares counts, not every key it was given
    monkeypatch.setitem(OVERRIDABLE, "automatically_declare_parameters_from_overrides", False)
    node = adapter()
    try:
        params = yaml_parameters(REAL_DRIVE, "drive_sensor")
        assert params and unknown_parameters(node, params) == []
        assert len(JOINTS) == 8
    finally:
        node.destroy_node()


@pytest.mark.parametrize("name", ["steer_rate_window", "health_timeout", "sensor_depth"])
def test_bad_parameters_are_refused_by_name(ros, name):
    with pytest.raises(ValueError, match=name):
        adapter(**{name: 0 if name == "sensor_depth" else 0.0})


def test_a_state_topic_without_the_wheel_is_refused(ros):
    with pytest.raises(ValueError, match="state_topic"):
        adapter(state_topic="hw/drive/wheel_state")


@pytest.mark.limit(90)
@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_program_exits_cleanly(sig):
    # the node is named: a plain -p loses to its block in the settings file
    with NodeProcess([SCRIPT, *ARGS, "-p", "drive_sensor:backend:=dryrun"]) as node:
        wait_for(lambda: "dryrun" in node.output(), 60, "the node to be ready")
        code = node.stop(sig)
    assert_clean_exit(code, node.output())
