"""noisy_wheel_odometry.py: wheel feedback in, a body velocity with its variance out."""

import importlib.util
from pathlib import Path

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from rover_drive_joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_drive_kinematics.geometry.geometry_loader import GeometryLoader

pytestmark = pytest.mark.ros

FILE = Path(
    get_package_prefix("rover_localization_base"),
    "lib/rover_localization_base/noisy_wheel_odometry.py",
)


@pytest.fixture
def program(monkeypatch):
    spec = importlib.util.spec_from_file_location("noisy_wheel_odometry", FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module.FeedbackSubscription, "create", lambda *_: None)
    return module


@pytest.fixture
def node(program):
    rclpy.init()
    made = program.NoisyWheelOdometryNode()
    sent = []
    made.pub = type("Sent", (), {"publish": staticmethod(sent.append)})
    made.sent = sent
    yield made
    made.destroy_node()
    rclpy.try_shutdown()


def stamp(seconds=0):
    time = Odometry().header.stamp
    time.sec = seconds
    return time


def straight(omega):
    return dict.fromkeys(STEER_JOINTS, 0.0), dict.fromkeys(DRIVE_JOINTS, omega)


def test_without_noise_four_equal_wheels_give_their_speed_forward(node):
    pos, vel = straight(2.0)
    node.on_feedback(pos, vel, None, stamp(7))
    (odom,) = node.sent
    radius = GeometryLoader.load(GeometryLoader.default_path()).wheel_radius
    assert odom.twist.twist.linear.x == pytest.approx(2.0 * radius)
    assert odom.twist.twist.linear.y == pytest.approx(0.0, abs=1e-9)
    assert odom.twist.twist.angular.z == pytest.approx(0.0, abs=1e-9)
    assert odom.header.stamp.sec == 7
    assert (odom.header.frame_id, odom.child_frame_id) == ("odom", "base_footprint")


def test_the_covariance_holds_the_floor_and_marks_what_is_not_observed(node):
    pos, vel = straight(1.0)
    node.on_feedback(pos, vel, None, stamp())
    covariance = node.sent[0].twist.covariance
    assert [covariance[i] for i in (0, 7, 35)] == pytest.approx([0.01, 0.01, 0.01])
    assert [covariance[i] for i in (14, 21, 28)] == [1.0e6] * 3


@pytest.mark.parametrize("missing", ["steer", "drive"])
def test_feedback_without_all_four_wheels_is_not_fitted(node, missing):
    pos, vel = straight(1.0)
    if missing == "steer":
        pos.pop(STEER_JOINTS[0])
    else:
        vel.pop(DRIVE_JOINTS[0])
    node.on_feedback(pos, vel, None, stamp())
    assert node.sent == []


@pytest.mark.parametrize("running", [True, False])
def test_the_program_spins_until_interrupted_and_shuts_down(program, monkeypatch, running):
    events = []

    class Node:
        def destroy_node(self):
            events.append("destroyed")

    def spin(_):
        raise KeyboardInterrupt

    monkeypatch.setattr(program, "NoisyWheelOdometryNode", Node)
    monkeypatch.setattr(program.rclpy, "init", lambda: events.append("init"))
    monkeypatch.setattr(program.rclpy, "spin", spin)
    monkeypatch.setattr(program.rclpy, "ok", lambda: running)
    monkeypatch.setattr(program.rclpy, "shutdown", lambda: events.append("shutdown"))
    program.main()
    assert events == ["init", "destroyed", *(["shutdown"] if running else [])]
