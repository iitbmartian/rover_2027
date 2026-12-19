"""The drive stack against a fake Unity: setpoint and effort mode, and the brake in both."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from fake_unity import FakeUnity
from geometry_msgs.msg import TwistStamped
from rclpy.parameter import Parameter
from rover_drive_control.boards.wheel_boards_node import WheelBoardsNode
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.settings import PackageFiles
from rover_drive_control.steering.swerve_kinematics_node import SwerveKinematicsNode
from rover_drive_joints.joint_names import DRIVE_JOINTS
from rover_test_utils import Probe, file_overrides, wait_for
from rover_unity.drive.unity_drive_node import UnityDriveNode
from std_msgs.msg import Bool, Float64MultiArray

pytestmark = pytest.mark.ros

SETTINGS = Path(get_package_share_directory("rover_unity")) / "config/unity_drive.yaml"


class Stack:
    """The stack as the launch file starts it for a mode, with a fake Unity and an operator."""

    def __init__(self, ros, mode):
        remote = mode == "setpoint"
        controller = [Parameter("remote", value=remote)]
        adapter = file_overrides("unity_adapter", SETTINGS, publish_effort=not remote)
        self.unity = FakeUnity(mode)
        self.operator = Probe("operator")
        self.drive = self.operator.create_publisher(TwistStamped, "cmd_vel", 10)
        self.brake = self.operator.create_publisher(Bool, "safety/brake", 10)
        self.operator.create_timer(0.05, self.send)
        self.speed_wanted = 0.0
        files = PackageFiles()
        self.controller = WheelControllerNode(
            cli_args=files.cli_args("wheel_controller"), parameter_overrides=controller
        )
        self.nodes = [
            self.unity,
            self.operator,
            UnityDriveNode(parameter_overrides=adapter),
            WheelBoardsNode(parameter_overrides=file_overrides("wheel_boards", SETTINGS)),
            SwerveKinematicsNode(cli_args=files.cli_args("swerve_kinematics")),
            self.controller,
        ]
        self.ros = ros

    def send(self):
        msg = TwistStamped()
        msg.header.stamp = self.operator.get_clock().now().to_msg()
        msg.twist.linear.x = self.speed_wanted
        self.drive.publish(msg)

    def wheel_speed(self):
        return min(self.unity.speed.values())

    def __enter__(self):
        self.running = self.ros.running(*self.nodes)
        self.running.__enter__()
        return self

    def __exit__(self, *exc):
        self.running.__exit__(*exc)


@pytest.mark.parametrize("mode", ["setpoint", "effort"])
def test_the_rover_drives_and_a_brake_holds_the_wheels_still(ros, mode):
    with Stack(ros, mode) as stack:
        stack.speed_wanted = 0.5
        wait_for(lambda: stack.wheel_speed() > 1.0, 15, "the wheels to turn")
        assert stack.controller.state == "running"
        stack.brake.publish(Bool(data=True))
        wait_for(lambda: stack.controller.state == "braking", 5, "braking")
        wait_for(lambda: abs(max(stack.unity.speed.values())) < 0.05, 5, "the wheels to stop")
        if mode == "setpoint":
            assert stack.unity.enabled  # Unity's loops hold, they are not switched off
        # the operator keeps commanding, the wheels stay still
        wait_for(lambda: stack.wheel_speed() < 0.05, 2, "still wheels")
        assert all(abs(stack.unity.speed[j]) < 0.05 for j in DRIVE_JOINTS)


def test_setpoint_mode_sends_no_effort_and_gives_the_gains_to_unity(ros):
    with Stack(ros, "setpoint") as stack:
        probe = Probe("listener")
        probe.listen("unity/effort_cmd", Float64MultiArray)
        with ros.running(probe):
            wait_for(lambda: stack.unity.config, 10, "the gains")
            stack.speed_wanted = 0.3
            wait_for(lambda: stack.wheel_speed() > 0.5, 15, "the wheels to turn")
            assert probe.count("unity/effort_cmd") == 0


def test_the_loops_in_unity_are_cut_when_the_feedback_stops(ros):
    with Stack(ros, "setpoint") as stack:
        stack.speed_wanted = 0.5
        wait_for(lambda: stack.wheel_speed() > 1.0, 15, "the wheels to turn")
        stack.unity.publishing = False
        wait_for(lambda: not stack.unity.enabled, 5, "the enable to drop")
        assert stack.controller.state == "feedback_stale"
