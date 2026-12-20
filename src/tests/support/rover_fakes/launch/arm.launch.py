"""The whole arm stack on a fake arm, with no CAN bus and no ODrive.

ros2 launch rover_fakes arm.launch.py                     # the arm alone, the brake released
ros2 launch rover_fakes arm.launch.py input:=keyboard     # and the keyboard window to jog it
ros2 launch rover_fakes arm.launch.py zero:=false         # the zeros are for a person to set

It starts fake_arm (the two ODrives and their board nodes), arm_joints and the model, the arm
controls, and the brake with the operator input of rover_teleop. With zero:=true it sets both zeros
once, at the pose of configs/joints/arm/calibration/zero.yaml. The wrist, link base and gripper
boards are not faked: arm/state lists them as waiting.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_fakes.launching.controls_stack import INPUTS, ControlsStack

# again until it is accepted: arm_joints refuses it before the first position of each axis
SET_ZERO = (
    'until ros2 service call /arm/set_zero rover_msgs/srv/ArmSetZero "{}" | grep -q success=True; '
    "do sleep 0.5; done"
)


class ArmStack:
    """The launch description of the arm on a fake arm."""

    @staticmethod
    def description():
        """The two arguments, then the nodes."""
        include = ControlsStack.include
        return LaunchDescription(
            [
                DeclareLaunchArgument(
                    "input", default_value="none", choices=INPUTS, description="who jogs"
                ),
                DeclareLaunchArgument(
                    "zero",
                    default_value="true",
                    choices=["true", "false"],
                    description="set both zeros at the pose of zero.yaml",
                ),
                Node(package="rover_fakes", executable="fake_arm", output="screen"),
                include("rover_joints", "arm_joints.launch.py"),
                include("rover_arm_control", "arm_nodes.launch.py"),
                OpaqueFunction(function=ArmStack._teleop),
                ExecuteProcess(
                    cmd=["bash", "-c", SET_ZERO],
                    condition=IfCondition(LaunchConfiguration("zero")),
                ),
            ]
        )

    @staticmethod
    def _teleop(context):
        chosen = LaunchConfiguration("input").perform(context)
        return [ControlsStack.include("rover_teleop", "teleop.launch.py", input=chosen)]


def generate_launch_description():
    """Entry point of ros2 launch."""
    return ArmStack.description()
