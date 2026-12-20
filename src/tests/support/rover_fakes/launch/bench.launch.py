"""The real rover's drive stack on the bench, with simulated wheel boards and no CAN bus.

ros2 launch rover_fakes bench.launch.py input:=keyboard

The arguments are those of rover_bringup mobility.launch.py, which builds the controls with
parameters:=hardware, and input of rover_teleop teleop.launch.py, which starts the brake and the
operator input. The real board nodes fr_board ... bl_board of rover_can_boards and the joints of
rover_bringup joints.launch.py domain:=hardware (wheel_joints and the model) run beside them, and
fake_wheels stands in for the CAN driver and the four boards on can/<w>/rx and tx. joints_params
gives wheel_joints more parameter files.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from rover_fakes.launching.controls_stack import ControlsStack


class BenchStack(ControlsStack):
    """The controls for the real rover, the teleop, the joints and the fake wheel boards.

    BenchStack().description()
    """

    def __init__(self):
        super().__init__(("hardware",), "hardware")

    def setup(self, context):
        """The wheels, then the teleop and the controls."""
        return [*self.wheels(context), *super().setup(context)]

    def wheels(self, context):
        """The fake boards, their nodes and the joints of the hardware."""
        include = self.include
        return [
            include("rover_fakes", "fakes.launch.py", node="fake_wheels"),
            include("rover_can_boards", "boards.launch.py", boards="fr,fl,br,bl", respawn="false"),
            include(
                "rover_bringup",
                "joints.launch.py",
                domain="hardware",
                params=self.value(context, "joints_params"),
                names=self.value(context, "names"),
                use_sim_time="false",
                model_arguments="",
                model_joint_states="",
            ),
        ]

    def description(self):
        """The arguments, then the nodes."""
        files = DeclareLaunchArgument(
            "joints_params", default_value="", description="parameter files of wheel_joints"
        )
        return LaunchDescription([*self.arguments(), files, OpaqueFunction(function=self.setup)])


def generate_launch_description():
    return BenchStack().description()
