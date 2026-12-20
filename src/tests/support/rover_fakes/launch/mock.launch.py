"""Start the drive stack on the mock adapter: the same nodes as on the rover, no simulator.

ros2 launch rover_fakes mock.launch.py input:=keyboard

The arguments are those of rover_bringup mobility.launch.py, which builds the controls, and input of
rover_teleop teleop.launch.py, which starts the brake and the operator input. The mock is the one
target here, with config/mock_drive.yaml as its parameters file. The mock adapter (fakes.launch.py)
and the model (rover_description description.launch.py) start beside the controls, as
joints.launch.py starts them for the other targets. Wheel odometry runs and publishes tf, since no
state estimator does.
"""

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from rover_fakes.launching.controls_stack import ControlsStack, share


class MockStack(ControlsStack):
    """The controls and the teleop with the mock as their target.

    MockStack().description()
    """

    def __init__(self):
        super().__init__(
            ("mock",), "mock", lambda name: share("rover_fakes", "config", "mock_drive.yaml")
        )

    def setup(self, context):
        """The model and the mock adapter, then the teleop and the controls."""
        clock = "true" if self.value(context, "use_sim_time") == "true" else "false"
        names = self.value(context, "names")
        return [
            self.include(
                "rover_description", "description.launch.py", names=names, use_sim_time=clock
            ),
            self.include(
                "rover_fakes",
                "fakes.launch.py",
                node="mock_adapter",
                params=self.value(context, "extra_params"),
                late_params="",
                names=names,
                use_sim_time=clock,
            ),
            *super().setup(context),
        ]

    def description(self):
        """The arguments, then the nodes."""
        return LaunchDescription([*self.arguments(), OpaqueFunction(function=self.setup)])


def generate_launch_description():
    return MockStack().description()
