"""Start one fake of the rover's hardware.

ros2 launch rover_fakes fakes.launch.py                    # mock_adapter: the drive without a rover
ros2 launch rover_fakes fakes.launch.py node:=fake_wheels  # the wheel boards, on CAN frames

mock_adapter stands in for the whole adapter of a target, with config/mock_drive.yaml. fake_wheels
stands in for the CAN driver and the four wheel boards: it reads can/<w>/tx and sends can/<w>/rx, so
the board nodes of rover_can_boards and wheel_boards run on it. The stacks that use them are
bench.launch.py (the real rover's drive stack with fake_wheels) and mock.launch.py. The
arguments params, late_params, names and use_sim_time are those of NodeSettings in rover_node_kit.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_configs import ConfigLoader
from rover_node_kit.launch.adapter_launch import AdapterLaunch
from rover_node_kit.launch.node_settings import NodeSettings

FAKES = ["mock_adapter", "fake_wheels"]


class FakesLaunch:
    """The launch description of one fake."""

    def __init__(self):
        self._adapter = AdapterLaunch(
            "rover_fakes", "mock_adapter", "mock_adapter", "mock_drive.yaml"
        )

    def description(self):
        """Argument node and the four NodeSettings ones, then the fake chosen."""
        node = DeclareLaunchArgument(
            "node", default_value="mock_adapter", choices=FAKES, description="which fake to start"
        )
        return LaunchDescription(
            [node, *NodeSettings.arguments(), OpaqueFunction(function=self._start)]
        )

    def _start(self, context):
        if LaunchConfiguration("node").perform(context) == "mock_adapter":
            return self._adapter.nodes(context)
        return [self._wheels()]

    @staticmethod
    def _wheels():
        config = ConfigLoader().load()
        topics = {"rx_topic": config.topic_pattern("rx"), "tx_topic": config.topic_pattern("tx")}
        return Node(
            package="rover_fakes",
            executable="fake_wheels",
            name="fake_wheels",
            output="screen",
            parameters=[topics],
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return FakesLaunch().description()
