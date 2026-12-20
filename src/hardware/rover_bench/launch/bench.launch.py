"""The bench node of the real rover: the action server bench/run.

ros2 launch rover_bench bench.launch.py

It sends each run to the command mux of the board, which rover_can_boards boards.launch.py starts
beside the board node; a run of a board with no mux is refused. Simulators have no mux and no Bench.
The node takes its parameter file of rover_configs, written from configs/bench/boards.yaml.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_configs import LaunchFiles


class BenchLaunch:
    """The launch description of the Bench.

    Example:
        ros2 launch rover_bench bench.launch.py respawn:=false
    """

    def description(self):
        """The bench node, started again when it dies unless respawn is false."""
        return LaunchDescription(
            [
                DeclareLaunchArgument(
                    "respawn",
                    default_value="true",
                    choices=["true", "false"],
                    description="restart the node when it dies",
                ),
                Node(
                    package="rover_bench",
                    executable="bench_node",
                    name="bench",
                    parameters=[LaunchFiles().node("bench")],
                    output="screen",
                    respawn=LaunchConfiguration("respawn"),
                    respawn_delay=LaunchFiles.can_launch()["respawn_delay"],
                ),
            ]
        )


def generate_launch_description():
    """Entry point of ros2 launch."""
    return BenchLaunch().description()
