"""A Python node with a launch file and a contract.yaml."""

from .base import write
from .library import LibraryTemplate
from .node_tests import NodeTests


class NodeTemplate(LibraryTemplate):
    summary = "a node, a launch file and a contract.yaml"
    # only what the template imports or launches: rclpy and NodeProcess.run, and launch for its launch file
    depends = ("rclpy", "rover_node_kit")
    exec_depends = ("launch", "launch_ros")

    def files(self):
        super().files()
        name, folder = self._spec.name, self._spec.folder
        cls = "".join(part.title() for part in name.split("_")) + "Node"
        write(
            folder / "contract.yaml",
            f"""
package: {name}
status: active
subscribes: []
publishes: []
""",
        )
        write(
            folder / name / "node.py",
            f'''
"""Thin ROS wrapper around logic.py."""

from rclpy.node import Node
from rover_node_kit.node.runner import NodeProcess

from {name}.logic import scale


class {cls}(Node):
    def __init__(self):
        super().__init__("{name}")
        self.declare_parameter("gain", 1.0)
        self.get_logger().info(f"started, scale(2)={{scale(2.0, self.get_parameter('gain').value)}}")


def main():
    NodeProcess.run({cls})  # stops cleanly on SIGINT and SIGTERM
''',
        )
        write(
            folder / "launch" / f"{name}.launch.py",
            f"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(package="{name}", executable="{name}")])
""",
        )
        NodeTests(self._spec, cls).write()

    def _data(self) -> tuple:
        name = self._spec.name
        launch = f'        ("share/" + package_name + "/launch", ["launch/{name}.launch.py"]),\n'
        entry = f'    entry_points={{"console_scripts": ["{name} = {name}.node:main"]}},\n'
        return '"package.xml", "contract.yaml"', launch, entry
