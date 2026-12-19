"""rover ros2: any ros2 command."""

from pathlib import Path

from ..base import Command


class Ros2Command(Command):
    """Runs ros2 where you stand, so relative paths in the words work.

    Example: rover ros2 topic echo /odom
    """

    name = "ros2"
    group = "ROS 2"
    usage = "ros2 <anything>"
    description = "any ros2 command, with ROS and the workspace sourced"
    passthrough = True
    summary = "any ros2 command, ROS sourced"

    def run(self, args) -> int:
        return self.ros2(args.words)

    def ros2(self, words, timed=False) -> int:
        return self._context.ros.run(["ros2", *words], check=False, cwd=Path.cwd(), timed=timed)
