"""rover launch: a launch file by its short name."""

import sys

from .passthrough import Ros2Command


class LaunchCommand(Ros2Command):
    """Example: rover launch sim gui:=false"""

    name = "launch"
    group = "ROS 2"
    usage = "launch <name> [argument:=value ...]"
    description = "a launch file by its short name"
    summary = description  # not the summary of `rover ros2`

    def run(self, args) -> int:
        targets = self._context.settings.launch.targets
        if not args.words or args.words[0] not in targets:
            sys.exit(f"usage: rover launch <name>, names: {', '.join(targets)}")
        return self.ros2(["launch", *targets[args.words[0]], *args.words[1:]], timed=True)

    @property
    def completions(self) -> list:
        return list(self._context.settings.launch.targets)
