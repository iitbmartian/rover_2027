"""rover bag: record and play bags."""

import sys
import time

from .passthrough import Ros2Command


class BagCommand(Ros2Command):
    """Records into the bag folder unless -o names another place.

    Example: rover bag record /odom /cmd_vel
    """

    name = "bag"
    group = "ROS 2"
    usage = "bag record [topic ...] | bag play <bag> [options]"
    description = "record and play bags"
    see_also = ("topics", "nodes")
    summaries = {
        "bag record [topic ...]": "record into bags/",
        "bag play <bag> [options]": "play a bag",
    }
    form_examples = {
        "bag record [topic ...]": ("rover bag record /odom /cmd_vel",),
        "bag play <bag> [options]": ("rover bag play bags/20261217-101500",),
    }

    @property
    def forms(self) -> tuple:
        return (
            ("bag record [topic ...]", "record into bags/, every topic when none is named"),
            ("bag play <bag> [options]", "play a bag"),
        )

    def run(self, args) -> int:
        action, words = (args.words[0] if args.words else None), args.words[1:]
        if action == "record":
            return self.ros2(["bag", "record", *self._record(words)])
        if action == "play":
            options = self._context.settings.bag.play_options
            return self.ros2(["bag", "play", *options, *words])
        sys.exit(f"usage: rover {self.usage}")

    def _record(self, words):
        settings = self._context.settings.bag
        command = list(settings.record_options)
        if not {"-o", "--output"} & set(words):
            folder = self._context.repo / settings.folder
            if not self._context.shell.dry_run:
                folder.mkdir(exist_ok=True)
            command += ["--output", folder / time.strftime("%Y%m%d-%H%M%S")]
        return [*command, *(words or settings.record_all)]
