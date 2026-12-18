"""rover build: colcon build."""

from ..base import Command


class BuildCommand(Command):
    name = "build"
    group = "Workspace"
    usage = "build [package ...]"
    description = "build all, or the packages and what they need"
    summary = "build all, or some packages"
    see_also = ("test", "check")
    form_examples = {usage: ("rover build", "rover build rover_drive_kinematics")}

    def arguments(self, parser):
        parser.add_argument(
            "packages", nargs="*", help="build these and what they need; none: everything"
        )

    def run(self, args) -> int:
        settings = self._context.settings.build
        command = ["colcon", "build", *settings.options]
        if args.packages:
            command += ["--packages-up-to", *args.packages, settings.test_runner]
        return self._context.ros.run([*command, *args.extra], timed=True)
