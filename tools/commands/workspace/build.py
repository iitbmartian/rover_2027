"""rover build: colcon build."""

from ..base import Command


class BuildCommand(Command):
    name = "build"
    group = "Workspace"
    usage = "build [package ...]"
    description = "build all, or the packages and what they need"

    def arguments(self, parser):
        parser.add_argument("packages", nargs="*")

    def run(self, args) -> int:
        settings = self._context.settings.build
        command = ["colcon", "build", *settings.options]
        if args.packages:
            command += ["--packages-up-to", *args.packages, settings.test_runner]
        return self._context.ros.run([*command, *args.extra])
