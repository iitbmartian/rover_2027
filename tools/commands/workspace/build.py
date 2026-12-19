"""rover build: colcon build, then the checkout in the shell's startup file."""

import os

from shell.startup_file import StartupFile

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
        code = self._context.ros.run([*command, *args.extra], timed=True)
        if code == 0 and not os.environ.get("CI"):
            self._source_in_new_shells()
        return code

    def _source_in_new_shells(self):
        """Add the checkout's setup script to ~/.bashrc or ~/.zshrc once, so a new shell finds
        its packages. A program cannot source it into the shell that started it."""
        startup = StartupFile.of_user()
        script = self._context.repo / "install" / f"setup.{startup.kind}"
        if startup.mentions(script):
            return
        if not self._context.shell.dry_run:
            startup.add(f"source {script}  # added by rover build")
        print(f"\nAdded to {startup.path}: source {script}")
        print(f"In this terminal run: source {script}")
