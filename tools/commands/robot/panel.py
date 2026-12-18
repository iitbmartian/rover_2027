"""rover panel: the whole rover in one full-screen terminal panel."""

import os
from pathlib import Path

from app.output import make_output

from ..base import Command

SIMULATORS = ("gazebo", "unity")


class PanelCommand(Command):
    """Opens the panel: processes, wheels, command, battery and events on one screen.

    It needs the Textual environment that `rover setup` makes. `rover` alone opens it too.

    Example: rover panel; rover panel --sim gazebo; rover panel --demo
    """

    name = "panel"
    group = "Robot"
    usage = "panel [--sim gazebo|unity] [--computer <name>] [--demo]"
    description = "the rover in one terminal screen: processes, wheels, battery, brake, driving"
    summary = "the rover in one terminal screen"
    see_also = ("up", "status", "setup")
    form_examples = {usage: ("rover panel", "rover panel --sim gazebo", "rover panel --demo")}

    def arguments(self, parser):
        parser.add_argument(
            "--sim",
            nargs="?",
            const="gazebo",
            choices=SIMULATORS,
            default="",
            help="a simulator instead of the rover; gazebo when none is named",
        )
        parser.add_argument("--computer", default="", help="the name of this computer")
        parser.add_argument("--demo", action="store_true", help="moving sample data, no rover")

    def python(self) -> Path:
        """The interpreter of the panel's environment."""
        return Path(os.path.expanduser(self._context.settings.panel.venv)) / "bin" / "python"

    def installed(self) -> bool:
        """True when the environment exists and holds Textual."""
        site = self.python().parent.parent / "lib"
        return self.python().is_file() and any(site.glob("python3*/site-packages/textual"))

    def run(self, args) -> int:
        context = self._context
        if not context.shell.dry_run and not self.installed():
            make_output().error(
                "the panel's environment is missing or has no Textual",
                [f"looked in {self.python().parent.parent}"],
                fix="rover setup",
            )
            return 1
        tools = context.repo / "tools"
        # no PYTHONPATH here: it would hide the ROS paths that the sourced setup gives. `-m panel`
        # from tools finds the package, and the panel adds tools/pi itself.
        words = [self.python(), "-m", "panel"]
        words += ["--demo"] if args.demo else []
        words += ["--sim", args.sim] if args.sim else []
        words += ["--computer", args.computer] if args.computer else []
        return context.ros.run(words, check=False, cwd=tools)
