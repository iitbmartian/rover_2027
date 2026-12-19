"""rover sim: start the simulator."""

import sys

from ..base import Command


class SimCommand(Command):
    name = "sim"
    group = "Robot"
    usage = "sim [world] [--headless] [--autonomy]"
    description = "start the simulator"
    see_also = ("up", "launch")
    form_examples = {usage: ("rover sim", "rover sim marsyard --headless")}

    def arguments(self, parser):
        parser.add_argument("world", nargs="?", default=self._context.settings.sim.default_world)
        parser.add_argument("--headless", action="store_true")
        parser.add_argument(
            "--autonomy", action="store_true", help="also estimation, SLAM and navigation"
        )

    def run(self, args) -> int:
        settings, ros = self._context.settings.sim, self._context.ros
        if not ros.built and not self._context.shell.dry_run:
            sys.exit("build first: rover build")
        world = args.world if args.world.endswith(".sdf") else f"{args.world}.sdf"
        windows = "false" if args.headless else "true"
        file = settings.autonomy_launch if args.autonomy else settings.launch
        names = settings.autonomy_window_arguments if args.autonomy else settings.window_arguments
        command = ["ros2", "launch", settings.package, file, f"world:={world}", f"gui:={windows}"]
        return ros.run([*command, *(f"{n}:={windows}" for n in names), *args.extra], timed=True)
