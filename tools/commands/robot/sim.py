"""rover sim: start the simulator."""

import sys

from ..base import Command


class SimCommand(Command):
    name = "sim"
    group = "Robot"
    usage = "sim [world] [--headless]"
    description = "start the simulator"
    see_also = ("up", "launch")
    form_examples = {usage: ("rover sim", "rover sim marsyard --headless")}

    def arguments(self, parser):
        parser.add_argument("world", nargs="?", default=self._context.settings.sim.default_world)
        parser.add_argument("--headless", action="store_true")

    def run(self, args) -> int:
        settings, ros = self._context.settings.sim, self._context.ros
        if not ros.built and not self._context.shell.dry_run:
            sys.exit("build first: rover build")
        world = args.world if args.world.endswith(".sdf") else f"{args.world}.sdf"
        windows = "false" if args.headless else "true"
        command = ["ros2", "launch", settings.package, settings.launch, "sim:=gazebo"]
        return ros.run([*command, f"world:={world}", f"gui:={windows}", *args.extra], timed=True)
