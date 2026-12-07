"""rover can: the CAN bus or single boards."""

from ..base import Command


class CanCommand(Command):
    name = "can"
    help = "start, stop, restart or status of the CAN bus"

    def arguments(self, parser):
        parser.add_argument("action", choices=self._context.settings.can.actions)
        parser.add_argument("boards", nargs="*", help="none: the whole stack")

    def run(self, args) -> int:
        settings = self._context.settings.can
        command = ["ros2", "run", settings.package, settings.executable]
        return self._context.ros.run([*command, args.action, *args.boards])
