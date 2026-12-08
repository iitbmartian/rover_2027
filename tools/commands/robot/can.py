"""rover can: every CAN bus, one bus or single boards."""

from ..base import Command
from .can_buses import CanBuses


class CanCommand(Command):
    name = "can"
    group = "Robot"
    usage = "can start|stop|restart|status [board ...] [--bus <bus>]"
    description = "every CAN bus, one bus or single boards"
    trailing = "boards"

    def arguments(self, parser):
        parser.add_argument("action", choices=self._context.settings.can.actions)
        parser.add_argument("boards", nargs="*", help="none: the whole stack")
        parser.add_argument("--bus", help="a bus of configs/can/buses.yaml; none: every bus")

    def run(self, args) -> int:
        settings = self._context.settings.can
        buses = CanBuses(
            self._context.repo / settings.configs, self._context.repo / settings.topics
        )
        boards = [name for word in args.boards for name in word.split(",") if name]
        command = ["ros2", "run", settings.package, settings.executable, args.action]
        failed = {}
        for request in buses.requests(boards, args.bus):
            print(f"{request.bus}:", flush=True)
            words = [*command, *request.boards, "--service", request.service]
            # unchecked: a bus that fails must leave the others to be reached
            code = self._context.ros.run(words, check=False)
            if code:
                failed[request.bus] = code
        if failed:
            print(f"rover can {args.action} failed on: {', '.join(failed)}", flush=True)
        return next(iter(failed.values()), 0)
