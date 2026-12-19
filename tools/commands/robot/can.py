"""rover can: every CAN bus, one bus or single boards."""

from ..base import Command
from .can_buses import CanBuses


class CanCommand(Command):
    name = "can"
    group = "Robot"
    usage = "can start|stop|restart|status [board ...] [--bus <bus>]"
    description = "every CAN bus, one bus or single boards"
    trailing = "boards"
    see_also = ("up", "status")
    summaries = {
        usage: "start, stop or ask the CAN managers",
        "can doctor": "the CAN checklist, each with a fix",
    }
    form_examples = {
        usage: ("rover can status", "rover can status wrist --bus arm"),
        "can doctor": ("rover can doctor",),
    }

    @property
    def forms(self) -> tuple:
        return (
            (self.usage, self.description),
            ("can doctor", "checklist of the CAN system: PASS, WARN or FAIL, each with a fix"),
        )

    def arguments(self, parser):
        parser.add_argument("action", choices=self._context.settings.can.actions)
        parser.add_argument("boards", nargs="*", help="none: the whole stack")
        parser.add_argument("--bus", help="a bus of configs/can/buses.yaml; none: every bus")

    def run(self, args) -> int:
        settings = self._context.settings.can
        if args.action == "doctor":
            return self._context.ros.run(
                ["ros2", "run", settings.package, settings.doctor], check=False
            )
        buses = CanBuses(
            self._context.repo / settings.configs, self._context.repo / settings.topics
        )
        boards = [name for word in args.boards for name in word.split(",") if name]
        command = ["ros2", "run", settings.package, settings.executable, args.action]
        if (
            args.action == "status"
            and not boards
            and not args.bus
            and self._supervisor(command, buses.supervisor_service())
        ):
            return 0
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

    def _supervisor(self, command, service) -> bool:
        """The status of every bus from can_supervisor; False when it does not answer, so the
        managers are asked one by one."""
        code = self._context.ros.run([*command, "--service", service], check=False)
        if code:
            print("can_supervisor does not answer, asking the managers:", flush=True)
        return code == 0
