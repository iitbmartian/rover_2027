"""rover up: the dashboard that starts, stops and tests the rover from a laptop."""

from ..base import Command


class UpCommand(Command):
    """Opens the dashboard on its Launch screen: full stack, bench, stop, brake and recording.

    Example: rover up pi@192.168.1.5; then only: rover up. Once per Pi: rover up --setup
    Simulated: rover up --sim, rover up --sim gazebo --world marsyard --autonomy,
    rover up --sim unity
    """

    name = "up"
    group = "Robot"
    usage = "up [user@pi] [--setup] [--sim [gazebo|unity]]"
    description = "the whole rover from the laptop: dashboard, the Pi's stack, joystick and bench"
    PROCESSES = "up <process ...> [name=value] [--sim gazebo|unity] [--here]"
    passthrough = True
    see_also = ("down", "status", "logs")
    summaries = {
        usage: "the dashboard: the Pi's stack, joystick and bench",
        PROCESSES: "start processes and what they need",
    }
    form_examples = {
        usage: ("rover up pi@192.168.1.5", "rover up --setup"),
        PROCESSES: ("rover up drive", "rover up drive --sim gazebo"),
    }

    def documented(self, parser):
        from .processes import ProcessArguments

        parser.add_argument("processes", nargs="*", help="processes, and name=value for the launch")
        ProcessArguments.add(parser)

    @property
    def forms(self) -> tuple:
        return (
            (self.usage, self.description),
            (
                self.PROCESSES,
                "start processes, only where nodes are missing, on their computers",
            ),
        )

    def run(self, args) -> int:
        from .processes import UpProcesses

        if UpProcesses.wanted(args.words):
            return UpProcesses(self._context).run(args.words)
        script = self._context.repo / self._context.settings.up.script
        return self._context.ros.run(["python3", script, *args.words])
