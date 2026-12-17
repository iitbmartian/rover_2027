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
    LEVELS = "up <level ...> [name=value] [--sim gazebo|unity] [--here]"
    passthrough = True
    see_also = ("down", "status", "logs")
    summaries = {
        usage: "the dashboard: the Pi's stack, joystick and bench",
        LEVELS: "start levels and what they need",
    }
    form_examples = {
        usage: ("rover up pi@192.168.1.5", "rover up --setup"),
        LEVELS: ("rover up drive", "rover up drive --sim gazebo"),
    }

    def documented(self, parser):
        from .levels import LevelArguments

        parser.add_argument("levels", nargs="*", help="levels, and name=value for their launch")
        LevelArguments.add(parser)

    @property
    def forms(self) -> tuple:
        return (
            (self.usage, self.description),
            (self.LEVELS, "start levels, each only where nodes are missing, on their computers"),
        )

    def run(self, args) -> int:
        from .levels import UpLevels

        if UpLevels.wanted(args.words):
            return UpLevels(self._context).run(args.words)
        script = self._context.repo / self._context.settings.up.script
        return self._context.ros.run(["python3", script, *args.words])
