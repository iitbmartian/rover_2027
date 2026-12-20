"""rover stack: the whole rover stack on the rover computer, and the joystick on another."""

from ..base import Command


class StackCommand(Command):
    """Runs tools/pi/rover.sh of this checkout, or the joystick of an operator computer.

    Example: rover stack start input=none; rover stack start boards; rover stack joy
    """

    name = "stack"
    group = "Robot"
    usage = "stack start|stop|status|watch|record|unrecord|log|joy [name]"
    description = "the whole rover stack, its recording, or the joystick of another computer"
    trailing = "words"
    summary = "the whole rover stack, its recording, or the joystick"

    def arguments(self, parser):
        parser.add_argument("action", choices=[*self._context.settings.stack.actions, "joy"])
        parser.add_argument(
            "words", nargs="*", help="record: the name; start: full|boards|loops, input=none|joy"
        )

    def run(self, args) -> int:
        if args.action == "joy":
            return self._joy(args.extra)
        settings, context = self._context.settings.stack, self._context
        given = dict(w.split("=", 1) for w in args.words if "=" in w)
        names = [w for w in args.words if "=" not in w]
        environment = [f"REPO={context.repo}", *(f"{k.upper()}={v}" for k, v in given.items())]
        script = context.repo / settings.script
        return context.ros.run(["env", *environment, "bash", script, args.action, *names])

    def _joy(self, extra) -> int:
        """The joystick node and its mapping, on wall time, with the settings of the real rover.
        The brake stays on the rover computer, where rover.sh started it."""
        settings, repo = self._context.settings.stack, self._context.repo
        files = ",".join(str(repo / f) for f in settings.joy_files)
        command = ["ros2", "launch", settings.joy_package, settings.joy_launch, "input:=joy"]
        return self._context.ros.run([*command, f"params:={files}", "brake:=false", *extra])
