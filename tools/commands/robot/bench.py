"""rover bench: one board by hand through the bench node, on the rover computer."""

import math
import re
import sys
from dataclasses import dataclass

import yaml

from ..base import Command

RUN_TYPE, STOP_ALL_TYPE = "rover_msgs/action/BenchRun", "std_srvs/srv/Trigger"
BOARD = re.compile(r"[a-z][a-z0-9_]{0,20}")
NOT_SENT = ".nan"  # YAML for NaN: a field of another class of board


@dataclass(frozen=True)
class BenchWords:
    """The goal of bench/run from the words of the command line; ValueError says what is wrong.

    Example:
        BenchWords.goal("br", ["0.2", "0.0", "2"], None)
        # "{board: br, motor1_duty: 0.2, motor2_duty: 0.0, input_velocity: .nan, seconds: 2.0}"
    """

    @classmethod
    def goal(cls, board, numbers, velocity) -> str:
        if not BOARD.fullmatch(board):
            raise ValueError(f"no board {board}")
        if velocity is not None:
            if len(numbers) != 1:
                raise ValueError("an ODrive axis takes --velocity <turn/s> and the seconds")
            duties, speed = (NOT_SENT, NOT_SENT), cls._number(velocity)
        else:
            if len(numbers) != 3:
                raise ValueError("an STM32 board takes two duties and the seconds")
            duties, speed = tuple(cls._number(n) for n in numbers[:2]), NOT_SENT
        seconds = cls._number(numbers[-1])
        return (
            f"{{board: {board}, motor1_duty: {duties[0]}, motor2_duty: {duties[1]}, "
            f"input_velocity: {speed}, seconds: {seconds}}}"
        )

    @staticmethod
    def _number(word) -> float:
        try:
            value = float(word)
        except ValueError:
            value = math.nan
        if not math.isfinite(value):
            raise ValueError(f"'{word}' is not a number")
        return value


class BenchCommand(Command):
    """Sends one goal of bench/run and shows its feedback; Ctrl+C cancels it, which stops the
    board. The bench node checks the limits of configs/bench/boards.yaml. Real rover only.

    Example: rover bench br 0.2 0 2; rover bench elbow --velocity 0.3 1; rover bench stop
    """

    name = "bench"
    group = "Robot"
    usage = "bench <board> <motor1> <motor2> <seconds>"
    description = "run one board by hand for a time, through the bench node"
    trailing = "numbers"
    see_also = ("stack",)
    summaries = {
        usage: "run an STM32 board's two motors, duty -1..1",
        "bench <board> --velocity <v> <seconds>": "run an ODrive axis, turn/s",
        "bench stop": "stop every board",
    }

    @property
    def forms(self) -> tuple:
        return (
            (self.usage, self.description),
            ("bench <board> --velocity <v> <seconds>", "run an ODrive axis, in turn/s"),
            ("bench stop", "stop every board the bench runs"),
        )

    def arguments(self, parser):
        parser.add_argument("board", help="a board of configs/bench/boards.yaml, or stop")
        parser.add_argument("numbers", nargs="*", help="motor1 motor2 seconds, or the seconds")
        parser.add_argument("--velocity", help="the turn/s of an ODrive axis")

    def run(self, args) -> int:
        if args.board == "stop":
            if args.numbers or args.velocity is not None:
                sys.exit("rover bench: stop takes nothing")
            service = self._name("stop_all_service")
            return self._context.ros.run(["ros2", "service", "call", service, STOP_ALL_TYPE])
        try:
            goal = BenchWords.goal(args.board, args.numbers, args.velocity)
        except ValueError as error:
            sys.exit(f"rover bench: {error}")
        action = [self._name("run_action"), RUN_TYPE]
        return self._context.ros.run(["ros2", "action", "send_goal", "--feedback", *action, goal])

    def _name(self, key) -> str:
        """The name `key` of the bench node, from the node block of configs/bench/boards.yaml."""
        path = self._context.repo / "configs" / "bench" / "boards.yaml"
        return yaml.safe_load(path.read_text(encoding="utf-8"))["node"][key]
