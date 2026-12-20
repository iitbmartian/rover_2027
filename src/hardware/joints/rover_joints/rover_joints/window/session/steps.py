"""The steps of a calibration window and where each one stands."""

from dataclasses import dataclass

TODO, RUNNING, DONE, FAILED = "todo", "running", "done", "failed"


@dataclass(frozen=True)
class Step:
    """One step: what the person reads before it, and whether the window turns a motor."""

    key: str
    title: str
    text: str
    moves_motor: bool


class StepBoard:
    """The state of each step, with the line that came out of it.

    Example:
        board = StepBoard(SENSOR_STEPS)
        board.start("zero")
        board.finish("zero", True, "zero 811")
        board.state("zero")  # "done"
    """

    def __init__(self, steps):
        self.steps = tuple(steps)
        self._state = {step.key: TODO for step in self.steps}
        self._line = dict.fromkeys(self._state, "")

    def state(self, key):
        return self._state[key]

    def line(self, key):
        return self._line[key]

    def start(self, key):
        """False when another step is running: one at a time."""
        if RUNNING in self._state.values():
            return False
        self._state[key], self._line[key] = RUNNING, ""
        return True

    def finish(self, key, ok, line):
        self._state[key], self._line[key] = (DONE if ok else FAILED), line

    def reset(self):
        """Every step to do again, for another wheel."""
        for key in self._state:
            self._state[key], self._line[key] = TODO, ""

    @property
    def running(self):
        return next((k for k, s in self._state.items() if s == RUNNING), "")

    @property
    def finished(self):
        return all(state == DONE for state in self._state.values())


SENSOR_STEPS = (
    Step("zero", "1  Zero", "Point the wheel straight ahead, then press Take.", False),
    Step(
        "signs",
        "2  Signs",
        "The wheels must be off the ground. The window turns the steering and the drive a little "
        "each way.",
        True,
    ),
    Step(
        "sweep",
        "3  Steering sweep",
        "The wheels must be off the ground. The steering turns from end to end and back, "
        "with the drive still. It gives the magnet's error, the play, the gear coupling and "
        "the rate sensor's scale.",
        True,
    ),
    Step(
        "turns",
        "4  Drive counts per turn",
        "Mark the wheel. Press Start, turn it by hand for the turns shown, then press Done.",
        False,
    ),
)

FILTER_STEPS = (
    Step("rest", "1  At rest", "Keep the wheel still. It is read for a few seconds.", False),
    Step(
        "moving",
        "2  Moving",
        "The wheels must be off the ground. The steering moves back and forth at a few speeds.",
        True,
    ),
    Step(
        "fit",
        "3  Fit",
        "The recording is played through the filter with many values. No motor moves.",
        False,
    ),
)
