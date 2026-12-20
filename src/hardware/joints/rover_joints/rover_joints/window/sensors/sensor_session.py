"""The sensor window without its screen: the steps of one wheel, in order, with what each found.

The window calls these from a worker thread and shows what they return. Nothing here knows Qt.
"""

from rover_joints.window.session.step_session import StepSession
from rover_joints.window.session.steps import DONE, SENSOR_STEPS


class SensorSession(StepSession):
    """wheel: the RoverWheel (or a stand-in with its methods), runs: the RunSettings, file: the
    CalibrationFile of sensors.yaml, save: the Save of the window.

    Example:
        session = SensorSession(wheel, runs, file, save)
        session.turn(1, "small")          # until the wheel is straight
        session.zero()                    # each returns (ok, the line for the person)
        session.signs(); session.sweep()
        session.save("fl", verified=False)
    """

    def __init__(self, wheel, runs, file, save):
        super().__init__(SENSOR_STEPS, wheel, lambda motor: file.values(wheel.config.wheel, motor))
        self._runs, self._file, self._save = runs, file, save
        # of each step, 0 to 1; the window changes it, and it counts from the next run
        self.duty = {"zero": runs.turn.duty, "signs": runs.signs.duty, "sweep": runs.sweep.duty}

    # -- the steps ---------------------------------------------------------------------
    def turn(self, way, size):
        """Turn the steering a little with its motor, to bring the wheel to straight ahead: way is 1
        or -1, size "small" or "large". It finds no value and leaves the steps as they are."""
        if self.board.running:
            return False, f"{self.board.running} is still running"
        turn, duty = self._runs.turn, self.duty["zero"]
        seconds = {"small": turn.small_seconds, "large": turn.large_seconds}[size]
        self._wheel.begin()
        try:
            self._run("steer", way * duty, seconds)
        except RuntimeError as error:
            return False, str(error)
        return True, (
            f"turned {seconds:g} s at duty {duty:g}: "
            "press Take when the wheel points straight ahead"
        )

    def turn_times(self):
        """In words: how long a press of each turn button runs the motor."""
        turn = self._runs.turn
        return f"< > run {turn.small_seconds:g} s, << >> run {turn.large_seconds:g} s"

    def zero(self):
        """The magnet at rest is the zero."""
        return self._step("zero", lambda: self._wheel.fit("zero"))

    def signs(self):
        """A short run of each motor each way, then the signs."""
        return self._step("signs", self._signs)

    def sweep(self):
        """The steering from end to end and back, the drive still."""
        return self._step("sweep", self._sweep)

    def zero_status(self):
        """In words: whether the steering zero of this wheel was verified, and when it was taken."""
        found = self._file.values(self._wheel.config.wheel, "steer")
        if self.board.state("zero") == DONE:
            return "Zero taken now: save it, and tick verified once the wheel was seen straight."
        if found.get("status") == "verified":
            taken = found.get("date") or "on an unknown date"
            return f"The steering zero is verified (taken {taken})."
        return (
            "The steering zero is NOT verified: take it first. With a wrong zero a wheel far from "
            "straight cannot be told from a straight one."
        )

    # -- saving ------------------------------------------------------------------------
    def save(self, verified):
        """Write what was found for this wheel. Returns the line to show."""
        values = {motor: self.rows.values(motor) for motor in ("steer", "drive")}
        steps = [key for key in self.found]
        return self._save.write(self._wheel.config.wheel, values, verified, steps)

    # -- inside ------------------------------------------------------------------------
    def _signs(self):
        seconds, duty = self._runs.signs.seconds, self.duty["signs"]
        for motor in ("steer", "drive"):
            self._run(motor, duty, seconds)
            self._run(motor, -duty, seconds)  # back, so the wheel stays about where it was
        return self._wheel.fit("signs")

    def _sweep(self):
        sweep, duty = self._runs.sweep, self.duty["sweep"]
        self._wheel.mark("steer", "drive")
        try:
            for _ in range(sweep.passes):
                self._run("steer", duty, sweep.pass_seconds, until_end=True)
                self._run("steer", -duty, sweep.pass_seconds, until_end=True)
        finally:
            self._wheel.stop()
        return self._wheel.fit("sweep")
