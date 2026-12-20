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
        session.zero()                    # each returns (ok, the line for the person)
        session.signs(); session.sweep()
        session.start_turns(); session.finish_turns()
        session.save("fl", verified=False)
    """

    def __init__(self, wheel, runs, file, save):
        super().__init__(SENSOR_STEPS, wheel, lambda motor: file.values(wheel.config.wheel, motor))
        self._runs, self._file, self._save = runs, file, save

    # -- the steps ---------------------------------------------------------------------
    def zero(self):
        """The magnet at rest is the zero."""
        return self._step("zero", lambda: self._wheel.fit("zero"))

    def signs(self):
        """A short run of each motor each way, then the signs."""
        return self._step("signs", self._signs)

    def sweep(self):
        """The steering from end to end and back, the drive still."""
        return self._step("sweep", self._sweep)

    def start_turns(self):
        """Begin counting the turns made by hand."""
        self._wheel.mark("drive")
        return True, "counting: turn the wheel by hand"

    def finish_turns(self):
        """The turns are made: the counts per turn of the drive."""
        turns = float(self._runs.drive.turns)
        return self._step("turns", lambda: self._wheel.fit("turns", "drive", turns))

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
        signs = self._runs.signs
        for motor in ("steer", "drive"):
            self._run(motor, signs.duty, signs.seconds)
            self._run(
                motor, -signs.duty, signs.seconds
            )  # back, so the wheel stays about where it was
        return self._wheel.fit("signs")

    def _sweep(self):
        sweep = self._runs.sweep
        self._wheel.mark("steer", "drive")
        try:
            for _ in range(sweep.passes):
                self._run("steer", sweep.duty, sweep.pass_seconds, until_end=True)
                self._run("steer", -sweep.duty, sweep.pass_seconds, until_end=True)
        finally:
            self._wheel.stop()
        return self._wheel.fit("sweep")
