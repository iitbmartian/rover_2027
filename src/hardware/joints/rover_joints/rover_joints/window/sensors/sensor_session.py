"""The sensor window without its screen: the steps of one wheel, in order, with what each found.

The window calls these from a worker thread and shows what they return. Nothing here knows Qt.
"""

from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.window.number_rows import NumberRows
from rover_joints.window.steps import SENSOR_STEPS, StepBoard

NOT_RUN = "the motor did not run: {why}"


class SensorSession:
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
        self._wheel, self._runs, self._file, self._save = wheel, runs, file, save
        self.board = StepBoard(SENSOR_STEPS)
        self.rows = NumberRows(lambda motor: file.values(wheel.config.wheel, motor))
        self.found = {}  # step -> FitResult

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

    # -- saving ------------------------------------------------------------------------
    def save(self, verified):
        """Write what was found for this wheel. Returns the line to show."""
        values = {motor: self.rows.values(motor) for motor in ("steer", "drive")}
        steps = [key for key in self.found]
        return self._save.write(self._wheel.config.wheel, values, verified, steps)

    def reset(self):
        """Start the steps again, for another wheel."""
        self.board.reset()
        self.rows.clear()
        self.found = {}

    # -- inside ------------------------------------------------------------------------
    def _step(self, key, how):
        if not self.board.start(key):
            return False, f"{self.board.running} is still running"
        try:
            found = how()
        except (FitError, OSError, RuntimeError) as error:
            self.board.finish(key, False, str(error))
            return False, str(error)
        self.found[key] = found
        self.rows.add(found)
        self.board.finish(key, True, found.message)
        return True, found.message

    def _run(self, motor, duty, seconds, until_end=False):
        ok, why = self._wheel.run(motor, duty, seconds, until_end)
        if not ok:
            raise RuntimeError(NOT_RUN.format(why=why))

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
