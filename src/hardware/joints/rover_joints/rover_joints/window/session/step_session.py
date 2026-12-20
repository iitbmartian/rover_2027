"""The steps of a calibration window without its screen: one at a time, each ending in a line."""

from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.window.session.number_rows import NumberRows
from rover_joints.window.session.steps import StepBoard

NOT_RUN = "the motor did not run: {why}"


class StepSession:
    """What a sensor or filter session of one wheel shares: the board of steps, the numbers found
    and a step that ends in (ok, the line for the person). A session calls `_step(key, how)`
    where `how` returns a FitResult; FitError, OSError and RuntimeError fail the step.

    Example:
        class Mine(StepSession):
            def zero(self):
                return self._step("zero", lambda: wheel.fit("zero"))
    """

    def __init__(self, steps, wheel, old):
        self._wheel = wheel
        self.board = StepBoard(steps)
        self.rows = NumberRows(old)
        self.found = {}  # step -> FitResult

    def reset(self):
        """Start the steps again, for another wheel."""
        self.board.reset()
        self.rows.clear()
        self.found = {}

    @property
    def waiting(self):
        """In words: what a step waits for, empty while it goes on."""
        return self._wheel.waiting

    def _run(self, motor, duty, seconds, until_end=False):
        """A run of the Bench; RuntimeError says why the motor did not run."""
        ok, why = self._wheel.run(motor, duty, seconds, until_end)
        if not ok:
            raise RuntimeError(NOT_RUN.format(why=why))

    def _step(self, key, how):
        if not self.board.start(key):
            return False, f"{self.board.running} is still running"
        self._wheel.begin()
        try:
            found = how()
        except (FitError, OSError, RuntimeError) as error:
            self.board.finish(key, False, str(error))
            return False, str(error)
        self.found[key] = found
        self.rows.add(found)
        self.board.finish(key, True, found.message)
        return True, found.message
