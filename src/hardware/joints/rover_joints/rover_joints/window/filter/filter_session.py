"""The filter window without its screen: a rest, moving runs, the fit and the saving.

The window calls these from a worker thread and shows what they return. Nothing here knows Qt.
"""

from datetime import datetime

from rover_joints.calibration.filter.filter_fits import SEARCHED, FilterFits, busiest
from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.calibration.fits.wheel_fits import FitResult
from rover_joints.calibration.samples.sample_recorder import SampleRecorder
from rover_joints.wheels.parameters.filter_parameters import NOISE
from rover_joints.window.session.step_session import StepSession
from rover_joints.window.session.steps import FILTER_STEPS


class FilterSession(StepSession):
    """wheel: the RoverWheel (or a stand-in with its methods), runs: the RunSettings, file: the
    CalibrationFile of filter.yaml (per wheel, no motor), save: the Save of the window.

    Example:
        session = FilterSession(wheel, runs, file, save)
        session.rest(); session.moving(); session.fit()   # each returns (ok, the line)
        trace, score = session.replay({"q_rate": 20.0})     # for a slider
        session.save(verified=False)
    """

    def __init__(self, wheel, runs, file, save):
        name = wheel.config.wheel
        super().__init__(FILTER_STEPS, wheel, lambda _: file.values(name))
        self._runs, self._file, self._save = runs, file, save
        config = wheel.config
        self._fits = FilterFits(config.track.steer, config.calibration.steer)
        self.recordings = {"rest": [], "moving": []}
        self._rest = {}  # the r values of the rest

    # -- the steps ---------------------------------------------------------------------
    def rest(self):
        """The wheel stands still: the spread of each sensor is its noise."""
        return self._step("rest", self._at_rest)

    def moving(self):
        """The steering goes end to end and back once at each speed."""
        return self._step("moving", self._moving)

    def fit(self):
        """The q values that keep the moving recording closest to the encoder."""
        return self._step("fit", self._fit)

    def load(self, rest, moving):
        """Take two recordings kept earlier (their CSV files) in place of a rest and a run."""
        ok, line = self._step("rest", lambda: self._loaded(rest, moving))
        if ok:
            self.board.finish("moving", True, "taken from the file")
        return ok, line

    # -- the numbers -------------------------------------------------------------------
    def values(self):
        """What would be saved now: the five values, {} before a rest."""
        return self.rows.values("steer")

    def numbers(self):
        """The five values as the window shows them: those found, else those of the file."""
        known = {**self._file.values(self._wheel.config.wheel), **self.values()}
        return {key: known[key] for key in NOISE}

    def set_values(self, values):
        """Change the numbers, as a slider does."""
        self.rows.add(FitResult("", dict(values)))

    def replay(self, values=None):
        """(ReplayTrace, FilterScore) of the busiest 20 s of the moving recording, the stretch the
        fit searched, with these values (those of the table by default, the file's where it has
        none)."""
        if not self.recordings["moving"]:
            raise FitError("there is no moving recording")
        shown = self.numbers() if values is None else {**self.numbers(), **values}
        return self._fits.replay(busiest(self.recordings["moving"], SEARCHED), shown)

    def summary(self):
        """The line under the numbers: the error and the lag of the values shown."""
        if not self.recordings["moving"]:
            return ""
        _, score = self.replay()
        mean, worst = score.degrees
        return (
            f"angle against the encoder: {mean:.2f} deg on average, {worst:.2f} deg at most, "
            f"{score.lag * 1000:.0f} ms behind"
        )

    # -- saving ------------------------------------------------------------------------
    def save(self, verified):
        """Write the five values of this wheel. Returns the line to show."""
        steps = list(self.found)
        return self._save.write(self._wheel.config.wheel, {None: self.values()}, verified, steps)

    def reset(self):
        super().reset()
        self.recordings, self._rest = {"rest": [], "moving": []}, {}

    # -- inside ------------------------------------------------------------------------
    def _keep(self, kind, samples):
        name = f"{datetime.now():%Y%m%d-%H%M%S}_{self._wheel.config.wheel}_filter_{kind}"
        recorder = SampleRecorder(self._runs.folder, name)
        for sample in samples:
            recorder.add(sample)
        return recorder.close()[0]

    def _taken(self, kind, samples, kept=True):
        self.recordings[kind] = list(samples)
        return self._keep(kind, samples) if kept else None

    def _at_rest(self):
        samples = self._wheel.watch(self._runs.filter.rest_seconds)
        self._rest = self._fits.rest(samples)
        path = self._taken("rest", samples)
        return FitResult(f"{len(samples)} samples at rest, kept in {path}", self._rest)

    def _loaded(self, rest, moving):
        samples, run = SampleRecorder.read(rest), SampleRecorder.read(moving)
        self._rest = self._fits.rest(samples)
        self._taken("rest", samples, kept=False)
        self._taken("moving", run, kept=False)
        return FitResult(f"loaded {len(samples)} and {len(run)} samples", self._rest)

    def _moving(self):
        run = self._runs.filter
        self._wheel.mark("steer")
        try:
            for share in run.speeds:
                duty = run.duty * share
                self._run("steer", duty, self._runs.sweep.pass_seconds, until_end=True)
                self._run("steer", -duty, self._runs.sweep.pass_seconds, until_end=True)
        finally:
            self._wheel.stop()
        samples = self._wheel.recording("steer")
        path = self._taken("moving", samples)
        return FitResult(f"{len(samples)} samples moving, kept in {path}")

    def _fit(self):
        if not self._rest:
            raise FitError("do the rest first")
        if not self.recordings["moving"]:
            raise FitError("do the moving runs first")
        return self._fits.fit(self._rest, self.recordings["moving"])
