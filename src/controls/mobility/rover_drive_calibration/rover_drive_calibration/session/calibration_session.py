"""The dialogue of `rover calibrate wheel`: one value of one motor, fitted and written to the
calibration file after a yes."""

from dataclasses import dataclass

from rover_drive_calibration.fits.harmonic_report import HarmonicReport
from rover_drive_calibration.runs.harmonic_settings import HarmonicSettings
from rover_drive_calibration.runs.run_settings import RunSettings

# what the person does before a step is fitted
PREPARE = {
    "zero": "Point the {wheel} wheel straight ahead and keep it still.",
    "current": "Keep the {wheel} {motor} motor at rest.",
    "turns": "Mark the {wheel} {motor} output. Press Enter, then turn it {turns} turns by hand.",
    "offset": "Press Enter, then turn the {wheel} steering by hand, as far as it goes one way.",
}


@dataclass(frozen=True)
class Request:
    """What the person asked for."""

    wheel: str
    motor: str  # steer or drive
    step: str  # zero, current, sign, turns, offset, backlash or harmonics
    runs: RunSettings  # steps sign and backlash: how the motor is turned
    turns: float = 0.0
    dry_run: bool = False
    harmonics: HarmonicSettings | None = None  # step harmonics: how the steering is turned


class CalibrationSession:
    """rover is the RoverWheel of the request's wheel. ask returns the answer to a question, say
    shows a line, date goes into the file. report(path) gives the HarmonicReport of a path.

    Example:
        session = CalibrationSession(wheel, CalibrationFile(path), input, print, "2027-01-02")
        session.do(request)
    """

    def __init__(self, rover, file, ask, say, date, report=HarmonicReport):
        self._rover, self._file = rover, file
        self._ask, self._say = ask, say
        self._date = date
        self._report = report

    def do(self, request):
        """One step. Returns the exit code."""
        ready, why = self._prepare(request)
        if ready:
            ready, why, values = self._rover.calibrate(request.motor, request.step, request.turns)
        if not ready:
            self._say(f"not calibrated: {why}")
            return 1
        if request.step == "harmonics":
            self._show(why)
        self._offer(request, values)
        return 0

    def _yes(self, question):
        return self._ask(f"{question} [y/N] ").strip().lower() in ("y", "yes")

    def _prepare(self, request):
        """Bring the motor to the state the step reads. (False, why) when that did not happen."""
        if request.step == "sign":
            return self._run(request)
        if request.step == "backlash":
            duty, times = request.runs.duty, "forward, back and forward"
            return self._run_both_ways(request, times, (duty, -duty, duty), request.runs.seconds)
        if request.step == "harmonics":
            how = request.harmonics
            times = f"end to end, {how.passes} times, at duty {how.duty}"
            return self._run_both_ways(request, times, how.ways, how.pass_seconds, True)
        self._ask(PREPARE[request.step].format(**vars(request)) + " Press Enter. ")
        if request.step in ("turns", "offset"):
            ok, why, _ = self._rover.calibrate(request.motor, "mark")
            if ok:
                self._ask("Press Enter when the turning is done. ")
            return ok, why
        return True, ""

    def _allowed(self, request, times):
        self._say("Warning: the motor will move by itself. Lift the wheels off the ground and")
        self._say("keep the power stop in reach.")
        return self._yes(f"Run the {request.wheel} {request.motor} motor {times}?")

    def _run_both_ways(self, request, times, duties, *how):
        if request.motor != "steer":
            return False, "the drive has no magnet to compare with its encoder"
        if not self._allowed(request, times):
            return False, "the motor was not run"
        ok, why, _ = self._rover.calibrate(request.motor, "mark")
        for duty in duties:
            if ok:
                ok, why = self._rover.run(request.motor, duty, *how)
        return ok, why

    def _show(self, path):
        """The text and the graph of a harmonics fit. Without them the values still count."""
        report = self._report(path)
        try:
            self._say(report.text)
            self._say(f"graph: {report.draw()}")
        except (OSError, ImportError) as error:
            self._say(f"no graph of {path}: {error}")

    def _run(self, request):
        if not self._allowed(request, "now"):
            return False, "the motor was not run"
        ok, why = self._rover.run(request.motor, request.runs.duty, request.runs.seconds)
        if not ok:
            return False, why
        way = "left" if request.motor == "steer" else "forward"
        if not self._yes(f"Did it move {way}?"):
            return False, f"fix cmd_sign of {request.wheel}_{request.motor} first"
        return True, ""

    def _offer(self, request, values):
        old = self._file.values(request.wheel, request.motor)
        for key, value in values.items():
            self._say(f"{request.wheel} {request.motor} {key}: {old.get(key)} -> {value}")
        if request.dry_run:
            self._say("dry run: nothing written")
            return
        if not self._yes(f"Write to {self._file.path}?"):
            self._say("nothing written")
            return
        verified = self._yes("Is every value of this motor now measured (verified)?")
        record = {
            "date": self._date,
            "method": f"rover calibrate wheel: {request.step}",
            "status": "verified" if verified else "unverified",
        }
        self._file.write(request.wheel, request.motor, {**values, **record})
        self._say("written; wheel_boards reads it when the drive starts again")
