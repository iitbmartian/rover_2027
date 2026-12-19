"""The dialogue of `rover calibrate wheel`: one value of one motor, fitted by wheel_boards and
written to the calibration file after a yes."""

from dataclasses import dataclass

# what the person does before a step is fitted
PREPARE = {
    "zero": "Point the {wheel} wheel straight ahead and keep it still.",
    "current": "Keep the {wheel} {motor} motor at rest.",
    "turns": "Mark the {wheel} {motor} output. Press Enter, then turn it {turns} turns by hand.",
    "offset": "Press Enter, then turn the {wheel} steering by hand, as far as it goes one way.",
}


BACKLASH_RUNS = (0.1, -0.1, 0.1)  # duty: forward, back, forward


@dataclass(frozen=True)
class Request:
    wheel: str
    motor: str  # steer or drive
    step: str  # zero, current, sign, turns, offset or backlash
    turns: float = 0.0
    dry_run: bool = False


class CalibrationSession:
    """rover: calibrate(wheel, motor, step, turns) -> (ok, message, values) and
    run(wheel, motor) -> (ok, message) once the run has ended. ask returns the answer to a
    question, say shows a line.

    Example:
        CalibrationSession(rover, CalibrationFile(path), input, print, "2027-01-02").do(request)
    """

    def __init__(self, rover, file, ask, say, date):
        self._rover, self._file = rover, file
        self._ask, self._say = ask, say
        self._date = date

    def do(self, request):
        """One step. Returns the exit code."""
        ready, why = self._prepare(request)
        if ready:
            ready, why, values = self._rover.calibrate(
                request.wheel, request.motor, request.step, request.turns
            )
        if not ready:
            self._say(f"not calibrated: {why}")
            return 1
        self._offer(request, values)
        return 0

    def _yes(self, question):
        return self._ask(f"{question} [y/N] ").strip().lower() in ("y", "yes")

    def _prepare(self, request):
        """Bring the motor to the state the step reads. (False, why) when that did not happen."""
        if request.step == "sign":
            return self._run(request)
        if request.step == "backlash":
            return self._run_both_ways(request)
        self._ask(PREPARE[request.step].format(**vars(request)) + " Press Enter. ")
        if request.step in ("turns", "offset"):
            ok, why, _ = self._rover.calibrate(request.wheel, request.motor, "mark")
            if ok:
                self._ask("Press Enter when the turning is done. ")
            return ok, why
        return True, ""

    def _allowed(self, request, times):
        self._say("Warning: the motor will move by itself. Lift the wheels off the ground and")
        self._say("keep the power stop in reach.")
        return self._yes(f"Run the {request.wheel} {request.motor} motor {times}?")

    def _run_both_ways(self, request):
        if request.motor != "steer":
            return False, "the drive has no magnet, so its play cannot be measured"
        if not self._allowed(request, "forward, back and forward"):
            return False, "the motor was not run"
        ok, why, _ = self._rover.calibrate(request.wheel, request.motor, "mark")
        for duty in BACKLASH_RUNS:
            if ok:
                ok, why = self._rover.run(request.wheel, request.motor, duty)
        return ok, why

    def _run(self, request):
        if not self._allowed(request, "now"):
            return False, "the motor was not run"
        ok, why = self._rover.run(request.wheel, request.motor)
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
        self._say("written; restart wheel_boards to use it")
