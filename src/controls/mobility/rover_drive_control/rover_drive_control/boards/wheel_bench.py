"""The bench side of wheel_boards: one motor run alone, its record, the calibration fits and the
calibration row of mobility/diagnostics."""

from collections import deque
from datetime import datetime
from pathlib import Path

import yaml
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rover_msgs.srv import CalibrateWheel, RunMotor
from rover_node_kit.values.wheels import WHEELS

from rover_drive_control.bench.independent_run import EndOfTravel, IndependentRun, RunState
from rover_drive_control.bench.sample_recorder import Sample, SampleRecorder
from rover_drive_control.boards.wheel_parameters import HARMONICS
from rover_drive_control.calibration.calibration_fit import CalibrationFit, FitError
from rover_drive_control.calibration.harmonic_fit import HarmonicFit
from rover_drive_control.calibration.harmonic_report import HarmonicReport

RECENT = 50  # samples at rest a zero or current fit reads, about 0.5 s
MARKED = 100_000  # the most samples kept after a mark
DRIVEN_WINDOW = 1.0  # s after a non-zero effort during which the rover counts as driven
STEP_PERIOD = 0.02  # s


class WheelBench:
    """Serves mobility/run_motor and mobility/calibrate for a WheelBoardsNode.

    Example:
        bench = WheelBench(node, limits, record_folder)
        bench.take(wheel, state)   # every board state
        bench.active               # while True the node sends bench.duties
    """

    def __init__(self, node, limits, record_folder):
        self._node = node
        self.run = IndependentRun(limits)
        self.record_folder = record_folder
        self._recorder = None
        self._end = None  # the EndOfTravel of a run that ends there
        self._last_duty = 0.0
        self._recent = {(w, m): deque(maxlen=RECENT) for w in WHEELS for m in (1, 2)}
        self._last_run = {}  # (wheel, motor) -> (samples, duty)
        self._marked = {}  # (wheel, motor) -> samples since the mark
        self._driven_at = None
        node.create_service(RunMotor, "mobility/run_motor", self.on_run)
        node.create_service(CalibrateWheel, "mobility/calibrate", self.on_calibrate)
        self._diagnostics = node.create_publisher(DiagnosticArray, "mobility/diagnostics", 10)
        node.create_timer(STEP_PERIOD, self.step)
        node.create_timer(1.0, self.report)

    def configure(self, limits, record_folder):
        self.run.limits = limits
        self.record_folder = record_folder

    @property
    def active(self):
        return self.run.active

    def effort_seen(self, moving):
        """Note a drive effort; moving: one of its joints is above stop_effort."""
        if moving:
            self._driven_at = self._seconds()

    def _seconds(self):
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _motor_joint(self, wheel, motor):
        steer = self._node.wheels.steer_motor == f"motor{motor}"
        return f"{wheel}_{'steer' if steer else 'drive'}"

    def _state(self, wheel):
        track = self._node.tracks.get(wheel)
        driven = self._driven_at is not None and self._seconds() - self._driven_at < DRIVEN_WINDOW
        return RunState(
            braked=self._node.brake,
            driven=driven,
            ready=wheel in WHEELS and self._node.gate.open(wheel, self._seconds()),
            limits=(track.limit1, track.limit2) if track else (False, False),
        )

    def duties(self):
        """{wheel: (steer duty, drive duty)} while a run is on: only its motor moves."""
        found = dict.fromkeys(WHEELS, (0.0, 0.0))
        joint = self._motor_joint(self.run.wheel, self.run.motor)
        duty = self._node.cmd_sign[joint] * self.run.duty
        found[self.run.wheel] = (duty, 0.0) if joint.endswith("_steer") else (0.0, duty)
        return found

    def take(self, wheel, msg):
        """One board state: its raw values of both motors."""
        for motor, state in ((1, msg.motor1), (2, msg.motor2)):
            sample = Sample(
                t=state.stamp.sec + state.stamp.nanosec * 1e-9,
                board_time=state.board_time,
                encoder=state.encoder,
                magnet=state.magnet,
                rate=state.rate,
                current=state.current,
                limit1=int(state.limit1 == 1),
                limit2=int(state.limit2 == 1),
            )
            key = (wheel, motor)
            recent = self._recent[key]
            if recent and recent[-1].t == sample.t:
                continue  # a state that repeats this motor's last sample
            recent.append(sample)
            if key in self._marked and len(self._marked[key]) < MARKED:
                self._marked[key].append(sample)
            if self.active and key == (self.run.wheel, self.run.motor):
                self._recorder.add(sample)
                if self._end is not None:
                    self._end.take(sample.t, sample.encoder)

    # -- the run -----------------------------------------------------------------
    def on_run(self, request, response):
        if request.stop:
            running = self.active
            self.run.stop()
            response.success = True
            response.message = "stopped" if running else "no run was on"
            if running:
                self._finish(response.message)
            return response
        expires = request.expires.sec + request.expires.nanosec * 1e-9
        if expires and self._seconds() > expires:
            response.message = "the request came too late: the computer is too busy"
            self._node.get_logger().warn(f"bench run refused: {response.message}")
            return response
        why = self.run.start(
            self._seconds(),
            self._state(request.wheel),
            wheel=request.wheel,
            motor=request.motor,
            duty=request.duty,
            duration=request.duration,
            confirm=request.confirm,
        )
        response.success, response.message = not why, why or "running"
        if not why:
            self._last_duty = self.run.duty
            self._end = EndOfTravel() if request.until_end else None
            name = f"{datetime.now():%Y%m%d-%H%M%S}_{request.wheel}_motor{request.motor}"
            self._recorder = SampleRecorder(Path(self.record_folder).expanduser(), name)
            response.record = str(Path(self.record_folder).expanduser() / f"{name}.csv")
            self._node.get_logger().warn(
                f"bench run: {request.wheel} motor{request.motor} moves alone at {self.run.duty}"
            )
        return response

    def step(self):
        """End a run that has to end."""
        if not self.active:
            return
        ended = self.run.step(self._seconds(), self._state(self.run.wheel))
        if not ended and self._end is not None and self._end.reached:
            self.run.stop()
            ended = "the motor stopped turning"
        if ended:
            self._finish(ended)

    def _finish(self, why):
        """Zeros at once and until a zero effort, then the record."""
        self._node.zero_wait.begin()
        self._node.send(self._node.current_effort())
        self._last_run[(self.run.wheel, self.run.motor)] = (
            list(self._recorder.samples),
            self._last_duty,
        )
        try:
            path, summary = self._recorder.close()
        except OSError as error:
            self._node.get_logger().error(f"bench run ended ({why}), record not written: {error}")
            return
        self._node.get_logger().info(f"bench run ended: {why}; {path}: {summary}")

    # -- calibration -------------------------------------------------------------
    def on_calibrate(self, request, response):
        try:
            if request.step == "harmonics":
                response.message, values = self._harmonics(request.wheel, request.motor)
            else:
                values = self._fit(request)
                response.message = "collecting" if request.step == "mark" else "fitted, not written"
        except (FitError, OSError) as error:
            response.success, response.message = False, str(error)
            return response
        response.success = True
        response.values = yaml.safe_dump(values, sort_keys=False) if values else ""
        return response

    def _fit(self, request):
        key = (request.wheel, request.motor)
        if key not in self._recent:
            raise FitError(f"no motor {request.motor} of wheel {request.wheel!r}")
        if request.step == "mark":
            self._marked[key] = []
            return {}
        steer = self._motor_joint(*key).endswith("_steer")
        calibration = self._calibration(key[0], steer)
        if request.step in ("zero", "current"):
            if self.active:
                raise FitError("a run is on: the motor has to be still")
            fit = CalibrationFit(self._recent[key])
            if request.step == "current":
                return {"current_offset": fit.current_offset()}
            if not steer:
                raise FitError("the drive has no zero")
            return {"magnet_zero": fit.zero(calibration.magnet_sign)}
        if request.step == "sign":
            if key not in self._last_run:
                raise FitError("run this motor first")
            samples, duty = self._last_run[key]
            fit = CalibrationFit(samples)
            # read_sign is applied after the calibration: the fitted signs leave it out
            joint = self._motor_joint(*key)
            read_sign = int(self._node.read_sign[joint])
            if steer:
                magnet_sign, quad_sign = fit.signs(duty)
                return {"magnet_sign": read_sign * magnet_sign, "quad_sign": read_sign * quad_sign}
            return {"quad_sign": read_sign * fit.quad_sign(duty)}
        if request.step in ("offset", "backlash"):
            return self._compare(request.step, key, steer, calibration)
        if request.step == "turns":
            samples = self._marked.get(key) or self._last_run.get(key, ([], 0))[0]
            counts = CalibrationFit(samples).counts_per_turn(request.turns)
            # read_scale multiplies the reading afterwards
            scale = self._node.read_scale[self._motor_joint(*key)]
            return {"quad_counts_per_turn": counts * scale}
        raise FitError(
            f"step {request.step!r} is not zero, current, sign, mark, turns, offset, "
            "backlash or harmonics"
        )

    def _compare(self, step, key, steer, calibration):
        """A value of the magnet against the quadrature, which only the steering has.
        offset: degrees the magnet turned further since the mark, else in the last run.
        backlash: degrees of gear play, of the runs both ways since the mark."""
        if not steer:
            raise FitError("the drive has no magnet, so there is nothing to compare")
        signs = calibration.magnet_sign, calibration.quad_sign
        counts = self._node.tracks[key[0]].steer_counts_per_turn
        if step == "backlash":
            fit = CalibrationFit(self._marked.get(key, []))
            return {"backlash": round(fit.backlash(*signs, counts), 2)}
        samples = self._marked.get(key) or self._last_run.get(key, ([], 0))[0]
        turns = CalibrationFit(samples).relative_offset(*signs, counts)
        return {"magnet_to_quad_offset": 360.0 * turns}

    def _harmonics(self, wheel, motor):
        """(the path of the report, {parameter: counts}) of the samples since the mark."""
        key = (wheel, motor)
        if key not in self._recent:
            raise FitError(f"no motor {motor} of wheel {wheel!r}")
        if not self._motor_joint(*key).endswith("_steer"):
            raise FitError("the drive has no magnet, so it has no harmonics")
        if self.active or self._state(wheel).driven:
            raise FitError("the rover has to stand still while the harmonics are fitted")
        counts = self._node.tracks[wheel].steer_counts_per_turn
        result = HarmonicFit(self._marked.get(key, []), counts).result()
        name = f"{datetime.now():%Y%m%d-%H%M%S}_{wheel}_harmonics.csv"
        report = HarmonicReport(Path(self.record_folder).expanduser() / name).write(result)
        values = {k: round(getattr(result.correction, f), 2) for k, f in HARMONICS.items()}
        return str(report), values

    def _calibration(self, wheel, steer):
        calibration = self._node.tracks[wheel].calibration
        return calibration.steer if steer else calibration.drive

    # -- diagnostics -------------------------------------------------------------
    def report(self):
        """The calibration row: a warning for unverified wheels, an error for disagreeing ones."""
        tracks = self._node.tracks
        apart = [w for w, t in tracks.items() if t.disagrees]
        unverified = [
            w
            for w, t in tracks.items()
            if not (t.calibration.steer.verified and t.calibration.drive.verified)
        ]
        level, message = DiagnosticStatus.OK, "calibrated"
        if unverified:
            level, message = DiagnosticStatus.WARN, f"unverified: {', '.join(unverified)}"
        if apart:
            level = DiagnosticStatus.ERROR
            message = f"magnet and quadrature disagree: {', '.join(apart)}"
        row = DiagnosticStatus(
            name="wheel_boards: calibration",
            hardware_id="mobility",
            level=level,
            message=message,
        )
        array = DiagnosticArray(status=[row])
        array.header.stamp = self._node.get_clock().now().to_msg()
        self._diagnostics.publish(array)
