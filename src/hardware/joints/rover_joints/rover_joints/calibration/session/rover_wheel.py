"""The wheel that is calibrated: its samples, its motor runs and its fits. ROS only; the maths is
in `fits/` and tested without it."""

import time
from datetime import datetime

from rover_msgs.msg import Stm32BoardState
from rover_node_kit.node.topic_names import EFFORT_CMD
from sensor_msgs.msg import JointState

from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.calibration.fits.wheel_fits import WheelFits
from rover_joints.calibration.samples.board_samples import RECENT, BoardSamples
from rover_joints.calibration.samples.end_of_travel import EndOfTravel
from rover_joints.calibration.samples.sample_recorder import SampleRecorder
from rover_joints.calibration.session.bench_motor import BenchMotor

STATE_TOPIC = "hw/{w}/state"
QUEUE = 100  # board states
SILENT = 0.5  # s without a sample: the board is gone
DRIVEN = 1.0  # s after an effort that moves a motor the rover counts as driven
REST_WAIT = 3.0  # s for the samples of a fit at rest
POLL = 0.02  # s


class RoverWheel:
    """What the sensor window needs of the rover. The node has to spin on another thread.

    Example:
        wheel = RoverWheel(node, config)
        ok, why = wheel.run("steer", duty=0.1, seconds=2.0)
        found = wheel.fit("signs")
    """

    def __init__(self, node, config):
        self.config = config
        self.samples = BoardSamples()
        self._runs = config.runs
        self._fits = WheelFits(config, self.samples, self._runs.folder)
        self._heard = self._driven = float("-inf")  # the last board state, the last effort
        self._bench = BenchMotor(node, config.bench_action, self._runs.hold)
        node.create_subscription(
            Stm32BoardState, STATE_TOPIC.format(w=config.wheel), self.on_state, QUEUE
        )
        node.create_subscription(JointState, EFFORT_CMD, self.on_effort, 10)

    def on_state(self, state):
        """A state of the wheel's board."""
        self._heard = time.monotonic()
        self.samples.take(state)

    def on_effort(self, msg):
        """An effort of the drive: above stop_effort it turns a motor."""
        stop = float(self.config.values["stop_effort"])
        if any(abs(effort) > stop for effort in msg.effort):
            self._driven = time.monotonic()

    @property
    def silent(self):
        """Whether the board has not been heard for a while."""
        return time.monotonic() - self._heard > SILENT

    # -- collecting and fitting ---------------------------------------------------------
    def mark(self, *motors):
        """Collect every sample of these motors from now on."""
        for motor in motors:
            self.samples.mark(self.config.numbers[motor])

    def fit(self, step, motor="steer", turns=0.0):
        """The FitResult of a step; FitError says what is missing. The step zero first waits for
        the samples of a wheel at rest."""
        if step == "zero":
            self._collect_at_rest(self.config.numbers["steer"])
        return self._fits.fit(step, motor, turns)

    def watch(self, seconds):
        """The samples of the steering over `seconds` with no motor run, for a rest. FitError when
        the board goes silent."""
        number = self.config.numbers["steer"]
        self.samples.mark(number)
        latest = time.monotonic() + seconds
        while time.monotonic() < latest:
            if self.silent:
                raise FitError(f"{self.config.wheel} went silent")
            time.sleep(POLL)
        return self.samples.marked(number)

    def recording(self, motor="steer"):
        """Every sample of this motor since its mark."""
        return self.samples.marked(self.config.numbers[motor])

    def _collect_at_rest(self, number):
        self.samples.forget_recent(number)
        latest = time.monotonic() + REST_WAIT
        while len(self.samples.recent(number)) < RECENT:
            if time.monotonic() > latest:
                raise FitError(f"too few samples of {self.config.wheel}: is its board running?")
            time.sleep(POLL)

    # -- runs ---------------------------------------------------------------------------
    def run(self, motor, duty, seconds, until_end=False):
        """Turn the motor with this duty, positive as a positive joint effort, for `seconds` or with
        until_end until it stops turning. Returns (True, why it ended) or (False, why not)."""
        why = self._refusal()
        if why:
            return False, why
        number = self.config.numbers[motor]
        name = f"{datetime.now():%Y%m%d-%H%M%S}_{self.config.wheel}_{motor}"
        recorder = SampleRecorder(self._runs.folder, name)
        samples = self.samples.begin_run(number)
        try:
            self._bench.start(self.config.board, number, self.config.cmd_sign[motor] * duty)
            ok, why = self._wait(samples, seconds, until_end)
        finally:  # also when the window closes
            self._bench.stop()
            self.samples.end_run()
        self._fits.ran(motor, samples, duty)
        for sample in samples:
            recorder.add(sample)
        recorder.close()
        return ok, why

    def stop(self):
        """Stop the motor now."""
        self._bench.stop()

    def _refusal(self):
        if time.monotonic() - self._driven < DRIVEN:
            return "the rover is being driven: stop the drive first"
        latest = time.monotonic() + SILENT
        while self.silent:
            if time.monotonic() > latest:
                return f"{self.config.wheel} sends no data: is its board running?"
            time.sleep(POLL)
        return ""

    def _wait(self, samples, seconds, until_end):
        """Follow the run until something ends it."""
        end = EndOfTravel(self._runs.sweep.still_seconds, self._runs.sweep.still_counts)
        latest, seen, before = time.monotonic() + seconds, 0, None
        while True:
            for sample in samples[seen:]:
                seen += 1
                end.take(sample.t, sample.encoder)
                limits = (sample.limit1, sample.limit2)
                if before and any(now > then for now, then in zip(limits, before, strict=True)):
                    return True, "a limit switch was pressed"
                before = limits
            why = self._bench.step()
            if why:
                return False, why
            if self.silent:
                return False, f"{self.config.wheel} went silent"
            if until_end and end.reached:
                return True, "the motor stopped turning"
            if time.monotonic() >= latest:
                return True, "the time is over"
            time.sleep(POLL)
