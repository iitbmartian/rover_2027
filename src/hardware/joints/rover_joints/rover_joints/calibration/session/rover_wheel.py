"""The wheel that is calibrated: its samples, its motor runs and its fits. ROS only; the maths is
in `fits/` and tested without it."""

import threading
import time
from datetime import datetime

from rover_msgs.msg import Stm32BoardState
from rover_node_kit.node.topic_names import EFFORT_CMD
from sensor_msgs.msg import JointState

from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.calibration.fits.wheel_fits import WheelFits
from rover_joints.calibration.samples.board_samples import RECENT, BoardSamples
from rover_joints.calibration.samples.sample_recorder import SampleRecorder
from rover_joints.calibration.session.bench_motor import BenchMotor
from rover_joints.calibration.session.run_watch import RunWatch

STATE_TOPIC = "hw/{w}/state"
QUEUE = 100  # board states
SILENT = 0.5  # s without a sample: the board is gone
DRIVEN = 1.0  # s after an effort that moves a motor the rover counts as driven
POLL = 0.02  # s
STOPPED = "stopped"


class RoverWheel:
    """What the sensor window needs of the rover. The node has to spin on another thread.

    Lost board data does not end a step: the motor stands, `waiting` says so, and the step goes on
    when the data is back, for up to retry_seconds of runs.yaml in all. After stop() nothing runs
    until begin(), which every step calls first.

    Example:
        wheel = RoverWheel(node, config)
        wheel.begin()
        ok, why = wheel.run("steer", duty=0.1, seconds=2.0)
        found = wheel.fit("signs")
    """

    def __init__(self, node, config):
        self.config = config
        self.samples = BoardSamples()
        self._runs = config.runs
        self._fits = WheelFits(config, self.samples, self._runs.folder)
        self.waiting = ""  # in words, while the board's data is lost
        self._stopped = threading.Event()  # set on the screen's thread, read on the step's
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

    def fit(self, step):
        """The FitResult of a step; FitError says what is missing. The step zero first waits for
        the samples of a wheel at rest."""
        if step == "zero":
            self._collect_at_rest(self.config.numbers["steer"])
        return self._fits.fit(step)

    def watch(self, seconds):
        """The samples of the steering over `seconds` with no motor run, for a rest. FitError when
        the board goes silent."""
        number = self.config.numbers["steer"]
        self.samples.mark(number)
        left, patience = seconds, self._runs.retry_seconds
        while left > 0.0:
            why, patience = self._await_data(patience)
            if why:
                raise FitError(why)
            time.sleep(POLL)
            left -= POLL
        return self.samples.marked(number)

    def recording(self, motor="steer"):
        """Every sample of this motor since its mark."""
        return self.samples.marked(self.config.numbers[motor])

    def _collect_at_rest(self, number):
        self.samples.forget_recent(number)
        latest = time.monotonic() + self._runs.retry_seconds
        while len(self.samples.recent(number)) < RECENT:
            why, _ = self._await_data(latest - time.monotonic())
            if why:
                raise FitError(why)
            if time.monotonic() > latest:
                raise FitError(f"too few samples of {self.config.wheel}: is its board running?")
            time.sleep(POLL)

    # -- runs ---------------------------------------------------------------------------
    def begin(self):
        """A step begins: a stop of an earlier one counts no more."""
        self._stopped.clear()

    def stop(self):
        """Stop the motor now, and let no run of this step start again."""
        self._stopped.set()
        self._bench.stop()

    def run(self, motor, duty, seconds, until_end=False):
        """Turn the motor with this duty, positive as a positive joint effort, for `seconds` or with
        until_end until it stops turning. Returns (True, why it ended) or (False, why not)."""
        number = self.config.numbers[motor]
        name = f"{datetime.now():%Y%m%d-%H%M%S}_{self.config.wheel}_{motor}"
        samples = self.samples.begin_run(number)
        watch = RunWatch(samples, self._runs.sweep, until_end)
        try:
            ok, why = self._turn(watch, number, self.config.cmd_sign[motor] * duty, seconds)
        finally:  # also when the window closes
            self._bench.stop()
            self.samples.end_run()
        if samples:
            self._fits.ran(motor, samples, duty)
            self._record(name, samples)
        return ok, why

    def _record(self, name, samples):
        recorder = SampleRecorder(self._runs.folder, name)
        for sample in samples:
            recorder.add(sample)
        recorder.close()

    def _turn(self, watch, number, duty, seconds):
        """Run the motor, and again for the time left each time lost data has come back."""
        left, patience = seconds, self._runs.retry_seconds
        while True:
            why, patience = self._await_data(patience)
            why = why or self._refusal()
            if why:
                return False, why
            over = watch.resume()
            if over:
                return True, over
            self._bench.start(self.config.board, number, duty)
            began = time.monotonic()
            ended = self._follow(watch, began + left)
            if ended:
                return ended
            left -= time.monotonic() - began
            self._bench.stop()  # nobody sees the wheel: it stands until the data is back

    def _follow(self, watch, latest):
        """(ok, why) when something ends the run, None when the data of the board is lost."""
        while True:
            if self._stopped.is_set():
                return False, STOPPED
            over = watch.over()
            if over:
                return True, over
            why = self._bench.step()
            if why:
                return False, why
            if time.monotonic() >= latest:
                return True, "the time is over"
            if self.silent:
                return None
            time.sleep(POLL)

    def _refusal(self):
        if time.monotonic() - self._driven < DRIVEN:
            return "the rover is being driven: stop the drive first"
        return ""

    def _await_data(self, patience):
        """Wait while the board is silent, for `patience` seconds at most. Returns why to give up,
        empty when its data is there, and the patience left."""
        latest = time.monotonic() + patience
        wheel = self.config.wheel
        try:
            while not self._stopped.is_set():
                left = latest - time.monotonic()
                if not self.silent:
                    return "", left
                if left <= 0.0:
                    lost = self._runs.retry_seconds
                    return f"{wheel} sent no data for {lost:g} s: is its board running?", 0.0
                self.waiting = (
                    f"no data from {wheel}: the motor stands, trying for {left:.0f} s more"
                )
                time.sleep(POLL)
            return STOPPED, 0.0
        finally:
            self.waiting = ""
