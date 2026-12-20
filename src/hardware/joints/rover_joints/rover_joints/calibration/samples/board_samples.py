"""The samples of one wheel board that a calibration reads."""

from collections import deque

from rover_joints.calibration.samples.sample_recorder import Sample

RECENT = 50  # samples a fit at rest reads, 0.5 s of a board
TRACE = 1500  # samples a window plots, 15 s of a board
MOTORS = (1, 2)


class BoardSamples:
    """Keeps the newest samples of both motors, those since a mark and those of the last run.

    Example:
        samples = BoardSamples()
        samples.take(state)          # every Stm32BoardState
        samples.mark(1)
        samples.marked(1), samples.recent(1)
    """

    def __init__(self):
        self._recent = {motor: deque(maxlen=RECENT) for motor in MOTORS}
        self._trace = {motor: deque(maxlen=TRACE) for motor in MOTORS}
        self._marked, self._runs = {}, {}

    def take(self, state):
        """One board state. A motor whose stamp did not change adds nothing."""
        for motor in MOTORS:
            sample = self._sample(getattr(state, f"motor{motor}"))
            recent = self._recent[motor]
            if recent and recent[-1].t == sample.t:
                continue
            recent.append(sample)
            self._trace[motor].append(sample)
            for kept in (self._marked, self._runs):
                if motor in kept:
                    kept[motor].append(sample)

    @staticmethod
    def _sample(state):
        return Sample(
            t=state.stamp.sec + state.stamp.nanosec * 1e-9,
            board_time=state.board_time,
            encoder=state.encoder.count,
            magnet=state.magnetic_encoder.count,
            rate=state.imu.gyro_rate,
            current=state.current,
            limit1=int(state.limit1 == 1),
            limit2=int(state.limit2 == 1),
        )

    def mark(self, motor):
        """Collect every sample of this motor from now on."""
        self._marked[motor] = []

    def begin_run(self, motor):
        """The list this motor's samples go into from now on, until end_run."""
        self._runs = {motor: []}
        return self._runs[motor]

    def end_run(self):
        """Stop filling the list of the run."""
        self._runs = {}

    def forget_recent(self, motor):
        """Start the newest samples of this motor afresh."""
        self._recent[motor].clear()

    def recent(self, motor):
        """The newest samples, at most RECENT."""
        return list(self._recent[motor])

    def trace(self, motor):
        """The newest samples for a plot, at most TRACE."""
        return list(self._trace[motor])

    def marked(self, motor):
        """The samples since the mark, empty without one."""
        return list(self._marked.get(motor, []))
