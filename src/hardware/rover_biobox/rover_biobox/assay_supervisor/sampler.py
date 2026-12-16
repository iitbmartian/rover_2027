"""When to take the next sample of an assay run, and which frame. Plain: the time is passed in."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Frame:
    """A feed frame: its JPEG bytes and its stamp, s."""

    jpeg: bytes
    stamp_s: float


class Sampler:
    """Hands out the newest feed frame once per sample_period, and counts the samples it skips.

    A sample is skipped, and counted stale, when no frame newer than the last sampled one came, or
    when the estimate of the last one is still pending, so there is never a queue. A late tick
    takes one sample and the next is due a period after the missed one, never two to catch up.

    Example:
        sampler = Sampler(1.0)
        sampler.start(time.monotonic())
        sampler.on_frame(jpeg, stamp_s)
        frame = sampler.due(time.monotonic())  # a Frame, or None
    """

    def __init__(self, sample_period):
        self._period = float(sample_period)  # s
        self._newest = None
        self._running = False
        self._reset(0.0)

    def start(self, now):
        """Start a run: the first sample is due a period later.

        A start while running changes nothing.

        Frames from before the start are forgotten, they belong to no run.
        """
        if not self._running:
            self._reset(now)
            self._running = True

    def stop(self):
        """End the run. Harmless when idle."""
        self._running = False

    def on_frame(self, jpeg, stamp_s):
        """Keep the newest frame of the feed."""
        self._newest = Frame(jpeg, float(stamp_s))

    def due(self, now, usable=True):
        """The frame to estimate now, or None when it is not time, or the sample is skipped.

        usable: False while the feed shows another box than the run's, so a due sample is stale.
        """
        if not self._running or now < self._next_due:
            return None
        self._advance(now)
        frame = self._newest
        if not usable or self._pending or frame is None or not self._is_new(frame):
            self._stale += 1
            return None
        self._last_stamp = frame.stamp_s
        self._samples += 1
        return frame

    def mark_pending(self):
        """An estimate of the last frame is on its way: skip samples until mark_done."""
        self._pending = True

    def mark_done(self):
        """The estimate came back, failed or timed out."""
        self._pending = False

    @property
    def sample_count(self):
        """Frames handed out in this run."""
        return self._samples

    @property
    def stale_count(self):
        """Samples skipped in this run: no new frame, or an estimate still pending."""
        return self._stale

    @property
    def is_running(self):
        """True between start and stop."""
        return self._running

    def _reset(self, now):
        self._next_due = float(now) + self._period
        self._last_stamp = None
        self._pending = False
        self._samples = 0
        self._stale = 0
        self._newest = None

    def _advance(self, now):
        """Move the next due time past now, one period after the last due time it passed."""
        while self._next_due <= now:
            self._next_due += self._period

    def _is_new(self, frame):
        return self._last_stamp is None or frame.stamp_s > self._last_stamp
