"""What ends a run of a motor, read from its samples."""

from rover_joints.calibration.samples.end_of_travel import EndOfTravel


class RunWatch:
    """samples: the list the samples of the run are added to; sweep: the SweepRun, which says when a
    motor stands still; until_end: whether standing still ends the run.

    Example:
        watch = RunWatch(samples, runs.sweep, until_end=True)
        watch.over()     # "" while it turns, else why the run is over
        watch.resume()   # the motor stood for a while and starts again
    """

    def __init__(self, samples, sweep, until_end):
        self._samples, self._sweep, self._until_end = samples, sweep, until_end
        self._seen, self._limits = 0, None
        self._end = self._new_end()

    def _new_end(self):
        return EndOfTravel(self._sweep.still_seconds, self._sweep.still_counts)

    def over(self):
        """Read the new samples. Returns why the run is over, or an empty string."""
        pressed = self._read(self._end)
        if pressed:
            return "a limit switch was pressed"
        return "the motor stopped turning" if self._until_end and self._end.reached else ""

    def resume(self):
        """The motor stood, so its standing says nothing. A limit switch pressed meanwhile does."""
        pressed = self._read(self._new_end())
        self._end = self._new_end()
        return "a limit switch was pressed" if pressed else ""

    def _read(self, end):
        """Take the new samples; True when a limit switch went from free to pressed."""
        new = self._samples[self._seen :]
        self._seen += len(new)
        for sample in new:
            end.take(sample.t, sample.encoder)
            limits, before = (sample.limit1, sample.limit2), self._limits
            self._limits = limits
            if before and any(now > then for now, then in zip(limits, before, strict=True)):
                return True
        return False
