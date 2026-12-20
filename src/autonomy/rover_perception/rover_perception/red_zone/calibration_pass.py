"""Collects the frames of one calibration pass: one of every `every` frames until `frames` are in.

IRC 2027 RADO opens with a 10 minute Reconnaissance stage, the natural time to point the camera at
clean soil and calibrate. A calibration can be asked for again at any time, such as on new terrain.
"""


class CalibrationPass:
    """Example:
    >>> from rover_perception.red_zone.detector_settings import CalibrationSettings
    >>> calibration = CalibrationPass(CalibrationSettings(2, 2, "roi", True, 100))
    >>> calibration.start()
    >>> [calibration.offer(f) for f in "abcd"]
    [None, None, None, ['a', 'c']]
    >>> calibration.collecting
    False
    """

    def __init__(self, settings):
        self._settings = settings
        self._frames = None
        self._seen = 0

    @property
    def collecting(self):
        return self._frames is not None

    def start(self):
        """Begin a new pass. One already running starts over."""
        self._frames = []
        self._seen = 0

    def offer(self, frame):
        """Take the frame if it is due. Returns the frames once the pass is complete, else None."""
        if self._frames is None:
            return None
        if self._seen % self._settings.every == 0:
            self._frames.append(frame)
        self._seen += 1
        if len(self._frames) < self._settings.frames:
            return None
        frames, self._frames = self._frames, None
        return frames
