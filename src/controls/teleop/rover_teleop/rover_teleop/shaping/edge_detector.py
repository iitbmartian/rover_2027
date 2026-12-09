class EdgeDetector:
    """Reports the buttons that went down with this frame.

    A button already down in the first frame counts as pressed for `pressed`, which a stop needs,
    and not for `newly_pressed`, which anything that moves or changes a mode needs.

    Example:
        >>> EdgeDetector().first
        True
    """

    def __init__(self):
        self._last = None

    @property
    def first(self):
        """True until a frame was taken."""
        return self._last is None

    def pressed(self, device, frame, key):
        """True when the control is down now and was not in the frame before."""
        return device.held(frame.buttons, key) and not device.held(self._last or (), key)

    def newly_pressed(self, device, frame, key):
        """Like `pressed`, but false in the first frame: a button held at start is not a press."""
        return not self.first and self.pressed(device, frame, key)

    def take(self, frame):
        """Remember this frame, after asking about it."""
        self._last = frame.buttons
