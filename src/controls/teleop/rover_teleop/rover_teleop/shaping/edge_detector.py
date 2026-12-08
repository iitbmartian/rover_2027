class EdgeDetector:
    """Reports the buttons that went down with this frame.

    A button already down in the first frame counts as pressed; `first` tells the two apart.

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

    def take(self, frame):
        """Remember this frame, after asking about it."""
        self._last = frame.buttons
