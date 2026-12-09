"""When goal_cancel sends zero commands after an e-stop release."""


class ReleaseZeros:
    """The window of zeros after a release: from delay seconds on, for duration seconds.

    Example: ReleaseZeros(0.3, 1.0).schedule(now), then ask due(now) at each tick of the zero rate.
    A zero sooner than delay falls inside the drive's release_settle. Repeating the zero for
    duration keeps one in the mux after a teleop command, which masks it for its own timeout.
    """

    def __init__(self, delay, duration):
        self.delay = delay
        self.duration = duration
        self.start = None

    def schedule(self, now):
        """Open the window for a release at now, unless one is open already."""
        if self.start is None:
            self.start = now

    def cancel(self):
        """Close the window, for a new stop."""
        self.start = None

    def due(self, now):
        """True when a zero is to be sent at now. Closes the window once it has passed."""
        if self.start is None:
            return False
        elapsed = now - self.start
        if elapsed > self.delay + self.duration:
            self.start = None
            return False
        return elapsed >= self.delay
