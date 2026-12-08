"""The e-stop rule, with no ROS in it.

A stop request engages at once. A release request releases only when the one before it is older than
the hold-off: a release this soon after a press is a held key, a double click or the echo of an
earlier release, so the stop stays on. Every request restarts the hold-off. Only a request releases.
"""

ESTOP_REQUEST = "mobility/estop_request"  # std_msgs/Bool, true stops and false releases


class EstopLatch:
    def __init__(self, holdoff, stopped=False):
        self.holdoff = holdoff  # s
        self.engaged = stopped
        self._last = float("-inf")

    def request(self, stop, now):
        """Apply a request made at time `now` (s, steady clock). Return whether it is engaged."""
        held = now - self._last < self.holdoff
        self._last = now
        if stop:
            self.engaged = True
        elif not held:
            self.engaged = False
        return self.engaged
