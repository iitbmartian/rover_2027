"""Which commands may move the rover: their age, the e-stop and the wait after its release. No ROS.

Times are rclpy Time objects passed in by the caller.
"""

from rover_node_kit.safety.freshness import Freshness


class TimedCommand:
    """The latest value of one command stream and when it came.

    Example:
        command = TimedCommand((0.0, 0.0, 0.0), timeout=0.5)
        command.take((0.5, 0.0, 0.0), now)
        command.value(now)  # (0.5, 0.0, 0.0), the idle value again after 0.5 s
    """

    def __init__(self, idle, timeout):
        self._idle = idle
        self._value = idle
        self.timeout = timeout  # s, 0 is off
        self.time = None

    @property
    def latest(self):
        """The value that came last, however old; the idle one before the first."""
        return self._value

    def take(self, value, now):
        """Store a new command."""
        self._value, self.time = value, now

    def timed_out(self, now):
        """True when the stream is silent for longer than the timeout, or never came."""
        return self.timeout > 0.0 and not Freshness.fresh(now, self.time, self.timeout)

    def value(self, now):
        """The latest value, or the idle one without a usable command."""
        if self.time is None or self.timed_out(now):
            return self._idle
        return self._value


class CommandGate:
    """Closed during an e-stop, and after its release until the sender lets go.

    A teleop that has not heard the release yet still sends the zero of the e-stop: a zero within
    `settle` seconds of the release does not count, its held stick follows right after. Only a zero
    opens the gate, however long the sender was silent: twist_mux passes nothing during a stop, so
    silence says nothing about the stick.

    Example:
        gate = CommandGate(settle=0.2)
        gate.engage()
        gate.release(now)  # still closed
    """

    def __init__(self, settle):
        self.settle = settle  # s
        self.estop = False
        self.hold = False
        self.released = None  # when the e-stop was last released

    @property
    def open(self):
        """True when commands may move the rover."""
        return not (self.estop or self.hold)

    def engage(self):
        """The e-stop is on."""
        self.estop = True

    def release(self, now):
        """The e-stop is off. True when it was on, and the gate now waits for a new command."""
        if not self.estop:
            return False
        self.estop, self.hold, self.released = False, True, now
        return True

    def command_arrived(self, now, let_go):
        """let_go: every command is zero now."""
        if self.hold and let_go and not Freshness.fresh(now, self.released, self.settle):
            self.hold = False
