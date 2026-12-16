"""Driving with the keys of the dashboard page: KeyboardNode without its window. No ROS.

The page sends the keys it holds, again and again. When it stops sending (closed, hung, another
window in front) every key counts as let go and the rover stops at once.
"""

import threading
from dataclasses import dataclass

KEYS = {"forward": "w", "back": "s", "left": "a", "right": "d"}  # of the page -> of KeyboardNode


@dataclass(frozen=True)
class DriveTimes:
    """Seconds.

    Example:
        DriveTimes(deadman=0.3)
    """

    deadman: float = 0.3  # without a word of the page before every key counts as let go
    period: float = 0.02  # between two commands, as update_rate of the teleop
    forget: float = 30.0  # without a word before the node goes
    rest: float = 0.5  # after a brake release in which zeros go on: longer than release_settle


class DriveSession:
    """The held keys of one page, given to a teleop node.

    make_node(): a KeyboardNode; drop_node(node) ends it. joystick(): True while it runs, and then
    the keys are refused: only one of them drives.
    tick(now) runs often from the ROS thread, everything else from the server's threads.

    Example:
        session.hold(["forward"], boost=False, scale=0.5)
    """

    def __init__(self, make_node, drop_node, joystick, times, clock, lock=None):
        self._make_node, self._drop_node, self._joystick = make_node, drop_node, joystick
        self._times, self._clock = times, clock
        self._lock = lock or threading.RLock()
        self._node = None
        self._held, self._boost = frozenset(), False
        self._heard = self._next = self._released = 0.0
        self._braked = False

    def _ready(self):
        if self._joystick():
            raise ValueError("the joystick is on: press J to drive with the keys")
        if self._node is None:
            self._node = self._make_node()
        self._heard = self._clock()
        return self._node

    def hold(self, keys, boost, scale, stop=False):
        """The keys held now. stop: let go at once instead of easing out. No keys at all gets the
        node ready, which takes a moment to learn the steering mode."""
        if not isinstance(keys, list) or set(keys) - set(KEYS):
            raise ValueError(f"keys are some of {', '.join(KEYS)}")
        if not 0.0 < scale <= 1.0:
            raise ValueError("scale is above 0 and at most 1")
        with self._lock:
            node = self._ready()
            node.speed.value = scale
            self._held, self._boost = frozenset(KEYS[k] for k in keys), boost
            if stop:
                self._let_go()
            return {"mode": node.mode, "brake": node.brake}

    def choose_mode(self, name):
        """Ask for a steering mode; the rover answers on its own topic."""
        with self._lock:
            self._ready().request_mode(name)

    def _let_go(self):
        self._held = frozenset()
        self._node.stop()

    def tick(self, now):
        """Send one command when it is due."""
        with self._lock:
            if self._node is None or now < self._next:
                return
            self._next = now + self._times.period
            silent = now - self._heard
            if self._held and (silent > self._times.deadman or self._joystick()):
                self._let_go()
            self._rest_after_brake(now)
            self._node.command(self._held, self._boost)
            if silent > self._times.forget:
                self._close()

    def _rest_after_brake(self, now):
        """The drive waits for a zero that comes release_settle after a release, and the teleop goes
        quiet sooner: without this the first key after every release did nothing. Only an operator
        who holds no key sends it, so a key held through the stop still moves nothing."""
        if self._braked and not self._node.brake:
            self._released = now
        self._braked = self._node.brake
        if not self._held and now - self._released < self._times.rest:
            self._node.idle.restart()

    def _close(self):
        node, self._node = self._node, None
        node.send_stop()
        self._drop_node(node)

    def shut(self):
        """Stop, and end the node."""
        with self._lock:
            self._held = frozenset()
            if self._node is not None:
                self._close()
