"""Restarts nodes so that they read their files again, and looks whether they came back. No ROS."""

import time

GONE_WAIT, BACK_WAIT = 8.0, 25.0  # s
KEYS = "teleop_dashboard"  # the sender of the page's own keys
JOYSTICK = "teleop_joy"  # runs on this laptop
WINDOWS = ("teleop_rover", "teleop_rover_gui")  # started by hand, in a window


class Restarter:
    """running(): the names of the nodes that run now. end(nodes): ends programs of the stack.
    joystick: its Program here. drop_keys(): ends the sender of the page's keys. refresh():
    gives the page a new bridge: the old one may keep showing what a node said before its restart.

    Example:
        Restarter(running, link.restart_nodes, joystick, ros.drive.shut, refresh)(["brake"])
    """

    def __init__(self, running, end, joystick, drop_keys, refresh, sleep=None, clock=None):
        self._running, self._end, self._refresh = running, end, refresh
        self._joystick, self._drop_keys = joystick, drop_keys
        self._sleep, self._clock = sleep or time.sleep, clock or time.monotonic

    def __call__(self, nodes):
        """A problem in words, "" when every node that ran runs again. One that did not run stays
        off: it reads the files when it is started."""
        up = set(self._running()) & set(nodes)
        if KEYS in up:
            self._drop_keys()
        if JOYSTICK in up and self._joystick.running:
            self._joystick.stop()
            try:
                self._joystick.start(settle=3.0)
            except RuntimeError as error:
                return f"the joystick did not start again: {error}"
        by_hand = sorted(up & set(WINDOWS))
        rest = sorted(up - {KEYS, JOYSTICK, *WINDOWS})
        if rest:
            self._end(rest)
            # a node that is not seen to go may be back already, or never went: its return decides
            self._until(lambda: not set(rest) & set(self._running()), GONE_WAIT)
            if not self._until(lambda: set(rest) <= set(self._running()), BACK_WAIT):
                missing = sorted(set(rest) - set(self._running()))
                return f"did not come back: {', '.join(missing)} (press Logs on Launch)"
            self._refresh()
        if by_hand:
            return f"saved. Close and start the keyboard window again: {', '.join(by_hand)}"
        return ""

    def _until(self, true, seconds):
        end = self._clock() + seconds
        while self._clock() < end:
            if true():
                return True
            self._sleep(0.2)
        return true()
