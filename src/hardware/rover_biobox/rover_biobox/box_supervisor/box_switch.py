"""The steps that make one biobox the active one, as a plain state machine.

idle -> switching_off (the old box's outputs off, waiting for its state to confirm) -> connecting
(connect_box called, waiting for the reply) -> waiting_frame (the first feed frame that arrived
after the call) -> active | failed. The time is passed in, so it is tested without ROS.
"""

from dataclasses import dataclass
from enum import Enum

NO_BOX = 0
BUSY = ("switching_off", "connecting", "waiting_frame")


class SwitchAction(Enum):
    """What the node does after a tick."""

    WAIT = "wait"
    SWITCH_OFF = "switch_off"  # send both outputs off to the old box
    CONNECT = "connect"  # call connect_box for the new box
    DONE = "done"  # the switch ended: read result


@dataclass(frozen=True)
class SwitchTimeouts:
    """s each step may take."""

    confirm: float  # the old box's state after the off command
    connect: float  # the reply of connect_box
    first_frame: float  # the first new frame after the reply


@dataclass(frozen=True)
class SwitchResult:
    """How the last switch ended."""

    success: bool
    message: str
    active_box: int


class BoxSwitch:
    """Switches the active box one step per call.

    Example:
        switch = BoxSwitch(SwitchTimeouts(confirm=1.0, connect=3.0, first_frame=2.0))
        switch.start(2, now)
        switch.tick(now)  # SwitchAction.CONNECT: call connect_box, then on_connect_reply(...)
    """

    def __init__(self, timeouts):
        self._timeouts = timeouts
        self._stage = "idle"
        self._active_box = NO_BOX
        self._old_box = NO_BOX
        self._target = NO_BOX
        self._result = None
        self._pending = SwitchAction.WAIT
        self._deadline = 0.0
        self._connect_called_at = 0.0
        self._notes = []
        self._reconnect = False

    @property
    def stage(self):
        """idle, switching_off, connecting, waiting_frame, active or failed."""
        return self._stage

    @property
    def active_box(self):
        """The active box, 0 while switching or after a failed switch."""
        return self._active_box

    @property
    def target(self):
        """The box being switched to, or last switched to."""
        return self._target

    @property
    def old_box(self):
        """The box that was active when the switch started, 0: none."""
        return self._old_box

    @property
    def reconnect(self):
        """True when the switch reconnects the box that was active: its outputs stay as they are."""
        return self._reconnect

    @property
    def busy(self):
        """True while a switch runs."""
        return self._stage in BUSY

    @property
    def result(self):
        """The SwitchResult of the last switch, None before the first ends."""
        return self._result

    def start(self, box, now):
        """Begin a switch to box. The active box again is reconnected with its outputs kept.
        The caller refuses a start while busy."""
        self._target, self._result, self._notes = box, None, []
        self._reconnect = box == self._active_box
        self._old_box, self._active_box = self._active_box, NO_BOX
        if self._reconnect or self._old_box == NO_BOX:
            self._enter("connecting", SwitchAction.CONNECT, now, self._timeouts.connect)
        else:
            self._enter("switching_off", SwitchAction.SWITCH_OFF, now, self._timeouts.confirm)

    def on_state(self, box, led, peltier, now):
        """The board's state packet: the old box confirms both outputs off."""
        if self._stage == "switching_off" and box == self._old_box and not (led or peltier):
            self._enter("connecting", SwitchAction.CONNECT, now, self._timeouts.connect)

    def on_connect_reply(self, success, message, now):
        """connect_box answered."""
        if self._stage != "connecting":
            return
        if not success:
            self._finish(False, f"box {self._target}: connect refused: {message}")
            return
        self._enter("waiting_frame", SwitchAction.WAIT, now, self._timeouts.first_frame)

    def on_frame(self, arrival, now):
        """A feed frame arrived at arrival; only one newer than the connect call counts."""
        if self._stage == "waiting_frame" and arrival > self._connect_called_at:
            self._active_box = self._target
            done = "reconnected" if self._reconnect else "active"
            self._finish(True, f"box {self._target} {done}")

    def tick(self, now):
        """The next action; DONE is given once, when a switch ends."""
        if self.busy and self._pending == SwitchAction.WAIT and now >= self._deadline:
            self._time_out(now)
        action, self._pending = self._pending, SwitchAction.WAIT
        if action == SwitchAction.CONNECT:
            self._connect_called_at = now
            self._deadline = now + self._timeouts.connect
        return action

    def _time_out(self, now):
        if self._stage == "switching_off":
            self._notes.append(f"old box off not confirmed (box {self._old_box})")
            self._enter("connecting", SwitchAction.CONNECT, now, self._timeouts.connect)
        elif self._stage == "connecting":
            limit = self._timeouts.connect
            self._finish(False, f"box {self._target}: connect_box did not answer within {limit} s")
        else:
            limit = self._timeouts.first_frame
            self._finish(
                False, f"box {self._target}: no frame from box {self._target} in {limit} s"
            )

    def _enter(self, stage, action, now, timeout):
        self._stage, self._pending, self._deadline = stage, action, now + timeout

    def _finish(self, success, message):
        self._stage = "active" if success else "failed"
        text = "; ".join([message, *self._notes])
        self._result = SwitchResult(success, text, self._active_box)
        self._pending = SwitchAction.DONE
