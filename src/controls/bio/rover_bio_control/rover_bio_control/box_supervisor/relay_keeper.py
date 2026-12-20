"""The LED and Peltier of the active biobox: what is wanted, what the board says, what to send.

The board switches the Peltier off 10 s (command_timeout) after the last "on", so while it is
wanted the "on" is repeated. The LED has no timeout and is sent only when it changes. Plain
Python, the time is passed in, so it is tested without ROS.
"""

from dataclasses import dataclass

NO_BOX = 0


@dataclass(frozen=True)
class Outputs:
    """The two outputs of a biobox; True is on."""

    led: bool = False
    peltier: bool = False


@dataclass(frozen=True)
class RelayCommand:
    """One relay_commands message to send now."""

    box: int
    led: bool
    peltier: bool


class RelayKeeper:
    """Keeps the wanted outputs of one box and the board's last state of them.

    repeat_period: s between two Peltier "on" commands (command_timeout / 4).
    max_on_time: s after which a wanted Peltier is switched off.
    confirm_timeout: s within which the board answers a sent command with its state; a silent
    board leaves the outputs unconfirmed, whatever its last state said.

    Example:
        keeper = RelayKeeper(2.5, 600.0, 1.0)
        keeper.set_box(1, now=0.0)
        keeper.request(1, led=False, peltier=True, now=0.0)
        keeper.tick(0.0)  # RelayCommand(1, False, True), then again every 2.5 s
    """

    def __init__(self, repeat_period, max_on_time, confirm_timeout):
        self._repeat_period = repeat_period
        self._max_on_time = max_on_time
        self._confirm_timeout = confirm_timeout
        self.set_box(NO_BOX, 0.0)

    @property
    def box(self):
        """The box the outputs belong to, 0: none."""
        return self._box

    @property
    def wanted(self):
        """The outputs asked for."""
        return self._wanted

    @property
    def board(self):
        """The outputs the board last reported, None before its first state."""
        return self._board

    @property
    def confirmed(self):
        """True when the board's state equals the wanted state, and the board answered the
        last command sent within confirm_timeout."""
        return self._board == self._wanted and not self._silent

    def unconfirmed_for(self, now):
        """s since the board's state last stopped matching the wanted state, 0.0 when it matches."""
        return 0.0 if self.confirmed else now - self._unconfirmed_since

    def set_box(self, box, now):
        """Follow a new box (0: none) from now. Its outputs are wanted off, sent first."""
        self._box = box
        self._wanted = Outputs()
        self._board = None
        self._send_now = box != NO_BOX
        self._last_sent = None
        self._peltier_on_since = None
        self._unconfirmed_since = now
        self._answered = True
        self._silent = False

    def request(self, box, led, peltier, now):
        """Want these outputs on box. None when taken, else why it was refused."""
        if box == NO_BOX or box != self._box:
            return f"request for box {box} ignored: the active box is {self._box}"
        self._want(Outputs(bool(led), bool(peltier)), now)
        return None

    def all_off(self, now):
        """Want both outputs off, and send that even when it is wanted already."""
        self._want(Outputs(), now)
        self._send_now = self._box != NO_BOX

    def on_state(self, box, led, peltier, now):
        """The board's state packet; a state of another box is ignored."""
        if box != self._box:
            return
        was_confirmed = self.confirmed
        self._board = Outputs(bool(led), bool(peltier))
        self._answered, self._silent = True, False
        if was_confirmed and not self.confirmed:
            self._unconfirmed_since = now

    def tick(self, now):
        """The command to send now, or None."""
        if self._box == NO_BOX:
            return None
        if self._peltier_ran_out(now):
            self._want(Outputs(self._wanted.led, False), now)
        self._check_answer(now)
        if self._send_now or self._peltier_repeat_due(now):
            self._send_now = False
            self._last_sent = now
            self._answered = False
            return RelayCommand(self._box, self._wanted.led, self._wanted.peltier)
        return None

    def _check_answer(self, now):
        late = not self._answered and now - self._last_sent >= self._confirm_timeout - 1e-9
        if late and not self._silent:
            if self.confirmed:
                self._unconfirmed_since = self._last_sent
            self._silent = True

    def _want(self, outputs, now):
        if outputs == self._wanted:
            return
        if outputs.peltier and not self._wanted.peltier:
            self._peltier_on_since = now
        was_confirmed = self.confirmed
        self._wanted = outputs
        self._send_now = True
        if was_confirmed or not self.confirmed:
            self._unconfirmed_since = now

    def _peltier_ran_out(self, now):
        return self._wanted.peltier and now - self._peltier_on_since >= self._max_on_time

    def _peltier_repeat_due(self, now):
        return self._wanted.peltier and now - self._last_sent >= self._repeat_period - 1e-9
