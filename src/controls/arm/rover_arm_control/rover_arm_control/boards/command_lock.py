"""When an arm board may be sent a motion command: the brake, the wait for a zero and the age."""

from enum import Enum


class Verdict(Enum):
    """What to do with one command."""

    SEND = "send"  # the command goes on
    STOP = "stop"  # the brake is engaged: send a stop instead
    WAIT_ZERO = "wait_zero"  # refused: a zero command has to come first
    STALE = "stale"  # refused: stamped too long ago


class CommandLock:
    """Holds one board's commands back after the start, a brake or a lost board, until a zero
    command comes, and refuses a command that is older than max_command_age.

    A zero command is always obeyed. A command without a stamp is not too old. A command that is
    too old never ends the wait for a zero.

    Example:
        >>> lock = CommandLock(require_zero_after_stop=True, max_command_age=0.5)
        >>> lock.check(zero=False, age=0.0).name
        'WAIT_ZERO'
        >>> lock.check(zero=True, age=0.0).name
        'SEND'
        >>> lock.check(zero=False, age=0.6).name
        'STALE'
        >>> lock.brake(True)
        >>> lock.check(zero=False, age=0.0).name
        'STOP'
    """

    def __init__(self, require_zero_after_stop, max_command_age):
        self.require_zero_after_stop = require_zero_after_stop
        self.max_command_age = max_command_age  # s, 0: no age check
        self._engaged = False
        self._waiting = require_zero_after_stop

    @property
    def stopped(self):
        """True while the brake is engaged."""
        return self._engaged

    def configure(self, require_zero_after_stop, max_command_age):
        """New lock values. Turning the wait off ends a wait that is running."""
        self.require_zero_after_stop = require_zero_after_stop
        self.max_command_age = max_command_age
        if not require_zero_after_stop:
            self._waiting = False

    def brake(self, engaged):
        """The brake changed. Engaging it starts the wait for a zero."""
        if engaged:
            self.need_zero()
        self._engaged = engaged

    def need_zero(self):
        """The next motion command has to follow a zero: the board was lost."""
        self._waiting = self.require_zero_after_stop

    def check(self, zero, age):
        """The verdict on a command. zero: it is a stop command. age: s since its stamp, or None."""
        if self._engaged:
            self.need_zero()
            return Verdict.STOP
        too_old = age is not None and self.max_command_age > 0.0 and age > self.max_command_age
        if too_old and not zero:
            return Verdict.STALE
        if zero:
            self._waiting = False
        return Verdict.WAIT_ZERO if self._waiting else Verdict.SEND
