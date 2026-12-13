"""The next lifecycle step of one driver: bring it up, bring a fallen one back, respect a stop."""

from dataclasses import dataclass

STARTING, UP, STOPPED, GAVE_UP = "starting", "up", "stopped", "gave up"
BRINGING_UP = "bringing up"  # the note of a driver in its starting phase


@dataclass(frozen=True)
class KeeperOptions:
    """Settings of every DriverKeeper, from configs/can/supervisor.yaml.

    Example:
        >>> KeeperOptions(True, 2.0, 5, 10.0).recover
        True
    """

    recover: bool  # bring a driver that fell back up
    recover_after: float  # s a driver stays down before this, and between two tries
    max_retries: int  # failed steps in a row before it gives up
    confirm_timeout: float  # s an active driver may wait for its manager to hear it


class DriverKeeper:
    """Decides, from the driver's lifecycle state, which step comes next. Sends nothing itself.

    The phases: starting (brought up at launch), up (was active, a fall is recovered), stopped (a
    stop was commanded through the supervisor: never undone) and gave up (too many failed steps).
    A driver found `inactive` is left alone, since somebody deactivated it (a supervisor that
    restarts meets a stopped driver this way); only an `inactive` left by the keeper's own
    configure, or an `unconfigured` one, is brought back.
    Times are seconds of any steady clock, passed in.

    Example:
        >>> keeper = DriverKeeper(KeeperOptions(True, 2.0, 5, 10.0))
        >>> keeper.decide(0.0, "unconfigured", 0.0, confirmed=False, may_start=True)
        'configure'
    """

    def __init__(self, options):
        self._options = options
        self._phase = STARTING
        self._pending = None
        self._held = False
        self._retries = 0
        self._falls = None  # when the driver was first seen down after being up
        self._own_inactive = False  # inactive by the keeper's configure, or a start is wanted
        self._left_alone = False  # found inactive at the start: somebody stopped it
        self._done_at = float("-inf")
        self._not_before = float("-inf")
        self._active_at = None

    @property
    def phase(self):
        """starting, up, stopped or gave up."""
        return self._phase

    @property
    def note(self):
        """What the keeper does with the driver, in words; empty when nothing special."""
        if self._phase == STARTING:
            return BRINGING_UP
        if self._phase == STOPPED:
            return "left inactive" if self._left_alone else "stopped by command"
        if self._phase == GAVE_UP:
            return f"gave up after {self._retries} tries"
        if self._retries:
            return f"recovering, try {self._retries + 1} of {self._options.max_retries}"
        return ""

    def hold(self, on):
        """A command is running on this driver: decide nothing meanwhile."""
        self._held = on

    def stop_on_purpose(self):
        """A stop was commanded: the driver stays down until a start is commanded."""
        self._phase = STOPPED
        self._left_alone = False

    def start_wanted(self):
        """A start or restart was commanded: bring the driver up, with fresh tries."""
        self._phase = STARTING
        self._left_alone = False
        self._own_inactive = True  # an inactive driver is to be activated now
        self._retries = 0
        self._not_before = float("-inf")
        self._active_at = None

    def decide(self, now, state, state_time, confirmed, may_start):
        """The step to take, `configure` or `activate`, or None.

        state is the driver's lifecycle label read at state_time, confirmed whether its manager
        hears
        it, may_start whether the buses before it are up. At most one step runs at a time: report
        its end with done.
        """
        if self._held or self._pending or self._phase in (STOPPED, GAVE_UP):
            return None
        if state_time < self._done_at or now < self._not_before:
            return None
        if state == "active":
            self._on_active(now, confirmed)
            return None
        if state not in ("unconfigured", "inactive") or not self._may_act(now, state, may_start):
            return None
        self._pending = "configure" if state == "unconfigured" else "activate"
        return self._pending

    def done(self, step, ok, now):
        """The step ended, with success or not."""
        self._pending = None
        self._done_at = now
        if ok:
            self._own_inactive = step == "configure"
            return
        self._retries += 1
        self._not_before = now + self._options.recover_after
        if self._retries >= self._options.max_retries:
            self._phase = GAVE_UP

    def _on_active(self, now, confirmed):
        self._falls = None
        self._own_inactive = False
        self._retries = 0
        if self._phase != STARTING:
            return
        if self._active_at is None:
            self._active_at = now
        if confirmed or now - self._active_at >= self._options.confirm_timeout:
            self._phase = UP

    def _may_act(self, now, state, may_start):
        if state == "inactive" and not self._own_inactive:  # somebody deactivated it
            if self._phase == STARTING:
                self._phase, self._left_alone = STOPPED, True
            return False
        if self._phase == STARTING:
            return may_start
        if not self._options.recover:
            return False
        if self._falls is None:
            self._falls = now
        return now - self._falls >= self._options.recover_after
