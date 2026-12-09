"""What one bus shows at a time, from the last CanHealth and the last lifecycle answer."""

from rover_can_supervisor.status.readings import BusReading


class BusTracker:
    """Remembers the last health report and driver state of one bus and judges their age.

    A report older than manager_timeout means a silent manager, a state older than state_timeout a
    driver that does not answer. Times are seconds of any steady clock, passed in.

    Example:
        >>> tracker = BusTracker(
        ...     watch, 3.0, 2.0, start=0.0, manager_expected=True)  # doctest: +SKIP
        >>> tracker.take_driver_state("active", 1.0)  # doctest: +SKIP
        >>> tracker.reading(1.5).driver_state  # doctest: +SKIP
        'active'
    """

    def __init__(self, watch, manager_timeout, state_timeout, start, manager_expected):
        self._watch = watch
        self._manager_timeout = manager_timeout
        self._state_timeout = state_timeout
        self._start = start
        self._manager_expected = manager_expected
        self._health = None
        self._health_time = None
        self._state = None
        self._state_time = None

    @property
    def state_time(self):
        """When the driver last answered, minus infinity before the first answer."""
        return float("-inf") if self._state_time is None else self._state_time

    def take_health(self, reading, now):
        """A CanHealth of the manager, as a HealthReading, arrived."""
        self._health = reading
        self._health_time = now

    def take_driver_state(self, label, now):
        """The driver answered GetState with this lifecycle label."""
        self._state = label
        self._state_time = now

    def confirmed(self, now):
        """True when the manager hears the driver (or no manager is expected)."""
        if not self._manager_expected:
            return True
        return self._manager_alive(now) and self._health.driver_alive

    def reading(self, now, note="", reports=()):
        """The BusReading at `now`."""
        alive = self._manager_alive(now)
        return BusReading(
            bus=self._watch.bus,
            interface=self._watch.interface,
            driver_state=self._driver_state(now),
            manager=self._manager(now, alive),
            health=self._health if alive else None,
            boards=self._watch.boards,
            note=note,
            reports=tuple(reports),
            driver_node=self._watch.driver,
            manager_node=self._watch.manager,
        )

    def _manager_alive(self, now):
        return self._health_time is not None and now - self._health_time <= self._manager_timeout

    def _manager(self, now, alive):
        if not self._manager_expected:
            return "off"
        if alive:
            return "alive"
        return (
            "waiting" if self._waiting(now, self._health_time, self._manager_timeout) else "silent"
        )

    def _driver_state(self, now):
        if self._state_time is not None and now - self._state_time <= self._state_timeout:
            return self._state
        return (
            "waiting" if self._waiting(now, self._state_time, self._state_timeout) else "no answer"
        )

    def _waiting(self, now, last, timeout):
        """Nothing was ever heard, and the start is younger than the timeout."""
        return last is None and now - self._start <= timeout
