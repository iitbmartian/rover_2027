"""When the flight recorder writes a snapshot: a new problem, at most once per holdoff."""

from rover_can_supervisor.control.driver_keeper import BRINGING_UP


class SnapshotTrigger:
    """Looks at the status rows and names a new problem: a board lost or unhealthy, a bus off, a
    driver
    that is not active, an under-voltage. Each problem triggers once, until it clears.

    A driver that is still being brought up in order (its keeper says "bringing up") counts as
    normal, however its lifecycle state reads; it is a problem once the keeper has given up or
    the driver has come up and fallen.

    A problem that appears inside the holdoff of the last snapshot waits for it, so a burst of
    faults
    gives one snapshot now and one later.

    Example:
        >>> trigger = SnapshotTrigger("can_supervisor", holdoff=5.0)
        >>> trigger.check([], 0.0) is None
        True
    """

    def __init__(self, prefix, holdoff):
        self._prefix = f"{prefix}: "
        self._holdoff = holdoff
        self._known = set()  # problems seen
        self._pending = []  # new ones waiting for the holdoff, as (key, reason)
        self._last = float("-inf")

    def check(self, rows, now):
        """The reason for a snapshot now, or None."""
        problems = {}
        for row in rows:
            name = row.name.removeprefix(self._prefix)
            if name == "overall":
                continue
            reason = self._reason(name, row)
            if reason:
                problems[name] = reason
        fresh = [(key, reason) for key, reason in problems.items() if key not in self._known]
        self._known = set(problems)
        self._pending = [p for p in self._pending if p[0] in problems]
        self._pending += [p for p in fresh if p[0] not in dict(self._pending)]
        if not self._pending or now - self._last < self._holdoff:
            return None
        self._last = now
        _, reason = self._pending.pop(0)
        return reason

    @staticmethod
    def _reason(name, row):
        first = row.message.split(":")[0].split(";")[0]
        if name.startswith("board") and row.level == "error":
            return f"{name} {first}"
        if name.startswith("bus") and SnapshotTrigger._driver_down(row):
            return f"{name} driver {row.values['driver']}"
        if name.startswith("bus") and row.level == "error":
            return f"{name} {first}"
        if name == "system" and row.level == "error":
            return f"{name} {first}"
        return ""

    @staticmethod
    def _driver_down(row):
        """The driver is not active and its keeper is not bringing it up."""
        if row.values.get("keeper") == BRINGING_UP:
            return False
        return row.values.get("driver", "active") != "active"
