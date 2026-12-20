"""How old the newest sample of each board is, and whether a stamp can be trusted."""


class DataAge:
    """Tells for each key (a wheel) whether its samples arrive and are usable.

    A sample is accepted when its stamp is within `max_offset` of the node clock. A key is stale
    when its newest accepted sample is older than `timeout`, or when none was accepted yet.

    Example:
        age = DataAge(max_offset=0.5, timeout=0.15)
        age.heard("fl")                 # something came from the board
        if age.accepts(stamp, now):     # seconds
            age.accepted("fl", now)
        age.stale("fl", now)
    """

    def __init__(self, max_offset, timeout):
        self.max_offset, self.timeout = max_offset, timeout
        self._heard = set()
        self._accepted = {}

    def heard(self, key):
        """Something arrived from this key, whatever its stamp."""
        self._heard.add(key)

    def has_heard(self, key):
        """Whether anything arrived from this key since the start."""
        return key in self._heard

    def accepts(self, stamp, now):
        """Whether a sample stamped `stamp` is near enough to the clock to act on."""
        return abs(now - stamp) <= self.max_offset

    def accepted(self, key, now):
        """A usable sample of this key arrived at `now`."""
        self._accepted[key] = now

    def stale(self, key, now):
        """True while no accepted sample of this key is newer than the timeout."""
        then = self._accepted.get(key)
        return then is None or not 0.0 <= now - then <= self.timeout
