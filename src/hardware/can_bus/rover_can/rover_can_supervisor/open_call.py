"""One service call that may stay unanswered: a request lost in discovery must not block forever."""


class OpenCall:
    """The call a client has sent and not had answered, with a limit on how long it stays open.

    A request sent just after a service is discovered can be lost, and its future then never ends.
    Whoever waits for it would wait forever, so the call is dropped after `limit` seconds and a
    new one may be sent. Times are seconds of any steady clock, passed in.

    Example:
        >>> call = OpenCall(2.0)
        >>> call.start("future", 0.0, lambda late: None)
        >>> call.expire(1.0), call.expire(2.5), call.is_open
        (False, True, False)
    """

    def __init__(self, limit):
        self._limit = limit
        self._future = None
        self._since = 0.0
        self._on_lapse = None

    @property
    def is_open(self):
        """Whether a call was started and still waits for its answer."""
        return self._future is not None

    def start(self, future, now, on_lapse):
        """A call was sent; on_lapse(future) runs if it is dropped for taking too long."""
        self._future, self._since, self._on_lapse = future, now, on_lapse

    def finish(self, future):
        """The call answered. False when it was dropped meanwhile: its answer is to be ignored."""
        if future is not self._future:
            return False
        self._future = None
        return True

    def expire(self, now):
        """Drops the call open longer than the limit; True when one was dropped."""
        if self._future is None or now - self._since <= self._limit:
            return False
        late, on_lapse = self._future, self._on_lapse
        self._future = None
        on_lapse(late)
        return True
