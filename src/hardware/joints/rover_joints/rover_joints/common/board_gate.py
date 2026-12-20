"""Which wheels' data and commands may be used, from the boards' health reports."""


class BoardGate:
    """A wheel counts only while its board reported ready in a fresh hw/<w>/health, and for `grace`
    after it stopped to, unless the board restarted.

    Args:
        required: False lets every wheel through (a bench without board nodes).
        timeout: s after which a report no longer counts.
        grace: s a board that was ready still counts after it reports not ready.

    Example:
        gate = BoardGate(required=True, timeout=2.0)
        gate.take(msg, now)          # msg: a BoardHeartbeat
        gate.open("fl", now)
        gate.flags("fl")             # the status bits set in the newest report
    """

    def __init__(self, required, timeout, grace=0.0):
        self.required, self.timeout, self.grace = required, timeout, grace
        self._reports = {}  # board -> (ready, flags, when)
        self._lost = {}  # board -> when a ready board first reported not ready
        self._restarted = set()  # boards whose newest report says they restarted

    def take(self, msg, now):
        """A BoardHeartbeat received at `now` seconds. True in the first report of a restart.

        A board says `restarted` in every report until it runs again, which is one restart.
        """
        before = self._reports.get(msg.board)
        if msg.ready or msg.restarted == 1:
            self._lost.pop(msg.board, None)
        elif before is not None and before[0]:
            self._lost[msg.board] = now
        self._reports[msg.board] = (bool(msg.ready), frozenset(msg.flags), now)
        was = msg.board in self._restarted
        if msg.restarted == 1:
            self._restarted.add(msg.board)
        else:
            self._restarted.discard(msg.board)
        return msg.restarted == 1 and not was

    def open(self, wheel, now):
        """True while this wheel's board is ready in a report that still counts, or was until
        `grace` ago."""
        if not self.required:
            return True
        ready, _, then = self._reports.get(wheel, (False, frozenset(), None))
        if then is None or not 0.0 <= now - then <= self.timeout:
            return False
        lost = self._lost.get(wheel)
        return ready or (lost is not None and 0.0 <= now - lost < self.grace)

    def flags(self, wheel):
        """The status bits of the newest report of this wheel, empty before any."""
        return self._reports.get(wheel, (False, frozenset(), None))[1]
