"""When to send a command: new data at once, never closer than a minimum spacing, and a periodic
repeat while no new data comes. Times are seconds of the caller's clock.
"""


class SendPacer:
    """The caller sends, then calls sent(). Its one timer fires at due.

    min_interval  smallest spacing of two sends of new data
    period        spacing of the repeats
    repeat_after  silence after a send of new data before the first repeat

    Example:
        pacer = SendPacer(min_interval=0.008, period=0.01, repeat_after=0.02)
        if pacer.offer(now):  # a new effort arrived
            send(effort)
            pacer.sent(now)
        # else it waits: the timer fires at pacer.due and sends the newest effort
    """

    def __init__(self, min_interval, period, repeat_after):
        self.min_interval, self.period, self.repeat_after = min_interval, period, repeat_after
        self.last = None  # time of the last send
        self.due = None  # when the timer has to send
        self.pending = False  # new data waits for the end of the spacing

    def configure(self, min_interval, period, repeat_after):
        """New spacings while the pacer runs; the last send and the pending data stay."""
        self.min_interval, self.period, self.repeat_after = min_interval, period, repeat_after

    def offer(self, now):
        """New data. True: send it now. Else it waits and goes out, with anything newer, at due."""
        # a clock that jumped back (now before last) holds nothing up
        if self.last is None or not 0.0 <= now - self.last < self.min_interval:
            return True
        if not self.pending:
            self.pending = True
            self.due = self.last + self.min_interval
        return False

    def expired(self, now):
        """The timer fired. False for a stale firing, before due."""
        if self.due is None or self.last is None or now < self.last:
            return True
        return now >= self.due

    def sent(self, now, repeat=False):
        """A send happened. repeat: it carried nothing new."""
        if not repeat:
            self.due = now + self.repeat_after
        elif self.due is not None and 0.0 <= now - self.due < self.period:
            self.due += self.period  # keeps the phase, a late firing does not add up
        else:
            self.due = now + self.period
        self.last = now
        self.pending = False

    def wait(self, now):
        """Seconds from now to due, never zero (a timer period)."""
        return max(1e-4, self.due - now)
