"""Driving from a terminal, which sends no key release."""

KEYS = {"w": "forward", "s": "back", "a": "left", "d": "right"}
HOLD = 0.3  # s the rover keeps driving after the last repeat of a key


class DriveKeys:
    """Keys held, as far as a terminal tells: a key counts as held for 0.3 s after its last repeat.

    send(names) takes the held keys, like DriveSession.hold: each tick while a key is held, and
    once with none when the last one lapsed.

    Example:
        >>> keys = DriveKeys(send, clock)
        >>> keys.press("w")      # send(["forward"])
        >>> keys.tick()          # 0.3 s later: send([])
    """

    def __init__(self, send, clock, hold=HOLD):
        self._send, self._clock, self._hold = send, clock, hold
        self._seen = {}  # name -> time of its last repeat
        self._sending = False

    @property
    def held(self) -> tuple:
        now = self._clock()
        return tuple(sorted(n for n, seen in self._seen.items() if now - seen <= self._hold))

    def press(self, key) -> bool:
        """A key event (the first or a repeat). False when the key drives nothing."""
        name = KEYS.get(key)
        if name is None:
            return False
        self._seen[name] = self._clock()
        self.tick()
        return True

    def tick(self):
        """Call about 20 times a second while the panel is open."""
        held = self.held
        if held:
            self._send(list(held))
            self._sending = True
        elif self._sending:
            self._seen.clear()
            self._sending = False
            self._send([])

    def stop(self):
        """Let go of everything now, as leaving the screen does."""
        self._seen.clear()
        if self._sending:
            self._sending = False
            self._send([])
