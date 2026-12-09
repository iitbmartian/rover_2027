DRIVE_KEYS = ("w", "a", "s", "d")


class KeyState:
    """Which keys the window holds, with the autorepeat debounce.

    A KeyRelease is held pending, so an autorepeat KeyPress right after it cancels it. A key that
    was force stopped while held is ignored until it is really released.

    Example:
        >>> keys = KeyState(lambda ms, fn, key: key, lambda timer: None, lambda: 250)
        >>> keys.press("w")
        >>> keys.down["w"]
        True
    """

    def __init__(self, after, after_cancel, debounce_ms, keys=DRIVE_KEYS):
        self._after, self._after_cancel, self._debounce_ms = after, after_cancel, debounce_ms
        self._motion = tuple(keys)  # the keys that move something, and so are dropped on a stop
        self.down = {k: False for k in (*self._motion, "shift")}
        self._pending = {}  # key -> timer id, a pending "maybe released"
        self._suppressed = set()

    def _cancel(self, key):
        timer = self._pending.pop(key, None)
        if timer is not None:
            self._after_cancel(timer)

    def press(self, key):
        """A KeyPress, also an autorepeat one."""
        self._cancel(key)
        if key not in self._suppressed:
            self.down[key] = True

    def release(self, key):
        """A KeyRelease, confirmed after the debounce time."""
        self._pending[key] = self._after(self._debounce_ms(), self.confirm_release, key)

    def confirm_release(self, key):
        """The key is really up."""
        self._pending.pop(key, None)
        self.down[key] = False
        self._suppressed.discard(key)

    def clear_motion_keys(self):
        """Space, mode and context switches and e-stop: stop moving now.

        A key that is still held (and so still autorepeating) must not resume moving, so it is
        ignored until it is really released. A key that is not held works at its next press.
        """
        for key in self._motion:
            if self.down[key] or key in self._pending:
                self._suppressed.add(key)
            self.down[key] = False
            self._cancel(key)

    def clear_all(self):
        """Focus lost: no release can be trusted to arrive, so everything is up."""
        for key in list(self._pending):
            self._cancel(key)
        self._suppressed.clear()
        for key in self.down:
            self.down[key] = False
