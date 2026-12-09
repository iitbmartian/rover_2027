class ContextSwitch:
    """Which context the operator controls: the first of the names at start, then in a ring.

    Example:
        >>> switch = ContextSwitch(("drive", "arm"))
        >>> switch.current
        'drive'
        >>> switch.step()
        'arm'
        >>> switch.step()
        'drive'
    """

    def __init__(self, names):
        if not names:
            raise ValueError("a context switch needs at least one context")
        self._names = tuple(names)
        self._index = 0

    @property
    def current(self):
        """The context in use."""
        return self._names[self._index]

    def step(self):
        """Move to the next context, wrapping round, and return it."""
        self._index = (self._index + 1) % len(self._names)
        return self.current
