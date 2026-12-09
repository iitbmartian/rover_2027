class CentreGate:
    """Holds a context at zero after a switch until its input is centred once.

    A stick still pushed or a key still held when the operator changes between drive and arm
    does not move the new context.

    Example:
        >>> gate = CentreGate()
        >>> gate.close()
        >>> gate.passes(centred=False)
        False
        >>> gate.passes(centred=True)
        True
        >>> gate.passes(centred=False)
        True
    """

    def __init__(self):
        self._open = True

    def close(self):
        """Wait for centred input again."""
        self._open = False

    def passes(self, centred):
        """Whether the input may move the context now. `centred`: nothing is pushed or held."""
        self._open = self._open or centred
        return self._open
