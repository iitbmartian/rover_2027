class IdleGate:
    """Ends an idle stream, so a mux can hand over.

    Idle means the operator is not engaged and the command is zero. The first idle_zeros of those
    still pass, then nothing until the operator engages or the command is not zero.

    Example:
        >>> gate = IdleGate(1)
        >>> [gate.passes(engaged=False, moving=False) for _ in range(2)]
        [True, False]
    """

    def __init__(self, idle_zeros):
        self._idle_zeros = idle_zeros
        self._idle_sent = 0

    def restart(self):
        """Let idle_zeros more zeros pass, as after a command that moved."""
        self._idle_sent = 0

    def passes(self, engaged, moving):
        """Whether this command is to be sent."""
        if engaged or moving:
            self._idle_sent = 0
            return True
        if self._idle_sent >= self._idle_zeros:
            return False
        self._idle_sent += 1
        return True
