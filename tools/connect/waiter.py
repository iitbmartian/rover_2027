"""Does a computer answer, and waiting for one that still boots."""

import socket
import time

PORT = 22
PAUSES = (1.0, 2.0, 4.0)  # s, then LAST_PAUSE each time
LAST_PAUSE = 5.0


class Waiter:
    """Tries the SSH port with growing pauses until a time limit.

    Example:
        >>> Waiter().wait("<address>", limit=120, say=print)
        True
    """

    def __init__(self, connect=socket.create_connection, clock=time.monotonic, sleep=time.sleep):
        self._connect, self._clock, self._sleep = connect, clock, sleep

    def answers(self, address, timeout=2.0) -> bool:
        try:
            self._connect((address, PORT), timeout).close()
        except OSError:
            return False
        return True

    def wait(self, address, limit, say) -> bool:
        """say(seconds waited) before each pause. False when the limit passed."""
        began, tries = self._clock(), 0
        while not self.answers(address):
            waited = self._clock() - began
            if waited >= limit:
                return False
            say(waited)
            pause = PAUSES[tries] if tries < len(PAUSES) else LAST_PAUSE
            self._sleep(min(pause, limit - waited))
            tries += 1
        return True

    @staticmethod
    def source(address) -> str:
        """The address this laptop would send from; empty without a way there. Sends nothing."""
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            try:
                probe.connect((address, PORT))
                return probe.getsockname()[0]
            except OSError:
                return ""
