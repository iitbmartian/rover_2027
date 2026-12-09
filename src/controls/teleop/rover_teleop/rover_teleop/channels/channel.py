from typing import Protocol


class Channel(Protocol):
    """One command output of a context.

    Example:
        class HornChannel:
            def stop(self): ...
    """

    def stop(self):
        """Send what ends this output's effect: a zero for motion, nothing for a state."""
