"""The second layer behind the board's own end stops: no steering duty into a pressed switch."""

NOT_REPORTED = -1  # what the board sends for a switch it does not have


class LimitGuard:
    """Cuts the final steering duty (after cmd_sign, as the board gets it) that turns into a
    pressed end stop. The wheel boards drive in direction 1 for a positive duty and in direction 0
    for a negative or zero one: limit1 is the end stop of direction 0, so it blocks a negative
    duty, and limit2 blocks a positive one. A duty away from the switch passes. A switch that is
    not reported (-1) blocks nothing. This depends on each switch being wired to its own
    direction: check it with the wheels lifted. Holds no state.

    Example:
        >>> LimitGuard.apply(-0.3, limit1=1, limit2=0)
        (0.0, 'limit1 pressed: the negative duty is cut')
        >>> LimitGuard.apply(0.3, limit1=1, limit2=0)
        (0.3, '')
    """

    @staticmethod
    def apply(duty, limit1, limit2):
        """(the duty to send, the words for the joint health, empty when nothing was cut)."""
        if limit1 == 1 and duty < 0.0:
            return 0.0, "limit1 pressed: the negative duty is cut"
        if limit2 == 1 and duty > 0.0:
            return 0.0, "limit2 pressed: the positive duty is cut"
        return duty, ""
