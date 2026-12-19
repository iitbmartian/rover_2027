"""Changes the arm mode on request and answers with the reason. No ROS."""

from dataclasses import dataclass


@dataclass(frozen=True)
class ArmModeAnswer:
    """The reply to one request, made by ArmModeSwitch.request."""

    success: bool  # the mode is in use now
    changed: bool  # the arm moved to another mode
    message: str


class ArmModeSwitch:
    """The arm mode in use, out of the modes on offer.

    A ValueError at construction for no modes or a start mode that is not on offer.

    Example:
        >>> switch = ArmModeSwitch(("joint", "ik"), "joint")
        >>> switch.request("ik").message
        'arm mode ik'
        >>> switch.request("fly").success
        False
    """

    def __init__(self, modes, start):
        self._modes = tuple(modes)
        if not self._modes:
            raise ValueError("no arm modes: set modes")
        if start not in self._modes:
            raise ValueError(f"start mode '{start}' is not one of {', '.join(self._modes)}")
        self._mode = start

    @property
    def mode(self):
        """The arm mode in use."""
        return self._mode

    @property
    def modes(self):
        """The modes on offer, in the order an operator steps through them."""
        return self._modes

    def request(self, name):
        """Switch to `name`. A refusal leaves the mode as it was."""
        if name not in self._modes:
            known = ", ".join(self._modes)
            return ArmModeAnswer(False, False, f"unknown arm mode '{name}', not one of {known}")
        if name == self._mode:
            return ArmModeAnswer(True, False, f"arm mode already {name}")
        self._mode = name
        return ArmModeAnswer(True, True, f"arm mode {name}")
