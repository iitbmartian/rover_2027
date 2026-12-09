"""Changes the steering mode of the solver on request and answers with the reason. No ROS."""

from dataclasses import dataclass


@dataclass(frozen=True)
class ModeAnswer:
    """The reply to one request.

    Example:
        ModeAnswer(True, True, "steer mode crab")
    """

    success: bool  # the mode is in use now
    changed: bool  # the solver moved to another mode
    message: str


class ModeSwitch:
    """The one place a steering mode changes. The solver keeps its own refusal of a bad name.

    Example:
        answer = ModeSwitch(solver, registry).request("crab")
    """

    def __init__(self, solver, registry):
        self._solver = solver
        self._registry = registry

    def request(self, name):
        """Switch to a mode of the registry. A refusal leaves the mode as it was."""
        try:
            mode = self._registry.canonical(name)
            if mode == self._solver.mode:
                return ModeAnswer(True, False, f"steer mode already {mode}")
            self._solver.set_mode(mode)
        except ValueError as problem:
            return ModeAnswer(False, False, str(problem))
        return ModeAnswer(True, True, f"steer mode {mode}")
