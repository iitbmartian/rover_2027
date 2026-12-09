"""What a control request addresses, and the one answer it gets back."""

from dataclasses import dataclass

ACTIONS = ("start", "stop", "restart", "status")


@dataclass(frozen=True)
class Forward:
    """One call to the manager of a bus: its whole stack (no boards) or some boards.

    Example:
        >>> Forward("drive", ("fr",)).bus
        'drive'
    """

    bus: str
    boards: tuple = ()


@dataclass(frozen=True)
class CommandPlan:
    """The calls a request needs, in bus order, or the reason it is refused.

    Example:
        >>> CommandPlan("stop", (Forward("drive"),), ("drive",)).whole
        ('drive',)
    """

    action: str
    forwards: tuple  # of Forward
    whole: tuple  # buses whose whole stack is addressed
    error: str = ""


class CommandPlanner:
    """Turns an action, boards and a bus into a CommandPlan.

    Example:
        >>> planner = CommandPlanner({"drive": ("fr", "fl"), "payload": ("wrist",)})
        >>> [(f.bus, f.boards) for f in planner.plan("stop", ["wrist"], "").forwards]
        [('payload', ('wrist',))]
    """

    def __init__(self, boards_of_bus):
        self._boards = dict(boards_of_bus)  # bus -> board names

    def plan(self, action, boards, bus):
        """The plan for `action` on `boards` (none: the whole stack) of `bus` (none: every bus)."""
        error = self._refusal(action, boards, bus)
        if error:
            return CommandPlan(action, (), (), error)
        if boards:
            grouped = [
                (b, tuple(n for n in names if n in boards)) for b, names in self._boards.items()
            ]
            return CommandPlan(action, tuple(Forward(b, n) for b, n in grouped if n), ())
        wanted = [bus] if bus else list(self._boards)
        return CommandPlan(action, tuple(Forward(b) for b in wanted), tuple(wanted))

    def _refusal(self, action, boards, bus):
        every = [n for names in self._boards.values() for n in names]
        if action not in ACTIONS:
            return f"action must be start, stop, restart or status, got {action}"
        if bus and bus not in self._boards:
            return f"unknown bus {bus}, buses are {', '.join(self._boards)}"
        for name in boards:
            if name not in every:
                return f"unknown board {name}, boards are {', '.join(every)}"
            home = next(b for b, names in self._boards.items() if name in names)
            if bus and home != bus:
                return f"board {name} is on {home}, not on {bus}"
        return ""


def combine(results):
    """One answer from the answers of the managers, (bus, success, text) each.

    Returns (success, text): one line per bus, a success when every call succeeded.

    >>> combine([("drive", True, "done")])
    (True, 'can0: done')
    """
    if not results:
        return False, "no bus to ask"
    lines = [f"{bus}: {text.strip()}" for bus, _, text in results]
    return all(ok for _, ok, _ in results), "\n".join(lines)
