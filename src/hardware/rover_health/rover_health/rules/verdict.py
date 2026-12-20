"""Levels, problems, and the one state a list of problems comes down to. Plain Python, no ROS."""

import math
from dataclasses import dataclass

OK, WARN, ERROR, STALE = "ok", "warn", "error", "stale"
RANK = {OK: 0, STALE: 0, WARN: 1, ERROR: 2}
NOT_AVAILABLE = "not_available"


@dataclass(frozen=True)
class Problem:
    """One thing that is wrong: its state, its level, why in words, and the part it belongs to.

    Example:
        Problem("hot", "warn", "box temperature 52.0 degC over 50.0 degC", "power_box")
    """

    state: str
    level: str
    reason: str
    part: str = ""


@dataclass(frozen=True)
class Verdict:
    """The state of a domain, its level (ok, warn, error) and why, in words.

    Example:
        >>> Verdicts.pick([Problem("hot", WARN, "cpu 72 degC")], ("hot",)).state
        'hot'
    """

    state: str
    level: str
    reason: str


@dataclass(frozen=True)
class Row:
    """One status of a diagnostic array: a name, a level, a message and text values.

    Example:
        Row("health/computers", "ok", "all readings inside their limits", {"state": "ok"})
    """

    name: str
    level: str
    message: str
    values: dict


class Verdicts:
    """Picks the state of a list of problems. Holds no state."""

    @staticmethod
    def pick(problems, order, ok_state="ok", ok_reason=""):
        """The worst level names the state; at equal level the earlier name in `order` does.

        The reasons of every problem are joined, the one of the named state first, so the cause
        upstream shows beside the symptom. No problem gives `ok_state`.
        """
        if not problems:
            return Verdict(ok_state, OK, ok_reason)

        def key(problem):
            known = problem.state in order
            return (-RANK[problem.level], order.index(problem.state) if known else len(order))

        ranked = sorted(problems, key=key)
        return Verdict(ranked[0].state, ranked[0].level, "; ".join(p.reason for p in ranked))

    @staticmethod
    def worst(levels):
        """The worst of some levels, ok for none. stale counts as ok."""
        return max(levels, key=RANK.__getitem__, default=OK)


def show(value, form):
    """A number as text in `form` (such as '.1f'), or not_available when it is not a number."""
    if value is None or math.isnan(value):
        return NOT_AVAILABLE
    return format(value, form)
