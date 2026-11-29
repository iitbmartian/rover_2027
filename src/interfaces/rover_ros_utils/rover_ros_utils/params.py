"""Refuse parameter values that would make a node misbehave, at start and while it runs."""

import math

from rcl_interfaces.msg import SetParametersResult


def problem(name, value, signed, positive):
    """What is wrong with a numeric value, or None."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    if not math.isfinite(value):
        return f"parameter {name} must be a finite number, got {value}"
    if name in positive and not value > 0:
        return f"parameter {name} must be greater than zero, got {value}"
    if name not in signed and value < 0:
        return f"parameter {name} must not be negative, got {value}"
    return None


def guard_parameters(node, names, signed=(), positive=(), fixed=()):
    """Check the declared parameters now, and every later change to them.

    Numbers must be finite and not negative. signed names may be negative, positive names must be
    above zero, fixed names are only read at start, so changing them is refused.
    """
    for name in names:
        why = problem(name, node.get_parameter(name).value, signed, positive)
        if why:
            raise ValueError(why)

    def on_set(parameters):
        for p in parameters:
            if p.name in fixed:
                why = f"parameter {p.name} is only read at start"
            elif p.name in names:
                why = problem(p.name, p.value, signed, positive)
            else:
                why = None
            if why:
                return SetParametersResult(successful=False, reason=why)
        return SetParametersResult(successful=True)

    node.add_on_set_parameters_callback(on_set)
