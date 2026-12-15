"""Node parameters: declare and read, groups from a file, refuse values that would break a node."""

import math

from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult

# every node that takes groups from a file is created with these
OVERRIDABLE = {
    "allow_undeclared_parameters": True,
    "automatically_declare_parameters_from_overrides": True,
}


class NodeParameters:
    """Reads and checks the parameters of a node. Holds no state.

    Example:
        >>> NodeParameters.problem("rate", -1.0, signed=(), positive=())
        'parameter rate must not be negative, got -1.0'
    """

    @staticmethod
    def problem(name, value, signed, positive):
        """What is wrong with a numeric value, or None."""
        if isinstance(value, bool) or not isinstance(value, int | float):
            return None
        if not math.isfinite(value):
            return f"parameter {name} must be a finite number, got {value}"
        if name in positive and not value > 0:
            return f"parameter {name} must be greater than zero, got {value}"
        if name not in signed and value < 0:
            return f"parameter {name} must not be negative, got {value}"
        return None

    @staticmethod
    def guard(node, names, signed=(), positive=(), fixed=()):
        """Check the declared parameters now, and every later change to them.

        Numbers must be finite and not negative. signed names may be negative, positive names must
        be above zero, fixed names are only read at start, so changing them is refused.
        """
        for name in names:
            why = NodeParameters.problem(name, node.get_parameter(name).value, signed, positive)
            if why:
                raise ValueError(why)

        def on_set(parameters):
            for p in parameters:
                if p.name in fixed:
                    why = f"parameter {p.name} is only read at start"
                elif p.name in names:
                    why = NodeParameters.problem(p.name, p.value, signed, positive)
                else:
                    why = None
                if why:
                    return SetParametersResult(successful=False, reason=why)
            return SetParametersResult(successful=True)

        node.add_on_set_parameters_callback(on_set)

    @staticmethod
    def at_start(node, names):
        """The names a node reads at start only: all of them, or none for a node that sets
        TAKES_CHANGES because it takes every change itself (live or restart)."""
        return () if getattr(node, "TAKES_CHANGES", False) else tuple(names)

    @staticmethod
    def read(node, name, default):
        """Declare if needed and read."""
        if not node.has_parameter(name):
            node.declare_parameter(name, default)
        return node.get_parameter(name).value

    @staticmethod
    def group(node, prefix):
        """{key: value} of the parameters under prefix."""
        return {k: v.value for k, v in node.get_parameters_by_prefix(prefix).items()}


class RequiredSettings:
    """Reads parameters that have no value in code. A missing one stops the node by name.

    source names the file the value belongs in.

    Example:
        settings = RequiredSettings(node, "configs/mobility/nodes/loops.yaml")
        rate = float(settings.read("update_rate"))
    """

    def __init__(self, node, source):
        self._node = node
        self._source = source

    def read(self, name):
        """The value of `name`, or a ValueError that names it and the file it belongs in."""
        if not self._node.has_parameter(name):
            descriptor = ParameterDescriptor(dynamic_typing=True)
            self._node.declare_parameter(name, None, descriptor)
        value = self._node.get_parameter(name).value
        if value is None:
            raise ValueError(f"parameter {name} is not set: pass {self._source}")
        return value
