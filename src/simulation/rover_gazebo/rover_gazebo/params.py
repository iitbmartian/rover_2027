"""Declare node parameters from a dataclass and keep objects in step with run-time changes."""

import dataclasses

from rcl_interfaces.msg import SetParametersResult


def declare_from(node, instance):
    """Declare one parameter per dataclass field, defaulting to the instance's value."""
    for field in dataclasses.fields(instance):
        node.declare_parameter(field.name, getattr(instance, field.name))


def read_into(node, instance):
    """Copy the current parameter values into the dataclass instance."""
    for field in dataclasses.fields(instance):
        setattr(instance, field.name, node.get_parameter(field.name).value)
    return instance


def bind_live(node, target, names=None):
    """Update target's attributes when a parameter of the same name is set at run time.

    names maps parameter name to attribute name, or is a list when they are the same.
    Defaults to the fields of a dataclass target.
    """
    if names is None:
        names = [f.name for f in dataclasses.fields(target)]
    mapping = names if isinstance(names, dict) else {n: n for n in names}

    def on_set(params):
        for p in params:
            if p.name in mapping:
                setattr(target, mapping[p.name], p.value)
        return SetParametersResult(successful=True)

    node.add_on_set_parameters_callback(on_set)


def require_positive(node, name):
    """Read a rate or period parameter that must be above zero, with a clear error if not."""
    value = node.get_parameter(name).value
    if not value > 0.0:
        raise ValueError(f"parameter {name} must be greater than zero, got {value}")
    return value
