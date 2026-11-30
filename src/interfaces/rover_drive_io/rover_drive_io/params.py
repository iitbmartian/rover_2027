"""Parameters of nodes that also take whole groups of settings from a file (gains, joint maps)."""


def param(node, name, default):
    """Declare if needed and read."""
    if not node.has_parameter(name):
        node.declare_parameter(name, default)
    return node.get_parameter(name).value


# every node that takes groups from a file is created with these
OVERRIDABLE = {
    "allow_undeclared_parameters": True,
    "automatically_declare_parameters_from_overrides": True,
}


def group(node, prefix):
    """{key: value} of the parameters under prefix."""
    return {k: v.value for k, v in node.get_parameters_by_prefix(prefix).items()}
