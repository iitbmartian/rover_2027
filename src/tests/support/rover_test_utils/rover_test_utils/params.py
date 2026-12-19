"""Check a parameter file against the node that is meant to read it."""

import yaml
from rclpy.parameter import Parameter


def flatten(tree, prefix=""):
    """{'a': {'b': 1}} -> {'a.b': 1}, the way ROS names nested parameters."""
    out = {}
    for key, value in tree.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            out.update(flatten(value, name + "."))
        else:
            out[name] = value
    return out


def yaml_parameters(path, node_name):
    """The parameters a params file gives to node_name, with the '/**' block applied first."""
    with open(path) as f:
        doc = yaml.safe_load(f) or {}
    out = {}
    for key in ("/**", node_name, "/" + node_name):
        block = (doc.get(key) or {}).get("ros__parameters") or {}
        out.update(flatten(block))
    return out


def file_overrides(node_name, *files, **values):
    """parameter_overrides of a node: what the files give node_name, then values."""
    params = {}
    for path in files:
        params.update(yaml_parameters(path, node_name))
    params.update(values)
    return [Parameter(name, value=value) for name, value in params.items()]


def unknown_parameters(node, params):
    """Names in params that the node never declared.

    ROS ignores such a name without a word, so a misspelt key silently leaves a default in place.
    """
    declared = set(node.get_parameters_by_prefix("").keys())
    return sorted(set(params) - declared)


# declared by ROS itself, or a path found at run time
NOT_IN_FILES = ("use_sim_time", "start_type_description_service", "kinematics_file")


def missing_parameters(node, params, exempt=()):
    """Names the node declared that the parameter files do not give."""
    skip = set(NOT_IN_FILES) | set(exempt)
    declared = set(node.get_parameters_by_prefix("").keys())
    return sorted(n for n in declared - set(params) - skip if not n.startswith("qos_overrides."))


def changed_defaults(node, params):
    """{name: (default, file)} where a node started without files differs from the files."""
    declared = node.get_parameters_by_prefix("")
    out = {}
    for name, value in params.items():
        if name in declared:
            default = declared[name].value
            if not isinstance(default, bool | int | float | str | None):
                default = list(default)
            if default != value:
                out[name] = (default, value)
    return out


def declared_parameters(probe, node_name, timeout=15.0):
    """The parameters a running node has declared, asked over its parameter service."""
    from rcl_interfaces.srv import ListParameters

    from rover_test_utils.waiting import wait_for

    client = probe.create_client(ListParameters, f"/{node_name}/list_parameters")
    wait_for(client.service_is_ready, timeout, f"the parameters of {node_name}")
    future = client.call_async(ListParameters.Request(depth=0))
    wait_for(future.done, timeout, f"the parameter names of {node_name}")
    return set(future.result().result.names)
