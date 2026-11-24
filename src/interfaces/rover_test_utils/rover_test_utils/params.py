"""Check a parameter file against the node that is meant to read it."""

import yaml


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


def unknown_parameters(node, params):
    """Names in params that the node never declared.

    ROS ignores such a name without a word, so a misspelt key silently leaves a default in place.
    """
    declared = set(node.get_parameters_by_prefix("").keys())
    return sorted(set(params) - declared)
