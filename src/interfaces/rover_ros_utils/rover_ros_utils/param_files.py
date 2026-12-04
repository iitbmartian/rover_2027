"""Checks of the parameter files a user hands to a launch file. ROS ignores a block or key that no
node asks for, so a setting kept under an old or misspelt name would be dropped without a word."""

import yaml

# node block of before the split into a sending and a reading node -> the nodes that replace it
RENAMED_NODES = {
    "can_adapter": ("drive_actuator", "drive_sensor"),
    **{
        board: (f"{board}_actuator", f"{board}_sensor")
        for board in ("wheel", "wrist", "base", "gripper", "odrive")
    },
}


def _read(path):
    with open(path) as f:
        return yaml.safe_load(f) or {}


def refuse_renamed_nodes(paths):
    """RuntimeError if a file has a block of a node that is gone. Empty paths are skipped."""
    found = []
    for path in filter(None, paths):
        for block in _read(path):
            node = str(block).lstrip("/")
            if node in RENAMED_NODES:
                new = " or ".join(RENAMED_NODES[node])
                found.append(f"{path}: node {node} is gone, put each setting under {new}")
    if found:
        raise RuntimeError("; ".join(found))


def _names(tree, prefix=""):
    """The dotted names of the values in a nested mapping."""
    if not isinstance(tree, dict):
        return {prefix}
    return {n for k, v in tree.items() for n in _names(v, f"{prefix}.{k}" if prefix else str(k))}


def refuse_unknown_settings(path, known):
    """RuntimeError if the file at path sets something that the file at known does not list: for
    directions.yaml, whose shipped file names every setting."""
    shipped = _read(known)
    found = []
    for block, content in _read(path).items():
        node = str(block).lstrip("/")
        if node not in shipped:
            found.append(f"node {node}")
            continue
        unknown = _names(content or {}) - _names(shipped[node])
        found += [f"{node}: {name.removeprefix('ros__parameters.')}" for name in sorted(unknown)]
    if found:
        raise RuntimeError(f"{path}: not a setting of {known}: {', '.join(found)}")
