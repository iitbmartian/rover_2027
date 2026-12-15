"""The settings of one board, whichever files hold them: one block <board>, or its two halves,
<board>_actuator with what is sent (rover_actuators/config) and <board>_sensor with what is received
(rover_sensors/config). A value that stands in both halves has to be the same. What configs/ gives
each node (boards, frame layouts) is laid over its block. A class block (wheel_actuator) also gives
each board of the class an entry (fr, ...): the class block with that board's configs/ values."""

import copy

import yaml
from configs_values import board_nodes, with_configs

PACKAGES = ("rover_actuators", "rover_sensors")


def merge(into, more, where):
    for key, value in more.items():
        if key not in into:
            into[key] = value
        elif isinstance(value, dict):
            merge(into[key], value, f"{where}.{key}")
        else:
            assert into[key] == value, f"{where}.{key}: {into[key]} and {value}"


def board_files(folder_of, name):
    """The file <name> (wheels.yaml, arm.yaml) of both packages as {board: {ros__parameters: ...}}.
    folder_of(package) is the package's folder that holds config/."""
    out = {}
    for package in PACKAGES:
        path = folder_of(package) / "config" / name
        if not path.is_file():
            continue
        for block, content in (yaml.safe_load(path.read_text()) or {}).items():
            own = content["ros__parameters"]
            names = {block, *board_nodes(block)}
            for node in sorted(names):
                board = node.removesuffix("_actuator").removesuffix("_sensor")
                values = copy.deepcopy(with_configs(node, own))  # merge changes it in place
                merge(out.setdefault(board, {}), {"ros__parameters": values}, board)
    return out
