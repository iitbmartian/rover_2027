"""The settings of one board, whichever files hold them: one block <board>, or its two halves,
<board>_actuator with what is sent (rover_actuators/config) and <board>_sensor with what is received
(rover_sensors/config). A value that stands in both halves has to be the same. What configs/ gives
each node (boards, frame layouts) is laid over its block."""

import yaml
from configs_values import with_configs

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
            board = block.removesuffix("_actuator").removesuffix("_sensor")
            values = with_configs(block, content["ros__parameters"])
            merge(out.setdefault(board, {}), {"ros__parameters": values}, board)
    return out
