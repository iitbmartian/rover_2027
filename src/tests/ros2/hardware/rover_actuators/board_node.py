"""A board actuator node started with explicit parameters: the class block of a settings file of
rover_actuators, then the values rover_configs writes for one board, given here by the test."""

import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory

SHARE = Path(get_package_share_directory("rover_actuators"))
PROGRAM = Path(get_package_prefix("rover_actuators")) / "lib/rover_actuators/board_actuator_node"


class BoardNode:
    """The command line of the node `name`: board_actuator_node with one parameter file.

    Example:
        argv = BoardNode("fr_actuator", "wheels.yaml", "wheel_actuator", {"device": "fr"}).argv()
    """

    def __init__(self, name, settings, block, values, directions=False):
        self.name = name
        files = [settings] + (["directions.yaml"] if directions else [])
        params = {}
        for file in files:
            tree = yaml.safe_load((SHARE / "config" / file).read_text())
            params = self.merged(params, tree.get(block, {}).get("ros__parameters", {}))
        self.params = self.merged(params, values)

    @staticmethod
    def merged(into, more):
        out = dict(into)
        for key, value in more.items():
            if isinstance(value, dict) and isinstance(out.get(key), dict):
                out[key] = BoardNode.merged(out[key], value)
            else:
                out[key] = value
        return out

    def file(self):
        path = Path(tempfile.mkdtemp(prefix="board_node_")) / f"{self.name}.yaml"
        path.write_text(yaml.safe_dump({self.name: {"ros__parameters": self.params}}))
        return path

    def argv(self, **params):
        out = [str(PROGRAM), "--ros-args", "-r", f"__node:={self.name}"]
        out += ["--params-file", str(self.file())]
        for key, value in params.items():
            text = str(value).lower() if isinstance(value, bool) else value
            out += ["-p", f"{key}:={text}"]
        return out
