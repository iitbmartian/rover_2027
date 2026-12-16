"""The actuator and sensor nodes of the CAN boards not yet moved to a board node, and the parameter
files of each.

Every ODrive board of configs/can/boards.yaml has one sensor node, <board>_sensor (rover_sensors,
reads), and one actuator node, <board>_actuator (rover_actuators, sends). Both sides run one
executable for every board; the class of the board, from configs/, picks what the node does. The
wheel, wrist and base boards have only their board node, <board>_board (rover_can_boards).

The settings files keep one block per class (odrive_sensor, odrive_actuator): each node gets the
block of its class under its own name.
"""

from dataclasses import dataclass
from pathlib import Path

import yaml

from rover_configs.launch_files import LaunchFiles

SIDES = ("sensor", "actuator")  # sensors first, so they listen before a driver reads a frame
PACKAGES = {"sensor": "rover_sensors", "actuator": "rover_actuators"}
PLUGINS = {"sensor": "BoardSensorNode", "actuator": "BoardActuatorNode"}
# class -> launch argument naming the settings file of its nodes, for each side
SETTINGS = {"odrive": {"sensor": "arm_sensor_params", "actuator": "arm_params"}}
DIRECTIONS = ("actuator",)  # the sides whose nodes read a directions file


@dataclass(frozen=True)
class BoardNode:
    """One board node: where it lives, the board it serves and the launch argument that names its
    settings file.

    BoardNode("rover_actuators", "rover_actuators::BoardActuatorNode", "board_actuator_node",
              "shoulder_actuator", "arm_params", "odrive", "shoulder")
    """

    package: str
    plugin: str
    executable: str
    name: str
    params: str  # launch argument naming the settings file of the node
    board_class: str  # class of the board, in configs/can/boards.yaml
    device: str  # the board it serves

    @property
    def side(self):
        """actuator or sensor."""
        return self.name.rsplit("_", 1)[1]

    @property
    def block(self):
        """The block of the settings files that holds the values of the node's class."""
        return f"{self.board_class}_{self.side}"

    @classmethod
    def of(cls, board, side):
        """The node of one side of a board, a Node of configs/can/boards.yaml; KeyError for a class
        that has no board nodes."""
        package = PACKAGES[side]
        params = SETTINGS[board.class_name][side]
        executable = f"board_{side}_node"
        name = f"{board.name}_{side}"
        plugin = f"{package}::{PLUGINS[side]}"
        return cls(package, plugin, executable, name, params, board.class_name, board.name)


class BoardNodes:
    """Picks board nodes by side and board, and builds their parameter file lists.

    Args:
        files: a LaunchFiles; default: the installed one.

    Example:
        >>> nodes = BoardNodes()  # doctest: +SKIP
        >>> [n.name for n in nodes.select("actuator", ["shoulder"])]  # doctest: +SKIP
        ['shoulder_actuator']
    """

    def __init__(self, files=None):
        self._files = files or LaunchFiles()

    def all(self):
        """Every board node, board by board in the order of configs/can/boards.yaml, the sensor
        before the actuator."""
        return [
            BoardNode.of(board, side)
            for board in self._files.boards()
            if board.class_name in SETTINGS
            for side in SIDES
        ]

    def select(self, side=None, boards=()):
        """The nodes of one side (both when None) of the boards named (every board when empty).
        ValueError for a name that is no board."""
        known = {b.name for b in self._files.boards()}
        unknown = set(boards) - known
        if unknown:
            raise ValueError(
                f"not a board of configs/can/boards.yaml: {', '.join(sorted(unknown))}; "
                f"boards are {', '.join(sorted(known))}"
            )
        return [
            n
            for n in self.all()
            if (not boards or n.device in boards) and (side is None or n.side == side)
        ]

    def parameters(self, node, value):
        """The files of a BoardNode, in the order a later one wins. The names come first, so that
        a node's own file may still set one. Then its settings file, its directions (actuators) and
        its file of configs/. `value(argument)` gives the file of a launch argument; each reaches
        the node with its class block renamed to the node."""
        arguments = ["topics", node.params]
        if node.side in DIRECTIONS:
            arguments.append(f"{node.side}_directions")
        parameters = [self.renamed(value(argument), node) for argument in arguments]
        parameters.append(self._files.node(node.name))
        return parameters

    @staticmethod
    def renamed(path, node):
        """A copy of `path` whose block of the node holds its class block; a block under the node's
        own name wins. `path` itself when the node is named as its class block or there is none."""
        if node.name == node.block:
            return str(path)
        content = yaml.safe_load(Path(path).read_text()) or {}
        if node.block not in content:
            return str(path)
        merged = _merged(
            (content[node.block] or {}).get("ros__parameters", {}),
            (content.get(node.name) or {}).get("ros__parameters", {}),
        )
        content[node.name] = {"ros__parameters": merged}
        return LaunchFiles.temporary(node.name, content)


def _merged(base, over):
    """`base` with the values of `over`, nested mappings merged key by key."""
    found = dict(base)
    for key, value in over.items():
        if isinstance(value, dict) and isinstance(found.get(key), dict):
            found[key] = _merged(found[key], value)
        else:
            found[key] = value
    return found
