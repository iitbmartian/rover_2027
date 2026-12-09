"""The actuator and sensor nodes of the CAN boards and the parameter files of each.

Every board class of configs/can/nodes.yaml has one actuator node (rover_actuators, sends) and one
sensor node (rover_sensors, reads). Which boards a node serves comes from the class of the boards in
configs/, so a board moved to another bus or renamed needs no edit here.
"""

from dataclasses import dataclass

from rover_configs.launch_files import LaunchFiles


@dataclass(frozen=True)
class BoardNode:
    """One board node: where it lives, and the launch argument that names its settings file.

    BoardNode("rover_actuators", "rover_actuators::WristActuatorNode", "wrist_actuator_node",
              "wrist_actuator", "arm_params", "wrist")
    """

    package: str
    plugin: str
    executable: str
    name: str
    params: str  # launch argument naming the settings file of the node
    board_class: str  # class of the boards it serves, in configs/can/nodes.yaml

    @property
    def side(self):
        """actuator or sensor."""
        return self.name.rsplit("_", 1)[1]


def _row(package, kind, params):
    side = package.removeprefix("rover_").removesuffix("s")  # actuator, sensor
    name = f"{kind}_{side}"
    plugin = f"{package}::{kind.capitalize()}{side.capitalize()}Node"
    return BoardNode(package, plugin, f"{name}_node", name, params, kind)


# Sensors before actuators within a kind, and the drivers after both (the launch file adds them),
# so that the board nodes are listening before a driver reads the first frame.
KINDS = (
    ("wheel", "wheel_params", "wheel_sensor_params"),
    ("wrist", "arm_params", "arm_sensor_params"),
    ("base", "arm_params", "arm_sensor_params"),
    ("gripper", "arm_params", "arm_sensor_params"),
    ("odrive", "arm_params", "arm_sensor_params"),
)
BOARD_NODES = tuple(
    node
    for kind, actuator, sensor in KINDS
    for node in (_row("rover_sensors", kind, sensor), _row("rover_actuators", kind, actuator))
)


class BoardNodes:
    """Picks board nodes by side and board, and builds their parameter file lists.

    Args:
        files: a LaunchFiles; default: the installed one.

    Example:
        >>> nodes = BoardNodes()  # doctest: +SKIP
        >>> [n.name for n in nodes.select("actuator", ["wrist"])]  # doctest: +SKIP
        ['wrist_actuator']
    """

    def __init__(self, files=None):
        self._files = files or LaunchFiles()

    def select(self, side=None, boards=()):
        """The nodes of one side (both when None) that serve any of `boards` (every board when
        empty). ValueError for a name that is no board."""
        classes = {b.name: b.class_name for b in self._files.boards()}
        unknown = set(boards) - set(classes)
        if unknown:
            raise ValueError(f"not a board of configs/can/nodes.yaml: {', '.join(sorted(unknown))}")
        wanted = {classes[b] for b in boards} if boards else set(classes.values())
        return [
            n for n in BOARD_NODES if n.board_class in wanted and (side is None or n.side == side)
        ]

    def parameters(self, name, params, value):
        """The files of a node, in the order a later one wins: the names first, so that a node's own
        file may still set one, then its own file and directions, then its file of configs/.

        `params` is the launch argument of the node's settings file; `value(argument)` gives the
        file of a launch argument (topics, <side>_directions, params).
        """
        arguments = ["topics", params]
        for side in ("actuator", "sensor"):
            if name.endswith(f"_{side}"):
                arguments.append(f"{side}_directions")
        parameters = [value(argument) for argument in arguments]
        parameters.append(self._files.node(name))
        if name == "wheel_sensor":  # a board flashed with other values than configs/ is not ready
            # imported here: the composer imports rover_configs, which imports this module
            from rover_configs.wheel_boards.parameter_composer import ParameterComposer

            hashed = {"config_hash": ParameterComposer.installed().for_node(name)["config_hash"]}
            parameters.append(self._files.override(name, hashed, "can"))
        return parameters
