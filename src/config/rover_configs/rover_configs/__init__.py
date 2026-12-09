"""The rover's CAN and board configuration, read from configs/ as frozen data.

Example:
    >>> from rover_configs import ConfigLoader, CanParameters  # doctest: +SKIP
    >>> config = ConfigLoader().load()  # doctest: +SKIP
    >>> config.can_id("fl", "sensors")  # doctest: +SKIP
    68
    >>> CanParameters(config).can_bus("can0")["devices"]  # doctest: +SKIP
    ['fr', 'fl', 'br', 'bl']
"""

from rover_configs.board_nodes import BOARD_NODES, BoardNode, BoardNodes
from rover_configs.can_parameters import CanParameters
from rover_configs.can_selection import CanSelection
from rover_configs.config_files import ConfigFiles
from rover_configs.consistency import ConsistencyCheck
from rover_configs.launch_files import LaunchFiles
from rover_configs.loader import ConfigError, ConfigLoader
from rover_configs.model import Board, Bus, CanClass, FieldLayout, FrameLayout, Node, RoverConfig
from rover_configs.node_parameters import NodeParameters

__all__ = [
    "BOARD_NODES",
    "BoardNode",
    "BoardNodes",
    "Board",
    "Bus",
    "CanClass",
    "CanParameters",
    "CanSelection",
    "ConfigError",
    "ConfigFiles",
    "ConfigLoader",
    "ConsistencyCheck",
    "FieldLayout",
    "FrameLayout",
    "LaunchFiles",
    "Node",
    "NodeParameters",
    "RoverConfig",
]
