"""The rover's CAN and board configuration, read from configs/ as frozen data.

Example:
    >>> from rover_configs import ConfigLoader, CanParameters  # doctest: +SKIP
    >>> config = ConfigLoader().load()  # doctest: +SKIP
    >>> config.can_id("fl", "motor1_sensors")  # doctest: +SKIP
    76
    >>> CanParameters(config).can_bus("can0")["devices"]  # doctest: +SKIP
    ['fr', 'fl', 'br', 'bl']
"""

from rover_configs.board_file import BoardFile
from rover_configs.board_layers import BoardLayers
from rover_configs.can_parameters import CanParameters
from rover_configs.can_selection import CanSelection
from rover_configs.config_files import ConfigFiles
from rover_configs.config_hash import ConfigHashes
from rover_configs.consistency import ConsistencyCheck
from rover_configs.current_sensors import CurrentSensor
from rover_configs.launch_files import LaunchFiles
from rover_configs.loader import ConfigError, ConfigLoader
from rover_configs.model import (
    BoardSpec,
    Bus,
    CanClass,
    FieldLayout,
    FrameLayout,
    Node,
    RoverConfig,
)
from rover_configs.node_parameters import NodeParameters
from rover_configs.plain_yaml import PlainYaml

__all__ = [
    "BoardFile",
    "BoardLayers",
    "BoardSpec",
    "Bus",
    "CanClass",
    "CanParameters",
    "CanSelection",
    "ConfigError",
    "ConfigFiles",
    "ConfigHashes",
    "ConfigLoader",
    "ConsistencyCheck",
    "CurrentSensor",
    "FieldLayout",
    "FrameLayout",
    "LaunchFiles",
    "Node",
    "NodeParameters",
    "PlainYaml",
    "RoverConfig",
]
