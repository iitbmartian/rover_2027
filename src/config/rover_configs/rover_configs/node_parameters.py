"""The parameters of every ROS node that talks to a board, built from the configuration.

One file per node, {node: {ros__parameters: ...}}: the driver and manager of each bus, the one
can_supervisor, the board node <board>_board of every board (BoardNodeParameters) and the command
mux <board>_command_mux in front of it (CommandMuxParameters). A launch
file gives a node its file from here after its own settings file, so the node's own file holds
only behaviour settings.
"""

from pathlib import Path

import yaml

from rover_configs.board_node_parameters import BoardNodeParameters
from rover_configs.can_parameters import CanParameters, SupervisorParameters
from rover_configs.command_mux_parameters import CommandMuxParameters
from rover_configs.loader import SOURCE_ROOT, ConfigError


class NodeParameters:
    """Builds the parameter file content of each node.

    Args:
        config: the RoverConfig of configs/can.
        root: the configs folder of can/names.yaml and can/mux.yaml, default: that of this checkout.

    Example:
        >>> files = NodeParameters(ConfigLoader().load()).files()  # doctest: +SKIP
        >>> files["shoulder_board"]["shoulder_board"]["ros__parameters"]  # doctest: +SKIP
    """

    def __init__(self, config, root=None):
        self._config = config
        self._root = Path(root or SOURCE_ROOT)

    def files(self):
        """{node name: {node name: {ros__parameters: values}}} of every node."""
        return {name: {name: {"ros__parameters": values}} for name, values in self.nodes().items()}

    def nodes(self):
        """{node name: parameters} of every node."""
        found = {}
        bus_parameters = CanParameters(self._config)
        for bus in self._config.buses:
            if not self._config.nodes_on(bus.name):
                continue
            found[bus.driver] = bus_parameters.can_bus(bus.name)
            found[bus.manager] = {**bus_parameters.can_manager(bus.name), "driver_node": bus.driver}
        found["can_supervisor"] = SupervisorParameters(self._config, self._names()).build()
        found.update(BoardNodeParameters(self._config).nodes())
        found.update(CommandMuxParameters(self._config, self._root).nodes())
        return found

    def _names(self):
        path = self._root / "can" / "names.yaml"
        try:
            return yaml.safe_load(path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as error:
            raise ConfigError(f"{path}: cannot read ({error})") from error
