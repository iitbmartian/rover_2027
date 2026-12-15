"""The parameters of every ROS node that talks to a board, built from the configuration.

One file per node, {node: {ros__parameters: ...}}: the driver and manager of each bus, the one
can_supervisor, and the board node <board>_board of every board (BoardNodeParameters). A launch
file gives a node its file from here after its own settings file, so the node's own file holds
only behaviour settings.
"""

from pathlib import Path

import yaml

from rover_configs.board_node_parameters import BoardNodeParameters
from rover_configs.can_parameters import CanParameters, SupervisorParameters
from rover_configs.loader import SOURCE_ROOT, ConfigError


class NodeParameters:
    """Builds the parameter file content of each node.

    Example:
        >>> files = NodeParameters(ConfigLoader().load()).files()  # doctest: +SKIP
        >>> files["shoulder_board"]["shoulder_board"]["ros__parameters"]  # doctest: +SKIP
    """

    def __init__(self, config, names_file=None):
        self._config = config
        self._names_file = Path(names_file) if names_file else SOURCE_ROOT / "can" / "names.yaml"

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
        return found

    def _names(self):
        try:
            return yaml.safe_load(self._names_file.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as error:
            raise ConfigError(f"{self._names_file}: cannot read ({error})") from error
