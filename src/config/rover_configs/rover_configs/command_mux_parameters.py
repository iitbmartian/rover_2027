"""The parameter file of each command mux of rover_can_boards, <board>_command_mux.

Each board of configs/can gets a mux in front of its board node: it forwards the command of the
controls or of the Bench to hw/<board>/command, and while safety/brake is engaged it sends the
board's stop there instead. Its topics and times are in configs/can/mux.yaml, the command, its depth
and the brake in boards.yaml. The message pair of the board's class picks the program of the mux.
"""

from pathlib import Path

import yaml

from rover_configs.board_node_parameters import program
from rover_configs.config_error import ConfigError
from rover_configs.loader import SOURCE_ROOT, Section

MUX_FILE = "can/mux.yaml"
PROGRAMS = {
    "stm32": "stm32_command_mux",
    "stm32_servo": "stm32_servo_command_mux",
    "odrive": "odrive_command_mux",
}  # by message pair
TOPICS = ("controls", "bench", "source")
TIMES = ("bench_hold", "check_period", "restart_delay")


class CommandMuxParameters:
    """Builds the parameters of the command mux of each board.

    Args:
        config: the RoverConfig of configs/can.
        root: the configs folder that holds can/mux.yaml, default: configs/ of this checkout.

    Example:
        >>> found = CommandMuxParameters(ConfigLoader().load()).nodes()  # doctest: +SKIP
        >>> found["fr_command_mux"]["command_topic"]  # doctest: +SKIP
        'hw/fr/command'
    """

    def __init__(self, config, root=None):
        self._config = config
        self._path = Path(root or SOURCE_ROOT) / MUX_FILE

    def nodes(self):
        """{<board>_command_mux: {parameter: value}} of every board, in file order."""
        values = self._read()
        return {self.node_name(spec.name): self._mux(spec, values) for spec in self._config.specs}

    @staticmethod
    def node_name(board):
        """The name of the command mux node of `board`."""
        return f"{board}_command_mux"

    def hold(self):
        """bench_hold of can/mux.yaml: s a Bench command keeps the board."""
        return self._read().value("bench_hold", float)

    def program_of(self, board):
        """The program of the command mux of `board`; ConfigError for an unknown board."""
        for spec in self._config.specs:
            if spec.name == board:
                program(spec.messages, board)
                return PROGRAMS[spec.messages]
        raise ConfigError(f"can/boards.yaml: no board {board}")

    def topic(self, key, board):
        """The topic `key` of can/mux.yaml (controls, bench or source) of `board`."""
        return self._topic(self._read(), key, board)

    def _mux(self, spec, values):
        node, topics = spec.layers["node"], spec.layers["topics"]
        return {
            "board": spec.name,
            **{f"{key}_topic": self._topic(values, key, spec.name) for key in TOPICS},
            "command_topic": topics["command"],
            "command_depth": node["command_depth"],
            "safety_brake_topic": topics["brake"],
            **{key: values.value(key, float) for key in TIMES},
        }

    @staticmethod
    def _topic(values, key, board):
        pattern = values.value(f"topics.{key}", str)
        if pattern.count("{board}") != 1:
            raise ConfigError(f"{MUX_FILE}: topics.{key} needs one {{board}}: {pattern}")
        return pattern.replace("{board}", board)

    def _read(self):
        try:
            found = yaml.safe_load(self._path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as error:
            raise ConfigError(f"{MUX_FILE}: cannot read ({error})") from error
        return Section(MUX_FILE, found)
