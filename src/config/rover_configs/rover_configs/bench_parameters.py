"""The parameter file of the bench node of rover_bench.

The bench node, `bench`, gets the forms of configs/bench/boards.yaml as flat dotted keys: the
boards in the order of the buttons, and per board its message, boxes and topics. An ODrive axis
also needs the CANSimple numbers of configs/arm/boards.yaml that bring it into closed loop.

The bench sends each run to the command mux of the board, on the topic configs/can/mux.yaml gives it
(CommandMuxParameters). It also gets the name of that mux node and its bench_hold (`mux_hold`), to
end a run whose mux stops listening or stops saying bench on hw/<board>/command_source.
"""

from pathlib import Path

import yaml

from rover_configs.command_mux_parameters import CommandMuxParameters
from rover_configs.config_error import ConfigError
from rover_configs.loader import Section

FORMS_FILE, ARM_FILE = "bench/boards.yaml", "arm/boards.yaml"
ODRIVE_NUMBERS = ("closed_loop_state", "velocity_mode", "passthrough_input")
ODRIVE_TIMES = ("mode_resend_period", "start_retry_period", "status_timeout")


class BenchParameters:
    """Builds the parameters of the bench node.

    Args:
        config: the RoverConfig of configs/can.
        root: the configs folder that holds bench/boards.yaml and arm/boards.yaml.

    Example:
        >>> found = BenchParameters(ConfigLoader().load(), "configs").nodes()  # doctest: +SKIP
        >>> found["bench"]["fr.boxes"]  # doctest: +SKIP
        ['motor1', 'motor2']
    """

    def __init__(self, config, root):
        self._config = config
        self._root = Path(root)
        self._muxes = CommandMuxParameters(config, root)

    def nodes(self):
        """{node name: {parameter: value}}: of the one node, bench."""
        return {"bench": self._bench()}

    def _bench(self):
        forms = self._read(FORMS_FILE)
        node = Section(FORMS_FILE, forms).section("node")
        boards = list(forms["boards"])
        found = {
            "run_action": node.value("run_action", str),
            "stop_all_service": node.value("stop_all_service", str),
            "safety_brake_topic": self._brake_topic(),
            "tick_period": node.value("tick_period", float),
            "restart_delay": node.value("restart_delay", float),
            "mux_hold": self._muxes.hold(),
            "zero_frames": int(forms["zero_frames"]),
            "command_depth": self._command_depth(),
            "boards": boards,
        }
        for board, name in forms["boards"].items():
            found.update(self._form(board, name, forms["forms"]))
        found.update(self._odrive())
        return found

    def _form(self, board, name, forms):
        """The parameters of one board, from the form `name`."""
        spec = self._spec(board, FORMS_FILE)
        body = forms.get(name)
        if body is None:
            raise ConfigError(f"{FORMS_FILE}: {board}: no form {name}")
        if body.get("message") != spec.messages:
            raise ConfigError(
                f"{FORMS_FILE}: {name} ({board}): message is {body.get('message')}, "
                f"but {board} speaks {spec.messages} in can/boards.yaml"
            )
        found = {
            f"{board}.message": body["message"],
            f"{board}.boxes": list(body["boxes"]),
        }
        found[f"{board}.command_topic"] = self._muxes.topic("bench", board)
        found[f"{board}.source_topic"] = self._muxes.topic("source", board)
        found[f"{board}.mux_node"] = self._muxes.node_name(board)
        found[f"{board}.state_topic"] = spec.layers["topics"]["state"]
        return found

    def _odrive(self):
        values = self._read(ARM_FILE)["arm_boards"]["ros__parameters"]
        numbers, timing = values["odrive"], values["timing"]
        found = {f"odrive.{name}": int(numbers[name]) for name in ODRIVE_NUMBERS}
        found.update({f"odrive.{name}": float(timing[name]) for name in ODRIVE_TIMES})
        return found

    def _brake_topic(self):
        topics = {spec.layers["topics"]["brake"] for spec in self._config.specs}
        if len(topics) != 1:
            raise ConfigError(f"can/boards.yaml: the boards differ in the brake topic: {topics}")
        return topics.pop()

    def _command_depth(self):
        depths = {spec.layers["node"]["command_depth"] for spec in self._config.specs}
        if len(depths) != 1:
            raise ConfigError(f"can/boards.yaml: the boards differ in command_depth: {depths}")
        return depths.pop()

    def _spec(self, board, file="can/boards.yaml"):
        for spec in self._config.specs:
            if spec.name == board:
                return spec
        raise ConfigError(f"{file}: no board {board} in can/boards.yaml")

    def _read(self, name):
        path = self._root / name
        try:
            return yaml.safe_load(path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as error:
            raise ConfigError(f"{name}: cannot read ({error})") from error
