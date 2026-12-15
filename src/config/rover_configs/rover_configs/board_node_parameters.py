"""The parameter file of each board node of rover_can_boards, <board>_board, from boards.yaml.

A node gets its board's name and node id, its topics and depths, the heartbeat (the reply frame and
timeout, and for a board that is asked, the request frame, period and largest number), the layout of
those frames, the status bits of the reply and the readiness rules, as flat dotted keys. The message
pair of the board's class picks the program of the node.
"""

from rover_configs.config_error import ConfigError

CONFIG_HASH = "$config_hash"
PROGRAMS = {"stm32": "stm32_board_node", "odrive": "odrive_axis_node"}  # by message pair


def program(messages, board="a board"):
    """The program of a board node for a message pair; ConfigError for another pair."""
    if messages not in PROGRAMS:
        raise ConfigError(f"can/boards.yaml: {board}: messages {messages} has no board node")
    return PROGRAMS[messages]


class BoardNodeParameters:
    """Builds the parameters of each board node.

    Example:
        >>> found = BoardNodeParameters(ConfigLoader().load()).nodes()  # doctest: +SKIP
        >>> found["fr_board"]["heartbeat.request"]  # doctest: +SKIP
        'heartbeat'
    """

    def __init__(self, config):
        self._config = config

    def nodes(self):
        """{<board>_board: {parameter: value}} of every board, in file order."""
        return {f"{spec.name}_board": self._node(spec) for spec in self._config.specs}

    def program_of(self, board):
        """The program of the node of `board`."""
        return program(self._spec(board).messages, board)

    def hashed(self, board):
        """The parameters of the node that are the config_hash of the board, to be given by the
        launch once the hash is known: ["ready.configuration.equals"] for a wheel."""
        rules = self._spec(board).layers.get("ready", {})
        return [
            f"ready.{name}.equals"
            for name, rule in rules.items()
            if rule.get("equals") == CONFIG_HASH
        ]

    def _spec(self, board):
        for spec in self._config.specs:
            if spec.name == board:
                return spec
        raise ConfigError(f"can/boards.yaml: no board {board}")

    def _node(self, spec):
        layers = spec.layers
        node, topics = layers["node"], layers["topics"]
        found = {
            "board": spec.name,
            "node_id": self._config.node(spec.name).node_id,
            "rx_topic": topics["rx"],
            "tx_topic": topics["tx"],
            "health_topic": topics["health"],
            "diagnostics_topic": topics["diagnostics"],
            "rx_depth": node["rx_depth"],
            "tx_depth": node["tx_depth"],
            "diagnostics_rate": float(node["diagnostics_rate"]),
            "health_period": float(node["health_period"]),
        }
        self._heartbeat(spec, found)
        self._status(spec, found)
        self._ready(spec, found)
        return found

    def _heartbeat(self, spec, found):
        layers = spec.layers
        beat = layers.get("heartbeat")
        if not beat or "reply" not in beat:
            raise ConfigError(f"can/boards.yaml: {spec.name}: the class has no heartbeat reply")
        frames = layers["frames"]
        found["heartbeat.reply"] = beat["reply"]
        found["heartbeat.timeout"] = float(beat["timeout"])
        if "request" in beat:
            found["heartbeat.request"] = beat["request"]
            found["heartbeat.period"] = float(beat["period"])
            found["heartbeat.value_max"] = beat["value_max"]
        self._frame(found, "rx", beat["reply"], frames[beat["reply"]], None)
        if "request" in beat:
            self._frame(found, "tx", beat["request"], frames[beat["request"]], ("first", "second"))

    @staticmethod
    def _frame(found, side, name, frame, only):
        prefix = f"{side}.{name}"
        fields = [f for f in frame["fields"] if only is None or f in only]
        found[f"{prefix}.type"] = frame["type"]
        found[f"{prefix}.length"] = frame["length"]
        if side == "rx":
            found[f"{prefix}.fields"] = fields
        for field in fields:
            entry = frame["fields"][field]
            found[f"{prefix}.field.{field}.offset"] = entry["offset"]
            found[f"{prefix}.field.{field}.type"] = entry["type"]

    @staticmethod
    def _status(spec, found):
        status = spec.layers.get("status")
        if not status:
            return
        bits = dict(status["bits"])
        names = [""] * (max(bits.values()) + 1)
        for name, bit in bits.items():
            names[bit] = name
        found["status.field"] = status["field"]
        found["status.names"] = names

    @staticmethod
    def _ready(spec, found):
        rules = spec.layers.get("ready")
        if not rules:
            return
        found["ready.conditions"] = list(rules)
        for name, rule in rules.items():
            for key in ("field", "status", "clear", "reason"):
                if key in rule:
                    found[f"ready.{name}.{key}"] = rule[key]
            if "equals" in rule and rule["equals"] != CONFIG_HASH:
                found[f"ready.{name}.equals"] = rule["equals"]
