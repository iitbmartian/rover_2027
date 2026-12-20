"""The parameter file of each board node of rover_can_boards, <board>_board, from boards.yaml.

A node gets its board's name and node id, its topics and depths, the heartbeat (the reply frame and
timeout, and for a board that is asked, the request frame, period and largest number), the layout of
those frames, the status bits of the reply and the readiness rules, the decode rules of the data
frames the board sends (`rx_frames`) and the encode rules of the frames it is sent (`tx_frames`),
whether the node takes commands (`accept_commands`), the delay of its restarts (`restart_delay`:
a changed restart parameter rebuilds the node's parts that many seconds after the first change),
and its debugging (the dump service, the
trace defaults, the size of the event ring), as flat dotted keys. The message pair
of the board's class picks the program of the node.

A motor's current gets the zero and scale of its sensor (current_sensors.yaml), so the node
publishes amps. The node of a motor without a sensor does not decode its current, which then
stays unknown.
"""

from rover_configs.config_error import ConfigError

CONFIG_HASH = "$config_hash"
PROGRAMS = {
    "stm32": "stm32_board_node",
    "stm32_servo": "stm32_servo_board_node",
    "odrive": "odrive_axis_node",
}  # by message pair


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
            "restart_delay": float(node["restart_delay"]),
            "state_topic": topics["state"],
            "command_topic": topics["command"],
            "state_depth": node["state_depth"],
            "command_depth": node["command_depth"],
            "accept_commands": bool(node["accept_commands"]),
            "dump_service": topics["dump"],
            "trace.direction": str(node["trace_direction"]),
            "trace.throttle": float(node["trace_throttle"]),
            "event_log_size": node["event_log_size"],
        }
        self._heartbeat(spec, found)
        self._data_frames(spec, found)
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

    def _data_frames(self, spec, found):
        """The frames that fill the state message (rx) and are filled from the command (tx): every
        frame of the class but the two of the heartbeat of a board that is asked."""
        layers = spec.layers
        beat = layers.get("heartbeat", {})
        asked = {beat.get("request"), beat.get("reply")} if "request" in beat else set()
        for side in ("rx", "tx"):
            frames = {
                name: frame
                for name, frame in layers["frames"].items()
                if frame["direction"] == side
                and name not in asked
                and (frame["fields"] or "send_when" in frame)
            }
            if not frames:
                continue
            found[f"{side}_frames"] = list(frames)
            for name, frame in frames.items():
                fields = dict(frame["fields"])
                if side == "rx":
                    fields = self._with_current(spec.name, fields)
                self._frame_rules(found, side, name, {**frame, "fields": fields})

    def _with_current(self, board, fields):
        """The fields with each raw current (unit adc) in amps, without those of no sensor."""
        found = {}
        for name, rule in fields.items():
            if rule.get("unit") != "adc":
                found[name] = rule
                continue
            sensor = self._config.current_sensor(board, name.partition(".")[0])
            if sensor is not None:
                found[name] = {**rule, "zero": sensor.zero, "scale": sensor.scale, "unit": "A"}
        return found

    @classmethod
    def _frame_rules(cls, found, side, name, frame):
        prefix = f"{side}.{name}"
        found[f"{prefix}.type"] = frame["type"]
        found[f"{prefix}.length"] = frame["length"]
        if frame["fields"]:
            found[f"{prefix}.fields"] = list(frame["fields"])
        # rx frames with the same period are published as one state (rover_can_boards StateBatch)
        if side == "rx" and frame.get("period"):
            found[f"{prefix}.period"] = float(frame["period"])
        for key in ("send_when", "unless", "safe", "at_start", "cancels"):
            value = frame.get(key)
            if value not in (None, [], ()):
                found[f"{prefix}.{key}"] = list(value) if isinstance(value, tuple) else value
        for field, entry in frame["fields"].items():
            cls._field_rules(found, f"{prefix}.field.{field}", field, entry)

    @staticmethod
    def _field_rules(found, key, name, entry):
        found[f"{key}.offset"] = entry["offset"]
        found[f"{key}.type"] = entry["type"]
        casts = {"zero": float, "scale": float, "full": float, "invalid": int, "mask": int}
        for rule, cast in casts.items():
            if rule in entry:
                found[f"{key}.{rule}"] = cast(entry[rule])
        if "sign" in entry:
            found[f"{key}.sign_offset"] = entry["sign"]["offset"]
        for rule in ("counter", "constant", "unit"):
            if rule in entry:
                value = entry[rule]
                found[f"{key}.{rule}"] = list(value) if isinstance(value, tuple) else value
        # a count wraps at its range, which the file says
        if "range" in entry:
            found[f"{key}.range"] = int(entry["range"])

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
