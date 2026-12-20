"""The three layers of configs/can/boards.yaml merged into one board: defaults, class, board.

A class may start from another one with `extends` and then holds only what differs. A later layer
wins key by key: mappings merge, a value or a list replaces. A frame or a field given as null
removes the one it inherits, so a class can leave out what its base has; null for a name the base
lacks is
refused. A key that the schema does not know is refused, and so is a board key that no earlier layer
defines (a board changes what its class has, it adds no frame).
{board} and {bus} in a text value become the board's name and bus.
"""

from rover_configs.config_error import ConfigError

FILE = "can/boards.yaml"
LAYERS = ("defaults", "classes", "boards")
REMOVABLE = ("frames", "fields")  # the mappings whose names a later layer may remove


class Each:
    """A mapping whose keys are free names and whose values follow `schema`."""

    def __init__(self, schema):
        self.schema = schema


FIELD = {
    "offset": None,
    "type": None,
    "scale": None,
    "full": None,
    "invalid": None,
    "mask": None,
    "unit": None,
    "sign": {"offset": None},
    "range": None,
    "counter": None,
    "constant": None,
}
FRAME = {
    "direction": None,
    "type": None,
    "length": None,
    "period": None,
    "timeout": None,
    "kind": None,
    "safe": None,
    "at_start": None,
    "cancels": None,
    "send_when": None,
    "unless": None,
    "fields": Each(FIELD),
}
TOPICS = {
    k: None for k in ("rx", "tx", "state", "command", "health", "diagnostics", "brake", "dump")
}
NODE = {
    k: None
    for k in (
        "rx_depth",
        "state_depth",
        "command_depth",
        "tx_depth",
        "diagnostics_rate",
        "health_period",
        "restart_delay",
        "trace_direction",
        "trace_throttle",
        "event_log_size",
        "accept_commands",
    )
}
CLASS = {
    "extends": None,
    "messages": None,
    "heartbeat": {k: None for k in ("request", "reply", "period", "timeout", "value_max")},
    "ready": Each({k: None for k in ("field", "equals", "status", "clear", "reason")}),
    "status": {"field": None, "bits": None},
    "frames": Each(FRAME),
    "settings": {"restarted_hold": None},
    "node": NODE,
    "topics": TOPICS,
}
# the keys only a board gives; every other key of a board changes one of its class
BOARD_ONLY = ("class", "node_id", "bus", "chip", "crystal_hz")
BOARD = {**{k: v for k, v in CLASS.items() if k != "extends"}, **dict.fromkeys(BOARD_ONLY)}
SCHEMA = {
    "defaults": {"topics": TOPICS, "node": NODE},
    "classes": Each(CLASS),
    "boards": Each(BOARD),
}


class BoardLayers:
    """The layers of boards.yaml; `board` gives one board with all three merged.

    Args:
        content: the loaded boards.yaml.

    Example:
        >>> layers = BoardLayers({"defaults": {"node": {"tx_depth": 1}},
        ...                       "classes": {"odrive": {"node": {"tx_depth": 4}}},
        ...                       "boards": {"elbow": {"class": "odrive", "bus": "can1"}}})
        >>> layers.board("elbow")["node"]["tx_depth"]
        4
    """

    def __init__(self, content):
        for layer in LAYERS:
            if not isinstance(content.get(layer), dict):
                raise ConfigError(f"{FILE}: {layer} is missing or is no mapping")
        self._content = content
        self._check(content, SCHEMA, "")
        for name in content["classes"]:
            self._check_class(name)
        for name, board in content["boards"].items():
            self._check_board(name, board)

    @property
    def defaults(self):
        """The defaults layer."""
        return self._content["defaults"]

    @property
    def classes(self):
        """The class names, in file order."""
        return tuple(self._content["classes"])

    @property
    def boards(self):
        """The board names, in file order."""
        return tuple(self._content["boards"])

    def can_class(self, name):
        """The class `name` over the one it extends, over the defaults; ConfigError for a class the
        file lacks."""
        if name not in self._content["classes"]:
            raise ConfigError(f"{FILE}: class {name} is not in classes")
        own = dict(self._content["classes"][name])
        first = own.pop("extends", None)
        base = self._content["defaults"] if first is None else self.can_class(first)
        return self._merge(base, own, f"classes.{name}")

    def board(self, name):
        """Defaults, class and board merged, {board} and {bus} filled in; ConfigError for a board
        the file lacks or one whose class is not in classes."""
        if name not in self._content["boards"]:
            raise ConfigError(f"{FILE}: board {name} is not in boards")
        board = self._content["boards"][name]
        merged = self._merge(self.can_class(board.get("class")), board, f"boards.{name}")
        return self._filled(merged, {"{board}": name, "{bus}": str(board.get("bus"))})

    def class_of(self, name):
        """The class name of a board."""
        return self._content["boards"][name]["class"]

    def _check_class(self, name):
        """ConfigError for an `extends` that names no class, or one that extends another itself."""
        first = self._content["classes"][name].get("extends")
        if first is None:
            return
        where = f"{FILE}: classes.{name}.extends {first}"
        if first not in self._content["classes"]:
            raise ConfigError(f"{where} is not in classes")
        if "extends" in self._content["classes"][first]:
            raise ConfigError(f"{where} extends a class itself: one step only")

    def _check_board(self, name, board):
        for key in ("class", "node_id", "bus"):
            if key not in board:
                raise ConfigError(f"{FILE}: boards.{name}.{key} is missing")
        if board["class"] not in self._content["classes"]:
            raise ConfigError(f"{FILE}: boards.{name}.class {board['class']} is not in classes")
        base = self.can_class(board["class"])
        self._defined(
            f"boards.{name}", {k: v for k, v in board.items() if k not in BOARD_ONLY}, base
        )

    def _defined(self, where, over, base):
        """ConfigError for a key of `over` that `base` does not define."""
        for key, value in over.items():
            if key not in base:
                raise ConfigError(f"{FILE}: {where}.{key} is defined by no earlier layer")
            if isinstance(value, dict) and isinstance(base[key], dict):
                self._defined(f"{where}.{key}", value, base[key])

    def _check(self, found, schema, where):
        if not isinstance(found, dict):
            raise ConfigError(f"{FILE}: {where or 'the file'} must be a mapping")
        for key, value in found.items():
            sub = schema.schema if isinstance(schema, Each) else schema.get(key, False)
            if sub is False:
                raise ConfigError(f"{FILE}: {where + '.' if where else ''}{key} is an unknown key")
            if isinstance(sub, Each | dict) and isinstance(value, dict):
                self._check(value, sub, f"{where + '.' if where else ''}{key}")

    @classmethod
    def _merge(cls, base, over, where, removing=False):
        """`over` on `base`; `removing`: inside frames and fields, where null removes a name."""
        found = dict(base)
        for key, value in over.items():
            if value is None and removing:
                if key not in found:
                    raise ConfigError(f"{FILE}: {where}.{key} is null, but no earlier layer has it")
                del found[key]
            elif isinstance(value, dict) and isinstance(found.get(key), dict):
                found[key] = cls._merge(found[key], value, f"{where}.{key}", key in REMOVABLE)
            else:
                found[key] = value
        return found

    @classmethod
    def _filled(cls, value, names):
        if isinstance(value, dict):
            return {k: cls._filled(v, names) for k, v in value.items()}
        if isinstance(value, list):
            return [cls._filled(v, names) for v in value]
        if isinstance(value, str):
            for token, text in names.items():
                value = value.replace(token, text)
        return value
