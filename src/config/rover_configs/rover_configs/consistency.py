"""Checks a RoverConfig as a whole: ids, frame sizes, field ranges and the rules of every board."""

from collections import Counter

from rover_configs.board_rule_check import BoardRuleCheck
from rover_configs.model import FORMATS, FRAME_BYTES, KINDS

ID_BITS = 11  # standard CAN id
TOPICS_OF_PATTERN = ("rx", "tx", "health")  # the board topics the drivers and supervisor take


class ConsistencyCheck:
    """Lists every problem of a loaded configuration; an empty list means consistent.

    Example:
        >>> ConsistencyCheck(ConfigLoader().load()).problems()  # doctest: +SKIP
        []
    """

    def __init__(self, config):
        self._config = config

    def problems(self):
        """One line per problem, naming the bus, node, class, frame or field."""
        found = self._node_problems()
        for can_class in self._config.classes:
            found += self._class_problems(can_class)
        return found + self._topic_problems() + self._rule_problems()

    def _topic_problems(self):
        """The drivers and the supervisor take one pattern for the topics of every board, so a board
        whose rx, tx or health topic is not the pattern of defaults.topics is refused."""
        config, found = self._config, []
        for key in TOPICS_OF_PATTERN if config.specs else ():
            pattern = config.topics.get(key)
            if pattern is None or pattern.count("{board}") != 1:
                found.append(f"can/boards.yaml: defaults.topics.{key} needs one {{board}}")
                continue
            found += [
                f"can/boards.yaml: {spec.name}: topics.{key} {spec.layers['topics'][key]} is not "
                f"{config.topic(spec.name, key)}, the drivers take one pattern for every board"
                for spec in config.specs
                if spec.layers["topics"][key] != config.topic(spec.name, key)
            ]
        return found

    def _rule_problems(self):
        """The rules of each distinct class once, as its first board has them merged."""
        found, seen = [], set()
        for spec in self._config.specs:
            key = (spec.class_name, repr(spec.layers.get("frames")))
            if key not in seen:
                seen.add(key)
                found += BoardRuleCheck(spec).problems()
        return found

    def _node_problems(self):
        config, found = self._config, []
        classes = {c.name for c in config.classes}
        largest = (1 << (ID_BITS - config.id_shift)) - 1
        for bus in config.buses:
            counts = Counter(n.node_id for n in config.nodes_on(bus.name))
            found += [
                f"{bus.name}: node_id {i} is used {c} times" for i, c in counts.items() if c > 1
            ]
        for node in config.nodes:
            if node.class_name not in classes:
                found.append(f"{node.name}: class {node.class_name} is not in classes")
            if not 0 <= node.node_id <= largest:
                found.append(f"{node.name}: node_id {node.node_id} is outside 0..{largest}")
        return found

    def _class_problems(self, can_class):
        where, found = can_class.name, []
        types = 1 << self._config.id_shift
        for direction in ("rx", "tx"):
            counts = Counter(f.type for f in can_class.frames_to(direction))
            found += [
                f"{where}: {direction} type {t} is used {c} times"
                for t, c in counts.items()
                if c > 1
            ]
        tx = {f.name for f in can_class.frames_to("tx")}
        rx = {f.name for f in can_class.frames_to("rx")}
        if can_class.heartbeat is not None and can_class.heartbeat not in rx:
            found.append(f"{where}: heartbeat {can_class.heartbeat} is not an rx frame")
        if can_class.heartbeat_request is not None and can_class.heartbeat_request not in tx:
            found.append(
                f"{where}: heartbeat_request {can_class.heartbeat_request} is not a tx frame"
            )
        if can_class.heartbeat_while is not None:
            streams = {f.name: f for f in can_class.frames_to("rx")}
            if can_class.heartbeat_request is None:
                found.append(f"{where}: heartbeat_while needs a heartbeat_request")
            elif can_class.heartbeat_while not in streams:
                found.append(
                    f"{where}: heartbeat_while {can_class.heartbeat_while} is not an rx frame"
                )
            elif not streams[can_class.heartbeat_while].timeout:
                found.append(f"{where}: heartbeat_while {can_class.heartbeat_while} has no timeout")
        for frame in can_class.frames:
            name = f"{where}.{frame.name}"
            if not 0 <= frame.type < types:
                found.append(f"{name}: type {frame.type} is outside 0..{types - 1}")
            if not 0 <= frame.length <= FRAME_BYTES:
                found.append(f"{name}: length {frame.length} does not fit 8 bytes")
            found += self._direction_problems(name, frame, tx)
            for field in frame.fields:
                found += self._field_problems(f"{name}.{field.name}", field, frame.length)
        return found

    @staticmethod
    def _direction_problems(name, frame, tx):
        if frame.direction == "rx":
            extra = (
                frame.kind or frame.safe is not None or frame.at_start is not None or frame.cancels
            )
            return (
                [f"{name}: an rx frame takes no kind, safe, at_start or cancels"] if extra else []
            )
        if frame.direction != "tx":
            return [f"{name}: direction must be rx or tx, got {frame.direction}"]
        found = []
        if frame.kind not in KINDS:
            found.append(f"{name}: kind must be one of {KINDS}, got {frame.kind}")
        if frame.safe is not None and (
            len(frame.safe) != frame.length or not all(0 <= b <= 255 for b in frame.safe)
        ):
            found.append(f"{name}: safe must be {frame.length} bytes of 0..255")
        found += [
            f"{name}: cancels {c}, which is not a tx frame" for c in frame.cancels if c not in tx
        ]
        return found

    @staticmethod
    def _field_problems(name, field, length):
        if field.type not in FORMATS:
            return [f"{name}: type {field.type} is not one of {tuple(FORMATS)}"]
        found = []
        if not 0 <= field.offset <= length - field.size:
            found.append(f"{name}: offset {field.offset} with {field.size} bytes leaves the frame")
        if field.scale == 0.0:
            found.append(f"{name}: scale must not be zero")
        bounds = field.raw_range
        if bounds is None:
            if field.invalid is not None or field.mask is not None:
                found.append(f"{name}: float32 takes no invalid or mask")
            return found
        low, high = bounds
        if field.invalid is not None and not low <= field.invalid <= high:
            found.append(f"{name}: invalid {field.invalid} is outside {low}..{high}")
        if field.mask is not None and low < 0:
            found.append(f"{name}: mask needs an unsigned type, not {field.type}")
        elif field.mask is not None and not 0 < field.mask <= high - low:
            found.append(f"{name}: mask {field.mask} does not fit {field.type}")
        return found
