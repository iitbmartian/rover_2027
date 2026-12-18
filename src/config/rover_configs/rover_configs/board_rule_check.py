"""The rules of one board's merged layers (can/boards.yaml): its fields name real message fields,
no two share a byte, every byte lies inside the frame and every state field has a unit."""

import struct

from rover_configs.board_messages import COMMAND, FLAGS, STATE
from rover_configs.model import FORMATS


class BoardRuleCheck:
    """Lists the problems of one BoardSpec; an empty list means the rules are sound.

    Example:
        >>> BoardRuleCheck(spec).problems()  # doctest: +SKIP
        []
    """

    def __init__(self, spec):
        self._spec = spec
        self._layers = spec.layers
        self._messages = spec.messages

    def problems(self):
        """One line per problem, naming the class, frame and field."""
        name = self._spec.class_name
        if self._messages not in STATE:
            return [f"{name}: messages must be one of {tuple(STATE)}, got {self._messages}"]
        heartbeat = self._layers.get("heartbeat", {})
        asked = (
            {heartbeat.get("request"), heartbeat.get("reply")} if "request" in heartbeat else set()
        )
        found = []
        for frame_name, frame in self._layers["frames"].items():
            where = f"{name}.{frame_name}"
            found += self._frame_problems(where, frame, frame_name in asked)
        return found + self._reference_problems(name)

    def _frame_problems(self, where, frame, about_heartbeat):
        tx = frame["direction"] == "tx"
        known = COMMAND[self._messages] if tx else STATE[self._messages]
        found, taken = [], {}
        for key, rule in frame["fields"].items():
            at = f"{where}.{key}"
            if key not in known and not about_heartbeat and "counter" not in rule:
                found.append(f"{at}: is no {self._messages} message field")
            if not tx and key in known and "unit" not in rule:
                found.append(f"{at}: a state field needs a unit")
            if "range" in rule and rule.get("unit") != "count":
                found.append(f"{at}: range belongs to a count")
            found += self._byte_problems(at, rule, frame["length"], taken)
        if "send_when" in frame and frame["send_when"] not in FLAGS:
            found.append(f"{where}: send_when {frame['send_when']} is no flag of the command")
        found += [
            f"{where}: unless {f} is no command field"
            for f in frame.get("unless", ())
            if f not in COMMAND[self._messages]
        ]
        return found

    @staticmethod
    def _byte_problems(at, rule, length, taken):
        """Problems of the bytes of one field; `taken` maps a byte to the (field, bits) held.

        Two fields may share a byte when the bits of their masks do not meet.
        """
        if rule.get("type") not in FORMATS:
            return [f"{at}: type {rule.get('type')} is not one of {tuple(FORMATS)}"]
        first = rule["offset"]
        size = struct.calcsize(FORMATS[rule["type"]])
        spans = [(first, size, rule.get("mask", (1 << 8 * size) - 1))]
        if "sign" in rule:
            spans.append((rule["sign"]["offset"], 1, 0xFF))
        found = []
        for offset, count, bits in spans:
            if not 0 <= offset <= length - count:
                found.append(
                    f"{at}: offset {offset} with {count} bytes leaves the {length} byte frame"
                )
            for place in range(count):
                found += BoardRuleCheck._share_problems(
                    at, offset + place, (bits >> 8 * place) & 0xFF, taken
                )
        return found

    @staticmethod
    def _share_problems(at, byte, bits, taken):
        """Problems of one byte: `bits` of it, against the (field, bits) already in `taken`."""
        found = [
            f"{at}: byte {byte} is also used by {other}"
            for other, other_bits in taken.get(byte, ())
            if bits & other_bits
        ]
        taken.setdefault(byte, []).append((at, bits))
        return found

    def _reference_problems(self, name):
        """The `ready` and `status` rules name a frame and a field that exist."""
        found = []
        references = [(f"{name}.status", self._layers.get("status", {}).get("field"))]
        references += [
            (f"{name}.ready.{rule}", body.get("field"))
            for rule, body in self._layers.get("ready", {}).items()
        ]
        for where, reference in references:
            if reference is None:
                continue
            frame, _, field = reference.partition(".")
            frames = self._layers["frames"]
            if frame not in frames or field not in frames[frame]["fields"]:
                found.append(f"{where}: {reference} is no field of a frame of the class")
        return found
