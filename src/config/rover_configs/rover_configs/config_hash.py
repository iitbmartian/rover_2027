"""The hash of what a board's firmware and ROS have to agree on.

A board whose class has a `ready` rule on $config_hash reports the hash it was built with
(CONFIG_HASH of its board_config.h), and its board node compares it with the one computed here. It
covers the board's name and node id, the id shift and bit rate of its bus, its frames, status bits,
protocol version and settings. Units, reasons, topics, queue depths and how often ROS asks for a
heartbeat are not in it, so changing them needs no reflash.

Run: ros2 run rover_configs config_hashes
"""

import binascii
import json

from rover_configs.board_node_parameters import CONFIG_HASH
from rover_configs.loader import ConfigLoader

FRAME_KEYS = ("direction", "type", "length", "period", "timeout", "safe")
FIELD_KEYS = (
    "offset",
    "type",
    "scale",
    "full",
    "invalid",
    "mask",
    "sign",
    "range",
    "counter",
    "constant",
)


class ConfigHashes:
    """The config hash of each board that reports one.

    Example:
        >>> hashes = ConfigHashes(ConfigLoader().load()).all()  # doctest: +SKIP
        >>> list(hashes)  # doctest: +SKIP
        ['fr', 'fl', 'br', 'bl', 'wrist', 'base', 'gripper']
    """

    def __init__(self, config):
        self._config = config

    @classmethod
    def installed(cls):
        """Of the installed configuration, the usual form in a launch file."""
        return cls(ConfigLoader().load())

    def all(self):
        """{board: config hash} of every board with a rule on it, in file order."""
        return {spec.name: self._hash(spec) for spec in self._config.specs if self._reports(spec)}

    @staticmethod
    def _reports(spec):
        rules = spec.layers.get("ready", {})
        return any(rule.get("equals") == CONFIG_HASH for rule in rules.values())

    def _hash(self, spec):
        """16 bit CRC of the agreed values as sorted JSON."""
        text = json.dumps(self._agreed(spec), sort_keys=True, default=self._plain)
        return binascii.crc_hqx(text.encode(), 0xFFFF)

    def _agreed(self, spec):
        layers, node = spec.layers, self._config.node(spec.name)
        return {
            "board": spec.name,
            "node_id": node.node_id,
            "id_shift": self._config.id_shift,
            "bitrate": self._config.bus(node.bus).bitrate,
            "status": layers["status"],
            "protocol_version": layers["ready"]["protocol"]["equals"],
            "settings": layers["settings"],
            "frames": {name: self._frame(frame) for name, frame in layers["frames"].items()},
        }

    @staticmethod
    def _frame(frame):
        found = {key: frame[key] for key in FRAME_KEYS if key in frame}
        found["fields"] = {
            name: {key: rule[key] for key in FIELD_KEYS if key in rule}
            for name, rule in frame["fields"].items()
        }
        return found

    @staticmethod
    def _plain(value):
        """A read only mapping of the loader as a dict, for json."""
        return dict(value)


def main():
    """ros2 run rover_configs config_hashes: a line per board, as its CONFIG_HASH wants it."""
    for board, value in ConfigHashes.installed().all().items():
        print(f"{board:<8} 0x{value:04x}")


if __name__ == "__main__":
    main()
