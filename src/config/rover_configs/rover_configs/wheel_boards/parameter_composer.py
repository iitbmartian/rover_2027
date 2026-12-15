"""Turn the wheel board configuration into the parameters of the nodes, for launch files.

A launch file gives each node the dict of its name after the node's own YAML, so these values win.
The can_bus and can_manager dicts replace only their wheel class entries.
"""

import binascii
import dataclasses
import json

from rover_configs.wheel_boards.config_loader import ConfigLoader

HEARTBEAT_REPLY = "heartbeat_reply"
RECEIVED = ("sensors", "limit", HEARTBEAT_REPLY)
SENT = ("motors", "heartbeat")


def config_hash(config, wheel):
    """16 bit CRC of every value one board is built from; the board reports it back."""
    values = dataclasses.asdict(config)
    del values["boards"], values["unconfirmed"]
    values["board"] = dataclasses.asdict(config.board(wheel))
    return binascii.crc_hqx(json.dumps(values, sort_keys=True).encode(), 0xFFFF)


class ParameterComposer:
    """Node parameters from a WheelConfig, as nested dicts that launch_ros accepts.

    Example:
        >>> composer = ParameterComposer(ConfigLoader().load())  # doctest: +SKIP
        >>> composer.for_node("fr_actuator")["motors"]["type"]  # doctest: +SKIP
        9
        >>> hashes = composer.config_hashes()  # doctest: +SKIP
        >>> hashes["fr"] == composer.for_node("fr_sensor")["config_hash"]  # doctest: +SKIP
        True
    """

    def __init__(self, config):
        self._config = config

    @classmethod
    def installed(cls):
        """A composer of the installed configuration, the usual form in a launch file."""
        return cls(ConfigLoader().load())

    def for_node(self, node):
        """Parameters of <wheel>_actuator, <wheel>_sensor (fr_sensor, ...), can_bus or can_manager.

        can_bus and can_manager stand for the driver and the manager of any bus: their wheel class
        entries are the same on every bus.

        Raises:
            KeyError: another node name.
        """
        shared = {"can_bus": self._can_bus, "can_manager": self._can_manager}
        if node in shared:
            return shared[node]()
        wheel, _, side = node.rpartition("_")
        if wheel not in self._node_ids() or side not in ("actuator", "sensor"):
            raise KeyError(node)
        return self._actuator(wheel) if side == "actuator" else self._sensor(wheel)

    def config_hashes(self):
        """{wheel: config_hash} of every wheel board, as the launch gives it to <wheel>_sensor."""
        return {b.wheel: config_hash(self._config, b.wheel) for b in self._config.boards}

    def _node_ids(self):
        return {b.wheel: b.node_id for b in self._config.boards}

    def _layout(self, name):
        frame = self._config.frame(name)
        layout = {"type": frame.type, "length": frame.length}
        for field in frame.fields:
            entry = {"offset": field.offset, "type": field.type, "scale": field.scale}
            if field.invalid is not None:
                entry["invalid"] = field.invalid
            layout[field.name] = entry
        return layout

    def _actuator(self, wheel):
        c = self._config
        motors = {**self._layout("motors"), "period": c.motors_period, "raw_max": c.motors_raw_max}
        heartbeat = {
            **self._layout("heartbeat"),
            "period": c.heartbeat_period,
            "value_max": c.heartbeat_value_max,
        }
        return {
            "device": wheel,
            "node_id": self._node_ids()[wheel],
            "motors": motors,
            "heartbeat": heartbeat,
        }

    def _sensor(self, wheel):
        c = self._config
        return {
            "device": wheel,
            "node_id": self._node_ids()[wheel],
            "protocol_version": c.protocol_version,
            "config_hash": config_hash(c, wheel),
            "state_bits": dict(c.state_bits),
            **{name: self._layout(name) for name in RECEIVED},
        }

    def _size(self, name):
        frame = self._config.frame(name)
        return {"type": frame.type, "length": frame.length}

    def _bus(self, wheel_class):
        c = self._config
        return {"bitrate": c.bitrate, "id_shift": c.id_shift, "class": {"wheel": wheel_class}}

    def _can_bus(self):
        c = self._config
        motors = {**self._size("motors"), "kind": c.motors_kind, "safe": list(c.motors_safe)}
        heartbeat = {**self._size("heartbeat"), "kind": c.heartbeat_kind}
        return self._bus({"tx": list(SENT), "motors": motors, "heartbeat": heartbeat})

    def _can_manager(self):
        return self._bus(
            {
                "rx": list(RECEIVED),
                "tx": list(SENT),
                "heartbeat": HEARTBEAT_REPLY,
                "heartbeat_request": "heartbeat",
                "message": {name: self._size(name) for name in RECEIVED + SENT},
            }
        )
