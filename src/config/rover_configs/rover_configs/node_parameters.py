"""The parameters of every ROS node that talks to a board, built from the configuration.

One file per node, {node: {ros__parameters: ...}}: the driver and manager of each bus, and the
sensor and actuator nodes of rover_sensors and rover_actuators. A launch file gives a node its file
from here after its own settings file, so the node's own file holds only behaviour settings.
"""

from rover_configs.can_parameters import CanParameters
from rover_configs.loader import ConfigError


def layout(frame, length=True):
    """{type, length, <field>: {offset, type, scale[, mask][, invalid]}} of a frame.

    A dot in a field name nests it: vel_l.direction becomes {vel_l: {direction: ...}}.
    """
    found = {"type": frame.type}
    if length:
        found["length"] = frame.length
    for field in frame.fields:
        entry = {"offset": field.offset, "type": field.type, "scale": field.scale}
        if field.mask is not None:
            entry["mask"] = field.mask
        if field.invalid is not None:
            entry["invalid"] = field.invalid
        *groups, name = field.name.split(".")
        target = found
        for group in groups:
            target = target.setdefault(group, {})
        target[name] = entry
    return found


def size(frame):
    """{type, length} of a frame."""
    return {"type": frame.type, "length": frame.length}


def number(value, where, whole=False):
    """`value` as a float, or as an int with whole=True: a ROS parameter has one type, so a board
    file that says 50 where the node declares a double still reaches it as 50.0.

    ConfigError naming `where` for a value that is no number (a bool included) or, with whole,
    has a fraction.

    Example:
        >>> number(50, "boards/elbow.yaml: gear_ratio")
        50.0
        >>> number(255.0, "boards/wrist.yaml: pwm_max", whole=True)
        255
    """
    if isinstance(value, bool) or not isinstance(value, int | float):
        raise ConfigError(f"{where}: {value!r} is not a number")
    if whole and value != int(value):
        raise ConfigError(f"{where}: {value} is not a whole number")
    return int(value) if whole else float(value)


class NodeParameters:
    """Builds the parameter file content of each node.

    Example:
        >>> files = NodeParameters(ConfigLoader().load()).files()  # doctest: +SKIP
        >>> files["wrist_actuator"]["wrist_actuator"]["ros__parameters"]["device"]  # doctest: +SKIP
        'wrist'
    """

    def __init__(self, config):
        self._config = config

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
        builders = {
            "wheel": self._wheels,
            "wrist": self._wrist,
            "base": self._base,
            "gripper": self._gripper,
            "odrive": self._odrives,
        }
        for can_class in self._config.classes:
            if can_class.name in builders and self._config.nodes_of(can_class.name):
                for name, values in builders[can_class.name](can_class).items():
                    # the board nodes check frame types and node ids against the bus layout
                    found[name] = {**values, "id_shift": self._config.id_shift}
        return found

    def _single(self, can_class):
        nodes = self._config.nodes_of(can_class.name)
        if len(nodes) != 1:
            raise ConfigError(
                f"can/nodes.yaml: one board of class {can_class.name}, found {len(nodes)}"
            )
        return nodes[0]

    @staticmethod
    def _heartbeat(can_class):
        frame = can_class.frame("heartbeat")
        value_max = can_class.settings["heartbeat_value_max"]
        return {**layout(frame), "period": frame.period, "value_max": value_max}

    def _wheels(self, wheel):
        ids = {n.name: n.node_id for n in self._config.nodes_of(wheel.name)}
        actuator = {
            "class": wheel.name,
            "node_id": ids,
            "motors": layout(wheel.frame("motors")),
            "heartbeat": self._heartbeat(wheel),
        }
        sensor = {
            "class": wheel.name,
            "node_id": ids,
            "protocol_version": wheel.settings["protocol_version"],
            "state_bits": dict(wheel.settings["state_bits"]),
            **{n: layout(wheel.frame(n)) for n in ("sensors", "limit", "heartbeat_reply")},
        }
        return {"wheel_actuator": actuator, "wheel_sensor": sensor}

    def _motor_board(self, can_class, readings):
        node = self._single(can_class)
        pwm_max = number(
            self._config.board(node.name).values["pwm_max"],
            f"boards/{node.name}.yaml: pwm_max",
            whole=True,
        )
        command = {**layout(can_class.frame("motors")), "pwm_max": pwm_max}
        actuator = {
            "class": can_class.name,
            "node_id": node.node_id,
            "device": node.name,
            "command": command,
            "heartbeat": self._heartbeat(can_class),
        }
        sensor = {"device": node.name, "class": can_class.name}
        sensor.update({name: layout(can_class.frame(name)) for name in readings})
        return node, actuator, sensor

    def _wrist(self, wrist):
        _, actuator, sensor = self._motor_board(wrist, ("feedback",))
        return {f"{wrist.name}_actuator": actuator, f"{wrist.name}_sensor": sensor}

    def _base(self, base):
        _, actuator, sensor = self._motor_board(base, ("feedback", "limit"))
        return {f"{base.name}_actuator": actuator, f"{base.name}_sensor": sensor}

    def _gripper(self, gripper):
        node, actuator, sensor = self._motor_board(gripper, ("feedback",))
        servo = self._config.board(node.name).values["servo"]
        coerced = {
            key: number(servo[key], f"boards/{node.name}.yaml: servo.{key}", whole=True)
            for key in ("min_value", "max_value")
        }
        actuator["command"]["servo"].update({**dict(servo), **coerced})
        timeout = gripper.frame("feedback").timeout
        for name in ("start", "sensor_check"):
            frame = gripper.frame(name)
            actuator[name] = {**size(frame), "period": frame.period}
        actuator["start"]["readings_timeout"] = timeout
        sensor["start"] = {"readings_timeout": timeout}
        return {f"{gripper.name}_actuator": actuator, f"{gripper.name}_sensor": sensor}

    def _odrives(self, odrive):
        nodes = self._config.nodes_of(odrive.name)
        boards = [self._config.board(n.name).values for n in nodes]
        settings = odrive.settings
        timeout = odrive.frame("heartbeat").timeout
        actuator = {
            "class": odrive.name,
            "heartbeat_timeout": timeout,
            "node_ids": [n.node_id for n in nodes],
            "devices": [n.name for n in nodes],
            "gear_ratios": [
                number(b["gear_ratio"], f"boards/{n.name}.yaml: gear_ratio")
                for n, b in zip(nodes, boards, strict=True)
            ],
            "zero_offsets_turns": [
                number(b["zero_offset_turns"], f"boards/{n.name}.yaml: zero_offset_turns")
                for n, b in zip(nodes, boards, strict=True)
            ],
            **{f: layout(odrive.frame(f)) for f in ("axis_state", "controller_mode")},
            **{f: layout(odrive.frame(f)) for f in ("input_pos", "input_vel")},
            **{k: settings[k] for k in ("closed_loop_state", "position_mode")},
            **{k: settings[k] for k in ("velocity_mode", "passthrough_input")},
        }
        sensor = {
            "heartbeat_timeout": timeout,
            "devices": [n.name for n in nodes],
            "heartbeat": layout(odrive.frame("heartbeat"), length=False),
            "closed_loop_state": settings["closed_loop_state"],
            "success_result": settings["success_result"],
        }
        return {"odrive_actuator": actuator, "odrive_sensor": sensor}
