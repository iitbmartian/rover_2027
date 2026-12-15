"""The parameters of every ROS node that talks to a board, built from the configuration.

One file per node, {node: {ros__parameters: ...}}: the driver and manager of each bus, the one
can_supervisor, and the sensor and actuator node of every board, <board>_sensor and
<board>_actuator. A board node gets class, device, node_id, id_shift and the frame layouts and
values of its one board. A launch file gives a node its file from here after its own settings
file, so the node's own file holds only behaviour settings.
"""

from pathlib import Path

import yaml

from rover_configs.can_parameters import CanParameters, SupervisorParameters
from rover_configs.loader import SOURCE_ROOT, ConfigError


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

    def __init__(self, config, names_file=None):
        self._config = config
        self._names_file = Path(names_file) if names_file else SOURCE_ROOT / "can" / "names.yaml"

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
        found["can_supervisor"] = SupervisorParameters(self._config, self._names()).build()
        builders = {
            "wheel": self._wheel,
            "wrist": self._wrist,
            "base": self._base,
            "gripper": self._gripper,
            "odrive": self._odrive,
        }
        for can_class in self._config.classes:
            if can_class.name in builders:
                for node in self._config.nodes_of(can_class.name):
                    found.update(self._board(can_class, node, builders[can_class.name]))
        return found

    def _names(self):
        try:
            return yaml.safe_load(self._names_file.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError) as error:
            raise ConfigError(f"{self._names_file}: cannot read ({error})") from error

    def _board(self, can_class, node, builder):
        """{<board>_sensor: values, <board>_actuator: values} of one board."""
        sensor, actuator = builder(can_class, node)
        # every board node checks frame types and node ids against the bus layout
        shared = {
            "class": can_class.name,
            "device": node.name,
            "node_id": node.node_id,
            "id_shift": self._config.id_shift,
        }
        return {
            f"{node.name}_sensor": {**shared, **sensor},
            f"{node.name}_actuator": {**shared, **actuator},
        }

    def _wheel(self, wheel, node):
        sensor = {
            "protocol_version": wheel.settings["protocol_version"],
            "state_bits": dict(wheel.settings["state_bits"]),
            **{n: layout(wheel.frame(n)) for n in ("sensors", "limit", "heartbeat_reply")},
        }
        actuator = {"motors": layout(wheel.frame("motors"))}
        return sensor, actuator

    def _motor_board(self, can_class, node, readings):
        pwm_max = number(
            self._config.board(node.name).values["pwm_max"],
            f"boards/{node.name}.yaml: pwm_max",
            whole=True,
        )
        command = {**layout(can_class.frame("motors")), "pwm_max": pwm_max}
        actuator = {"command": command}
        sensor = {name: layout(can_class.frame(name)) for name in readings}
        return sensor, actuator

    def _wrist(self, wrist, node):
        return self._motor_board(wrist, node, ("feedback",))

    def _base(self, base, node):
        return self._motor_board(base, node, ("feedback", "limit"))

    def _gripper(self, gripper, node):
        sensor, actuator = self._motor_board(gripper, node, ("feedback",))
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
        return sensor, actuator

    def _odrive(self, odrive, node):
        board = self._config.board(node.name).values
        settings = odrive.settings
        timeout = odrive.frame("heartbeat").timeout
        # the axis of ArmCommand the board drives: 1 for the first ODrive of can/nodes.yaml
        axis = self._config.nodes_of(odrive.name).index(node) + 1
        sensor = {
            "axis": axis,
            "heartbeat_timeout": timeout,
            "heartbeat": layout(odrive.frame("heartbeat"), length=False),
            "closed_loop_state": settings["closed_loop_state"],
            "success_result": settings["success_result"],
        }
        actuator = {
            "axis": axis,
            "heartbeat_timeout": timeout,
            "gear_ratio": number(board["gear_ratio"], f"boards/{node.name}.yaml: gear_ratio"),
            "zero_offset_turns": number(
                board["zero_offset_turns"], f"boards/{node.name}.yaml: zero_offset_turns"
            ),
            **{f: layout(odrive.frame(f)) for f in ("axis_state", "controller_mode")},
            **{f: layout(odrive.frame(f)) for f in ("input_pos", "input_vel")},
            **{k: settings[k] for k in ("closed_loop_state", "position_mode")},
            **{k: settings[k] for k in ("velocity_mode", "passthrough_input")},
        }
        return sensor, actuator
