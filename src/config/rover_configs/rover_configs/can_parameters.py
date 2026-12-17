"""The parameters rover_can_bus's can_bus and can_manager read, built for one bus.

Only the values that come from configs/ are built: the bus, the boards and their classes. The
driver's and the manager's own settings (priorities, buffers, timeouts) stay in rover_can_bus's
settings files.
"""

from rover_configs.loader import ConfigError


class CanParameters:
    """Builds the can_bus and can_manager parameters of one bus.

    Example:
        >>> parameters = CanParameters(ConfigLoader().load())  # doctest: +SKIP
        >>> parameters.can_bus("can1")["device"]["wrist"]  # doctest: +SKIP
        {'node_id': 9, 'class': 'wrist'}
    """

    def __init__(self, config):
        self._config = config

    def can_bus(self, bus):
        """{parameter: value} of can_bus for `bus`; ConfigError for a bus without boards."""
        found = self._common(bus)
        found["restart_ms"] = self._config.bus(bus).restart_ms
        found["txqueuelen"] = self._config.bus(bus).txqueuelen
        for node in self._config.nodes_on(bus):  # only the driver has a tx topic per board
            if node.tx_depth is not None:
                found["device"][node.name]["tx_depth"] = node.tx_depth
        found["class"] = {c.name: self._driver_class(c) for c in self._classes(bus)}
        return found

    def can_manager(self, bus):
        """{parameter: value} of can_manager for `bus`; ConfigError for a bus without boards."""
        found = self._common(bus)
        found["class"] = {c.name: self._manager_class(c) for c in self._classes(bus)}
        return found

    def _common(self, bus):
        nodes = self._config.nodes_on(bus)
        if not nodes:
            raise ConfigError(f"can/boards.yaml: no board is on bus {bus}")
        return {
            "channel": self._config.bus(bus).interface,
            "bitrate": self._config.bus(bus).bitrate,
            "id_shift": self._config.id_shift,
            "devices": [n.name for n in nodes],
            "device": {n.name: {"node_id": n.node_id, "class": n.class_name} for n in nodes},
            "classes": [c.name for c in self._classes(bus)],
        }

    def _classes(self, bus):
        names = dict.fromkeys(n.class_name for n in self._config.nodes_on(bus))
        return tuple(self._config.can_class(name) for name in names)

    @staticmethod
    def _driver_class(can_class):
        frames = can_class.frames_to("tx")
        found = {"tx": [f.name for f in frames]}
        for frame in frames:
            entry = {"type": frame.type, "kind": frame.kind, "length": frame.length}
            if frame.safe is not None:
                entry["safe"] = list(frame.safe)
            if frame.at_start is not None:
                entry["at_start"] = frame.at_start
            if frame.cancels:
                entry["cancels"] = list(frame.cancels)
            found[frame.name] = entry
        if can_class.heartbeat_request is not None:
            # beside type, kind and length of the frame, which is named heartbeat
            found.setdefault("heartbeat", {}).update(CanParameters._heartbeat(can_class))
        return found

    @staticmethod
    def _heartbeat(can_class):
        """The heartbeat can_bus sends to the boards of a class, as flat parameters."""
        frame = can_class.frame(can_class.heartbeat_request)
        first, second = frame.field("first"), frame.field("second")
        found = {
            "message": frame.name,
            "period": frame.period,
            "value_max": can_class.settings["heartbeat_value_max"],
            "first": {"offset": first.offset, "type": first.type},
            "second": {"offset": second.offset, "type": second.type},
            "while_type": -1,
            "while_timeout": 0.0,
        }
        if can_class.heartbeat_while is not None:
            stream = can_class.frame(can_class.heartbeat_while)
            found["while_type"] = stream.type
            found["while_timeout"] = stream.timeout
        return found

    @staticmethod
    def _manager_class(can_class):
        found = {
            "rx": [f.name for f in can_class.frames_to("rx")],
            "tx": [f.name for f in can_class.frames_to("tx")],
        }
        if can_class.heartbeat is not None:
            found["heartbeat"] = can_class.heartbeat
        if can_class.heartbeat_request is not None:
            found["heartbeat_request"] = can_class.heartbeat_request
        found["message"] = {f.name: {"type": f.type, "length": f.length} for f in can_class.frames}
        return found


class SupervisorParameters:
    """Builds the can_supervisor parameters: the buses and boards of configs/can, the frame layouts
    of every board class, and the names of each bus's manager from the names file.

    Example:
        >>> parameters = SupervisorParameters(ConfigLoader().load(), names)  # doctest: +SKIP
        >>> parameters.build()["bus"]["can0"]["control_service"]  # doctest: +SKIP
        'can/can0/control'
    """

    # the keys of a manager's block in the names file that the supervisor uses
    MANAGER_NAMES = (
        "health_topic",
        "get_state_service",
        "change_state_service",
        "control_service",
    )

    def __init__(self, config, names):
        self._config = config
        self._names = names

    def build(self):
        """{parameter: value} of can_supervisor; ConfigError for a manager the names file lacks."""
        config = self._config
        buses = [b for b in config.buses if config.nodes_on(b.name)]
        return {
            "bus_names": [b.name for b in buses],
            "bus": {b.name: self._bus(b) for b in buses},
            "devices": [n.name for n in config.nodes],
            "device": {n.name: {"node_id": n.node_id, "class": n.class_name} for n in config.nodes},
            "classes": [c.name for c in config.classes],
            "class": {c.name: self._class(c) for c in config.classes},
        }

    def _bus(self, bus):
        block = (self._names.get(bus.manager) or {}).get("ros__parameters")
        if block is None:
            raise ConfigError(f"can/names.yaml: no block for the manager {bus.manager}")
        found = {
            "interface": bus.interface,
            "driver": bus.driver,
            "manager": bus.manager,
            "bitrate": bus.bitrate,
            "txqueuelen": bus.txqueuelen,
            "restart_ms": bus.restart_ms,
            "boards": [n.name for n in self._config.nodes_on(bus.name)],
        }
        for name in self.MANAGER_NAMES:
            if name not in block:
                raise ConfigError(f"can/names.yaml: {bus.manager} has no {name}")
            found[name] = block[name]
        return found

    @staticmethod
    def _class(can_class):
        found = {}
        if can_class.heartbeat is not None:
            found["heartbeat"] = can_class.heartbeat
        restarted = dict(can_class.settings.get("state_bits", {})).get("restarted")
        if restarted is not None:
            found["restarted_bit"] = restarted
        if can_class.frames:
            found["frames"] = [f.name for f in can_class.frames]
            found["frame"] = {f.name: SupervisorParameters._frame(f) for f in can_class.frames}
        return found

    @staticmethod
    def _frame(frame):
        found = {"direction": frame.direction, "type": frame.type, "length": frame.length}
        if frame.period:
            found["period"] = float(frame.period)
        if frame.fields:
            found["fields"] = [f.name for f in frame.fields]
            # one flat key per value, field.<name>.offset: a field name may hold a dot, and the ROS
            # YAML parser takes the prefix of the next key wrong after a dotted key that holds a map
            for f in frame.fields:
                for key, value in SupervisorParameters._field(f).items():
                    found[f"field.{f.name}.{key}"] = value
        return found

    @staticmethod
    def _field(field):
        found = {
            "offset": field.offset,
            "type": field.type,
            "scale": float(field.scale),
            "unit": field.unit,
        }
        if field.invalid is not None:
            found["invalid"] = field.invalid
        if field.mask is not None:
            found["mask"] = field.mask
        return found
