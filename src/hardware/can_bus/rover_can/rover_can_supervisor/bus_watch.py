"""The names the supervisor needs for one bus, from configs/ and the CAN topic names file."""

from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class BusWatch:
    """One bus of configs/can/buses.yaml with the names of its driver, manager and boards.

    Example:
        >>> watch = BusWatch("drive", "can_if0", "can_bus_can0", "can_manager_can0", ("fr",),
        ...                  "can/can0/health", "can_bus_can0/get_state",
        ...                  "can_bus_can0/change_state", "can/can0/control")
        >>> watch.driver
        'can_bus_can0'
    """

    bus: str
    interface: str  # the kernel's name of the CAN interface
    driver: str  # node name
    manager: str  # node name
    boards: tuple  # names, in the order of configs/can/nodes.yaml
    health_topic: str  # CanHealth of the manager, latched
    get_state_service: str  # lifecycle of the driver
    change_state_service: str
    control_service: str  # CanControl of the manager


class BusWatches:
    """The BusWatch of every bus (or the buses named), read from a RoverConfig and the names file.

    The manager's block of the names file (rover_can config/can_topics.yaml, named like the manager)
    holds its health topic, its control service and the driver's lifecycle services, so the
    supervisor repeats no name.

    Example:
        >>> watches = BusWatches(config, Path("can_topics.yaml")).of("")  # doctest: +SKIP
        >>> [w.bus for w in watches]  # doctest: +SKIP
        ['drive', 'payload']
    """

    def __init__(self, config, names_file):
        self._config = config
        self._names = yaml.safe_load(Path(names_file).read_text(encoding="utf-8"))

    def of(self, wanted):
        """The watches of the buses in `wanted`, a comma list; empty: every bus with boards.

        Raises ValueError for a bus that is not in configs/can/buses.yaml, or has no boards.
        """
        names = [n.strip() for n in wanted.split(",") if n.strip()]
        used = [b for b in self._config.buses if self._config.nodes_on(b.name)]
        unknown = sorted(set(names) - {b.name for b in used})
        if unknown:
            raise ValueError(
                f"no boards on bus {', '.join(unknown)}: buses are {self._bus_names(used)}"
            )
        return [self._watch(b) for b in used if not names or b.name in names]

    @staticmethod
    def _bus_names(buses):
        return ", ".join(b.name for b in buses)

    def _watch(self, bus):
        block = self._names.get(bus.manager)
        if block is None:
            raise ValueError(f"the names file has no block for the manager {bus.manager}")
        names = block["ros__parameters"]
        return BusWatch(
            bus=bus.name,
            interface=bus.interface,
            driver=bus.driver,
            manager=bus.manager,
            boards=tuple(n.name for n in self._config.nodes_on(bus.name)),
            health_topic=names["health_topic"],
            get_state_service=names["get_state_service"],
            change_state_service=names["change_state_service"],
            control_service=names["control_service"],
        )
