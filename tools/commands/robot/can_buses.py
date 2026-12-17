"""Which CAN managers a rover can request goes to, from configs/can and the rover_can_bus topics."""

import sys
from dataclasses import dataclass

import yaml


@dataclass(frozen=True)
class BusRequest:
    """What one bus's manager is asked: its control service, and boards (none: the whole stack)."""

    bus: str
    service: str
    boards: tuple


class CanBuses:
    """The buses of the rover.

    Example:
        >>> CanBuses(repo / "configs", topics_file).requests(["wrist"])  # doctest: +SKIP
        (BusRequest('can1', 'can/can1/control', ('wrist',)),)
    """

    def __init__(self, configs, topics_file):
        # rover_configs, read from this checkout without a build
        sys.path.append(str(configs.parent / "src" / "config" / "rover_configs"))
        from rover_configs import ConfigError, ConfigLoader

        try:
            self._config = ConfigLoader(configs).load()
        except ConfigError as error:
            sys.exit(str(error))
        self._topics_file = topics_file

    def requests(self, boards, bus=None) -> tuple:
        """One BusRequest per bus to reach; ends the program on a wrong bus or board name."""
        names = tuple(b.name for b in self._config.buses)
        if bus and bus not in names:
            sys.exit(f"unknown bus: {bus} (known: {', '.join(names)})")
        wanted = self._by_bus(boards, bus)
        used = {node.bus for node in self._config.nodes}  # no manager runs on a bus without boards
        chosen = [b for b in self._config.buses if b.name in used and bus in (None, "", b.name)]
        return tuple(
            BusRequest(b.name, self._service(b.manager), tuple(wanted.get(b.name, ())))
            for b in chosen
            if not boards or b.name in wanted
        )

    def _by_bus(self, boards, bus):
        """{bus: [board, ...]} of the named boards."""
        known = {node.name: node.bus for node in self._config.nodes}
        found = {}
        for board in boards:
            if board not in known:
                sys.exit(f"unknown board: {board} (known: {', '.join(known)})")
            if bus and known[board] != bus:
                sys.exit(f"{board} is on {known[board]}, not on {bus}")
            found.setdefault(known[board], []).append(board)
        return found

    def supervisor_service(self) -> str:
        """The control service of can_supervisor, which answers for every bus."""
        topics = yaml.safe_load(self._topics_file.read_text(encoding="utf-8"))
        try:
            return topics["can_supervisor"]["ros__parameters"]["control_service"]
        except KeyError:
            sys.exit(f"{self._topics_file}: can_supervisor has no control_service")

    def _service(self, manager):
        topics = yaml.safe_load(self._topics_file.read_text(encoding="utf-8"))
        try:
            return topics[manager]["ros__parameters"]["control_service"]
        except KeyError:
            sys.exit(f"{self._topics_file}: {manager} has no control_service")
