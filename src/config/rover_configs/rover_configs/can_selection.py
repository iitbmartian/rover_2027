"""Which CAN buses a launch starts, on which interface, with which boards running."""


class CanSelection:
    """The buses, interfaces and boards that can.launch.py arguments ask for.

    Args:
        files: the LaunchFiles of the installed configs.
        buses: comma list of bus names; empty: every bus with boards.
        channel: empty: the interface of configs/can/buses.yaml; one name: the interface of the
            one bus started; or bus=interface pairs, e.g. `can0=vcan0,can1=vcan0` (tests put both
            buses on one virtual interface; a pair for a bus that is left out is ignored).
        boards: comma list of boards running from the start, empty: all. A bus none of whose
            boards is named is left out, since a driver cannot start with every board stopped.

    Raises ValueError, naming the argument and the way out, for a name that does not exist.

    Example:
        >>> selection = CanSelection(LaunchFiles(), "", "", "fr,fl")  # doctest: +SKIP
        >>> [b.name for b in selection.buses], selection.boards("drive")  # doctest: +SKIP
        (['drive'], ['fr', 'fl'])
    """

    def __init__(self, files, buses, channel, boards):
        self._files = files
        wanted = self._listed(buses)
        started = files.buses(wanted)
        self._boards = self._boards_of(started, self._listed(boards))
        self.buses = [b for b in started if not self._boards or self._boards.get(b.name)]
        self._channels = self._channels_of(channel, self.buses, {b.name for b in files.buses()})

    def channel(self, bus):
        """The interface to give the driver and manager of `bus`, empty: the one of configs/."""
        return self._channels.get(bus, "")

    def boards(self, bus):
        """The boards of `bus` running from the start; empty: all of them."""
        return self._boards.get(bus, [])

    @staticmethod
    def _listed(text):
        return [word.strip() for word in text.split(",") if word.strip()]

    def _boards_of(self, started, boards):
        if not boards:
            return {}
        known = {n.name: n.bus for n in self._files.boards()}
        for name in boards:
            if name not in known:
                raise ValueError(
                    f"no board {name} in configs/can/boards.yaml: boards are {', '.join(known)}"
                )
        found = {}
        for bus in started:
            on_bus = {n.name for n in self._files.nodes_on(bus.name)}
            found[bus.name] = [b for b in boards if b in on_bus]
        started_names = {b.name for b in started}
        for name in boards:
            if known[name] not in started_names:
                raise ValueError(f"board {name} is on {known[name]}, which is not started")
        return found

    def _channels_of(self, text, buses, known):
        names = [b.name for b in buses]
        if not text.strip():
            return {}
        if "=" not in text:
            if len(names) != 1:
                raise ValueError(
                    f"channel:={text} sets one interface but {len(names)} buses start: "
                    "start one (buses:=can0) or give bus=interface pairs, "
                    "e.g. can0=vcan0,can1=vcan0"
                )
            return {names[0]: text.strip()}
        found = {}
        for pair in self._listed(text):
            bus, _, interface = pair.partition("=")
            if not interface:
                raise ValueError(f"channel pair '{pair}' is not bus=interface")
            bus = bus.strip()
            if bus not in known:
                raise ValueError(f"channel names bus {bus}: buses are {', '.join(sorted(known))}")
            if bus in names:  # a bus that is left out needs no interface
                found[bus] = interface.strip()
        return found


__all__ = ["CanSelection"]
