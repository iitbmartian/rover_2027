"""Status rows made from the machine alone, for `rover can doctor` when no supervisor answers."""

from rover_can_supervisor.bus_watch import BusWatches
from rover_can_supervisor.collector_set import CollectorSet
from rover_can_supervisor.status.can_summary import CanSummary
from rover_can_supervisor.status.readings import BusReading
from rover_can_supervisor.supervisor_settings import SupervisorSettings


class DirectRows:
    """Runs the interface, controller and power collectors once, and shows them as status rows.

    The drivers, managers and boards are not read, so their rows say waiting or off; the doctor
    leaves those checks out when it is given these rows.

    Example:
        rows = DirectRows(config, names_file, values, CommandRunner(), DiskFiles()).rows()
    """

    def __init__(self, config, names_file, values, runner, files, prefix="can_supervisor"):
        self._watches = BusWatches(config, names_file).of(values["buses"])
        settings = SupervisorSettings(values)
        self._collectors = CollectorSet(
            config, self._watches, settings, settings.irq_priority(), runner, files
        )
        self._summary = CanSummary(prefix)

    def rows(self):
        """The status rows of the machine now."""
        reports, system = self._collectors.collect(0.0, {})
        buses = [
            BusReading(
                bus=w.bus,
                interface=w.interface,
                driver_state="waiting",
                manager="off",
                health=None,
                boards=w.boards,
                reports=tuple(reports.get(w.bus, ())),
            )
            for w in self._watches
        ]
        return self._summary.rows(buses, system, "")
