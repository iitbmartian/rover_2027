"""Every machine collector of the supervisor, built from the settings and configs/, run together."""

from rover_can_supervisor.collectors.controller import ControllerCollector
from rover_can_supervisor.collectors.interface import InterfaceCollector, InterfaceExpectation
from rover_can_supervisor.collectors.power import PowerCollector


class CollectorSet:
    """The interface, controller and power collectors, each switched by its setting.

    Args:
        config: the RoverConfig of configs/.
        watches: the BusWatch list; each bus gets an interface and a controller collector.
        settings: the SupervisorSettings (interface_check, controller_check, power_check, ...).
        irq_priority: configs/can/driver.yaml irq_priority.
        runner, files: the machine (CommandRunner and DiskFiles, or fakes).

    Example:
        collectors = CollectorSet(config, watches, settings, 85, CommandRunner(), DiskFiles())
        reports, system = collectors.collect(now, {"drive": False})
    """

    def __init__(self, config, watches, settings, irq_priority, runner, files):
        self._settings = settings
        self._interfaces, self._controllers = {}, {}
        self._power = None
        for watch in watches:
            bus = config.bus(watch.bus)
            if settings.interface_check:
                expected = InterfaceExpectation(
                    bus.interface, bus.bitrate, bus.txqueuelen, bus.restart_ms
                )
                self._interfaces[watch.bus] = InterfaceCollector(
                    expected, runner, settings.setup_command, settings.command_limit
                )
            if settings.controller_check:
                self._controllers[watch.bus] = ControllerCollector(
                    bus.interface,
                    files,
                    runner,
                    irq_priority,
                    settings.flat_after,
                    settings.kernel_log,
                    settings.log_lines,
                    settings.log_window,
                    settings.command_limit,
                )
        if settings.power_check:
            self._power = PowerCollector(
                runner, files, settings.temperature_warn, settings.command_limit
            )

    def collect(self, now, expecting_traffic):
        """({bus: [Report]}, SystemReading or None). expecting_traffic: {bus: a board is silent}."""
        reports = {}
        for bus, collector in self._interfaces.items():
            reports.setdefault(bus, []).append(collector.collect())
        for bus, collector in self._controllers.items():
            reports.setdefault(bus, []).append(
                collector.collect(now, expecting_traffic.get(bus, False))
            )
        return reports, self._power.collect() if self._power else None
