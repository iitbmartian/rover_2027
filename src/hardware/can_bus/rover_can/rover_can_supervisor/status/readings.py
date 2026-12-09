"""What the rules judge: one reading per bus, board and system, as frozen data. No ROS."""

from dataclasses import dataclass, field

LEVELS = ("ok", "warn", "error")


def worst(levels):
    """The worst of some levels, ok when there are none.

    >>> worst(["ok", "error", "warn"])
    'error'
    """
    return max(levels, key=LEVELS.index, default="ok")


@dataclass(frozen=True)
class Report:
    """What one collector found: a level, a sentence for a problem, and values to show.

    Example:
        >>> Report("warn", "bitrate 250000, configs say 500000", {"iface_bitrate": "250000"}).level
        'warn'
    """

    level: str = "ok"
    text: str = ""  # said in the overall reason when level is not ok
    values: object = field(default_factory=dict)  # {key: text} shown in the status


@dataclass(frozen=True)
class BoardReading:
    """One board of a CanHealth, with what the board collector adds.

    Example:
        >>> BoardReading("fr", "lost", in_state=3.0).state
        'lost'
    """

    name: str
    state: str  # unknown, healthy, unhealthy, lost or stopped
    node_id: int = 0
    reason: str = ""
    in_state: float = -1.0  # s in this state, -1: not known
    rx_rate: float = 0.0  # frames/s
    last_age: float = -1.0  # s since the newest frame, -1: none yet
    heartbeat_delay: float = -1.0  # s from request to reply, -1: not measured
    restarts_recent: int = 0  # restarts the board reported lately
    extra_level: str = "ok"  # what the board collector found
    extra_text: str = ""
    extra_values: object = field(default_factory=dict)


@dataclass(frozen=True)
class HealthReading:
    """One CanHealth of a manager.

    Example:
        >>> HealthReading(True, "ok", 0.1, True, "ok").boards
        ()
    """

    connected: bool
    bus_state: str
    bus_load: float  # 0 to 1
    driver_alive: bool  # the manager hears the driver's diagnostics
    driver_status: str
    unknown_ids: int = 0
    error_frames: int = 0
    boards: tuple = ()  # of BoardReading


@dataclass(frozen=True)
class BusReading:
    """One bus at one time: its driver, its manager, its report and what collectors found.

    Example:
        >>> BusReading("drive", "can_if0", "active", "alive", None, ("fr",)).manager
        'alive'
    """

    bus: str
    interface: str
    driver_state: str  # a lifecycle label, or waiting, or no answer
    manager: str  # alive, silent, waiting or off (not launched)
    health: object  # HealthReading, or None without a manager that answers
    boards: tuple  # names of the boards on the bus
    note: str = ""  # what the keeper does with the driver
    reports: tuple = field(default=())  # of Report: interface, controller
    driver_node: str = ""  # node names, for a hint that names the node to look at
    manager_node: str = ""


@dataclass(frozen=True)
class SystemReading:
    """The machine under the CAN system.

    Example:
        >>> SystemReading(under_voltage=True).under_voltage
        True
    """

    under_voltage: bool = False  # now or since boot
    reports: tuple = ()  # of Report: power, temperature


@dataclass(frozen=True)
class Row:
    """One status of can/status.

    Example:
        >>> Row("can_supervisor: overall", "ok", "2 buses and 9 boards ok", {}).level
        'ok'
    """

    name: str
    level: str
    message: str
    values: object
    hardware_id: str = ""
