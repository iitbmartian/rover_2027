"""What the widgets read: the state of the rover at one moment, in frozen dataclasses."""

from dataclasses import dataclass, field

from .hardware_data import HardwareView  # hardware screen

UP, PARTLY, WAITING, DOWN = "up", "partly", "waiting", "down"  # the states of a process
OK, WARN, BAD, INFO = "ok", "warn", "bad", "info"  # the kinds of an event


@dataclass(frozen=True)
class ProcessView:
    name: str
    depth: int
    state: str  # UP, PARTLY, WAITING or DOWN
    computer: str = ""
    detail: str = ""
    since: str = ""
    nodes: tuple = ()  # (name, running) pairs of the nodes it starts (run screen)


@dataclass(frozen=True)
class Trace:
    """One graph line: seconds before now, and the value."""

    ages: tuple = ()
    values: tuple = ()


@dataclass(frozen=True)
class WheelView:
    name: str  # fl, fr, bl or br
    fresh: bool = False  # feedback arrived lately and is valid
    angle: float | None = None  # degrees
    speed: float | None = None  # m/s
    angle_target: float | None = None
    speed_target: float | None = None
    angle_trace: Trace = field(default_factory=Trace)
    angle_target_trace: Trace = field(default_factory=Trace)
    speed_trace: Trace = field(default_factory=Trace)
    speed_target_trace: Trace = field(default_factory=Trace)


@dataclass(frozen=True)
class CommandView:
    mode: str = ""
    modes: tuple = ()
    scale: float = 0.5
    source: str = "keys"  # keys or joystick
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    held: tuple = ()  # forward, back, left, right


@dataclass(frozen=True)
class BatteryView:
    known: bool = False
    volts: float = 0.0
    amps: float = 0.0
    level: str = "ok"  # ok, warn or bad, by configs/health/battery.yaml
    volts_trace: Trace = field(default_factory=Trace)
    amps_trace: Trace = field(default_factory=Trace)


@dataclass(frozen=True)
class BusView:
    name: str
    state: str  # up, down or unknown
    detail: str = ""


@dataclass(frozen=True)
class RecordingView:
    on: bool = False
    seconds: float = 0.0


@dataclass(frozen=True)
class EventView:
    when: str
    text: str
    kind: str = INFO


@dataclass(frozen=True)
class Snapshot:
    """Everything the panel draws. brake is None while the brake node is not heard."""

    computer: str = ""
    domain: str = ""
    simulator: str = ""
    brake: bool | None = None
    silence: float | None = None  # s since the last message of the rover, None before the first
    battery: BatteryView = field(default_factory=BatteryView)
    buses: tuple = ()
    processes: tuple = ()
    wheels: tuple = ()
    command: CommandView = field(default_factory=CommandView)
    recording: RecordingView = field(default_factory=RecordingView)
    events: tuple = ()
    busy: str = ""  # the action that runs now, "" when none
    problem: str = ""  # why there is no ROS side, "" when there is
    clock: str = ""  # HH:MM:SS
    revision: int = 0  # grows with every change of the readings
    hardware: HardwareView = field(default_factory=HardwareView)  # hardware screen
