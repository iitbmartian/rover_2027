"""What the screens may ask of the rover, and the sample rover behind `rover panel --demo`."""

import math
import tempfile
import time
from abc import ABC, abstractmethod
from pathlib import Path

from .bench_data import BenchView, FakeBench
from .events import EventLog
from .hardware_fake import FakeHardware
from .params_data import ParamsDesk, ParamsView
from .params_fake import FakeParamPage
from .readings import WHEELS
from .series import Series
from .snapshot import (
    BAD,
    DOWN,
    OK,
    PARTLY,
    UP,
    WAITING,
    WARN,
    ArmMotorView,
    ArmView,
    BatteryView,
    BusView,
    CommandView,
    ProcessView,
    RecordingView,
    Snapshot,
    Trace,
    WheelView,
)
from .topics_data import FakeTopics

SETS = {
    "full": "the full set: CAN, boards, wheel loops, drive, arm and the joystick",
    "bench": "the bench set: CAN, the boards and the Bench node, nothing that drives",
    "stop": "stop all: every process goes down",
}


class Hub(ABC):
    """The one object the screens know. Every action returns at once: its words and its end
    come back as events, and `busy` names the process action that still runs.

    A screen reads snapshot() at most 10 times a second and never keeps a reference to ROS.
    """

    @abstractmethod
    def snapshot(self) -> Snapshot:
        """The state now."""

    @abstractmethod
    def request_brake(self, engage):
        """Ask the brake node to engage (True) or release (False). Only a person calls this."""

    @abstractmethod
    def set_recording(self, on):
        """Start or stop the recording of the rover computer."""

    @abstractmethod
    def process_up(self, name):
        """Start a process, and the processes it needs."""

    @abstractmethod
    def process_down(self, name):
        """Stop a process only."""

    @abstractmethod
    def process_restart(self, name):
        """Stop a process and start it again."""

    @abstractmethod
    def log_path(self, name):  # run screen
        """The log file of a process on this computer, or None when there is none here."""

    @abstractmethod
    def run_set(self, name):
        """One of SETS: "full", "bench" or "stop"."""

    @abstractmethod
    def board_action(self, verb, board):  # hardware screen
        """`rover can start|stop|restart <board>`, in the background: its lines become events."""

    @abstractmethod
    def can_doctor(self):  # hardware screen
        """`rover can doctor`, in the background: its lines come back in snapshot().hardware."""

    @abstractmethod
    def hold(self, keys):
        """The drive keys held now: some of forward, back, left, right. [] lets go."""

    @abstractmethod
    def stop_driving(self):
        """Stop at once, as the space bar does."""

    @abstractmethod
    def choose_mode(self, number):
        """The steering mode 1 to 4."""

    @abstractmethod
    def change_scale(self, steps):
        """The speed scale up (+1) or down (-1) by one step."""

    @abstractmethod
    def toggle_joystick(self):
        """Drive with the joystick instead of the keys, or back."""

    # -- BENCH: the Bench screen's calls, all answered by BenchSession (the dashboard's bench) ---
    @abstractmethod
    def bench_poll(self, mode) -> BenchView:
        """The bench now, and the sign that its screen is still open: BenchSession stops every
        board one second after the polls stop. mode is "duty" or "loops"."""

    @abstractmethod
    def bench_run(self, board, values, seconds):
        """Run one board. values: {box: number}; seconds None for the loops, which hold until a
        stop. ValueError with the reason when refused."""

    @abstractmethod
    def bench_stop(self, board=None):
        """Stop one board, or every board when board is None. Never engages the brake."""

    @abstractmethod
    def bench_leave(self):
        """The Bench screen closes: stop the boards it runs."""

    # -- end of BENCH ---------------------------------------------------------------------------
    # -- PARAMS: the Params screen's calls, answered by ParamPage (the dashboard's page) ---------
    @abstractmethod
    def params_view(self) -> ParamsView:
        """Every row of the tree with its value on the rover and in the file."""

    @abstractmethod
    def params_apply(self, changes):
        """[{"id", "value"}]: the running nodes take the values, the files stay. Returns the
        ParamResult of each row; ValueError with the reason when refused."""

    @abstractmethod
    def params_save(self, changes):
        """Apply, and write the values into the files. As params_apply."""

    @abstractmethod
    def params_restart(self, changes):
        """Write the values and restart what reads them when it starts. The screen asked first."""

    # -- end of PARAMS --------------------------------------------------------------------------
    # -- TOPICS: the Topics screen's calls ------------------------------------------------------
    @abstractmethod
    def topics_watch(self, on):
        """True: subscribe to the topics (the Topics screen shows). False: drop every one."""

    @abstractmethod
    def topics_list(self) -> tuple:
        """TopicView of every topic: type, rate, rate history."""

    @abstractmethod
    def topics_message(self, name) -> str:
        """The latest message of a topic as YAML-like text, "" when none came."""

    @abstractmethod
    def topics_searching(self) -> bool:
        """True for the first seconds of a watch, while discovery still adds topics."""

    # -- end of TOPICS --------------------------------------------------------------------------
    @abstractmethod
    def close(self):
        """End the panel's own work. Nothing that runs on the rover stops."""


class FakeHub(Hub):
    """A rover that moves by itself, for tests and `rover panel --demo`. Calls are kept in `calls`.

    Example:
        >>> hub = FakeHub(clock=lambda: 100.0)
        >>> hub.request_brake(False)
        >>> hub.calls
        [('brake', False)]
    """

    MODES = ("ackermann", "crab", "spot", "explicit")

    NODES = {  # the nodes of a process, for the run screen
        "can": ("can0_bridge", "can1_bridge"),
        "boards": ("fl_board", "fr_board", "bl_board", "br_board"),
        "loops": ("wheel_loops", "swerve_kinematics"),
        "drive": ("drive_adapter",),
        "teleop": ("teleop_keys", "joy_node"),
        "arm": ("arm_driver",),
        "health": ("health_monitor",),
    }

    def __init__(self, clock=time.monotonic, log_dir=None):
        """log_dir: where the sample logs of log_path() live; a temporary folder when None."""
        self._clock = clock
        self._log_dir = Path(log_dir) if log_dir else None
        self._began = clock()
        self.calls = []
        self.events = EventLog(now=lambda: 1_800_000_000 + clock())
        self.brake = True
        self.recording_since = None
        self.closed = False
        self.scale, self.mode, self.joystick = 0.5, 0, False
        self.bench = FakeBench(
            clock, lambda: self.brake, lambda: self._process_state("loops") == UP
        )
        self.held = ()
        self.hardware = FakeHardware()  # hardware screen
        self.page = FakeParamPage()  # PARAMS
        self._params = ParamsDesk(self.page, self.events)
        self.topics = FakeTopics(clock)  # TOPICS
        self.processes = [
            ("can", 0, UP, "pi", "2 buses"),
            ("boards", 1, UP, "pi", "8 of 8"),
            ("loops", 2, PARTLY, "nuc", "swerve_kinematics missing"),
            ("drive", 3, WAITING, "nuc", "waits for loops"),
            ("arm", 2, DOWN, "nuc", ""),
            ("teleop", 0, DOWN, "laptop", ""),
            ("health", 0, UP, "pi,jetson,nuc", "3 of 3"),
        ]
        self.events.add("boards up in 3.1 s", OK)
        self.events.add("loops: swerve_kinematics missing", WARN)
        self.events.add("fr_board: heartbeat late", BAD)

    def _t(self):
        return self._clock() - self._began

    def snapshot(self) -> Snapshot:
        t = self._t()
        volts = 24.6 - 0.002 * t + 0.05 * math.sin(t)
        amps = 6.0 + 3.0 * math.sin(t / 8)
        return Snapshot(
            computer="laptop",
            domain="10",
            brake=self.brake,
            silence=0.0,
            battery=self._battery(t, volts, amps),
            buses=(BusView("can0", "up"), BusView("can1", "down", "bus off")),
            processes=tuple(
                ProcessView(n, d, s, c, x, "3 min" if s == UP else "", self._nodes(n, s))
                for n, d, s, c, x in self.processes
            ),
            arm=self._arm(t),
            wheels=tuple(self._wheel(w, i, t) for i, w in enumerate(WHEELS)),
            command=CommandView(
                self.MODES[self.mode],
                self.MODES,
                self.scale,
                "joystick" if self.joystick else "keys",
                0.4 * self.scale if self.held else 0.0,
                0.0,
                0.2 if "left" in self.held else 0.0,
                self.held,
            ),
            recording=self._recording(),
            events=self.events.view(),
            clock=time.strftime("%H:%M:%S", time.gmtime(1_800_000_000 + self._clock())),
            revision=int(t * 10),
            hardware=self.hardware.view(t),
        )

    def _nodes(self, name, state):  # run screen
        names = self.NODES.get(name, ())
        return tuple(
            (node, state == UP or (state == PARTLY and index < len(names) - 1))
            for index, node in enumerate(names)
        )

    def _battery(self, t, volts, amps) -> BatteryView:
        volts_series, amps_series = Series(300, 0), Series(300, 0)
        for age in range(120, -1, -3):
            volts_series.add(t - age, 24.6 - 0.002 * (t - age) + 0.05 * math.sin(t - age))
            amps_series.add(t - age, 6.0 + 3.0 * math.sin((t - age) / 8))
        return BatteryView(
            True,
            volts,
            amps,
            "ok",
            Trace(volts_series.ages(t), volts_series.values()),
            Trace(amps_series.ages(t), amps_series.values()),
        )

    @staticmethod
    def _wheel(name, index, t) -> WheelView:
        def line(f):
            ages = tuple(a / 10 for a in range(100, -1, -2))
            return Trace(ages, tuple(f(t - a) for a in ages))

        def angle(x):
            return 20 * math.sin(x / 2 + index * 0.3)

        def speed(x):
            return 0.4 + 0.05 * math.sin(x * 3 + index * 0.3)

        def target_angle(x):
            return 20 * math.sin(x / 2 + index * 0.3 + 0.2)

        def target_speed(x):
            return 0.4 + 0.02 * math.sin(x + index)

        return WheelView(
            name,
            True,
            angle(t),
            speed(t),
            target_angle(t),
            target_speed(t),
            line(angle),
            line(target_angle),
            line(speed),
            line(target_speed),
        )

    @staticmethod
    def _arm(t) -> tuple:
        def line(f):
            ages = tuple(a / 10 for a in range(100, -1, -2))
            return Trace(ages, tuple(f(t - a) for a in ages))

        def motor(name, shift):
            def place(x):
                return 1200 + 300 * math.sin(x / 3 + shift)

            def amps(x):
                return 0.5 + 0.2 * math.sin(x * 2 + shift)

            return ArmMotorView(name, place(t), amps(t), 0.2, (), line(place), line(amps))

        def speed(x):
            return 0.3 * math.sin(x / 2)

        return (
            ArmView("shoulder", True, axis="closed loop", asked=speed(t), asked_trace=line(speed)),
            ArmView("elbow", True, axis="idle"),
            ArmView("base", True, (motor("M1", 0.0),)),
            ArmView("wrist", True, (motor("M1", 1.0), motor("M2", 2.0))),
            ArmView("gripper", False, (ArmMotorView("M1"),)),
        )

    def _recording(self) -> RecordingView:
        if self.recording_since is None:
            return RecordingView()
        return RecordingView(True, self._clock() - self.recording_since)

    # -- actions -------------------------------------------------------------------------------
    def request_brake(self, engage):
        self.calls.append(("brake", engage))
        self.brake = engage
        self.events.add("brake engaged" if engage else "brake released", WARN if engage else OK)

    def set_recording(self, on):
        self.calls.append(("record", on))
        self.recording_since = self._clock() if on else None
        self.events.add("recording started" if on else "recording closed", OK)

    def process_up(self, name):
        self.calls.append(("up", name))
        self._set(name, UP)

    def process_down(self, name):
        self.calls.append(("down", name))
        self._set(name, DOWN)

    def process_restart(self, name):
        self.calls.append(("restart", name))
        self.events.add(f"{name} restarted", OK)

    def _set(self, name, state):
        self.processes = [
            (n, d, state if n == name else s, c, "" if n == name else x)
            for n, d, s, c, x in self.processes
        ]
        self.events.add(f"{name} is {state}", OK)

    def log_path(self, name):  # run screen
        if self._log_dir is None:
            self._log_dir = Path(tempfile.mkdtemp(prefix="rover-panel-logs-"))
        path = self._log_dir / f"{name}.log"
        if not path.exists():
            path.write_text(
                f"[INFO] {name} starting\n[WARN] {name}: waiting for the first message\n"
                f"[INFO] {name} is up\n",
                encoding="utf-8",
            )
        return path

    def _process_state(self, name):
        return next((s for n, _, s, _, _ in self.processes if n == name), DOWN)

    def run_set(self, name):
        self.calls.append(("set", name))
        self.bench.session.shut()  # a set takes the wheels over: the bench goes first
        self.events.add(SETS[name], OK)

    def board_action(self, verb, board):  # hardware screen
        self.calls.append(("board", verb, board))
        self.hardware.act(verb, board)
        self.events.add(f"{board} board: {verb} done", OK)

    def can_doctor(self):  # hardware screen
        self.calls.append(("doctor",))
        self.hardware.run_doctor()

    def hold(self, keys):
        self.calls.append(("hold", tuple(keys)))
        self.held = tuple(keys)

    def stop_driving(self):
        self.calls.append(("stop_driving",))
        self.held = ()

    def choose_mode(self, number):
        self.calls.append(("mode", number))
        self.mode = number - 1

    def change_scale(self, steps):
        self.calls.append(("scale", steps))
        self.scale = max(0.1, min(1.0, round(self.scale + 0.1 * steps, 2)))

    def toggle_joystick(self):
        self.calls.append(("joystick",))
        self.joystick = not self.joystick

    # -- BENCH ---------------------------------------------------------------------------------
    def bench_poll(self, mode) -> BenchView:
        return self.bench.poll(mode)

    def bench_run(self, board, values, seconds):
        self.calls.append(("bench_run", board, values, seconds))
        self.bench.session.run(board, values, seconds)

    def bench_stop(self, board=None):
        self.calls.append(("bench_stop", board))
        if board is None:
            self.bench.session.stop_all()
        else:
            self.bench.session.stop(board)

    def bench_leave(self):
        self.calls.append(("bench_leave",))
        self.bench.session.shut()

    # -- end of BENCH ---------------------------------------------------------------------------
    # -- PARAMS ---------------------------------------------------------------------------------
    def params_view(self) -> ParamsView:
        return self._params.view()

    def params_apply(self, changes):
        self.calls.append(("params_apply", changes))
        return self._params.apply(changes)

    def params_save(self, changes):
        self.calls.append(("params_save", changes))
        return self._params.save(changes)

    def params_restart(self, changes):
        self.calls.append(("params_restart", changes))
        return self._params.restart(changes)

    # -- end of PARAMS --------------------------------------------------------------------------
    # -- TOPICS ---------------------------------------------------------------------------------
    def topics_watch(self, on):
        if self.closed:  # the screen may draw once more while the panel ends
            return
        self.calls.append(("topics_watch", on))
        self.topics.watch(on)

    def topics_list(self) -> tuple:
        return self.topics.list()

    def topics_message(self, name) -> str:
        return self.topics.message(name)

    def topics_searching(self) -> bool:
        return self.topics.searching

    # -- end of TOPICS --------------------------------------------------------------------------
    def close(self):
        self.calls.append(("close",))
        self.topics.watch(False)
        self.bench.session.shut()
        self.closed = True
