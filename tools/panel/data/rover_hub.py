"""The hub of a real rover: RosSide for the ROS thread, tools/stack for the levels."""

import os
import sys
import threading
import time
from pathlib import Path

import yaml

from app.settings import Settings
from commands.base import Context
from commands.robot.levels import LevelSession
from shell.ros import RosShell

from .bench_data import BenchView
from .events import EventLog
from .hardware_data import HardwareBook  # hardware screen
from .hardware_tool import CanTool  # hardware screen
from .hub import SETS, Hub
from .quiet import EventOutput, QuietShell
from .readings import Readings
from .recorder import Recorder
from .snapshot import BAD, INFO, OK, UP, WARN, LevelView, RecordingView, Snapshot

LOOK = 2.0  # s between two looks at the levels and the recording
WHEEL_RADIUS = 0.15  # m, when the geometry cannot be read (as the dashboard shows)
STEP = 0.1  # of the speed scale, from dashboard.yaml when it says


class Busy(Exception):
    """A level action runs already."""


class RoverHub(Hub):
    """Everything a real rover shows and does. Needs a ROS build for the readings and the keys; the
    levels work without one.

    Example:
        hub = RoverHub(repo, simulator="gazebo")
        hub.request_brake(True)
    """

    def __init__(self, repo, simulator="", computer="", clock=time.monotonic):
        self._repo, self._simulator, self._clock = Path(repo), simulator, clock
        self.events = EventLog()
        settings = Settings.load(self._repo / "tools" / "config.yaml")
        self._settings = settings.panel
        dashboard = yaml.safe_load((self._repo / self._settings.dashboard).read_text("utf-8"))
        self._topics, self._modes = dashboard["topics"], tuple(dashboard["modes"])
        self._scale, self._step = (
            float(dashboard["speed_scale"]),
            float(dashboard["speed_scale_step"]),
        )
        shell = QuietShell(self._repo, self.events)
        context = Context(self._repo, settings, shell, RosShell(shell, settings.ros), "python3")
        self._built = LevelSession(context, simulator, computer, out=EventOutput(self.events))
        self._recorder = Recorder(self._repo, settings.stack.script)
        self._buses = tuple(settings.up.server["can"])
        self._readings = Readings(clock, WHEEL_RADIUS)
        self._dashboard = dashboard  # hardware screen
        self._hardware = HardwareBook(  # hardware screen
            clock, self._bitrates(), self._config_hashes(), expected=self._bus_boards()
        )
        self._health_level = ""  # hardware screen
        self._can = CanTool(self._repo)  # hardware screen
        self._computer_names = ()  # hardware screen
        self._lock = threading.Lock()
        self._levels, self._recording_since, self._busy, self._ros, self._problem = (
            (),
            None,
            "",
            None,
            "",
        )
        self._held, self._domain = (), ""
        self._ended = threading.Event()
        self._start_ros(settings)
        if self._built.error:
            self.events.add(self._built.error, BAD)
        threading.Thread(target=self._watch, daemon=True).start()

    # -- start ---------------------------------------------------------------------------------
    def _start_ros(self, settings):
        """RosSide and the readings, or the reason there is none: levels still work."""
        sys.path.insert(1, str(self._repo / "tools" / "pi"))
        domain = self._built.parts.domain if self._built.session else settings.up.server["domain"]
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        try:
            import rover_up
            from up.ros_side import RosSide

            from .ros_link import RosLink
        except ImportError as error:
            self._problem = f"no ROS readings: {error}. Run `rover build`."
            self.events.add(self._problem, WARN)
            return
        target = rover_up.SIMULATORS[self._simulator] if self._simulator else rover_up.REAL_SETTINGS
        self._ros = RosSide(
            self._repo, rover_up.WHEELS, 0.4, self._repo / target, lambda: self._joystick_on
        )
        RosLink(self._ros.node, self._readings, self._topics, self._buses)
        self._link_hardware()  # hardware screen
        self._domain = str(domain)

    # -- hardware screen -----------------------------------------------------------------------
    def _bitrates(self) -> dict:
        """The bit rate of each CAN bus, from configs/can/buses.yaml; {} when it cannot be read."""
        try:
            text = (self._repo / "configs" / "can" / "buses.yaml").read_text("utf-8")
            return {k: int(v["bitrate"]) for k, v in yaml.safe_load(text)["buses"].items()}
        except (OSError, KeyError, ValueError, TypeError, yaml.YAMLError):
            return {}

    @staticmethod
    def _config_hashes() -> dict:
        """The hash each wheel board should report; {} where rover_configs is not built."""
        try:
            from rover_configs.wheel_boards.parameter_composer import ParameterComposer

            return dict(ParameterComposer.installed().config_hashes())
        except Exception:  # not built, or files missing: the screen shows no hash verdict
            return {}

    def _bus_boards(self) -> dict:
        """The boards of each CAN bus, from configs/can/boards.yaml; {} when it cannot be read."""
        try:
            text = (self._repo / "configs" / "can" / "boards.yaml").read_text("utf-8")
            boards = yaml.safe_load(text)["boards"]
            return {b: [n for n, v in boards.items() if v["bus"] == b] for b in self._buses}
        except (OSError, KeyError, TypeError, yaml.YAMLError):
            return {}

    def _say_health(self, health):
        """An event when the verdict of rover_health changes. It is only said, nothing acts."""
        if health.stale or health.level == self._health_level:
            return
        self._health_level = health.level
        kind = {"ok": OK, "warn": WARN, "error": BAD}.get(health.level, INFO)
        self.events.add(f"health {health.level}: {health.reason}", kind)

    def _link_hardware(self):
        from .hardware_link import HardwareLink

        topics = self._topics
        computers = {
            key.removeprefix("computer_"): topic
            for key, topic in topics.items()
            if key.startswith("computer_")
        }
        HardwareLink(
            self._ros.node,
            self._hardware,
            topics,
            self._buses,
            self._dashboard["boards"],
            self._dashboard["board_heartbeat"],
            computers,
        )
        self._computer_names = tuple(computers)

    @property
    def _joystick_on(self):
        return any(r.name == self._settings.joystick and r.state == UP for r in self._levels)

    # -- reading -------------------------------------------------------------------------------
    def _watch(self):
        """Look at the levels and at the recording, over and over. For a thread of its own."""
        while not self._ended.is_set():
            try:
                rows = self._built.session.rows() if self._built.session else []
                self._levels = tuple(rows)
                self._look_at_recording()
            except Exception as error:  # the next look may work
                self.events.add(f"looking at the levels: {error}", WARN)
            self._ended.wait(LOOK)

    def _look_at_recording(self):
        on = self._recorder.running()
        if on and self._recording_since is None:
            self._recording_since = self._clock()
        elif not on:
            self._recording_since = None

    def snapshot(self) -> Snapshot:
        readings = self._readings
        brake = self._ros.brake if self._ros else None
        since = self._recording_since
        source = "joystick" if self._joystick_on else "keys"
        levels = tuple(
            LevelView(
                r.name, r.depth, r.state, r.computer, r.detail, r.since, r.nodes
            )  # run screen
            for r in self._levels
        )
        hardware = self._hardware.view(self._computer_names)  # hardware screen
        self._say_health(hardware.health)
        return Snapshot(
            computer=self._built.this or os.uname().nodename,
            domain=self._domain,
            simulator=self._simulator,
            brake=brake,
            battery=readings.battery_view(),
            buses=readings.bus_views(self._buses),
            levels=levels,
            wheels=readings.wheel_views(),
            command=readings.command_view(self._scale, source, self._modes, self._held),
            recording=RecordingView(since is not None, self._clock() - since if since else 0.0),
            events=self.events.view(),
            busy=self._busy,
            problem=self._problem,
            clock=time.strftime("%H:%M:%S"),
            revision=readings.changes,
            hardware=hardware,  # hardware screen
        )

    # -- actions that take time ----------------------------------------------------------------
    def _job(self, name, work):
        """Run work() in a thread; one level action at a time."""
        with self._lock:
            if self._busy:
                self.events.add(f"{self._busy} is still running", WARN)
                return
            self._busy = name

        def run():
            try:
                work()
            except (ValueError, OSError, SystemExit) as error:
                self.events.add(f"{name}: {error}", BAD)
            finally:
                self._busy = ""

        threading.Thread(target=run, daemon=True).start()

    def _levels_action(self, name, method, *args):
        session = self._built.session
        if session is None:
            self.events.add(self._built.error or "no levels", BAD)
            return
        self._job(name, lambda: getattr(session, method)(*args))

    def level_up(self, name):
        self._levels_action(f"up {name}", "up", [name])

    def level_down(self, name):
        self._levels_action(f"down {name}", "down", [name])

    def level_restart(self, name):
        self._levels_action(f"restart {name}", "restart", [name])

    def log_path(self, name):  # run screen
        """The log file of a level on this computer, None when there is none here."""
        session = self._built.session
        if session is None:
            return None
        path = session.log_file(name)
        return path if path.exists() else None

    def board_action(self, verb, board):  # hardware screen
        """`rover can <verb> <board>` as a job: what it prints becomes events."""

        def work():
            for line in self._can.board(verb, board)[-3:]:
                self.events.add(line, INFO)
            self.events.add(f"{board} board: {verb} done", OK)

        self._job(f"{verb} {board} board", work)

    def can_doctor(self):  # hardware screen
        """`rover can doctor` as a job: its lines go to the screen's doctor box."""

        def work():
            self._hardware.doctor((), True)
            lines = ()
            try:
                lines = self._can.doctor()
            finally:
                self._hardware.doctor(lines, False)
            self.events.add(f"can doctor: {len(lines)} lines", INFO)

        self._job("can doctor", work)

    def run_set(self, name):
        self.bench_leave()  # a set takes the wheels over: the bench goes first, as in Controller
        if name == "stop":
            self._levels_action("stop all", "down", [])
        else:
            self._levels_action(SETS[name].split(":")[0], "up", list(self._settings.sets[name]))

    def request_brake(self, engage):
        """The brake node answers in up to 3 s: asked in a thread of its own, not as a job."""
        if self._ros is None:
            self.events.add(self._problem or "no ROS", BAD)
            return

        def ask():
            try:
                self.events.add(self._ros.request_brake(engage), WARN if engage else OK)
            except ValueError as error:
                self.events.add(f"brake: {error}", BAD)

        threading.Thread(target=ask, daemon=True).start()

    def set_recording(self, on):
        def work():
            line = self._recorder.start() if on else self._recorder.stop()
            self.events.add(line or ("recording" if on else "recording closed"), OK)
            self._look_at_recording()

        self._job("record" if on else "unrecord", work)

    # -- driving -------------------------------------------------------------------------------
    def hold(self, keys):
        self._held = tuple(keys)
        self._drive(lambda drive: drive.hold(list(keys), False, self._scale))

    def stop_driving(self):
        self._held = ()
        self._drive(lambda drive: drive.hold([], False, self._scale, stop=True))

    def choose_mode(self, number):
        if 0 < number <= len(self._modes):
            self._drive(lambda drive: drive.choose_mode(self._modes[number - 1]))

    def change_scale(self, steps):
        self._scale = max(self._step, min(1.0, round(self._scale + steps * self._step, 3)))

    def toggle_joystick(self):
        name = self._settings.joystick
        if self._joystick_on:
            self.stop_driving()
            self.level_down(name)
        else:
            self.level_up(name)

    def _drive(self, work):
        if self._ros is None:
            self.events.add(self._problem or "no ROS", BAD)
            return
        try:
            work(self._ros.drive)
        except ValueError as error:
            self.events.add(str(error), WARN)

    # -- BENCH: the bench of rover_up, BenchSession through RosSide.bench ----------------------
    def _bench(self):
        """The BenchSession, or ValueError with why there is none: real rover only, and ROS."""
        if self._simulator:
            from up.sim_side import REAL_ONLY

            raise ValueError(REAL_ONLY)
        if self._ros is None:
            raise ValueError(self._problem or "no ROS")
        return self._ros.bench

    def bench_poll(self, mode) -> BenchView:
        try:
            return BenchView.from_poll(mode, self._bench().poll(mode))
        except ValueError as error:
            return BenchView.closed(str(error), mode)

    def bench_duty(self, wheel, drive, steer, seconds):
        self._bench().start_duty(wheel, drive, steer, seconds)

    def bench_setpoint(self, wheel, theta_deg, omega):
        self._bench().set_point(wheel, theta_deg, omega)

    def bench_stop(self, wheel=None):
        bench = self._bench()
        bench.stop_all() if wheel is None else bench.stop(wheel)

    def bench_leave(self):
        """Stop every wheel and drop the node. Nothing to do without a bench."""
        if self._ros is not None and not self._simulator:
            self._ros.bench.shut()

    # -- end of BENCH ---------------------------------------------------------------------------
    def close(self):
        """End the readings and the keys. Levels, brake and recording stay as they are."""
        self._ended.set()
        if self._ros is not None:
            self._ros.close()
