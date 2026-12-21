"""The hub of a real rover: RosSide for the ROS thread, tools/stack for the processes."""

import os
import sys
import threading
import time
from functools import cached_property
from pathlib import Path

import yaml

from app.settings import Settings
from commands.base import Context
from commands.robot.processes import ProcessSession
from shell.ros import RosShell

from .arm_readings import ArmReadings
from .battery import BatteryJudge, BatteryLimits
from .bench_data import BenchView
from .bench_remote import PAGE, BenchChoice
from .events import EventLog
from .hardware_data import HardwareBook  # hardware screen
from .hardware_tool import CanTool  # hardware screen
from .hub import SETS, Hub
from .opener import Opener
from .params_data import ParamsDesk, ParamsView
from .quiet import EventOutput, QuietShell
from .readings import Readings
from .recorder import Recorder
from .snapshot import BAD, INFO, OK, UP, WARN, ProcessView, RecordingView, Snapshot
from .topics_ros import RosTopics

CONNECTING = "connecting to the boards..."
LOOK = 2.0  # s between two looks at the processes and the recording
WHEEL_RADIUS = 0.15  # m, when the geometry cannot be read (as the dashboard shows)
STEP = 0.1  # of the speed scale, from dashboard.yaml when it says


class Busy(Exception):
    """A process action runs already."""


class _NoJoystick:
    """The panel starts no joystick of its own: the Restarter has none to restart."""

    running = False


class RoverHub(Hub):
    """Everything a real rover shows and does. Needs a ROS build for the readings and the keys; the
    processes work without one.

    Example:
        hub = RoverHub(repo, simulator="gazebo")
        hub.request_brake(True)
    """

    _choice = None  # BenchChoice, made at the first use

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
        self._built = ProcessSession(context, simulator, computer, out=EventOutput(self.events))
        self._recorder = Recorder(self._repo, settings.stack.script)
        self._buses = tuple(settings.up.server["can"])
        judge = BatteryJudge(BatteryLimits.load(self._repo))
        self._readings = Readings(clock, WHEEL_RADIUS, battery=judge)
        self._arm = ArmReadings(clock, ArmReadings.motor_names(self._repo))
        self._dashboard = dashboard  # hardware screen
        self._hardware = HardwareBook(  # hardware screen
            clock, self._bitrates(), self._config_hashes(), expected=self._bus_boards()
        )
        self._health_level = ""  # hardware screen
        self._can = CanTool(self._repo)  # hardware screen
        self._computer_names = ()  # hardware screen
        self._lock = threading.Lock()
        self._processes, self._recording_since, self._busy, self._ros, self._problem = (
            (),
            None,
            "",
            None,
            "",
        )
        self._held, self._domain = (), ""
        self._desk, self._topics_ros = None, None  # PARAMS, TOPICS
        self._ended = threading.Event()
        self._start_ros(settings)
        if self._built.error:
            self.events.add(self._built.error, BAD)
        threading.Thread(target=self._watch, daemon=True).start()

    # -- start ---------------------------------------------------------------------------------
    def _start_ros(self, settings):
        """RosSide and the readings, or the reason there is none: processes still work."""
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
        self._ros = RosSide(self._repo, self._repo / target, lambda: self._joystick_on)
        RosLink(self._ros.node, self._readings, self._topics, self._buses, self._arm)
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
        """The hash each board should report; {} where rover_configs is not built."""
        try:
            from rover_configs.config_hash import ConfigHashes

            return dict(ConfigHashes.installed().all())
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
        return any(r.name == self._settings.joystick and r.state == UP for r in self._processes)

    # -- reading -------------------------------------------------------------------------------
    def _watch(self):
        """Look at the processes and at the recording, over and over. For a thread of its own."""
        while not self._ended.is_set():
            try:
                rows = self._built.session.rows() if self._built.session else []
                self._processes = tuple(rows)
                self._look_at_recording()
            except Exception as error:  # the next look may work
                self.events.add(f"looking at the processes: {error}", WARN)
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
        processes = tuple(
            ProcessView(
                r.name, r.depth, r.state, r.computer, r.detail, r.since, r.nodes
            )  # run screen
            for r in self._processes
        )
        hardware = self._hardware.view(self._computer_names)  # hardware screen
        self._say_health(hardware.health)
        return Snapshot(
            computer=self._built.this or os.uname().nodename,
            domain=self._domain,
            simulator=self._simulator,
            brake=brake,
            silence=readings.silence(),
            battery=readings.battery_view(),
            buses=readings.bus_views(self._buses),
            processes=processes,
            wheels=readings.wheel_views(),
            arm=self._arm.views(),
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
        """Run work() in a thread; one process action at a time."""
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

    def _processes_action(self, name, method, *args):
        session = self._built.session
        if session is None:
            self.events.add(self._built.error or "no processes", BAD)
            return
        self._job(name, lambda: getattr(session, method)(*args))

    def process_up(self, name):
        self._processes_action(f"up {name}", "up", [name])

    def process_down(self, name):
        self._processes_action(f"down {name}", "down", [name])

    def process_restart(self, name):
        self._processes_action(f"restart {name}", "restart", [name])

    def log_path(self, name):  # run screen
        """The log file of a process on this computer, None when there is none here."""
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
        self._bench_shut()  # a set takes the wheels over: the bench goes first, as in Controller
        if name == "stop":
            self._processes_action("stop all", "down", [])
        else:
            self._processes_action(SETS[name].split(":")[0], "up", list(self._settings.sets[name]))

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

    @cached_property
    def _opener(self):
        """Opens the bench and the drive node, which can take seconds on a bad link."""
        return Opener(lambda words: self.events.add(words, BAD))

    # -- driving -------------------------------------------------------------------------------
    def hold(self, keys):
        self._held = tuple(keys)
        self._drive(lambda drive: drive.hold(list(keys), False, self._scale), opens=bool(keys))

    def stop_driving(self):
        self._held = ()
        self._drive(lambda drive: drive.hold([], False, self._scale, stop=True), opens=False)

    def choose_mode(self, number):
        if 0 < number <= len(self._modes):
            self._drive(lambda drive: drive.choose_mode(self._modes[number - 1]))

    def change_scale(self, steps):
        self._scale = max(self._step, min(1.0, round(self._scale + steps * self._step, 3)))

    def toggle_joystick(self):
        name = self._settings.joystick
        if self._joystick_on:
            self.stop_driving()
            self.process_down(name)
        else:
            self.process_up(name)

    def _drive(self, work, opens=True):
        """opens: work makes the drive node when there is none. A release does not."""
        if self._ros is None:
            self.events.add(self._problem or "no ROS", BAD)
            return
        if self._opener.busy:  # it holds the lock of every node: nothing drives meanwhile
            return
        if not self._ros.drive.open:  # no keys make the node ready; a held key comes again
            if opens:
                self._opener.start(lambda: self._ros.drive.hold([], False, self._scale))
            return
        try:
            work(self._ros.drive)
        except ValueError as error:
            self.events.add(str(error), WARN)

    # -- BENCH: the bench of rover_up: the running dashboard's, else BenchSession in RosSide ----
    def _bench(self):
        """The bench to use now, or ValueError with why there is none: real rover only."""
        if self._simulator:
            from up.sim_side import REAL_ONLY

            raise ValueError(REAL_ONLY)
        if self._choice is None:
            from up.server_file import ServerFile

            self._choice = BenchChoice(ServerFile().read, self._own_bench, self._domain)
        return self._choice.now()

    def _own_bench(self):
        if self._ros is None:
            raise ValueError(self._problem or "no ROS")
        return self._ros.bench

    def bench_poll(self, mode) -> BenchView:
        try:
            if self._opener.busy:
                return BenchView.closed(CONNECTING, mode)
            bench = self._bench()
            if not self._choice.shared and not bench.open:
                self._opener.start(lambda: bench.poll(mode, PAGE))
                return BenchView.closed(CONNECTING, mode)
            return BenchView.from_poll(mode, bench.poll(mode, PAGE))
        except ValueError as error:
            return BenchView.closed(str(error), mode)

    def bench_run(self, board, values, seconds):
        self._bench().run(board, values, seconds, PAGE)

    def bench_stop(self, board=None):
        if self._opener.busy:  # no node yet, so nothing runs
            return
        bench = self._bench()
        bench.stop_all() if board is None else bench.stop(board)

    def bench_leave(self):
        """Stop the boards the panel runs. Those of the dashboard run on."""
        if self._simulator or self._opener.busy:
            return
        try:
            self._bench().leave(PAGE)
        except ValueError:  # no bench, or it ended: its boards stop a second after the last poll
            pass

    def _bench_shut(self):
        """Stop every board, and drop the panel's own node: another program takes the boards."""
        if not self._simulator:
            self._opener.then(self._shut_now)

    def _shut_now(self):
        try:
            bench = self._bench()
            bench.stop_all() if self._choice.shared else bench.shut()
        except ValueError as error:
            if self._ros is not None:
                self.events.add(f"bench: {error}", WARN)

    # -- end of BENCH ---------------------------------------------------------------------------
    # -- PARAMS: ParamPage of rover_up, with its own Restarter ----------------------------------
    def _page(self):
        """The ParamsDesk, made at the first use; ValueError with why there is none."""
        if self._desk is None:
            if self._ros is None or self._ros.params is None:
                raise ValueError(self._problem or "no ROS: run `rover build`")
            self._desk = ParamsDesk(self._param_page(), self.events)
        return self._desk

    def _param_page(self):
        from up.restarter import Restarter

        from params.file_values import FileValues
        from params.file_watch import FileWatch
        from params.keep_route import KeepRoute
        from params.live_params import LiveParams
        from params.param_page import ParamPage

        link = self._pi_link()
        target = self._simulator or "real"
        keep = None  # a simulator has no other computer
        if not self._simulator:
            direct = link.store if link else lambda *_: self._no_pi()
            keep = KeepRoute(self._file_send(), direct, self._said_save).store
        live = LiveParams(
            self._repo,
            FileValues(self._repo, target),
            FileWatch(self._repo),
            self._ros.params,
            keep,
        )
        if link is None:
            end, can = self._no_pi_end, self._no_pi
        else:
            end, can = link.restart_nodes, link.restart_can
        restart = Restarter(
            self._ros.params.running, end, _NoJoystick(), self._ros.drive.shut, lambda: None
        )
        return ParamPage(self._repo, live, live.files, self._ros.params, restart, can)

    def _pi_link(self):
        """What restarts nodes: the simulator's programs here, or the Pi of the own file. None
        when its address is unknown."""
        if self._simulator:
            from up.sim_side import SimRig

            return SimRig
        from up.pi_link import LinkError, PiLink

        from connect.profiles import Profiles
        from stack.network import ComputersError

        values = {
            **yaml.safe_load((self._repo / "tools" / "config.yaml").read_text("utf-8"))["up"][
                "server"
            ],
            "domain": self._domain or 10,
        }
        try:
            profiles = Profiles.of(self._repo)
            profiles.take_over()
            computers = profiles.computers()
            values["pi_repo"] = computers.checkout_on("pi")
            return PiLink(computers.reach("pi").target, values)
        except (ComputersError, LinkError, OSError):
            return None

    def _said_save(self, text):
        self.events.add(f"params save: {text}", INFO)

    def _file_send(self):
        """Store of FileSend: a save over the primary computer. None when there is no primary."""
        from code_sync.file_send import FileSend
        from code_sync.places import SyncPlaces
        from code_sync.store import StoreError

        from connect.profiles import Profiles
        from stack.network import ComputersError

        try:
            computers = Profiles.of(self._repo).computers()
            if not computers.primary:
                return None
            places = SyncPlaces.of(self._repo, computers)
        except (ComputersError, StoreError, OSError):
            return None
        return FileSend(
            self._repo, places.settings, places.primary, places.copies, places.remote(), "pi"
        ).store

    def _no_pi_end(self, nodes):
        raise ValueError(self._no_pi())

    def _no_pi(self):
        return "no Pi is known here: run `rover connect --setup pi` once, or restart by hand"

    def params_view(self) -> ParamsView:
        try:
            return self._page().view()
        except ValueError as error:
            return ParamsView(str(error))

    def params_apply(self, changes):
        return self._page().apply(changes)

    def params_save(self, changes):
        return self._page().save(changes)

    def params_restart(self, changes):
        return self._page().restart(changes)

    # -- end of PARAMS --------------------------------------------------------------------------
    # -- TOPICS: one generic subscription per topic, only while the screen shows ----------------
    def topics_watch(self, on):
        if self._ros is None or self._ended.is_set():
            return
        if self._topics_ros is None:
            self._topics_ros = RosTopics()
        self._topics_ros.watch(on)

    def topics_list(self) -> tuple:
        return self._topics_ros.list() if self._topics_ros else ()

    def topics_message(self, name) -> str:
        return self._topics_ros.message(name) if self._topics_ros else ""

    def topics_searching(self) -> bool:
        return self._topics_ros.searching if self._topics_ros else False

    # -- end of TOPICS --------------------------------------------------------------------------
    def close(self):
        """End the readings and the keys. Processes, brake and recording stay as they are."""
        self._ended.set()
        if self._topics_ros is not None:
            self._topics_ros.watch(False)
        if self._ros is not None:
            self._ros.close()
