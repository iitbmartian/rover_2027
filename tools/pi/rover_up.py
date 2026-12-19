#!/usr/bin/env python3
"""Run the rover from one command on the laptop: the dashboard, the Pi's stack, joystick and bench.

rover up [user@pi-address] [--setup]
rover up --sim [gazebo|unity] [--world marsyard] [--autonomy]

Opens the dashboard on its Launch screen. Full stack starts everything on the Pi over SSH and the
joystick here; Bench starts the boards alone for the Bench screen; Stop all ends both. The address
is remembered. --setup, once per Pi: an SSH key, and a service that brings up CAN at every boot.

--sim runs a simulator on this laptop in the place of the Pi, with the same dashboard. It has
a ROS domain of its own and refuses the rover's, so it cannot move the real rover.

Ctrl+C ends what runs on the laptop. The stack on the Pi stays as it is, its brake too; without the
joystick the wheels get no new command.
"""

import argparse
import os
import secrets
import signal
import socket
import subprocess
import sys
import threading
import time
import webbrowser
from dataclasses import asdict
from functools import partial
from pathlib import Path

import yaml

sys.path.insert(1, str(Path(__file__).resolve().parents[1]))  # tools/, for params
from up.api import ApiServer, Routes
from up.controller import Controller
from up.jobs import JobRunner
from up.pi_link import LinkError, PiLink, PiState
from up.programs import Program
from up.restarter import Restarter
from up.server_file import ServerAddress, ServerFile
from up.sim_side import JOYSTICK, REAL_ONLY, SimController, SimRig

from connect.keys import Keys
from connect.profiles import Profiles
from connect.ssh_command import SshCommand
from params.file_values import FileValues
from params.file_watch import FileWatch
from params.live_params import LiveParams
from params.param_page import ParamPage
from stack.network import ComputersError

REPO = Path(__file__).resolve().parents[2]
MAX_DUTY_CAP = 0.9  # max_duty of configs/mobility/targets/real_drive.yaml
BRAKE_WAIT = 15.0  # s for the brake node to be heard after a start
NODES_UP = 8.0  # s from a launch on the Pi until its nodes are heard
REAL_SETTINGS = "configs/mobility/targets/real_drive.yaml"
SIMULATORS = {  # and the drive settings of each
    "gazebo": "src/simulation/rover_gazebo/config/gazebo_drive.yaml",
    "unity": "src/simulation/rover_unity/config/unity_drive.yaml",
}
SIM_BATTERY = "src/tests/support/rover_fakes/config/fake_power_box.yaml"
LOGS = Path.home() / ".ros" / "rover_up"


class NoRos:
    """Stands in for RosSide on a laptop without ROS or a build: start and stop still work."""

    brake = None
    params = None
    nav = drive = property(lambda self: self.bench)  # refused with the same words

    def __init__(self, problem):
        self._problem = problem

    @property
    def bench(self):
        raise ValueError(self._problem)

    def request_brake(self, engage):
        raise ValueError(self._problem)

    def close(self):
        """Nothing runs."""


class Services:
    """What the Routes call.

    Example:
        ApiServer(port, token, origins, Routes(Services(link, joystick, jobs, controller, ros)))
    """

    def __init__(
        self,
        link,
        joystick,
        jobs,
        controller,
        ros,
        sensor_check,
        live,
        periods,
        refresh,
        sim="",
        page=None,
    ):
        self._link, self._joystick, self._jobs = link, joystick, jobs
        self._controller, self._ros, self._sensor_check = controller, ros, sensor_check
        self._sim = sim  # gazebo or unity in the place of the Pi, "" for the real rover
        self._page = page
        self._live = live  # LiveParams, None without ROS
        self._periods = periods
        self._refresh = refresh  # restarts the bridge of the page
        self._refresh_at = None
        self._pi = PiState()
        self._ended = threading.Event()

    def watch(self):
        """Ask the Pi what runs, over and over. For a thread of its own."""
        while not self._ended.is_set():
            before, self._pi = self._pi, self._link.probe()
            self._follow(before, self._pi, time.monotonic())
            self._ended.wait(self._periods["poll"])

    def follow_files(self):
        """Send what a save of a YAML file changed, over and over. For a thread of its own."""
        while self._live and not self._ended.is_set():
            try:
                self._live.look()
            except Exception as error:  # the next save must still be noticed
                print(f"live parameters: {type(error).__name__}: {error}", flush=True)
            self._ended.wait(self._periods["files"])

    def live(self):
        if self._live is None:
            raise ValueError("live parameters need a build on this laptop: run `rover build`")
        return self._live

    def page(self):
        self.live()  # refuses without a build
        return self._page

    def live_view(self):
        return self.live().view()

    def compare_live(self):
        live = self.live()
        found = [asdict(change) for change in live.differences()]
        return {"differences": found, "silent": live.silent_nodes()}

    def _follow(self, before, after, now):
        """A bridge older than the nodes of the Pi may miss their topics, whoever started them: the
        page gets a new one once the newly started parts had time to come up."""
        started = [p for p, runs in after.parts.items() if runs and not before.parts.get(p)]
        if started:
            self._refresh_at = now + NODES_UP
        if self._refresh_at is not None and now >= self._refresh_at:
            self._refresh_at = None
            self._refresh()

    def end(self):
        self._ended.set()

    def state(self):
        pi = self._pi
        return {
            "host": self._link.host,
            "sim": self._sim,
            "reachable": pi.reachable,
            "problem": pi.problem,
            "can": pi.can,
            "parts": pi.parts,
            "recording": pi.recording,
            "clock_behind": pi.clock_behind,
            "joystick": self._joystick.running,
            "brake": self._ros.brake,
            "job": self._jobs.view(),
        }

    def act(self, action):
        work = self._controller.actions.get(action)
        if work is None:
            raise ValueError(f"no action {action}")
        self._jobs.start(action, work)

    def act_on_can(self, verb, board):
        name = f"{verb} {board or 'the CAN buses'}"
        self._jobs.start(name, self._controller.can(verb, board))

    def brake(self, engage):
        return self._ros.request_brake(engage)

    def bench(self):
        if self._sim:
            raise ValueError(REAL_ONLY)
        return self._ros.bench

    def drive(self):
        return self._ros.drive

    def nav(self):
        return self._ros.nav

    def use_joystick(self, on):
        """One of them drives: the joystick, or the keys of the page."""
        if not on:
            self._joystick.stop()
        elif not self._joystick.running:
            if not JOYSTICK.exists():
                raise ValueError("no gamepad is plugged into this laptop")
            try:
                self._joystick.start(settle=3.0)
            except RuntimeError as error:
                raise ValueError(f"the joystick did not start: {error}") from None

    def save_live(self):
        return {"saved": [asdict(change) for change in self.live().save_running()]}

    def check_sensors(self, board):
        from bench.wheel_frames import SENSOR_CHECK_TYPE

        def ask(frames, answer):
            self._sensor_check.start(frames.can_id(SENSOR_CHECK_TYPE), answer)

        self.bench().check(board, ask)


class UpApp:
    """Reads the arguments, then runs until Ctrl+C."""

    def __init__(self):
        config = yaml.safe_load((REPO / "tools" / "config.yaml").read_text(encoding="utf-8"))
        self._values = config["up"]["server"]

    def arguments(self, argv):
        parser = argparse.ArgumentParser(prog="rover up", description=__doc__.splitlines()[0])
        parser.add_argument("host", nargs="?", help="user@pi-address, remembered for next time")
        parser.add_argument("--setup", action="store_true", help="once per Pi: key and CAN at boot")
        parser.add_argument(
            "--sim", nargs="?", const="gazebo", choices=SIMULATORS, help="instead of the Pi"
        )
        parser.add_argument("--world", default="flat", help="gazebo: flat, bars, ledge, marsyard")
        parser.add_argument("--autonomy", action="store_true", help="gazebo: also SLAM and Nav2")
        parser.add_argument("--headless", action="store_true", help="gazebo: no window")
        parser.add_argument("--pi-repo", help="checkout on the Pi, for this run")
        parser.add_argument("--domain", type=int, help="ROS domain")
        parser.add_argument("--max-duty", type=float, help="bench, of a wheel: at most 0.9")
        parser.add_argument("--page-port", type=int, default=self._values["page_port"])
        parser.add_argument("--api-port", type=int, default=self._values["api_port"])
        parser.add_argument("--no-browser", action="store_true")
        args = parser.parse_args(argv)
        if args.max_duty is not None and not 0.0 < args.max_duty <= MAX_DUTY_CAP:
            parser.error(f"--max-duty is above 0 and at most {MAX_DUTY_CAP}")
        own = self._values["sim_domain"] if args.sim else self._values["domain"]
        args.domain = own if args.domain is None else args.domain
        if args.sim:
            if args.autonomy and args.sim == "unity":
                parser.error("--autonomy is for gazebo: Unity sends no lidar or camera yet")
            if args.domain == self._values["domain"]:
                parser.error(
                    f"domain {args.domain} is the real rover's: the simulator stays out of it"
                )
            return args
        args.host = args.host or os.environ.get("PI")
        return args

    def run(self, argv):
        args = self.arguments(argv)
        values = {**self._values, "domain": args.domain}
        values["page_port"], values["api_port"] = args.page_port, args.api_port
        if args.sim:
            # The domain alone keeps the simulator away from the rover. Discovery limited to this
            # laptop finds about 32 processes: with autonomy there are more, and Nav2 never starts.
            for limit in ("ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_LOCALHOST_ONLY"):
                os.environ.pop(limit, None)
            os.environ["GZ_PARTITION"] = f"rover_up_{args.domain}"  # two simulators stay apart
            return self._serve(args, None, values)
        try:
            profiles = Profiles.of(REPO)
            profiles.take_over()
            if args.host:
                profiles.remember("pi", args.host)
            computers = profiles.computers()
            args.host = computers.reach("pi").target
            values["pi_repo"] = args.pi_repo or computers.checkout_on("pi")
            link = PiLink(args.host, values)
        except (ComputersError, LinkError) as error:
            sys.exit(str(error))
        if args.setup:
            return self._setup(args.host, values, profiles)
        return self._serve(args, link, values)

    @staticmethod
    def _setup(host, values, profiles):
        """Asks for the Pi's password in this terminal; nothing is kept but the key."""
        script = REPO / "tools" / "pi" / "install_can_service.sh"
        there = ".rover_install_can_service.sh"
        folder = SshCommand.folder(values["pi_repo"])

        def run(step):
            print("$", *step, flush=True)
            return subprocess.run([str(s) for s in step]).returncode

        keys = Keys(profiles.ssh.folder, run)
        steps = (
            keys.make,
            lambda: keys.install(host),
            lambda: run(["scp", script, f"{host}:{there}"]),
            lambda: run(SshCommand(host).terminal(f"sudo bash {there} {folder}; rm -f {there}")),
        )
        for step in steps:
            code = step()
            if code:
                return code
        profiles.ssh.write(profiles.computers())
        return 0

    @staticmethod
    def _ros(args, joystick):
        os.environ["ROS_DOMAIN_ID"] = str(args.domain)
        try:
            from up.ros_side import RosSide
        except ImportError as error:
            print(f"No brake button and no bench: {error}. Run `rover build` here first.")
            return NoRos(f"this laptop has no build ({error.name}): run `rover build`")
        settings = REPO / (SIMULATORS[args.sim] if args.sim else REAL_SETTINGS)
        return RosSide(REPO, args.max_duty, settings, lambda: joystick.running)

    @staticmethod
    def _live_params(link, ros, target):
        if ros.params is None:
            return None
        files = FileValues(REPO, target)
        return LiveParams(REPO, files, FileWatch(REPO), ros.params, link.store)

    @staticmethod
    def _param_page(link, ros, live, joystick, refresh):
        """The Parameters page, None without ROS."""
        if live is None:
            return None
        running, keys = ros.params.running, ros.drive.shut
        restart = Restarter(running, link.restart_nodes, joystick, keys, refresh)
        return ParamPage(REPO, live, live.files, ros.params, restart, link.restart_can)

    @staticmethod
    def _joystick(args):
        if not args.sim:
            return ["tools/rover", "stack", "joy"]
        launch = ["tools/rover", "ros2", "launch", "rover_teleop", "teleop.launch.py"]
        return [*launch, "input:=joy", f"params:={REPO / SIMULATORS[args.sim]}"]

    @staticmethod
    def _sim_rig(args, env):
        """The simulator with the drive stack, and the health nodes with a made up power box."""

        def program(name, *words):
            log = LOGS / f"{name.replace(' ', '_')}.log"
            return Program(["tools/rover", *words], log, env, REPO, stop_after=15)

        programs = {}
        if args.sim == "gazebo":
            windows = ["--headless"] if args.headless else []
            extra = ["--autonomy", "--", "viz:=false"] if args.autonomy else ["--"]
            words = ["sim", args.world, *windows, *extra, "teleop_gui:=false"]
            programs["simulator"] = program("simulator", *words)
            # the speed on the dashboard; it publishes no transform, so it fits beside the filter
            words = ["rover_drive_control", "mobility_nodes.launch.py", "nodes:=wheel_odometry"]
            words += [f"params:={REPO / SIMULATORS['gazebo']}", "use_sim_time:=true"]
            programs["odometry"] = program("odometry", "ros2", "launch", *words)
        else:
            words = ["rover_bringup", "mobility.launch.py", "domain:=unity", "input:=none"]
            programs["simulator"] = program("simulator", "ros2", "launch", *words)
        if args.sim == "gazebo":  # the browser shows JPEG, the simulator sends raw pictures
            names = [
                "-r",
                "in:=camera/image_raw",
                "-r",
                "out/compressed:=camera/image_raw/compressed",
            ]
            words = ["image_transport", "republish", "raw", "compressed", "--ros-args", *names]
            programs["camera"] = program("camera", "ros2", "run", *words)
        # the file of the fake box also holds the url that points the bridge at it
        health = ["rover_bringup", "health.launch.py", f"params:={REPO / SIM_BATTERY}"]
        programs["health"] = program("health", "ros2", "launch", *health)
        box = ["rover_fakes", "fake_power_box", "--ros-args", "--params-file", REPO / SIM_BATTERY]
        programs["made up battery"] = program("battery", "ros2", "run", *box)
        return SimRig(args.sim, programs, program("bag", "bag", "record"))

    @staticmethod
    def _brake_answers(ros):
        """Whether the brake node is heard, waiting for it a while."""
        until = time.monotonic() + BRAKE_WAIT
        while ros.brake is None and time.monotonic() < until:
            time.sleep(0.2)
        return ros.brake is not None

    @staticmethod
    def _port_taken(port):
        with socket.socket() as probe:
            return probe.connect_ex(("127.0.0.1", port)) == 0

    def _serve(self, args, link, values):
        from bench.pi_sensor_check import PiSensorCheck

        if self._port_taken(args.page_port):
            sys.exit(
                f"port {args.page_port} is in use: another dashboard runs on this laptop. "
                "End it, or add --page-port <other>"
            )
        token = secrets.token_urlsafe(24)
        page = f"localhost:{values['page_port']}"
        env = {**os.environ, "ROS_DOMAIN_ID": str(args.domain), "DOMAIN": str(args.domain)}
        env["PAGE_PORT"] = str(args.page_port)
        joystick = Program(self._joystick(args), LOGS / "joystick.log", env, REPO)
        dashboard = Program([values["dashboard"]], LOGS / "dashboard.log", env, REPO)
        ros = self._ros(args, joystick)

        def halt_bench():
            if not isinstance(ros, NoRos):
                ros.bench.shut()

        def refresh():
            dashboard.signal(signal.SIGUSR1)

        if args.sim:
            link = self._sim_rig(args, env)
            controller = SimController(link, joystick, refresh)
        else:
            heard = partial(self._brake_answers, ros)
            service = values["can_service"]
            controller = Controller(link, joystick, halt_bench, refresh, service, heard)
        live = self._live_params(link, ros, args.sim or "real")
        services = Services(
            link,
            joystick,
            JobRunner(),
            controller,
            ros,
            None if args.sim else PiSensorCheck(args.host),
            live,
            values,
            refresh,
            sim=args.sim or "",
            page=self._param_page(link, ros, live, joystick, refresh),
        )
        origins = (f"http://{page}", f"http://127.0.0.1:{values['page_port']}")
        ended = threading.Event()
        for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(number, lambda *_: ended.set())
        try:
            server = ApiServer(values["api_port"], token, origins, Routes(services))
        except OSError as error:
            ros.close()
            sys.exit(f"port {values['api_port']}: {error.strerror}. Is `rover up` already running?")
        try:
            threading.Thread(target=server.serve_forever, daemon=True).start()
            threading.Thread(target=services.watch, daemon=True).start()
            threading.Thread(target=services.follow_files, daemon=True).start()
            print(f"{link.host}, ROS domain {args.domain}. Starting the page...", flush=True)
            try:
                dashboard.start(settle=3.0)
            except RuntimeError as error:
                sys.exit(f"the dashboard did not start: {error}")
            address = f"http://{page}/?screen=launch#launcher={server.server_address[1]}:{token}"
            port = server.server_address[1]
            ServerFile().write(ServerAddress(port, token, args.domain, args.sim or "", os.getpid()))
            after = "the simulator too" if args.sim else "the Pi keeps running"
            print(f"Open {address}\nCtrl+C ends it here; {after}.", flush=True)
            if not args.no_browser:
                webbrowser.open(address)
            ended.wait()
        finally:
            ServerFile().remove(os.getpid())
            services.end()
            server.shutdown()
            ros.close()
            joystick.stop()
            dashboard.stop()
            if args.sim:
                link.stop()
            print("Closed." if args.sim else "Closed. The Pi was left as it is.")
        return 0


if __name__ == "__main__":
    sys.exit(UpApp().run(sys.argv[1:]))
