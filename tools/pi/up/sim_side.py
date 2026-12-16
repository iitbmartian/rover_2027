"""`rover up --sim`: Gazebo or Unity on this laptop in the place of the Pi. No ROS."""

import os
import signal
import time
from pathlib import Path

from up.pi_link import LinkError, PiState

REAL_ONLY = "this is for the boards of the real rover, the simulator has none"
JOYSTICK = Path("/dev/input/js0")
# in the log of the simulator: the wheels can move, or never will in this run
MOTORS_ON = {"gazebo": "activated wheel_pid_controller"}
MOTORS_FAILED = "Failed to activate controller"
MOTORS_WAIT = 90.0  # s


class SimRig:
    """Answers what PiLink answers, for programs of this laptop.

    programs: {name: Program}, started in this order and stopped in the other.

    Example:
        rig = SimRig("gazebo", {"simulator": simulator, "health": health}, bag)
        rig.probe().parts["simulator"]
    """

    def __init__(self, simulator, programs, bag):
        self.simulator, self.programs, self.bag = simulator, programs, bag
        self.host = f"{simulator.capitalize()} on this laptop"

    def probe(self):
        """What runs, as a PiState. No CAN, no clock of another computer."""
        parts = {name: program.running for name, program in self.programs.items()}
        return PiState(reachable=True, problem="", parts=parts, recording=self.bag.running)

    @staticmethod
    def store(_path, _before, _after):
        """The nodes were started from the file itself: there is nothing to copy."""
        return ""

    @staticmethod
    def restart_nodes(nodes):
        """End these programs of this simulator: their launch starts them again."""
        domain = f"ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']}".encode()
        for folder in Path("/proc").glob("[0-9]*"):
            try:
                words = (folder / "cmdline").read_bytes().split(b"\0")
                mine = domain in (folder / "environ").read_bytes().split(b"\0")
            except OSError:
                continue  # it ended meanwhile, or belongs to another user
            if mine and any(f"__node:={node}".encode() in words for node in nodes):
                os.kill(int(folder.name), signal.SIGINT)
        return ""

    @staticmethod
    def restart_can():
        """Saved in the file is all there is to do."""
        return ""

    def stop(self):
        """End everything, the simulator last started first."""
        self.bag.stop()
        for program in reversed(list(self.programs.values())):
            program.stop()


class SimController:
    """The buttons of the Launch screen for a SimRig.

    Example:
        SimController(rig, joystick, refresh).actions["full"](print)
    """

    def __init__(self, rig, joystick, refresh, pad=JOYSTICK, sleep=time.sleep):
        self._rig, self._joystick, self._refresh, self._pad = rig, joystick, refresh, pad
        self._sleep = sleep
        self.actions = {
            **dict.fromkeys(("full", "full_wheels"), self.full),  # the arm is not simulated
            "stop": self.stop,
            "logs": self.logs,
            "record": lambda say: self.record(say, True),
            "unrecord": lambda say: self.record(say, False),
            **dict.fromkeys(("bench", "bench_loops", "check"), self._refuse),
        }

    @staticmethod
    def _refuse(_say):
        raise LinkError(REAL_ONLY)

    def can(self, _verb, _board):
        """There is no CAN bus."""
        return self._refuse

    def full(self, say):
        """The simulator with the drive stack, then the rest, then a joystick if plugged in."""
        for name, program in self._rig.programs.items():
            if program.running:
                say(f"{name}: already running")
                continue
            say(f"{name}: starting")
            try:
                program.start(settle=6.0)
            except RuntimeError as error:
                raise LinkError(f"{name} did not start: {error}") from None
        self._wait_for_motors(say)
        if self._pad.exists():
            say("starting the joystick")
            self._joystick.start(settle=4.0)
        else:
            say("no gamepad is plugged in: drive with the keys, on the Drive screen")
        self._refresh()
        if self._rig.simulator == "unity":
            say("now press Play in the Unity editor, with ROS at 127.0.0.1:10000")
        say("ready. If nothing moves, release the brake")

    def _wait_for_motors(self, say):
        """Gazebo switches the wheel motors on half a minute after it starts, and on a busy laptop
        sometimes not at all: the rover then never moves, however healthy the rest looks."""
        wanted = MOTORS_ON.get(self._rig.simulator)
        if wanted is None:
            return
        say("waiting for the wheel motors of the simulator")
        log = self._rig.programs["simulator"].log
        for _ in range(int(MOTORS_WAIT)):
            text = log.read_text(encoding="utf-8", errors="replace") if log.is_file() else ""
            if wanted in text:
                return
            if MOTORS_FAILED in text:
                break
            self._sleep(1.0)
        raise LinkError(
            "Gazebo did not switch on the wheel motors, the laptop may be too busy: "
            "press Stop all, then Full stack again"
        )

    def stop(self, say):
        """End the joystick, then the simulator."""
        self._joystick.stop()
        self._rig.stop()
        say("stopped")

    def logs(self, say):
        """The last problems of every program."""
        for name, program in self._rig.programs.items():
            if not program.log.is_file():
                continue
            lines = program.log.read_text(encoding="utf-8", errors="replace").splitlines()
            bad = [line for line in lines if "ERROR" in line or "process has died" in line]
            say(f"{name}: {len(bad)} errors, all in {program.log}")
            for line in bad[-8:]:
                say(f"  {line[:200]}")

    def record(self, say, on):
        """A bag of every topic, in bags/ of the checkout."""
        if on:
            self._rig.bag.start(settle=1.0)
            say("recording into bags/")
        else:
            self._rig.bag.stop()
            say("recording closed")
