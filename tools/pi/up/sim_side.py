"""`rover up --sim`: Gazebo or Unity on this laptop in the place of the Pi. No ROS."""

from pathlib import Path

from up.pi_link import LinkError, PiState

REAL_ONLY = "this is for the boards of the real rover, the simulator has none"
JOYSTICK = Path("/dev/input/js0")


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

    def __init__(self, rig, joystick, refresh, pad=JOYSTICK):
        self._rig, self._joystick, self._refresh, self._pad = rig, joystick, refresh, pad
        self.actions = {
            "full": self.full,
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
        if self._pad.exists():
            say("starting the joystick")
            self._joystick.start(settle=4.0)
        else:
            say("no gamepad is plugged in: drive with the keyboard window of the simulator")
        self._refresh()
        if self._rig.simulator == "unity":
            say("now press Play in the Unity editor, with ROS at 127.0.0.1:10000")
        say("ready. If nothing moves, release the brake")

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
