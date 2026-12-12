"""Drive a running stack through the joystick and judge what the wheels do. No ROS here.

The rig gives: send(frame), brake(), steer_mode(), efforts() and speeds() as {wheel: value}
of fresh messages only, request_brake(on), kill(name), wait(condition, timeout), pause(s).
"""

from dataclasses import dataclass

NEUTRAL = 0.5  # s, longer than release_settle of swerve_kinematics
CHECK = 0.1  # s between two looks at the wheels while they must keep turning


@dataclass(frozen=True)
class StepResult:
    name: str
    passed: bool
    detail: str = ""


class StepFailed(Exception):
    """What a step waited for did not happen."""


class DriveScript:
    """The steps, in order. The first failure ends the run, and every run ends stopped.

    Example:
        DriveScript(rig, pad, expected).run(kill=True)
    """

    STEPS = ("release_brake", "drive", "deadman", "mode", "brake")
    KILL_STEPS = ("kill_brake", "kill_teleop")

    def __init__(self, rig, pad, expected):
        self._rig = rig
        self._pad = pad
        self._wheels = expected.wheels
        self._set = expected.drive

    def run(self, kill=False):
        results = []
        try:
            for name in self.steps(kill):
                try:
                    getattr(self, f"_{name}")()
                except StepFailed as error:
                    results.append(StepResult(name, False, str(error)))
                    break
                results.append(StepResult(name, True))
        finally:
            self._rig.send(self._pad.frame())
            self._rig.request_brake(True)
        return results

    def steps(self, kill=False):
        """The steps to run: the dead man step only for a pad that has one."""
        steps = [s for s in self.STEPS if s != "deadman" or self._pad.deadman]
        return (*steps, *(self.KILL_STEPS if kill else ()))

    def _expect(self, condition, what):
        if not self._rig.wait(condition, self._set["deadline"]):
            seen = f"efforts {self._rig.efforts()}, speeds {self._rig.speeds()}"
            raise StepFailed(f"no {what} within {self._set['deadline']} s; {seen}")

    def _stays_stopped(self):
        self._expect(self._stopped, "stop of all wheels")
        self._rig.pause(self._set["hold"])
        if not self._stopped():
            raise StepFailed(f"the wheels moved again: {self._rig.speeds()}")

    def _stopped(self):
        speeds = self._rig.speeds()
        return all(w in speeds and abs(speeds[w]) < self._set["stopped"] for w in self._wheels)

    def _all_driven(self):
        efforts, speeds = self._rig.efforts(), self._rig.speeds()
        return all(
            abs(efforts.get(w, 0.0)) > self._set["effort"]
            and abs(speeds.get(w, 0.0)) > self._set["moving"]
            for w in self._wheels
        )

    def _press(self, button, stick=0.0, held=()):
        self._rig.send(self._pad.frame(stick, (*held, button)))
        self._rig.pause(self._set["press"])
        self._rig.send(self._pad.frame(stick, held))
        self._rig.pause(self._set["press"])

    def _push(self):
        self._rig.send(self._pad.frame(self._set["stick"], ("deadman",)))
        self._expect(self._all_driven, "effort and speed on every wheel")

    def _release_brake(self):
        self._rig.send(self._pad.frame())
        self._rig.pause(self._set["holdoff"])
        # the button toggles, so it is pressed only while the stop is on
        if self._rig.brake() is not False:
            self._expect(lambda: self._rig.brake() is True, "brake state")
            self._press("brake")
        self._expect(lambda: self._rig.brake() is False, "brake release")
        # the drive waits for a zero command after a release: dead man held, stick in neutral
        self._rig.pause(NEUTRAL)
        self._rig.send(self._pad.frame(held=("deadman",)))
        self._rig.pause(NEUTRAL)
        self._rig.send(self._pad.frame())

    def _drive(self):
        self._push()

    def _deadman(self):
        self._rig.send(self._pad.frame(self._set["stick"]))
        self._stays_stopped()

    def _mode(self):
        self._rig.send(self._pad.frame())
        self._expect(lambda: self._rig.steer_mode() is not None, "steering mode")
        first = self._rig.steer_mode()
        wanted = self._pad.next_mode(first)
        self._press("mode")
        self._expect(lambda: self._rig.steer_mode() == wanted, f"mode {wanted}")
        for _ in self._pad.modes[1:]:
            self._press("mode")
        self._expect(lambda: self._rig.steer_mode() == first, f"mode {first} again")

    def _brake(self):
        self._push()
        self._press("brake", self._set["stick"], ("deadman",))
        self._expect(lambda: self._rig.brake() is True, "brake")
        self._stays_stopped()

    def _keeps_driving(self):
        steps = max(1, round(self._set["hold"] / CHECK))
        for _ in range(steps):
            self._rig.pause(CHECK)
            if not self._all_driven():
                raise StepFailed(f"the wheels stopped: {self._rig.speeds()}")

    def _kill_brake(self):
        """Only a person engages the brake: the wheels keep turning while its node is dead, and
        the new node starts released."""
        self._release_brake()
        self._push()
        self._rig.kill("brake")
        self._keeps_driving()
        self._expect(lambda: self._rig.brake() is False, "release from the new brake node")
        self._keeps_driving()

    def _kill_teleop(self):
        self._release_brake()
        self._push()
        self._rig.kill("teleop")
        self._stays_stopped()
