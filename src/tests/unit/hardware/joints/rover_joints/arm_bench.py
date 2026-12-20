"""A joint of the arm on a fake ODrive, with the clock in hand: no ROS, no waiting.

Example:
    bench = JointBench()
    bench.joint.set_zero(0.0)
    bench.run(1.0, JointCommand(velocity=0.1))
    bench.joint.angle
"""

import math
from pathlib import Path

import yaml
from rover_configs import ConfigFiles
from rover_fakes.arm.fake_odrive import FakeOdrive
from rover_joints.arm.arm_joint import ArmJoint, JointReading
from rover_joints.arm.arm_links import ArmLinks
from rover_joints.arm.arm_parameters import ArmSettings
from rover_joints.arm.odrive.axis_gains import GainSender
from rover_joints.arm.odrive.odrive_axis import AxisReport, OdriveAxis

STEP = 0.02  # s, the period of arm_joints
REPORT = 0.1  # s between two reports of an ODrive


def flat(values, prefix=""):
    """{a.b: value} of nested maps, as ROS names parameters."""
    found = {}
    for key, value in values.items():
        name = f"{prefix}{key}"
        found.update(flat(value, f"{name}.") if isinstance(value, dict) else {name: value})
    return found


def arm_values(**changes):
    """The parameters of arm_joints from configs/joints/arm, some of them changed."""
    found = {}
    for name in ("joints/arm/arm.yaml", "joints/arm/calibration/zero.yaml"):
        text = Path(ConfigFiles().path(name)).read_text(encoding="utf-8")
        found.update(flat(yaml.safe_load(text)["arm_joints"]["ros__parameters"]))
    return {**found, **changes}


class JointBench:
    """Runs one ArmJoint and its FakeOdrive step by step, as arm_joints does."""

    def __init__(self, joint="shoulder", turns=0.3, **changes):
        self.settings = ArmSettings(arm_values(**changes).__getitem__)
        self.drive = FakeOdrive(turns)
        axis = OdriveAxis(self.settings.numbers(), GainSender(self.settings.gains(joint)))
        self.joint = ArmJoint(axis, self.settings.zero(joint), self.settings.rules(joint))
        self.now = 100.0
        self.sent = []  # every AxisCommand
        self.brake = False
        self.usable = True
        self.silent = False  # True: no report arrives
        self._report_due = self.now
        self.run(0.2)

    def run(self, seconds, command=None):
        """Go on for a time, with the same command at every step."""
        for _ in range(round(seconds / STEP)):
            self.step(command)

    def step(self, command=None):
        """One period."""
        self.now += STEP
        self.drive.step(STEP)
        if self.now >= self._report_due and not self.silent:
            self._report_due = self.now + REPORT - STEP / 2
            drive = self.drive
            self.joint.axis.heard(AxisReport(drive.error, drive.state, drive.result, drive.turns))
            self.joint.read(JointReading(drive.turns, drive.turn_rate, self.now))
        if command is not None:
            self.joint.command(command, self.now)
        found = self.joint.step(self.usable, self.brake, self.now)
        if found is not None:
            self.sent.append(found)
            self.drive.receive(ArmLinks.message(found))

    def joint_angle(self):
        """rad at which the drive really stands, by the zero of the joint."""
        return self.joint.zero.angle(self.drive.turns)

    def finite(self):
        """The commands that hold a velocity."""
        return [c for c in self.sent if math.isfinite(c.input_velocity)]
