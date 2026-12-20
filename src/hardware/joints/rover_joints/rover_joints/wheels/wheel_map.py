"""Which motor of a wheel board steers and which drives."""

import math
from dataclasses import dataclass

from rover_drive_joints.joint_names import JOINTS
from rover_msgs.msg import Stm32BoardCommand

MOTORS = ("motor1", "motor2")


@dataclass(frozen=True)
class WheelMap:
    """The steering motor and the drive motor of a wheel board: motor1 or motor2 of its messages.

    Example:
        wheels = WheelMap("motor1", "motor2")
        command = wheels.command(stamp, steer_duty=0.2, drive_duty=-0.5)
        angle = wheels.steer(state).angle
    """

    steer_motor: str
    drive_motor: str

    def __post_init__(self):
        for key, motor in (
            ("steer.board_motor", self.steer_motor),
            ("drive.board_motor", self.drive_motor),
        ):
            if motor not in MOTORS:
                raise ValueError(f"parameter {key} must be one of {MOTORS}, got {motor!r}")
        if self.steer_motor == self.drive_motor:
            raise ValueError("parameters steer.board_motor and drive.board_motor must differ")

    def command(self, stamp, steer_duty, drive_duty):
        """The Stm32BoardCommand with each duty on its motor."""
        msg = Stm32BoardCommand()
        msg.header.stamp = stamp
        getattr(msg, self.steer_motor).duty = float(steer_duty)
        getattr(msg, self.drive_motor).duty = float(drive_duty)
        return msg

    def steer(self, state):
        """The Stm32MotorState of the steering motor in an Stm32BoardState."""
        return getattr(state, self.steer_motor)

    def drive(self, state):
        """The Stm32MotorState of the drive motor in an Stm32BoardState."""
        return getattr(state, self.drive_motor)


class DutyCheck:
    """Whether the duties of all eight joints may be sent. Holds no state.

    A duty sent to three wheels and refused for the fourth drives the rover sideways, so the eight
    values are checked before any is sent.

    Example:
        if not DutyCheck.problem(duty):  # duty: joint -> -1..1
            send(duty)
    """

    @staticmethod
    def problem(duty):
        """Why the duties may not be sent, empty when all eight joints are there and in -1..1."""
        for joint in JOINTS:
            if joint not in duty:
                return f"no duty for {joint}"
            value = duty[joint]
            if not (isinstance(value, float | int) and math.isfinite(value) and abs(value) <= 1.0):
                return f"{joint} duty {value} is not a number in -1..1"
        return ""
