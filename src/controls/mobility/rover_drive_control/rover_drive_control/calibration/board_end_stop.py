"""What a wheel board is told about its steering end stop."""

from dataclasses import dataclass

from rover_drive_control.calibration.wheel_calibration import MAGNET_COUNTS


@dataclass(frozen=True)
class BoardEndStop:
    """The straight ahead of a board's end stop, in the board's own terms, and its switch.

    The board works out (-raw if invert else raw) - zero, positive the way its duty turns the
    wheel. OWN_ZERO leaves the zero and direction it was built with.

    Example:
        stop = BoardEndStop.of(MotorCalibration(magnet_zero=319, verified=True), 1, 1, True)
        stop.zero, stop.invert  # (319, False)
    """

    OWN_ZERO = 65535  # not an AS5600 count

    zero: int = OWN_ZERO
    invert: bool = False
    limit: bool = True

    @classmethod
    def of(cls, calibration, cmd_sign, read_sign, limit):
        """From the steering's MotorCalibration and the joint's signs; an unverified calibration
        is not passed on."""
        if not calibration.verified:
            return cls(limit=limit)
        way = int(cmd_sign * read_sign)  # the board's direction against the calibrated one
        return cls(
            zero=(way * calibration.magnet_zero) % MAGNET_COUNTS,
            invert=way * calibration.magnet_sign < 0,
            limit=limit,
        )

    def put(self, command):
        """Into an Stm32BoardCommand."""
        command.end_zero = self.zero
        command.end_invert = int(self.invert)
        command.end_limit = int(self.limit)
        return command
