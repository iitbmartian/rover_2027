"""The calibration of one motor's sensors, applied to the raw values its board sends."""

from dataclasses import dataclass, field

from rover_drive_control.calibration.harmonic_correction import MAGNET_COUNTS, HarmonicCorrection

COUNT_RANGE = 65536


@dataclass(frozen=True)
class MotorCalibration:
    """Raw board values to calibrated ones. The default changes nothing.

    magnet_zero is the signed AS5600 count at the mechanical zero, the signs are 1 or -1,
    harmonics is the error of the magnet over a turn, which leaves the zero where it is,
    quad_counts_per_turn 0 means the value of rover_motors.yaml.

    Example:
        calibration = MotorCalibration(magnet_zero=319)
        calibration.magnet(319)  # 0: straight ahead
    """

    magnet_zero: int = 0
    magnet_sign: int = 1
    quad_sign: int = 1
    quad_counts_per_turn: float = 0.0
    current_offset: float = 0.0  # A
    current_gain: float = 1.0
    verified: bool = False
    harmonics: HarmonicCorrection = field(default_factory=HarmonicCorrection)

    def magnet(self, raw):
        """Counts from the zero, 0 to 4095."""
        still = self.magnet_sign * self.magnet_zero  # the reading at the zero
        raw = self.harmonics.apply(raw, still)
        return (self.magnet_sign * raw - self.magnet_zero) % MAGNET_COUNTS

    def count(self, raw):
        """The quadrature count in the calibrated direction, still wrapping at 65536."""
        return (self.quad_sign * raw) % COUNT_RANGE

    def rate(self, raw):
        """The steering rate sensor turns with the magnet's direction."""
        return self.magnet_sign * raw

    def current(self, raw):
        return (raw - self.current_offset) * self.current_gain


@dataclass(frozen=True)
class WheelCalibration:
    """Both motors of one wheel."""

    steer: MotorCalibration = field(default_factory=MotorCalibration)
    drive: MotorCalibration = field(default_factory=MotorCalibration)

    @property
    def verified(self):
        """Whether a person checked both motors."""
        return self.steer.verified and self.drive.verified
