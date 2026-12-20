"""Whether the magnet and the quadrature count of a steering motor move together."""

from dataclasses import dataclass

from rover_joints.calibration.wheel_calibration import MAGNET_COUNTS


@dataclass(frozen=True)
class AgreementSettings:
    """limit: magnet counts the two may differ by, hold: samples in a row above it."""

    limit: float = 114.0  # 10 degrees
    hold: int = 10
    quad_counts_per_turn: float = 16128.0


class AgreementCheck:
    """Compares the movement of both sensors since a reference, which is taken again every quarter
    turn so small errors do not add up. A disagreement stays until the check is made again.

    Example:
        agreement = AgreementCheck(AgreementSettings())
        agreement.take(magnet, quad)  # calibrated magnet counts, unwrapped quadrature counts
        agreement.disagrees
    """

    def __init__(self, settings):
        self._settings = settings
        self._reference = None
        self._above = 0
        self.disagrees = False

    def rebase(self):
        """The quadrature count started again: compare from the next sample on. A disagreement that
        was found stays."""
        self._reference = None
        self._above = 0

    def take(self, magnet, quad):
        if self._reference is None:
            self._reference = (magnet, quad)
            return
        half = MAGNET_COUNTS / 2
        turned = (magnet - self._reference[0] + half) % MAGNET_COUNTS - half
        counted = (quad - self._reference[1]) * MAGNET_COUNTS / self._settings.quad_counts_per_turn
        if abs(turned - counted) > self._settings.limit:
            self._above += 1
            self.disagrees = self.disagrees or self._above >= self._settings.hold
            return
        self._above = 0
        if abs(counted) > MAGNET_COUNTS / 4:
            self._reference = (magnet, quad)
