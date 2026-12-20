"""Whether the magnet and the quadrature count of a steering motor move together."""

from dataclasses import dataclass

from rover_joints.calibration.wheel_calibration import MAGNET_COUNTS


@dataclass(frozen=True)
class AgreementSettings:
    """limit: magnet counts the two may differ by, hold: samples in a row above it, drop: samples
    a disagreement lasts, in which the wheel keeps its old angle."""

    limit: float = 228.0  # 20 degrees: lost samples on a busy computer make a few
    hold: int = 30
    drop: int = 5
    quad_counts_per_turn: float = 16128.0


class AgreementCheck:
    """Compares the movement of both sensors since a reference, which is taken again every quarter
    turn so small errors do not add up. A disagreement ends after `drop` samples and the comparison
    starts again from there, so sensors that stay apart are found again as the wheel turns on.

    Example:
        agreement = AgreementCheck(AgreementSettings())
        agreement.take(magnet, quad)  # calibrated magnet counts, unwrapped quadrature counts
        agreement.disagrees
    """

    def __init__(self, settings):
        self._settings = settings
        self._reference = None
        self._above = 0
        self._to_drop = 0
        self.disagrees = False

    def rebase(self):
        """The quadrature count started again: compare from the next sample on. A disagreement that
        was found still drops its samples."""
        self._reference = None
        self._above = 0

    def take(self, magnet, quad):
        if self.disagrees:
            self._to_drop -= 1
            if self._to_drop > 0:
                return
            self.disagrees = False
            self.rebase()
        if self._reference is None:
            self._reference = (magnet, quad)
            return
        half = MAGNET_COUNTS / 2
        turned = (magnet - self._reference[0] + half) % MAGNET_COUNTS - half
        counted = (quad - self._reference[1]) * MAGNET_COUNTS / self._settings.quad_counts_per_turn
        if abs(turned - counted) > self._settings.limit:
            self._above += 1
            if self._above >= self._settings.hold:
                self.disagrees, self._to_drop = True, self._settings.drop
            return
        self._above = 0
        if abs(counted) > MAGNET_COUNTS / 4:
            self._reference = (magnet, quad)
