"""Whether both joints of a wheel arrive on one stream, from their arrival log. No ROS."""

from dataclasses import dataclass

from rover_drive_joints.joint_names import DRIVE_JOINTS, STEER_JOINTS
from rover_node_kit.values.wheels import WHEELS

# wheel -> {"steer": its steering joint, "drive": its drive joint}
WHEEL_JOINTS = {
    wheel: {"steer": steer, "drive": drive}
    for wheel, steer, drive in zip(WHEELS, STEER_JOINTS, DRIVE_JOINTS, strict=True)
}


@dataclass(frozen=True)
class LinkReport:
    """One stream of one wheel: feedback coming in, or effort going out.

    state is ok (both joints fresh), missing (one joint fresh, the other not), stale (it came
    before, none is fresh now) or never_seen. Made by WheelLinks.report; see its example.
    """

    state: str
    age: float  # s, of the oldest joint, infinite when a joint never came
    rate: float  # Hz, of the slowest joint
    absent: tuple  # the joints that are not fresh, "steer" and "drive"


class WheelLinks:
    """Judges one stream per wheel from an ArrivalLog whose keys are joint names.

    Example:
        log = ArrivalLog(window=2.0)
        log.note("fl_steer", 1.0), log.note("fl_drive", 1.0)
        WheelLinks(log, timeout=0.3).report("fl", now=1.1).state  # "ok"
        WheelLinks(log, timeout=0.3).report("fr", now=1.1).state  # "never_seen"
    """

    def __init__(self, log, timeout):
        self._log = log
        self._timeout = timeout  # s

    def set_timeout(self, timeout):
        """The age in s after which a joint counts as absent, from now on."""
        self._timeout = timeout

    def report(self, wheel, now):
        """The LinkReport of `wheel` at time `now` (s)."""
        joints = WHEEL_JOINTS[wheel]
        ages = {kind: self._log.age(joint, now) for kind, joint in joints.items()}
        absent = tuple(kind for kind, age in ages.items() if age > self._timeout)
        rates = [self._log.rate(joint, now) for joint in joints.values()]
        return LinkReport(self._state(joints, absent), max(ages.values()), min(rates), absent)

    def _state(self, joints, absent):
        if not absent:
            return "ok"
        if len(absent) < len(joints):
            return "missing"
        seen = any(self._log.seen(joint) for joint in joints.values())
        return "stale" if seen else "never_seen"
