"""The reasons a joint is not fine, in the order they are looked at, and the verdict from them.

The reasons are fixed: a person reads the same words on the dashboard, in the log and in the tests.
"""

from dataclasses import dataclass

from diagnostic_msgs.msg import DiagnosticStatus

OK = "ok"
# error
NO_STATE = "no_state"  # nothing came from the board
BOARD_NOT_READY = "board_not_ready"
STALE = "stale"  # the newest data is old, or its stamp is wrong
MAGNET_MISSING = "magnet_missing"
SPEED_IMPLAUSIBLE = "speed_implausible"
# warning
SENSORS_DISAGREE = "sensors_disagree"  # the magnet and the encoder moved apart
GYRO_MISSING = "gyro_missing"
NOT_CALIBRATED = "not_calibrated"
LIMIT_PRESSED = "limit_pressed"
# the two switches of a steering joint, as the board reports each
PRESSED, RELEASED, NOT_REPORTED = "pressed", "released", "not_reported"
# the commands row
SENDING = "sending"
BRAKE = "brake"
NO_EFFORT = "no_effort"

WORDS = {
    OK: "the joint is fine",
    NO_STATE: "nothing has come from its board",
    BOARD_NOT_READY: "its board does not report ready",
    STALE: "its newest data is old or its stamp is wrong",
    MAGNET_MISSING: "the steering frame has no magnet angle",
    SENSORS_DISAGREE: "the magnet and the encoder moved apart",
    SPEED_IMPLAUSIBLE: "its speed is not plausible",
    GYRO_MISSING: "the steering frame has no rate",
    NOT_CALIBRATED: (
        "its steering zero and sensors are not verified: "
        "a wheel far from straight and a wrong zero look the same"
    ),
    LIMIT_PRESSED: "an end stop is pressed",
    SENDING: "the efforts are sent to the boards",
    BRAKE: "the brake holds every duty at zero",
    NO_EFFORT: "no effort arrived lately, zeros are sent",
}

JOINT_ORDER = (
    (NO_STATE, DiagnosticStatus.ERROR),
    (BOARD_NOT_READY, DiagnosticStatus.ERROR),
    (STALE, DiagnosticStatus.ERROR),
    (MAGNET_MISSING, DiagnosticStatus.ERROR),
    (SPEED_IMPLAUSIBLE, DiagnosticStatus.ERROR),
    (LIMIT_PRESSED, DiagnosticStatus.WARN),  # before the two that are there until a person acts
    (SENSORS_DISAGREE, DiagnosticStatus.WARN),  # the old angle is held for a few samples
    (GYRO_MISSING, DiagnosticStatus.WARN),
    (NOT_CALIBRATED, DiagnosticStatus.WARN),
)
COMMAND_ORDER = (
    (BRAKE, DiagnosticStatus.WARN),
    (NO_EFFORT, DiagnosticStatus.WARN),
    (BOARD_NOT_READY, DiagnosticStatus.ERROR),
)


@dataclass(frozen=True)
class JointFacts:
    """What is known of one joint now. A steering joint fills all of it. A drive joint has no
    magnet, gyro or limit switches, so those stay at the values that raise nothing.

    Example:
        JointFacts(heard=True, ready=True, fresh=True)   # a drive joint that is fine
    """

    heard: bool = False  # a state of its board arrived
    ready: bool = False  # the board says it is ready, in a report that still counts
    fresh: bool = False  # the newest accepted sample is recent
    magnet: bool = True  # the steering frame carries a magnet angle
    agree: bool = True  # the magnet and the encoder move together
    speed_ok: bool = True  # the speed is a plausible one
    gyro: bool = True  # the steering frame carries a rate
    calibrated: bool = False  # a person verified what was measured of this joint
    limit1: int = -1  # the end stop of direction 0: 1 pressed, 0 released, -1 not reported
    limit2: int = -1  # the end stop of direction 1
    cut: str = ""  # in words: the duty into a pressed end stop that is being cut, else empty

    @property
    def limit(self):
        """Whether an end stop is pressed."""
        return self.limit1 == 1 or self.limit2 == 1

    @staticmethod
    def switch(value):
        """PRESSED, RELEASED or NOT_REPORTED for the 1, 0 or -1 of the board."""
        return {1: PRESSED, 0: RELEASED}.get(value, NOT_REPORTED)


class JointReasons:
    """Holds no state.

    Example:
        facts = JointFacts(heard=True, ready=True, fresh=True)
        JointReasons.joint(facts)   # (WARN, "not_calibrated")
    """

    @staticmethod
    def joint(facts):
        """(level, reason) of the first reason that holds, (OK, "ok") when none does."""
        found = JointReasons.holding(facts)
        return found[0] if found else (DiagnosticStatus.OK, OK)

    @staticmethod
    def holding(facts):
        """[(level, reason)] of every reason that holds, in the order they are looked at. The
        first is the headline of the joint's row."""
        holds = {
            NO_STATE: not facts.heard,
            BOARD_NOT_READY: not facts.ready,
            STALE: not facts.fresh,
            MAGNET_MISSING: not facts.magnet,
            SENSORS_DISAGREE: not facts.agree,
            SPEED_IMPLAUSIBLE: not facts.speed_ok,
            GYRO_MISSING: not facts.gyro,
            NOT_CALIBRATED: not facts.calibrated,
            LIMIT_PRESSED: facts.limit,
        }
        return [(level, reason) for reason, level in JOINT_ORDER if holds[reason]]

    @staticmethod
    def commands(brake, effort, boards_ready):
        """(level, reason) of the commands row: sending, or the first reason that holds."""
        holds = {BRAKE: brake, NO_EFFORT: not effort, BOARD_NOT_READY: not boards_ready}
        for reason, level in COMMAND_ORDER:
            if holds[reason]:
                return level, reason
        return DiagnosticStatus.OK, SENDING
