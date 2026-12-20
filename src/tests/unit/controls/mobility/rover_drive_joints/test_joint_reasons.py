"""The fixed reasons of the joint health, and the order they are looked at."""

import pytest
from diagnostic_msgs.msg import DiagnosticStatus
from rover_drive_joints.health import joint_reasons as r
from rover_drive_joints.health.joint_reasons import JointFacts, JointReasons

pytestmark = pytest.mark.unit

FINE = {"heard": True, "ready": True, "fresh": True, "calibrated": True}


def verdict(**facts):
    return JointReasons.joint(JointFacts(**{**FINE, **facts}))


def test_a_joint_with_nothing_wrong_is_ok():
    assert verdict() == (DiagnosticStatus.OK, r.OK)


@pytest.mark.parametrize(
    "fact, reason, level",
    [
        ({"heard": False}, r.NO_STATE, DiagnosticStatus.ERROR),
        ({"ready": False}, r.BOARD_NOT_READY, DiagnosticStatus.ERROR),
        ({"fresh": False}, r.STALE, DiagnosticStatus.ERROR),
        ({"magnet": False}, r.MAGNET_MISSING, DiagnosticStatus.ERROR),
        ({"agree": False}, r.SENSORS_DISAGREE, DiagnosticStatus.ERROR),
        ({"speed_ok": False}, r.SPEED_IMPLAUSIBLE, DiagnosticStatus.ERROR),
        ({"gyro": False}, r.GYRO_MISSING, DiagnosticStatus.WARN),
        ({"calibrated": False}, r.NOT_CALIBRATED, DiagnosticStatus.WARN),
        ({"limit1": 1}, r.LIMIT_PRESSED, DiagnosticStatus.WARN),
        ({"limit2": 1}, r.LIMIT_PRESSED, DiagnosticStatus.WARN),
    ],
)
def test_each_reason_alone_gives_its_level(fact, reason, level):
    assert verdict(**fact) == (level, reason)


def test_the_first_reason_in_the_order_wins():
    every = dict(
        heard=False, ready=False, fresh=False, magnet=False, agree=False,
        speed_ok=False, gyro=False, calibrated=False, limit1=1,
    )  # fmt: skip
    seen = []
    for reason, _ in r.JOINT_ORDER:
        _, found = JointReasons.joint(JointFacts(**every))
        seen.append(found)
        assert found == reason
        every = _without(every, reason)
    assert seen == [reason for reason, _ in r.JOINT_ORDER]


def _without(facts, reason):
    fixed = {
        r.NO_STATE: ("heard", True),
        r.BOARD_NOT_READY: ("ready", True),
        r.STALE: ("fresh", True),
        r.MAGNET_MISSING: ("magnet", True),
        r.SENSORS_DISAGREE: ("agree", True),
        r.SPEED_IMPLAUSIBLE: ("speed_ok", True),
        r.GYRO_MISSING: ("gyro", True),
        r.NOT_CALIBRATED: ("calibrated", True),
        r.LIMIT_PRESSED: ("limit1", 0),
    }[reason]
    return {**facts, fixed[0]: fixed[1]}


def test_the_reasons_are_exactly_the_fixed_set():
    assert [reason for reason, _ in r.JOINT_ORDER] == [
        "no_state", "board_not_ready", "stale", "magnet_missing", "sensors_disagree",
        "speed_implausible", "limit_pressed", "gyro_missing", "not_calibrated",
    ]  # fmt: skip
    assert [reason for reason, _ in r.COMMAND_ORDER] == ["brake", "no_effort", "board_not_ready"]


def test_the_commands_row_gives_sending_or_the_first_reason():
    assert JointReasons.commands(False, True, True) == (DiagnosticStatus.OK, r.SENDING)
    assert JointReasons.commands(True, False, False) == (DiagnosticStatus.WARN, r.BRAKE)
    assert JointReasons.commands(False, False, False) == (DiagnosticStatus.WARN, r.NO_EFFORT)
    assert JointReasons.commands(False, True, False) == (DiagnosticStatus.ERROR, r.BOARD_NOT_READY)


def test_a_pressed_switch_shows_although_the_joint_is_not_calibrated_or_has_no_gyro():
    """No steering joint is verified today: the end stop must not hide behind that."""
    assert verdict(calibrated=False, gyro=False, limit2=1) == (
        DiagnosticStatus.WARN,
        r.LIMIT_PRESSED,
    )


def test_every_reason_that_holds_is_listed_with_the_headline_first():
    facts = JointFacts(**{**FINE, "calibrated": False, "gyro": False, "limit1": 1})
    assert [reason for _, reason in JointReasons.holding(facts)] == [
        r.LIMIT_PRESSED, r.GYRO_MISSING, r.NOT_CALIBRATED,
    ]  # fmt: skip
    assert JointReasons.joint(facts) == (DiagnosticStatus.WARN, r.LIMIT_PRESSED)
    assert JointReasons.holding(JointFacts(**FINE)) == []


@pytest.mark.parametrize(
    "value, word", [(1, r.PRESSED), (0, r.RELEASED), (-1, r.NOT_REPORTED), (7, r.NOT_REPORTED)]
)
def test_a_switch_is_pressed_released_or_not_reported(value, word):
    assert JointFacts.switch(value) == word


def test_a_joint_that_reports_no_switch_raises_nothing():
    facts = JointFacts(**FINE)
    assert (facts.limit1, facts.limit2, facts.limit) == (-1, -1, False)
