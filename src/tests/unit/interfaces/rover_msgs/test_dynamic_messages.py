"""The dynamic mode's messages: field names and types are pinned, constants and nesting hold."""

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rover_msgs.msg import AutotuneStatus, DriveGuard, DriveSlip, SlopeEstimate, WheelSlip

pytestmark = pytest.mark.unit

FIELDS = {
    DriveGuard: {
        "header": "std_msgs/Header",
        "alarm": "uint8",
        "reason": "string",
        "cannot_progress": "sequence<string>",
        "hot_holds": "sequence<string>",
    },
    DriveSlip: {
        "header": "std_msgs/Header",
        "any": "boolean",
        "vehicle": "boolean",
        "stuck": "boolean",
        "reference_vx": "float",
        "reference_vy": "float",
        "wheels": "sequence<rover_msgs/WheelSlip>",
    },
    WheelSlip: {
        "wheel": "string",
        "slipping": "boolean",
        "slip_ratio": "float",
        "residual": "float",
        "ground_speed": "float",
    },
    SlopeEstimate: {
        "header": "std_msgs/Header",
        "ready": "boolean",
        "trust": "float",
        "pitch": "float",
        "roll": "float",
        "k_slope": "float",
        "cg_height": "float",
        "learned": "uint32",
        "max_duty": "float",
    },
    AutotuneStatus: {
        "header": "std_msgs/Header",
        "phase": "uint8",
        "joint": "string",
        "warning": "boolean",
        "text": "string",
    },
}


@pytest.mark.parametrize("msg", list(FIELDS), ids=lambda m: m.__name__)
def test_field_names_and_types_are_stable(msg):
    assert msg.get_fields_and_field_types() == FIELDS[msg]


def test_constants_have_their_values():
    assert (DriveGuard.NONE, DriveGuard.ALARM, DriveGuard.RETRACE, DriveGuard.HOLD) == (0, 1, 2, 3)
    phases = ("WAIT", "PRECHECK", "SETTLE", "EXCITE", "FIT", "APPLYING", "FINISHED", "ABORTED")
    assert [getattr(AutotuneStatus, p) for p in phases] == list(range(8))


def test_a_drive_slip_with_its_wheels_survives_the_wire():
    m = DriveSlip(any=True, reference_vx=0.5)
    m.wheels = [WheelSlip(wheel=w, slipping=w == "fl", slip_ratio=0.25) for w in ("fl", "fr")]
    r = deserialize_message(serialize_message(m), DriveSlip)
    assert r.any and [w.wheel for w in r.wheels] == ["fl", "fr"]
    assert r.wheels[0].slipping and r.wheels[0].slip_ratio == 0.25


def test_a_guard_alarm_names_its_joints():
    m = DriveGuard(alarm=DriveGuard.ALARM, reason="x", cannot_progress=["fl_drive"])
    r = deserialize_message(serialize_message(m), DriveGuard)
    assert (r.alarm, list(r.cannot_progress), list(r.hot_holds)) == (1, ["fl_drive"], [])
