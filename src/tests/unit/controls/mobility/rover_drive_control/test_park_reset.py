"""A park retreat ends with an e-stop: the supervisor is reset and nothing drives after release."""

import pytest
from dynamic_cases import GUARD, MOTOR, replaced
from rover_drive_control.dynamic.dynamic_loops import DynamicLoops
from rover_drive_control.dynamic.safety.cbf_filter import CbfFilter
from rover_drive_control.dynamic.safety.park_supervisor import ParkSettings, ParkSupervisor
from rover_drive_control.loops.wheel_controller import WheelController
from rover_drive_control.pid.pid_gains import PidGains

pytestmark = pytest.mark.unit
PARK = ParkSettings(
    retrace=True,
    speed=0.67,
    on_ground=0.8,
    t_ground=1.0,
    max_travel=13.3,
    max_time=20.0,
    quiet_time=0.5,
)
QUIET = {"fl_steer": 0.0, "fl_drive": 0.0}
POSITIONS = {"fl_steer": 0.0}
STILL = {"fl_drive": 0.0}
DT = 0.01


def make_loops():
    guard = CbfFilter({"fl_drive": MOTOR}, {"fl_drive": replaced(GUARD)})
    park = ParkSupervisor(("fl",), PARK)
    drive = PidGains(kp=3.0, kv=0.0625, i_limit=0.5, hold_i_limit=0.3)
    loops = WheelController(("fl",), PidGains(kp=3.0), drive)
    return DynamicLoops(loops, ("fl",), guard=guard, park=park), park


def start_retreat(park):
    """The alarm the supervisor raises for a hot parked hold, with a path to retrace."""
    park.alarm = dict(
        state="retreat",
        parked=True,
        t=0.0,
        travel=0.0,
        limit=5.0,
        t_ground=0.0,
        t_quiet=0.0,
        joints=["fl_drive"],
        reason="parked hold on a slope is overheating",
        dirs={"fl_drive": 1.0},
        steer={"fl_steer": 0.0},
    )


def test_a_retreat_drives_the_wheel_backwards_while_the_operator_is_quiet():
    dyn, park = make_loops()
    start_retreat(park)
    for _ in range(20):
        dyn.update(QUIET, POSITIONS, STILL, DT)
    assert park.alarm["state"] == "retreat"
    assert dyn.last_u["fl_drive"] < 0.0


def test_the_reset_at_an_estop_ends_the_retreat():
    dyn, park = make_loops()
    start_retreat(park)
    dyn.update(QUIET, POSITIONS, STILL, DT)
    dyn.reset()
    assert park.alarm is None
    assert park.path.last is None


def test_after_the_release_nothing_is_driven_until_a_new_park_request():
    dyn, park = make_loops()
    plain = WheelController(
        ("fl",),
        PidGains(kp=3.0),
        PidGains(kp=3.0, kv=0.0625, i_limit=0.5, hold_i_limit=0.3),
    )
    start_retreat(park)
    for _ in range(20):
        dyn.update(QUIET, POSITIONS, STILL, DT)
    dyn.reset()  # the e-stop engaged and was released
    for _ in range(500):
        out = dyn.update(QUIET, POSITIONS, STILL, DT)
        assert out == plain.update(QUIET, POSITIONS, STILL, DT)
        assert out["fl_drive"] == 0.0
    assert park.alarm is None
    assert park.events == []


def test_a_reset_with_no_alarm_leaves_the_park_supervisor_idle():
    dyn, park = make_loops()
    dyn.reset()
    assert park.alarm is None
    assert park.events == []


def test_the_supervisor_reset_keeps_its_settings_and_can_alarm_again():
    dyn, park = make_loops()
    start_retreat(park)
    park.reset()
    start_retreat(park)
    dyn.update(QUIET, POSITIONS, STILL, DT)
    assert park.alarm["state"] == "retreat"
