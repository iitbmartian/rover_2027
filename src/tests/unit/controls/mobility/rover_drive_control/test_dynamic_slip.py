"""The slip detector: one wheel spinning, all of them, a stuck rover, and none while gripping."""

import pytest
from dynamic_cases import SLIP, STATIONS
from rover_drive_control.dynamic.load.vector3 import G
from rover_drive_control.dynamic.slip.debounce import Debounce
from rover_drive_control.dynamic.slip.slip_detector import SlipDetector

pytestmark = pytest.mark.unit
WHEELS = list(STATIONS)
STRAIGHT = dict.fromkeys(WHEELS, 0.0)


def run(profile, seconds=4.0, dt=0.01):
    """profile(t) -> (body speed m/s, {wheel: speed factor}, body acceleration m/s^2)."""
    det = SlipDetector(STATIONS, 0.15, SLIP)
    out = []
    for k in range(int(seconds / dt)):
        t = k * dt
        v, factor, a = profile(t)
        ws = {w: v / 0.15 * factor.get(w, 1.0) for w in WHEELS}
        o = det.update(dt, ws, STRAIGHT, gyro=(0, 0, 0), accel=(a, 0.0, G), g=(0.0, 0.0, -G))
        out.append((t, o["any"], dict(o["wheel"])))
    return out


def test_no_slip_while_gripping_even_when_braking_hard():
    def profile(t):
        a = 2.0 if t < 1.0 else (-2.0 if t < 2.0 else 0.0)
        return 2.0 * min(t, 1.0) - 2.0 * max(0.0, min(t, 2.0) - 1.0), {}, a

    assert not any(any_slip for _, any_slip, _ in run(profile))


def test_one_spinning_wheel_is_named_and_clears():
    def profile(t):
        return 0.5, ({"fl": 2.0} if 1.0 <= t < 2.0 else {}), 0.0

    out = run(profile)
    assert any(w["fl"] for t, _, w in out if 1.2 < t < 2.0)
    assert not any(w["br"] for _, _, w in out)
    assert not any(any_slip for t, any_slip, _ in out if t > 2.6)


def test_all_wheels_spinning_on_a_stopped_rover_is_stuck():
    det = SlipDetector(STATIONS, 0.15, SLIP)
    flagged = stuck = False
    for k in range(250):
        t = k * 0.01
        a = -10.0 if 1.0 <= t < 1.05 else 0.0  # the rover stops dead, the wheels keep turning
        ws = dict.fromkeys(WHEELS, 0.5 / 0.15)
        o = det.update(0.01, ws, STRAIGHT, (0, 0, 0), (a, 0.0, G), (0.0, 0.0, -G), v_cmd=0.5)
        if t > 1.3:
            flagged |= o["vehicle"]
            stuck |= o["stuck"]
    assert flagged and stuck


def test_ground_speed_per_wheel_without_an_imu():
    det = SlipDetector(STATIONS, 0.1, SLIP)
    o = det.update(0.01, dict.fromkeys(WHEELS, 5.0), STRAIGHT)
    assert all(abs(o["ground"][w] - 0.5) < 1e-6 for w in WHEELS)
    assert not o["any"]


def test_a_missing_wheel_or_bad_step_changes_nothing():
    det = SlipDetector(STATIONS, 0.15, SLIP)
    before = det.out
    assert det.update(0.01, {"fl": 1.0}, STRAIGHT) is before
    assert det.update(0.0, dict.fromkeys(WHEELS, 1.0), STRAIGHT) is before


def test_a_debounced_flag_needs_its_time_to_rise_and_to_fall():
    flag = Debounce()
    assert not flag(True, 0.05, 0.1, 0.4) and flag(True, 0.05, 0.1, 0.4)
    assert flag(False, 0.3, 0.1, 0.4) and not flag(False, 0.1, 0.1, 0.4)
