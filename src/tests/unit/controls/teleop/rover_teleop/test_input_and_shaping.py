"""Stick shaping, ramps, button edges, the dead man, the speed scale and the gains."""

import math

import pytest
from rover_drive_kinematics.angles.slew_limiter import SlewLimiter
from rover_teleop.input.device_map import DeviceMap
from rover_teleop.input.joy_frame import JoyFrame
from rover_teleop.input.stale_input import StaleInput
from rover_teleop.mapping.teleop_context import Gain
from rover_teleop.shaping.axis_shaper import AxisShaper
from rover_teleop.shaping.dead_man import DeadMan
from rover_teleop.shaping.edge_detector import EdgeDetector
from rover_teleop.shaping.speed_scale import MIN_SCALE, SpeedScale

pytestmark = pytest.mark.unit

NAN, INF = float("nan"), float("inf")
PAD = DeviceMap({"vx": 1, "off": -1}, {"vx": True, "off": False}, {"deadman": 0})


def test_stick_shaping():
    assert AxisShaper(0.1, 0.5).shape(0.05) == 0.0
    assert AxisShaper(0.1, 0.5).shape(1.0) == pytest.approx(1.0)
    assert AxisShaper(0.1, 0.0).shape(-1.0) == pytest.approx(-1.0)
    assert AxisShaper(0.1, 0.0).shape(0.55) == pytest.approx(0.5)
    for bad in (NAN, INF, -INF):
        assert AxisShaper(0.1, 0.3).shape(bad) == 0.0


def test_the_limiter_ramps_and_never_returns_a_non_finite_value():
    limiter = SlewLimiter(1.0, 2.0)
    assert limiter.step(1.0, 0.1) == pytest.approx(0.1)
    for bad in (NAN, INF, -INF):
        assert math.isfinite(limiter.step(bad, 0.1))
    assert limiter.value == 0.0


def test_the_device_map_clamps_inverts_and_ignores_what_is_missing():
    assert PAD.axis(JoyFrame((0.0, 3.0)), "vx") == -1.0
    assert PAD.axis(JoyFrame((0.0, NAN)), "vx") == 0.0
    assert PAD.axis(JoyFrame(()), "vx") == 0.0
    assert PAD.axis(JoyFrame((1.0,)), "off") == 0.0


def test_an_edge_is_a_press_once():
    edges, down = EdgeDetector(), JoyFrame(buttons=(1,))
    assert edges.first and edges.pressed(PAD, down, "deadman")
    edges.take(down)
    assert not edges.first and not edges.pressed(PAD, down, "deadman")


def test_the_dead_man_and_the_speed_scale():
    assert DeadMan().allows(PAD, (1,)) and not DeadMan().allows(PAD, (0,))
    scale = SpeedScale(0.5)
    scale.from_axis(-1.0)
    assert scale.value == pytest.approx(MIN_SCALE)
    with pytest.raises(ValueError):
        SpeedScale(1.5)


def test_a_gain_follows_the_scale_and_boost_only_when_told():
    assert Gain("a", scaled=True, boosted=True).value(2.0, 0.5, 3.0) == 3.0
    assert Gain("a", jog=True).value(2.0, 0.5, 3.0) == 2.0


def test_an_input_is_fresh_for_the_timeout_and_never_before_it_was_heard():
    stale = StaleInput(0.5)
    assert not stale.fresh(10.0)
    stale.heard(10.0)
    assert stale.fresh(10.4) and stale.fresh(10.5)
    assert not stale.fresh(10.6)


def test_an_input_stamped_in_the_future_is_not_fresh():
    stale = StaleInput(0.5)
    stale.heard(10.0)
    assert not stale.fresh(9.0)


def test_a_button_down_in_the_first_frame_is_a_press_for_the_stop_only():
    edges, down = EdgeDetector(), JoyFrame(buttons=(1,))
    assert edges.pressed(PAD, down, "deadman")
    assert not edges.newly_pressed(PAD, down, "deadman")
    edges.take(JoyFrame(buttons=(0,)))
    assert edges.newly_pressed(PAD, down, "deadman")
