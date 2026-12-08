"""The effort array Unity reads, the finite check of the relay and the emulated sensors."""

import math
import random
from types import SimpleNamespace

import pytest
from rover_unity.drive.effort_array import EffortArray
from rover_unity.drive.sensor_relay import SensorRelay
from rover_unity.link.link_config import LinkConfig
from rover_unity.link.measurement_model import MeasurementModel

pytestmark = pytest.mark.unit


def test_the_array_is_steering_then_driving_in_the_wheel_order_with_signs():
    joints = [f"{w}_{k}" for k in ("steer", "drive") for w in ("fl", "br")]
    maps = {j: SimpleNamespace(cmd_sign=-1 if j == "br_drive" else 1) for j in joints}
    effort = {"fl_steer": 0.1, "br_steer": 0.2, "fl_drive": 0.3, "br_drive": 0.4}
    assert EffortArray(maps, ["br", "fl"]).of(effort) == [0.2, 0.1, -0.4, 0.3]


@pytest.mark.parametrize(
    "value, finite", [(1.0, True), (math.nan, False), ([0.0, math.inf], False), ("a", True)]
)
def test_a_part_that_is_not_finite_is_found(value, finite):
    assert SensorRelay.finite(value) is finite


def test_diff_speed_comes_from_the_wheel_angle_once_there_are_two():
    model = MeasurementModel(LinkConfig(drive_vel_mode="diff"), [], ["fl_drive"])
    rng = random.Random(1)
    assert model.measure(rng, 0.0, {}, {"fl_drive": 9.0}, {"fl_drive": 0.0})[1]["fl_drive"] == 9.0
    assert model.measure(rng, 0.5, {}, {"fl_drive": 9.0}, {"fl_drive": 1.0})[1]["fl_drive"] == 2.0
