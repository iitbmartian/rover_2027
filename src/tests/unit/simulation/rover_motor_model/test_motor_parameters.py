"""MotorParameters reading overrides from a stand-in node."""

import math
from types import SimpleNamespace

import pytest
from rover_motor_model.motor_parameters import MotorParameters
from rover_motor_model.motor_settings import DRIVE_MOTOR, PlantParams

pytestmark = pytest.mark.unit


class FakeNode:
    """The one call MotorParameters makes on a node."""

    def __init__(self, params=None):
        self._params = params or {}

    def get_parameters_by_prefix(self, prefix):
        start = prefix + "."
        return {
            k[len(start) :]: SimpleNamespace(value=v)
            for k, v in self._params.items()
            if k.startswith(start)
        }


def test_motor_parameters_override_the_defaults_and_ignore_other_keys():
    node = FakeNode({"drive_motor.gear_ratio": 50, "drive_motor.colour": "red"})
    motor = MotorParameters.motor(node, "drive_motor", DRIVE_MOTOR)
    assert motor.gear_ratio == 50.0 and motor.kt == DRIVE_MOTOR.kt


@pytest.mark.parametrize(
    "key, value", [("kt", -1.0), ("kt", math.nan), ("resistance", 0.0), ("gear_ratio", 0.0)]
)
def test_motor_parameters_refuse_values_out_of_range(key, value):
    with pytest.raises(ValueError, match=key):
        MotorParameters.motor(FakeNode({f"m.{key}": value}), "m", DRIVE_MOTOR)


def test_plant_parameters_keep_the_end_stops_and_refuse_zero_inertia():
    defaults = PlantParams(0.05, 2.0, 3.0, -1.75, 1.75)
    node = FakeNode({"p.viscous": 1.0, "p.pos_min": -9.0})
    plant = MotorParameters.plant(node, "p", defaults)
    assert plant.viscous == 1.0 and plant.pos_min == defaults.pos_min
    with pytest.raises(ValueError, match="inertia"):
        MotorParameters.plant(FakeNode({"p.inertia": 0.0}), "p", defaults)
