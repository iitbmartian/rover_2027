"""The current sensor: volts to amps as abs(volts - zero_volts) / sensitivity."""

import math

import pytest
from rover_health.power_box.current_sensor import CurrentSensor, CurrentSensorSettings

pytestmark = pytest.mark.unit


@pytest.fixture
def sensor():
    return CurrentSensor(CurrentSensorSettings(zero_volts=2.5, sensitivity=0.033))


def test_the_zero_current_voltage_gives_zero_amps(sensor):
    assert sensor.amps(2.5) == 0.0


def test_a_voltage_above_zero_gives_amps_by_the_sensitivity(sensor):
    assert sensor.amps(2.5 + 0.33) == pytest.approx(10.0)


def test_a_voltage_below_zero_gives_the_same_amps_because_only_the_size_is_known(sensor):
    assert sensor.amps(2.5 - 0.33) == pytest.approx(10.0)


def test_a_reading_that_is_not_a_number_gives_nan(sensor):
    assert math.isnan(sensor.amps(math.nan))


@pytest.mark.parametrize("volts", [math.inf, -math.inf])
def test_an_infinite_reading_gives_nan(sensor, volts):
    assert math.isnan(sensor.amps(volts))


@pytest.mark.parametrize("sensitivity", [0.0, -0.033, math.nan, math.inf])
def test_a_sensitivity_that_is_not_above_zero_and_finite_is_refused(sensitivity):
    with pytest.raises(ValueError, match="sensitivity"):
        CurrentSensorSettings(zero_volts=2.5, sensitivity=sensitivity)


@pytest.mark.parametrize("zero_volts", [math.nan, math.inf])
def test_a_zero_voltage_that_is_not_finite_is_refused(zero_volts):
    with pytest.raises(ValueError, match="zero_volts"):
        CurrentSensorSettings(zero_volts=zero_volts, sensitivity=0.033)
