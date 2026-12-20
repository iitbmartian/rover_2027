"""configs/can/current_sensors.yaml: the zero and scale of each sensor, and the files it refuses."""

import copy
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigError, ConfigHashes, ConfigLoader  # noqa: E402
from rover_configs.board_node_parameters import BoardNodeParameters  # noqa: E402
from rover_configs.current_sensors import CurrentSensor, CurrentSensorFile  # noqa: E402
from rover_configs.loader import Section  # noqa: E402

pytestmark = pytest.mark.unit

# 3.2 V over 256 steps: 12.5 mV a step
FILE = {
    "adc": {"volts": 3.2, "steps": 256},
    "amplifier": {"gain": 0.5, "offset_volts": 0.0},
    "profiles": {
        "5A": {"volts_per_amp": 0.2, "zero_volts": 2.5},
        "20A": {"volts_per_amp": 0.1, "zero_volts": 2.5},
    },
    "motors": {"fr": {"motor1": "20A", "motor2": "5A"}, "base": {"motor1": "20A"}},
}


def sensors(*changes):
    """The sensors of FILE after `changes`, each (dotted key, value)."""
    content = copy.deepcopy(FILE)
    for key, value in changes:
        *path, last = key.split(".")
        found = content
        for part in path:
            found = found[part]
        found[last] = value
    return CurrentSensorFile(Section("can/current_sensors.yaml", content), ["fr", "base"]).sensors()


def test_a_profile_gives_the_reading_at_no_current_and_the_amps_of_a_step():
    found = sensors()
    # 2.5 V x 0.5 = 1.25 V at the pin: step 100. One amp is 0.1 V x 0.5 = 50 mV: 4 steps
    assert found[("fr", "motor1")] == CurrentSensor("20A", zero=100.0, scale=0.25)
    assert found[("fr", "motor2")] == CurrentSensor("5A", zero=100.0, scale=0.125)
    assert found[("fr", "motor1")].amps(140) == 10.0
    assert found[("fr", "motor1")].amps(60) == -10.0


def test_a_motor_that_is_not_listed_has_no_sensor():
    assert set(sensors()) == {("fr", "motor1"), ("fr", "motor2"), ("base", "motor1")}


def test_the_offset_of_the_op_amp_moves_the_zero_and_a_gain_below_0_turns_the_current_over():
    moved = sensors(("amplifier.offset_volts", 0.125))[("fr", "motor1")]
    assert (moved.zero, moved.scale) == (110.0, 0.25)
    inverted = sensors(("amplifier.gain", -0.5), ("amplifier.offset_volts", 2.5))
    assert inverted[("fr", "motor1")] == CurrentSensor("20A", zero=100.0, scale=-0.25)


def test_a_motor_may_have_its_own_measured_zero():
    found = sensors(("motors.fr.motor1", {"profile": "20A", "zero_volts": 2.6}))
    assert found[("fr", "motor1")] == CurrentSensor("20A", zero=104.0, scale=0.25)
    assert found[("base", "motor1")].zero == 100.0


@pytest.mark.parametrize(
    "key, value, named",
    [
        ("motors.fr.motor1", "7A", "profiles are 5A, 20A"),
        ("motors.fr.motor1", 20, "profiles are"),
        ("motors.fr.motor3", "20A", "motors.fr.motor3"),
        ("motors.shoulder", {"motor1": "20A"}, "motors.shoulder"),
        ("motors.fr.motor1", {"profile": "20A", "zero": 2.5}, "profile and zero_volts"),
        ("motors.fr.motor1", {"zero_volts": 2.5}, "profile and zero_volts"),
        ("motors.fr.motor1", {"profile": "20A", "zero_volts": "2.5"}, "zero_volts"),
        ("amplifier.gain", 0.0, "amplifier.gain"),
        ("adc.steps", 0, "adc.steps"),
        ("adc.volts", -3.3, "adc.volts"),
        ("profiles.20A.volts_per_amp", 0.0, "volts_per_amp"),
        ("profiles.20A", {"volts_per_amp": 0.1}, "zero_volts"),
    ],
)
def test_a_wrong_value_is_refused_by_name(key, value, named):
    with pytest.raises(ConfigError, match=named):
        sensors((key, value))


def with_sensors(text_of, tmp_path):
    """configs/can of the checkout with another current_sensors.yaml."""
    for name in ("boards.yaml", "buses.yaml", "current_sensors.yaml"):
        text = (REPO / "configs" / "can" / name).read_text(encoding="utf-8")
        (tmp_path / "can").mkdir(exist_ok=True)
        (tmp_path / "can" / name).write_text(
            text_of(text) if name == "current_sensors.yaml" else text, encoding="utf-8"
        )
    return ConfigLoader(tmp_path).load()


def test_the_board_node_gets_the_zero_and_scale_and_no_current_without_a_sensor(tmp_path):
    config = with_sensors(
        lambda text: text.split("motors:")[0] + "motors: {fr: {motor1: 20A}}\n", tmp_path
    )
    node = BoardNodeParameters(config).nodes()["fr_board"]
    sensor = config.current_sensor("fr", "motor1")
    field = "rx.motor1_sensors.field.motor1.current"
    assert (node[f"{field}.zero"], node[f"{field}.scale"]) == (sensor.zero, sensor.scale)
    assert node[f"{field}.unit"] == "A"
    assert "motor1.current" in node["rx.motor1_sensors.fields"]
    assert "motor2.current" not in node["rx.motor2_sensors.fields"]
    assert not [key for key in node if key.startswith("rx.motor2_sensors.field.motor2.current")]


def test_another_sensor_needs_no_flash(tmp_path):
    other = with_sensors(lambda text: text.replace("gain: 0.66", "gain: 0.5"), tmp_path)
    today = ConfigLoader(REPO / "configs").load()
    assert other.current_sensors != today.current_sensors
    assert ConfigHashes(other).all() == ConfigHashes(today).all()
