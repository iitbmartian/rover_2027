"""The files of configs/joints/mobility make the settings of every wheel, with nothing measured
claimed as verified."""

import math
from pathlib import Path

import pytest
import yaml
from rover_joints.wheels.parameters.estimation_parameters import EstimationParameters
from rover_node_kit.values.wheels import WHEELS

pytestmark = pytest.mark.unit

FOLDER = Path(__file__).resolve().parents[6] / "configs/joints/mobility"
MOTORS = FOLDER.parents[2] / "src/description/rover_description/config/rover_motors.yaml"
FILES = ("wheels.yaml", "calibration/sensors.yaml", "calibration/filter.yaml")


def flat(values, prefix=""):
    """{dotted name: value} of nested parameters, as a node declares them."""
    found = {}
    for key, value in values.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            found.update(flat(value, f"{name}."))
        else:
            found[name] = value
    return found


def shipped():
    values = {}
    for name in FILES:
        data = yaml.safe_load((FOLDER / name).read_text(encoding="utf-8"))
        assert list(data) == ["wheel_joints"], f"{name} holds the block of wheel_joints only"
        values.update(flat(data["wheel_joints"]["ros__parameters"]))
    return values


def read(values):
    return EstimationParameters.read(values.__getitem__, values.__contains__)


def test_every_wheel_gets_its_settings_from_the_files():
    settings = read(shipped())
    assert set(settings) == set(WHEELS)
    for wheel in WHEELS:
        assert settings[wheel].steer.encoder_counts_per_rev == pytest.approx(16128.0)
        assert settings[wheel].drive.ticks_per_rev == pytest.approx(10562.16)
        assert settings[wheel].drive.average.new_weight == 0.05


def test_the_zeros_and_the_noise_are_those_of_each_wheel():
    settings = read(shipped())
    assert [settings[w].calibration.steer.magnet_zero for w in ("fr", "fl", "br", "bl")] == [
        811,
        3466,
        2148,
        989,
    ]
    assert settings["fr"].steer.noise.r_magnet == pytest.approx(3.311e-05)
    assert settings["bl"].steer.noise.r_magnet == pytest.approx(2.955e-05)
    assert settings["fl"].steer.noise.r_encoder == pytest.approx(2.353e-06)


def test_nothing_measured_is_claimed_and_the_coupling_starts_at_zero():
    settings = read(shipped())
    for wheel in WHEELS:
        calibration = settings[wheel].calibration
        assert not calibration.verified
        assert calibration.drive.coupling == 0.0
        assert calibration.steer.gyro_scale == 1.0
        assert settings[wheel].steer.backlash == 0.0


def test_a_counts_per_turn_of_a_wheel_replaces_the_common_one():
    values = shipped()
    values["sensors.fr.drive.counts_per_turn"] = 10600.0
    values["sensors.fr.steer.counts_per_turn"] = 16000.0
    settings = read(values)
    assert settings["fr"].drive.ticks_per_rev == 10600.0
    assert settings["fr"].steer.encoder_counts_per_rev == 16000.0
    assert settings["fl"].drive.ticks_per_rev == pytest.approx(10562.16)


def test_a_wheel_may_have_its_own_gear_ratio_or_counts_per_motor_turn():
    values = shipped()
    values["joints.bl_drive.gear_ratio"] = 400.0
    values["joints.bl_steer.encoder_counts_per_motor_turn"] = 14.0
    settings = read(values)
    assert settings["bl"].drive.ticks_per_rev == pytest.approx(28.0 * 400.0)
    assert settings["bl"].steer.encoder_counts_per_rev == pytest.approx(14.0 * 576.0)
    assert settings["br"].drive.ticks_per_rev == pytest.approx(10562.16)


def test_the_motor_model_and_the_wheel_files_agree_on_the_gear_ratios():
    motors = yaml.safe_load(MOTORS.read_text(encoding="utf-8"))["rover_motors"]
    values = shipped()
    assert motors["drive_motor"]["gear_ratio"] == pytest.approx(
        values["drive.gear_ratio"], rel=1e-3
    )
    assert motors["steer_motor"]["gear_ratio"] == pytest.approx(
        values["steer.gear_ratio"], rel=1e-3
    )


@pytest.mark.parametrize(
    ("name", "value", "wrong"),
    [
        ("sensors.fr.steer.magnet_zero", 5000, "sensors.fr.steer.magnet_zero"),
        ("sensors.fl.drive.coupling", math.nan, "sensors.fl.drive.coupling"),
        ("drive.gear_ratio", 0.0, "drive.gear_ratio"),
        ("steer.magnet_counts_per_turn", 1024.0, "steer.magnet_counts_per_turn"),
        ("drive_speed_new_weight", 1.5, "drive_speed_new_weight"),
        ("steer_filter.br.r_magnet", 0.0, "steer_filter.br.r_magnet"),
    ],
)
def test_a_wrong_value_is_refused_by_name(name, value, wrong):
    values = shipped()
    values[name] = value
    with pytest.raises(ValueError, match=wrong):
        read(values)
