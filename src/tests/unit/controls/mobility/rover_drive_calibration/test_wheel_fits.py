"""WheelConfig and WheelFits: what the files of the rover say of a wheel, and each step fitted from
samples of its board. The signs and scales of the target's file are applied once, not twice."""

import math
from types import SimpleNamespace

import pytest
from rover_configs import ConfigFiles
from rover_drive_calibration.fits.calibration_fit import FitError
from rover_drive_calibration.fits.wheel_fits import WheelFits
from rover_drive_calibration.samples.board_samples import BoardSamples
from rover_drive_calibration.session.wheel_config import WheelConfig
from rover_drive_control.calibration.harmonic_correction import HarmonicCorrection
from rover_node_kit.values.wheels import WHEELS

pytestmark = pytest.mark.unit

FILES = ConfigFiles(share=None)


class Wheel:
    """The fits of one wheel and the board states they read."""

    def __init__(self, wheel, folder):
        self.config = WheelConfig.read(FILES, wheel)
        self.samples = BoardSamples()
        self.fits = WheelFits(self.config, self.samples, folder)
        self._t = 0

    def feed(self, magnet=0, steer=0, drive=0, current=0.0):
        """One board state, 10 ms after the last."""
        self._t += 1
        stamp = SimpleNamespace(sec=0, nanosec=self._t * 10_000_000)
        common = {"stamp": stamp, "board_time": math.nan, "rate": math.nan, "current": current}
        common.update(limit1=0, limit2=0)
        self.samples.take(
            SimpleNamespace(
                motor1=SimpleNamespace(encoder=steer % 65536, magnet=magnet % 4096, **common),
                motor2=SimpleNamespace(encoder=drive % 65536, magnet=math.nan, **common),
            )
        )

    def fit(self, *step):
        return self.fits.fit(*step)[1]


@pytest.fixture
def wheel(tmp_path):
    return lambda name: Wheel(name, tmp_path)


@pytest.mark.parametrize("name", WHEELS)
def test_the_files_of_the_rover_serve_every_wheel(name):
    config = WheelConfig.read(FILES, name)
    assert config.numbers == {"steer": 1, "drive": 2} and config.bench_action == "bench/run"
    assert config.steer_counts > 0 and 0 < config.stop_effort < 1
    for signs in (config.cmd_sign, config.read_sign):
        assert set(signs) == {"steer", "drive"} and {abs(s) for s in signs.values()} == {1.0}


def test_the_zero_of_a_still_wheel_is_its_magnet_reading_and_the_drive_has_none(wheel):
    fl = wheel("fl")
    for _ in range(50):
        fl.feed(magnet=319)
    assert fl.fit("zero", "steer") == {"magnet_zero": 319}
    with pytest.raises(FitError, match="drive"):
        fl.fit("zero", "drive")


def test_the_current_at_rest_is_the_offset(wheel):
    fl = wheel("fl")
    for _ in range(50):
        fl.feed(current=1.5)
    assert fl.fit("current", "drive") == {"current_offset": pytest.approx(1.5)}


def test_a_fitted_sign_leaves_the_read_sign_of_the_target_to_be_applied_once(wheel):
    fr = wheel("fr")  # its read_sign is -1
    with pytest.raises(FitError, match="run this motor"):
        fr.fit("sign", "steer")
    run = fr.samples.begin_run(1)
    for i in range(10):
        fr.feed(magnet=100 + 20 * i, steer=80 * i)
    fr.fits.ran("steer", run, 0.1)
    assert fr.fit("sign", "steer") == {"magnet_sign": -1, "quad_sign": -1}


def test_counts_per_turn_leave_the_read_scale_of_the_target_to_be_applied_once(wheel):
    fr = wheel("fr")
    fr.samples.mark(2)
    for i in range(11):
        fr.feed(drive=100 * i)
    expected = 1000.0 * fr.config.read_scale["drive"]
    assert fr.config.read_scale["drive"] > 1  # else this shows nothing
    assert fr.fit("turns", "drive", 1.0) == {"quad_counts_per_turn": pytest.approx(expected)}


def test_the_offset_is_how_much_further_the_magnet_turned_than_the_quadrature(wheel):
    fr = wheel("fr")
    fr.samples.mark(1)
    for i in range(11):  # 1000 magnet counts beside 0.9 of the same turn in quadrature
        fr.feed(magnet=100 * i, steer=round(90 * i * fr.config.steer_counts / 4096))
    found = fr.fit("offset", "steer")["magnet_to_quad_offset"]
    assert found == pytest.approx(100 * 360 / 4096, abs=0.1)


def test_the_backlash_is_the_play_between_the_two_sensors(wheel):
    fl = wheel("fl")
    fl.samples.mark(1)
    encoder = [*range(0, 2000, 100), *range(2000, 1000, -100), *range(1000, 2100, 100)]
    out = encoder[0]
    for count in encoder:  # 200 quadrature counts of play, about 4.5 degrees
        out = min(max(out, count - 100), count + 100)
        fl.feed(magnet=round(out * 4096 / fl.config.steer_counts), steer=count)
    assert fl.fit("backlash", "steer")["backlash"] == pytest.approx(4.5, abs=2.5)


def test_the_harmonics_are_fitted_since_the_mark_and_reported(wheel, tmp_path):
    fl = wheel("fl")
    made = HarmonicCorrection(a1=60.0, b1=-30.0)
    fl.samples.mark(1)
    with pytest.raises(FitError):
        fl.fit("harmonics", "steer")  # nothing was turned yet
    for degrees in [*range(270), *range(270, 0, -1)] * 4:
        raw = true = degrees * 4096 / 360
        for _ in range(60):
            raw = true + made.at(raw)
        fl.feed(magnet=round(raw), steer=round(degrees * fl.config.steer_counts / 360))
    report, found = fl.fits.fit("harmonics", "steer")
    assert found["harmonic_a1"] == pytest.approx(60.0, abs=6.0)
    assert found["harmonic_b1"] == pytest.approx(-30.0, abs=6.0)
    assert (tmp_path / report).parent == tmp_path and (tmp_path / report).exists()


@pytest.mark.parametrize("step", ["offset", "backlash", "harmonics"])
def test_the_drive_has_no_magnet_to_compare(wheel, step):
    with pytest.raises(FitError, match="drive has no magnet"):
        wheel("fl").fit(step, "drive")
