"""WheelFits: the values of sensors.yaml that each step of the sensor window gives, from
recordings made here with known values, on the files of the rover."""

import math
from pathlib import Path

import pytest
from rover_configs import ConfigFiles
from rover_joints.calibration.fits.calibration_fit import FitError
from rover_joints.calibration.fits.wheel_fits import WheelFits
from rover_joints.calibration.harmonic_correction import HarmonicCorrection
from rover_joints.calibration.samples.sample_recorder import Sample
from rover_joints.calibration.session.wheel_config import WheelConfig

pytestmark = pytest.mark.unit

MADE = HarmonicCorrection(a1=60.0, b1=-85.0, a2=20.0, b2=12.0)
COUPLING = 5200.0
SCALE = 1.25


class Samples:
    """The two things WheelFits asks of BoardSamples."""

    def __init__(self, marked=None, recent=None):
        self._marked, self._recent = marked or {}, recent or {}

    def marked(self, motor):
        return self._marked.get(motor, [])

    def recent(self, motor):
        return self._recent.get(motor, [])


@pytest.fixture(scope="module")
def config():
    return WheelConfig.read(ConfigFiles(share=None), "fr")


def reading(angle, made):
    raw = angle
    for _ in range(60):
        raw = angle + made.at(raw)
    return round(raw) % 4096


def sweep(config, passes=6, span=270.0):
    """(steering, drive) samples of the wheel turned end to end at 45 deg/s, in the directions
    the files of the rover give, with the magnet's error MADE."""
    cal = config.calibration
    counts = config.steer_counts
    steps = int(span / 0.45)
    steer, drive = [], []
    for k in range(passes):
        way = 1 if k % 2 == 0 else -1
        for i in range(steps):
            turned = span * (i if way > 0 else steps - i) / steps
            t = len(steer) * 0.01
            magnet = reading((cal.steer.magnet_sign * (turned + 100.0)) * 4096 / 360.0, MADE)
            count = (65000 + cal.steer.quad_sign * round(turned * counts / 360.0)) % 65536
            rate = way * math.radians(45.0) / SCALE * cal.steer.magnet_sign
            steer.append(Sample(t=t, encoder=count, magnet=magnet, rate=rate))
            added = round(COUPLING * turned / 360.0)
            drive.append(Sample(t=t, encoder=(1000 + cal.drive.quad_sign * added) % 65536))
    return steer, drive


def test_the_sweep_gives_every_value_the_window_writes(config, tmp_path):
    steer, drive = sweep(config)
    fits = WheelFits(config, Samples(marked={1: steer, 2: drive}), tmp_path)
    found = fits.fit("sweep")
    assert found.drive["coupling"] == pytest.approx(COUPLING, rel=0.02)
    assert found.steer["gyro_scale"] == pytest.approx(SCALE, rel=0.03)
    assert found.steer["gyro_sign"] == 1
    harmonics = [found.steer[f"harmonic_{k}"] for k in ("a1", "b1", "a2", "b2")]
    assert harmonics == pytest.approx([MADE.a1, MADE.b1, MADE.a2, MADE.b2], abs=4.0)
    assert found.numbers["rms"] < 0.5 and Path(found.report).exists()
    assert set(found.steer) == {
        "harmonic_a1", "harmonic_b1", "harmonic_a2", "harmonic_b2",
        "backlash", "gyro_sign", "gyro_scale",
    }  # fmt: skip


def test_a_sweep_without_the_drive_count_is_refused_with_the_reason(config, tmp_path):
    steer, _ = sweep(config)
    gone = [Sample(t=s.t) for s in steer]
    fits = WheelFits(config, Samples(marked={1: steer, 2: gone}), tmp_path)
    with pytest.raises(FitError, match="drive"):
        fits.fit("sweep")


def test_the_zero_is_the_mean_of_the_magnet_at_rest(config, tmp_path):
    rest = [Sample(t=i * 0.01, magnet=1000 + (i % 3) - 1) for i in range(60)]
    found = WheelFits(config, Samples(recent={1: rest}), tmp_path).fit("zero")
    expected = (config.calibration.steer.magnet_sign * 1000) % 4096
    assert found.steer["magnet_zero"] == expected


def test_the_signs_need_both_motors_to_have_run(config, tmp_path):
    fits = WheelFits(config, Samples(), tmp_path)
    with pytest.raises(FitError, match="run the steer motor first"):
        fits.fit("signs")


def test_the_signs_of_both_motors_come_from_a_short_run_of_each(config, tmp_path):
    up = [Sample(t=i * 0.01, encoder=100 + 4 * i, magnet=50 + 2 * i) for i in range(100)]
    fits = WheelFits(config, Samples(), tmp_path)
    fits.ran("steer", up, 0.1)
    fits.ran("drive", [Sample(t=s.t, encoder=s.encoder) for s in up], 0.1)
    found = fits.fit("signs")
    read = config.read_sign
    assert found.steer == {"magnet_sign": int(read["steer"]), "quad_sign": int(read["steer"])}
    assert found.drive == {"quad_sign": int(read["drive"])}


def test_counts_per_turn_follow_the_turns_marked(config, tmp_path):
    samples = [Sample(t=i, encoder=(100 + 1000 * i) % 65536) for i in range(25)]
    found = WheelFits(config, Samples(marked={2: samples}), tmp_path).fit("turns", "drive", 4.0)
    expected = 24000 / 4.0 * config.read_scale["drive"]
    assert found.drive["counts_per_turn"] == pytest.approx(expected, rel=1e-3)


def test_an_unknown_step_is_refused(config, tmp_path):
    with pytest.raises(FitError, match="not one of"):
        WheelFits(config, Samples(), tmp_path).fit("polish")


def test_a_sign_found_by_the_signs_step_counts_for_the_zero_and_the_sweep(config, tmp_path):
    rest = [Sample(t=i * 0.01, magnet=1000) for i in range(60)]
    up = [Sample(t=i * 0.01, encoder=100 + 4 * i, magnet=2000 - 2 * i) for i in range(100)]
    fits = WheelFits(config, Samples(recent={1: rest}), tmp_path)
    assert (
        fits.fit("zero").steer["magnet_zero"]
        == (config.calibration.steer.magnet_sign * 1000) % 4096
    )
    fits.ran("steer", up, 0.1)
    fits.ran("drive", [Sample(t=s.t, encoder=s.encoder) for s in up], 0.1)
    found = fits.fit("signs")
    # the magnet counts down against a positive duty, so its sign is the opposite of the encoder's
    read = int(config.read_sign["steer"])
    assert found.steer["magnet_sign"] == -read and found.steer["quad_sign"] == read
    assert found.steer["magnet_zero"] == (-read * 1000) % 4096
