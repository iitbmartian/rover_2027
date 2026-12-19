"""HarmonicFit: the harmonics the recorded samples were made with, and what is refused.
HarmonicReport: the files of a fit."""

import csv
import math

import pytest
from rover_drive_control.bench.sample_recorder import Sample
from rover_drive_control.calibration.calibration_fit import FitError
from rover_drive_control.calibration.harmonic_correction import HarmonicCorrection
from rover_drive_control.calibration.harmonic_fit import HarmonicFit
from rover_drive_control.calibration.harmonic_report import HarmonicReport

pytestmark = pytest.mark.unit

MADE = HarmonicCorrection(a1=60.0, b1=-85.0, a2=20.0, b2=12.0)
COUNTS = 16128.0


def reading(angle, made):
    """The raw magnet count of a wheel at this true count: raw - error(raw) = angle."""
    raw = angle
    for _ in range(60):
        raw = angle + made.at(raw)
    return round(raw) % 4096


def sweep(made=MADE, quad_sign=1, span=270.0, passes=6, lag=0.0, start=65000):
    """Samples at 100 Hz of a wheel turned end to end at 45 deg/s."""
    steps = int(span / 0.45)
    found = []
    for k in range(passes):
        way = 1 if k % 2 == 0 else -1
        for i in range(steps):
            turned = span * (i if way > 0 else steps - i) / steps
            magnet = reading((turned - lag * way + 100.0) * 4096 / 360.0, made)
            count = (start + quad_sign * round(turned * COUNTS / 360.0)) % 65536
            found.append(Sample(t=len(found) * 0.01, encoder=count, magnet=magnet))
    return found


def values(correction):
    return [correction.a1, correction.b1, correction.a2, correction.b2]


@pytest.mark.parametrize("quad_sign", [1, -1])
@pytest.mark.parametrize("lag", [0.0, 0.5])
def test_the_harmonics_are_found_whatever_way_the_encoder_counts(quad_sign, lag):
    result = HarmonicFit(sweep(quad_sign=quad_sign, lag=lag), COUNTS).result()
    assert values(result.correction) == pytest.approx(values(MADE), abs=3.0)
    assert result.rms < 0.2 and result.held_out < 0.3
    assert result.travel == pytest.approx((-135.0, 135.0), abs=1.0)


def test_the_fit_corrects_the_reading_to_the_true_turn():
    found = HarmonicFit(sweep(), COUNTS).result().correction
    low, high = (found.apply(reading(a, MADE), still=0) for a in (1200, 3200))
    assert high - low == pytest.approx(2000, abs=8)


def test_a_sensor_without_an_error_gives_next_to_nothing():
    result = HarmonicFit(sweep(made=HarmonicCorrection()), COUNTS).result()
    assert values(result.correction) == pytest.approx([0.0] * 4, abs=2.0)


def test_samples_without_a_magnet_are_left_out():
    samples = sweep()
    for i in range(0, len(samples), 50):
        samples[i] = Sample(t=samples[i].t, encoder=samples[i].encoder)
    result = HarmonicFit(samples, COUNTS).result()
    assert values(result.correction) == pytest.approx(values(MADE), abs=3.0)


def still(name, samples):
    return [
        Sample(**{"t": s.t, "encoder": s.encoder, "magnet": s.magnet, name: 7}) for s in samples
    ]


@pytest.mark.parametrize(
    "samples,why",
    [
        ([], "samples"),
        ([Sample(t=i * 0.01, encoder=5, magnet=5) for i in range(500)], "hardly moved"),
        (sweep(span=120.0), "degrees were covered"),
        (still("encoder", sweep()), "hardly moved"),
        (still("magnet", sweep()), "times"),
        (sweep(made=HarmonicCorrection(a1=540.0)), "not believable"),
        (sweep(span=359.0), "all the way round"),
    ],
)
def test_samples_that_cannot_give_a_fit_are_refused_with_the_reason(samples, why):
    with pytest.raises(FitError, match=why):
        HarmonicFit(samples, COUNTS).result()


def test_an_error_that_does_not_repeat_is_refused():
    first, other = sweep(passes=4), sweep(made=HarmonicCorrection(a1=-60.0, b1=85.0), passes=2)
    late = [Sample(t=s.t + first[-1].t + 0.01, encoder=s.encoder, magnet=s.magnet) for s in other]
    with pytest.raises(FitError, match="does not repeat"):
        HarmonicFit(first + late, COUNTS).result()


def test_a_fast_sweep_is_still_checked_on_samples_not_fitted():
    first, other = sweep(passes=4), sweep(made=HarmonicCorrection(a1=-60.0, b1=85.0), passes=1)
    late = [Sample(t=s.t + first[-1].t + 0.01, encoder=s.encoder, magnet=s.magnet) for s in other]
    with pytest.raises(FitError, match="does not repeat"):
        HarmonicFit(first + late, COUNTS).result()


def test_the_report_holds_every_degree_the_values_and_a_graph(tmp_path):
    result = HarmonicFit(sweep(), COUNTS).result()
    report = HarmonicReport(tmp_path / "new" / "fl_harmonics.csv")
    path = report.write(result)
    with path.open() as file:
        rows = list(csv.DictReader(file))
    assert len(rows) == len(result.raw)
    off = [float(r["function_deg"]) - float(r["actual_deg"]) for r in rows]
    assert math.sqrt(sum(v * v for v in off) / len(off)) == pytest.approx(result.rms, abs=1e-3)
    assert f"a1 {result.correction.a1:+.2f}" in report.text
    assert HarmonicReport(path).draw().read_bytes().startswith(b"\x89PNG")
