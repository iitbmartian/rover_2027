"""SteerFilter: the 8 cases of steer_filter_host_test.c in rad, at the 100 Hz of the sensor frames,
and the rules the firmware filter had (seed, magnet loss, slip, encoder stall)."""

import math
import random

import pytest
from rover_drive_control.estimation.count_unwrap import CountUnwrap, CountUnwrapSettings
from rover_drive_control.estimation.steer_filter import (
    SteerFilter,
    SteerFilterNoise,
    SteerFilterSettings,
)

pytestmark = pytest.mark.unit

TURN = 2 * math.pi
MAG_COUNT = TURN / 4096.0  # rad per AS5600 count
QUAD_PER_MAG = 16128.0 / 4096.0
PERIOD = 0.010  # the sensor frames come every 10 ms
# rad after 50, 150, 201 and 300 frames of the recording
BEFORE = [0.40794282694588624, 0.9758039036361054, 1.4049088281490418, 0.7072131448008456]


def wrap_diff(a, b):
    """Shortest a - b on the circle, in rad."""
    return (a - b + math.pi) % TURN - math.pi


def new_filter(**changes):
    return SteerFilter(SteerFilterSettings(**changes))


def run_motion(start, rate, duration, quad_sign=1, seed=1):
    """A steering turning at `rate` counts/s from `start` counts. The encoder is a 16 bit counter
    that crosses 65535 to 0, the magnet carries +-1.5 counts of noise. Returns the filter, the worst
    error in rad after 0.2 s and whether it ended valid without a fault."""
    rng = random.Random(seed)
    steer = new_filter()
    unwrap = CountUnwrap(CountUnwrapSettings())
    origin = 65000 if rate > 0 else 500
    worst, estimate = 0.0, None
    for k in range(1, int(duration / PERIOD) + 1):
        t = k * PERIOD
        travel = rate * t  # counts of the magnet, not wrapped
        truth = (start + travel) % 4096.0
        magnet = round((truth + rng.uniform(-1.5, 1.5)) % 4096.0) % 4096
        encoder = unwrap.update(int(round(origin + quad_sign * travel * QUAD_PER_MAG)) % 65536, t)
        estimate = steer.update(t, magnet=magnet, encoder=encoder, rate=rate * MAG_COUNT)
        if t > 0.2 and estimate.valid:
            worst = max(worst, abs(wrap_diff(estimate.angle % TURN, truth * MAG_COUNT)))
    return steer, worst, estimate.valid and not estimate.fault


def test_it_starts_from_the_first_magnet_reading():
    steer = new_filter()
    first = steer.update(0.010, encoder=0.0)
    assert not first.valid
    assert first.fault  # no fault-free state before a magnet reading
    assert first.angle is None
    seeded = steer.update(0.020, magnet=319, encoder=0.0)
    assert seeded.valid and not seeded.fault
    assert seeded.angle == pytest.approx(0.48934, abs=1e-4)  # 319 counts, as the firmware test
    assert seeded.rate == 0.0


def test_a_variance_of_zero_is_refused_because_it_trusts_a_sensor_blindly():
    for name in ("r_encoder", "r_magnet", "r_rate"):
        with pytest.raises(ValueError, match=name):
            SteerFilterNoise(**{name: 0.0})
    with pytest.raises(ValueError):
        SteerFilterNoise(q_angle=-1.0)


def test_it_tracks_motion_through_the_magnet_wrap_and_the_16_bit_encoder_wrap():
    steer, worst, ok = run_motion(4000.0, 300.0, 3.0)  # 4000 past 0, the counter past 65535
    assert worst < 6.0 * MAG_COUNT
    assert steer.slips == 0
    assert ok
    steer, worst, _ = run_motion(100.0, -450.0, 3.0)
    assert worst < 6.0 * MAG_COUNT
    assert steer.slips == 0


def test_a_reversed_encoder_is_caught_and_re_anchored():
    steer, worst, _ = run_motion(1000.0, 300.0, 3.0, quad_sign=-1)
    assert steer.slips > 0
    assert worst < 2.0 * SteerFilterSettings().slip_limit


def test_a_slip_holds_the_fault_for_the_hold_time_and_then_clears():
    steer = new_filter()
    steer.update(0.000, magnet=1000, encoder=0.0)
    estimate = steer.update(0.010, magnet=1000, encoder=0.0)
    assert not estimate.fault
    # the encoder reports 300 counts of steering the magnet does not see: 300 / 3.94 = 76 mag counts
    # is under the limit, 1400 encoder counts (355 mag counts) is over it
    estimate = steer.update(0.020, magnet=1000, encoder=1400.0)
    assert steer.slips == 1
    assert estimate.fault
    assert steer.update(0.500, magnet=1000, encoder=1400.0).fault
    assert not steer.update(1.100, magnet=1000, encoder=1400.0).fault


def test_a_second_update_at_the_same_sample_time_changes_nothing():
    once, again = new_filter(), new_filter()
    for steer in (once, again):
        steer.update(0.0, magnet=2000, encoder=1000.0)
    a = once.update(0.010, magnet=2003, encoder=1010.0, rate=0.01)
    again.update(0.010, magnet=2003, encoder=1010.0, rate=0.01)
    b = again.update(0.010, magnet=2003, encoder=1010.0, rate=0.01)
    assert (b.angle, b.rate, b.variance) == (a.angle, a.rate, a.variance)


def test_losing_the_magnet_restarts_the_filter_and_the_next_reading_seeds_it():
    steer = new_filter()
    steer.update(0.001, magnet=500, encoder=0.0)
    t = 0.001
    while t < 0.001 + 0.2 + 0.005:
        t += PERIOD
        estimate = steer.update(t, encoder=0.0)
    assert not estimate.valid
    assert estimate.fault
    seeded = steer.update(t + PERIOD, magnet=700, encoder=0.0)
    assert seeded.valid
    assert seeded.angle == pytest.approx(700 * MAG_COUNT, abs=1e-6)


def test_a_reading_that_is_no_number_is_ignored():
    steer = new_filter()
    steer.update(0.0, magnet=123, encoder=0.0)
    for step, bad in enumerate((math.nan, math.inf, -math.inf), start=1):
        estimate = steer.update(0.010 * step, magnet=123, encoder=0.0, rate=bad)
    assert estimate.valid
    assert math.isfinite(estimate.angle) and math.isfinite(estimate.rate)
    assert math.isfinite(estimate.variance)


def test_a_stationary_steering_with_noisy_readings_is_smoothed():
    steer = new_filter()
    rng = random.Random(7)
    worst = 0.0
    for k in range(500):
        t = k * PERIOD
        magnet = 3589 + rng.randint(-2, 2)  # +-2 counts, more than the measured 1.4 std
        estimate = steer.update(t, magnet=magnet, encoder=777.0, rate=0.0)
        if t > 0.1:
            worst = max(worst, abs(wrap_diff(estimate.angle % TURN, 3589 * MAG_COUNT)))
    # the stuck encoder holds the first reading, as in the firmware test
    assert worst <= 2.0 * MAG_COUNT + 1e-9
    assert steer.slips == 0


def test_a_standing_encoder_is_not_fused_after_the_stall_time():
    def error_at(stop):
        steer = new_filter()
        steer.update(0.0, magnet=1000, encoder=0.0)
        worst = 0.0
        for k in range(1, 600):  # 6 s with the magnet at 1040 and the encoder stuck at 0
            t = k * PERIOD
            estimate = steer.update(t, magnet=1040, encoder=0.0, rate=0.0)
            if t >= stop - 0.05 and t <= stop:
                worst = max(worst, abs(wrap_diff(estimate.angle % TURN, 1040 * MAG_COUNT)))
        return worst

    pulled = error_at(2.5)  # the encoder still counts: it holds the estimate back
    free = error_at(5.5)  # past 3 s it is left out
    assert free < 0.3 * pulled


def test_a_rate_reading_moves_the_rate_estimate_with_its_sign():
    steer = new_filter()
    steer.update(0.0, magnet=1000, encoder=0.0)
    for k in range(1, 50):
        estimate = steer.update(k * PERIOD, magnet=1000, encoder=0.0, rate=0.5)
    assert estimate.rate > 0.1
    for k in range(50, 200):
        estimate = steer.update(k * PERIOD, magnet=1000, encoder=0.0, rate=-0.5)
    assert estimate.rate < -0.1


def test_the_noise_is_per_second_so_a_longer_step_adds_more_variance():
    short, long = new_filter(), new_filter()
    for steer in (short, long):
        steer.update(0.0, magnet=1000)
    a = short.update(0.010)
    b = long.update(0.040)
    assert b.variance > a.variance


def test_without_play_the_angles_are_those_of_before_the_play_band():
    """The values are a recording of the filter as it was with BacklashWatch, at a play of 0."""
    steer = new_filter()
    found = {}
    for i in range(301):
        angle = math.radians(60.0) * math.sin(0.008 * i)
        estimate = steer.update(
            i * PERIOD,
            magnet=round(angle / MAG_COUNT) % 4096,
            encoder=float(round(angle / MAG_COUNT * QUAD_PER_MAG) + (1400 if i > 200 else 0)),
            rate=math.radians(60.0) * 0.8 * math.cos(0.008 * i),
        )
        found[i] = estimate.angle
    assert [found[i] for i in (50, 150, 201, 300)] == pytest.approx(BEFORE, abs=1e-12)
    assert steer.slips == 1
