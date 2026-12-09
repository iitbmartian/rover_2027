"""When drive_actuator sends: a fake clock drives the pacer and its one timer."""

import pytest
from rover_actuators.stm32_blackpill.send_pacer import SendPacer

pytestmark = pytest.mark.unit

MIN, PERIOD, AFTER = 0.008, 0.01, 0.02


class Clocked:
    """The pacer as drive_actuator uses it: data and a timer that fires at due."""

    def __init__(self):
        self.pacer = SendPacer(MIN, PERIOD, AFTER)
        self.sends = []  # (time, newest value, repeat)
        self.value = 0
        self._send(0.0, repeat=True)

    def _send(self, now, repeat=False):
        self.sends.append((now, self.value, repeat))
        self.pacer.sent(now, repeat)

    def run_to(self, t):
        while self.pacer.due <= t:
            self._send(self.pacer.due, repeat=not self.pacer.pending)

    def data(self, t, value):
        self.run_to(t)
        self.value = value
        if self.pacer.offer(t):
            self._send(t)

    def times(self, since=0.0):
        return [t for t, _, _ in self.sends if t >= since]


def gaps(times):
    return [b - a for a, b in zip(times, times[1:], strict=False)]


def test_without_data_the_repeat_runs_at_the_period():
    c = Clocked()
    c.run_to(1.0001)
    assert len(c.sends) == 101 and gaps(c.times()) == pytest.approx([PERIOD] * 100)


def test_new_data_goes_out_at_once_and_is_repeated_after_the_silence():
    c = Clocked()
    c.data(0.1289, 7)  # 8.9 ms after the repeat before it
    assert c.sends[-1] == (0.1289, 7, False)
    c.run_to(0.1289 + AFTER + 2 * PERIOD + 1e-6)
    assert gaps(c.times(0.1289)) == pytest.approx([AFTER, PERIOD, PERIOD])
    assert all(v == 7 and repeat for _, v, repeat in c.sends[-3:])


def test_data_inside_the_spacing_waits_for_its_end_and_the_newest_wins():
    c = Clocked()
    c.data(0.109, 1)
    for k, t in enumerate((0.110, 0.112, 0.116)):
        c.data(t, 2 + k)
    c.run_to(0.118)
    assert c.sends[-2:] == [(0.109, 1, False), (pytest.approx(0.109 + MIN), 4, False)]


def test_fifty_efforts_inside_one_spacing_give_one_send_with_the_newest():
    c = Clocked()
    c.data(0.109, 1)  # sent at once, the spacing then runs to 0.109 + MIN
    for k in range(50):
        c.data(0.109 + (k + 1) * 1e-5, 2 + k)  # all 0.5 ms or less after the send
    c.run_to(0.109 + MIN + 1e-6)
    later = [(v, repeat) for t, v, repeat in c.sends if t > 0.109]
    assert later[0] == (51, False)  # one send with the last effort, the 49 before it dropped
    assert 2 not in [v for _, v, _ in c.sends] and 50 not in [v for _, v, _ in c.sends]


@pytest.mark.parametrize("rate", [150, 1000, 20000])
def test_a_burst_cannot_flood(rate):
    c = Clocked()
    for k in range(rate):  # one second
        c.data(0.1 + k / rate, k)
    c.run_to(1.2)
    burst = [t for t in c.times(0.1) if t < 1.1]
    assert min(gaps(c.times(0.1))) >= MIN - 1e-9 and len(burst) <= 1.0 / MIN + 1
    # the last value of the burst was not lost
    assert any(v == rate - 1 for _, v, _ in c.sends)


@pytest.mark.parametrize("rate", [10, 30, 45, 50, 62, 66, 90, 100])
def test_effort_up_to_100_hz_is_sent_at_once_and_no_more_often_than_before(rate):
    c = Clocked()
    jitter = (0.0, 0.0015, -0.001, 0.002, -0.0005)
    arrivals = [0.109 + k / rate + jitter[k % 5] for k in range(2 * rate)]
    for k, t in enumerate(arrivals):
        c.data(t, k + 1)  # 0 is what the first repeats carry
    c.run_to(arrivals[-1] + PERIOD)
    delays = [next(s for s, v, _ in c.sends if v == k + 1) - t for k, t in enumerate(arrivals)]
    window = [t for t in c.times(arrivals[0]) if t < arrivals[0] + 2.0]
    assert len(window) <= 201
    if rate == 100:
        # one send each; jitter beyond the 2 ms the spacing leaves costs the excess, not a tick
        assert max(delays) <= 0.001 and len(window) == 200
    else:  # a repeat just before it can hold one up, never longer than the spacing
        assert max(delays) <= MIN + 1e-9


def test_one_late_effort_leaves_no_lasting_delay():
    c = Clocked()
    arrivals = [0.109 + k * PERIOD for k in range(50)]
    arrivals[10] += 0.009  # late enough for a repeat before it
    for k, t in enumerate(arrivals):
        c.data(t, k + 1)  # 0 is what the first repeats carry
    delays = [next(s for s, v, _ in c.sends if v >= k + 1) - t for k, t in enumerate(arrivals)]
    assert max(delays) <= MIN + 1e-9 and delays[20:] == [0.0] * 30


def test_a_stale_timer_firing_is_told_apart_and_a_clock_jump_holds_nothing_up():
    p = SendPacer(MIN, PERIOD, AFTER)
    assert p.expired(5.0)
    p.sent(5.0)
    assert not p.expired(5.001) and p.expired(5.0 + AFTER)
    assert p.expired(1.0) and p.offer(1.0)
