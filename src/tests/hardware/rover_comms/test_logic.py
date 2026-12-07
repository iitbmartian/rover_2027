"""Silence counting, the restart decision and the link quality estimate."""

import pytest
from rover_comms.logic import (
    DEGRADED,
    LOST,
    OK,
    POOR,
    LinkEstimator,
    LinkLimits,
    Silence,
    Supervisor,
)

pytestmark = pytest.mark.unit


def test_silence_counts_from_the_start_until_a_beat():
    s = Silence(10.0)
    assert s.age(10.4) == pytest.approx(0.4)
    s.heard(12.0)
    assert s.age(12.1) == pytest.approx(0.1)


def test_no_restart_while_the_heartbeat_is_recent():
    assert not Supervisor(10, 60, 0).should_restart(5, True, 100)


def test_restart_when_silent_long_and_the_peer_answers():
    assert Supervisor(10, 60, 0).should_restart(11, True, 100)


def test_no_restart_when_the_radio_is_down_too():
    assert not Supervisor(10, 60, 0).should_restart(30, False, 100)


def test_no_second_restart_within_the_cooldown():
    s = Supervisor(10, 60, 0)
    assert s.should_restart(11, True, 100)
    s.restarted(100)
    assert not s.should_restart(30, True, 130)
    assert s.should_restart(70, True, 161)


def probes(est, start, count, rtt, period=0.2, lose=()):
    """Send count probes every period s, each answered after rtt s unless its index is in lose."""
    for i in range(count):
        seq, sent = start + i, (start + i) * period
        est.sent(seq, sent)
        if i not in lose:
            assert est.received(seq, sent, sent + rtt) == pytest.approx(rtt)
    return (start + count) * period


def test_lost_until_the_first_reply_then_the_measured_level_at_once():
    est = LinkEstimator(LinkLimits())
    assert est.report(0.0).level == LOST
    est.sent(0, 0.0)
    est.received(0, 0.0, 0.005)
    report = est.report(0.01)
    assert report.level == OK and report.rtt == pytest.approx(0.005)


def test_numbers_before_any_reply_say_unknown():
    report = LinkEstimator(LinkLimits()).report(5.0)
    assert (report.rtt, report.rtt_p95, report.loss_pct) == (-1.0, -1.0, 0.0)


def test_round_trip_is_smoothed_and_the_p95_is_taken_over_the_window():
    est = LinkEstimator(LinkLimits(smoothing=0.5, window=20))
    now = probes(est, 0, 19, 0.010)
    probes(est, 19, 1, 0.050)  # one slow reply in 20: it is the 100th percentile, not the 95th
    report = est.report(now + 0.2)
    assert report.rtt == pytest.approx(0.030)  # 0.5 * 0.050 + 0.5 * 0.010
    assert report.rtt_p95 == pytest.approx(0.010)
    probes(est, 20, 1, 0.050)  # two in 20: now inside the top 5 %
    assert est.report(now + 0.4).rtt_p95 == pytest.approx(0.050)


def test_a_probe_without_a_reply_in_time_counts_as_lost():
    est = LinkEstimator(LinkLimits(window=10, reply_timeout=1.0))
    now = probes(est, 0, 10, 0.005, lose={3})
    assert est.report(now).loss_pct == pytest.approx(10.0)  # 1 of the 10 settled probes


def test_probes_before_the_first_reply_are_not_counted_as_lost():
    est = LinkEstimator(LinkLimits(reply_timeout=1.0))
    for seq in range(10):  # the bridges are still connecting
        est.sent(seq, seq * 0.2)
    now = probes(est, 10, 10, 0.005)
    assert est.report(now + 1.0).loss_pct == 0.0


def test_a_late_a_repeated_or_a_stale_reply_is_ignored():
    est = LinkEstimator(LinkLimits(reply_timeout=1.0))
    est.sent(0, 0.0)
    est.report(1.5)  # settled as lost
    assert est.received(0, 0.0, 1.6) is None
    est.sent(1, 2.0)
    assert est.received(1, 1.0, 2.1) is None  # same seq, from before a restart of the prober
    assert est.received(1, 2.0, 2.1) == pytest.approx(0.1)
    assert est.received(1, 2.0, 2.2) is None


@pytest.mark.parametrize(
    "rtt,lose,level",
    [
        (0.005, (), OK),
        (0.05, (), DEGRADED),
        (0.2, (), POOR),
        (0.005, (1, 7, 14), DEGRADED),
        (0.005, tuple(range(0, 50, 5)), POOR),
    ],
)
def test_the_level_follows_the_limits(rtt, lose, level):
    est = LinkEstimator(LinkLimits())
    now = probes(est, 0, 50, rtt, lose=lose)
    assert est.measured(now) == level


def test_silence_makes_it_lost():
    est = LinkEstimator(LinkLimits(lost_after=2.0))
    now = probes(est, 0, 10, 0.005)
    assert est.measured(now) == OK
    assert est.measured(now + 2.5) == LOST


def test_worse_at_once_better_one_step_per_recovery_period():
    est = LinkEstimator(LinkLimits(recover_after=10.0))
    now = probes(est, 0, 50, 0.2)
    assert est.report(now).level == POOR
    now = probes(est, 50, 50, 0.005)  # the whole window healthy again, 10 s of probes
    levels = []
    for t in range(0, 25):
        levels.append(est.report(now + t).level)
        probes(est, 100 + 5 * t, 5, 0.005, period=0.2)
    assert levels[0] == POOR  # not straight back
    assert levels[10] == DEGRADED and levels[9] == POOR
    assert levels[20] == OK and levels[19] == DEGRADED
    now = probes(est, 300, 50, 0.2)
    assert est.report(now).level == POOR  # and down again in one step
