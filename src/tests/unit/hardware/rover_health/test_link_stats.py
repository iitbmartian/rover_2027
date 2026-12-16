"""The link statistics: packet rate, loss from sequence gaps, restarts and age."""

import math

import pytest
from rover_health.power_box.link_stats import LinkSettings, LinkStats

pytestmark = pytest.mark.unit


def stats(window=10, rate_window=5.0):
    return LinkStats(LinkSettings(window=window, rate_window=rate_window))


def feed(link, sequences, start=0.0, step=1.0):
    for index, sequence in enumerate(sequences):
        link.take(sequence, start + index * step)


def test_before_any_packet_there_is_no_loss_no_rate_and_an_infinite_age():
    link = stats()
    assert link.loss == 0.0
    assert link.rate(3.0) == 0.0
    assert math.isinf(link.age(3.0))
    assert link.restarts == 0


def test_the_first_packet_is_no_loss_whatever_its_sequence_is():
    link = stats()
    link.take(500, 1.0)
    assert link.loss == 0.0


def test_a_steady_stream_has_no_loss_and_a_rate_of_one_hertz():
    link = stats()
    feed(link, [1, 2, 3, 4, 5])
    assert link.loss == 0.0
    assert link.rate(4.0) == pytest.approx(1.0)


def test_a_gap_in_the_sequence_counts_the_lost_packets():
    link = stats()
    feed(link, [1, 2, 5])
    assert link.loss == pytest.approx(2 / 5)


def test_a_duplicate_is_ignored():
    link = stats()
    feed(link, [1, 2, 2], step=0.5)
    assert link.loss == 0.0
    assert link.rate(1.0) == pytest.approx(2 / 5.0)


def test_a_lower_sequence_means_the_esp32_restarted_and_clears_the_loss():
    link = stats()
    feed(link, [10, 12, 13])
    assert link.loss == pytest.approx(1 / 4)
    link.take(0, 5.0)
    assert link.restarts == 1
    assert link.loss == 0.0
    link.take(1, 6.0)
    assert link.loss == 0.0


def test_a_restart_to_a_sequence_above_zero_is_still_a_restart():
    link = stats()
    feed(link, [100, 101])
    link.take(2, 5.0)
    assert link.restarts == 1


def test_loss_is_judged_over_the_latest_packets_only():
    link = stats(window=4)
    feed(link, [1, 3, 4, 5, 6, 7])
    assert link.loss == 0.0


def test_a_long_silence_costs_at_most_one_window_of_loss():
    link = stats(window=10)
    feed(link, [1, 1001])
    assert link.loss == pytest.approx(0.9)


def test_the_rate_forgets_packets_older_than_the_rate_window():
    link = stats(rate_window=5.0)
    feed(link, [1, 2, 3, 4, 5])
    assert link.rate(10.0) == 0.0
    assert link.rate(7.0) == pytest.approx(2 / 5.0)


def test_the_age_is_the_time_since_the_last_packet():
    link = stats()
    link.take(1, 10.0)
    assert link.age(12.5) == 2.5


def test_a_clock_that_steps_back_gives_an_age_of_zero_not_a_negative_one():
    link = stats()
    link.take(1, 10.0)
    assert link.age(9.0) == 0.0


@pytest.mark.parametrize("window, rate_window", [(0, 5.0), (-1, 5.0), (10, 0.0), (10, math.nan)])
def test_settings_that_are_not_above_zero_are_refused(window, rate_window):
    with pytest.raises(ValueError, match="above zero"):
        LinkSettings(window=window, rate_window=rate_window)
