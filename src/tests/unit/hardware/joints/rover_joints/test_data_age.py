"""A board's data counts while a stamp near the clock arrived recently."""

import pytest
from rover_joints.common.data_age import DataAge

pytestmark = pytest.mark.unit


def test_a_key_is_stale_until_a_sample_is_accepted():
    age = DataAge(max_offset=0.5, timeout=0.15)
    assert age.stale("fl", 1.0) and not age.has_heard("fl")
    age.heard("fl")
    assert age.has_heard("fl") and age.stale("fl", 1.0)
    age.accepted("fl", 1.0)
    assert not age.stale("fl", 1.15)
    assert age.stale("fl", 1.16)
    assert age.stale("fl", 0.9)  # the clock jumped back


def test_a_stamp_far_from_the_clock_is_not_accepted_in_either_direction():
    age = DataAge(max_offset=0.5, timeout=0.15)
    assert age.accepts(10.4, 10.0) and age.accepts(9.6, 10.0)
    assert not age.accepts(9.4, 10.0) and not age.accepts(10.6, 10.0)


def test_each_key_keeps_its_own_age():
    age = DataAge(0.5, 0.15)
    age.accepted("fl", 1.0)
    assert not age.stale("fl", 1.1) and age.stale("fr", 1.1)
