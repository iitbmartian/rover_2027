"""The processor time and memory of a launch, from made up processes."""

from types import SimpleNamespace

import pytest
from localisation_testing.usage import Usage, group_members

pytestmark = pytest.mark.unit


class Process:
    def __init__(self, pid):
        self.pid, self.used, self.rss = pid, 0.0, 50_000_000

    def cpu_times(self):
        return SimpleNamespace(user=self.used, system=0.0)

    def memory_info(self):
        return SimpleNamespace(rss=self.rss)


def test_the_processor_time_is_what_was_used_since_the_first_sample():
    a, b = Process(1), Process(2)
    a.used = 5.0
    usage = Usage(0, lambda leader: [a, b])
    usage.sample()
    a.used, b.used = 6.0, 0.5
    usage.sample()
    found = usage.result(wall_seconds=10.0, sim_seconds=5.0)
    assert found["cpu_percent"] == pytest.approx(15.0)
    assert found["cpu_ms_per_s"] == pytest.approx(300.0)
    assert found["memory_mb"] == pytest.approx(100.0)


def test_nothing_measured_is_nothing():
    usage = Usage(0, lambda leader: [])
    usage.sample()
    assert usage.result(1.0, 1.0) is None


def test_the_leader_of_a_group_is_not_a_member():
    assert group_members(999999999) == []
