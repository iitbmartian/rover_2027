"""A saved parameter file goes over the primary computer first, and straight to the Pi when that
fails."""

import pytest

from params.keep_route import KeepRoute

pytestmark = pytest.mark.unit


class Route:
    """A way to the rover that answers with a fixed problem, "" when it took the file."""

    def __init__(self, problem=""):
        self.problem, self.calls = problem, []

    def __call__(self, path, before, after):
        self.calls.append((path, before, after))
        return self.problem


def route(first, fallback):
    said = []
    return KeepRoute(first, fallback, said.append), said


def test_a_save_that_went_over_the_primary_needs_no_direct_copy():
    first, fallback = Route(), Route()
    keep, said = route(first, fallback)
    assert keep.store("a.yaml", "old", "new") == ""
    assert first.calls == [("a.yaml", "old", "new")] and fallback.calls == []
    assert said == ["a.yaml went over the NUC"]


def test_a_failed_primary_falls_back_to_the_direct_copy_and_says_why():
    first, fallback = Route("no answer"), Route()
    keep, said = route(first, fallback)
    assert keep.store("a.yaml", "old", "new") == ""
    assert fallback.calls == [("a.yaml", "old", "new")]
    assert said == ["a.yaml not over the NUC (no answer): straight to the Pi"]


def test_when_both_fail_the_direct_copys_problem_is_kept():
    keep, _ = route(Route("no answer"), Route("the Pi refused it"))
    assert keep.store("a.yaml", "old", "new") == "the Pi refused it"


def test_without_a_primary_the_file_goes_straight_to_the_pi():
    fallback = Route()
    keep, said = route(None, fallback)
    assert keep.store("a.yaml", "old", "new") == "" and len(fallback.calls) == 1
    assert said == []
