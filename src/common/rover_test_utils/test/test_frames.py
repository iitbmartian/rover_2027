import pytest
from rover_test_utils.frames import tree_problems

pytestmark = pytest.mark.unit


def test_a_sound_tree_has_no_problems():
    edges = [("odom", "base_footprint"), ("base_footprint", "base_link"), ("base_link", "lidar")]
    assert tree_problems(edges, root="odom") == []


def test_two_parents_are_reported():
    edges = [("a", "c"), ("b", "c"), ("root", "a"), ("root", "b")]
    assert any("two parents" in p for p in tree_problems(edges, root="root"))


def test_a_loop_is_reported():
    edges = [("a", "b"), ("b", "c"), ("c", "a")]
    assert any("loop" in p for p in tree_problems(edges))


def test_a_disconnected_frame_is_reported():
    edges = [("root", "a"), ("other", "b")]
    assert any("root" in p for p in tree_problems(edges, root="root"))
