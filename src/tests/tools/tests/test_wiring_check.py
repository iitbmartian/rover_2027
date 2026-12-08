import pytest
import wiring_check
from tree import write

pytestmark = pytest.mark.unit


def problems(tmp_path, a, b=""):
    files = {"src/g/a/contract.yaml": a, "src/g/b/contract.yaml": b}
    return "\n".join(wiring_check.problems(write(tmp_path, files)))


PUB = "publishes:\n  - {topic: x, type: a/msg/A}\n"


def test_a_publisher_and_subscriber_that_agree_pass(tmp_path):
    assert problems(tmp_path, PUB, "subscribes:\n  - {topic: x, type: a/msg/A}\n") == ""


def test_two_types_on_one_topic_fail(tmp_path):
    found = problems(tmp_path, PUB, "subscribes:\n  - {topic: x, type: a/msg/B}\n")
    assert "x has several types" in found


def test_a_topic_with_no_publisher_fails(tmp_path):
    found = problems(tmp_path, "subscribes:\n  - {topic: y, type: a/msg/A}\n")
    assert "y is subscribed and no contract publishes it" in found


@pytest.mark.parametrize("note", ["source: operator", "gap: no driver yet"])
def test_a_declared_source_or_gap_passes(tmp_path, note):
    assert problems(tmp_path, f"subscribes:\n  - {{topic: y, type: a/msg/A, {note}}}\n") == ""


def test_a_note_on_a_published_topic_is_stale(tmp_path):
    found = problems(tmp_path, PUB, "subscribes:\n  - {topic: x, type: a/msg/A, gap: old}\n")
    assert "x has a publisher" in found


def test_the_gazebo_bridge_counts_as_a_publisher(tmp_path):
    bridged = "bridged_from_gazebo:\n  - {topic: x, type: a/msg/A}\n"
    assert problems(tmp_path, bridged, "subscribes:\n  - {topic: x, type: a/msg/A}\n") == ""
