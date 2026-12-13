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


def test_a_wildcard_subscriber_is_fed_by_exact_publishers(tmp_path):
    pub = "publishes:\n  - {topic: can/fr/rx, type: a/msg/A}\n"
    assert problems(tmp_path, pub, "subscribes:\n  - {topic: can/*/rx, type: a/msg/A}\n") == ""


def test_an_exact_subscriber_is_fed_by_a_wildcard_publisher(tmp_path):
    pub = "publishes:\n  - {topic: can/*/health, type: a/msg/A}\n"
    sub = "subscribes:\n  - {topic: can/can1/health, type: a/msg/A}\n"
    assert problems(tmp_path, pub, sub) == ""


def test_a_wildcard_does_not_cover_another_segment_count(tmp_path):
    pub = "publishes:\n  - {topic: can/*/health, type: a/msg/A}\n"
    found = problems(tmp_path, pub, "subscribes:\n  - {topic: can/health, type: a/msg/A}\n")
    assert "can/health is subscribed and no contract publishes it" in found


def test_a_type_clash_through_a_pattern_names_both_names(tmp_path):
    pub = "publishes:\n  - {topic: can/*/tx, type: a/msg/A}\n"
    found = problems(tmp_path, pub, "subscribes:\n  - {topic: can/fr/tx, type: a/msg/B}\n")
    assert "can/*/tx and can/fr/tx can be one name" in found
    assert "a/msg/A" in found
    assert "a/msg/B" in found


def test_a_pattern_and_an_exact_name_of_one_type_pass(tmp_path):
    pub = (
        "publishes:\n  - {topic: can/*/tx, type: a/msg/A}\n"
        "  - {topic: can/fr/tx, type: a/msg/A}\n"
    )
    assert problems(tmp_path, pub) == ""


def test_a_note_on_a_topic_a_wildcard_publisher_covers_is_stale(tmp_path):
    pub = "publishes:\n  - {topic: can/*/health, type: a/msg/A}\n"
    sub = "subscribes:\n  - {topic: can/can1/health, type: a/msg/A, source: old}\n"
    assert "can/can1/health has a publisher" in problems(tmp_path, pub, sub)


def test_a_wildcard_subscriber_with_no_matching_publisher_fails(tmp_path):
    pub = "publishes:\n  - {topic: can/fr/rx, type: a/msg/A}\n"
    found = problems(tmp_path, pub, "subscribes:\n  - {topic: bus/*/rx, type: a/msg/A}\n")
    assert "bus/*/rx is subscribed and no contract publishes it" in found
