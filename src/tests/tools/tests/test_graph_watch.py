import graph_watch
import pytest

pytestmark = pytest.mark.unit


def end(node, kind="a/msg/A", reliability="reliable", durability="volatile"):
    return (node, kind, reliability, durability)


def test_matching_ends_have_no_problem():
    assert graph_watch.incompatible("/x", [end("a")], [end("b", reliability="best_effort")]) == []


@pytest.mark.parametrize(
    "publisher,subscriber,word",
    [
        (end("a", reliability="best_effort"), end("b"), "reliability"),
        (end("a"), end("b", durability="transient_local"), "durability"),
        (end("a"), end("b", kind="a/msg/B"), "type"),
    ],
)
def test_ends_that_cannot_talk_are_named(publisher, subscriber, word):
    found = graph_watch.incompatible("/x", [publisher], [subscriber])
    assert word in found[0] and "a -> b" in found[0]
