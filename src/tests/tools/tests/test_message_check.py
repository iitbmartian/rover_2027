"""rover_msgs may only grow against main."""

import pytest
from message_check import Interface, MessageCheck

pytestmark = pytest.mark.unit

OLD = "uint8 A=1  # first\nstring name\nfloat64 value\n"
SRV = "string action\n---\nbool success\n"


def problems(new, old=OLD, file="msg/M.msg"):
    new_files = {} if new is None else {file: new}
    return "\n".join(MessageCheck({file: old}, new_files).problems())


@pytest.mark.parametrize(
    "new",
    [OLD, OLD + "bool extra\nuint8 B=2\n", "bool extra\n" + OLD, OLD.replace("# first", "# other")],
)
def test_additions_and_comments_pass(new):
    assert problems(new) == ""


@pytest.mark.parametrize(
    "new,word",
    [
        (OLD.replace("float64 value\n", ""), "value is gone"),
        (OLD.replace("string name", "string title"), "name is gone"),
        (OLD.replace("float64", "float32"), "was float64"),
        (OLD.replace("A=1", "A=2"), "constant A"),
        (OLD.replace("uint8 A=1  # first\n", ""), "constant A is gone"),
        ("uint8 A=1\nfloat64 value\nstring name\n", "order"),
        (None, "removed"),
    ],
)
def test_other_changes_fail(new, word):
    assert word in problems(new)


def test_the_parts_of_a_service_are_compared_apart():
    moved = "---\nstring action\nbool success\n"
    assert "action is gone" in problems(moved, SRV, "srv/S.srv")
    assert problems(SRV, SRV, "srv/S.srv") == ""


def test_a_constant_string_keeps_its_hash():
    assert Interface.parse('string C="a # b"\n').parts[0].constants["C"] == ("string", '"a # b"')
