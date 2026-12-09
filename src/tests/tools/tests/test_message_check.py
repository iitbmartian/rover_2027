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


DEFAULTS = 'uint8 mode 1\nfloat64 gain\nstring tag "a # b"  # note\nint32[] steps [1, 2]\n'


@pytest.mark.parametrize(
    "new,word",
    [
        (DEFAULTS.replace("mode 1", "mode 2"), "default of mode was 1, is 2"),
        (DEFAULTS.replace("mode 1", "mode"), "default of mode was 1, is none"),
        (DEFAULTS.replace("gain", "gain 0.5"), "default of gain was none, is 0.5"),
        (DEFAULTS.replace("a # b", "a # c"), "default of tag"),
        (DEFAULTS.replace("[1, 2]", "[1, 3]"), "default of steps"),
    ],
)
def test_a_changed_default_fails(new, word):
    assert word in problems(new, DEFAULTS)


@pytest.mark.parametrize(
    "new",
    [
        DEFAULTS + "uint8 extra 4\n",
        DEFAULTS.replace("# note", "# other"),
        DEFAULTS.replace("mode 1", "mode    1   # first"),
    ],
)
def test_new_fields_with_defaults_and_comments_pass(new):
    assert problems(new, DEFAULTS) == ""


def test_a_changed_string_constant_fails():
    assert "constant C" in problems('string C="a # c"\n', 'string C="a # b"\n')
