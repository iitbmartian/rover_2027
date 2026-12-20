"""A message of rover_msgs in use only grows against main, and one that nothing uses may go."""

import subprocess

import message_check
import pytest
from message_check import Interface, MessageCheck

pytestmark = pytest.mark.unit

OLD = "uint8 A=1  # first\nstring name\nfloat64 value\n"
SRV = "string action\n---\nbool success\n"


def problems(new, old=OLD, file="msg/M.msg", users=()):
    new_files = {} if new is None else {file: new}
    return "\n".join(MessageCheck({file: old}, new_files, lambda kind: list(users)).problems())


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
    ],
)
def test_other_changes_fail(new, word):
    assert word in problems(new)


def test_a_message_that_nothing_uses_may_be_removed():
    assert problems(None) == ""


def test_a_removed_message_with_a_user_fails_and_names_the_user():
    assert problems(None, users=["src/a/node.py"]) == (
        "msg/M.msg: removed, but still used in src/a/node.py"
    )


@pytest.fixture
def repository(tmp_path):
    """A git repository with code, a nested message and prose that name types."""
    files = {
        "src/a/node.py": "from rover_msgs.msg import Used\n",
        "src/b/own.py": "class Gone:  # a class of its own, not the message\n    pass\n",
        f"{message_check.PACKAGE}/msg/Outer.msg": "Inner[] parts\n",
        "docs/report.md": "rover_msgs/Gone was here\n",
    }
    for name, text in files.items():
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    for words in (["init", "-q"], ["add", "-A"]):
        subprocess.run(["git", *words], cwd=tmp_path, check=True)
    return message_check.Repository(tmp_path)


@pytest.mark.parametrize(
    "kind,users",
    [
        ("Used", ["src/a/node.py"]),
        ("Inner", [f"{message_check.PACKAGE}/msg/Outer.msg"]),
        ("Gone", []),
    ],
)
def test_the_users_of_a_type_are_code_and_other_interfaces(repository, kind, users):
    assert repository.users(kind) == users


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


CONFIG = "message_check:\n  skip_branches: [boards-restructure/]\n"
IN_CI = {"GITHUB_ACTIONS": "true"}  # without origin/main the check fails in CI and passes locally


@pytest.fixture
def root(tmp_path):
    (tmp_path / "tools").mkdir()
    (tmp_path / "tools" / "config.yaml").write_text(CONFIG, encoding="utf-8")
    return tmp_path


@pytest.mark.parametrize(
    "environ",
    [
        {"GITHUB_HEAD_REF": "boards-restructure/3-demo"},
        {"GITHUB_REF_NAME": "boards-restructure/3-demo"},
        # a pull request run names its merge ref in GITHUB_REF_NAME; the head branch decides
        {"GITHUB_HEAD_REF": "boards-restructure/3-x", "GITHUB_REF_NAME": "12/merge"},
    ],
)
def test_a_listed_branch_skips_the_check(root, capsys, environ):
    assert message_check.main(root, {**IN_CI, **environ}) == 0
    assert "skipped on boards-restructure/" in capsys.readouterr().out


@pytest.mark.parametrize(
    "environ",
    [{"GITHUB_REF_NAME": "main"}, {"GITHUB_HEAD_REF": "feature/x", "GITHUB_REF_NAME": "1/merge"}],
)
def test_main_and_other_branches_keep_the_check(root, capsys, environ):
    assert message_check.main(root, {**IN_CI, **environ}) == 1
    assert "skipped" not in capsys.readouterr().out


def test_no_branch_keeps_the_check(root, capsys):
    # tmp_path is no git repository, so there is no current branch either
    assert message_check.main(root, IN_CI) == 1
    assert "skipped" not in capsys.readouterr().out


def test_the_listed_prefixes_are_read_from_the_tool_config(root):
    skipped = message_check.SkippedBranches.read(root)
    assert skipped.matching("boards-restructure/1-x") == "boards-restructure/1-x"
    assert skipped.matching("main") is None
    assert skipped.matching("") is None
