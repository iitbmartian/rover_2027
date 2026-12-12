"""ConfigFiles finds a drive file in the installed share or in the checkout, and refuses a path that
leaves configs/."""

import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs import ConfigFiles  # noqa: E402

pytestmark = pytest.mark.unit


def make_root(base, name, *files):
    root = base / name
    for relative in files:
        (root / relative).parent.mkdir(parents=True, exist_ok=True)
        (root / relative).write_text("x: 1\n")
    return root


def test_finds_a_file_in_the_installed_share(tmp_path):
    share = make_root(tmp_path, "share", "mobility/limits.yaml")
    assert ConfigFiles(share=share).path("mobility/limits.yaml") == share / "mobility/limits.yaml"


def test_finds_a_file_in_the_checkout_when_the_share_lacks_it(tmp_path):
    share = make_root(tmp_path, "share", "can/buses.yaml")
    checkout = make_root(tmp_path, "configs", "mobility/limits.yaml")
    found = ConfigFiles(share=share, checkout=checkout).path("mobility/limits.yaml")
    assert found == checkout / "mobility/limits.yaml"


def test_the_share_wins_over_the_checkout(tmp_path):
    share = make_root(tmp_path, "share", "mobility/limits.yaml")
    checkout = make_root(tmp_path, "configs", "mobility/limits.yaml")
    found = ConfigFiles(share=share, checkout=checkout).path("mobility/limits.yaml")
    assert found == share / "mobility/limits.yaml"


def test_reads_the_checkout_without_a_share(tmp_path):
    checkout = make_root(tmp_path, "configs", "mobility/names.yaml")
    assert ConfigFiles(share=None, checkout=checkout).path("mobility/names.yaml").is_file()


def test_a_missing_file_error_names_the_path_and_the_file(tmp_path):
    files = ConfigFiles(share=tmp_path / "share", checkout=tmp_path / "configs")
    with pytest.raises(FileNotFoundError) as error:
        files.path("mobility/limits.yaml")
    message = str(error.value)
    assert "mobility/limits.yaml" in message
    assert str(tmp_path / "configs") in message


@pytest.mark.parametrize("relative", ["../src/x.yaml", "mobility/../../x.yaml", "/etc/passwd"])
def test_a_path_that_leaves_configs_is_refused(tmp_path, relative):
    files = ConfigFiles(share=None, checkout=make_root(tmp_path, "configs", "mobility/a.yaml"))
    with pytest.raises(ValueError, match="configs"):
        files.path(relative)


def test_the_checkout_default_is_the_repository_configs_folder():
    assert ConfigFiles(share=None).path("mobility/README.md") == REPO / "configs/mobility/README.md"


def test_a_value_used_twice_is_written_twice_not_as_an_alias(tmp_path):
    """The ROS parameter parser refuses an alias: "Will not support aliasing"."""
    from rover_configs import LaunchFiles

    both = [0.1, 0.2]
    path = Path(
        LaunchFiles.temporary("alias_test", {"node": {"ros__parameters": {"a": both, "b": both}}})
    )
    text = path.read_text()
    assert "&" not in text and "*" not in text
    assert yaml.safe_load(text)["node"]["ros__parameters"] == {"a": both, "b": both}
