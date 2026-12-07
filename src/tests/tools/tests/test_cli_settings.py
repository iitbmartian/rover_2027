"""cli/config.yaml and the frozen Settings read from it."""

import dataclasses
from pathlib import Path

import pytest
import yaml
from rover_cli.settings import Settings, SettingsError

pytestmark = pytest.mark.unit

CONFIG = Path(__file__).resolve().parents[4] / "cli" / "config.yaml"


def changed(tmp_path, change):
    data = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    change(data)
    path = tmp_path / "config.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    return path


def test_the_repository_config_loads_and_is_frozen():
    settings = Settings.load(CONFIG)
    assert settings.ros.distro == "jazzy"
    assert settings.ros.setup_script == "/opt/ros/jazzy/setup.bash"
    assert "wiring_check" in settings.check.rules
    with pytest.raises(dataclasses.FrozenInstanceError):
        settings.ros.distro = "humble"
    with pytest.raises(TypeError):
        settings.launch.targets["sim"] = ()


@pytest.mark.parametrize("section,key", [("ros", "distro"), ("setup", "apt"), ("bag", "folder")])
def test_a_missing_value_is_named(tmp_path, section, key):
    path = changed(tmp_path, lambda data: data[section].pop(key))
    with pytest.raises(SettingsError, match=f"{section}.{key} is missing"):
        Settings.load(path)


def test_an_empty_value_counts_as_missing(tmp_path):
    path = changed(tmp_path, lambda data: data["can"].update(package=None))
    with pytest.raises(SettingsError, match="can.package is missing"):
        Settings.load(path)


def test_a_value_of_the_wrong_kind_is_refused(tmp_path):
    path = changed(tmp_path, lambda data: data["setup"].update(apt="git-lfs"))
    with pytest.raises(SettingsError, match="setup.apt must be a list"):
        Settings.load(path)


def test_a_missing_file_is_a_clear_error(tmp_path):
    with pytest.raises(SettingsError, match="config.yaml"):
        Settings.load(tmp_path / "config.yaml")
