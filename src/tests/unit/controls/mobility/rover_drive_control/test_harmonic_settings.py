"""HarmonicSettings: the defaults of configs/mobility/harmonics.yaml, what a wheel has different,
and what is refused before a motor moves."""

import pytest
import yaml
from rover_configs import ConfigFiles
from rover_drive_control.calibration.calibrate_wheel import parse
from rover_drive_control.calibration.harmonic_settings import HarmonicSettings
from rover_node_kit.values.wheels import WHEELS

pytestmark = pytest.mark.unit

DEFAULTS = {"duty": 0.4, "passes": 3, "pass_seconds": 30.0}


@pytest.fixture
def written(tmp_path):
    def write(tree):
        path = tmp_path / "harmonics.yaml"
        path.write_text(yaml.safe_dump(tree))
        return path

    return write


@pytest.mark.parametrize("wheel", WHEELS)
def test_the_file_of_the_rover_serves_every_wheel_within_the_limits_of_wheel_boards(wheel):
    found = HarmonicSettings.read(ConfigFiles().path("mobility/harmonics.yaml"), wheel)
    real = yaml.safe_load(ConfigFiles().path("mobility/targets/real_drive.yaml").read_text())
    run = real["wheel_boards"]["ros__parameters"]["run"]
    assert found.duty <= run["max_duty"] and found.pass_seconds <= run["max_duration"]


def test_a_wheel_changes_only_what_it_names_and_only_for_itself(written):
    path = written({"defaults": DEFAULTS, "wheels": {"br": {"duty": 0.3, "passes": 2}, "fl": None}})
    br, fl = (HarmonicSettings.read(path, wheel) for wheel in ("br", "fl"))
    assert br == HarmonicSettings(duty=0.3, passes=2, pass_seconds=30.0)
    assert br.ways == (0.3, -0.3, 0.3, -0.3)
    assert fl == HarmonicSettings.read(path, "fr") == HarmonicSettings(**DEFAULTS)


def test_the_duty_of_the_command_wins(written):
    path = written({"defaults": DEFAULTS, "wheels": {"br": {"duty": 0.3}}})
    assert HarmonicSettings.read(path, "br", 0.2).duty == 0.2


@pytest.mark.parametrize(
    "tree,word",
    [
        ({"defaults": {**DEFAULTS, "duty": 0}, "wheels": {}}, "duty"),
        ({"defaults": {**DEFAULTS, "duty": 1.5}, "wheels": {}}, "duty"),
        ({"defaults": {**DEFAULTS, "duty": "fast"}, "wheels": {}}, "duty"),
        ({"defaults": {**DEFAULTS, "passes": 1.5}, "wheels": {}}, "passes"),
        ({"defaults": {**DEFAULTS, "pass_seconds": float("nan")}, "wheels": {}}, "pass_seconds"),
        ({"defaults": {"duty": 0.4}, "wheels": {}}, "pass_seconds, passes"),
        ({"defaults": DEFAULTS, "wheels": {"fl": {"dutty": 0.1}}}, "dutty"),
        ({"defaults": DEFAULTS, "wheels": {"front": {}}}, "front"),
        ({"defaults": DEFAULTS}, "wheels"),
    ],
)
def test_a_wrong_file_is_refused_with_its_name(written, tree, word):
    path = written(tree)
    with pytest.raises(ValueError, match=word) as refused:
        HarmonicSettings.read(path, "fl")
    assert str(path) in str(refused.value)


def test_the_command_reads_the_file_of_its_wheel_and_refuses_a_bad_duty(written, capsys):
    path = str(written({"defaults": DEFAULTS, "wheels": {"bl": {"passes": 4}}}))
    words = ["bl", "steer", "harmonics", "--file", "x", "--settings", path]
    assert parse(words).harmonics == HarmonicSettings(duty=0.4, passes=4, pass_seconds=30.0)
    with pytest.raises(SystemExit):
        parse([*words, "--duty", "-0.2"])
    assert "duty -0.2" in capsys.readouterr().err
    assert parse(["bl", "steer", "zero", "--file", "x"]).harmonics is None
