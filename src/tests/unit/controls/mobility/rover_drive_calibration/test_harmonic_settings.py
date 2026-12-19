"""HarmonicSettings: the harmonics block of configs/mobility/calibration/runs.yaml, what a wheel has
different, and what is refused before a motor moves."""

import pytest
import yaml
from rover_configs import ConfigFiles
from rover_drive_calibration.runs.harmonic_settings import HarmonicSettings
from rover_node_kit.values.wheels import WHEELS

pytestmark = pytest.mark.unit

DEFAULTS = {"duty": 0.4, "passes": 3, "pass_seconds": 30.0}


@pytest.fixture
def written(tmp_path):
    def write(tree):
        path = tmp_path / "runs.yaml"
        path.write_text(yaml.safe_dump({"harmonics": tree}))
        return path

    return write


@pytest.mark.parametrize("wheel", WHEELS)
def test_the_file_of_the_rover_serves_every_wheel_within_the_limits_of_the_bench(wheel):
    found = HarmonicSettings.read(ConfigFiles().path("mobility/calibration/runs.yaml"), wheel)
    bench = yaml.safe_load(ConfigFiles(share=None).path("bench/boards.yaml").read_text())
    assert found.duty <= bench["classes"]["wheel"]["boxes"]["motor1"]["max"]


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
