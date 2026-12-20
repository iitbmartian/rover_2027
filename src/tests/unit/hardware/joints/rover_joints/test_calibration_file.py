"""CalibrationFile: values written into sensors.yaml with its comments and order kept."""

from pathlib import Path

import pytest
import yaml
from rover_joints.calibration.session.calibration_file import CalibrationFile

pytestmark = pytest.mark.unit

SOURCE = Path(__file__).resolve().parents[6] / "configs/joints/mobility/calibration/sensors.yaml"
TEXT = SOURCE.read_text(encoding="utf-8")


def motor(text, wheel, name):
    return yaml.safe_load(text)["wheel_joints"]["ros__parameters"]["sensors"][wheel][name]


def test_only_the_named_motor_changes_and_the_comments_stay(tmp_path):
    path = tmp_path / "sensors.yaml"
    path.write_text(TEXT, encoding="utf-8")
    file = CalibrationFile(path)
    file.write("fl", "steer", {"magnet_zero": 500, "date": "2027-01-02", "status": "verified"})
    file.write("fl", "drive", {"coupling": 5200.5})
    text = path.read_text(encoding="utf-8")
    assert motor(text, "fl", "steer")["magnet_zero"] == 500
    assert motor(text, "fl", "steer")["date"] == "2027-01-02"
    assert motor(text, "fl", "steer")["status"] == "verified"
    assert motor(text, "fl", "drive")["coupling"] == 5200.5
    assert motor(text, "fr", "steer") == motor(TEXT, "fr", "steer")
    assert [x for x in text.splitlines() if x.startswith("#")] == [
        x for x in TEXT.splitlines() if x.startswith("#")
    ]


def test_a_key_the_motor_does_not_have_is_refused(tmp_path):
    path = tmp_path / "sensors.yaml"
    path.write_text(TEXT, encoding="utf-8")
    with pytest.raises(KeyError, match="magnet_zero"):
        CalibrationFile(path).write("fl", "drive", {"magnet_zero": 1})
    assert path.read_text(encoding="utf-8") == TEXT
