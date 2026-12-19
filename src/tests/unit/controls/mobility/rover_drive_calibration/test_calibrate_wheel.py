"""The options of `rover calibrate wheel`: what each step gets, and what is refused before anything
starts."""

import pytest
from rover_configs import ConfigFiles
from rover_drive_calibration.session.calibrate_wheel import CalibrateWheel

pytestmark = pytest.mark.unit

CONFIGS = ["--configs", str(ConfigFiles(share=None).path("mobility/limits.yaml").parents[1])]


def parse(*words):
    return CalibrateWheel.parse([*words, *CONFIGS]).request


def test_a_step_gets_the_run_settings_of_the_file():
    request = parse("br", "drive", "sign", "--dry-run")
    assert (request.wheel, request.motor, request.step) == ("br", "drive", "sign")
    assert request.dry_run and request.runs.duty > 0 and request.harmonics is None


def test_the_harmonics_step_gets_its_own_settings_and_the_duty_of_the_command():
    assert parse("bl", "steer", "harmonics").harmonics.passes >= 1
    assert parse("bl", "steer", "harmonics", "--duty", "0.2").harmonics.duty == 0.2


@pytest.mark.parametrize(
    "words,reason",
    [
        (("fl", "drive", "turns"), "--turns above 0"),
        (("fl", "drive", "turns", "--turns", "-3"), "--turns above 0"),
        (("bl", "steer", "harmonics", "--duty", "-0.2"), "duty -0.2"),
        (("xx", "steer", "zero"), "xx"),
        (("fl", "wing", "zero"), "wing"),
    ],
)
def test_wrong_words_are_refused_with_the_reason(capsys, words, reason):
    with pytest.raises(SystemExit) as end:
        parse(*words)
    assert end.value.code == 2 and reason in capsys.readouterr().err


def test_a_folder_without_the_files_is_refused(tmp_path, capsys):
    with pytest.raises(SystemExit):
        CalibrateWheel.parse(["fl", "steer", "zero", "--configs", str(tmp_path)])
    assert "runs.yaml" in capsys.readouterr().err
