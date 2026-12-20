"""PackageFiles: the driver has its parameter file and its names."""

from pathlib import Path

import pytest
import yaml
from rover_biobox.settings import NODE, PackageFiles
from rover_configs import BoardFile, ConfigFiles

pytestmark = pytest.mark.unit


def test_names_yaml_names_the_driver():
    with open(PackageFiles().names_path(), encoding="utf-8") as file:
        assert NODE in yaml.safe_load(file)


def test_the_driver_reads_its_own_file_below_configs():
    (path,) = PackageFiles().parameters()
    assert path == str(ConfigFiles().path("bio/nodes/biobox_driver.yaml"))


def test_the_names_are_read_from_configs_bio():
    assert PackageFiles().names_path() == str(ConfigFiles().path("bio/names.yaml"))


def test_the_package_keeps_no_config_folder():
    import rover_biobox

    package_root = Path(rover_biobox.__file__).resolve().parents[1]
    assert not (package_root / "config").exists()


def test_the_parameter_file_holds_the_driver():
    (path,) = PackageFiles().parameters()
    with open(path, encoding="utf-8") as file:
        assert NODE in yaml.safe_load(file), path


def test_the_cli_args_carry_the_file_and_every_name():
    args = PackageFiles().cli_args()
    assert args[:3] == ["--ros-args", "--params-file", PackageFiles().parameters()[0]]
    assert [a for a in args if a != "-r"][3:] == [
        f"{placeholder}:={name}" for placeholder, name in PackageFiles().remappings()
    ]


def test_a_missing_value_is_reported_with_its_file():
    assert PackageFiles.source() == "configs/bio/nodes/biobox_driver.yaml"


def test_the_read_timeout_outlasts_two_frame_periods_and_a_slow_frame():
    values = yaml.safe_load(Path(PackageFiles().parameters()[0]).read_text())
    timeout = values[NODE]["ros__parameters"]["read_timeout"]
    # two periods, and 2 s for a large frame to cross a weak link
    assert timeout >= 2 * BoardFile.load().require("feed_period") + 2.0
