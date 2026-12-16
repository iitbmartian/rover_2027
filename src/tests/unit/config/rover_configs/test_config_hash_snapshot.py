"""The four wheel config_hash values and the firmware header text of each wheel board, compared
with the committed snapshots in support/snapshots: a change here needs a reflash."""

import shutil
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[5]
CONFIGS = REPO / "configs"
SNAPSHOT = REPO / "src" / "tests" / "support" / "snapshots"
sys.path.insert(0, str(REPO / "src" / "config" / "rover_configs"))

from rover_configs.wheel_boards.config_loader import ConfigError, ConfigLoader  # noqa: E402
from rover_configs.wheel_boards.header_writer import HeaderWriter  # noqa: E402
from rover_configs.wheel_boards.parameter_composer import config_hash  # noqa: E402

pytestmark = pytest.mark.unit

WHEELS = ("fr", "fl", "br", "bl")
SHARES = {"rover_description": REPO / "src" / "description" / "rover_description"}
# every value the shipped files still leave to be confirmed, filled the same way for each wheel
FILLED = {
    "chip: to_be_confirmed": "chip: stm32f401",
    "crystal_hz: to_be_confirmed": "crystal_hz: 8000000",
    "steer_zero: to_be_confirmed": "steer_zero: 0.01",
    "offset: to_be_confirmed": "offset: 2048.0",
    "scale: to_be_confirmed": "scale: 0.005",
    "drive_counts_per_motor_rev: to_be_confirmed": "drive_counts_per_motor_rev: 1024",
    "to_be_confirmed": "false",
}


def loader(folder):
    return ConfigLoader(folder, share_of=lambda name: SHARES[name])


@pytest.fixture(scope="module")
def filled(tmp_path_factory):
    folder = tmp_path_factory.mktemp("filled") / "configs"
    for part in ("can", "boards"):
        shutil.copytree(CONFIGS / part, folder / part)
    for old, new in FILLED.items():
        for path in folder.rglob("*.yaml"):
            path.write_text(path.read_text().replace(old, new), newline="\n")
    return loader(folder).load()


def test_the_four_config_hashes_are_unchanged():
    config = loader(CONFIGS).load()
    expected = yaml.safe_load((SNAPSHOT / "config_hash.yaml").read_text())
    assert {w: config_hash(config, w) for w in WHEELS} == expected
    assert expected == {"fr": 46956, "fl": 39859, "br": 21622, "bl": 39415}


@pytest.mark.parametrize("wheel", WHEELS)
def test_the_header_of_a_confirmed_board_is_unchanged(filled, wheel):
    expected = (SNAPSHOT / "firmware" / f"header_{wheel}.txt").read_text(encoding="utf-8")
    assert HeaderWriter(filled).text(wheel).replace("\r\n", "\n") == expected


def test_the_shipped_files_refuse_a_header_naming_what_is_left_to_confirm():
    config = loader(CONFIGS).load()
    lines = []
    for wheel in WHEELS:
        with pytest.raises(ConfigError) as error:
            HeaderWriter(config).text(wheel)
        lines.append(str(error.value))
    expected = (SNAPSHOT / "firmware" / "unconfirmed.txt").read_text(encoding="utf-8")
    assert "\n".join(lines) + "\n" == expected.replace("\r\n", "\n")
