"""Box addresses: the static IP of each biobox, from configs/bio/biobox.yaml."""

import re
from pathlib import Path

import pytest
from rover_biobox.box_supervisor.box_addresses import BoxAddresses
from rover_biobox.settings import BoardFile

pytestmark = pytest.mark.unit

REPO = Path(__file__).resolve().parents[5]
SETTINGS_H = REPO / "firmware/esp32/biobox/settings.h"
BOARD_YAML = REPO / "configs/bio/biobox.yaml"
FOUR = ["10.0.0.1", "10.0.0.2", "10.0.0.3", "10.0.0.4"]


def defines():
    """{name: int} of the numeric #define lines of settings.h."""
    text = SETTINGS_H.read_text(encoding="utf-8")
    return {m[1]: int(m[2]) for m in re.finditer(r"#define\s+(\w+)\s+(\d+)\b", text)}


def test_each_box_has_its_own_address():
    addresses = BoxAddresses.from_board({"box_addresses": FOUR})
    assert [addresses.address(box) for box in (1, 2, 3, 4)] == FOUR


@pytest.mark.parametrize("box", [0, 5])
def test_a_box_outside_1_to_4_is_refused_by_number(box):
    with pytest.raises(ValueError, match=f"box {box} "):
        BoxAddresses.from_board({"box_addresses": FOUR}).address(box)


def test_an_empty_entry_is_refused_by_number():
    addresses = BoxAddresses.from_board({"box_addresses": [*FOUR[:3], ""]})
    with pytest.raises(ValueError, match="box 4 has no address"):
        addresses.address(4)


def test_a_board_file_without_box_addresses_is_refused():
    with pytest.raises(ValueError, match="box_addresses"):
        BoxAddresses.from_board({"feed_port": 5000})


def test_the_board_file_matches_the_firmware_settings():
    values = defines()
    prefix = ".".join(str(values[f"NET_PREFIX_{i}"]) for i in (1, 2, 3))
    addresses = BoxAddresses.from_board(BoardFile.load(BOARD_YAML).values)
    for box in (1, 2, 3, 4):
        assert addresses.address(box) == f"{prefix}.{values['NET_HOST_BASE'] + box}"


def test_the_number_of_boxes_is_the_length_of_box_addresses():
    six = [f"10.0.0.{n}" for n in range(1, 7)]
    addresses = BoxAddresses.from_board({"box_addresses": six})
    assert addresses.address(6) == "10.0.0.6"
    with pytest.raises(ValueError, match="box 7 is not a biobox: boxes are 1 to 6"):
        addresses.address(7)
