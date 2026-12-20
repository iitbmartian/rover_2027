"""draw_tube_boxes.py prints the YAML of one box's tube boxes, for the assay_model.yaml."""

import sys
import textwrap
from pathlib import Path

import pytest
import yaml
from rover_bio_control.assay.tube_boxes import TubeBox

TOOLS = Path(__file__).resolve().parents[6] / "src/controls/bio/rover_bio_control/tools"
sys.path.insert(0, str(TOOLS))
from draw_tube_boxes import TubeBoxDrawer  # noqa: E402

pytestmark = pytest.mark.unit

DRAWN = (TubeBox("t1_bradford", 80, 200, 100, 200), TubeBox("t2_dpa", 260, 200, 90, 210))


def test_the_block_reads_back_as_the_drawn_boxes_under_the_box_number():
    text = TubeBoxDrawer.yaml_block(3, DRAWN)
    assert yaml.safe_load(textwrap.dedent(text)) == {
        "box3": {
            "t1_bradford": {"x": 80, "y": 200, "w": 100, "h": 200},
            "t2_dpa": {"x": 260, "y": 200, "w": 90, "h": 210},
        }
    }


def test_the_block_is_indented_to_paste_below_tube_boxes():
    assert TubeBoxDrawer.yaml_block(1, DRAWN).splitlines()[0] == "      box1:"


def test_the_tubes_come_from_the_package_config():
    assert TubeBoxDrawer.configured_tubes() == ["t1_bradford", "t2_dpa", "t3_xtt", "t4_ph"]
