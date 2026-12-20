"""TubeBoxes: one box per tube on the frame size they were drawn on, checked, then cut out.

Characterises ABex rois.py: a resolution change, a box outside the frame, an empty box and a
missing tube are refused with a message that says how to fix them.
"""

import numpy as np
import pytest
from rover_bio_control.assay.tube_boxes import TubeBox, TubeBoxError, TubeBoxes

pytestmark = pytest.mark.unit

TUBES = ["t1", "t2"]
VALUES = {
    "t1.x": 10, "t1.y": 20, "t1.w": 30, "t1.h": 40,
    "t2.x": 100, "t2.y": 20, "t2.w": 30, "t2.h": 40,
}  # fmt: skip


def boxes(**changed):
    return TubeBoxes.from_parameters(TUBES, 320, 240, {**VALUES, **changed})


def frame(width=320, height=240):
    return np.zeros((height, width, 3), np.uint8)


def test_the_boxes_are_read_in_the_order_of_the_tubes():
    assert boxes().boxes == (TubeBox("t1", 10, 20, 30, 40), TubeBox("t2", 100, 20, 30, 40))


def test_a_frame_of_the_drawn_size_passes():
    boxes().validate(frame())


def test_a_frame_of_another_size_names_both_sizes():
    with pytest.raises(TubeBoxError, match="Frame is 640x480 but tube boxes were drawn on 320x240"):
        boxes().validate(frame(640, 480))


def test_a_box_outside_the_frame_is_refused():
    with pytest.raises(TubeBoxError, match="t2 .* lies outside the 320x240 frame"):
        boxes(**{"t2.x": 300})


@pytest.mark.parametrize("side", ["t1.x", "t1.y"])
def test_a_box_at_a_negative_position_is_refused(side):
    with pytest.raises(TubeBoxError, match="outside"):
        boxes(**{side: -1})


@pytest.mark.parametrize("side", ["t1.w", "t1.h"])
def test_an_empty_box_is_refused(side):
    with pytest.raises(TubeBoxError, match="t1 is empty"):
        boxes(**{side: 0})


def test_a_missing_tube_is_named():
    values = {k: v for k, v in VALUES.items() if not k.startswith("t2")}
    with pytest.raises(TubeBoxError, match=r"missing for \['t2'\]"):
        TubeBoxes.from_parameters(TUBES, 320, 240, values)


def test_the_crop_of_each_tube_is_its_box():
    image = frame()
    image[20:60, 10:40] = 200
    crops = boxes().crop(image)
    assert list(crops) == TUBES
    assert crops["t1"].shape == (40, 30, 3)
    assert (crops["t1"] == 200).all()
    assert (crops["t2"] == 0).all()
