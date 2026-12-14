"""Layout, clicks, drawing and the age of frames."""

import math

import numpy as np
import pytest
from rover_cameras.tile.compose import Composer
from rover_cameras.tile.latest_frames import LatestFrames
from rover_cameras.tile.layout import Layout, TileSizes

pytestmark = pytest.mark.unit

SIZES = TileSizes(100, 80, 200, 160, 20)


@pytest.mark.parametrize(
    "count,shape", [(1, (1, 1)), (2, (2, 1)), (3, (2, 2)), (4, (2, 2)), (5, (3, 2)), (9, (3, 3))]
)
def test_grid_shape(count, shape):
    assert Layout(count, SIZES).grid_shape() == shape


def test_no_camera_is_refused():
    with pytest.raises(ValueError):
        Layout(0, SIZES)


def centre(layout, mode, index):
    box = next(b for b in layout.boxes(mode) if b.index == index)
    width, height = layout.canvas_size(mode)
    return (box.x + box.width / 2) / width, (box.y + box.height / 2) / height


@pytest.mark.parametrize("count", [1, 2, 6])
def test_every_camera_can_be_picked_from_the_grid_and_left_again(count):
    layout = Layout(count, SIZES)
    for index in range(count):
        mode = layout.click(0, *centre(layout, 0, index))
        assert mode == index + 1
        assert layout.click(mode, *centre(layout, mode, index)) == 0


@pytest.mark.parametrize("count", [2, 6])
def test_a_thumbnail_click_switches_camera(count):
    layout = Layout(count, SIZES)
    for index in range(1, count):
        assert layout.click(1, *centre(layout, 1, index)) == index + 1


def test_one_camera_shown_large_has_no_empty_sidebar():
    # the old code widened the canvas by a thumbnail column that was never drawn
    layout = Layout(1, SIZES)
    assert layout.canvas_size(1) == (200, 160)
    assert layout.click(1, 0.9, 0.5) == 0


def test_padding_and_outside_are_misses():
    layout = Layout(3, SIZES)
    assert layout.click(0, 0.75, 0.75) is None  # the empty fourth tile
    for x, y in [(-0.1, 0.5), (1.0, 0.5), (0.5, 2.0), (math.nan, 0.5), (0.5, math.inf)]:
        assert layout.click(0, x, y) is None


def test_the_picture_has_the_canvas_size_and_each_camera_in_its_box():
    layout = Layout(3, SIZES)
    frames = [np.full((40, 60, 3), 200, np.uint8), None, np.full((40, 60, 3), 90, np.uint8)]
    for mode in range(4):
        picture = Composer(layout, ["a", "b", "c"]).draw(frames, mode)
        width, height = layout.canvas_size(mode)
        assert picture.shape == (height, width, 3)
        for box in layout.boxes(mode):
            middle = picture[box.y + box.height // 4, box.x + box.width // 2 + 10]
            expected = {0: 200, 1: 0, 2: 90}[box.index]
            assert abs(int(middle[0]) - expected) <= 1, (mode, box.index)


def test_a_missing_camera_says_no_signal():
    picture = Composer(Layout(1, SIZES), ["a"]).draw([None], 0)
    assert picture.max() == 255  # text on black


def test_an_old_frame_is_gone_and_the_others_stay():
    frames = LatestFrames(2, stale_after=1.0)
    assert frames.current(0.0) == [None, None]
    frames.put(0, b"a", 0.0)
    frames.put(1, b"b", 2.0)
    assert frames.current(2.5) == [None, b"b"]
