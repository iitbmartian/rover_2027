"""CnnInput: a tube crop becomes the 1x3x64x64 RGB blob in 0..1 that the network reads."""

import numpy as np
import pytest
from rover_bio_control.assay.cnn.cnn_input import CnnInput

pytestmark = pytest.mark.unit

SIZE = 64  # px, cnn_input_size of configs/bio/nodes/assay_model.yaml


def test_a_crop_becomes_one_rgb_image_of_the_network_size():
    blob = CnnInput(SIZE).prepare(np.zeros((40, 30, 3), np.uint8))
    assert blob.shape == (1, 3, 64, 64)
    assert blob.dtype == np.float32


def test_values_are_scaled_to_0_1_and_blue_green_red_becomes_red_green_blue():
    crop = np.zeros((64, 64, 3), np.uint8)
    crop[..., 0] = 255  # blue in OpenCV order
    crop[..., 2] = 51  # red
    blob = CnnInput(SIZE).prepare(crop)
    assert blob[0, 0] == pytest.approx(np.full((64, 64), 0.2))
    assert blob[0, 1] == pytest.approx(np.zeros((64, 64)))
    assert blob[0, 2] == pytest.approx(np.ones((64, 64)))


def test_a_grey_crop_fills_all_three_channels():
    blob = CnnInput(SIZE).prepare(np.full((20, 20), 102, np.uint8))
    assert blob.shape == (1, 3, 64, 64)
    assert blob == pytest.approx(np.full((1, 3, 64, 64), 0.4))


def test_a_crop_that_is_not_square_is_stretched_to_the_square():
    crop = np.zeros((10, 200, 3), np.uint8)
    crop[:, 100:] = 255
    blob = CnnInput(SIZE).prepare(crop)
    assert blob.shape == (1, 3, 64, 64)
    assert blob[0, 0, :, 0] == pytest.approx(np.zeros(64))
    assert blob[0, 0, :, -1] == pytest.approx(np.ones(64))


def test_another_size_is_kept():
    assert CnnInput(size=32).prepare(np.zeros((5, 5, 3), np.uint8)).shape == (1, 3, 32, 32)


def test_the_size_has_no_default():
    with pytest.raises(TypeError):
        CnnInput()
