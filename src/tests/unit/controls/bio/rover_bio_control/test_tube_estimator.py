"""TubeEstimator: one JPEG of a box gives one value per tube, or an error that says why."""

import math

import cv2
import numpy as np
import pytest
from rover_bio_control.assay.concentration_model import NoModel
from rover_bio_control.assay.tube_boxes import TubeBoxError, TubeBoxes
from rover_bio_control.assay.tube_estimator import EstimateError, TubeEstimator

pytestmark = pytest.mark.unit

TUBES = ["t1", "t2"]
VALUES = {"t1.x": 0, "t1.y": 0, "t1.w": 8, "t1.h": 8, "t2.x": 10, "t2.y": 0, "t2.w": 8, "t2.h": 8}


def jpeg(width=32, height=24):
    ok, data = cv2.imencode(".jpg", np.zeros((height, width, 3), np.uint8))
    assert ok
    return data.tobytes()


class Recorder(NoModel):
    """NoModel that keeps the crops it was given."""

    def __init__(self):
        self.crops = None

    def predict(self, crops):
        self.crops = crops
        return super().predict(crops)


@pytest.fixture
def model():
    return Recorder()


@pytest.fixture
def estimator(model):
    boxes = TubeBoxes.from_parameters(TUBES, 32, 24, VALUES)
    return TubeEstimator({2: boxes}, model)


def test_a_good_frame_gives_one_value_per_tube_from_that_boxs_crops(estimator, model):
    values = estimator.estimate(2, jpeg())
    assert list(values) == TUBES and all(math.isnan(v) for v in values.values())
    assert model.crops["t1"].shape == (8, 8, 3)


def test_a_frame_that_is_not_a_jpeg_is_refused(estimator):
    with pytest.raises(EstimateError, match="not a readable JPEG"):
        estimator.estimate(2, b"not a picture")


def test_an_empty_frame_is_refused(estimator):
    with pytest.raises(EstimateError, match="not a readable JPEG"):
        estimator.estimate(2, b"")


def test_a_frame_of_the_wrong_size_is_refused(estimator):
    with pytest.raises(TubeBoxError, match="Frame is 64x48"):
        estimator.estimate(2, jpeg(64, 48))


def test_a_box_without_tube_boxes_is_refused(estimator):
    with pytest.raises(EstimateError, match="box 3 has no tube boxes, only 2"):
        estimator.estimate(3, jpeg())
