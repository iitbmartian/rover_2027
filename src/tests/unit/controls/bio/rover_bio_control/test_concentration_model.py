"""NoModel: NaN for every tube until a tube has a trained model."""

import math

import numpy as np
import pytest
from rover_bio_control.assay.concentration_model import ConcentrationModel, NoModel

pytestmark = pytest.mark.unit


def test_every_tube_gets_nan_in_the_order_of_the_crops():
    crops = {"t2": np.zeros((4, 4, 3), np.uint8), "t1": np.zeros((4, 4, 3), np.uint8)}
    values = NoModel().predict(crops)
    assert list(values) == ["t2", "t1"]
    assert all(math.isnan(v) for v in values.values())


def test_no_tubes_give_no_values():
    assert NoModel().predict({}) == {}


def test_the_interface_cannot_be_used_on_its_own():
    with pytest.raises(TypeError):
        ConcentrationModel()
