"""CnnModel: one ONNX network per tube, NaN where a tube has no weights or a wrong output."""

import math
from pathlib import Path

import cv2
import numpy as np
import pytest
from rover_bio_control.assay.cnn.cnn_input import CnnInput
from rover_bio_control.assay.cnn.cnn_model import CnnModel

pytestmark = pytest.mark.unit

FIXTURES = Path(__file__).parent / "fixtures"
SIZE = 64  # px, cnn_input_size of configs/bio/nodes/assay_model.yaml
CROP = np.full((80, 40, 3), 120, np.uint8)


def test_a_tube_without_weights_gives_nan():
    model = CnnModel.from_settings(["t1"], {"t1": ""}, FIXTURES, SIZE)
    assert math.isnan(model.predict({"t1": CROP})["t1"])


def test_a_tube_with_weights_gives_a_finite_float():
    model = CnnModel.from_settings(
        ["t1", "t2"], {"t1": "random_cnn.onnx", "t2": ""}, FIXTURES, SIZE
    )
    values = model.predict({"t1": CROP, "t2": CROP})
    assert list(values) == ["t1", "t2"]
    assert isinstance(values["t1"], float) and math.isfinite(values["t1"])
    assert math.isnan(values["t2"])


def test_an_absolute_weights_path_is_used_as_it_is(tmp_path):
    path = str(FIXTURES / "random_cnn.onnx")
    model = CnnModel.from_settings(["t1"], {"t1": path}, tmp_path, SIZE)
    assert math.isfinite(model.predict({"t1": CROP})["t1"])


def test_an_output_that_is_not_one_value_is_logged_and_gives_nan():
    said = []
    model = CnnModel.from_settings(["t1"], {"t1": "two_outputs.onnx"}, FIXTURES, SIZE, said.append)
    assert math.isnan(model.predict({"t1": CROP})["t1"])
    assert said == ["t1: the model gave 2 values instead of 1, so NaN"]


def test_a_weights_file_that_is_missing_stops_the_start_and_names_it(tmp_path):
    with pytest.raises(FileNotFoundError, match="nothing.onnx"):
        CnnModel.from_settings(["t1"], {"t1": "nothing.onnx"}, tmp_path, SIZE)


def test_a_tube_missing_from_the_weights_stops_the_start():
    with pytest.raises(KeyError, match="t2"):
        CnnModel.from_settings(["t1", "t2"], {"t1": ""}, FIXTURES, SIZE)


class FakeNet:
    """Records each blob and answers one value, or raises like a net that does not fit."""

    def __init__(self, fails=False):
        self.fails, self.blobs = fails, []

    def setInput(self, blob):  # the cv2.dnn.Net method name
        self.blobs.append(blob)

    def forward(self):
        if self.fails:
            raise cv2.error("input does not fit the network")
        return np.array([[0.5]], np.float32)


def test_the_network_reads_crops_at_the_configured_size(monkeypatch, tmp_path):
    net = FakeNet()
    (tmp_path / "t1.onnx").write_bytes(b"")
    monkeypatch.setattr(cv2.dnn, "readNetFromONNX", lambda path: net)
    model = CnnModel.from_settings(["t1"], {"t1": "t1.onnx"}, tmp_path, 32)
    model.predict({"t1": CROP})
    assert net.blobs[0].shape == (1, 3, 32, 32)


def test_a_network_that_fails_gives_nan_and_says_why():
    said = []
    model = CnnModel({"t1": FakeNet(fails=True)}, CnnInput(SIZE), said.append)
    assert math.isnan(model.predict({"t1": CROP})["t1"])
    assert "t1" in said[0] and "input does not fit the network" in said[0]


def test_the_input_size_has_no_default():
    with pytest.raises(TypeError):
        CnnModel.from_settings(["t1"], {"t1": ""}, FIXTURES)
