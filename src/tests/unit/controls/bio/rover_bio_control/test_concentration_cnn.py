"""ConcentrationCnn: the plan's network, and its ONNX export read back through OpenCV.

Needs PyTorch, which the rover does not install: run with the dev Python that has torch. The skip
is taken inside a fixture, because a skip while the module is imported makes the launch_testing
pytest plugins skip every other file of the run too.
"""

import importlib
import sys
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml
from rover_configs import ConfigFiles

pytestmark = pytest.mark.unit

TOOLS = Path(__file__).resolve().parents[6] / "src/controls/bio/rover_bio_control/tools/cnn"
# block: (output shape after the block) from the plan's table
SHAPES = [(16, 32, 32), (32, 16, 16), (64, 8, 8), (64, 8, 8)]


@pytest.fixture
def cnn():
    """torch and the two tool modules, or a skip that says torch is missing."""
    torch = pytest.importorskip(
        "torch", reason="PyTorch is not installed: the CNN tools run off the rover"
    )
    sys.path.insert(0, str(TOOLS))
    return SimpleNamespace(
        torch=torch,
        network=importlib.import_module("concentration_cnn"),
        export=importlib.import_module("export_onnx"),
    )


def test_each_block_gives_the_shape_in_the_table(cnn):
    network = cnn.network.ConcentrationCnn().eval()
    x = cnn.torch.zeros(1, 3, 64, 64)
    for block, shape in zip(network.blocks, SHAPES, strict=True):
        x = block(x)
        assert tuple(x.shape[1:]) == shape
    assert tuple(network(cnn.torch.zeros(2, 3, 64, 64)).shape) == (2, 1)


def test_the_network_has_62977_parameters(cnn):
    assert sum(p.numel() for p in cnn.network.ConcentrationCnn().parameters()) == 62_977


def test_the_export_read_by_opencv_matches_torch(cnn, tmp_path):
    cnn.torch.manual_seed(1)
    plain = cnn.network.ConcentrationCnn()
    network = cnn.network.Normalised(plain, mean=(0.4, 0.5, 0.6), std=(0.2, 0.25, 0.3)).eval()
    path = cnn.export.CnnExporter(network, 64).write(tmp_path, "t2_dpa")
    assert path == tmp_path / "t2_dpa.onnx"
    blob = np.random.default_rng(3).random((1, 3, 64, 64), dtype=np.float32)
    net = cv2.dnn.readNetFromONNX(str(path))
    net.setInput(blob)
    from_opencv = net.forward()
    with cnn.torch.no_grad():
        from_torch = network(cnn.torch.from_numpy(blob)).numpy()
    assert from_opencv.shape == (1, 1)
    assert from_opencv == pytest.approx(from_torch, abs=1e-4)


def test_the_export_size_is_the_one_assay_model_reads(cnn):
    config = ConfigFiles().path("bio/nodes/assay_model.yaml")
    values = yaml.safe_load(config.read_text(encoding="utf-8"))["assay_model"]["ros__parameters"]
    assert cnn.export.input_size() == values["cnn_input_size"]


def test_an_export_takes_crops_of_its_size(cnn, tmp_path):
    onnx = pytest.importorskip("onnx", reason="onnx is not installed")
    path = cnn.export.CnnExporter.random(32).write(tmp_path, "small")
    dims = onnx.load(str(path)).graph.input[0].type.tensor_type.shape.dim
    assert [d.dim_value for d in dims] == [1, 3, 32, 32]
