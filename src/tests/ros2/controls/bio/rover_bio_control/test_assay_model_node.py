"""assay_model serves biobox/estimate_concentration: a reading per tube, or a refusal and why."""

import math

import cv2
import numpy as np
import pytest
import yaml
from rclpy.parameter import Parameter
from rover_bio_control.assay.assay_model_node import AssayModelNode
from rover_bio_control.settings import PackageFiles
from rover_configs import BoardFile
from rover_msgs.srv import EstimateConcentration
from rover_test_utils import Probe, unknown_parameters, yaml_parameters
from sensor_msgs.msg import CompressedImage

pytestmark = pytest.mark.ros

NAME = "assay_model"
SERVICE = "biobox/estimate_concentration"
TUBES = ["t1_bradford", "t2_dpa", "t3_xtt", "t4_ph"]


def build(**params):
    overrides = [Parameter(k, value=v) for k, v in params.items()]
    return AssayModelNode(cli_args=PackageFiles().cli_args(NAME), parameter_overrides=overrides)


def request(box=1, data=None, width=800, height=600):
    if data is None:
        ok, encoded = cv2.imencode(".jpg", np.zeros((height, width, 3), np.uint8))
        data = encoded.tobytes()
    frame = CompressedImage(format="jpeg", data=data)
    return EstimateConcentration.Request(box=box, frame=frame)


def ask(ros, req, **params):
    probe = Probe("estimate_caller")
    with ros.running(probe, build(**params)):
        return probe.call(EstimateConcentration, SERVICE, req, timeout=10.0)


def test_a_good_frame_gives_nan_for_every_tube_in_order(ros):
    answer = ask(ros, request(box=3))
    assert answer.success, answer.message
    assert [t.tube for t in answer.tubes] == TUBES
    assert all(math.isnan(t.value) for t in answer.tubes)


def test_a_frame_that_is_not_a_jpeg_is_refused(ros):
    answer = ask(ros, request(data=b"garbage"))
    assert not answer.success
    assert "not a readable JPEG" in answer.message
    assert list(answer.tubes) == []


def test_a_frame_of_another_size_is_refused(ros):
    answer = ask(ros, request(width=320, height=240))
    assert not answer.success
    assert "Frame is 320x240" in answer.message


def test_an_unknown_box_is_refused(ros):
    answer = ask(ros, request(box=7))
    assert not answer.success
    assert "box 7 has no tube boxes" in answer.message


def test_every_value_in_the_file_is_read(ros):
    node = build()
    try:
        params = yaml_parameters(PackageFiles().parameters(NAME)[0], NAME)
        assert unknown_parameters(node, params) == []
    finally:
        node.destroy_node()


def test_a_weights_file_that_is_missing_stops_the_start(ros):
    with pytest.raises(FileNotFoundError, match="nothing.onnx"):
        build(**{"model.t2_dpa.weights": "nothing.onnx"})


def test_a_box_outside_the_frame_stops_the_start(ros):
    with pytest.raises(ValueError, match="t4_ph .* lies outside"):
        build(**{"tube_boxes.box2.t4_ph.x": 750})


def test_a_value_cannot_change_after_the_start(ros):
    node = build()
    try:
        result = node.set_parameters([Parameter("image_width", value=640)])[0]
        assert not result.successful and "only read at start" in result.reason
        assert node.set_parameters([Parameter("use_sim_time", value=True)])[0].successful
    finally:
        node.destroy_node()


def three_box_board(tmp_path):
    values = dict(BoardFile.load().values)
    values["box_addresses"] = list(values["box_addresses"])[:3]
    path = tmp_path / "biobox.yaml"
    path.write_text(yaml.safe_dump({"biobox": {"ros__parameters": values}}), encoding="utf-8")
    return str(path)


def test_the_boxes_are_those_of_the_board_file(ros, tmp_path):
    board = three_box_board(tmp_path)
    assert ask(ros, request(box=3), board_file=board).success
    answer = ask(ros, request(box=4), board_file=board)
    assert not answer.success
    assert "box 4" in answer.message
