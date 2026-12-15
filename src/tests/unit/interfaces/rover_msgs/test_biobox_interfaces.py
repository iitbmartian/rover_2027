"""The interfaces of the biobox (rover_biobox): their fields stay as they are."""

import pytest
from rover_msgs.action import AssayRun, SelectBox, StitchPanorama, TakePanorama
from rover_msgs.msg import AssayReading, BioboxOutputs, TubeReading
from rover_msgs.srv import ConnectBox, EstimateConcentration, GetAssayPlot

pytestmark = pytest.mark.unit

IMAGE = "sensor_msgs/CompressedImage"
PANORAMA_RESULT = [
    ("success", "boolean"),
    ("message", "string"),
    ("method", "string"),
    ("saved_path", "string"),
    ("panorama", IMAGE),
]


def fields(message):
    return list(message.get_fields_and_field_types().items())


def test_messages():
    assert fields(TubeReading) == [("tube", "string"), ("value", "double")]
    assert fields(AssayReading) == [
        ("header", "std_msgs/Header"),
        ("tubes", "sequence<rover_msgs/TubeReading>"),
    ]
    assert fields(BioboxOutputs) == [
        ("header", "std_msgs/Header"),
        ("box", "uint8"),
        ("led", "boolean"),
        ("peltier", "boolean"),
        ("confirmed", "boolean"),
    ]


def test_services():
    assert fields(ConnectBox.Request) == [("box", "uint8"), ("address", "string")]
    assert fields(ConnectBox.Response) == [("success", "boolean"), ("message", "string")]
    assert fields(EstimateConcentration.Request) == [("box", "uint8"), ("frame", IMAGE)]
    assert fields(EstimateConcentration.Response) == [
        ("success", "boolean"),
        ("message", "string"),
        ("tubes", "sequence<rover_msgs/TubeReading>"),
    ]
    assert fields(GetAssayPlot.Request) == []
    assert fields(GetAssayPlot.Response) == [
        ("success", "boolean"),
        ("message", "string"),
        ("plot", IMAGE),
    ]


def test_select_box():
    assert fields(SelectBox.Goal) == [("box", "uint8")]
    assert fields(SelectBox.Result) == [
        ("success", "boolean"),
        ("message", "string"),
        ("active_box", "uint8"),
        ("address", "string"),
    ]
    assert fields(SelectBox.Feedback) == [("stage", "string")]


def test_assay_run():
    assert fields(AssayRun.Goal) == []
    assert fields(AssayRun.Result) == [
        ("plot", IMAGE),
        ("sample_count", "uint32"),
        ("stale_count", "uint32"),
        ("saved_folder", "string"),
    ]
    assert fields(AssayRun.Feedback) == [("latest", "rover_msgs/AssayReading")]


def test_panorama_actions():
    assert fields(TakePanorama.Goal) == []
    assert fields(TakePanorama.Result) == PANORAMA_RESULT
    assert fields(TakePanorama.Feedback) == [
        ("frames_taken", "uint32"),
        ("frame_count", "uint32"),
        ("stage", "string"),
    ]
    assert fields(StitchPanorama.Goal) == [
        ("frames", f"sequence<{IMAGE}>"),
        ("angles_deg", "sequence<double>"),
    ]
    assert fields(StitchPanorama.Result) == PANORAMA_RESULT
    assert fields(StitchPanorama.Feedback) == [("stage", "string")]
