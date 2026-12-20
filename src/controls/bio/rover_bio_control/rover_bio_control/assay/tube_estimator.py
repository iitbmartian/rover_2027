"""One concentration per tube from one JPEG frame of a biobox."""

from collections.abc import Mapping

import cv2
import numpy as np

from rover_bio_control.assay.concentration_model import ConcentrationModel
from rover_bio_control.assay.tube_boxes import TubeBoxes


class EstimateError(ValueError):
    """The frame cannot be read, or the box has no tube boxes."""


class TubeEstimator:
    """Decodes a frame, checks it against the box's tube boxes, crops the tubes and runs the model.

    Example:
        estimator = TubeEstimator({1: boxes_of_box1}, NoModel())
        estimator.estimate(1, jpeg)  # {"t1_bradford": nan, ...}
    """

    def __init__(self, boxes_by_box: Mapping[int, TubeBoxes], model: ConcentrationModel):
        self._boxes = dict(boxes_by_box)
        self._model = model

    def estimate(self, box: int, jpeg: bytes) -> dict[str, float]:
        """{tube: concentration} in tube order. Raises EstimateError or TubeBoxError."""
        boxes = self._boxes_of(box)
        frame = self._decode(jpeg)
        boxes.validate(frame)
        return self._model.predict(boxes.crop(frame))

    def _boxes_of(self, box):
        if box not in self._boxes:
            known = ", ".join(str(b) for b in self._boxes)
            raise EstimateError(f"box {box} has no tube boxes, only {known}")
        return self._boxes[box]

    @staticmethod
    def _decode(jpeg):
        data = np.frombuffer(bytes(jpeg), np.uint8)
        frame = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
        if frame is None:
            raise EstimateError(f"the frame ({data.size} bytes) is not a readable JPEG")
        return frame
