"""The concentration CNN of each tube, run with OpenCV DNN from one ONNX file per tube.

The files are made off the rover by tools/cnn/export_onnx.py. A tube without a file gives NaN.
"""

import math
from collections.abc import Callable, Mapping, Sequence
from pathlib import Path

import cv2

from rover_bio_control.assay.cnn.cnn_input import CnnInput
from rover_bio_control.assay.concentration_model import ConcentrationModel


class CnnModel(ConcentrationModel):
    """One network per tube, or None for a tube without trained weights.

    Example:
        model = CnnModel.from_settings(["t2_dpa"], {"t2_dpa": "models/t2_dpa.onnx"}, share, 64)
        model.predict({"t2_dpa": crop})  # {"t2_dpa": 0.42}
    """

    def __init__(self, nets: Mapping, cnn_input: CnnInput, warn: Callable[[str], None]):
        self._nets = dict(nets)
        self._input = cnn_input
        self._warn = warn

    @classmethod
    def from_settings(
        cls,
        tubes: Sequence[str],
        weights_by_tube: Mapping[str, str],
        base_folder,
        input_size: int,
        warn: Callable[[str], None] = print,
    ):
        """Load each tube's ONNX file. A relative path is below base_folder, "" means no model.

        input_size is the square crop size in px the exported networks read (cnn_input_size).

        A path whose file is missing raises FileNotFoundError, so the node stops at start.
        """
        nets = {tube: cls._load(weights_by_tube[tube], Path(base_folder)) for tube in tubes}
        return cls(nets, CnnInput(size=input_size), warn)

    @staticmethod
    def _load(weights, base_folder):
        if not weights:
            return None
        path = base_folder / weights
        if not path.is_file():
            raise FileNotFoundError(f"weights file {path} does not exist")
        return cv2.dnn.readNetFromONNX(str(path))

    def predict(self, crops):
        """{tube: concentration} in the order of crops."""
        return {tube: self._run(tube, crop) for tube, crop in crops.items()}

    def _run(self, tube, crop):
        net = self._nets.get(tube)
        if net is None:
            return math.nan
        net.setInput(self._input.prepare(crop))
        try:
            output = net.forward()
        except cv2.error as error:
            self._warn(f"{tube}: the model failed, so NaN: {error}")
            return math.nan
        if output.size != 1:
            self._warn(f"{tube}: the model gave {output.size} values instead of 1, so NaN")
            return math.nan
        return float(output.reshape(-1)[0])
