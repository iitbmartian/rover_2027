"""The input the concentration CNN reads, made from one tube crop.

Normalising with the training mean and std happens inside the exported ONNX graph
(tools/cnn/concentration_cnn.py, Normalised), so the rover needs no training statistics.
"""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class CnnInput:
    """Square size in pixels the network reads.

    Example:
        blob = CnnInput(64).prepare(crop)  # float32, 1 x 3 x 64 x 64, RGB in 0..1
    """

    size: int  # px, cnn_input_size of configs/bio/nodes/assay_model.yaml

    def prepare(self, crop: np.ndarray) -> np.ndarray:
        """A BGR or grey crop as one RGB image of size x size, scaled to 0..1, in NCHW order."""
        if crop.ndim == 2:
            crop = cv2.cvtColor(crop, cv2.COLOR_GRAY2BGR)
        return cv2.dnn.blobFromImage(
            crop, scalefactor=1.0 / 255.0, size=(self.size, self.size), swapRB=True, crop=False
        )
