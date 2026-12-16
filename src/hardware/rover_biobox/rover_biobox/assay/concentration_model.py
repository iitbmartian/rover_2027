"""What turns the crop of each tube into a concentration, and the stand-in until one is trained."""

import math
from abc import ABC, abstractmethod
from collections.abc import Mapping

import numpy as np


class ConcentrationModel(ABC):
    """Gives one concentration per tube crop, in the tube's unit (config/assay/assay_model.yaml)."""

    @abstractmethod
    def predict(self, crops: Mapping[str, np.ndarray]) -> dict[str, float]:
        """{tube: concentration} in the order of crops. NaN where a tube has no value."""


class NoModel(ConcentrationModel):
    """No trained model: NaN for every tube.

    Example:
        NoModel().predict({"t1_bradford": crop})  # {"t1_bradford": nan}
    """

    def predict(self, crops):
        """NaN for every tube in crops."""
        return {tube: math.nan for tube in crops}
