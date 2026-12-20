"""Remake the ONNX fixtures of the CnnModel tests (needs PyTorch, run off the rover).

    <python with torch> make_fixtures.py

random_cnn.onnx is the concentration CNN with random weights. two_outputs.onnx is a tiny network
that gives two values, to test that a wrong output is refused.
"""

import sys
from pathlib import Path

from torch import nn

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[6] / "src/controls/bio/rover_bio_control/tools/cnn"))
from export_onnx import CnnExporter, input_size  # noqa: E402


class TwoOutputs(nn.Module):
    """1 x 3 x 64 x 64 to 1 x 2: the wrong output size for a concentration."""

    def __init__(self):
        super().__init__()
        self.pool = nn.AdaptiveAvgPool2d(1)
        self.head = nn.Sequential(nn.Flatten(), nn.Linear(3, 2))

    def forward(self, x):
        """Mean colour to two values."""
        return self.head(self.pool(x))


class FixtureMaker:
    """Writes both fixtures next to this file."""

    def run(self):
        """Write random_cnn.onnx and two_outputs.onnx."""
        print(CnnExporter.random(input_size()).write(HERE, "random_cnn"))
        print(CnnExporter(TwoOutputs(), input_size()).write(HERE, "two_outputs"))


if __name__ == "__main__":
    FixtureMaker().run()
