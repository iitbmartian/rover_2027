"""The concentration CNN of one tube, trained and exported off the rover (needs PyTorch).

The same network serves every tube, each with its own weights: tube crop, 3 x 64 x 64 RGB in 0..1,
in, one concentration out. The layers follow the plan's table, 62 977 parameters.
"""

import torch
from torch import nn

CHANNELS = (3, 16, 32, 64, 64)  # input, then the output of blocks 1 to 4
POOLED_BLOCKS = 3  # blocks 1 to 3 end with a 2 x 2 max pool
HIDDEN = 32
DROPOUT = 0.2


class ConcentrationCnn(nn.Module):
    """Four conv blocks, global average pool, then a two layer head to one value.

    Example:
        value = ConcentrationCnn().eval()(torch.zeros(1, 3, 64, 64))  # shape 1 x 1
    """

    def __init__(self):
        super().__init__()
        pairs = zip(CHANNELS[:-1], CHANNELS[1:], strict=True)
        self.blocks = nn.ModuleList(
            self._block(c_in, c_out, index < POOLED_BLOCKS)
            for index, (c_in, c_out) in enumerate(pairs)
        )
        self.pool = nn.AdaptiveAvgPool2d(1)
        self.head = nn.Sequential(
            nn.Flatten(),
            nn.Linear(CHANNELS[-1], HIDDEN),
            nn.ReLU(),
            nn.Dropout(DROPOUT),
            nn.Linear(HIDDEN, 1),
        )

    @staticmethod
    def _block(c_in, c_out, pooled):
        layers = [nn.Conv2d(c_in, c_out, 3, padding=1), nn.BatchNorm2d(c_out), nn.ReLU()]
        if pooled:
            layers.append(nn.MaxPool2d(2))
        return nn.Sequential(*layers)

    def forward(self, x):
        """N x 3 x 64 x 64 crops to N x 1 concentrations."""
        for block in self.blocks:
            x = block(x)
        return self.head(self.pool(x))


class Normalised(nn.Module):
    """A network with the per channel mean and std of its training data applied first.

    Exported together, so the rover only scales the crop to 0..1.
    """

    def __init__(self, network, mean, std):
        super().__init__()
        self.network = network
        self.register_buffer("mean", torch.tensor(mean, dtype=torch.float32).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor(std, dtype=torch.float32).view(1, 3, 1, 1))

    def forward(self, x):
        """Normalise x, then run the network."""
        return self.network((x - self.mean) / self.std)
