"""Stand-in policy network for the phase 0.4 toolchain check.

The real observation and action format is decided later (phase 0.7). This network only
has a plausible shape: a downscaled camera image plus a short vector in, two velocity
commands out. Two sizes bracket what a first policy might need.
"""

import torch
from torch import nn

IMAGE_SHAPE = (3, 96, 96)  # downscaled RGB camera image
VECTOR_SIZE = 16           # e.g. beacon range and bearing, previous action, ...
ACTION_SIZE = 2            # forward speed and turn rate

CHANNELS = {
    "small": (16, 32, 64),
    "large": (32, 64, 128, 128),
}


class SmokePolicy(nn.Module):
    def __init__(self, size: str = "small"):
        super().__init__()
        layers = []
        in_ch = IMAGE_SHAPE[0]
        for out_ch in CHANNELS[size]:
            layers += [nn.Conv2d(in_ch, out_ch, 3, stride=2, padding=1), nn.ReLU()]
            in_ch = out_ch
        layers += [nn.AdaptiveAvgPool2d(1), nn.Flatten()]
        self.encoder = nn.Sequential(*layers)
        hidden = 256 if size == "large" else 128
        self.head = nn.Sequential(
            nn.Linear(in_ch + VECTOR_SIZE, hidden), nn.ReLU(),
            nn.Linear(hidden, hidden), nn.ReLU(),
            nn.Linear(hidden, ACTION_SIZE),
        )

    def forward(self, image: torch.Tensor, vector: torch.Tensor) -> torch.Tensor:
        return self.head(torch.cat([self.encoder(image), vector], dim=1))


def parameter_count(model: nn.Module) -> int:
    return sum(p.numel() for p in model.parameters())
