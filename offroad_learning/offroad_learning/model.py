"""Policy 1's network (ADR 0023 and 0025): a small CNN for the terrain grid and an MLP over
it and the rest of the input, outputting the teacher's route as 15 points and its speed
limit (route_labels.py). Needs PyTorch; the rest of the package does not.

    grid (2, 16, 16) -> conv 3x3 stride 2 -> conv 3x3 stride 2 -> (c2, 4, 4) -> linear
        -> `embed` numbers
    [vector standardized, embed] -> MLP -> hidden -> 31: x1, y1 ... x15, y15, speed,
                                                        standardized
                                            hidden, detached -> 1: the logit of standing

The CNN keeps the cells' places (no pooling to one value): where a steep edge is matters
as much as that there is one. Each output is standardized by its own mean and spread on
the training set's moving rows, so that the points near the robot, close together,
count as much as the far ones. Optionally (route_floor), each row's route counts by
1 / max(its length, route_floor): the far points' spread is large, so a few centimetres'
error at the end of a short route cost almost nothing, though they turn it by degrees
(ADR 0025, note of 2026-12-24).
The statistics of the inputs and the outputs are kept in the network, so a saved
checkpoint is all the policy node needs.

A hurdle model (ADR 0023, kept by 0025): the teacher stands still and walks in like states, and a
regression of both averages them into a crawl. A class learns standing still, and the
regression only the moving rows, what to do when moving. The class is a linear layer on
the last hidden layer whose gradient stops there: trained with a shared gradient it made
the regression worse (ADR 0022, note of 2026-12-15). With `Size.stand_frames` (ADR 0029)
it is instead a small MLP of its own on the frames alone (the leader's and the members',
standardized), sharing no layer with the regression: on the whole input it fitted the
training episodes. When driving, a probability of
standing over `stand_threshold` stands.

`dropped` inputs are always set to their training mean (0 standardized): the robot's own
velocity by default, which the rule program does not read and a network copies (the
copycat problem, ADR 0022 and 0023).
"""

from dataclasses import asdict, dataclass

import numpy as np
import torch
from torch import nn

from offroad_learning.features import (SELF, SIZE, VELOCITY, FeatureConfig, frame_size,
                                       vector_size)
from offroad_learning.route_labels import OUTPUTS, POINTS, ROUTE, SPEED

MAX_SPEED = 1.0   # m/s, the stand-in's top speed (offroad_control's rpp.yaml)


def route_length(label: torch.Tensor) -> torch.Tensor:
    """(B,) the length in m of each route in label (B, >= 2 POINTS), metres: from the
    robot (the origin) through its points."""
    points = label[:, ROUTE].reshape(-1, POINTS, 2)
    steps = torch.diff(points, dim=1, prepend=torch.zeros_like(points[:, :1]))
    return steps.norm(dim=2).sum(dim=1)


@dataclass(frozen=True)
class Size:
    channels: tuple = (16, 32)
    embed: int = 64
    hidden: tuple = (256, 256)
    # The stand class's own branch on the frames, its hidden widths (ADR 0029); empty:
    # one linear layer on the last hidden layer, its gradient stopped (ADR 0023).
    stand_frames: tuple = ()


SIZES = {
    'half': Size((8, 16), 32, (128, 128)),
    'default': Size(),
    'double': Size((32, 64), 128, (512, 512)),
}


class Policy(nn.Module):
    def __init__(self, vector: int, size: Size = Size(), drop_velocity: bool = True,
                 frames: int = FeatureConfig().frames):
        super().__init__()
        self.vector_size = vector
        c1, c2 = size.channels
        cells = (SIZE // 4) ** 2
        self.encoder = nn.Sequential(
            nn.Conv2d(2, c1, 3, stride=2, padding=1), nn.ReLU(),
            nn.Conv2d(c1, c2, 3, stride=2, padding=1), nn.ReLU(),
            nn.Flatten(), nn.Linear(c2 * cells, size.embed), nn.ReLU())
        layers, width = [], vector + size.embed
        for hidden in size.hidden:
            layers += [nn.Linear(width, hidden), nn.ReLU()]
            width = hidden
        self.body = nn.Sequential(*layers)
        self.decision = nn.Linear(width, len(OUTPUTS))
        if size.stand_frames:   # its own branch on the frames alone (ADR 0029)
            self.frames = slice(SELF, SELF + frames * frame_size())
            layers, branch = [], frames * frame_size()
            for hidden in size.stand_frames:
                layers += [nn.Linear(branch, hidden), nn.ReLU()]
                branch = hidden
            self.stand = nn.Sequential(*layers, nn.Linear(branch, 1))
        else:
            self.frames = None
            self.stand = nn.Linear(width, 1)
        n = len(OUTPUTS)
        for name, k in (('vector_mean', vector), ('vector_std', vector),
                        ('label_mean', n), ('label_std', n)):
            self.register_buffer(name, torch.zeros(k) if 'mean' in name else torch.ones(k))
        dropped = torch.zeros(vector, dtype=torch.bool)
        dropped[VELOCITY] = drop_velocity
        self.register_buffer('dropped', dropped)
        # The route's loss weighted by 1 / max(its length, route_floor) over route_scale,
        # that weight's training mean (ADR 0025, note of 2026-12-24); 0: unweighted.
        self.register_buffer('route_floor', torch.zeros(()))
        self.register_buffer('route_scale', torch.ones(()))
        self.floor = 0.0   # route_floor as a number, read per batch without a device sync

    def set_statistics(self, vector: np.ndarray, label: np.ndarray,
                       route_floor: float = 0.0, orders: np.ndarray | None = None) -> None:
        """From the training set: the inputs' means and spreads, and the labels' (of the
        moving rows); a spread near zero (a member never seen) counts as 1. With a
        route_floor in m, the mean of the route weights it gives the labels. With
        `orders` (features.member_orders), the inputs' are those of the set with its
        members in every order alike, as training shuffles them: each slot the same."""
        for name, x in (('vector', vector), ('label', label)):
            x = np.asarray(x, dtype=np.float64)
            std = x.std(axis=0)
            if name == 'vector' and orders is not None:
                mean, square = x.mean(axis=0), std ** 2 + x.mean(axis=0) ** 2
                pooled = mean[orders].mean(axis=0)
                std = np.sqrt(np.maximum(square[orders].mean(axis=0) - pooled ** 2, 0.0))
                self.vector_mean.copy_(torch.as_tensor(pooled))
                self.vector_std.copy_(torch.as_tensor(np.where(std > 1e-6, std, 1.0)))
                continue
            getattr(self, f'{name}_mean').copy_(torch.as_tensor(x.mean(axis=0)))
            getattr(self, f'{name}_std').copy_(torch.as_tensor(np.where(std > 1e-6, std,
                                                                        1.0)))
        self.floor = float(route_floor)
        self.route_floor.fill_(self.floor)
        if self.floor > 0:
            lengths = route_length(torch.as_tensor(np.asarray(label, dtype=np.float64)))
            self.route_scale.fill_(float((1.0 / lengths.clamp(min=self.floor)).mean()))

    def route_weight(self, label: torch.Tensor) -> torch.Tensor | None:
        """Each row's weight of the route's loss, from its label in metres; None when
        unweighted."""
        if self.floor <= 0:
            return None
        return 1.0 / route_length(label).clamp(min=self.floor) / self.route_scale

    def forward(self, grid: torch.Tensor, vector: torch.Tensor):
        """(output (B, 31) standardized, stand logit (B,)) from grid (B, 2, 16, 16) and
        vector (B, D)."""
        vector = (vector - self.vector_mean) / self.vector_std
        vector = vector.masked_fill(self.dropped, 0.0)
        hidden = self.body(torch.cat([self.encoder(grid), vector], dim=1))
        if self.frames is not None:   # the frames alone, no layer shared (ADR 0029)
            return self.decision(hidden), self.stand(vector[:, self.frames])[:, 0]
        return self.decision(hidden), self.stand(hidden.detach())[:, 0]

    def standardize(self, label: torch.Tensor) -> torch.Tensor:
        return (label - self.label_mean) / self.label_std

    def label(self, output: torch.Tensor) -> torch.Tensor:
        """The output in metres and m/s of a standardized one."""
        return output * self.label_std + self.label_mean


def parameter_count(model: nn.Module) -> int:
    return sum(p.numel() for p in model.parameters())


def save(path, model: Policy, size: Size, config: FeatureConfig, **extra) -> None:
    torch.save({'state_dict': model.state_dict(), 'size': asdict(size),
                'config': config.to_dict(), 'vector': model.vector_size,
                'outputs': OUTPUTS, **extra}, path)


def load(path, device: str = 'cpu') -> tuple[Policy, FeatureConfig, dict]:
    """(policy in eval mode, its FeatureConfig, the checkpoint's other entries)."""
    saved = torch.load(path, map_location=device, weights_only=False)
    if tuple(saved.get('outputs', ())) != OUTPUTS:
        raise ValueError(f'{path}: not a checkpoint of 15 route points and a speed '
                         '(ADR 0025)')
    size = Size(**{k: tuple(v) if isinstance(v, list) else v
                   for k, v in saved['size'].items()})
    config = FeatureConfig.from_dict(saved['config'])
    if saved['vector'] != vector_size(config):
        raise ValueError(f'{path}: a vector of {saved["vector"]}, not '
                         f'{vector_size(config)} as its config gives')
    model = Policy(saved['vector'], size, frames=config.frames).to(device)
    state = dict(saved['state_dict'])
    for name in ('route_floor', 'route_scale'):   # absent before 2026-12-24: unweighted
        state.setdefault(name, getattr(model, name))
    model.load_state_dict(state)
    model.floor = float(model.route_floor)
    model.eval()
    return model, config, saved


@torch.no_grad()
def act(model: Policy, grid: np.ndarray, vector: np.ndarray,
        stand_threshold: float = 0.5) -> tuple[np.ndarray, float, float]:
    """(the route's points (15, 2) in m in the robot's frame, the speed limit in m/s, the
    probability of standing) for one input, as features.features() gives it. The speed is
    within 0 and MAX_SPEED, and 0 when the probability is over stand_threshold."""
    device = model.label_mean.device
    output, logit = model(torch.as_tensor(grid, dtype=torch.float32, device=device)[None],
                          torch.as_tensor(vector, dtype=torch.float32, device=device)[None])
    out = model.label(output)[0].cpu().numpy().astype(float)
    stand = float(torch.sigmoid(logit)[0])
    speed = 0.0 if stand > stand_threshold else float(np.clip(out[SPEED], 0.0, MAX_SPEED))
    return out[ROUTE].reshape(POINTS, 2), speed, stand
