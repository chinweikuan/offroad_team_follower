"""Policy 1's network (ADR 0022): a small CNN for the terrain grid and an MLP over it and
the rest of the input. Needs PyTorch; the rest of the package does not.

    grid (2, 16, 16) -> conv 3x3 stride 2 -> conv 3x3 stride 2 -> (c2, 4, 4) -> linear
        -> `embed` numbers
    [vector standardized, embed] -> MLP -> 2: the label standardized

The CNN keeps the cells' places (no pooling to one value): where a steep edge is matters
as much as that there is one. The network learns standardized labels, each output by its
own mean and spread on the training set: the teacher's angular command is small (98% of
rows within -0.04 to 0.08 rad/s), and on the common -1 to 1 scale its errors would count
for almost nothing beside the linear command's. The statistics of the inputs and the
labels are kept in the network, so a saved checkpoint is all the policy node needs.

Copycat: trained on the teacher's driving, a network given the robot's own velocity learns
to repeat it (the velocity follows the last command, which changes slowly), and once it
drives it repeats itself. Two remedies (de Haan et al. 2019, Wen et al. 2020): `dropped`
inputs are always set to their training mean (0 standardized), at training and when
driving; train.py can also set the velocity to its mean in a random part of each batch
(ChauffeurNet's past motion dropout).

Stopping: trained on the teacher's 0 m/s and its walking speeds in like states, a
regression learns their average, a crawl. Its stopping rows' errors were small (0.05 to
0.08 m/s, a small loss) but just over the 0.05 m/s that counts as stopped: in round 5 the
robot crept at 0.06 to 0.2 m/s in 10 of its 12 failed stops, at the right distance, while
the shadow teacher sent 0 throughout. With `stop_head` the network has a third output, the
logit of the teacher's linear command being slower than STOP_SPEED, learned by
cross-entropy (train.py); when driving, a probability over `stop_threshold` sends 0.
It is a linear layer on the head's last hidden layer. Trained with the command, it made
the command worse (held-out Huber 0.177 and 0.190 against 0.166 and 0.171 without it, two
seeds) and the driving jerkier; with `detach_stop` its gradient stops at that layer, so
the network below learns from the command alone (stop-gradient), as without the head.
"""

from dataclasses import asdict, dataclass

import numpy as np
import torch
from torch import nn

from offroad_learning.dataset import to_command
from offroad_learning.features import SIZE, VELOCITY, FeatureConfig, vector_size


@dataclass(frozen=True)
class Size:
    channels: tuple = (16, 32)
    embed: int = 64
    hidden: tuple = (256, 256)


STOP_SPEED = 0.05  # m/s: offroad_metrics counts a robot slower than this as stopped

SIZES = {
    'half': Size((8, 16), 32, (128, 128)),
    'default': Size(),
    'double': Size((32, 64), 128, (512, 512)),
}


class Policy(nn.Module):
    def __init__(self, vector: int, size: Size = Size(), drop_velocity: bool = False,
                 stop_head: bool = False, detach_stop: bool = False):
        super().__init__()
        self.vector_size = vector
        self.stop_head, self.detach_stop = stop_head, detach_stop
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
        layers.append(nn.Linear(width, 2))
        self.head = nn.Sequential(*layers)
        if stop_head:  # its own random numbers: the rest trains as without it
            with torch.random.fork_rng(devices=[]):
                self.stop = nn.Linear(width, 1)
        for name, n in (('vector_mean', vector), ('vector_std', vector),
                        ('label_mean', 2), ('label_std', 2)):
            self.register_buffer(name, torch.zeros(n) if 'mean' in name else torch.ones(n))
        dropped = torch.zeros(vector, dtype=torch.bool)
        dropped[VELOCITY] = drop_velocity
        self.register_buffer('dropped', dropped)

    def set_statistics(self, vector: np.ndarray, label: np.ndarray) -> None:
        """From the training set: the inputs' and labels' means and spreads; a spread
        near zero (a member never seen) counts as 1."""
        for name, x in (('vector', vector), ('label', label)):
            x = np.asarray(x, dtype=np.float64)
            std = x.std(axis=0)
            getattr(self, f'{name}_mean').copy_(torch.as_tensor(x.mean(axis=0)))
            getattr(self, f'{name}_std').copy_(torch.as_tensor(np.where(std > 1e-6, std,
                                                                        1.0)))

    def forward(self, grid: torch.Tensor, vector: torch.Tensor) -> torch.Tensor:
        """(B, 2) standardized labels from grid (B, 2, 16, 16) and vector (B, D); with
        the stop head (B, 3), the third the stop logit."""
        vector = (vector - self.vector_mean) / self.vector_std
        vector = vector.masked_fill(self.dropped, 0.0)
        hidden = self.head[:-1](torch.cat([self.encoder(grid), vector], dim=1))
        output = self.head[-1](hidden)
        if not self.stop_head:
            return output
        stop = self.stop(hidden.detach() if self.detach_stop else hidden)
        return torch.cat([output, stop], dim=1)

    def standardize(self, label: torch.Tensor) -> torch.Tensor:
        return (label - self.label_mean) / self.label_std

    def label(self, output: torch.Tensor) -> torch.Tensor:
        """The scaled label (-1 to 1) of an output."""
        return output * self.label_std + self.label_mean


def parameter_count(model: nn.Module) -> int:
    return sum(p.numel() for p in model.parameters())


def save(path, model: Policy, size: Size, config: FeatureConfig, **extra) -> None:
    torch.save({'state_dict': model.state_dict(), 'size': asdict(size),
                'config': config.to_dict(), 'vector': model.vector_size,
                'stop_head': model.stop_head, 'detach_stop': model.detach_stop,
                **extra}, path)


def load(path, device: str = 'cpu') -> tuple[Policy, FeatureConfig, dict]:
    """(policy in eval mode, its FeatureConfig, the checkpoint's other entries)."""
    saved = torch.load(path, map_location=device, weights_only=False)
    size = Size(**{k: tuple(v) if isinstance(v, list) else v
                   for k, v in saved['size'].items()})
    config = FeatureConfig.from_dict(saved['config'])
    if saved['vector'] != vector_size(config):
        raise ValueError(f'{path}: a vector of {saved["vector"]}, not '
                         f'{vector_size(config)} as its config gives')
    state = saved['state_dict']
    state.setdefault('dropped', torch.zeros(saved['vector'], dtype=torch.bool))  # older
    last = f'head.{2 * len(size.hidden)}'
    if state[f'{last}.weight'].shape[0] == 3:  # the stop logit as the head's third output
        for name in ('weight', 'bias'):
            both = state.pop(f'{last}.{name}')
            state[f'{last}.{name}'], state[f'stop.{name}'] = both[:2], both[2:]
    model = Policy(saved['vector'], size, stop_head=saved.get('stop_head', False),
                   detach_stop=saved.get('detach_stop', False)).to(device)
    model.load_state_dict(state)
    model.eval()
    return model, config, saved


@torch.no_grad()
def act(model: Policy, grid: np.ndarray, vector: np.ndarray,
        stop_threshold: float = 0.5) -> np.ndarray:
    """(linear m/s, angular rad/s) for one input, as features.features() gives it,
    within the robot's limits; with the stop head, linear 0 when the probability of
    stopping is over stop_threshold."""
    device = model.label_mean.device
    output = model(torch.as_tensor(grid, dtype=torch.float32, device=device)[None],
                   torch.as_tensor(vector, dtype=torch.float32, device=device)[None])[0]
    command = to_command(np.clip(model.label(output[:2]).cpu().numpy(), -1.0, 1.0))
    if model.stop_head and torch.sigmoid(output[2]).item() > stop_threshold:
        command[0] = 0.0
    return command
