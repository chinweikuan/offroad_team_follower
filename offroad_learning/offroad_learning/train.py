"""Behavior cloning (ADR 0022): train Policy 1 on recorded episodes, on the Mac's GPU.

Run in the offroad_ml conda environment (tools/ml_smoke/environment.yml):

    PYTHONPATH=offroad_learning python -m offroad_learning.train \
        ~/Developer/offroad_data/bc_* --size default --out runs/bc_default

The data is split by seed. The epoch is chosen on the DAgger rounds' last seeds (1000 r
+ 16, the student's own states; dataset.held_out), or before any round on validation
seeds 9000 to 9004 (the teacher's driving), whose loss is reported in both cases. The
loss is the Huber loss on the standardized labels (model.py), averaged over both
outputs; Adam; the validation loss is measured after every epoch, the best epoch's
weights are kept, and training stops when it has not improved for `patience` epochs
(early stopping). Writes <out>.pt, the
checkpoint the policy node loads, and <out>.json: the losses per epoch, the validation
errors in m/s and rad/s, the sizes and the time taken.

Against copycat (model.py): --drop-velocity leaves the robot's own velocity out of the
input altogether; --mask-velocity P sets it to its mean in a fraction P of each batch's
examples, during training only, so the network cannot rely on it but may use it.

--stop-head adds the stop output (model.py), learned by binary cross-entropy against the
teacher's linear command being slower than model.STOP_SPEED, added to the Huber loss
(`--stop-weight`); the epoch is then chosen on their sum, the `objective`, or with
--choose-on loss on the Huber loss alone: the stop output overfit within one or two
epochs and, chosen on the sum, left the command undertrained. --detach-stop keeps its
gradient out of the rest of the network (model.py).
"""

import argparse
import copy
import json
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

from offroad_learning.dataset import LIMITS, Data, held_out, load, split, to_command
from offroad_learning.features import VELOCITY, FeatureConfig, vector_size
from offroad_learning.model import (SIZES, STOP_SPEED, Policy, Size, parameter_count,
                                    save)


def device_default() -> str:
    return 'mps' if torch.backends.mps.is_available() else 'cpu'


class Tensors:
    """A Data on the device: the grid stays float16 there and is widened per batch."""

    def __init__(self, data: Data, device: str):
        self.grid = torch.as_tensor(data.grid, device=device)
        self.vector = torch.as_tensor(data.vector, device=device)
        self.label = torch.as_tensor(data.label, device=device)

    def __len__(self):
        return len(self.label)

    def batch(self, index):
        return self.grid[index].float(), self.vector[index], self.label[index]


def stops(label: torch.Tensor) -> torch.Tensor:
    """(B,) 1.0 where the scaled label's linear command is slower than STOP_SPEED."""
    low, high = LIMITS[0]
    linear = low + (label[:, 0] + 1.0) * (high - low) / 2.0
    return (linear.abs() < STOP_SPEED).float()


def loss_function(model: Policy, grid, vector, label, delta: float,
                  stop_weight: float = 1.0) -> torch.Tensor:
    output = model(grid, vector)
    loss = nn.functional.huber_loss(output[:, :2], model.standardize(label), delta=delta)
    if model.stop_head:
        loss = loss + stop_weight * nn.functional.binary_cross_entropy_with_logits(
            output[:, 2], stops(label))
    return loss


@torch.no_grad()
def evaluate(model: Policy, tensors: Tensors, delta: float = 1.0,
             batch: int = 8192, stop_weight: float = 1.0) -> dict:
    """The loss (Huber), the mean absolute error of the commands in m/s and rad/s, and
    the objective the epoch is chosen on: the loss, plus with the stop head its
    cross-entropy (stop_loss) weighted; then also the share of the teacher's stops it
    calls (stop_recall) and of its other rows it calls stops (stop_false)."""
    model.eval()
    total, error = 0.0, np.zeros(2)
    stop_total, called = 0.0, np.zeros((2, 2))   # [teacher stops][called a stop]
    for start in range(0, len(tensors), batch):
        index = torch.arange(start, min(start + batch, len(tensors)),
                             device=tensors.label.device)
        grid, vector, label = tensors.batch(index)
        output = model(grid, vector)
        total += nn.functional.huber_loss(output[:, :2], model.standardize(label),
                                          delta=delta, reduction='sum').item() / 2
        predicted = to_command(model.label(output[:, :2]).cpu().numpy())
        error += np.abs(predicted - to_command(label.cpu().numpy())).sum(axis=0)
        if model.stop_head:
            truth = stops(label)
            stop_total += nn.functional.binary_cross_entropy_with_logits(
                output[:, 2], truth, reduction='sum').item()
            call = (output[:, 2] > 0).long().cpu().numpy()
            np.add.at(called, (truth.long().cpu().numpy(), call), 1)
    n = len(tensors)
    result = {'loss': total / n, 'mae_linear': error[0] / n, 'mae_angular': error[1] / n,
              'objective': total / n}
    if model.stop_head:
        result.update(stop_loss=stop_total / n,
                      objective=total / n + stop_weight * stop_total / n,
                      stop_recall=called[1, 1] / max(called[1].sum(), 1),
                      stop_false=called[0, 1] / max(called[0].sum(), 1),
                      stop_share=called[1].sum() / n)
    return result


def train(train_data: Data, validation_data: Data, size: Size, epochs: int = 30,
          batch: int = 1024, lr: float = 1e-3, patience: int = 5, delta: float = 1.0,
          device: str | None = None, seed: int = 0, drop_velocity: bool = False,
          mask_velocity: float = 0.0, also: Data | None = None, stop_head: bool = False,
          stop_weight: float = 1.0, choose_on: str = 'objective',
          detach_stop: bool = False, log=print):
    """(model with the best epoch's weights, history: one dict per epoch). The epoch is
    chosen on validation_data's `choose_on` ('objective' or 'loss'); `also` is only
    measured, as `teacher_*`."""
    device = device or device_default()
    torch.manual_seed(seed)
    model = Policy(vector_size(train_data.config), size, drop_velocity, stop_head,
                   detach_stop)
    model.set_statistics(train_data.vector, train_data.label)
    model.to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=lr)
    training, validation = Tensors(train_data, device), Tensors(validation_data, device)
    other = Tensors(also, device) if also is not None and len(also) else None
    generator = torch.Generator(device='cpu').manual_seed(seed)
    best, best_loss, waited, history = None, float('inf'), 0, []
    for epoch in range(1, epochs + 1):
        start = time.perf_counter()
        model.train()
        order = torch.randperm(len(training), generator=generator).to(device)
        total = 0.0
        for i in range(0, len(training), batch):
            index = order[i:i + batch]
            grid, vector, label = training.batch(index)
            if mask_velocity > 0:
                masked = torch.rand(len(index), device=device) < mask_velocity
                vector = vector.clone()
                vector[masked, VELOCITY] = model.vector_mean[VELOCITY]
            loss = loss_function(model, grid, vector, label, delta, stop_weight)
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            total += loss.item() * len(index)
        row = {'epoch': epoch, 'train_loss': total / len(training),
               **{f'validation_{k}': v for k, v in evaluate(
                   model, validation, delta, stop_weight=stop_weight).items()},
               'seconds': time.perf_counter() - start}
        if other is not None:
            row.update({f'teacher_{k}': v for k, v in evaluate(
                model, other, delta, stop_weight=stop_weight).items()})
        history.append(row)
        log(f'epoch {epoch}: train {row["train_loss"]:.4f}, validation '
            f'{row["validation_loss"]:.4f} (|v| {row["validation_mae_linear"]:.3f} m/s, '
            f'|w| {row["validation_mae_angular"]:.4f} rad/s)'
            + (f', stop {row["validation_stop_loss"]:.4f} (recall '
               f'{row["validation_stop_recall"]:.2f}, false '
               f'{row["validation_stop_false"]:.3f})' if stop_head else '')
            + (f', teacher {row["teacher_loss"]:.4f}' if other is not None else '')
            + f', {row["seconds"]:.1f} s')
        if row[f'validation_{choose_on}'] < best_loss:
            best, best_loss, waited = copy.deepcopy(model.state_dict()), \
                row[f'validation_{choose_on}'], 0
        else:
            waited += 1
            if waited >= patience:
                break
    model.load_state_dict(best)
    return model, history


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('dirs', nargs='+', help='directories of recorded episodes')
    parser.add_argument('--out', type=Path, required=True, help='<out>.pt and .json')
    parser.add_argument('--size', choices=sorted(SIZES), default='default')
    parser.add_argument('--epochs', type=int, default=30)
    parser.add_argument('--batch', type=int, default=1024)
    parser.add_argument('--lr', type=float, default=1e-3)
    parser.add_argument('--patience', type=int, default=5)
    parser.add_argument('--delta', type=float, default=1.0, help='Huber delta')
    parser.add_argument('--device', default=None, help='mps or cpu; mps if available')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--drop-velocity', action='store_true',
                        help="leave the robot's own velocity out of the input")
    parser.add_argument('--mask-velocity', type=float, default=0.0, metavar='P',
                        help="set the robot's velocity to its mean in a fraction P of "
                             'the training examples')
    parser.add_argument('--stop-head', action='store_true',
                        help='learn the teacher stopping as a class, besides the command')
    parser.add_argument('--stop-weight', type=float, default=1.0,
                        help="the stop head's cross-entropy weight in the loss")
    parser.add_argument('--choose-on', choices=('objective', 'loss'), default='objective',
                        help='the validation number the epoch is chosen on')
    parser.add_argument('--detach-stop', action='store_true',
                        help="keep the stop head's gradient out of the rest of the network")
    args = parser.parse_args(argv)

    config = FeatureConfig()
    start = time.perf_counter()
    train_data, teacher_data = split(load(args.dirs, config))
    train_data, selection = held_out(train_data)
    if len(selection):
        validation_data, also = selection, teacher_data
    elif len(teacher_data):
        validation_data, also = teacher_data, None
    else:
        parser.error('no held-out DAgger seeds and no validation episodes (seeds 9000 to '
                     '9004) in the directories')
    chosen_on = 'DAgger held out' if also is not None else 'seeds 9000 to 9004'
    print(f'{len(train_data)} training examples; the epoch chosen on '
          f'{len(validation_data)} ({chosen_on}); loaded in '
          f'{time.perf_counter() - start:.0f} s')
    size = SIZES[args.size]
    model, history = train(train_data, validation_data, size, args.epochs, args.batch,
                           args.lr, args.patience, args.delta, args.device, args.seed,
                           args.drop_velocity, args.mask_velocity, also, args.stop_head,
                           args.stop_weight, args.choose_on, args.detach_stop)
    best = min(history, key=lambda r: r[f'validation_{args.choose_on}'])
    args.out.parent.mkdir(parents=True, exist_ok=True)
    save(args.out.with_suffix('.pt'), model.cpu(), size, config,
         best_epoch=best['epoch'])
    summary = {'size': args.size, 'parameters': parameter_count(model),
               'train_examples': len(train_data),
               'validation_examples': len(validation_data),
               'epoch_chosen_on': 'held_out' if also is not None else 'validation_seeds',
               'train_episodes': len(set(train_data.episode.tolist())),
               'validation_episodes': len(set(validation_data.episode.tolist())),
               'dirs': [str(d) for d in args.dirs],
               'arguments': {k: v for k, v in vars(args).items()
                             if k not in ('dirs', 'out')},
               'best': best, 'history': history}
    args.out.with_suffix('.json').write_text(json.dumps(summary, indent=1))
    print(f'best epoch {best["epoch"]}: validation loss {best["validation_loss"]:.4f}'
          + (f', stop {best["validation_stop_loss"]:.4f}' if args.stop_head else '') + '; '
          f'{parameter_count(model):,} parameters; saved {args.out.with_suffix(".pt")}')


if __name__ == '__main__':
    main()
