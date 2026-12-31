"""Train Policy 1 (ADR 0023 and 0025) on recorded episodes, on the Mac's GPU: behavior
cloning, and each DAgger round on all the data so far.

Run in the offroad_ml conda environment (tools/ml_smoke/environment.yml):

    PYTHONPATH=offroad_learning python -m offroad_learning.train \
        ~/Developer/offroad_data/bc --out runs/r0_s0 --seed 0

The data is split by seed (dataset.py). The epoch is chosen on the validation seeds (the
teacher's driving, 9000 and up). The DAgger rounds' last seeds (1000 r + 16, the
student's own states; dataset.held_out) are not trained on and only reported: six
episodes a round, they followed one state too closely to choose (ADR 0023, note of
2026-12-19). A best epoch under MIN_EPOCH is a sign of ADR 0022's problem, the teacher's
states drifting from the data's as DAgger data grows: the checkpoint is saved, and the
run exits with status 3 for the choice to be discussed before the checkpoint drives.
With --last, no epoch is chosen: all the epochs run and the last is kept, the validation
seeds only reported (ADR 0023, note of 2026-12-20: DAgger is run both ways to compare).

A hurdle model (model.py). The loss is the Huber loss on the standardized output, on the
rows where the teacher moves: its mean over the route's 30 coordinates plus the speed
limit's, so that the route and the speed count as one each (ADR 0025); with
--route-floor, the route's by 1 / max(its length, the floor), over that weight's training
mean (ADR 0025, note of 2026-12-24); with --shuffle-members, each example's member slots
in a random order, the same in every frame, as the slots carry no meaning (the input's
standardization then alike for every slot; same note); plus the binary
cross-entropy of standing still on every row, weighted by `stand_weight`; the class's
gradient stops at its layer, so it does not change the rest. The epoch is chosen on the
decision's loss alone: chosen on the sum under ADR 0022, a class that overfit in an epoch
or two left the rest undertrained. Adam; the validation numbers after every epoch; the
best epoch's weights are kept, and training stops when it has not improved for
`patience` epochs (early stopping). The robot's own velocity is left out of the input
unless --keep-velocity. With --ego-frames, the past frames are in the present robot
frame (features.py, ADR 0028), saved in the checkpoint's FeatureConfig; with
--stand-branch, the stand class is its own MLP on the frames (model.py, ADR 0029).

Writes <out>.pt, the checkpoint the policy node loads, and <out>.json: the losses per
epoch, the validation errors (the route's points' mean distance from the teacher's and
the farthest point's, in metres, the speed limit's in m/s, and the bearing's of the point
RPP steers to, on short routes and the rest, in degrees), the stand class's recall
and false stands, the sizes and the time taken.
"""

import argparse
import copy
from dataclasses import replace
import json
import sys
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

from offroad_learning.dataset import Data, held_out, load, split
from offroad_learning.features import FeatureConfig, member_orders, vector_size
from offroad_learning.model import SIZES, Policy, Size, parameter_count, route_length, save
from offroad_learning.route_labels import POINTS, ROUTE, SPEED

MIN_EPOCH = 5   # a best epoch under it stops for a discussion (ADR 0023, 2026-12-19)
LOOKAHEAD = 0.8     # m, RPP's lookahead_dist (offroad_control's rpp.yaml), for the bearing
SHORT_ROUTE = 1.0   # m, a route under it counts as short in the bearing's error


def device_default() -> str:
    return 'mps' if torch.backends.mps.is_available() else 'cpu'


class Tensors:
    """A Data on the device: the grid stays float16 there and is widened per batch."""

    def __init__(self, data: Data, device: str):
        self.grid = torch.as_tensor(data.grid, device=device)
        self.vector = torch.as_tensor(data.vector, device=device)
        self.label = torch.as_tensor(data.label, device=device)
        self.stand = torch.as_tensor(data.stand, device=device).float()

    def __len__(self):
        return len(self.label)

    def batch(self, index):
        return (self.grid[index].float(), self.vector[index], self.label[index],
                self.stand[index])


def losses(model: Policy, grid, vector, label, stand, delta: float):
    """(the output's Huber loss summed over moving rows, each row's the mean over the
    route's coordinates plus the speed limit's; the stand class's cross-entropy summed
    over rows; the outputs; the logits)."""
    output, logit = model(grid, vector)
    moving = stand < 0.5
    if moving.any():
        huber = nn.functional.huber_loss(output[moving], model.standardize(label[moving]),
                                         delta=delta, reduction='none')
        route = huber[:, ROUTE].mean(dim=1)
        weight = model.route_weight(label[moving])
        if weight is not None:   # by the route's length (ADR 0025, note of 2026-12-24)
            route = route * weight
        decision = (route + huber[:, SPEED]).sum()
    else:   # a batch of stands only (the last can be one row): on MPS the loss of none fails
        decision = output.sum() * 0.0
    standing = nn.functional.binary_cross_entropy_with_logits(logit, stand, reduction='sum')
    return decision, standing, output, logit


def lookahead_bearing(points: np.ndarray, distance: np.ndarray) -> np.ndarray:
    """(B,) the bearing in rad from the robot of the point `distance` (B,) m along each
    route (B, POINTS, 2) from the robot, or of its end if shorter: where RPP steers."""
    xy = np.concatenate([np.zeros((len(points), 1, 2)), points], axis=1)
    s = np.concatenate([np.zeros((len(points), 1)),
                        np.cumsum(np.linalg.norm(np.diff(xy, axis=1), axis=2), axis=1)],
                       axis=1)
    at = np.minimum(distance, s[:, -1])
    k = np.clip((s < at[:, None]).sum(axis=1), 1, POINTS)   # the segment ending at point k
    rows = np.arange(len(points))
    span = np.maximum(s[rows, k] - s[rows, k - 1], 1e-9)
    f = np.clip((at - s[rows, k - 1]) / span, 0.0, 1.0)[:, None]
    p = xy[rows, k - 1] + f * (xy[rows, k] - xy[rows, k - 1])
    return np.arctan2(p[:, 1], p[:, 0])


@torch.no_grad()
def evaluate(model: Policy, tensors: Tensors, delta: float = 1.0,
             batch: int = 8192) -> dict:
    """On moving rows: the output's loss; the route's error, the mean distance of its
    points from the teacher's (route_m) and of its farthest point (end_m), in metres; the
    speed limit's mean absolute error in m/s; the mean absolute error in degrees of the
    bearing of the point LOOKAHEAD m along the route (its end if shorter), on the
    teacher's routes under SHORT_ROUTE m (bearing_short_deg) and the rest
    (bearing_long_deg). On every row: the stand class's loss, the share of the
    teacher's stands it calls (stand_recall) and of the teacher's moving rows it calls
    standing (stand_false)."""
    model.eval()
    decision = standing = route_m = end_m = speed = 0.0
    moving_rows = 0
    bearing = np.zeros((2, 2))   # [short, long][sum of |error| in deg, rows]
    called = np.zeros((2, 2))   # [the teacher stands][called standing]
    n = len(tensors)
    for i in range(0, n, batch):
        index = torch.arange(i, min(i + batch, n), device=tensors.stand.device)
        grid, vector, label, stand = tensors.batch(index)
        d, s, output, logit = losses(model, grid, vector, label, stand, delta)
        decision, standing = decision + d.item(), standing + s.item()
        moving = stand < 0.5
        if moving.any():
            got, want = model.label(output[moving]), label[moving]
            distance = (got[:, ROUTE] - want[:, ROUTE]).reshape(-1, POINTS, 2).norm(dim=2)
            route_m += distance.mean(dim=1).sum().item()
            end_m += distance[:, -1].sum().item()
            speed += (got[:, SPEED] - want[:, SPEED]).abs().sum().item()
            moving_rows += int(moving.sum())
            want_cpu = want.cpu().double()   # MPS has no float64
            g = got[:, ROUTE].reshape(-1, POINTS, 2).cpu().double().numpy()
            w = want_cpu[:, ROUTE].reshape(-1, POINTS, 2).numpy()
            lengths = route_length(want_cpu).numpy()
            at = np.full(len(w), LOOKAHEAD)
            error = np.degrees(np.abs(np.angle(np.exp(1j * (
                lookahead_bearing(g, at) - lookahead_bearing(w, at))))))
            for j, rows in enumerate((lengths < SHORT_ROUTE, lengths >= SHORT_ROUTE)):
                bearing[j] += (error[rows].sum(), rows.sum())
        np.add.at(called, (stand.long().cpu().numpy(), (logit > 0).long().cpu().numpy()), 1)
    m = max(moving_rows, 1)
    return {'loss': decision / m, 'stand_loss': standing / n, 'route_m': route_m / m,
            'end_m': end_m / m, 'mae_speed': speed / m,
            'bearing_short_deg': bearing[0, 0] / max(bearing[0, 1], 1),
            'bearing_long_deg': bearing[1, 0] / max(bearing[1, 1], 1),
            'short_share': bearing[0, 1] / m,
            'stand_recall': called[1, 1] / max(called[1].sum(), 1),
            'stand_false': called[0, 1] / max(called[0].sum(), 1)}


def train(train_data: Data, validation_data: Data, size: Size, epochs: int = 30,
          batch: int = 1024, lr: float = 1e-3, patience: int = 5, delta: float = 1.0,
          device: str | None = None, seed: int = 0, drop_velocity: bool = True,
          stand_weight: float = 1.0, held_out_data: Data | None = None, last: bool = False,
          route_floor: float = 0.0, shuffle_members: bool = False, log=print):
    """(model with the best epoch's weights, history: one dict per epoch). The epoch is
    chosen on validation_data's decision loss; held_out_data is only measured, as
    `held_out_*`. With `last`, every epoch runs and the last one's weights are kept.
    route_floor > 0 weights each route's loss by its length (model.py). shuffle_members
    gives every example its members in a random order (features.member_orders)."""
    device = device or device_default()
    torch.manual_seed(seed)
    model = Policy(vector_size(train_data.config), size, drop_velocity,
                   train_data.config.frames)
    orders = member_orders(train_data.config) if shuffle_members else None
    model.set_statistics(train_data.vector, train_data.label[~train_data.stand],
                         route_floor, orders)
    model.to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=lr)
    training, validation = Tensors(train_data, device), Tensors(validation_data, device)
    other = (Tensors(held_out_data, device)
             if held_out_data is not None and len(held_out_data) else None)
    generator = torch.Generator(device='cpu').manual_seed(seed)
    if orders is not None:   # its own generator: the batches are as without it
        shuffler = torch.Generator(device='cpu').manual_seed(seed)
        orders = torch.as_tensor(orders, device=device)
    best, best_loss, waited, history = None, float('inf'), 0, []
    for epoch in range(1, epochs + 1):
        start = time.perf_counter()
        model.train()
        order = torch.randperm(len(training), generator=generator).to(device)
        total = 0.0
        for i in range(0, len(training), batch):
            index = order[i:i + batch]
            grid, vector, label, stand = training.batch(index)
            if orders is not None:
                pick = torch.randint(len(orders), (len(index),), generator=shuffler)
                vector = vector.gather(1, orders[pick.to(device)])
            decision, standing, _, _ = losses(model, grid, vector, label, stand, delta)
            loss = (decision + stand_weight * standing) / len(index)
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            total += loss.item() * len(index)
        row = {'epoch': epoch, 'train_loss': total / len(training),
               **{f'validation_{k}': v
                  for k, v in evaluate(model, validation, delta).items()},
               'seconds': time.perf_counter() - start}
        if other is not None:
            row.update({f'held_out_{k}': v
                        for k, v in evaluate(model, other, delta).items()})
        history.append(row)
        log(f'epoch {epoch}: train {row["train_loss"]:.4f}, validation '
            f'{row["validation_loss"]:.4f} (route {row["validation_route_m"]:.2f} m, end '
            f'{row["validation_end_m"]:.2f} m, speed '
            f'{row["validation_mae_speed"]:.3f} m/s, bearing short '
            f'{row["validation_bearing_short_deg"]:.1f} long '
            f'{row["validation_bearing_long_deg"]:.1f} deg), stand '
            f'{row["validation_stand_loss"]:.4f} (recall '
            f'{row["validation_stand_recall"]:.2f}, false '
            f'{row["validation_stand_false"]:.3f})'
            + (f', held out {row["held_out_loss"]:.4f} (route '
               f'{row["held_out_route_m"]:.2f} m, recall '
               f'{row["held_out_stand_recall"]:.2f})' if other is not None else '')
            + f', {row["seconds"]:.1f} s')
        if last:
            continue
        if row['validation_loss'] < best_loss:
            best, best_loss, waited = copy.deepcopy(model.state_dict()), \
                row['validation_loss'], 0
        else:
            waited += 1
            if waited >= patience:
                break
    if not last:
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
    parser.add_argument('--keep-velocity', action='store_true',
                        help="give the network the robot's own velocity (ADR 0023: not)")
    parser.add_argument('--stand-weight', type=float, default=1.0,
                        help="the stand class's cross-entropy weight in the loss")
    parser.add_argument('--last', action='store_true',
                        help='run every epoch and keep the last; choose none (ADR 0023)')
    parser.add_argument('--route-floor', type=float, default=0.0,
                        help="weight each route's loss by 1 / max(its length, this) in m; "
                             '0 for none (ADR 0025, note of 2026-12-24)')
    parser.add_argument('--shuffle-members', action='store_true',
                        help="give every example its members' slots in a random order "
                             '(ADR 0025, note of 2026-12-24)')
    parser.add_argument('--ego-frames', action='store_true',
                        help='the past frames in the present robot frame (ADR 0028)')
    parser.add_argument('--stand-branch', action='store_true',
                        help="the stand class's own MLP (64, 64) on the frames (ADR 0029)")
    args = parser.parse_args(argv)

    config = FeatureConfig(ego_frames=args.ego_frames)
    start = time.perf_counter()
    data = load(args.dirs, config)
    train_data, teacher_data = split(data)
    train_data, held_out_data = held_out(train_data)
    validation_data = teacher_data
    if not len(validation_data):
        parser.error('no validation episodes (seeds 9000 and up) in the directories')
    print(f'{len(train_data)} training examples; the epoch chosen on '
          f'{len(validation_data)} (validation seeds); {len(held_out_data)} held out; '
          f'loaded in '
          f'{time.perf_counter() - start:.0f} s; label lag |p99| '
          f'{1000 * np.percentile(np.abs(train_data.label_lag), 99):.0f} ms')
    size = SIZES[args.size]
    if args.stand_branch:
        size = replace(size, stand_frames=(64, 64))
    model, history = train(train_data, validation_data, size, args.epochs, args.batch,
                           args.lr, args.patience, args.delta, args.device, args.seed,
                           not args.keep_velocity, args.stand_weight, held_out_data,
                           args.last, args.route_floor, args.shuffle_members)
    best = history[-1] if args.last else min(history, key=lambda r: r['validation_loss'])
    args.out.parent.mkdir(parents=True, exist_ok=True)
    save(args.out.with_suffix('.pt'), model.cpu(), size, config,
         best_epoch=best['epoch'])
    summary = {'size': args.size, 'stand_frames': list(size.stand_frames),
               'parameters': parameter_count(model),
               'train_examples': len(train_data),
               'validation_examples': len(validation_data),
               'epoch_chosen_on': 'last' if args.last else 'validation_seeds',
               'held_out_examples': len(held_out_data),
               'too_early': not args.last and best['epoch'] < MIN_EPOCH,
               'train_episodes': len(set(train_data.episode.tolist())),
               'validation_episodes': len(set(validation_data.episode.tolist())),
               'stand_share': float(train_data.stand.mean()),
               'excluded': {k: int(v) for k, v in data.excluded.items()},
               'dirs': [str(d) for d in args.dirs],
               'arguments': {k: v for k, v in vars(args).items()
                             if k not in ('dirs', 'out')},
               'best': best, 'history': history}
    args.out.with_suffix('.json').write_text(json.dumps(summary, indent=1))
    kept = 'last' if args.last else 'best'
    print(f'{kept} epoch {best["epoch"]}: validation loss {best["validation_loss"]:.4f}, '
          f'stand recall {best["validation_stand_recall"]:.2f}, false '
          f'{best["validation_stand_false"]:.3f}; {parameter_count(model):,} parameters; '
          f'saved {args.out.with_suffix(".pt")}')
    if not args.last and best['epoch'] < MIN_EPOCH:
        print(f'best epoch {best["epoch"]} is under {MIN_EPOCH}: discuss the choice before '
              'this checkpoint drives (ADR 0023, note of 2026-12-19)', file=sys.stderr)
        sys.exit(3)


if __name__ == '__main__':
    main()
