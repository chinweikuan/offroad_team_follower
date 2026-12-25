"""The network and its training; skipped where PyTorch is not installed (colcon's
system Python), run in the offroad_ml environment and the container's /opt/ml."""

import numpy as np
import pytest

torch = pytest.importorskip('torch')

from offroad_learning.dataset import Data  # noqa: E402
from offroad_learning.features import VELOCITY, FeatureConfig, vector_size  # noqa: E402
from offroad_learning.model import (MAX_SPEED, SIZES, Policy, Size, act,  # noqa: E402
                                    load, parameter_count, save)
from offroad_learning.route_labels import OUTPUTS, POINTS, ROUTE, SPEED  # noqa: E402
from offroad_learning.train import Tensors, evaluate, losses, train  # noqa: E402

D = vector_size(FeatureConfig())


def data(n=2048, seed=0, episodes=8, standing_label=np.nan):
    """The route a fixed function of the input: its length from the vector's third
    number, its bend from a cell ahead on the left against one on the right, the speed
    from the fourth number; standing where the third is below -1 (about 16%), its route
    `standing_label` (NaN, as recorded) and its speed 0."""
    rng = np.random.default_rng(seed)
    vector = rng.normal(size=(n, D)).astype(np.float32)
    grid = rng.random((n, 2, 16, 16)).astype(np.float16)
    stand = vector[:, 2] < -1.0
    length = 4.0 + 2.0 * np.tanh(vector[:, 2])
    bend = 1.5 * (grid[:, 0, 12, 4] - grid[:, 0, 12, 11]).astype(np.float32)
    at = np.arange(1, POINTS + 1) / POINTS
    label = np.empty((n, len(OUTPUTS)), dtype=np.float32)
    label[:, ROUTE] = np.stack([length[:, None] * at, bend[:, None] * at ** 2],
                               axis=2).reshape(n, -1)
    label[:, SPEED] = 0.6 + 0.3 * np.tanh(vector[:, 3])
    label[stand, ROUTE], label[stand, SPEED] = standing_label, 0.0
    episode = (np.arange(n) * episodes // n).astype(np.int32)
    return Data(grid, vector, label, episode, np.arange(n, dtype=np.int32),
                [{'scenario': 'S1', 'seed': e} for e in range(episodes)],
                stand=stand, label_lag=np.zeros(n, dtype=np.float32))


def parts(d, test=6):
    return d.subset(d.episode < test), d.subset(d.episode >= test)


def test_sizes():
    counts = {name: parameter_count(Policy(D, size)) for name, size in SIZES.items()}
    assert counts['half'] < counts['default'] < counts['double']
    assert 100_000 < counts['default'] < 200_000


def test_statistics_standardize_the_inputs_and_labels():
    d = data()
    model = Policy(D)
    model.set_statistics(d.vector, d.label[~d.stand])
    label = torch.as_tensor(d.label[~d.stand])
    standardized = model.standardize(label)
    assert standardized.mean(0) == pytest.approx(torch.zeros(len(OUTPUTS)), abs=1e-4)
    assert standardized.std(0) == pytest.approx(torch.ones(len(OUTPUTS)), abs=1e-3)
    assert model.label(standardized) == pytest.approx(label, abs=1e-5)


def test_a_constant_input_keeps_a_spread_of_one():
    model = Policy(D)
    model.set_statistics(np.zeros((10, D), dtype=np.float32),
                         np.zeros((10, len(OUTPUTS))))
    assert (model.vector_std == 1).all() and (model.label_std == 1).all()


def test_training_learns_and_keeps_the_best_epoch():
    fit, test = parts(data(n=4096))
    model, history = train(fit, test, Size(), epochs=10, batch=64, device='cpu',
                           log=lambda _: None)
    losses = [r['validation_loss'] for r in history]
    assert min(losses) < 0.5 * losses[0]
    assert all(np.isfinite(losses))               # standing rows' NaN routes are not used
    assert history[-1]['validation_route_m'] < history[0]['validation_route_m']
    best = evaluate(model, Tensors(test, 'cpu'))['loss']
    assert best == pytest.approx(min(losses), rel=1e-4)


def test_held_out_data_is_reported_and_does_not_choose_the_epoch():
    fit, test = parts(data(n=1024))
    far = parts(data(n=1024, seed=1))[1]
    common = dict(epochs=4, batch=64, device='cpu', log=lambda _: None)
    _, alone = train(fit, test, Size(), **common)
    _, both = train(fit, test, Size(), held_out_data=far, **common)
    assert all(np.isfinite(r['held_out_loss']) for r in both)
    assert [r['validation_loss'] for r in both] == [r['validation_loss'] for r in alone]


def test_early_stopping():
    fit, test = parts(data(n=512))
    _, history = train(fit, test, Size(), epochs=50, batch=64, lr=0.05, patience=2,
                       device='cpu', log=lambda _: None)
    best = min(range(len(history)), key=lambda i: history[i]['validation_loss'])
    assert len(history) == best + 1 + 2


def test_last_runs_every_epoch_and_keeps_the_last():
    fit, test = parts(data(n=512))
    model, history = train(fit, test, Size(), epochs=8, batch=64, lr=0.05, patience=1,
                           last=True, device='cpu', log=lambda _: None)
    assert len(history) == 8
    assert evaluate(model, Tensors(test, 'cpu'))['loss'] == pytest.approx(
        history[-1]['validation_loss'])


def test_the_stand_class_learns_the_stands():
    fit, test = parts(data(n=4096))
    _, history = train(fit, test, Size(), epochs=10, batch=64, device='cpu',
                       log=lambda _: None)
    best = min(history, key=lambda r: r['validation_loss'])
    assert best['validation_stand_recall'] > 0.7 and best['validation_stand_false'] < 0.1


def test_the_stand_class_leaves_the_decision_as_without_it():
    fit, test = parts(data(n=1024))
    common = {'epochs': 2, 'batch': 64, 'device': 'cpu', 'log': lambda _: None}
    alone, _ = train(fit, test, Size(), stand_weight=0.0, **common)
    both, _ = train(fit, test, Size(), stand_weight=1.0, **common)
    grid, vector = torch.as_tensor(test.grid[:8]).float(), torch.as_tensor(test.vector[:8])
    with torch.no_grad():
        assert both(grid, vector)[0] == pytest.approx(alone(grid, vector)[0], abs=1e-5)


@pytest.mark.parametrize('device', ['cpu', 'mps'])
def test_a_batch_of_stands_only_trains_the_stand_class_alone(device):
    if device == 'mps' and not torch.backends.mps.is_available():
        pytest.skip('no MPS')
    d = data(n=64)
    model = Policy(D, Size(), True)
    model.set_statistics(d.vector, d.label[~d.stand])
    model.to(device)
    i = int(np.argmax(d.stand))   # one standing row, as an epoch's last batch can be
    grid, vector, label, stand = Tensors(d, device).batch(torch.arange(i, i + 1))
    decision, standing, _, _ = losses(model, grid, vector, label, stand, 1.0)
    (decision + standing).backward()
    assert decision.item() == 0.0 and np.isfinite(standing.item())


def test_the_route_and_speed_learn_only_from_moving_rows():
    common = {'epochs': 2, 'batch': 64, 'device': 'cpu', 'log': lambda _: None}
    zero, _ = train(*parts(data(n=1024)), Size(), **common)
    far, _ = train(*parts(data(n=1024, standing_label=100.0)), Size(), **common)
    d = data(n=16)
    grid, vector = torch.as_tensor(d.grid).float(), torch.as_tensor(d.vector)
    with torch.no_grad():
        assert far(grid, vector)[0] == pytest.approx(zero(grid, vector)[0], abs=1e-5)


def test_the_loss_weighs_the_route_and_the_speed_as_one_each():
    model = Policy(D)
    model.eval()
    d = data(n=4)
    grid, vector = torch.as_tensor(d.grid).float(), torch.as_tensor(d.vector)
    with torch.no_grad():
        output = model(grid, vector)[0]
    moving = torch.zeros(4)
    # Labels one standardized unit from the output in every coordinate (Huber 0.5), and
    # the speed exact: the loss is the route's mean, 0.5 a row.
    label = model.label(output + 1.0)
    label[:, SPEED] = model.label(output)[:, SPEED]
    with torch.no_grad():
        route_only = losses(model, grid, vector, label, moving, 1.0)[0]
    assert route_only.item() == pytest.approx(4 * 0.5, rel=1e-4)
    label = model.label(output)
    label[:, SPEED] = model.label(output + 1.0)[:, SPEED]
    with torch.no_grad():
        speed_only = losses(model, grid, vector, label, moving, 1.0)[0]
    assert speed_only.item() == pytest.approx(4 * 0.5, rel=1e-4)


def test_the_velocity_is_dropped_by_default():
    d = data(n=16)
    model = Policy(D)
    model.set_statistics(d.vector, d.label[~d.stand])
    model.eval()
    grid, vector = d.grid[0].astype(np.float32), d.vector[0].copy()
    before = act(model, grid, vector)[0]
    vector[VELOCITY] = [0.9, -0.5]
    assert act(model, grid, vector)[0] == pytest.approx(before, abs=1e-6)
    assert not Policy(D, drop_velocity=False).dropped.any()


def test_a_checkpoint_gives_the_same_decisions(tmp_path):
    d = data(n=64)
    model = Policy(D, SIZES['half'])
    model.set_statistics(d.vector, d.label[~d.stand])
    model.eval()
    save(tmp_path / 'p.pt', model, SIZES['half'], FeatureConfig(), best_epoch=3)
    loaded, config, saved = load(tmp_path / 'p.pt')
    assert config == FeatureConfig() and saved['best_epoch'] == 3
    for k in range(3):
        grid = d.grid[k].astype(np.float32)
        a, b = act(loaded, grid, d.vector[k]), act(model, grid, d.vector[k])
        assert a[0] == pytest.approx(b[0], abs=1e-6) and a[1] == pytest.approx(b[1])
        assert a[2] == pytest.approx(b[2])


def test_a_checkpoint_of_another_output_is_refused(tmp_path):
    torch.save({'state_dict': {}, 'size': {}, 'config': {}, 'vector': D}, tmp_path / 'p.pt')
    with pytest.raises(ValueError, match='not a checkpoint'):
        load(tmp_path / 'p.pt')


def test_act_gives_the_points_and_stands_or_keeps_the_speed_within_limits():
    d = data(n=16)
    model = Policy(D)
    model.set_statistics(d.vector, d.label[~d.stand])
    model.label_std.fill_(100.0)                  # outputs far beyond the limits
    model.eval()
    grid, vector = d.grid[0].astype(np.float32), d.vector[0]
    points, speed, p = act(model, grid, vector, stand_threshold=1.0)
    assert points.shape == (POINTS, 2) and 0.0 <= speed <= MAX_SPEED and 0 < p < 1
    assert act(model, grid, vector, stand_threshold=0.0)[1] == 0.0
