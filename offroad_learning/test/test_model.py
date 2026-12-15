"""The network and its training; skipped where PyTorch is not installed (colcon's
system Python), run in the offroad_ml environment and the container's /opt/ml."""

import numpy as np
import pytest

torch = pytest.importorskip('torch')

from offroad_learning.dataset import Data, scale, to_command  # noqa: E402
from offroad_learning.features import VELOCITY, FeatureConfig, vector_size  # noqa: E402
from offroad_learning.model import (SIZES, Policy, Size, act, load,  # noqa: E402
                                    parameter_count, save)
from offroad_learning.train import Tensors, evaluate, train  # noqa: E402

D = vector_size(FeatureConfig())


def data(n=2048, seed=0, episodes=8):
    """Labels a fixed function of the input: linear from the vector's first number,
    angular from a cell ahead on the left against one on the right, small as the
    teacher's."""
    rng = np.random.default_rng(seed)
    vector = rng.normal(size=(n, D)).astype(np.float32)
    grid = rng.random((n, 2, 16, 16)).astype(np.float16)
    linear = 0.4 + 0.3 * np.tanh(vector[:, 0])
    angular = 0.05 * (grid[:, 0, 12, 4] - grid[:, 0, 12, 11]).astype(np.float32)
    label = scale(np.stack([linear, angular], axis=1)).astype(np.float32)
    episode = (np.arange(n) * episodes // n).astype(np.int32)
    return Data(grid, vector, label, episode, np.arange(n, dtype=np.int32),
                [{'scenario': 'S1', 'seed': e} for e in range(episodes)])


def test_sizes():
    counts = {name: parameter_count(Policy(D, size)) for name, size in SIZES.items()}
    assert counts['half'] < counts['default'] < counts['double']
    assert 100_000 < counts['default'] < 200_000


def test_statistics_standardize_the_inputs_and_labels():
    d = data()
    model = Policy(D)
    model.set_statistics(d.vector, d.label)
    label = torch.as_tensor(d.label)
    standardized = model.standardize(label)
    assert standardized.mean(0) == pytest.approx(torch.zeros(2), abs=1e-5)
    assert standardized.std(0) == pytest.approx(torch.ones(2), abs=1e-3)
    assert model.label(standardized) == pytest.approx(label, abs=1e-6)


def test_a_constant_input_keeps_a_spread_of_one():
    vector = np.zeros((10, D), dtype=np.float32)
    model = Policy(D)
    model.set_statistics(vector, np.zeros((10, 2)))
    assert (model.vector_std == 1).all() and (model.label_std == 1).all()


def test_training_learns_and_keeps_the_best_epoch():
    d = data(n=4096)
    model, history = train(d.subset(d.episode < 6), d.subset(d.episode >= 6), Size(),
                           epochs=10, batch=64, device='cpu', log=lambda _: None)
    losses = [r['validation_loss'] for r in history]
    assert min(losses) < 0.5 * losses[0]
    best = evaluate(model, Tensors(d.subset(d.episode >= 6), 'cpu'))
    assert best['loss'] == pytest.approx(min(losses), rel=1e-4)


def test_early_stopping():
    d = data(n=512)
    _, history = train(d.subset(d.episode < 6), d.subset(d.episode >= 6), Size(),
                       epochs=50, batch=64, lr=0.05, patience=2, device='cpu',
                       log=lambda _: None)
    best = min(range(len(history)), key=lambda i: history[i]['validation_loss'])
    assert len(history) == best + 1 + 2


def test_a_checkpoint_gives_the_same_commands(tmp_path):
    d = data(n=64)
    model = Policy(D, SIZES['half'])
    model.set_statistics(d.vector, d.label)
    model.eval()
    save(tmp_path / 'p.pt', model, SIZES['half'], FeatureConfig(), best_epoch=3)
    loaded, config, saved = load(tmp_path / 'p.pt')
    assert config == FeatureConfig() and saved['best_epoch'] == 3
    for k in range(3):
        grid = d.grid[k].astype(np.float32)
        assert act(loaded, grid, d.vector[k]) == pytest.approx(
            act(model, grid, d.vector[k]), abs=1e-6)


def test_act_keeps_commands_within_the_limits():
    d = data(n=16)
    model = Policy(D)
    model.set_statistics(d.vector, d.label)
    model.label_std.fill_(100.0)                  # outputs far beyond -1 to 1
    model.eval()
    for k in range(16):
        command = act(model, d.grid[k].astype(np.float32), d.vector[k])
        assert command.shape == (2,)
        assert to_command(scale(command)) == pytest.approx(command)


def test_dropped_velocity_changes_nothing():
    d = data(n=16)
    model = Policy(D, drop_velocity=True)
    model.set_statistics(d.vector, d.label)
    model.eval()
    grid, vector = d.grid[0].astype(np.float32), d.vector[0].copy()
    before = act(model, grid, vector)
    vector[VELOCITY] = [0.9, -0.5]
    assert act(model, grid, vector) == pytest.approx(before, abs=1e-7)
    assert not Policy(D).dropped.any()


def test_masked_velocity_trains():
    d = data(n=1024)
    model, history = train(d.subset(d.episode < 6), d.subset(d.episode >= 6), Size(),
                           epochs=2, batch=64, device='cpu', mask_velocity=0.5,
                           log=lambda _: None)
    assert np.isfinite(history[-1]['validation_loss'])


def test_a_checkpoint_keeps_the_dropped_inputs(tmp_path):
    model = Policy(D, SIZES['half'], drop_velocity=True)
    save(tmp_path / 'p.pt', model, SIZES['half'], FeatureConfig())
    assert load(tmp_path / 'p.pt')[0].dropped[VELOCITY].all()


def test_an_older_checkpoint_loads(tmp_path):
    model = Policy(D, SIZES['half'])
    state = model.state_dict()
    del state['dropped']
    torch.save({'state_dict': state, 'size': {'channels': [8, 16], 'embed': 32,
                                              'hidden': [128, 128]},
                'config': FeatureConfig().to_dict(), 'vector': D}, tmp_path / 'p.pt')
    loaded = load(tmp_path / 'p.pt')[0]
    assert not loaded.dropped.any() and not loaded.stop_head


def test_deadband_stops_a_creeping_command():
    pytest.importorskip('rclpy')
    from offroad_learning.student_node import deadband
    assert deadband((0.02, 0.3), 0.05) == (0.0, 0.3)
    assert deadband((-0.04, 0.0), 0.05) == (0.0, 0.0)
    assert deadband((0.06, -0.1), 0.05) == (0.06, -0.1)
    assert deadband((0.02, 0.3), 0.0) == (0.02, 0.3)


def stopping_data(n=2048, seed=0, episodes=8):
    """The teacher stops (linear 0) where the vector's first number is negative, else
    drives at 0.6 m/s."""
    d = data(n, seed, episodes)
    linear = np.where(d.vector[:, 0] < 0, 0.0, 0.6)
    d.label = scale(np.stack([linear, to_command(d.label)[:, 1]], axis=1)).astype(np.float32)
    return d


def test_the_stop_head_learns_the_stops():
    d = stopping_data(n=4096)
    model, history = train(d.subset(d.episode < 6), d.subset(d.episode >= 6), Size(),
                           epochs=10, batch=64, device='cpu', stop_head=True,
                           log=lambda _: None)
    best = min(history, key=lambda r: r['validation_objective'])
    assert best['validation_stop_recall'] > 0.85 and best['validation_stop_false'] < 0.1
    assert best['validation_objective'] == pytest.approx(
        best['validation_loss'] + best['validation_stop_loss'])
    stop = np.flatnonzero(d.vector[:, 0] < -1.0)[0]
    assert act(model.cpu(), d.grid[stop].astype(np.float32), d.vector[stop])[0] == 0.0


def test_a_checkpoint_keeps_the_stop_head(tmp_path):
    model = Policy(D, SIZES['half'], stop_head=True)
    save(tmp_path / 'p.pt', model, SIZES['half'], FeatureConfig())
    assert load(tmp_path / 'p.pt')[0].stop_head


def test_the_epoch_can_be_chosen_on_the_command_loss_alone():
    d = stopping_data(n=1024)
    _, history = train(d.subset(d.episode < 6), d.subset(d.episode >= 6), Size(),
                       epochs=12, batch=64, lr=0.05, patience=2, device='cpu',
                       stop_head=True, choose_on='loss', log=lambda _: None)
    best = min(range(len(history)), key=lambda i: history[i]['validation_loss'])
    assert len(history) == best + 1 + 2 or len(history) == 12


def test_a_detached_stop_head_leaves_the_command_as_without_it():
    d = stopping_data(n=1024)
    common = {'epochs': 2, 'batch': 64, 'device': 'cpu', 'mask_velocity': 0.5,
              'log': lambda _: None}
    plain, _ = train(d.subset(d.episode < 6), d.subset(d.episode >= 6), Size(), **common)
    both, _ = train(d.subset(d.episode < 6), d.subset(d.episode >= 6), Size(),
                    stop_head=True, detach_stop=True, **common)
    grid, vector = torch.as_tensor(d.grid[:8]).float(), torch.as_tensor(d.vector[:8])
    with torch.no_grad():
        assert both(grid, vector)[:, :2] == pytest.approx(plain(grid, vector), abs=1e-5)


def test_a_checkpoint_with_the_stop_logit_in_the_head_loads(tmp_path):
    model = Policy(D, SIZES['half'], stop_head=True)
    state = model.state_dict()
    last = f'head.{2 * len(SIZES["half"].hidden)}'
    for name in ('weight', 'bias'):
        state[f'{last}.{name}'] = torch.cat([state[f'{last}.{name}'],
                                             state.pop(f'stop.{name}')])
    torch.save({'state_dict': state, 'size': {'channels': [8, 16], 'embed': 32,
                                              'hidden': [128, 128]},
                'config': FeatureConfig().to_dict(), 'vector': D, 'stop_head': True},
               tmp_path / 'p.pt')
    loaded = load(tmp_path / 'p.pt')[0]
    grid, vector = torch.zeros(1, 2, 16, 16), torch.zeros(1, D)
    model.eval()
    with torch.no_grad():
        assert loaded(grid, vector) == pytest.approx(model(grid, vector), abs=1e-6)
