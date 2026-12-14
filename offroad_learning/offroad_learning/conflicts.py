"""How often observations close together come with commands far apart (ADR 0022).

    ros2 run offroad_learning measure_conflicts /data/bc

The student sees less than the teacher, so one observation can come with different
commands, and a loss for one mode averages them. Before choosing the loss, this measures
how often it happens. For a sample of examples, it finds the nearest example of another
episode and compares their labels:

- inputs: the vector and the grid, each standardized and weighted so the two count
  equally, projected on their first `dims` principal components;
- close: no farther apart than two consecutive rows of one episode typically are (their
  median distance), that is, as alike as the same moment 0.1 s later;
- conflict: labels apart by more than `far` in the scaled units (-1 to 1), linear or
  angular; 0.5 is 0.375 m/s or 0.75 rad/s.

For reference, the same is measured between consecutive rows: how often the teacher
itself jumps that much in 0.1 s. Conflicts well above it point to several modes.
"""

import argparse

import numpy as np

from offroad_learning.dataset import Data, load
from offroad_learning.features import FeatureConfig


def embed(data: Data, dims: int = 32, rng=None, fit_rows: int = 20000) -> np.ndarray:
    """(N, dims): standardized inputs, each part weighted by 1 / sqrt(its size), on the
    principal components of a sample."""
    rng = np.random.default_rng(rng)
    parts = []
    for x in (data.vector, data.grid.reshape(len(data), -1)):
        x = x.astype(np.float32)
        std = x.std(axis=0)
        x = (x - x.mean(axis=0)) / np.where(std > 1e-6, std, 1.0)
        parts.append(x / np.sqrt(x.shape[1]))
    x = np.concatenate(parts, axis=1)
    sample = x[rng.choice(len(x), min(fit_rows, len(x)), replace=False)]
    _, _, vt = np.linalg.svd(sample - sample.mean(axis=0), full_matrices=False)
    return (x - sample.mean(axis=0)) @ vt[:dims].T


def nearest_other_episode(z: np.ndarray, episode: np.ndarray, queries: np.ndarray,
                          chunk: int = 64) -> tuple[np.ndarray, np.ndarray]:
    """For each query row, the nearest row of another episode and its distance."""
    squared = (z ** 2).sum(axis=1)
    index = np.empty(len(queries), dtype=np.int64)
    distance = np.empty(len(queries))
    for start in range(0, len(queries), chunk):
        q = queries[start:start + chunk]
        d = squared[q][:, None] + squared[None, :] - 2.0 * z[q] @ z.T
        d[episode[q][:, None] == episode[None, :]] = np.inf
        j = np.argmin(d, axis=1)
        index[start:start + chunk] = j
        distance[start:start + chunk] = np.sqrt(np.maximum(d[np.arange(len(q)), j], 0.0))
    return index, distance


def consecutive(data: Data) -> tuple[np.ndarray, np.ndarray]:
    """(a, b): pairs of examples one row apart in the same episode."""
    a = np.flatnonzero((data.episode[1:] == data.episode[:-1])
                       & (data.row[1:] == data.row[:-1] + 1))
    return a, a + 1


def measure(data: Data, queries: int = 5000, dims: int = 32, far: float = 0.5,
            rng=0) -> dict:
    rng = np.random.default_rng(rng)
    z = embed(data, dims, rng)
    a, b = consecutive(data)
    close = float(np.median(np.linalg.norm(z[a] - z[b], axis=1)))
    jump = np.abs(data.label[a] - data.label[b]) > far
    q = rng.choice(len(data), min(queries, len(data)), replace=False)
    j, distance = nearest_other_episode(z, data.episode, q)
    near = distance <= close
    apart = np.abs(data.label[q] - data.label[j]) > far
    scenario = data.scenario
    by_scenario = {}
    for s in sorted(set(scenario[q])):
        m = near & (scenario[q] == s)
        by_scenario[s] = (int(m.sum()), _rate(apart[m]))
    return {'queries': len(q), 'close': close, 'close_pairs': int(near.sum()),
            'conflicts': _rate(apart[near]), 'reference': _rate(jump),
            'by_scenario': by_scenario}


def _rate(apart: np.ndarray) -> tuple[float, float, float]:
    """(linear, angular, either) fraction of pairs apart."""
    if len(apart) == 0:
        return (float('nan'),) * 3
    return (float(apart[:, 0].mean()), float(apart[:, 1].mean()),
            float(apart.any(axis=1).mean()))


def report(result: dict, far: float) -> str:
    def rates(r):
        return f'linear {r[0]:.3f}, angular {r[1]:.3f}, either {r[2]:.3f}'
    lines = [f'{result["queries"]} examples; close: within {result["close"]:.3f}, the '
             'median distance between consecutive rows',
             f'close pairs from other episodes: {result["close_pairs"]}',
             f'labels apart by more than {far} (scaled) among them: '
             f'{rates(result["conflicts"])}',
             f'reference, consecutive rows of one episode: {rates(result["reference"])}',
             'by scenario (close pairs; rates):']
    lines += [f'  {s}: {n}; {rates(r)}' for s, (n, r) in result['by_scenario'].items()]
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('dirs', nargs='+', help='directories of recorded episodes')
    parser.add_argument('--queries', type=int, default=5000)
    parser.add_argument('--dims', type=int, default=32)
    parser.add_argument('--far', type=float, default=0.5)
    args = parser.parse_args(argv)
    data = load(args.dirs, FeatureConfig())
    print(f'{len(data)} examples from {len(data.episodes)} episodes; left out: '
          + ', '.join(f'{k} {v}' for k, v in data.excluded.items()))
    print(report(measure(data, args.queries, args.dims, args.far), args.far))


if __name__ == '__main__':
    main()
