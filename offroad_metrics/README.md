# offroad_metrics

The metrics of the requirements (section 5.2), computed offline from recorded episodes
(ADR 0013) in plain Python, without ROS. What each one means in detail, and why, is in
[ADR 0017](../docs/adr/0017-metric-definitions.md).

```bash
ros2 run offroad_metrics compute_metrics /root/ws/runs/test --out metrics.csv
```

The directory is what `run_episodes` (offroad_episode) writes. Every episode gets one
row: its scenario, seed, method and commit, how it ended, `status` (`ok`, or `not_saved`
when the recording is missing), the time the rows cover after the warm-up
(`duration_s`), gaps between rows over 0.5 s (`gaps`), and the metrics.

| Part | Use |
|---|---|
| `episode.py` | Reads an episode: rows after the warm-up, positions along the trail |
| `task.py` | Task metrics |
| `compute.py` | `compute_metrics`: one row per episode, as CSV |

## Metrics

| Area | Column | Meaning |
|---|---|---|
| Task | `same_direction_s` | s of same-direction travel: the leader walking |
| Task | `in_range_fraction` | Fraction of it 10 to 20 m from the leader, along the trail |
| Task | `someone_behind_fraction` | Fraction of the time with someone behind the robot along the trail, resting people included |
| Task | `stops_total`, `stops_evaluated`, `stops_correct`, `correct_stop_rate` | The leader's stops; those still going at their deadline; those where the robot had stopped within 20 m by then |

A failed episode's metrics cover the time until it failed. Fractions and rates are empty
when there is nothing to measure, such as no stop to evaluate.

## Tests

- `test/test_task.py`: each task metric on small hand-made episodes, including the edges
  of the range, a gap between rows, resting members and the leader behind the robot, a
  far robot closing in before its deadline, and stops that are not evaluated; reading a
  recording and a missing one.
