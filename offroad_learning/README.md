# offroad_learning

The student's training data (ADR 0022): recorded episodes turned into the network's
input and the teacher's commands as labels. Plain numpy, no ROS, so that training runs
on the Mac with the same code the policy node uses in the container.

| Part | Use |
|---|---|
| `features.py` | The input from observations: the terrain grid for the CNN, and a vector of the robot's motion now, 5 frames of the leader and members over 2 s, and 31 points of the leader's path from 5 m behind to 25 m ahead (`FeatureConfig`, saved with the model) |
| `dataset.py` | `load` episodes into arrays, `split` them by seed, `scale` labels and `to_command` |
| `conflicts.py` | `measure_conflicts`: how often alike observations come with commands far apart |

```python
from offroad_learning.dataset import FeatureConfig, load, split

data = load(['/data/bc'], FeatureConfig())
train, validation = split(data)       # validation: seeds 9000 to 9004
train.grid, train.vector, train.label # (N, 2, 16, 16) float16, (N, 151), (N, 2)
```

```bash
ros2 run offroad_learning measure_conflicts /data/bc
```

Each row after the warm-up is an example. Its label is the teacher's command in the
same row, clipped to -0.5 to 1.0 m/s and -1.5 to 1.5 rad/s and scaled to -1 to 1: the
teacher's shadow command when it ran beside another method, or its own command before
the safety filter when it drove. Rows without a label or the leader's path, and rows
whose frames span more than 10% off 2 s, are left out and counted.

Seeds 100000 and up and scenarios S7 and S8 belong to the evaluation and are refused.

## Limits

- The label is the command in the same row, not the next. The teacher computes at 20 Hz
  from its own inputs, so the latest command when an observation arrives is the nearest
  in time: a median 0 to 20 ms before it, the next 76 to 96 ms after (S1 seed 0,
  2026-12-14). The response of a method driven by the observation, the student, does
  arrive in the next row.
- Frames are taken by row, 0.1 s apart. In the pilot, 20 rows spanned 1.96 to 2.08 s in
  98% of rows; a simulation falling further behind is caught by the span check.
- Past frames are each relative to the robot as it was then, as observed; they are not
  moved into the present frame with the robot's motion.
