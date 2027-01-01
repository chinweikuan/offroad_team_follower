# offroad_learning

The student (ADR 0023 and 0025): recorded episodes turned into the network's input and
the teacher's route as labels, the network and its training, and the node that drives
with it. The data part is plain numpy, no ROS, so that training runs on the Mac with the
same code the node uses in the container; the network needs PyTorch (the offroad_ml
environment on the Mac, /opt/ml in the container).

| Part | Use |
|---|---|
| `features.py` | The input from observations: the terrain grid for the CNN, and a vector of the robot's motion now, 5 frames of the leader and members over 2 s, and 31 points of the leader's path from 5 m behind to 25 m ahead (`FeatureConfig`, saved with the model); `member_orders`, the vector's columns for every order of the member slots; with `ego_frames`, each past frame's leader and detected members moved into the robot's present frame by the recorded pose (`in_present_frame`) |
| `route_labels.py` | The output: a route as 15 points in the robot's frame, evenly along it from the robot to its end, and a speed limit; from a recorded route (`label_of`) and back to a route for the controller (`route_from`) |
| `dataset.py` | `load` episodes into arrays, `split` them by seed, `held_out` the DAgger rounds' last seeds (reported, not trained on) |
| `conflicts.py` | `measure_conflicts`: how often alike observations come with labels far apart (ADR 0022) |
| `model.py` | `Policy`: a CNN for the grid and an MLP over it and the vector, 31 outputs and a detached class for standing still (a hurdle model), or with `Size.stand_frames` a small MLP of its own on the frames alone; sizes `half`, `default`, `double`; `save`, `load`, `act` |
| `train.py` | Training on the Mac's GPU: Huber loss on standardized outputs of moving rows, the route's mean and the speed's counting one each, and the stand class's cross-entropy; Adam, early stopping, the epoch chosen on the validation seeds (exit 3 if under 5), or with `--last` every epoch run and the last kept; `--route-floor L` weights each route's loss by 1 / max(its length, L); `--shuffle-members` gives each example its members' slots in a random order; `--ego-frames` moves the past frames into the present robot frame (ADR 0028); `--stand-branch` gives the stand class a (64, 64) MLP on the frames (ADR 0029); reports the bearing error of the point RPP steers to, on short routes and the rest; writes `<out>.pt` and `<out>.json` |
| `student_node.py` | `student`: `/observation` to a route and a speed limit for the baseline's RPP controller, on the CPU; `oracle:=true` passes on the shadow teacher's route through the same 15 points; logs its latency |

```python
from offroad_learning.dataset import FeatureConfig, load, split

data = load(['/data/bc'], FeatureConfig())
train, validation = split(data)       # validation: seeds 9000 to 9999
train.grid, train.vector, train.label # (N, 2, 16, 16) float16, (N, 151), (N, 31)
train.stand                           # (N,) bool: the teacher stands still
```

```bash
ros2 run offroad_learning measure_conflicts /data/bc

# on the Mac, in offroad_ml
PYTHONPATH=offroad_learning python -m offroad_learning.train \
    ~/Developer/offroad_data/stage4/s4_bc --out runs/bc_s0 --seed 0

# in the container: the student drives, the teacher labels in shadow (a DAgger round)
ros2 run offroad_episode run_episodes --scenarios S1 S2 S3 S4 S5 S6 --seeds 1000-1016 \
    --out /tmp/dagger_r1 --method student \
    --launch-args model:=/tmp/models/bc_s0.pt teacher_shadow:=true lockstep:=true
```

A DAgger round is a batch like this one; the next round trains on all the directories so
far, the teacher's and the student's: `dataset.load` takes the shadow teacher's route as
the label wherever the student drove.

Each row after the warm-up is an example. Its label is the teacher's route nearest in
time (in lockstep, the row's own), put in the robot's frame of the row and taken at 15
points, and the speed limit of the same decision; where the teacher stands still, the
points are empty and the class says stand. Rows without a label or the leader's path,
whose frames span more than 10% off 2 s, or whose moving route is under 0.25 m, are left
out and counted.

Seeds 100000 and up and scenarios S7 and S8 belong to the evaluation and are refused.

## Limits of ADR 0022

Found with the student of ADR 0022, which output velocity commands; what they teach is
kept in ADR 0023.

- The label is the command in the same row, not the next. The teacher computes at 20 Hz
  from its own inputs, so the latest command when an observation arrives is the nearest
  in time: a median 0 to 20 ms before it, the next 76 to 96 ms after (S1 seed 0,
  2026-12-14). The response of a method driven by the observation, the student, does
  arrive in the next row.
- Frames are taken by row, 0.1 s apart. In the pilot, 20 rows spanned 1.96 to 2.08 s in
  98% of rows; a simulation falling further behind is caught by the span check.
- Past frames are each relative to the robot as it was then, as observed; they are not
  moved into the present frame with the robot's motion.
- **Copycat** (2026-12-14, BC on 300 teacher episodes). Given the robot's present
  velocity, the network learned to repeat it: on validation rows, setting the input
  velocity to 0.2 or 0.6 m/s moved its command by 1.02 times as much (median), and the
  same for the angular velocity. Its validation error was 0.008 m/s, yet driving it
  kept doing whatever it was doing. `--drop-velocity` leaves the velocity out;
  `--mask-velocity P` hides it in a fraction P of the training examples (`model.py`).
- **A regression crawls where it should stop** (2026-12-15). The teacher's 0 and its
  walking speeds in like states average to 0.06 to 0.2 m/s, just over what counts as
  stopped: 10 of round 5's 12 failed stops. The deadband catches the slower part. The
  stop head (`--stop-head --detach-stop`) catches more, but stops the walking robot
  2 to 3% of the time and cuts its speed to 0 at once (ADR 0022, note of 2026-12-15).
- **One training seed is not a result.** Seeds 0, 1 and 2 on the same data drove in
  range 0.80, 0.81 and 0.73 of the time; the same checkpoint run twice differed by 2.7 s
  too close. Compare two seeds with a paired bootstrap (`offroad_metrics`).
- **Behavior cloning does not learn to turn back.** In the teacher's data the leader is
  nearly always ahead (|angular command| p50 0.003, p99 0.097 rad/s), so a student that
  drifts off has no example of recovering: without its velocity, with the leader moved
  6 m sideways it slowed or reversed but did not turn. This is what DAgger is for.
