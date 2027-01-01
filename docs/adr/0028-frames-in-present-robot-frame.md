# 0028. The student's past frames in the present robot frame

Status: Accepted; its check failed (the note of 2026-12-28)
Date: 2026-12-28

Amends ADR 0022's input: the leader's and the members' positions in the frames of
`features.py`. 0022's other decisions hold, as do ADR 0023's, 0025's and 0027's.

## Context

Round 7 (ADR 0027, note of 2026-12-28) cut the reversals on the 22 close-following
episodes for all three seeds, but lost correct stops: 9 to 5 of 11 for seed 0, 10 to 6
for seed 2. In the lost stops the robot stands 9 to 10 m behind the stopped leader for 2
to 6 s, then creeps at 0.05 to 0.15 m/s at the deadline. The stand class does not fire.

The class has been weak from the start, for every model. On the validation seeds
(s4_dev_teacher, the teacher's own states) 61 % of the teacher's stand rows have the
leader stopped or waiting after a walk, and there the class's recall at 0.5 is 10 to
30 %, half of the rows under 0.1. With the leader stopped within 20 m, the teacher
stands on every row and the robot is already still on 98 %, yet at 10 to 12 m all four
models tried (round 7's three, f30_r5_s2) have 0 % recall. A lower threshold gains 2 to
10 points (the rule fixed in NOTES before the sweep chose 0.35); most of those rows are
far below any threshold.

Two checks found why:

- **The class is not short of capacity.** The same network trained on the class alone,
  its gradient through the whole network, recalled 99 % of the stops on training
  episodes (s4_bc) and 14 % on the validation seeds. It fitted the training episodes
  instead of a rule.
- **The input holds the stop only as exact stillness.** Each frame gives the leader and
  the members as they were seen, relative to the robot at that time. With the robot
  still and the leader stopped, the 5 frames over 2 s are the same to the millimetre; a
  hand rule (spread under 5 mm, range under 20 m) recalls 93 % of the leader-stopped
  stands with 0.02 % false stands. But with the robot following, its frames move with
  it: on rows moving over 0.2 m/s the spread is 0.07 m at the 10th percentile, so a
  robot following at the leader's pace looks almost like both standing. And once the
  robot creeps at 0.05 to 0.15 m/s, its spread is 0.1 to 0.3 m and the stillness is
  gone, as in the lost stops.

The robot's own velocity was left out of the input on purpose (ADR 0022 and 0023: a
network copies it). With it out, nothing in the frames tells the leader's motion from
the robot's. The rule program reads the leader's state from the script; the baseline
judges it from the leader's velocity, the beacon and the robot's odometry
(`leader_mode.py`: stopped after 1 s under 0.1 m/s). Both see the leader's own motion;
the student does not.

Data and scripts: `offroad_data/stage4/NOTES.md` and `analysis/` (stand_missed,
stand_leader_stop, stand_probe, leader_input), 2026-12-28.

## Options and decisions

### What the frames hold

- **A. The past frames in the present robot frame:** each past frame's positions moved
  into the robot's frame of the present row, with the odometry of both rows. A stopped
  leader has the same position in every frame, however the robot moves; a walking one
  shows where it went.
- **B. A and the frames as now, side by side.**
- **C. No frames: a velocity of the leader**, from the odometry by differences, in the
  robot's frame, as the baseline judges it.

**A.** It gives the leader's own motion and not the robot's. B gives the robot's back by
the difference of the two (its own displacement over 2 s), the copycat problem again. C
keeps one number of what A keeps 2 s of, and a velocity's thresholds and hysteresis
would be decisions of their own.

### Which positions

- **A. The leader's and the members' (x, y), in every past frame.** A member slot not
  detected stays as it is: its (x, y) are 0, and the flags say so.
- **B. The leader's only.**

**A.** The stands with someone within 2 m (20 % of the stand rows, recall 46 to 53 %)
turn on people's own motion too: yielding, a member walking back. With B the members'
frames would still give the robot's displacement against the leader's, and the input
would mix two conventions.

### Noise

The moved frames of a stopped leader are again exactly the same: a simulator's
stillness that real perception would not give.

- **A. No noise now.** One change, so that the closed loop's result is the frames'; the
  noise is left to the external-validity experiments, as a known issue.
- **B. Position noise in training** of a few centimetres, so that the network learns
  "about still".

**A.** Moved, a stopped leader and a walking one differ by about 2 m over 2 s, not by
centimetres, so the network should not need the exact stillness, and whether it learns
the rule is seen offline: training recall against validation recall (the probe's 99 %
against 14 %). How much noise is right needs the external-validity experiments.

### When it has worked

Fixed before anything runs.

1. **Offline:** features recomputed from the recordings, the student trained as round 7
   (its data, seeds 0 to 2, 30 epochs, `--last`, route floor 0.4, shuffled members). It
   passes if, on the validation seeds at 0.5, all three recall 70 % or more of the
   leader-stopped stand rows with 2 % or fewer false stands on all moving rows. The
   route's and the bearing's errors are reported. If it fails, stop and discuss; no
   closed loop.
2. **Closed loop, the 22:** round 7's criterion (ADR 0027, note of 2026-12-28)
   unchanged, against the floor and shuffle student of the same seed: the reversals'
   CI below 0 for 2 seeds of 3, and correct stops, stuck and blocking not worse. Round 7
   is reported beside it, to see this change's own effect.

70 % and 2 % come from the hand rule (93 %, 0.02 %) and the models' 10 to 30 %. The
closed loop is not compared with round 7: round 7 failed on stops, and "better than
round 7" could pass with stops still under round 5's.

### Fairness

This is the student's own input, not the execution layer, so it is not applied to the
other methods. It gives the student the kind of thing the baseline already reads (the
leader's motion apart from the robot's), from the same odometry. The motivation, the
lost stops on the 22 confirmation episodes, is disclosed here; the thresholds above were
set before any run.

## Decision

The past frames of the student's input hold the leader's and the members' positions in
the present robot frame, moved by the odometry of the rows; undetected slots unchanged;
no noise. The setting is saved with the model (`FeatureConfig`), so older models load
and run as they were. The recorder's `robot_pose` is the latest `/odom` at each
observation, as the student node's pose is, so training and driving move the frames
alike. It has worked if both checks above pass.

## Consequences

- `features.py`: the frames moved by a pose per row; `dataset.py` passes the recorded
  poses; `student_node.py` keeps the poses beside its history. Tests for the move (a
  still leader seen from a moving robot gives equal frames) and for training and the
  node building the same input.
- The container's offroad_learning is rebuilt; about 1 hour offline, then 1.5 for the
  22 with three models.
- If the offline check fails, the input lacks something else, or the network still
  fits episodes: discussed then.
- Exact stillness in the moved frames is the simulator's; the external-validity
  experiments must test it with noise.

## Note of 2026-12-28: the offline check failed

Implemented as decided (uncommitted): `FeatureConfig.ego_frames`, off by default,
`train.py --ego-frames`, the node keeping a pose beside each observation; tests for the
move, for undetected slots, for nothing changed when off, and for the node and a
recording giving the same input. The training data's 1,303 recordings have no pose
missing, so no row is left out: a missing pose is refused.

Round 7's data and settings with the moved frames, on the validation seeds at 0.5:

| Seed | Recall, leader stopped | False stands | Round 7's recall |
|---|---|---|---|
| 0 | 77.0 % | 0.87 % | 18.1 % |
| 1 | 66.5 % | 0.85 % | 28.6 % |
| 2 | 71.0 % | 0.73 % | 18.1 % |

Seed 1 is under 70 %: **the check fails**, and the closed loop is not run. The recall
is three to four times round 7's for every seed, the false stands no higher; on the
training episodes (s4_bc) 87 to 89 %, against round 7's 36 to 49 %. The route's errors
are as before. What follows is decided apart.
