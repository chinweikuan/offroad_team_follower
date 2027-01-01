# 0029. The stand class on the moved frames alone

Status: Accepted; its check failed (the note of 2026-12-31)
Date: 2026-12-31

Amends the stand class of ADR 0023 (kept by 0025): its input and its layers. The route,
the speed limit, the frames of ADR 0028 and the checks of 0028 are kept.

## Context

The stand class has been one linear layer on the regression's last hidden layer, its
gradient stopped there (ADR 0022, note of 2026-12-15): trained with a shared gradient,
it had made the regression worse. ADR 0028 moved the past frames into the present robot
frame; its offline check failed by one seed (recall on the validation seeds'
leader-stopped stand rows 77.0 / 66.5 / 71.0 %, against 70 % for all three; note of
2026-12-28), though 2.3 to 4.3 times round 7's (18.1 / 28.6 / 18.1 %).

What limits it now, from offline probes on round 7's data
(`offroad_data/stage4/NOTES.md`, 2026-12-28 to 12-31; each read by a rule written before
it ran). The first row is round 7 s0 with the moved frames, 30 epochs; the others are
probes of 10 epochs, the last two small MLPs (64, 64) with the member slots unshuffled:

| Stand class on | Leader stopped | All stands | False | s4_bc, leader stopped |
|---|---|---|---|---|
| the hidden layer, detached | 77.0 % | 71.9 % | 0.87 % | 88.4 % |
| the whole input, gradient through all | 62.1 % | 65.9 % | 0.43 % | 98.2 % |
| the leader's 5 frames (10 numbers) | 95.5 % | 79.1 % | 0.28 % | |
| the 5 frames, leader and members (85) | 91.5 % | 85.5 % | 0.59 % | 95.9 % |

The more of the input the class sees, the more it fits the training episodes (98 %
there, 62 % on new seeds): the terrain grid and the path differ in every episode, and
the leader's stops are few (on the validation seeds, once an episode in S2 and S5,
briefly in S6). On the frames alone it learns the rule, a person standing still in every
frame, and generalizes.

An audit of the frames (same notes, 2026-12-31) asked what of the teacher's script state
they can tell: the leader stopped or waiting 87 %, walking back 74 %, a member resting
55 %, overtaking 72 %, the teacher's stand 89 % (5 frames over 2 s). The misses are at
each state's start (from 5 s on, the leader's two states are 91 %): the teacher reads a
state the moment the script sets it, positions show a stop only once the person has
stood a while. A resting member is often out of sight. A longer history (10 frames over
4.5 s) added 4 to 6 points for the members and lost 3 at the leader's stops. That part
of the gap to the teacher no input of positions removes.

## Options and decisions

### What the stand class sees

- **A. Its own branch on the moved frames, leader and members:** a small MLP (64, 64)
  on the frames' standardized numbers (5 x 17), apart from the regression.
- **B. Its own branch on the leader's frames only** (10 numbers).
- **C. As now, with regularization** (dropout, weight decay) against the fitting.

**A.** It recalls the leader's stops nearly as well as B (91.5 against 95.5 %) and the
other stands better (85.5 against 79.1 % in all), where people near the robot matter.
The rule written before the frames probe chose it. C keeps the input that lets it fit,
and how much regularization is a guess.

### How it is trained

The same cross-entropy on every row, weighted as before; the branch shares no layer
with the regression, so it cannot change it, as ADR 0022's note wanted. The member
slots are shuffled as for the rest (`--shuffle-members`). Older checkpoints load with
the class as it was (`Size.stand_frames` empty).

### When it has worked

ADR 0028's checks, unchanged and fixed before any run: offline, all three seeds 70 % or
more of the validation seeds' leader-stopped stand rows at 0.5, false stands 2 % or
fewer on all moving rows; then the 22 in closed loop by round 7's criterion against the
floor and shuffle student of the same seed. This is a new attempt at them; 0028's
failed check stays recorded.

## Decision

The stand class is a small MLP (64, 64) of its own on the moved frames (leader and
members), apart from the regression; trained as before, round 7's data and settings with
`--ego-frames`, seeds 0 to 2. It has worked if ADR 0028's two checks pass.

## Consequences

- `model.py`: `Size.stand_frames`, the branch's widths, empty for the linear layer as
  before; `train.py --stand-branch`. Tests: older checkpoints load and act as before;
  the regression's gradient does not reach the branch, nor the class's the regression.
- About 40 minutes of training, then the offline check; 1.5 hours for the 22.
- The student's gap to the teacher at each state's start, and with members resting, is
  inherent to its inputs: a known limit, reported with Phase 3's results.

## Note of 2026-12-31: the checks' results

Offline, on the validation seeds at 0.5: leader-stopped recall 96.8 / 95.6 / 96.9 %,
false stands 0.53 / 0.45 / 0.45 %; on the training episodes (s4_bc) 96.6 / 95.9 /
96.6 %, so not memorized. The regression is identical to ADR 0028's models. It passes.

The 22 in closed loop, against the floor and shuffle student of the same seed (all 66
episodes ended by time, none by timeout):

| Seed | Reversals a minute | Difference (CI) | Correct stops | Stuck | Blocking |
|---|---|---|---|---|---|
| 0 | 27.35 -> 6.69 | -20.66 (-27.98, -14.13) | 9 -> 11 of 11 | 1 -> 0 | 0 -> 1 |
| 1 | 24.14 -> 4.32 | -19.82 (-23.84, -15.74) | 10 -> 11 | 0 -> 0 | 2 -> 1 |
| 2 | 22.69 -> 5.87 | -16.82 (-19.97, -13.79) | 10 -> 11 | 0 -> 0 | 0 -> 1 |

Against round 7, reported: reversals 11.93 / 8.75 / 11.32 -> 6.69 / 4.32 / 5.87 a
minute, intervals wholly below 0; correct stops 5 / 10 / 6 -> 11 of 11.

The reversals fall for all three seeds and every stop is right, but blocking rises from
0 to 1 for seeds 0 and 2 (one stretch over 3 s each; compare_methods marks it worse, as
round 7's rise was read): **the criterion fails, seed 1 alone meets it.** Blocking's
total time, short stretches included, falls for all three. Phase 3 stops here; its
results are written up with this as the last attempt.

Data: `offroad_data/stage4/NOTES.md`, 2026-12-31.
