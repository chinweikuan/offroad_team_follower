# 0022. Imitation learning: behavior cloning, then DAgger with the teacher in shadow

Status: Superseded by 0023
Date: 2026-12-13

## Context

The robot senses the team partly and with noise: it misses people out of view, does not
know where members are heading, and its terrain map has gaps. With everything known,
rules decide well: that is the teacher (ADR 0011). The hard part is deciding without
seeing clearly. The baseline runs the same rules on the robot's own sensing, filling
the gaps by hand (memory of people out of sight, constant-velocity prediction,
hysteresis on the leader's stops), and does worse. As only the inputs differ, the gap
is what missing information costs: in phase 2.f, 4.1 steering reversals a minute
against 0.23, and 1.9 s of blocking per run against 1.2 (ADR 0021).

The teacher cannot be deployed: a real robot has none of what it uses. Only the
baseline's sensing can be, so the aim is to come as close to the teacher as possible
with it. The student imitates the teacher from its own observations, and so must infer
from its history what the teacher knew: the part the baseline does by hand, learned
here from data.

**Why imitation first, not reinforcement learning.** With a teacher that answers at any
time, learning is supervised: stable, and about 800 episodes suffice (ADR 0013).
Reinforcement learning from nothing typically needs millions of steps or more for a
long, partly observed task with several aims; Gazebo runs about 350 000 an hour. A
random policy tips over or gets stuck long before it finds how to follow, and a reward
is easily gamed: a robot that never moves never comes too close.

**Why DAgger.** Behavior cloning alone compounds errors: in states the teacher never
visited, the student has no example of how to recover. DAgger (Ross et al., 2011) lets
the student drive and asks the teacher what it would do in each state reached; the rule
program answers in any state, in shadow mode (ADR 0018).

**What imitation cannot do, and what comes next.** Imitation is bounded by its teacher,
whose behavior is hand-written. Going beyond it needs a reward: residual reinforcement
learning in phase 5, which starts from the student and corrects it, exploring near a
policy that already works, with far fewer samples and less danger. AlphaGo learned from
human games before playing itself, and language models are tuned on examples before
learning from feedback, in the same order.

**How the results read.** The teacher-baseline gap is what missing information costs;
how much of it the student closes is what learning recovers from partial sensing;
whether residual RL passes the teacher is whether learning goes beyond hand-written
rules. The student learns to infer; residual RL learns the behavior itself.

Policy 1 learns from the privileged teacher (ADR 0011) with the student's sensing: the
observation of ADR 0010 and the people the detector sees (ADR 0009), never the teacher's
true positions, intent or perfect map. The teacher answers in shadow mode, its command
recorded but not sent (ADR 0018). Training runs on the Mac with MPS and the policy runs
in the container on the CPU at 10 Hz (phase 0.4). Training uses seeds 0 to 9999 and
scenarios S1 to S6; S7 and the testing seeds, 100000 and up, are not touched before the
evaluation (requirements, section 6).

The network, its training and DAgger's aggregation are written by CWK; the data, the
policy's node and the batches around them by Claude. (Changed: Claude writes all of
phase 3; see the note of 2026-12-14.)

## Options and decisions

### What the student remembers

The observation (layout version 1) holds only the present: the robot's motion, the
leader from the beacon, the detected members and the terrain grid. The rule program
uses much of the past: the baseline follows the leader's path, breadcrumbs from the
beacon and the robot's short-term motion over the last 30 to 60 s (ADR 0018), measures
distance along it, differences people's positions over 1 s for their velocities, and
remembers people out of sight. A student with only the present cuts bends toward the
leader.

- **A. The last few frames**, leader and members, a few seconds. Simple, no hidden state
  for BC, DAgger or RL; but no memory of where the leader turned 30 s ago.
- **B. A, and the leader's path**: the baseline's breadcrumbs in the robot's frame,
  resampled every 1 m ahead of and behind the robot. It is sensing the baseline already
  has, from the beacon and short-term motion: not a planner's path, which ADR 0010 left
  out because a good result could not then be credited to learning.
- **C. A recurrent network** (GRU) that learns its own memory. 60 s at 10 Hz is 600
  steps, hard to learn from this much data, and BC, DAgger and RL must then carry the
  hidden state.

**B.** The constraint on the student is the information a real robot has (ADR 0006),
the same as the baseline's, so that a better result comes from learning, not from more
information. It is not a constraint on features: without the path the student would be
at a disadvantage the baseline does not have. The observation's layout becomes version
2. The robot's own velocity is given for the present only: with its past, behavior
cloning learns to repeat its last command (the copycat problem, Wen et al., 2020).

How many frames and path points is set from the recorded data. The recorder keeps the
breadcrumbs as they are, not only the resampled points, so these can change without
running the episodes again.

### The terrain grid

The grid is 512 of the observation's numbers (16 x 16 cells, two channels), the rest
about 100.

- **A. Flattened, into the MLP.** It has no notion that cells are neighbors: a steep
  edge is learned anew in each place, and the terrain drowns the rest.
- **B. A small CNN** compresses the grid to 32 to 64 numbers, joined with the rest
  before the MLP. The same weights at every place; fewer parameters, less data.
- **C. Hand-made summaries**, such as the highest cost per sector ahead. Smallest, but
  it chooses for the network what matters.

**B.** Flattened against a CNN, on the same data, is a cheap ablation if time allows.

### The network's size

**Set while training, within limits.** The policy's p99 latency on the container's CPU
is at most 10 ms, measured when it is deployed. The start: a CNN of two layers (16 and
32 channels) to 64 numbers, and an MLP of two layers of 256, about 100 000 parameters.
Two or three sizes are compared by their offline validation loss; the choice and its
numbers are added to this record. Fixing a size now would be a guess.

### Labels and loss

The labels are the teacher's commands before the safety filter (ADR 0014). The student
sees less than the teacher, so one observation can come with different commands: a
member just out of sight that the teacher passes on the left in one episode and on the
right in another. A mean of them drives straight on.

- **A. Clipped, scaled, mean squared error.** Simplest; it averages such commands, and
  the teacher's jumps when a rule switches weigh heavily.
- **B. Clipped, scaled, Huber loss**, and first measure how often observations close
  together come with commands far apart.
- **C. A loss for several modes**: commands as classes of a grid, or a mixture density
  network. Right for "left or right, not between", but more to build, and which mode to
  follow must then be chosen.

**B.** Labels are clipped to the robot's limits, -0.5 to 1.0 m/s and -1.5 to 1.5 rad/s
(the teacher asked for up to 1.04 m/s in shadow, ADR 0018), and each is divided by its
range. If the measurement shows many such conflicts, C; the data stays the same.

### Behavior cloning's data

Split by seed, never by row: rows of one episode are nearly the same, so a split by row
validates on what was trained. Validation is a fixed block of seeds, 9000 to 9004 in
each of S1 to S6 (30 episodes), the same for every round.

- **A. 60 episodes**, 10 per scenario: the whole loop runs early, but too few for BC.
- **B. 60 episodes first, to run the whole loop, then 300**, 50 per scenario (about 2
  hours, about 700 000 rows). The 60 are part of the 300.
- **C. 600 at once**: leaves DAgger about 200 of the roughly 800 estimated, and a fault
  found late means collecting them again.

**B.** BC uses seeds 0 to 49 of each scenario.

### DAgger

- **A. Round 0 is BC (the teacher drives, beta 1); from round 1 the student drives
  (beta 0), the teacher in shadow; 5 rounds at most, about 100 episodes each** (17 seeds
  per scenario, 102 episodes; round r uses seeds 1000 r to 1000 r + 16). Ross et al.
  found this simplest schedule works well in practice, and it needs only what exists.
- **B. Beta falling over the rounds**, 0.5, 0.25, 0: a node picks the teacher's or the
  student's command at every step, so the robot is driven by commands alternating
  between the two, and the states recorded are of neither.
- **C. 2 rounds of 250.** DAgger's strength is finding the student's own mistakes
  again and again; two rounds waste it.

**A.** The data of every round is kept, and each round trains on all of it. If the
first student mostly ends its episodes stuck or tipped over, a mixing node is
reconsidered then. The safety filter keeps a poor student from people and lethal
terrain.

### Judging a round

- **A. Offline validation loss only.** Seconds, but it measures imitation on the
  states the data's driver visited; a student can imitate well there and still drift
  off when it drives.
- **B. Offline loss, and the student driving the validation seeds.** Each round the
  student drives the 30 validation episodes, with the teacher in shadow, and
  `compare_methods` compares it with the previous round, the teacher and the baseline,
  which drive the same seeds once.
- **C. The testing seeds each round.** Choosing on the test is tuning on it; the
  requirements freeze the split.

**B.** The two answer different questions:

- the offline validation loss chooses the epoch (early stopping) and the network's size,
  and checks the training: a loss much worse than the previous round's is a fault to fix
  before driving;
- driving decides when to stop and which round goes to the evaluation: at least 3
  rounds; then stop when a round is clearly better (ADR 0021) than the one before in no
  metric; at most 5. The round chosen is the best on validation, not always the last;
- together they tell what is wrong: a low loss with poor driving is the shift DAgger
  fixes; a high loss with poor driving is a student that cannot learn it (too little in
  the observation, or averaged commands), which DAgger does not fix;
- the validation episodes also give the loss on the student's own states, from the
  teacher's shadow labels. Its gap to the loss on the teacher's states measures the
  distribution shift, round by round. They are never trained on.

## Decision

Policy 1 is a small CNN for the terrain grid and an MLP over it and the rest of the
observation, with a few frames of the leader and members and the leader's path, trained
on the teacher's clipped commands with a Huber loss. Behavior cloning on 300 teacher
episodes, then DAgger: the student drives, the teacher labels in shadow, up to 5 rounds
of about 100 episodes. Each round is judged by its offline loss and by driving 30 fixed
validation episodes; the testing seeds wait for phase 4.

## Consequences

- The observation's layout changes to version 2 (the leader's path and the frames), and
  the recorder keeps the breadcrumbs. Recordings of version 1 are not used for training.
- About 300 + 500 episodes of training data, 30 of validation per round and 60 for the
  teacher and the baseline on them: about 1000 episodes, about 7 hours of batches at
  25 s each, run unattended.
- The closed-loop validation set is used for few decisions: stopping and choosing the
  round. The network's size is chosen by offline loss, so that the 30 episodes are not
  used up. Its choice is still slightly optimistic; the testing seeds and S7 are not.
- **The single trail is the larger risk.** Training, validation and S1 to S7 all run on
  the same section of Weasel Trail. A student can learn where the steep places are
  rather than how to handle them, and look good on S1 to S7. S8, unseen terrain, tests
  this, so it must not be dropped from phase 4 for time.
- Imitation is bounded by the teacher. Beating it is left to learning from a reward:
  residual RL in phase 5, whose core CWK writes too (changed: CWK designs it and Claude
  implements it; see the note of 2026-12-14). The rounds' recordings, with the
  metrics' ground truth, can also serve offline RL if phase 5 needs a fallback.
- The architecture and the loss live in the training code; changing them means
  training again on the same data, until phase 4. After it, the student's evaluation
  must run again.

## Note (2026-12-14)

**Who writes what.** Claude now writes the network, its training and DAgger's
aggregation, so that what is wrong with the approach is found early. For phase 5's
residual RL, CWK decides the design and Claude implements it.

**The network's size.** `default` has 159 378 parameters, not about 100 000 (the vector
is 151 numbers). Its p99 latency was 11.5 ms, over the 10 ms; sizes are still to be
compared.

**Behavior cloning on 300 episodes failed in two ways.**

- *Copycat, from the present velocity alone.* The velocity follows the teacher's last
  command, which changes slowly, so the network learned to repeat it (output moved
  1.02 times the input velocity, median). Offline error 0.008 m/s; driving S1 seed 9000,
  in range 10% of the time against the teacher's 100%. Remedies: leave the velocity out
  (`--drop-velocity`), or hide it in half of each batch while training
  (`--mask-velocity 0.5`, ChauffeurNet's past motion dropout).
- *No turning back.* The teacher's leader is nearly always ahead (|angular| p50 0.003,
  p99 0.097 rad/s). On seed 9000 of S1 to S6 both remedies hardly turned (in range 0.39
  and 0.60, the teacher 0.96). This is the shift DAgger exists for.

## Note (2026-12-15)

**Measuring a change.** Training seeds 0, 1 and 2 on the same data drove in range 0.80,
0.81 and 0.73 of the time; one checkpoint driving the same 30 episodes twice gave 9.8
and 7.1 s too close. A change is therefore judged on two training seeds (each episode
the mean of the two) with a paired bootstrap over the 30 validation episodes. Offline
loss did not rank checkpoints by their driving.

**Changes.**

- *The epoch is chosen on the student's states.* The loss on the validation seeds, the
  teacher's driving, rose as DAgger data grew (round 3 stopped at epoch 1). Each round's
  seed 1000 r + 16 is held out to choose the epoch (`dataset.held_out`).
- *A deadband.* Near a stop a regression outputs near 0, not 0, and the robot crept on.
  The node sends a linear command under 0.05 m/s as 0 (`stop_below`): 3.5 s less too
  close [1.3, 6.2], 1.3 fewer reversals a minute [0.4, 2.1], the rest unchanged.
- *Velocity masked, not dropped.* Rerun as separate lineages, 3 rounds each: in round 3
  masking was in range 0.07 more [0.02, 0.13] and had someone behind 0.12 more [0.04,
  0.21]. Each lineage was collected once.

**The rounds** (velocity masked, means of two seeds, 30 episodes):

| Round | In range | Someone behind | Too close s | People interventions | RMS jerk | Reversals /min | Correct stops |
|---|---|---|---|---|---|---|---|
| 1 | 0.71 | 0.63 | 21.1 | 0.95 | 1.16 | 5.8 | 0.14 |
| 2 | 0.77 | 0.78 | 18.0 | 0.78 | 1.30 | 7.7 | 0.22 |
| 3 | 0.82 | 0.87 | 15.7 | 0.45 | 1.19 | 6.1 | 0.27 |
| 4 | 0.79 | 0.82 | 13.8 | 0.28 | 1.18 | 6.1 | 0.27 |
| 5 | 0.85 | 0.85 | 7.6 | 0.08 | 1.18 | 6.5 | 0.45 |
| 6 | 0.77 | 0.75 | 15.5 | 0.23 | 1.44 | 10.2 | 0.23 |
| Baseline | 0.86 | 0.87 | 0 | 0 | 0.71 | 4.6 | 0.91 |
| Teacher | 0.89 | 0.90 | 0 | 0 | 0.52 | 0.17 | 0.91 |

The stopping rule does not fit. It stops at round 4, clearly better than round 3 in no
metric, yet round 5 then had 6.2 s less too close [1.7, 11.3]; round 6, run past the
limit to check, was worse than round 5 in nearly every metric (in range −0.09 [−0.15,
−0.03]). The rounds differ by about the noise, so the best round on validation is
partly luck, and round 5's numbers are optimistic. Against the baseline, round 5 is not
clearly different in range and someone behind, and clearly worse in the rest.

**What the remaining error is.** A probe: the same training with every person's script
state added to the input. The held-out loss fell only from 0.168 to 0.154 (by half
where the leader walked back, not at all where they waited), so most of the error is
not from judging the leader's mode. Training loss is 0.02 to 0.04 against 0.15 to 0.17
held out.

**Stops.** 10 of round 5's 12 failed stops were at the right distance with the robot
crawling at 0.06 to 0.2 m/s, just over the deadband, while the shadow teacher sent 0:
the teacher's 0 and its walking speeds average to a crawl. The other 2 started 33 m
away; the baseline and the teacher failed them too.

A stop head (`--stop-head`) learns "under 0.05 m/s" as a class by cross-entropy; when
driving, a probability over 0.5 sends 0. Trained with the command it made the command
worse (held-out 0.177 and 0.190 against 0.166 and 0.171). With its gradient stopped
(`--detach-stop`) the command is unchanged, and the head alone gave correct stops 0.68
against 0.45, not clearly [−0.17, +0.59], but in range −0.08 [−0.12, −0.04], reversals
+2.3 a minute [0.9, 3.8] and jerk +0.16 [0.07, 0.26]: it stopped the walking robot 2 to
3% of the time (under 1% without), each time cutting its speed to 0. It stays off by
default.

**Next:** smooth the command at the output (rate limits, hysteresis on stopping), then
the overfitting (size, weight decay, dropout), each judged as above.
