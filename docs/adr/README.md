# Architecture decision records

An architecture decision record (ADR) records one design decision: the problem, the
options considered, what was chosen, and what that costs. Code shows what the system
does; an ADR keeps why.

Write an ADR when a choice is hard to reverse or shapes later work, for example the
observation and action format of the policy or a sensor specification. Verification
documents (`docs/verification/`) answer a different question: whether something works.

## How

1. Copy `0000-template.md` to the next number with a short name, e.g.
   `0002-observation-format.md`.
2. Fill it in and open a pull request. The status is "Proposed" until it merges, then
   "Accepted".
3. Do not rewrite an accepted ADR when the decision changes. Write a new one, and set the
   old one's status to "Superseded by NNNN".

## Index

| No. | Title | Status |
|---|---|---|
| 0001 | [Record design decisions as ADRs](0001-record-decisions.md) | Accepted |
| 0002 | [Terrain mesh spacing](0002-terrain-mesh-spacing.md) | Accepted |
| 0003 | [Four-wheel skid steering for the simulation stand-in](0003-skid-steer-stand-in.md) | Steering superseded by 0020 |
| 0004 | [Real terrain: Weasel Trail, Hubbard Brook](0004-real-terrain.md) | Accepted |
| 0005 | [Start the robot flat on the ground](0005-spawn-flat-on-the-ground.md) | Accepted |
| 0006 | [True pose as the state estimate](0006-state-estimate.md) | Accepted |
| 0007 | [Traversability thresholds for the costmap](0007-traversability-thresholds.md) | Partly superseded by 0015 and 0016 |
| 0008 | [Velocity commands through a shared safety filter](0008-action-space.md) | Policy 1's output superseded by 0023 |
| 0009 | [People perception: a geometric detector with a noise model](0009-people-perception.md) | Accepted |
| 0010 | [Terrain in the observation: a coarse costmap around the robot](0010-terrain-observation.md) | Accepted |
| 0011 | [Teacher and baseline: one rule program with different inputs](0011-teacher-and-baseline.md) | Accepted |
| 0012 | [Team scripts: kinematic walkers along the trail](0012-team-scripts.md) | Accepted |
| 0013 | [Episodes and metrics: a fresh start per episode, metrics computed offline](0013-episodes-and-metrics.md) | Accepted |
| 0014 | [Safety filter: terrain and nearby people, interventions counted by cause](0014-safety-filter.md) | Accepted |
| 0015 | [Steep trail: thresholds, cell height and acceleration](0015-steep-trail.md) | Partly superseded by 0016 and 0019 |
| 0016 | [Go2's slope capability: a low center of mass, 35 degrees and terrain memory](0016-go2-slope-capability.md) | Accepted |
| 0017 | [Metric definitions as implemented](0017-metric-definitions.md) | Accepted |
| 0018 | [Rule program: the leader's path, Nav2's controller, rules in priority order](0018-rule-program.md) | Accepted |
| 0019 | [Slope and step against the local slope](0019-local-slope.md) | Accepted |
| 0020 | [Four-wheel steering for the simulation stand-in](0020-swerve-stand-in.md) | Accepted |
| 0021 | [Relative thresholds: margins for non-inferiority](0021-relative-thresholds.md) | Accepted |
| 0022 | [Imitation learning: behavior cloning, then DAgger with the teacher in shadow](0022-imitation-learning.md) | Superseded by 0023 |
| 0023 | [The student plans: imitation at the rule program's output](0023-student-plans.md) | Output superseded by 0025 |
| 0024 | [Lockstep simulation: a fixed perception delay instead of a fast clock](0024-lockstep-simulation.md) | Accepted |
| 0025 | [The student outputs its route as points](0025-student-route-points.md) | Accepted |
| 0026 | [Short routes extended before the controller, for every method](0026-short-routes-extended.md) | Rejected |
| 0027 | [A DAgger round aimed at close following](0027-close-following-round.md) | Accepted; its check failed |
| 0028 | [The student's past frames in the present robot frame](0028-frames-in-present-robot-frame.md) | Accepted; its check failed |
| 0029 | [The stand class on the moved frames alone](0029-stand-class-on-the-frames.md) | Accepted; its check failed |
