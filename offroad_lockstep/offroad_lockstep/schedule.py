"""The order of work in one lockstep step (ADR 0024), without ROS, so it can be tested.

Gazebo stands paused at the end of step k, at simulated time k * STEP, while the nodes
do that step's work, group after group: a group starts once every node of the group
before has reported done, so each node reads what the groups before it wrote at this
time. The stages of a group do not read each other's output and run at once. Then the
coordinator steps Gazebo to the next step.

Most nodes work every 0.1 s, on the even steps (GRID); the controller every step; the
team moves the people half a period ahead, on the odd steps (HALF), so the camera
renders them where the team will say they are at the next even step. The coordinator
ticks every stage, also those whose nodes work on a message (the terrain map on clouds,
the safety filter on commands): a node that reported on the message itself would report
at its own clock's time, which may not have reached the step's. The terrain map is made
beside the steps and published on its 'perception' tick a fixed delay after its cloud.
"""

from dataclasses import dataclass

STEP = 0.05  # s of simulated time per step
STEPS_PER_PERIOD = 2  # the 0.1 s period of the sensors and the 10 Hz nodes

GRID, HALF, EVERY = 'grid', 'half', 'every'


@dataclass(frozen=True)
class Stage:
    name: str
    when: str  # GRID, HALF or EVERY
    group: int  # stages of a group run at once, groups in order


STAGES = (
    Stage('perception', GRID, 1),    # terrain map: the map of the delay ago
    Stage('people', GRID, 1),        # team: the people's positions now
    Stage('detect', GRID, 2),        # people detector: people, the robot's pose
    Stage('teacher_map', GRID, 2),   # the teacher's terrain map: people, DEM
    Stage('obs_costmap', GRID, 2),   # the observation's costmap: terrain map
    Stage('observe', GRID, 3),       # observation builder: all of the above
    Stage('decide', GRID, 4),        # rule program or student
    Stage('control', EVERY, 5),      # controller: the decision, its costmap
    Stage('move_people', HALF, 5),   # team: the people's next positions, in Gazebo
    Stage('filter', EVERY, 6),       # safety filter: the controller's command
    Stage('record', GRID, 7),        # episode recorder: the step's command
    Stage('monitor', GRID, 7),       # episode monitor
)
NAMES = tuple(s.name for s in STAGES)


def step_index(seconds: float) -> int:
    """The step whose end is at `seconds` of simulated time."""
    return round(seconds / STEP)


def due(stage: Stage, step: int) -> bool:
    if stage.when == EVERY:
        return True
    on_grid = step % STEPS_PER_PERIOD == 0
    return on_grid if stage.when == GRID else not on_grid


def parse_participants(entries) -> dict[str, list[str]]:
    """{stage: [node names]} from 'stage=/node/name' strings, in stage order."""
    out = {name: [] for name in NAMES}
    for entry in entries:
        stage, sep, node = entry.partition('=')
        if not sep or stage not in out or not node:
            raise ValueError(f'participant {entry!r}: expected <stage>=<node>, stage in '
                             f'{NAMES}')
        out[stage].append(node)
    return {stage: nodes for stage, nodes in out.items() if nodes}


def plan(step: int, participants: dict[str, list[str]]) -> list[list[Stage]]:
    """The groups of stages to run at `step`, in order: the due stages with nodes."""
    groups = {}
    for s in STAGES:
        if s.name in participants and due(s, step):
            groups.setdefault(s.group, []).append(s)
    return [groups[g] for g in sorted(groups)]
