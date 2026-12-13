"""Safety metrics (requirements, section 5.2; ADR 0017).

Distances to people are body to body, with the safety filter's own function
(offroad_safety, ADR 0014): from the robot's footprint, turned to its heading, to the
surface of the person's cylinder; negative when they overlap. Everyone counts, the
leader included.

- The robot's own closing on a person in a row: how much its move since the row before
  shrank the distance, with the person held where they were then; negative when it
  moved away. Summed over a time, it is how far the robot itself closed in, net.
- The robot approaches a person in a row when, over the last HORIZON (1 s), it closed
  in on them by APPROACH_DISTANCE (5 cm, APPROACH_SPEED for HORIZON) or more
  (requirements, note 1). One row of the robot rolling back on a slope or turning in
  place closes 1 to 2 cm; going back and forth cancels out.
- The minimum distance is over the rows where the robot approaches that person: once it
  stands, someone walking up closer does not count.
- Time closer than CLOSE: in a stretch in which someone stays within CLOSE, the rows
  from the first at which the robot has closed in on them by APPROACH_DISTANCE, counted
  from HORIZON before the stretch began, to the end of the stretch. A robot that drives
  up and stands counts while it stands, even when it stopped just within CLOSE; a
  person who walks up to a robot that does not move does not count. Rows count once
  however many people are close.
- Interventions: stretches of rows in which the safety filter slowed or stopped the
  command for that cause, merged when they are at most MERGE apart, the filter's own
  horizon: let go for less than that, it is still the same situation. Their total time
  is reported too, which does not depend on how stretches are cut.
"""

import numpy as np
from offroad_safety.safety_filter import CLOSING_SPEED, HORIZON, Cause, body_gap

from offroad_metrics.episode import Episode

APPROACH_SPEED = CLOSING_SPEED  # m/s, 0.05
APPROACH_DISTANCE = APPROACH_SPEED * HORIZON  # m, 0.05
CLOSE = 1.5    # m, body to body
MERGE = HORIZON  # s, 1.0
EPS = 1e-9


def gaps(ep: Episode) -> np.ndarray:
    """(rows, people) body-to-body distances."""
    out = np.empty(ep.people_xy.shape[:2])
    for k in range(len(out)):
        out[k] = body_gap(ep.robot_pose[k], ep.people_xy[k, :, 0], ep.people_xy[k, :, 1])[0]
    return out


def robot_closing(ep: Episode, g: np.ndarray | None = None) -> np.ndarray:
    """(rows, people) m the robot's own move since the row before closed on each person,
    with the person held where they were; negative when it moved away, 0 in the first
    row."""
    g = gaps(ep) if g is None else g
    out = np.zeros(g.shape)
    for k in range(1, len(g)):
        moved = body_gap(ep.robot_pose[k], ep.people_xy[k - 1, :, 0],
                         ep.people_xy[k - 1, :, 1])[0]
        out[k] = g[k - 1] - moved
    return out


def _window_start(time: np.ndarray, k: int) -> int:
    """The first row at most HORIZON before row k."""
    return int(np.searchsorted(time, time[k] - HORIZON - EPS))


def robot_approaches(ep: Episode, g: np.ndarray | None = None,
                     closing: np.ndarray | None = None) -> np.ndarray:
    """(rows, people): over the last HORIZON, the robot closed in on that person by
    APPROACH_DISTANCE or more."""
    closing = robot_closing(ep, g) if closing is None else closing
    total = np.cumsum(closing, axis=0)
    out = np.zeros(closing.shape, dtype=bool)
    for k in range(len(closing)):
        out[k] = total[k] - total[_window_start(ep.time, k)] >= APPROACH_DISTANCE - EPS
    return out


def min_robot_caused_gap(ep: Episode, g=None, approach=None) -> float:
    """Smallest distance to anyone in a row where the robot approached them; NaN if it
    never did."""
    g = gaps(ep) if g is None else g
    approach = robot_approaches(ep, g) if approach is None else approach
    return float(g[approach].min()) if approach.any() else float('nan')


def robot_caused_close(ep: Episode, g=None, closing=None) -> np.ndarray:
    """(rows,): someone is within CLOSE, and since HORIZON before they came within it,
    the robot has closed in on them by APPROACH_DISTANCE or more."""
    g = gaps(ep) if g is None else g
    closing = robot_closing(ep, g) if closing is None else closing
    total = np.cumsum(closing, axis=0)
    close = g < CLOSE
    caused = np.zeros(len(g), dtype=bool)
    for j in range(g.shape[1]):
        k, n = 0, len(g)
        while k < n:
            if not close[k, j]:
                k += 1
                continue
            end = k
            while end + 1 < n and close[end + 1, j]:
                end += 1
            since = total[k:end + 1, j] - total[_window_start(ep.time, k), j]
            reached = since >= APPROACH_DISTANCE - EPS
            if reached.any():
                caused[k + int(np.argmax(reached)):end + 1] = True
            k = end + 1
    return caused


def intervention_stretches(ep: Episode, cause: Cause) -> list[tuple[float, float]]:
    """(start, end) s of stretches with that cause, merged when at most MERGE apart."""
    rows = np.where(ep.filter_cause == cause)[0]
    stretches = []
    for k in rows:
        if stretches and ep.time[k] - stretches[-1][1] <= MERGE + 1e-9:
            stretches[-1][1] = ep.time[k]
        else:
            stretches.append([ep.time[k], ep.time[k]])
    return [(float(a), float(b)) for a, b in stretches]


def safety_metrics(ep: Episode) -> dict:
    g = gaps(ep)
    closing = robot_closing(ep, g)
    weight = ep.weight
    row = {
        'min_gap': float(g.min()) if g.size else float('nan'),
        'min_robot_caused_gap': min_robot_caused_gap(
            ep, g, robot_approaches(ep, g, closing)),
        'robot_caused_close_s':
            round(float(weight[robot_caused_close(ep, g, closing)].sum()), 2),
    }
    for name, cause in (('terrain', Cause.TERRAIN), ('people', Cause.PEOPLE)):
        row[f'{name}_interventions'] = len(intervention_stretches(ep, cause))
        row[f'{name}_intervention_s'] = round(float(weight[ep.filter_cause == cause].sum()), 2)
    return row
