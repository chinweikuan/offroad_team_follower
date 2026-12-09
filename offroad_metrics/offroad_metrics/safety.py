"""Safety metrics (requirements, section 5.2; ADR 0017).

Distances to people are body to body, with the safety filter's own function
(offroad_safety, ADR 0014): from the robot's footprint, turned to its heading, to the
surface of the person's cylinder; negative when they overlap. Everyone counts, the
leader included.

- The robot approaches a person in a row when, with the person held where they were in
  the row before, the robot's move since then shrank the distance faster than
  APPROACH_SPEED (requirements, note 1).
- The minimum distance is over the rows where the robot approaches that person.
- Time closer than CLOSE: in a stretch in which someone stays within CLOSE, the rows
  from the first in which the robot approached them to the end of the stretch. A robot
  that drives up and stands counts while it stands; a person who walks up to a robot
  that does not move does not count. Rows count once however many people are close.
- Interventions: stretches of rows in which the safety filter slowed or stopped the
  command for that cause, merged when they are at most MERGE apart, the filter's own
  horizon: let go for less than that, it is still the same situation. Their total time
  is reported too, which does not depend on how stretches are cut.
"""

import numpy as np
from offroad_safety.safety_filter import CLOSING_SPEED, HORIZON, Cause, body_gap

from offroad_metrics.episode import Episode

APPROACH_SPEED = CLOSING_SPEED  # m/s, 0.05
CLOSE = 1.5    # m, body to body
MERGE = HORIZON  # s, 1.0


def gaps(ep: Episode) -> np.ndarray:
    """(rows, people) body-to-body distances."""
    out = np.empty(ep.people_xy.shape[:2])
    for k in range(len(out)):
        out[k] = body_gap(ep.robot_pose[k], ep.people_xy[k, :, 0], ep.people_xy[k, :, 1])[0]
    return out


def robot_approaches(ep: Episode, g: np.ndarray | None = None) -> np.ndarray:
    """(rows, people): the robot's own move since the row before closed on that person
    faster than APPROACH_SPEED. False in the first row."""
    g = gaps(ep) if g is None else g
    out = np.zeros(g.shape, dtype=bool)
    for k in range(1, len(g)):
        dt = ep.time[k] - ep.time[k - 1]
        moved = body_gap(ep.robot_pose[k], ep.people_xy[k - 1, :, 0],
                         ep.people_xy[k - 1, :, 1])[0]
        out[k] = (g[k - 1] - moved) / dt > APPROACH_SPEED
    return out


def min_robot_caused_gap(ep: Episode, g=None, approach=None) -> float:
    """Smallest distance to anyone in a row where the robot approached them; NaN if it
    never did."""
    g = gaps(ep) if g is None else g
    approach = robot_approaches(ep, g) if approach is None else approach
    return float(g[approach].min()) if approach.any() else float('nan')


def robot_caused_close(ep: Episode, g=None, approach=None) -> np.ndarray:
    """(rows,): someone is within CLOSE, and the robot approached them earlier in the
    same stretch, or in this row."""
    g = gaps(ep) if g is None else g
    approach = robot_approaches(ep, g) if approach is None else approach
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
            first = np.argmax(approach[k:end + 1, j])
            if approach[k + first, j]:
                caused[k + first:end + 1] = True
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
    approach = robot_approaches(ep, g)
    weight = ep.weight
    row = {
        'min_gap': float(g.min()) if g.size else float('nan'),
        'min_robot_caused_gap': min_robot_caused_gap(ep, g, approach),
        'robot_caused_close_s':
            round(float(weight[robot_caused_close(ep, g, approach)].sum()), 2),
    }
    for name, cause in (('terrain', Cause.TERRAIN), ('people', Cause.PEOPLE)):
        row[f'{name}_interventions'] = len(intervention_stretches(ep, cause))
        row[f'{name}_intervention_s'] = round(float(weight[ep.filter_cause == cause].sum()), 2)
    return row
