"""Smoothness metrics (requirements, section 5.2; ADR 0017), from the robot's true motion.

- RMS jerk: the second time derivative of the true linear velocity, by finite
  differences over the rows, never across a gap between rows; the root mean square over
  the rows, each weighted by the time it stands for.
- Steering reversals per minute: the true angular velocity goes from above REVERSAL to
  below -REVERSAL or back; in between, within REVERSAL, it keeps the last side, so
  noise around zero is not a reversal.
"""

import numpy as np

from offroad_metrics.episode import Episode

REVERSAL = 0.1  # rad/s


def jerk(ep: Episode) -> np.ndarray:
    """(rows,) m/s^3; NaN in runs of fewer than 3 rows."""
    out = np.full(len(ep.time), np.nan)
    for seg in ep.segments():
        t, v = ep.time[seg], ep.robot_speed[seg]
        if len(t) >= 3:
            out[seg] = np.gradient(np.gradient(v, t), t)
    return out


def rms_jerk(ep: Episode) -> float:
    j, w = jerk(ep), ep.weight
    ok = ~np.isnan(j)
    return float(np.sqrt(np.sum(w[ok] * j[ok] ** 2) / w[ok].sum())) if w[ok].sum() > 0 \
        else float('nan')


def steering_reversals(ep: Episode) -> int:
    side, count = 0, 0
    for w in ep.robot_turn:
        now = 1 if w > REVERSAL else -1 if w < -REVERSAL else 0
        if now and side and now != side:
            count += 1
        side = now or side
    return count


def smoothness_metrics(ep: Episode) -> dict:
    minutes = ep.duration / 60.0
    reversals = steering_reversals(ep)
    return {
        'rms_jerk': rms_jerk(ep),
        'steering_reversals': reversals,
        'reversals_per_min': reversals / minutes if minutes > 0 else float('nan'),
    }
