"""Step-response metrics used to check the requirements."""
import math
import numpy as np


def step_metrics(t, y, start, target, t_step=0.0, band=math.radians(2.0)):
    """Metrics for a step from `start` to `target` beginning at t_step.

    rise_time:      10% to 90% of the step (s)
    overshoot_pct:  how far past the target, as % of the step size
    settling_time:  time after t_step until y stays within +/- band of target (s)
    final_error:    |y - target| at the end (rad)
    """
    t = np.asarray(t)
    y = np.asarray(y)
    m = t >= t_step
    t, y = t[m] - t_step, y[m]
    size = target - start
    frac = (y - start) / size if size != 0 else np.zeros_like(y)

    def first_cross(level):
        idx = np.argmax(frac >= level)
        return t[idx] if frac[idx] >= level else math.nan

    rise = first_cross(0.9) - first_cross(0.1)
    overshoot = max(0.0, (np.max(frac) - 1.0) * 100.0) if size != 0 else 0.0
    outside = np.abs(y - target) > band
    if not outside.any():
        settle = 0.0
    elif outside[-1]:
        settle = math.nan  # never settled
    else:
        settle = t[np.nonzero(outside)[0][-1] + 1]
    return {"rise_time": rise, "overshoot_pct": overshoot,
            "settling_time": settle, "final_error": abs(y[-1] - target)}
