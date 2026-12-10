"""Turning moves into 5 ms step segments. The board does no planning: whatever we send is what it does."""

import math

from .protocol import AXES, SEGMENT_S


def trapezoid(dist, vmax, accel, dt=SEGMENT_S):
    """Cumulative distance at the end of each dt slot for a rest-to-rest trapezoid profile.

    dist, vmax and accel use any consistent unit (here: steps, steps/s, steps/s^2).
    The last element is exactly dist."""
    if dist <= 0:
        return []
    if vmax <= 0 or accel <= 0:
        raise ValueError("vmax and accel must be positive")
    t_acc = vmax / accel
    d_acc = 0.5 * accel * t_acc ** 2
    if 2 * d_acc > dist:                       # triangle: never reaches vmax
        t_acc = math.sqrt(dist / accel)
        vmax = accel * t_acc
        d_acc = dist / 2
    t_cruise = (dist - 2 * d_acc) / vmax
    total = 2 * t_acc + t_cruise

    def pos(t):
        if t <= t_acc:
            return 0.5 * accel * t * t
        if t <= t_acc + t_cruise:
            return d_acc + vmax * (t - t_acc)
        td = max(total - t, 0.0)
        return dist - 0.5 * accel * td * td

    n = max(1, math.ceil(total / dt - 1e-9))
    return [pos(k * dt) for k in range(1, n)] + [dist]


def linear_segments(delta, feed, accel, dt=SEGMENT_S):
    """Straight-line move as a list of 4-tuples (x, y, z, a) of steps per segment.

    delta: steps per axis (dict or sequence in AXES order). feed and accel are along the path,
    in steps/s and steps/s^2. Per-axis totals are exact (rounding never accumulates)."""
    if isinstance(delta, dict):
        d = [int(delta.get(ax, 0)) for ax in AXES]
    else:
        d = [int(v) for v in delta] + [0] * (4 - len(delta))
    length = math.sqrt(sum(v * v for v in d))
    if length == 0:
        return []
    cum = trapezoid(length, feed, accel, dt)
    out, prev = [], [0, 0, 0, 0]
    for i, c in enumerate(cum):
        last = i == len(cum) - 1
        cur = [v if last else round(v * c / length) for v in d]
        out.append(tuple(cur[j] - prev[j] for j in range(4)))
        prev = cur
    return out
