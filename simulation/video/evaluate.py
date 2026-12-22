"""Error measures between a tracked path and the twin's path.

A track is an (N, 4) array of t [s], x [cm], y [cm], heading [rad, not wrapped
or wrapped]. Both the measured track and the twin's recording use this shape.
The measuring functions live here; report.py runs them on the real data.
"""

import math

import numpy as np


def clean(track, width=5):
    """Unwrap the heading and take a short running median to remove jitter."""
    tr = np.array(track, float)
    tr[:, 3] = np.unwrap(tr[:, 3])
    half = width // 2
    pad = np.pad(tr[:, 1:], ((half, half), (0, 0)), mode="edge")
    tr[:, 1:] = np.median(np.stack([pad[k:k + len(tr)] for k in range(width)]), axis=0)
    return tr


def point_to_path(points, path):
    """Distance of every point to the polyline `path`."""
    a, b = path[:-1], path[1:]
    if len(a) == 0:
        return np.hypot(*(points - path[0]).T)
    ab = b - a
    length2 = np.maximum((ab * ab).sum(axis=1), 1e-12)
    out = np.empty(len(points))
    for i, p in enumerate(points):
        u = np.clip(((p - a) * ab).sum(axis=1) / length2, 0.0, 1.0)
        d = p - (a + u[:, None] * ab)
        out[i] = math.sqrt((d * d).sum(axis=1).min())
    return out


def resample(path, step):
    """Points every `step` cm along the path, so standing still has no weight."""
    seg = np.hypot(*np.diff(path, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < step:
        return path[:1].copy()
    at = np.arange(0.0, s[-1] + 1e-9, step)
    return np.column_stack([np.interp(at, s, path[:, 0]), np.interp(at, s, path[:, 1])])


def _start_of_motion(tr):
    t = tr[:, 0]
    for k in range(len(tr)):
        j = np.searchsorted(t, t[k] - 0.5)
        if (math.hypot(*(tr[k, 1:3] - tr[j, 1:3])) > 4.0
                or abs(tr[k, 3] - tr[j, 3]) > math.radians(40)):
            break
    else:
        return 0
    while k >= 5 and (math.hypot(*(tr[k, 1:3] - tr[k - 5, 1:3])) > 0.25
                      or abs(tr[k, 3] - tr[k - 5, 3]) > math.radians(1.5)):
        k -= 1
    return k


def motion_window(track):
    """(first, last) index of the robot's own drive; hand nudges are skipped."""
    tr = clean(track)
    back = tr[::-1].copy()
    back[:, 0] = -back[:, 0]
    return _start_of_motion(tr), len(tr) - 1 - _start_of_motion(back)


def turns(track, rate_deg=25.0, pause_s=0.3):
    """Signed net angle, degrees, of every turn larger than 45 (right = +)."""
    tr = clean(track)
    t, th = tr[:, 0], np.degrees(tr[:, 3])
    lag = max(1, int(np.searchsorted(t, t[0] + 0.1)))
    moving = np.flatnonzero(np.abs(th[lag:] - th[:-lag]) / (t[lag:] - t[:-lag]) > rate_deg)
    out, first = [], None
    for n, i in enumerate(moving):
        if first is None:
            first = i
        if n + 1 == len(moving) or t[moving[n + 1]] - t[i] > pause_s:
            angle = th[min(i + lag, len(th) - 1)] - th[first]
            if abs(angle) > 45.0:
                out.append(float(angle))
            first = None
    return out


def _from_start(tr, first, at):
    t = tr[:, 0] - tr[first, 0]
    return np.column_stack([np.interp(at, t, tr[:, i]) for i in (1, 2, 3)])


def path_metrics(real, twin, step=0.5):
    """Errors of the measured track against the twin's track, cm and degrees."""
    r, w = clean(real), clean(twin, 1)
    r0, r1 = motion_window(real)
    w0, w1 = motion_window(twin)
    real_path = resample(r[r0:r1 + 1, 1:3], step)
    twin_path = resample(w[w0:w1 + 1, 1:3], step)
    # the whole twin line, so that a slightly different start or stop is not
    # counted as a sideways error
    xt = point_to_path(real_path, w[:, 1:3])
    back = point_to_path(twin_path, r[:, 1:3])
    real_s, twin_s = r[r1, 0] - r[r0, 0], w[w1, 0] - w[w0, 0]
    at = np.arange(0.0, max(real_s, twin_s) + 1e-9, 1.0 / 30.0)
    a, b = _from_start(r, r0, at), _from_start(w, w0, at)
    gap = np.hypot(*(a[:, :2] - b[:, :2]).T)
    head = np.degrees(np.abs(np.angle(np.exp(1j * (a[:, 2] - b[:, 2])))))
    end_head = math.degrees(math.remainder(r[-1, 3] - w[-1, 3], 2 * math.pi))
    return {"n": len(xt), "path_cm": float(step * (len(real_path) - 1)),
            "xt_mean": float(xt.mean()), "xt_rms": float(np.sqrt((xt ** 2).mean())),
            "xt_p95": float(np.percentile(xt, 95)), "xt_max": float(xt.max()),
            "twin_to_real_max": float(back.max()),
            "time_mean": float(gap.mean()), "time_max": float(gap.max()),
            "heading_mean_deg": float(head.mean()),
            "end_cm": float(math.hypot(*(r[-1, 1:3] - w[-1, 1:3]))),
            "end_heading_deg": float(end_head),
            "real_s": float(real_s), "twin_s": float(twin_s)}


def to_ideal(points, nodes, spacing):
    """Map floor points from the measured (hand laid) grid onto the ideal one,
    cell by cell (bilinear). `nodes` is (rows, cols, 2) of measured positions."""
    rows, cols = nodes.shape[:2]
    out = np.empty((len(points), 2))
    for n, p in enumerate(points):
        best = None
        for r in range(rows - 1):
            for c in range(cols - 1):
                q00, q01 = nodes[r, c], nodes[r, c + 1]
                q10, q11 = nodes[r + 1, c], nodes[r + 1, c + 1]
                uv = np.array([0.5, 0.5])
                for _ in range(12):                                   # Newton
                    u, v = uv
                    f = ((1 - u) * (1 - v) * q00 + u * (1 - v) * q01
                         + (1 - u) * v * q10 + u * v * q11 - p)
                    j = np.column_stack([(1 - v) * (q01 - q00) + v * (q11 - q10),
                                         (1 - u) * (q10 - q00) + u * (q11 - q01)])
                    uv = uv - np.linalg.solve(j, f)
                outside = float(np.maximum(0.0, np.abs(uv - 0.5) - 0.5).sum())
                if best is None or outside < best[0]:
                    best = (outside, (c + uv[0]) * spacing, (r + uv[1]) * spacing)
        out[n] = best[1:]
    return out
