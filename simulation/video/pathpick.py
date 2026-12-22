"""Choose one smooth track from several candidate poses per frame.

A silhouette fit can lock on a wrong heading. The tracker therefore carries a
few candidates, and this module picks the path through them with the best total
fit score, charging a penalty for motion the robot could not have made.
"""

import math

V_MAX = 35.0                    # cm/s, well above what the robot does
W_MAX = math.radians(250.0)     # rad/s
JUMP = 2.0                      # price of an impossible step, in score units


def _turn(a, b):
    return abs(math.remainder(a - b, 2 * math.pi))


def _step_cost(a, b, dt):
    pos = math.hypot(a[0] - b[0], a[1] - b[1]) / (V_MAX * dt + 0.8)
    rot = _turn(a[2], b[2]) / (W_MAX * dt + math.radians(7.0))
    if pos > 1.0 or rot > 1.0:
        return JUMP
    return 0.02 * (pos * pos + rot * rot)


def choose_path(frames, dt):
    """frames: [[(pose, score), ...], ...] -> index of the chosen one per frame."""
    total = [s for _, s in frames[0]]
    back = []
    for prev, here in zip(frames, frames[1:]):
        new, came = [], []
        for pose, score in here:
            options = [total[i] - _step_cost(p, pose, dt) for i, (p, _) in enumerate(prev)]
            i = max(range(len(options)), key=options.__getitem__)
            new.append(options[i] + score)
            came.append(i)
        total = new
        back.append(came)
    k = max(range(len(total)), key=total.__getitem__)
    path = [k]
    for came in reversed(back):
        k = came[k]
        path.append(k)
    return path[::-1]


def merge_candidates(cands, keep=4, within=0.2):
    """Best first, without near-duplicates and hopeless ones."""
    out = []
    for pose, score in sorted(cands, key=lambda c: -c[1]):
        if out and score < out[0][1] - within:
            break
        if any(math.hypot(pose[0] - p[0], pose[1] - p[1]) < 1.0 and _turn(pose[2], p[2]) < math.radians(10)
               for p, _ in out):
            continue
        out.append((pose, score))
        if len(out) == keep:
            break
    return out
