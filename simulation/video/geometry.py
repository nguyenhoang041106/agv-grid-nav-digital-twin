"""Camera model and calibration from the tape grid.

World frame, in cm: x east, y south (as in agv_config), z UP from the floor.
Node (row, col) is at x = col * 30, y = row * 30.
"""

import math

import cv2
import numpy as np
from scipy.optimize import least_squares

SPACING = 30.0          # node to node
TAPE_HALF = 2.25        # real tape is 4.5 cm wide
NODES = 3


def nominal_nodes():
    """(3, 3, 2) array: the (x, y) of every node on a perfect grid."""
    r, c = np.mgrid[0:NODES, 0:NODES]
    return np.stack([c * SPACING, r * SPACING], axis=-1).astype(float)


def _cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _offset_corner(quad, half):
    """Quad of node centres -> the same quad with every side moved `half` cm
    inwards (negative half = outwards). Corners TL, TR, BR, BL."""
    lines = []
    for a, b in zip(quad, np.roll(quad, -1, axis=0)):
        d = (b - a) / np.linalg.norm(b - a)
        lines.append((a + half * np.array([-d[1], d[0]]), d))
    out = []
    for i in range(4):
        (p, d), (q, e) = lines[i - 1], lines[i]
        t = _cross(q - p, e) / _cross(d, e)
        out.append(p + t * d)
    return np.array(out)


def _with_z(xy):
    return np.column_stack([xy, np.zeros(len(xy))])


def holes(nodes=None, half=TAPE_HALF):
    """The four floor squares enclosed by tape, each TL, TR, BR, BL."""
    n = nominal_nodes() if nodes is None else nodes
    return [_with_z(_offset_corner(np.array([n[r, c], n[r, c + 1], n[r + 1, c + 1], n[r + 1, c]]), half))
            for r in range(NODES - 1) for c in range(NODES - 1)]


def outer(nodes=None, half=TAPE_HALF):
    """Outer edge of the tape: 8 points, clockwise from the top left, so that a
    side bent at its middle node stays bent."""
    n = nominal_nodes() if nodes is None else nodes
    ring = [n[0, 0], n[0, 1], n[0, 2], n[1, 2], n[2, 2], n[2, 1], n[2, 0], n[1, 0]]
    lines = []
    for a, b in zip(ring, ring[1:] + ring[:1]):
        d = (b - a) / np.linalg.norm(b - a)
        lines.append((a - half * np.array([-d[1], d[0]]), d))
    out = []
    for i in range(8):
        (p, d), (q, e) = lines[i - 1], lines[i]
        den = _cross(d, e)
        out.append(q if abs(den) < 0.2 else p + d * _cross(q - p, e) / den)
    return _with_z(np.array(out))


def hole_corners(nodes=None):
    return np.concatenate(holes(nodes))


HOLE_CORNERS = hole_corners()


def tape_polygons(nodes=None):
    """(outline, gray value) in painting order: dark tape, then holes."""
    return [(outer(nodes), 40)] + [(h, 190) for h in holes(nodes)]


def densify(outline, step):
    """Closed polygon -> points at most `step` cm apart, so lens curvature shows."""
    out = []
    for a, b in zip(outline, np.roll(outline, -1, axis=0)):
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
        out += [a + (b - a) * i / n for i in range(n)]
    return np.array(out)


def _flip(pts):
    """World (z up) <-> the right-handed frame OpenCV needs (z down)."""
    return np.asarray(pts, float) * np.array([1.0, 1.0, -1.0])


class Camera:
    """Pinhole camera, principal point at the image centre, one radial term."""

    def __init__(self, f, rvec, tvec, size=(1280, 720), k1=0.0):
        self.f, self.k1, self.size = float(f), float(k1), tuple(size)
        self.rvec = np.asarray(rvec, float).reshape(3)
        self.tvec = np.asarray(tvec, float).reshape(3)
        self.K = np.array([[f, 0, (size[0] - 1) / 2.0], [0, f, (size[1] - 1) / 2.0], [0, 0, 1.0]])
        self.dist = np.array([k1, 0.0, 0.0, 0.0])
        self.R = cv2.Rodrigues(self.rvec)[0]

    @classmethod
    def look_at(cls, eye, target, f, size=(1280, 720), k1=0.0):
        e, t = _flip(eye), _flip(target)
        z = (t - e) / np.linalg.norm(t - e)
        x = np.cross([0.0, 0.0, 1.0], z)
        x /= np.linalg.norm(x)
        R = np.array([x, np.cross(z, x), z])
        return cls(f, cv2.Rodrigues(R)[0], -R @ e, size, k1)

    def project(self, pts):
        """(N, 3) world cm -> (N, 2) pixels."""
        px, _ = cv2.projectPoints(_flip(pts).reshape(-1, 1, 3), self.rvec, self.tvec,
                                  self.K, self.dist)
        return px.reshape(-1, 2)

    def depth(self, pts):
        """Distance along the optical axis, cm."""
        return (_flip(pts) @ self.R.T + self.tvec)[:, 2]

    @property
    def position(self):
        return _flip(-self.R.T @ self.tvec)

    def to_floor(self, px, z=0.0):
        """Pixels -> (x, y) where the viewing ray crosses the height z."""
        u = cv2.undistortPoints(np.asarray(px, float).reshape(-1, 1, 2), self.K, self.dist)
        rays = np.column_stack([u.reshape(-1, 2), np.ones(len(u))]) @ self.R
        eye = -self.R.T @ self.tvec
        s = (-z - eye[2]) / rays[:, 2]
        return (eye[:2] + rays[:, :2] * s[:, None])

    def to_json(self):
        return {"f": self.f, "k1": self.k1, "size": list(self.size),
                "rvec": self.rvec.tolist(), "tvec": self.tvec.tolist()}

    @classmethod
    def from_json(cls, d):
        return cls(d["f"], d["rvec"], d["tvec"], d["size"], d["k1"])


# ---------------------------------------------------------------- calibration
def register(ref_gray, gray, pts):
    """Move pixel positions picked on `ref_gray` to where they are in `gray`."""
    orb = cv2.ORB_create(4000)
    ka, da = orb.detectAndCompute(ref_gray, None)
    kb, db = orb.detectAndCompute(gray, None)
    matches = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(da, db)
    a = np.float32([ka[m.queryIdx].pt for m in matches])
    b = np.float32([kb[m.trainIdx].pt for m in matches])
    H, _ = cv2.findHomography(a, b, cv2.RANSAC, 1.5)
    if H is None:
        raise ValueError("the two pictures do not match")
    return cv2.perspectiveTransform(np.float64(pts).reshape(-1, 1, 2), H).reshape(-1, 2)

def _edge_samples(nodes, step=0.75):
    """Points on every tape edge, with the floor-plane direction dark -> light.
    Order and count do not change when the nodes move a little."""
    sides = []                                  # (a, b, is_hole)
    for hole in holes(nodes):
        sides += [(a, b, True) for a, b in zip(hole, np.roll(hole, -1, axis=0))]
    ring = outer(nodes)
    sides += [(a, b, False) for a, b in zip(ring, np.roll(ring, -1, axis=0))]
    pts, normals = [], []
    for a, b, is_hole in sides:
        d = (b - a) / np.linalg.norm(b - a)
        out = np.array([d[1], -d[0], 0.0])      # away from a clockwise polygon
        n = int(round((SPACING - 4.0) / step))
        for i in range(n):                      # stay clear of the corners
            t = 0.06 + 0.88 * i / (n - 1)
            pts.append(a + (b - a) * t)
            normals.append(-out if is_hole else out)
    return np.array(pts), np.array(normals)


def _image_normals(cam, pts, normals):
    p = cam.project(pts)
    d = cam.project(pts + 0.2 * normals) - p
    return p, d / np.linalg.norm(d, axis=1)[:, None]


def _find_edges(gray, p, n, reach, min_step=20.0):
    """Sub-pixel position of the dark-to-light step along each normal."""
    offs = np.arange(-reach - 1, reach + 1.5, 1.0)
    xy = p[:, None, :] + n[:, None, :] * offs[None, :, None]
    vals = cv2.remap(gray.astype(np.float32), xy[..., 0].astype(np.float32),
                     xy[..., 1].astype(np.float32), cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_CONSTANT, borderValue=-1000)
    grad = (vals[:, 2:] - vals[:, :-2]) / 2.0
    grad[(vals[:, 2:] < 0) | (vals[:, :-2] < 0)] = 0
    i = np.argmax(grad, axis=1)
    rows = np.arange(len(p))
    ok = (grad[rows, i] * 2 >= min_step) & (i > 0) & (i < grad.shape[1] - 1)
    i = np.clip(i, 1, grad.shape[1] - 2)
    g0, g1, g2 = grad[rows, i - 1], grad[rows, i], grad[rows, i + 1]
    den = g0 - 2 * g1 + g2
    sub = np.where(np.abs(den) > 1e-9, 0.5 * (g0 - g2) / np.where(den == 0, 1, den), 0.0)
    shift = offs[1:-1][i] + np.clip(sub, -0.5, 0.5)
    return p + n * shift[:, None], ok


def _unpack(x, size):
    return Camera(x[0], x[1:4], x[4:7], size, x[7])


def _initial(model, px, size):
    best = None
    for f in (800.0, 1000.0, 1300.0, 1600.0):
        K = np.array([[f, 0, (size[0] - 1) / 2.0], [0, f, (size[1] - 1) / 2.0], [0, 0, 1.0]])
        ok, r, t = cv2.solvePnP(_flip(model), px, K, None, flags=cv2.SOLVEPNP_ITERATIVE)
        x0 = np.concatenate([[f], r.ravel(), t.ravel(), [0.0]])
        sol = least_squares(lambda x: (_unpack(x, size).project(model) - px).ravel(), x0,
                            loss="soft_l1", f_scale=3.0, x_scale=[100, .1, .1, .1, 5, 5, 5, .05])
        if best is None or sol.cost < best.cost:
            best = sol
    return best.x


# How far a hand-laid node may sit from a perfect 30 cm grid (1 sigma, cm), and
# how much radial distortion a phone picture may still have. These priors weigh
# against tape-edge errors of about 1 px.
NODE_SIGMA = 0.7
K1_SIGMA = 0.02
PRIOR_WEIGHT = 4.0
_SCALE = [100, .1, .1, .1, 5, 5, 5, .05] + [0.5] * (2 * NODES * NODES)


def _nodes_of(x):
    return nominal_nodes() + x[8:].reshape(NODES, NODES, 2)


def _priors(x):
    return PRIOR_WEIGHT * np.concatenate([x[8:] / NODE_SIGMA, [x[7] / K1_SIGMA]])


def calibrate(gray, model_pts, rough_px):
    """Camera, and the real shape of the grid, from one picture of it.

    `rough_px` are hand-picked pixels (a few px accuracy) of `model_pts`; they
    only start the search. The fit itself uses the tape edges in the image. The
    tape was laid by hand, so each node may move a little off the perfect grid;
    info["nodes"] says where they are.
    """
    size = (gray.shape[1], gray.shape[0])
    x = _initial(np.asarray(model_pts, float), np.asarray(rough_px, float), size)
    x = np.concatenate([x, np.zeros(2 * NODES * NODES)])
    for reach in (14, 11, 8, 6, 4, 4):
        cam = _unpack(x, size)
        pts, normals = _edge_samples(_nodes_of(x))
        p, n = _image_normals(cam, pts, normals)
        found, ok = _find_edges(gray, p, n, reach)
        target, nn = found[ok], n[ok]

        def res(v):
            model = _edge_samples(_nodes_of(v))[0][ok]
            return np.sum((_unpack(v, size).project(model) - target) * nn, axis=1)

        x = least_squares(lambda v: np.concatenate([res(v), _priors(v)]), x,
                          loss="cauchy", f_scale=1.5, x_scale=_SCALE, max_nfev=60).x
    cam = _unpack(x, size)
    r = res(x)
    keep = np.abs(r) < 3.0
    # size of one pixel on the floor at each used point, to quote residuals in cm
    on_floor = cam.to_floor(target[keep] + nn[keep]) - cam.to_floor(target[keep])
    cm = r[keep] * np.linalg.norm(on_floor, axis=1)
    info = {"rms_px": float(np.sqrt(np.mean(r[keep] ** 2))), "rms_cm": float(np.sqrt(np.mean(cm ** 2))),
            "points": int(keep.sum()), "samples": int(len(pts)), "f": cam.f, "k1": cam.k1,
            "nodes": _nodes_of(x)}
    return cam, info
