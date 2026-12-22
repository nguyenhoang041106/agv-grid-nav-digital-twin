"""A rough 3D model of the AGV, used to find its pose in a picture.

Robot frame, cm: a = forward, b = to the robot's right, z = up. The origin is on
the floor under the middle of the drive axle, the same reference point as
twin.Twin (x, y). Sizes come from the robot photos, config values and a fit on
video frames (see fit_model.py).
"""

import math

import cv2
import numpy as np

SIZES = {
    "wheel_r": 3.45,     # wheel radius
    "wheel_y": 6.7,     # outer face of a wheel, from the centre line
    "wheel_w": 2.6,     # tyre width
    "front": 6.7,       # front edge of the IR bar
    "rear": 9.1,        # rear edge of the chassis
    "plate_y": 6.4,     # half width of the chassis plate
    "top": 9.3,         # top of the controller boards
}

TYRE, PLATE, BOARD, IR, SONAR, HUB = (30, 30, 30), (25, 25, 25), (70, 55, 45), (190, 70, 20), (200, 200, 200), (0, 215, 230)


def _box(a0, a1, b0, b1, z0, z1):
    return np.array([[a, b, z] for a in (a0, a1) for b in (b0, b1) for z in (z0, z1)], float)


def _disc(b, radius, z, n=14):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.column_stack([radius * np.cos(t), np.full(n, b), z + radius * np.sin(t)])


def parts(sizes):
    """[(name, (N, 3) vertices, colour)]; each part is convex."""
    s = sizes
    r, wy, ww = s["wheel_r"], s["wheel_y"], s["wheel_w"]
    f, back, p, top = s["front"], s["rear"], s["plate_y"], s["top"]
    out = []
    for side in (-1, 1):
        out.append(("wheel", np.vstack([_disc(side * wy, r, r), _disc(side * (wy - ww), r, r)]), TYRE))
    out += [
        ("plate", _box(-back, f - 2.0, -p, p, 3.8, 5.0), PLATE),
        ("battery", _box(-back, -3.6, -4.2, 4.2, 5.0, 7.5), PLATE),
        ("board", _box(-4.0, 3.2, -3.4, 3.4, 5.0, top), BOARD),
        ("sonar", _box(f - 2.6, f - 0.9, -2.4, 2.4, 5.2, 7.4), SONAR),
        ("ir", _box(f - 1.6, f, -4.6, 4.6, 1.0, 2.0), IR),
        ("caster", _box(-back + 0.8, -back + 3.0, -1.1, 1.1, 0.0, 3.8), PLATE),
    ]
    return out


def hubs(sizes):
    """The yellow outer face of each wheel: (vertices, outward direction b)."""
    return [(_disc(side * (sizes["wheel_y"] + 0.02), 0.68 * sizes["wheel_r"], sizes["wheel_r"]), side)
            for side in (-1, 1)]


def to_world(verts, pose):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return np.column_stack([x + verts[:, 0] * c - verts[:, 1] * s,
                            y + verts[:, 0] * s + verts[:, 1] * c,
                            verts[:, 2]])


def hub_faces_camera(cam, pose, side):
    th = pose[2]
    outward = (-math.sin(th) * side, math.cos(th) * side)
    eye = cam.position
    return outward[0] * (eye[0] - pose[0]) + outward[1] * (eye[1] - pose[1]) > 0


def paint(img, cam, pose, sizes):
    """Draw the model into a picture, far parts first (synthetic test images)."""
    todo = []
    for _, v, colour in parts(sizes):
        w = to_world(v, pose)
        todo.append((cam.depth(w).mean(), w, colour))
    for v, side in hubs(sizes):
        if hub_faces_camera(cam, pose, side):
            w = to_world(v, pose)
            todo.append((cam.depth(w).mean() - 1.5, w, HUB))
    for _, w, colour in sorted(todo, key=lambda t: -t[0]):
        hull = cv2.convexHull(cam.project(w).astype(np.float32))
        cv2.fillConvexPoly(img, np.round(hull).astype(np.int32), colour)
