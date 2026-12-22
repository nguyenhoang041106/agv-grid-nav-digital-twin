"""Find the robot's floor pose (x, y, heading) in a picture.

Method: compare the picture with an empty-floor picture to get the pixels the
robot covers, then move a 3D model of the robot until its outline matches them.
Because the model is 3D, the camera's slanted view (parallax) is accounted for.
The yellow wheel hubs and the blue IR bar tell front from back.

Nothing here reads the twin: the search starts from the previous frame.
"""

import math

import cv2
import numpy as np

import robot_model

_SHIFT = 3                                  # sub-pixel bits for polygon filling


def cuboid(centre, wx, wy, height):
    """Corners of a box standing on the floor at `centre` = (x, y)."""
    return np.array([[centre[0] + i * wx / 2.0, centre[1] + j * wy / 2.0, z]
                     for i in (-1, 1) for j in (-1, 1) for z in (0.0, height)], float)


class Observation:
    __slots__ = ("fg", "unknown", "yellow", "blue")


def observe(frame, background):
    """Masks (0/1) of what differs from the empty floor."""
    diff = cv2.absdiff(frame, background)
    diff = cv2.max(cv2.max(diff[:, :, 0], diff[:, :, 1]), diff[:, :, 2])
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    bhsv = cv2.cvtColor(background, cv2.COLOR_BGR2HSV)
    v, bv = hsv[:, :, 2].astype(np.float32), bhsv[:, :, 2].astype(np.float32)
    hue_same = cv2.absdiff(hsv[:, :, 0], bhsv[:, :, 0]) <= 8
    sat_same = cv2.absdiff(hsv[:, :, 1], bhsv[:, :, 1]) <= 45
    shadow = hue_same & sat_same & (v < bv) & (v > 0.5 * bv) & (bv > 90)
    fg = ((diff > 32) & ~shadow).astype(np.uint8)
    obs = Observation()
    obs.fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    obs.unknown = ((bv < 75) & (v < 85) & (obs.fg == 0)).astype(np.uint8)    # black on black tape
    h, s = hsv[:, :, 0], hsv[:, :, 1]
    obs.yellow = obs.fg & ((h >= 18) & (h <= 40) & (s > 110) & (v > 90)).astype(np.uint8)
    obs.blue = obs.fg & ((h >= 100) & (h <= 135) & (s > 100) & (v > 60)).astype(np.uint8)
    return obs


def _fill(mask, pts, origin):
    hull = cv2.convexHull((pts - origin).astype(np.float32))
    cv2.fillConvexPoly(mask, np.round(hull * (1 << _SHIFT)).astype(np.int32), 1, cv2.LINE_8, _SHIFT)


class _Matcher:
    """Scores poses of the model against one observation inside a fixed window."""

    def __init__(self, cam, obs, around, sizes, boxes, margin):
        self.cam, self.sizes = cam, sizes
        self.parts = robot_model.parts(sizes)
        self.hubs = robot_model.hubs(sizes)
        pts = np.vstack([cam.project(robot_model.to_world(v, around)) for _, v, _ in self.parts])
        h, w = obs.fg.shape
        x0, y0 = np.clip(pts.min(axis=0) - margin, 0, [w - 1, h - 1]).astype(int)
        x1, y1 = np.clip(pts.max(axis=0) + margin, 0, [w - 1, h - 1]).astype(int) + 1
        self.origin = np.array([x0, y0], float)
        win = (slice(y0, y1), slice(x0, x1))
        self.fg = obs.fg[win]
        self.unknown = obs.unknown[win]
        self.yellow, self.blue = obs.yellow[win], obs.blue[win]
        self.boxes = []
        for box in boxes:
            m = np.zeros(self.fg.shape, np.uint8)
            _fill(m, cam.project(box), self.origin)
            self.boxes.append((float(cam.depth(box).mean()), m))
        self.n_yellow, self.n_blue = int(self.yellow.sum()), int(self.blue.sum())

    def score(self, pose):
        cam = self.cam
        world = [robot_model.to_world(v, pose) for _, v, _ in self.parts]
        px = cam.project(np.vstack(world))
        model = np.zeros(self.fg.shape, np.uint8)
        ir = np.zeros(self.fg.shape, np.uint8)
        i = 0
        for (name, _, _), w in zip(self.parts, world):
            p = px[i:i + len(w)]
            i += len(w)
            _fill(model, p, self.origin)
            if name in ("ir", "sonar"):
                _fill(ir, p, self.origin)
        unknown = self.unknown
        here = float(cam.depth(np.array([[pose[0], pose[1], 4.0]]))[0])
        for depth, m in self.boxes:
            if depth < here:                         # the box is in front of the robot
                unknown = unknown | m
                model = model & (1 - m)
        tp = cv2.countNonZero(model & self.fg)
        fp = cv2.countNonZero(model & (1 - self.fg) & (1 - unknown))
        fn = cv2.countNonZero((1 - model) & self.fg & (1 - unknown))
        score = tp / float(tp + fp + fn + 1)
        if self.n_blue > 15:
            grown = cv2.dilate(ir, np.ones((3, 3), np.uint8))
            score += 0.15 * cv2.countNonZero(grown & self.blue) / self.n_blue
        if self.n_yellow > 25:
            wheel = np.zeros(self.fg.shape, np.uint8)
            for v, side in self.hubs:
                if robot_model.hub_faces_camera(cam, pose, side):
                    _fill(wheel, cam.project(robot_model.to_world(v, pose)), self.origin)
            grown = cv2.dilate(wheel, np.ones((3, 3), np.uint8))
            score += 0.15 * cv2.countNonZero(grown & self.yellow) / self.n_yellow
        return score


def _descend(match, pose, step_cm, step_deg, stop_cm=0.06):
    best = match.score(pose)
    pose = list(pose)
    while step_cm >= stop_cm:
        improved = False
        for k, step in ((0, step_cm), (1, step_cm), (2, math.radians(step_deg))):
            for sign in (1, -1):
                trial = list(pose)
                trial[k] += sign * step
                s = match.score(trial)
                if s > best + 1e-9:
                    pose, best, improved = trial, s, True
                    break
        if not improved:
            step_cm /= 2.0
            step_deg /= 2.0
    return tuple(pose), best


def fit_pose(cam, obs, guess, sizes, boxes=()):
    """Refine a nearby guess -> ((x, y, th), score)."""
    match = _Matcher(cam, obs, guess, sizes, boxes, 30)
    return _descend(match, guess, 1.0, 8.0)


def search_pose(cam, obs, guess, sizes, boxes=(), reach=4.0, turns=12, refine=8, every=False):
    """Wide search: every heading, a few cm around the guess."""
    match = _Matcher(cam, obs, guess, sizes, boxes, 60)
    starts = []
    for k in range(turns):
        th = guess[2] + 2 * math.pi * k / turns
        for dx in (-reach, 0.0, reach):
            for dy in (-reach, 0.0, reach):
                pose = (guess[0] + dx, guess[1] + dy, th)
                starts.append((match.score(pose), pose))
    starts.sort(key=lambda s: -s[0])
    fits = [_descend(match, pose, 2.0, 12.0) for _, pose in starts[:refine]]
    return fits if every else max(fits, key=lambda f: f[1])
