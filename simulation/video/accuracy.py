"""How close the tracker is, checked against points read by eye.

results/video_compare/hand_points.json holds clicks on three features of the
robot. Their 3D places on the robot come from the robot photos, not from the
tracker's fit. Each click is put back on the plane at the feature's height and
compared with where the tracked pose says the feature is.
"""

import math

import numpy as np

import robot_model

# robot frame, cm: (forward, right, height)
FEATURES = {
    "S": (5.6, 0.0, 6.7),       # midway between the two sonar eyes
    "I": (5.9, 0.0, 2.0),       # middle of the IR bar
    "H": (0.0, 6.6, 3.3),       # wheel hub cap (the side that faces the camera)
}


def residual(cam, pose, feature, click):
    """(forward, right) distance in cm from the tracked pose to the click."""
    a, b, z = FEATURES[feature]
    if feature == "H":
        b = b if robot_model.hub_faces_camera(cam, pose, 1) else -b
    want = robot_model.to_world(np.array([[a, b, z]], float), pose)[0, :2]
    got = cam.to_floor(np.array([click], float), z)[0, :2]
    dx, dy = got - want
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return float(c * dx + s * dy), float(-s * dx + c * dy)


def summary(residuals):
    """residuals: [(feature, da, db)] -> total error and its two parts, cm."""
    names = [f for f, _, _ in residuals]
    r = np.array([(da, db) for _, da, db in residuals])
    total = np.hypot(*r.T)
    bias = {f: r[[n == f for n in names]].mean(axis=0) for f in sorted(set(names))}
    rest = np.hypot(*(r - np.array([bias[n] for n in names])).T)
    return {"points": len(r),
            "rms_cm": float(np.sqrt((total ** 2).mean())),
            "median_cm": float(np.median(total)),
            "p95_cm": float(np.percentile(total, 95)),
            "max_cm": float(total.max()),
            "scatter_rms_cm": float(np.sqrt((rest ** 2).mean())),
            "bias_cm": {f: [round(float(v), 3) for v in bias[f]] for f in bias}}
