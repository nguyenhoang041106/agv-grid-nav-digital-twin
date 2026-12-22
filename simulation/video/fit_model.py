"""Fit the sizes of the tracker's robot model on frames that are already tracked.

    python simulation/video/fit_model.py VIDEO_DIR WORK_DIR

This calibrates the measuring instrument only. Nothing from it reaches the twin.
It prints the sizes to copy into robot_model.SIZES.
"""

import json
import os
import sys

import cv2
import numpy as np

import geometry
import robot_model
import takes
import tracker

RUNS = ("M0_nobox_t1", "T4_turns_t1", "T6_square_t1")
PER_RUN = 12
# physical limits from the photos of the robot and a 65 mm TT wheel: without them
# the fit fattens the wheels to soak up soft edges in the foreground mask
LIMITS = {"wheel_r": (3.2, 3.45), "wheel_y": (6.3, 7.2), "wheel_w": (2.6, 3.0), "front": (6.0, 7.2),
          "rear": (9.0, 9.8), "plate_y": (5.5, 6.6), "top": (9.0, 10.0)}


def samples(video_dir, work):
    with open(os.path.join(work, "calibration.json")) as f:
        calib = json.load(f)
    out = []
    for rid in RUNS:
        cam = geometry.Camera.from_json(calib[rid]["camera"])
        background = cv2.imread(os.path.join(work, "background", rid + ".png"))
        with open(os.path.join(work, "tracks", rid + ".json")) as f:
            rows = [r for r in json.load(f)["rows"] if r[0] > 6.0]        # hand gone
        cap = cv2.VideoCapture(os.path.join(video_dir, rid + "_real.mp4"))
        for k in np.linspace(0, len(rows) - 1, PER_RUN).astype(int):
            t, x, y, th = rows[k][:4]
            cap.set(cv2.CAP_PROP_POS_FRAMES, round(t * 30.0))
            out.append((cam, tracker.observe(cap.read()[1], background), (x, y, th)))
    return out


def evaluate(data, sizes):
    fits = [tracker.fit_pose(cam, obs, pose, sizes) for cam, obs, pose in data]
    return float(np.mean([s for _, s in fits])), [p for p, _ in fits]


def main(video_dir, work):
    data = samples(video_dir, work)
    sizes = {k: min(max(v, LIMITS[k][0]), LIMITS[k][1]) for k, v in robot_model.SIZES.items()}
    best, poses = evaluate(data, sizes)
    print("start score %.4f" % best)
    for step in (0.6, 0.3, 0.15):
        improved = True
        while improved:
            improved = False
            for key in sizes:
                for sign in (1, -1):
                    trial = dict(sizes, **{key: round(sizes[key] + sign * step, 2)})
                    if not LIMITS[key][0] <= trial[key] <= LIMITS[key][1]:
                        continue
                    score, new = evaluate([(c, o, p) for (c, o, _), p in zip(data, poses)], trial)
                    if score > best + 0.001:
                        sizes, best, poses, improved = trial, score, new, True
                        break
        print("step %.2f score %.4f %s" % (step, best, sizes), flush=True)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
