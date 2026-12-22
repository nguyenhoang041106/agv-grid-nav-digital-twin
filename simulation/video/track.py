"""Track the AGV in videos of real runs.

    python simulation/video/track.py VIDEO_DIR WORK_DIR [--only M0_nobox_t1 ...]

VIDEO_DIR holds <id>_real.mp4 files (read only). WORK_DIR gets the reference
pictures, calibration and one track per video. Videos are not part of the repo.
"""

import argparse
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context

import cv2
import numpy as np

import geometry
import pathpick
import robot_model
import tracker
import takes

FPS = 30.0
HERE = os.path.dirname(os.path.abspath(__file__))


def video_path(video_dir, run_id):
    return os.path.join(video_dir, run_id + "_real.mp4")


# ---------------------------------------------------------------- pictures
def median_picture(path, out, skip_s=5.0, every=12):
    """Per-pixel median after the ID card has gone. Cached as a PNG."""
    if not os.path.exists(out):
        cap = cv2.VideoCapture(path)
        frames, i = [], 0
        while cap.grab():
            if i >= skip_s * FPS and i % every == 0:
                frames.append(cap.retrieve()[1])
            i += 1
        cv2.imwrite(out, np.median(np.stack(frames), axis=0).astype(np.uint8))
    return cv2.imread(out)


def last_picture(path):
    cap = cv2.VideoCapture(path)
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    frames = []
    cap.set(cv2.CAP_PROP_POS_FRAMES, n - 25)
    while True:
        ok, f = cap.read()
        if not ok:
            break
        frames.append(f)
    return np.median(np.stack(frames), axis=0).astype(np.uint8)


def calibrate_take(picture, reference):
    gray = cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY)
    rough = geometry.register(cv2.cvtColor(reference, cv2.COLOR_BGR2GRAY), gray, takes.ROUGH_PIXELS)
    return geometry.calibrate(gray, geometry.HOLE_CORNERS, rough)


def floor_warp(img, src, dst):
    """Re-draw `img`, taken by camera `src`, as camera `dst` sees the floor."""
    g = np.array([[x, y, 0] for x in np.linspace(-20, 80, 6) for y in np.linspace(-20, 80, 6)])
    H = cv2.findHomography(src.project(g), dst.project(g))[0]
    return cv2.warpPerspective(img, H, dst.size, borderMode=cv2.BORDER_REPLICATE)


def empty_floor(plates, own, cam, boxes):
    """The take's view without the robot: empty-floor plates warped into it,
    with the take's own picture where its boxes stand."""
    stack = np.stack([floor_warp(img, c, cam) for img, c in plates])
    floor = np.median(stack, axis=0).astype(np.float32)
    # match the exposure of this take
    gain = np.median((own.astype(np.float32) + 1) / (floor + 1), axis=(0, 1))
    floor = np.clip(floor * gain, 0, 255).astype(np.uint8)
    mask = np.zeros(floor.shape[:2], np.uint8)
    for box in boxes:
        hull = cv2.convexHull(cam.project(box).astype(np.float32)).astype(np.int32)
        cv2.fillConvexPoly(mask, hull, 1)
    mask = cv2.dilate(mask, np.ones((7, 7), np.uint8))
    floor[mask > 0] = own[mask > 0]
    return floor


def box_shapes(take, nodes):
    return [tracker.cuboid(nodes[node], wx, wy, takes.BOX_HEIGHT) for node, wx, wy in take.boxes]


# ---------------------------------------------------------------- one video
def card_gone(path, background):
    """First frame, after 1 s, from which the card and hand are out of the way."""
    cap = cv2.VideoCapture(path)
    i, clear = 0, 0
    while True:
        ok, f = cap.read()
        if not ok:
            raise ValueError("the view never clears: %s" % path)
        if i >= FPS:
            diff = cv2.absdiff(f, background).max(axis=2)
            clear = clear + 1 if (diff > 45).mean() < 0.045 else 0
            if clear >= 15:
                return i - 14
        i += 1


def changed(frame, last, centre):
    """Has anything moved near the robot since the last frame that was fitted?"""
    x, y = (int(v) for v in centre)
    win = (slice(max(y - 110, 0), y + 110), slice(max(x - 130, 0), x + 130))
    return cv2.countNonZero(cv2.cvtColor(cv2.absdiff(frame[win], last[win]), cv2.COLOR_BGR2GRAY) > 30) > 40


def track_video(path, cam, background, take, nodes, sizes=robot_model.SIZES, every=1, search_every=5):
    boxes = box_shapes(take, nodes)
    first = card_gone(path, background)
    cap = cv2.VideoCapture(path)
    for _ in range(first):
        cap.grab()
    times, frames, last, since = [], [], None, 0
    i = first - 1
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        i += 1
        if (i - first) % every:
            continue
        times.append(i / FPS)
        if last is not None:
            best = frames[-1][0][0]
            centre = cam.project(np.array([[best[0], best[1], 4.0]]))[0]
            if not changed(frame, last, centre):
                frames.append(frames[-1])
                continue
        obs = tracker.observe(frame, background)
        if not frames:
            x, y = nodes[take.start]
            pose, score = tracker.search_pose(cam, obs, (x, y, take.heading_rad), sizes, boxes)
            if abs(math.remainder(pose[2] - take.heading_rad, 2 * math.pi)) > math.radians(45):
                raise ValueError("start heading does not match: %s" % path)
            cands = [(pose, score)]
        else:
            cands = [tracker.fit_pose(cam, obs, p, sizes, boxes) for p, _ in frames[-1]]
            if since >= search_every:       # look again for anything the chain missed
                cands += tracker.search_pose(cam, obs, frames[-1][0][0], sizes, boxes,
                                             reach=2.5, turns=12, refine=4, every=True)
                since = 0
            since += 1
            cands = pathpick.merge_candidates(cands, keep=3, within=0.15)
        frames.append(cands)
        last = frame
    chosen = pathpick.choose_path(frames, every / FPS)
    rows = []
    for t, cands, k in zip(times, frames, chosen):
        pose, score = cands[k]
        rows.append([round(t, 4), round(float(pose[0]), 3), round(float(pose[1]), 3),
                     round(float(pose[2]), 4), round(float(score), 3)])
    return rows


# ---------------------------------------------------------------- all videos
def prepare(video_dir, work, ids):
    os.makedirs(os.path.join(work, "median"), exist_ok=True)
    ref_id = takes.REFERENCE
    need = list(dict.fromkeys([ref_id] + list(takes.PLATE_TAKES) + list(ids)))
    medians = {i: median_picture(video_path(video_dir, i), os.path.join(work, "median", i + ".png"))
               for i in need}
    cameras, infos = {}, {}
    for i in need:
        cameras[i], infos[i] = calibrate_take(medians[i], medians[ref_id])
    plates = [(medians[i], cameras[i]) for i in takes.PLATE_TAKES]
    end_id = takes.PLATE_END_TAKE
    plates.append((last_picture(video_path(video_dir, end_id)), cameras[end_id]))
    return medians, cameras, infos, plates


def _job(args):
    path, cam, background, take, nodes, every, out = args
    cv2.setNumThreads(1)
    rows = track_video(path, cam, background, take, nodes, every=every)
    with open(out, "w") as f:
        json.dump({"id": take.id, "columns": ["t_s", "x_cm", "y_cm", "heading_rad", "score"],
                   "rows": rows}, f)
    return take.id, len(rows), float(np.median([r[4] for r in rows])), float(min(r[4] for r in rows))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("videos")
    ap.add_argument("work")
    ap.add_argument("--only", nargs="*")
    ap.add_argument("--every", type=int, default=1, help="track every Nth frame")
    a = ap.parse_args(argv)
    ids = a.only or [t for t in takes.TAKES if os.path.exists(video_path(a.videos, t))]
    medians, cameras, infos, plates = prepare(a.videos, a.work, ids)
    os.makedirs(os.path.join(a.work, "tracks"), exist_ok=True)
    os.makedirs(os.path.join(a.work, "background"), exist_ok=True)
    with open(os.path.join(a.work, "calibration.json"), "w") as f:
        json.dump({i: {"camera": cameras[i].to_json(),
                       "fit": dict(infos[i], nodes=infos[i]["nodes"].tolist())} for i in cameras}, f, indent=1)
    jobs = []
    for i in ids:
        take, nodes = takes.TAKES[i], infos[i]["nodes"]
        bg = empty_floor(plates, medians[i], cameras[i], box_shapes(take, nodes))
        cv2.imwrite(os.path.join(a.work, "background", i + ".png"), bg)
        jobs.append((video_path(a.videos, i), cameras[i], bg, take, nodes, a.every,
                     os.path.join(a.work, "tracks", i + ".json")))
    # 'spawn': a forked copy of a process that has used OpenCV's thread pool can hang
    with ProcessPoolExecutor(max_workers=os.cpu_count(), mp_context=get_context("spawn")) as pool:
        for res in pool.map(_job, jobs):
            print("%-28s %4d frames, fit score median %.3f, lowest %.3f" % res, flush=True)


if __name__ == "__main__":
    sys.path.insert(0, HERE)
    main()
