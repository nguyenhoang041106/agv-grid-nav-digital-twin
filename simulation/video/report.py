"""Compare the tracked runs with the untuned twin and save the numbers.

    python simulation/video/report.py WORK_DIR

WORK_DIR is what track.py wrote. Results go to simulation/results/video_compare/.
No twin parameter is read from, or changed by, the videos.
"""

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
sys.path.insert(0, SIM)

import compare                  # noqa: E402
import telemetry                # noqa: E402

import accuracy                 # noqa: E402
import evaluate                 # noqa: E402
import geometry                 # noqa: E402
import takes                    # noqa: E402

LOGS = os.path.join(SIM, "results", "real_runs")
OUT = os.path.join(SIM, "results", "video_compare")
DRIVE_CM = 10.0                 # shorter paths are turn-only runs: no cross-track figure


def twin_track(take):
    """The twin's run of the same mission or test command list."""
    layout = {node for node, _, _ in take.boxes}
    if take.script:
        rec = compare.twin_script(list(take.script), take.start, take.heading, obstacles=layout)
    else:
        run = telemetry.load(os.path.join(LOGS, take.id + "_log.txt")).runs[-1]
        rec = compare.predict(run, layout)
    frames = np.array([[f.t, f.x, f.y, f.th] for f in rec.frames])
    # the twin does not pause between test commands, so its turns are read
    # command by command rather than found in the path
    ends = [(i, c) for i, kind, c in rec.events if kind == "cmd"]
    turned, last = [], frames[0, 3]
    for i, c in ends:
        if c != "F":
            turned.append(round(math.degrees(frames[i, 3] - last)))
        last = frames[i, 3]
    return frames, "".join(rec.commands), turned


def run_entry(take, rows, nodes):
    real = np.array(rows)[:, :4]
    twin, commands, twin_turns = twin_track(take)
    m = evaluate.path_metrics(real, twin)
    ideal = evaluate.clean(real)
    ideal[:, 1:3] = evaluate.to_ideal(ideal[:, 1:3], nodes, geometry.SPACING)
    g = evaluate.path_metrics(ideal, twin)
    for k in ("xt_mean", "xt_rms", "xt_max", "end_cm"):
        m["grid_" + k] = g[k]
    if m["path_cm"] < DRIVE_CM:
        for k in [k for k in m if "xt_" in k or k == "twin_to_real_max"]:
            m[k] = None
    if take.script and len(take.script) > 1:      # test modes pause between commands
        for k in ("time_mean", "time_max", "heading_mean_deg", "real_s", "twin_s"):
            m[k] = None
    a, b = evaluate.motion_window(real)
    m["turns_deg"] = [round(v) for v in evaluate.turns(real)]
    m["twin_turns_deg"] = twin_turns
    m["wander_cm"] = float(np.hypot(*(evaluate.clean(real)[a:b + 1, 1:3] - real[a, 1:3]).T).max())
    m["motion_start_video_s"] = float(real[a, 0])
    m["commands"] = commands
    return m, real, twin, (a, b)


def repeatability(paths):
    """Spread between trials of one scenario: trial A's points to trial B's line."""
    d = []
    for i, a in enumerate(paths):
        for j, b in enumerate(paths):
            if i != j:
                d.append(evaluate.point_to_path(evaluate.resample(a, 0.5), b))
    d = np.concatenate(d)
    return {"mean_cm": float(d.mean()), "rms_cm": float(np.sqrt((d ** 2).mean())), "max_cm": float(d.max())}


def pooled(entries, key="xt"):
    got = [e for e in entries if e[key + "_rms"] is not None]
    n = sum(e["n"] for e in got)
    return {"runs": len(got),
            "mean_cm": sum(e["n"] * e[key + "_mean"] for e in got) / n,
            "rms_cm": math.sqrt(sum(e["n"] * e[key + "_rms"] ** 2 for e in got) / n),
            "max_cm": max(e[key + "_max"] for e in got)}


def hand_check(tracks, cameras):
    with open(os.path.join(OUT, "hand_points.json")) as f:
        points = json.load(f)["points"]
    res = []
    for p in points:
        rows = tracks[p["id"]]
        row = min(rows, key=lambda r: abs(r[0] - p["t"]))
        res.append((p["feature"],) + accuracy.residual(cameras[p["id"]], row[1:4], p["feature"], p["px"]))
    return accuracy.summary(res)


def main(work):
    with open(os.path.join(work, "calibration.json")) as f:
        calib = json.load(f)
    os.makedirs(os.path.join(OUT, "tracks"), exist_ok=True)
    entries, tracks, cameras, paths = {}, {}, {}, {}
    for rid, take in takes.TAKES.items():
        with open(os.path.join(work, "tracks", rid + ".json")) as f:
            rows = json.load(f)["rows"]
        nodes = np.array(calib[rid]["fit"]["nodes"])
        entry, real, twin, (a, b) = run_entry(take, rows, nodes)
        fit = calib[rid]["fit"]
        scores = [r[4] for r in rows]
        entry.update(scenario=take.scenario, calib_rms_cm=fit["rms_cm"],
                     fit_median=float(np.median(scores)), fit_low=float(min(scores)))
        entries[rid], tracks[rid] = entry, rows
        cameras[rid] = geometry.Camera.from_json(calib[rid]["camera"])
        smooth = evaluate.clean(real)
        w0, _ = evaluate.motion_window(twin)
        paths[rid] = smooth[a:b + 1, 1:3]
        keep = list(range(max(a - 15, 0), min(b + 16, len(smooth)), 3))
        with open(os.path.join(OUT, "tracks", rid + ".json"), "w") as f:
            json.dump({"id": rid, "columns": ["t_s_from_motion_start", "x_cm", "y_cm", "heading_deg"],
                       "measured": [[round(float(smooth[i, 0] - smooth[a, 0]), 3), round(float(smooth[i, 1]), 2),
                                     round(float(smooth[i, 2]), 2), round(math.degrees(smooth[i, 3]), 1)]
                                    for i in keep],
                       "twin_timed": [[round(float(t - twin[w0, 0]), 3), round(float(x), 2), round(float(y), 2)]
                                      for t, x, y in twin[w0::5, :3]],
                       "twin_path": [[round(float(x), 2), round(float(y), 2)] for x, y in twin[::5, 1:3]]},
                      f, separators=(",", ":"))

    missions = [e for i, e in entries.items() if not takes.TAKES[i].script]
    scenarios = sorted({e["scenario"] for e in missions})
    repeat = {s: repeatability([paths[i] for i, e in entries.items() if e["scenario"] == s])
              for s in scenarios if all(e["path_cm"] >= DRIVE_CM for e in missions if e["scenario"] == s)}
    driving = [e for e in entries.values() if e["xt_rms"] is not None]
    offsets = np.median(np.stack([np.array(calib[i]["fit"]["nodes"]) for i in takes.TAKES]), axis=0)
    offsets -= np.array([[[c * geometry.SPACING, r * geometry.SPACING] for c in range(3)] for r in range(3)])
    summary = {
        "videos": len(entries), "usable": len(entries),
        "cross_track": pooled(driving), "cross_track_grid_corrected": pooled(driving, "grid_xt"),
        "end_cm_missions_that_drive": [min(e["end_cm"] for e in missions if e["xt_rms"] is not None),
                                       max(e["end_cm"] for e in missions if e["xt_rms"] is not None)],
        "repeatability": repeat,
        "tracker": {"hand_points": hand_check(tracks, cameras),
                    "grid_fit_rms_cm": [min(e["calib_rms_cm"] for e in entries.values()),
                                        max(e["calib_rms_cm"] for e in entries.values())]},
        "grid_node_offset_max_cm": float(np.hypot(offsets[..., 0], offsets[..., 1]).max()),
        "tape_nodes_cm": np.median(np.stack([np.array(calib[i]["fit"]["nodes"]) for i in takes.TAKES]), axis=0).round(2).tolist(),
    }
    with open(os.path.join(OUT, "metrics.json"), "w") as f:
        json.dump({"summary": summary, "runs": entries}, f, indent=1)
    return summary, entries


if __name__ == "__main__":
    summary, entries = main(sys.argv[1])
    print(json.dumps(summary, indent=1))
    fmt = lambda v: "  -  " if v is None else "%5.2f" % v
    for rid, e in entries.items():
        print("%-24s xt %s/%s/%s grid %s time %s/%s end %5.2f hd %+4.0f path %3.0f T %s twin %s" % (
            rid, fmt(e["xt_mean"]), fmt(e["xt_rms"]), fmt(e["xt_max"]), fmt(e["grid_xt_rms"]),
            fmt(e["time_mean"]), fmt(e["time_max"]), e["end_cm"], e["end_heading_deg"], e["path_cm"],
            e["turns_deg"], e["twin_turns_deg"]))
