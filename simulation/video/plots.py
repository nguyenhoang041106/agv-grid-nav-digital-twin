"""Draw the comparison figures from results/video_compare/ (no videos needed).

    python simulation/video/plots.py
"""

import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "video_compare")
REAL, TWIN, INK, MUTE, GRID, TAPE = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6", "#d9d9d9"

plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": MUTE, "xtick.color": MUTE,
                     "ytick.color": MUTE, "axes.edgecolor": GRID, "axes.spines.top": False,
                     "axes.spines.right": False, "savefig.dpi": 140, "savefig.bbox": "tight"})


def load():
    with open(os.path.join(OUT, "metrics.json")) as f:
        m = json.load(f)
    tracks = {}
    for rid in m["runs"]:
        with open(os.path.join(OUT, "tracks", rid + ".json")) as f:
            tracks[rid] = json.load(f)
    return m, tracks


def title(rid):
    name, take = rid.rsplit("_t", 1)
    head = name.split("_")[0]
    return "%s take %s" % (head, take)


def paths(m, tracks):
    nodes = np.array(m["summary"]["tape_nodes_cm"])
    fig, axes = plt.subplots(4, 5, figsize=(12, 10.4))
    for ax, (rid, e) in zip(axes.flat, m["runs"].items()):
        for line in list(nodes) + list(nodes.transpose(1, 0, 2)):
            ax.plot(line[:, 0], line[:, 1], color=TAPE, lw=6, solid_capstyle="projecting", zorder=0)
        twin = np.array(tracks[rid]["twin_path"])
        real = np.array(tracks[rid]["measured"])[:, 1:3]
        ax.plot(twin[:, 0], twin[:, 1], color=TWIN, lw=2, ls=(0, (4, 2)), label="twin", zorder=2)
        ax.plot(real[:, 0], real[:, 1], color=REAL, lw=1.6, label="measured from video", zorder=3)
        ax.plot(*real[-1], "o", color=REAL, ms=5, zorder=4)
        if e["xt_rms"] is None:
            note = "turns only, end %.1f cm apart" % e["end_cm"]
            x, y = real[0]
            ax.set_xlim(x - 9, x + 9)
            ax.set_ylim(y + 9, y - 9)
        else:
            note = "cross-track RMS %.1f, max %.1f cm" % (e["xt_rms"], e["xt_max"])
            ax.set_xlim(-8, 68)
            ax.set_ylim(68, -8)
        ax.set_aspect("equal")
        ax.set_title("%s\n%s" % (title(rid), note), fontsize=8.5)
        ax.tick_params(labelsize=7, length=0)
    for ax in axes.flat[len(m["runs"]):]:
        ax.axis("off")
    handles, labels = axes.flat[0].get_legend_handles_labels()
    axes.flat[-1].legend(handles[::-1], labels[::-1], loc="center", frameon=False, fontsize=10)
    fig.suptitle("Path of the drive-axle midpoint, cm (x east, y south). Grey: the tape as measured. Dot: where it stopped.",
                 fontsize=10, color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "paths.png"))
    plt.close(fig)


def errors(m):
    runs = [(rid, e) for rid, e in m["runs"].items() if e["xt_rms"] is not None]
    fig, ax = plt.subplots(figsize=(8, 5))
    y = np.arange(len(runs))
    ax.barh(y, [e["xt_rms"] for _, e in runs], height=0.62, color=REAL, label="RMS")
    ax.plot([e["xt_max"] for _, e in runs], y, "|", color=INK, ms=11, mew=2, label="maximum")
    for i, (_, e) in enumerate(runs):
        ax.text(e["xt_rms"] - 0.04, i, "%.1f" % e["xt_rms"], va="center", ha="right", color="white", fontsize=8)
    floor = m["summary"]["tracker"]["hand_points"]["rms_cm"]
    ax.axvline(floor, color=INK, lw=1, ls=":", label="tracker error, %.1f cm" % floor)
    ax.set_yticks(y, [title(r) for r, _ in runs])
    ax.set_ylim(len(runs) - 0.3, -0.7)
    ax.set_xlabel("sideways distance from the twin's path, cm")
    ax.xaxis.grid(True, color=GRID)
    ax.set_axisbelow(True)
    ax.tick_params(length=0)
    ax.legend(frameon=False, loc="lower left", bbox_to_anchor=(0, 0.99), ncol=3, fontsize=8)
    ax.set_title("Cross-track error against the untuned twin", loc="left", fontsize=10, pad=22)
    fig.savefig(os.path.join(OUT, "cross_track.png"))
    plt.close(fig)


def over_time(m, tracks):
    """Distance between the two robots at the same moment after they start."""
    groups = ["M0_nobox", "M1_box_1_0", "M2_box_1_1", "M3_box_1_0_box_1_2"]
    fig, axes = plt.subplots(1, 4, figsize=(12, 2.8), sharey=True)
    for ax, g in zip(axes, groups):
        for k in (1, 2, 3):
            rid = "%s_t%d" % (g, k)
            real = np.array(tracks[rid]["measured"])
            twin = np.array(tracks[rid]["twin_timed"])
            t = np.arange(0.0, max(real[-1, 0], twin[-1, 0]), 0.1)
            d = np.hypot(np.interp(t, real[:, 0], real[:, 1]) - np.interp(t, twin[:, 0], twin[:, 1]),
                         np.interp(t, real[:, 0], real[:, 2]) - np.interp(t, twin[:, 0], twin[:, 2]))
            ax.plot(t, d, color=REAL, lw=1.3, alpha=0.75)
        ax.set_title(g.split("_")[0] + " (3 takes)", fontsize=9)
        ax.set_xlabel("s after the start of motion")
        ax.yaxis.grid(True, color=GRID)
        ax.tick_params(length=0)
    axes[0].set_ylabel("distance at the same time, cm")
    fig.savefig(os.path.join(OUT, "error_over_time.png"))
    plt.close(fig)


def turn_chart(m):
    fig, ax = plt.subplots(figsize=(6.4, 3.4))
    names = ["1: L", "2: R", "3: U", "4: U"]
    twin = [abs(v) for v in m["runs"]["T4_turns_t1"]["twin_turns_deg"]]
    for i, v in enumerate((90, 90, 180, 180)):
        ax.plot([i - 0.3, i + 0.3], [v, v], color=GRID, lw=5, zorder=1, label="commanded" if i == 0 else None)
    ax.plot(range(4), twin, "D", color=TWIN, ms=8, label="twin", zorder=3)
    for k, dx, mk in ((1, -0.12, "o"), (2, 0.12, "s")):
        got = [abs(v) for v in m["runs"]["T4_turns_t%d" % k]["turns_deg"]]
        ax.plot(np.arange(4) + dx, got, mk, color=REAL, ms=8, label="measured, take %d" % k, zorder=4)
        for i, v in enumerate(got):
            ax.annotate("%d" % v, (i + dx, v), textcoords="offset points",
                        xytext=(-13 if k == 1 else 13, -3), ha="center", fontsize=7.5, color=MUTE)
    ax.set_xticks(range(4), names)
    ax.set_ylim(60, 210)
    ax.set_ylabel("angle turned, degrees")
    ax.tick_params(length=0)
    ax.legend(frameon=False, loc="upper left", fontsize=8)
    ax.set_title("T4: turns on the centre crossing", loc="left", fontsize=10)
    fig.savefig(os.path.join(OUT, "t4_turns.png"))
    plt.close(fig)


if __name__ == "__main__":
    metrics, all_tracks = load()
    paths(metrics, all_tracks)
    errors(metrics)
    over_time(metrics, all_tracks)
    turn_chart(metrics)
    print("figures written to", OUT)
