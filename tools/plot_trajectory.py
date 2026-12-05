#!/usr/bin/env python3
"""Plot a pick_place trajectory CSV (from `pick_place --csv`): path, speed,
acceleration, jerk and joint velocities, to check smoothness.

    python3 tools/plot_trajectory.py plan.csv -o plan.png
"""
import argparse
import csv

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load(path):
    rows = list(csv.DictReader(open(path)))
    f = lambda k: np.array([float(r[k]) for r in rows])
    return {
        "t": f("t"), "step": np.array([int(r["step"]) for r in rows]), "label": [r["label"] for r in rows],
        "q": np.stack([f(f"q{i}") for i in range(6)], 1), "p": np.stack([f("x"), f("y"), f("z")], 1),
        "v": np.stack([f("vx"), f("vy"), f("vz")], 1),
        "width": f("width") if "width" in rows[0] else None,
        "tip": f("tip_above_table") if "tip_above_table" in rows[0] else None,
        "low": f("low_above_table") if "low_above_table" in rows[0] else None,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("-o", "--out", default="trajectory.png")
    a = ap.parse_args()
    d = load(a.csv)
    t, p, q, step = d["t"], d["p"], d["q"], d["step"]
    dt = np.median(np.diff(t))
    # Derivatives per motion (motions are separate rest-to-rest segments).
    acc = np.zeros_like(p); jerk = np.zeros_like(p); qd = np.zeros_like(q)
    for s in np.unique(step):
        m = step == s
        v = d["v"][m]
        acc[m] = np.gradient(v, dt, axis=0)
        jerk[m] = np.gradient(acc[m], dt, axis=0)
        qd[m] = np.gradient(q[m], dt, axis=0)

    grip = d["width"] is not None
    fig = plt.figure(figsize=(14, 14 if grip else 11))
    gs = fig.add_gridspec(5 if grip else 4, 2, height_ratios=[1.4, 1, 1, 1, 1.2] if grip else [1.4, 1, 1, 1])
    ax = fig.add_subplot(gs[0, 0])
    for s in np.unique(step):
        m = step == s
        ax.plot(p[m, 1] * 1e3, p[m, 2] * 1e3, label=d["label"][np.argmax(m)])
    ax.set(xlabel="y [mm]", ylabel="z [mm]", title="TCP path, side view (y-z)")
    ax.legend(fontsize=7); ax.grid(alpha=.3)
    ax = fig.add_subplot(gs[0, 1])
    for s in np.unique(step):
        m = step == s
        ax.plot(p[m, 1] * 1e3, p[m, 0] * 1e3)
    ax.set(xlabel="y [mm]", ylabel="x [mm]", title="TCP path, top view"); ax.set_aspect("equal"); ax.grid(alpha=.3)

    def series(row, y, title, unit, labels=None):
        ax = fig.add_subplot(gs[row, :])
        ax.plot(t, y, lw=1)
        ax.set(title=title, ylabel=unit); ax.grid(alpha=.3)
        if labels: ax.legend(labels, fontsize=7, ncol=6)
        return ax

    series(1, np.c_[np.linalg.norm(d["v"], axis=1), np.linalg.norm(d["v"][:, :2], axis=1), d["v"][:, 2]],
           "TCP velocity", "m/s", ["|v|", "|v_xy|", "v_z"])
    series(2, np.c_[np.linalg.norm(acc, axis=1), np.linalg.norm(jerk, axis=1) / 10],
           "TCP acceleration and jerk / 10", "m/s², m/s³ / 10", ["|a|", "|j| / 10"])
    ax = series(3, qd, "Joint velocities", "rad/s", ["base", "shoulder", "elbow", "wrist 1", "wrist 2", "wrist 3"])
    if grip:
        ax = fig.add_subplot(gs[4, :])
        ax.plot(t, d["tip"] * 1e3, lw=1.2, label="fingertips above table")
        ax.plot(t, d["low"] * 1e3, lw=1, ls="--", label="lowest point (incl. held block)")
        ax.set(ylabel="mm", title="Clearance to the table (zoomed to 0-60 mm)", ylim=(0, 60)); ax.grid(alpha=.3)
        ax2 = ax.twinx()
        ax2.plot(t, d["width"] * 1e3, color="tab:green", lw=1, alpha=.7, label="gripper opening")
        ax2.set_ylabel("opening [mm]", color="tab:green")
        ax.legend(loc="upper left", fontsize=7); ax2.legend(loc="upper right", fontsize=7)
        # shade gripper actions
        for s in np.unique(step):
            m = step == s
            if np.all(np.abs(d["v"][m]).max() == 0) and d["width"][m].ptp() > 0:
                ax.axvspan(t[m][0], t[m][-1], color="tab:green", alpha=.12)
        ax.set_xlabel("time [s] (green bands: gripper closing / opening)")
        print(f"closest fingertip approach to the table {d['tip'].min()*1e3:.1f} mm, "
              f"lowest point incl. held block {d['low'].min()*1e3:.1f} mm")
    else:
        ax.set_xlabel("time in motion [s]")
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    print(f"wrote {a.out}")
    print(f"peak |a| {np.abs(acc).max():.2f} m/s², peak |jerk| {np.linalg.norm(jerk, axis=1).max():.2f} m/s³, "
          f"largest acceleration step between samples {np.abs(np.diff(acc, axis=0)).max():.4f} m/s²")


if __name__ == "__main__":
    main()
