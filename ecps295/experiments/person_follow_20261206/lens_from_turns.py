#!/usr/bin/env python
"""The camera's lens from the drone's own yaw turns (2026-12-06).

Person following needs angles from pixels (distance = body height / angle), and nobody had measured the lens: the
marker detector assumed 70 deg, the Gazebo camera 120 deg. A yaw turn measures it without a target: while the drone
turns by d(yaw), a far scene shifts by (dr/dtheta) d(yaw) pixels, and for the lens model r = f tan(k theta) / k the
shift per radian at r pixels from the centre is f + (k^2 / f) r^2: a straight line in r^2. Its intercept is f, and
k follows from the slope.

    python lens_from_turns.py                 # fit lens_turns.csv (in this folder), print, write figures/fig1_lens.png
    python lens_from_turns.py --frames DIR    # measure again from recordings and rewrite lens_turns.csv first

DIR holds one .npz per recording: f = (N, 144, 192) uint8 frames at about 10 Hz (the console recording's view),
m = (N, 6) float: time s, x, y, altitude, yaw deg, in control. A turn is a run of frames with the yaw rate above
12 deg/s in one direction, 25 deg or more in total, with a clear image shift between each pair. The shift is measured
by phase correlation in 11 vertical strips 48 px wide, and summed over the turn before dividing by the yaw change, so
that the timing error between a frame and its yaw only counts at the two ends.
"""
import argparse
import csv
import glob
import math
import os
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
W, HW = 192, 24
CENTRES = [24, 40, 56, 72, 88, 96, 104, 120, 136, 152, 168]
HANN_R2 = HW * HW * (1 / 3 - 2 / math.pi**2)  # mean squared offset under a Hann window of half width HW


def measure(frames_dir: str) -> list[dict]:
    import cv2

    def shift(a, b, x0, x1):
        a, b = a[20:124, x0:x1].astype(np.float32), b[20:124, x0:x1].astype(np.float32)
        win = cv2.createHanningWindow((a.shape[1], a.shape[0]), cv2.CV_32F)
        (dx, _), resp = cv2.phaseCorrelate(a - a.mean(), b - b.mean(), win)
        return dx, resp

    rows = []
    for f in sorted(glob.glob(os.path.join(frames_dir, "*.npz"))):
        z = np.load(f)
        F, M = z["f"], z["m"]
        t, yaw = M[:, 0], np.degrees(np.unwrap(np.radians(M[:, 4])))
        n, dt = len(F), np.diff(M[:, 0])
        rate = np.diff(yaw) / np.maximum(dt, 1e-3)
        full = [shift(F[i], F[i + 1], 0, W) for i in range(n - 1)]
        ok = lambda j: abs(rate[j]) > 12 and 0.05 < dt[j] < 0.35 and full[j][1] > 0.15  # noqa: E731
        i = 0
        while i < n - 1:
            if not ok(i):
                i += 1
                continue
            j = i
            while j < n - 1 and ok(j) and rate[j] * rate[i] > 0:
                j += 1
            tot = yaw[j] - yaw[i]
            if abs(tot) >= 25:
                row = {"rec": os.path.basename(f)[:-4], "t0": round(float(t[i] - t[0]), 1), "dur_s": round(float(t[j] - t[i]), 2), "dyaw_deg": round(float(tot), 2)}
                for c in CENTRES:
                    s, good = 0.0, True
                    for q in range(i, j):
                        dx, r = shift(F[q], F[q + 1], c - HW, c + HW)
                        if r < 0.1 or abs(dx - full[q][0]) > 6:  # this strip lost the scene (sky, a blank wall)
                            good = False
                            break
                        s += dx
                    row[f"x{c}"] = round(-s / tot, 4) if good else ""
                rows.append(row)
            i = j + 1
    return rows


def fit(rows: list[dict]) -> dict:
    r2, m, n, spread = [], [], [], []
    for c in CENTRES:
        v = np.array([float(r[f"x{c}"]) for r in rows if r[f"x{c}"] not in ("", None)])
        if len(v) < 5:
            continue
        r2.append((c - W / 2) ** 2 + HANN_R2)
        m.append(np.median(v) * 180 / math.pi)  # px per radian
        n.append(len(v))
        spread.append((np.percentile(v, 25), np.percentile(v, 75)))
    A = np.vstack([np.ones(len(r2)), r2]).T
    (f, b), *_ = np.linalg.lstsq(A, np.array(m), rcond=None)
    k = math.sqrt(max(b, 0.0) * f)
    half = lambda r: math.degrees(math.atan(k * r / f) / k)  # noqa: E731
    return {"f_px": f, "f_frac": f / W, "k": k, "hfov": 2 * half(W / 2), "vfov": 2 * half(W * 0.375), "r2": r2, "m": m, "n": n, "spread": spread,
            "resid": (np.array(m) - A @ np.array([f, b])).tolist()}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", default="")
    a = ap.parse_args()
    path = HERE / "lens_turns.csv"
    if a.frames:
        rows = measure(a.frames)
        with open(path, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    rows = list(csv.DictReader(open(path)))
    r = fit(rows)
    print(f"{len(rows)} turns, {sum(abs(float(x['dyaw_deg'])) for x in rows):.0f} deg of yaw in all\n")
    print("| strip centre, px from the image centre | turns | image shift, px per deg of yaw (median) | middle half of the turns |\n|---|---|---|---|")
    cs = [c for c in CENTRES if sum(x[f"x{c}"] not in ("", None) for x in rows) >= 5]
    for c, mm, nn, sp in zip(cs, r["m"], r["n"], r["spread"]):
        print(f"| {c - W // 2:+d} | {nn} | {mm * math.pi / 180:.3f} | {sp[0]:.3f} to {sp[1]:.3f} |")
    print(f"\nfit: f = {r['f_px']:.1f} px at {W} px width (f / width = {r['f_frac']:.3f}), k = {r['k']:.2f} (1 pinhole, 0.5 stereographic, 0 equidistant)")
    print(f"field of view: {r['hfov']:.0f} deg across, {r['vfov']:.0f} deg up-down; residuals {min(r['resid']):+.1f} to {max(r['resid']):+.1f} px/rad")
    for name, ff in (("70 deg pinhole (marker config)", 0.5 / math.tan(math.radians(35))), ("120 deg equidistant (Gazebo camera)", 0.5 / math.radians(60))):
        print(f"a person's distance read with {name}: {ff / r['f_frac']:.2f} x the true one near the image centre")

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"figure.dpi": 150, "savefig.dpi": 150, "savefig.bbox": "tight", "font.size": 10, "axes.titlesize": 11,
                         "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": 0.3, "figure.facecolor": "white"})
    BLUE, ORANGE, INK = "#0072B2", "#E69F00", "#1a1a1a"
    fig, ax = plt.subplots(figsize=(6.6, 3.7))
    xs = np.array([c - W / 2 for c in cs])
    for c in cs:
        v = [float(x[f"x{c}"]) for x in rows if x[f"x{c}"] not in ("", None)]
        ax.plot(np.full(len(v), c - W / 2), v, "o", ms=3, color=BLUE, alpha=0.25, zorder=2)
    ax.plot(xs, np.array(r["m"]) * math.pi / 180, "o", ms=6, color=BLUE, zorder=4, label="median of the turns")
    rr = np.linspace(-80, 80, 161)
    ax.plot(rr, (r["f_px"] + r["k"] ** 2 / r["f_px"] * (rr**2 + HANN_R2)) * math.pi / 180, color=INK, lw=1.4, zorder=3, label=f"fit: f = {r['f_frac']:.2f} x width, k = {r['k']:.2f} ({r['hfov']:.0f} deg across)")
    for name, ff, kk, ls in (("70 deg pinhole (marker config)", 0.5 / math.tan(math.radians(35)) * W, 1.0, (0, (4, 3))), ("120 deg equidistant (Gazebo camera)", 0.5 / math.radians(60) * W, 1e-6, (0, (1, 2)))):
        ax.plot(rr, (ff + kk**2 / ff * (rr**2 + HANN_R2)) * math.pi / 180, color=ORANGE, lw=1.2, ls=ls, zorder=1, label=name)
    ax.set_xlabel("strip centre, px from the image centre (192 px frame)")
    ax.set_ylabel("image shift, px per deg of yaw")
    ax.set_ylim(0, 4.2)
    ax.legend(frameon=False, fontsize=8, loc="upper center", ncol=2)
    ax.set_title("The lens from 43 yaw turns of the 12-03 flights", loc="left")
    (HERE / "figures").mkdir(exist_ok=True)
    fig.savefig(HERE / "figures" / "fig1_lens.png")
    print("\nfigures/fig1_lens.png")
