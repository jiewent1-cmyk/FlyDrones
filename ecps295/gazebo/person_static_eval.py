"""The person detector on the frames of person_static.py (2026-12-06): who is found, at what distance error.

    python person_static_eval.py <frames dir> [--model ~/models/ecps295/nanodet-plus-m_320.onnx] [--size 320]

For each frame: the four search windows (whole frame, three horizon windows) and the window the follow layer would
ask for around the person. A detection counts when its bearing is within 8 deg of the truth. Writes <dir>/eval.csv
and prints the table by distance.
"""
import argparse
import csv
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from ecps_person import Lens, PersonDetector, PersonThread, person_range  # noqa: E402

GZ_LENS = {"f_frac": 0.4775, "k": 0.001, "pitch_deg": 12.0}  # model.sdf front_camera: 120 deg equidistant, 12 deg down

ap = argparse.ArgumentParser()
ap.add_argument("dir")
ap.add_argument("--model", default="~/models/ecps295/nanodet-plus-m_320.onnx")
ap.add_argument("--size", type=int, default=320)
ap.add_argument("--score", type=float, default=0.35)
ap.add_argument("--cam-fwd", type=float, default=0.0926, help="camera ahead of the drone's origin [m]")
ap.add_argument("--threads", type=int, default=2, help="OpenCV threads (all cores would disturb flights running beside this)")
a = ap.parse_args()

cv2.setNumThreads(a.threads)
d = Path(a.dir)
det = PersonDetector(os.path.expanduser(a.model), "nanodet", a.size, a.score)
rows = list(csv.DictReader(open(d / "truth.csv")))
out = []
empty = cv2.imread(str(d / "empty.png"))
if empty is not None:
    th = PersonThread(None, det, Lens(**GZ_LENS))
    th.alt_m = 1.0
    n = sum(len(th.step(empty, 1.0 + k)) for k in range(4))
    print("boxes in the empty frame (4 windows):", n)
for r in rows:
    img = cv2.imread(str(d / f"{int(r['k']):04d}.png"))
    dist, b, up = float(r["dist"]) - a.cam_fwd * math.cos(math.radians(float(r["bearing"]))), float(r["bearing"]), float(r["cam_up"])
    th = PersonThread(None, det, Lens(**GZ_LENS))
    th.alt_m = up
    best = {}
    for k in range(4):  # the search cycle: whole frame first? the order is the thread's own
        obs = th.step(img, 1.0 + k)
        kind = "wide" if th.wide else "band"
        for o in obs:
            if abs((o.bearing_deg - b + 180) % 360 - 180) < 8 and (kind not in best or o.score > best[kind].score):
                best[kind] = o
    th2 = PersonThread(None, det, Lens(**GZ_LENS))
    th2.alt_m = up
    th2.hint(b, math.degrees(math.atan2(1.7 - up, dist)), math.degrees(math.atan2(-up, dist)), now=10.0)
    obs = th2.step(img, 10.0)
    for o in obs:
        if abs((o.bearing_deg - b + 180) % 360 - 180) < 8 and ("hint" not in best or o.score > best["hint"].score):
            best["hint"] = o
    row = dict(r)
    for kind in ("wide", "band", "hint"):
        o = best.get(kind)
        row[f"{kind}_score"] = None if o is None else round(o.score, 3)
        row[f"{kind}_range"] = None if o is None or o.range_m is None else round(o.range_m, 3)
        row[f"{kind}_how"] = None if o is None else o.how
        row[f"{kind}_bearing"] = None if o is None else round(o.bearing_deg, 2)
        row[f"{kind}_cut"] = None if o is None else (o.cut + "/" + o.wcut)
    o = best.get("hint")  # the same box by the body-height rule alone (feet_deg 90: the feet rule never replaces it)
    rh = None if o is None else person_range(o, up, th2.height_m, th2.shoulder_m, feet_deg=90.0)[0]
    row["hint_range_h"] = None if rh is None else round(rh, 3)
    row["hint_ground"] = None if o is None or o.ground_m is None else round(o.ground_m, 3)
    out.append(row)

with open(d / "eval.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(out[0].keys()))
    w.writeheader()
    w.writerows(out)


def stat(sel, kind):
    hit = [r for r in sel if r[f"{kind}_score"] is not None]
    rng = [(r[f"{kind}_range"], float(r["dist"]) - a.cam_fwd) for r in hit if r[f"{kind}_range"] is not None]
    err = [x - t for x, t in rng]
    return (len(hit), len(sel), np.median(err) if err else float("nan"), np.percentile(np.abs(err), 90) if err else float("nan"),
            np.median([abs((r[f"{kind}_bearing"] - float(r["bearing"]) + 180) % 360 - 180) for r in hit]) if hit else float("nan"))


print(f"{'dist':>5} | " + " | ".join(f"{k:^31}" for k in ("whole frame", "horizon window", "hinted window")))
print(f"{'':>5} | " + " | ".join(f"{'found':>9} {'err med':>8} {'|e| p90':>7} {'brg':>4}" for _ in range(3)))
for dist in sorted({float(r["dist"]) for r in out}):
    sel = [r for r in out if float(r["dist"]) == dist]
    cells = []
    for kind in ("wide", "band", "hint"):
        h, n, med, p90, be = stat(sel, kind)
        cells.append(f"{h:>4}/{n:<4} {med:>+8.2f} {p90:>7.2f} {be:>4.1f}")
    print(f"{dist:>5.1f} | " + " | ".join(cells))
for key in ("name", "facing", "bearing"):
    for v in sorted({r[key] for r in out}):
        sel = [r for r in out if r[key] == v]
        print(f"{key}={v}: " + ", ".join(f"{kind} {stat(sel, kind)[0]}/{len(sel)}" for kind in ("wide", "band", "hint")))
print("rules used (hinted window):", {h: sum(r["hint_how"] == h for r in out) for h in sorted({str(r["hint_how"]) for r in out})})
