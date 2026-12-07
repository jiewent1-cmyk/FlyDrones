#!/usr/bin/env python
"""The person detector and the follow layer's bookkeeping on the 12-03 flight recordings.

The recordings are the ground console's view (192x144, gray, about 10 Hz); each frame is scaled up to 640x480 so that
the windows and the lens model are the ones the Pi will use. That is a harder picture than the camera's own (a person
4 m away is 28 pixels tall before scaling) and it has no colour. Every second frame (5 Hz) goes through
PersonThread.step, and PersonFollow runs on the recorded poses as if TRACK were on (its commands go nowhere: the
drone flew what it flew). What can be checked without labels:

  * how often somebody is found, and how long a lock lasts;
  * whether a locked person stays put on the map while the drone turns and moves (the pilot mostly stood still):
    the spread of the map position inside one lock tests detection, lens, range rule and pose timing together;
  * where the locked people are: outside the 6.1 m cage or not.

    PYTHONPATH=src:ecps295 python ecps295/experiments/person_follow_20261206/eval_recordings.py DIR [--size 320] [--sheet OUT.png]

DIR: one .npz per recording (f = frames, m = time, x, y, altitude, yaw deg, in control), as for lens_from_turns.py.
Writes recordings_<size>.csv (one row per frame used) next to this file. --sheet saves a contact sheet of locked
frames for looking at (it shows people: keep it out of the repository).
"""
import argparse
import csv
import glob
import math
import os
import types
from pathlib import Path

import cv2
import ecps_person as P
import numpy as np
from person_sim import make_pilot

from flydrones.motor import FlightCommand

HERE = Path(__file__).resolve().parent
ap = argparse.ArgumentParser()
ap.add_argument("dir")
ap.add_argument("--size", type=int, default=320)
ap.add_argument("--model", default="")
ap.add_argument("--sheet", default="")
ap.add_argument("--every", type=int, default=2, help="use every n-th recorded frame (2 = 5 Hz)")
a = ap.parse_args()
model = a.model or os.path.expanduser(f"~/models/ecps295/nanodet-plus-m_{a.size}.onnx")
det = P.PersonDetector(model, "nanodet", a.size, 0.35)
lens = P.Lens()
rows, tracks, shots = [], [], []
for f in sorted(glob.glob(os.path.join(a.dir, "*.npz"))):
    z = np.load(f)
    F, M = z["f"], z["m"]
    rec = os.path.basename(f)[:-4]
    if len(F) < 50:
        continue
    pilot = make_pilot({"search_s": 1e9}, fence=2.0)
    th = P.PersonThread(None, det, lens)
    tg = pilot.target
    tg.source = th
    tg.start(0.0)
    cur = None  # the running lock: [lock number, [(t, n, e, range, score)]]
    for i in range(len(F)):
        t, x, y, alt, yaw, _ctl = M[i]
        tel = types.SimpleNamespace(t=float(t), x_m=float(x), y_m=float(y), yaw_deg=float(yaw), alt_m=float(alt))
        pilot._t = float(t - M[0, 0])
        tg.update(pilot, FlightCommand(), tel, pilot._t)  # consumes the previous frame's answer (one recorded frame later)
        if i % a.every:
            continue
        big = cv2.cvtColor(cv2.resize(F[i], (640, 480), interpolation=cv2.INTER_CUBIC), cv2.COLOR_GRAY2BGR)
        obs = th.step(big, float(t))
        best = max(obs, key=lambda o: o.score, default=None)
        d = tg.last_det if tg._locked and tg.last_det is not None and abs(tg.last_det.stamp - (t - (M[i, 0] - M[i - a.every, 0] if i >= a.every else 0))) < 1e-6 else None
        rows.append({"rec": rec, "t": round(float(t - M[0, 0]), 2), "x": round(float(x), 3), "y": round(float(y), 3), "yaw": round(float(yaw), 1), "alt": round(float(alt), 2),
                     "win": th.window[2], "n": len(obs), "score": round(best.score, 2) if best else "", "range": round(best.range_m, 2) if best and best.range_m else "",
                     "how": best.how if best else "", "bearing": round(best.bearing_deg, 1) if best else "", "state": tg.state, "lock": tg.locks if tg._locked else 0,
                     "est_n": round(tg.est[0], 2) if tg.est else "", "est_e": round(tg.est[1], 2) if tg.est else ""})
        if tg._locked and tg.est is not None:
            if cur is None or cur[0] != (rec, tg.locks):
                cur = [(rec, tg.locks), []]
                tracks.append(cur)
            if d is not None and d.range_m is not None:
                wb = math.radians(rows[-2]["yaw"] + d.bearing_deg) if len(rows) > 1 else 0.0
                cur[1].append((float(t), rows[-2]["x"] + d.range_m * math.cos(wb), rows[-2]["y"] + d.range_m * math.sin(wb), d.range_m, d.score))
            if a.sheet and best is not None and len(shots) < 400 and i % 20 == 0:
                im = big.copy()
                for o in obs:
                    bx = [int(o.box[0] * 640), int(o.box[1] * 480), int(o.box[2] * 640), int(o.box[3] * 480)]
                    cv2.rectangle(im, (bx[0], bx[1]), (bx[2], bx[3]), (0, 200, 255) if o is best else (120, 120, 120), 2)
                    cv2.putText(im, f"{o.score:.2f} {o.range_m:.1f}m" if o.range_m else f"{o.score:.2f}", (bx[0], max(12, bx[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
                cv2.putText(im, f"{rec[9:]} t{rows[-1]['t']:.0f} {tg.state} lock {tg.locks}", (6, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
                shots.append(cv2.resize(im, (320, 240)))
        else:
            cur = None
with open(HERE / f"recordings_{a.size}.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)

n = len(rows)
print(f"network input {a.size}: {n} frames at {10 / a.every:.0f} Hz ({n * a.every / 600:.1f} min), {float(np.mean(det.ms)):.1f} ms per window on this computer\n")
print("| recording | frames | with a box (score 0.35+) | with a clear box (0.5+) | locked | locks | longest lock, s |\n|---|---|---|---|---|---|---|")
for rec in sorted({r["rec"] for r in rows}):
    rr = [r for r in rows if r["rec"] == rec]
    tk = [tr for tr in tracks if tr[0][0] == rec]
    longest = max((tr[1][-1][0] - tr[1][0][0] for tr in tk if len(tr[1]) > 1), default=0.0)
    print(f"| {rec[9:]} | {len(rr)} | {sum(r['n'] > 0 for r in rr) / len(rr) * 100:.0f} % | {sum(r['score'] != '' and r['score'] >= 0.5 for r in rr) / len(rr) * 100:.0f} % | "
          f"{sum(r['lock'] > 0 for r in rr) / len(rr) * 100:.0f} % | {len(tk)} | {longest:.0f} |")
good = [tr for tr in tracks if len(tr[1]) >= 10]
print(f"\nlocks with 10 or more matched frames: {len(good)} of {len(tracks)}\n")
print("| recording, lock | matched frames | lasted, s | median range, m | spread of the person's map position, m (median distance from the lock's median) | distance of that position from the take-off point, m |\n|---|---|---|---|---|---|")
sp_all = []
for (rec, k), pts in good:
    p = np.array(pts)
    med = np.median(p[:, 1:3], axis=0)
    sp = float(np.median(np.hypot(p[:, 1] - med[0], p[:, 2] - med[1])))
    sp_all.append(sp)
    print(f"| {rec[9:]} #{k} | {len(p)} | {p[-1, 0] - p[0, 0]:.0f} | {np.median(p[:, 3]):.1f} | {sp:.2f} | {math.hypot(*med):.1f} |")
if sp_all:
    print(f"\nspread over the {len(good)} locks: median {np.median(sp_all):.2f} m, worst {max(sp_all):.2f} m")
if a.sheet and shots:
    cols = 6
    shots = shots[:: max(1, len(shots) // 48)][:48]
    while len(shots) % cols:
        shots.append(np.zeros_like(shots[0]))
    cv2.imwrite(a.sheet, np.vstack([np.hstack(shots[k:k + cols]) for k in range(0, len(shots), cols)]))
    print("sheet:", a.sheet)
