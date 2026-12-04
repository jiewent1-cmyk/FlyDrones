#!/usr/bin/env python
"""Run the cage-net detector (ecps295/ecps_net.py) over ground-console recordings and list every report.

A recording is the console's folder with ecl.bin (camera frames as sent to the console: 192 x 144 JPEG) and ecps.jsonl
(the companion's ticks: pose, armed, in control). Frames are used while the drone is armed and above 0.3 m, every second
one (10 Hz, the detector's rate on the aircraft).

    python eval_recordings.py                      # the 2026-12-03 recordings in ~/Library/Logs/ECPS Console
    python eval_recordings.py <folder> [<folder> ...] [key=value ...]   # other recordings / detector settings (JSON values)

Writes results.csv (one row per report), frames.csv (one row per analysed frame; at_net = inside a CHECKED window) and
approach.csv (the approach of 2026-12-03 15:25 that ended in the net) next to this file, and prints the totals.

CHECKED lists the times at which the drone was near a net, found by looking at the frames (not from this detector's own
output alone: every report and the frames with the highest counts outside them were looked at). A report inside such a
window counts as "net", any other as "false".
"""
import bisect
import csv
import datetime
import io
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))  # ecps295/
sys.path.insert(0, str(HERE.parents[1] / "deploy" / "console" / "tools"))
import ecps_net  # noqa: E402
import rec_read  # noqa: E402

DEFAULT_DIR = Path.home() / "Library" / "Logs" / "ECPS Console"
CHECKED = {
    "20261203_152505": [("15:25:44.0", "15:25:51.0", "flew into the net (AI in control)")],
    "20261203_152748": [("15:30:26.0", "15:30:32.0", "pilot, about 0.8 m from the net, sky behind it")],
    "20261203_153427": [("15:35:35.0", "15:35:42.0", "pilot, close to the net")],
    "20261203_154358": [("15:44:31.0", "15:44:37.5", "AI flying toward a net; fence turn at 15:44:34.0, the pilot took over at 15:44:34.3"),
                        ("15:45:35.0", "15:45:40.5", "AI flying toward a net; fence turn at 15:45:38.6, the pilot took over at 15:45:38.9")],
}
CONTACT = {"20261203_152505": (1.10, 1.13)}  # EKF position (north, east from the take-off point) at the contact


def decode(jpeg: bytes) -> np.ndarray | None:
    try:
        import cv2

        return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
    except ImportError:
        from PIL import Image

        return np.asarray(Image.open(io.BytesIO(jpeg)).convert("L"))


def tod(t: float) -> float:
    d = datetime.datetime.fromtimestamp(t)
    return d.hour * 3600 + d.minute * 60 + d.second + d.microsecond / 1e6


def sec(s: str) -> float:
    h, m, x = s.split(":")
    return int(h) * 3600 + int(m) * 60 + float(x)


def hms(t: float) -> str:
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-5]


def ticks(folder: Path) -> list[tuple]:
    out = []
    with open(folder / "ecps.jsonl") as f:
        for line in f:
            if '"k":"tick"' not in line:
                continue
            r = json.loads(line)
            m = r["m"]
            out.append((r["t"], m["tel"][0], m["tel"][1], m["tel"][2], m["tel"][3], m["arm"], m["ctl"]))
    return out


def run(folders: list[Path], cfg: dict) -> dict:
    reports, frames, approach, ms = [], [], [], []
    for folder in folders:
        rec = folder.name
        T = ticks(folder)
        if not T:
            continue
        tt = [x[0] for x in T]
        th = ecps_net.NetThread(lambda: (None, 0.0), cfg)
        wins = [(sec(a), sec(b), why) for a, b, why in CHECKED.get(rec, [])]
        cur = None
        i = -1
        for t, typ, body in rec_read.iter_records(str(folder / "ecl.bin")):
            if typ != rec_read.T_CAM:
                continue
            i += 1
            p = T[min(bisect.bisect_left(tt, t), len(T) - 1)]
            if abs(p[0] - t) > 0.5 or not p[5] or p[3] is None or p[3] < 0.3 or i % 2:
                continue
            img = decode(rec_read.parse_cam(body)["jpeg"])
            if img is None:
                continue
            o = th.step(img, t)
            ms.append(o.ms)
            r = math.hypot(p[1], p[2])
            d = math.hypot(p[1] - CONTACT[rec][0], p[2] - CONTACT[rec][1]) if rec in CONTACT else None
            frames.append({"recording": rec, "time": hms(t), "at_net": int(any(a <= tod(t) <= b for a, b, _ in wins)),
                           "in_control": int(bool(p[6])), "r_m": round(r, 2), "alt_m": round(p[3], 2),
                           "cells": round(o.cells, 1), "all_cells": round(o.all_cells, 1), "period_px": round(o.period_px, 1),
                           "dist_m": "" if o.dist_m is None else round(o.dist_m, 2), "hit": int(o.hit), "near": int(th.near)})
            if rec in CONTACT and sec("15:25:42.5") <= tod(t) <= sec("15:25:49.4"):
                approach.append({**frames[-1], "to_contact_m": round(d, 3)})
            if th.near and cur is None:
                w = [why for a, b, why in wins if a <= tod(t) <= b]
                cur = {"recording": rec, "from": hms(t), "to": hms(t), "frames": 0, "peak_cells": 0.0, "dist_m": "", "side": 0.0,
                       "in_control": int(bool(p[6])), "r_m": round(r, 2), "kind": "net" if w else "false", "what": w[0] if w else "",
                       "to_contact_m": "" if d is None else round(d, 2)}
                reports.append(cur)
            if th.near:
                cur["to"], cur["frames"] = hms(t), cur["frames"] + 1
                if o.cells > cur["peak_cells"]:
                    cur["peak_cells"], cur["dist_m"], cur["side"] = round(o.cells, 1), "" if o.dist_m is None else round(o.dist_m, 2), round(o.side, 2)
            else:
                cur = None
    return {"reports": reports, "frames": frames, "approach": approach, "ms": ms}


def write(name: str, rows: list[dict]) -> None:
    if not rows:
        return
    with open(HERE / name, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    cfg, folders = {}, []
    for a in sys.argv[1:]:
        if "=" in a and not Path(a).exists():
            k, v = a.split("=", 1)
            cfg[k] = json.loads(v)
        else:
            folders.append(Path(a))
    if not folders:
        folders = sorted(p for p in DEFAULT_DIR.glob("20261203_*") if (p / "ecl.bin").exists())
    res = run(folders, cfg)
    write("results.csv", res["reports"])
    write("frames.csv", res["frames"])
    write("approach.csv", res["approach"])
    fr = res["frames"]
    away = [f for f in fr if not f["at_net"]]
    for r in res["reports"]:
        print(f"  {r['recording']} {r['from']} - {r['to']}  {r['kind']:5s} {r['frames']:3d} frames, up to {r['peak_cells']:4.1f} cells, "
              f"{r['dist_m']} m, {'AI' if r['in_control'] else 'pilot'} flying, {r['r_m']} m from the take-off point"
              + (f", {r['to_contact_m']} m before the contact" if r["to_contact_m"] != "" else ""))
    nets = sum(r["kind"] == "net" for r in res["reports"])
    found = {(r["recording"], r["what"]) for r in res["reports"] if r["kind"] == "net"}
    todo = [(rec, why) for rec in sorted({f["recording"] for f in fr}) for _, _, why in CHECKED.get(rec, [])]
    print(f"{len(fr)} frames ({len(fr) / 600:.1f} min at 10 Hz) of {len({f['recording'] for f in fr})} recordings; "
          f"{len(found)} of {len(todo)} checked near-net moments reported ({nets} reports), {len(res['reports']) - nets} false reports")
    if away:
        c = np.array([f["cells"] for f in away])
        print(f"away from the nets ({len(away)} frames): cells median {np.median(c):.1f}, 99.9 % {np.percentile(c, 99.9):.1f}, max {c.max():.1f} "
              f"(needed for a hit: {ecps_net.NetDetector(cfg).cells_min:g}); single-frame hits {sum(f['hit'] for f in away)}")
    if res["ms"]:
        print(f"detector: {np.mean(res['ms']):.1f} ms per frame on this machine (95 % {np.percentile(res['ms'], 95):.1f} ms)")
