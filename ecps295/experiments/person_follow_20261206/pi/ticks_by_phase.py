import csv, json, sys, glob, os
import numpy as np
ph = json.load(open("/root/person_bench/phases.json"))["phases"]
d = sorted(glob.glob("/opt/ecps295/logs/*_guided"), key=os.path.getmtime)[-1]
rows = list(csv.DictReader(open(d + "/ticks.csv")))
mono = np.array([float(r["mono"]) for r in rows]); dt = np.array([float(r["dt_ms"] or "nan") for r in rows]); cp = np.array([float(r["compute_ms"] or "nan") for r in rows])
br = np.array([float(r["ms_brain"] or "nan") for r in rows])
print("run", d, "in_control", sorted({r["in_control"] for r in rows[-2000:]}), "armed", sorted({r["armed"] for r in rows[-2000:]}))
for p in ph:
    m = (mono >= p["t0"]) & (mono <= p["t1"])
    if m.sum() == 0: print(p["name"], "no ticks"); continue
    c, t, b = cp[m], dt[m], br[m]
    print(f"{p['name']:12s} ticks {m.sum():5d} | compute p50 {np.nanpercentile(c,50):5.1f} p95 {np.nanpercentile(c,95):5.1f} p99 {np.nanpercentile(c,99):5.1f} max {np.nanmax(c):5.1f} | >50 ms {int((c>50).sum())} | brain p50 {np.nanpercentile(b,50):5.1f} | dt p50 {np.nanpercentile(t,50):5.1f} max {np.nanmax(t):6.1f}")
