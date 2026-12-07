"""Person detector timing on the Pi, beside the running companion (no config change, no restart).
Parent: pinned to the A55 cores like PersonThread, builds the 320 / 416 input from a 640x480 frame the way the
companion does (take_window of the whole frame, then a horizon window), sends it to a DetectorChild (cpus 0-5,
threads N), waits for the boxes. Writes phases.json with monotonic start / end of each phase, to be matched with
the companion's ticks.csv (same CLOCK_MONOTONIC)."""
import json, os, sys, time
import numpy as np
sys.path[:0] = ["/opt/ecps295/ecps295", "/opt/ecps295/src"]
import cv2
import ecps_person as P

os.sched_setaffinity(0, set(range(6)))
rng = np.random.default_rng(1)
base = cv2.GaussianBlur(rng.integers(0, 255, (480, 640, 3), np.uint8), (9, 9), 3)
frames = [np.roll(base, 7 * i, axis=1) for i in range(20)]
W = P.search_windows(640, 480, 240, 240)
out = {"phases": []}

def phase(name, model, size, threads, secs, hz):
    det = P.DetectorChild(model, "nanodet", size, 0.35, 0.5, cpus="0-5", threads=threads) if "cpus" in P.DetectorChild.__init__.__code__.co_varnames else None
    if det is None:
        raise SystemExit("DetectorChild signature differs")
    t_start = time.monotonic(); rt, prep, n = [], [], 0
    while time.monotonic() - t_start < secs:
        t0 = time.monotonic()
        x0, y0, side = W[n % len(W)]
        img = P.take_window(frames[n % len(frames)], x0, y0, side, size)
        t1 = time.monotonic()
        det.infer(img)
        t2 = time.monotonic()
        prep.append(1e3 * (t1 - t0)); rt.append(1e3 * (t2 - t1)); n += 1
        if hz:
            time.sleep(max(0.0, 1.0 / hz - (time.monotonic() - t0)))
    t_end = time.monotonic()
    det.close()
    q = lambda v, p: round(float(np.percentile(v, p)), 1)
    rec = dict(name=name, size=size, threads=threads, hz=hz, t0=t_start, t1=t_end, n=n, rate_hz=round(n / (t_end - t_start), 2),
               infer_ms_p50=q(rt, 50), infer_ms_p95=q(rt, 95), infer_ms_max=round(max(rt), 1), prep_ms_p50=q(prep, 50))
    out["phases"].append(rec); print(rec, flush=True)
    time.sleep(10)  # gap between phases: companion back to idle

time.sleep(1)
out["phases"].append(dict(name="idle_before", t0=time.monotonic() - 60, t1=time.monotonic()))
M320, M416 = "/opt/ecps295/models/nanodet-plus-m_320.onnx", "/root/person_bench/nanodet-plus-m_416.onnx"
phase("320_t4_max", M320, 320, 4, 60, 0)
phase("320_t4_5hz", M320, 320, 4, 60, 5)
phase("320_t6_max", M320, 320, 6, 40, 0)
phase("320_t2_max", M320, 320, 2, 40, 0)
phase("416_t4_max", M416, 416, 4, 60, 0)
phase("416_t4_3hz", M416, 416, 4, 60, 3)
json.dump(out, open("/root/person_bench/phases.json", "w"), indent=1)
