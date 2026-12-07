#!/usr/bin/env python
"""The real person detector (ecps_person.PersonDetector / DetectorChild) with its model file. 2026-12-06.

person_follow_test.py covers everything that needs no network (lens, range rules, decoders on made-up outputs,
windows, the follow layer in a closed loop). This one needs the model file, which is not in the repository:

    python3 ecps295/scripts/person_detect_test.py                 # model: ~/models/ecps295/nanodet-plus-m_320.onnx
    ECPS_PERSON_MODEL=/path/model.onnx ECPS_PERSON_SIZE=416 python3 ecps295/scripts/person_detect_test.py
    ECPS_PERSON_FRAMES=/path/with/jpgs python3 ...                # + frames that show a person (not in the repository)

Without the model file it reports "skipped" and exits 0. With ECPS_PERSON_FRAMES (640x480 frames of the drone's
camera in which a person stands, for example a run's frame log) it also checks that the person is found and that
their distance reads the same from one frame to the next.
"""
import glob
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parent / "src")]
import ecps_person as P  # noqa: E402

MODEL = os.path.expanduser(os.environ.get("ECPS_PERSON_MODEL", "~/models/ecps295/nanodet-plus-m_320.onnx"))
SIZE = int(os.environ.get("ECPS_PERSON_SIZE", "320"))
FRAMES = os.environ.get("ECPS_PERSON_FRAMES", "")
if not os.path.isfile(MODEL):
    print(f"skipped: no model file at {MODEL} (ECPS_PERSON_MODEL)")
    sys.exit(0)

ok_n = bad_n = 0


def check(name, cond, detail=""):
    global ok_n, bad_n
    ok_n, bad_n = ok_n + bool(cond), bad_n + (not cond)
    print(f"  {'ok  ' if cond else 'FAIL'} {name}{' | ' + str(detail) if detail else ''}", flush=True)


def scene(seed: int, size: int) -> np.ndarray:
    """A busy made-up picture (blocks and gradients): with a very low score limit the network marks things in it,
    which is enough to compare two ways of running the same network."""
    r = np.random.default_rng(seed)
    img = np.zeros((size, size, 3), np.uint8)
    img[:] = np.linspace(40, 200, size, dtype=np.uint8)[None, :, None]
    for _ in range(25):
        x, y = int(r.integers(0, size - 20)), int(r.integers(0, size - 40))
        w, h = int(r.integers(10, 60)), int(r.integers(30, 140))
        cv2.rectangle(img, (x, y), (x + w, y + h), [int(v) for v in r.integers(0, 255, 3)], -1)
        cv2.circle(img, (x + w // 2, max(0, y - w // 2)), max(3, w // 2), [int(v) for v in r.integers(0, 255, 3)], -1)
    return cv2.GaussianBlur(img, (5, 5), 0)


print(f"model {MODEL} ({os.path.getsize(MODEL) / 1e6:.1f} MB), input {SIZE}")
print("1. the network in this process")
det = P.PersonDetector(MODEL, "nanodet", SIZE, 0.35)
out = np.asarray(det.net.forward()) if False else None
det.net.setInput(np.zeros((1, 3, SIZE, SIZE), np.float32))
raw = np.asarray(det.net.forward())
points = sum((-(-SIZE // s)) ** 2 for s in (8, 16, 32, 64))
check("output layout: one row per grid point, 80 class scores + 4 x 8 box bins", raw.shape == (1, points, 112), raw.shape)
check("class scores are probabilities", 0.0 <= float(raw[..., :80].min()) and float(raw[..., :80].max()) <= 1.0)
check("a blank frame gives no person", len(det.infer(np.full((SIZE, SIZE, 3), 128, np.uint8))) == 0)
check("a gray (one channel) frame and another size are accepted", det.infer(np.full((480, 480), 90, np.uint8)).shape == (0, 5))
low = P.PersonDetector(MODEL, "nanodet", SIZE, 0.03)
pics = [scene(k, SIZE) for k in range(6)]
ref = [low.infer(p) for p in pics]
n_ref = sum(len(b) for b in ref)
check("the made-up pictures give boxes at a 0.03 score limit (needed for the next checks)", n_ref >= 3, f"{n_ref} boxes in 6 pictures")
allb = np.vstack([b for b in ref if len(b)]) if n_ref else np.zeros((0, 5))
check("boxes lie in the picture and are not empty", bool(len(allb)) and float(allb[:, :4].min()) >= -SIZE * 0.2 and float(allb[:, :4].max()) <= SIZE * 1.2
      and bool(((allb[:, 2] > allb[:, 0]) & (allb[:, 3] > allb[:, 1])).all()))
check("none of them passes the flight score limit 0.35", sum(len(det.infer(p)) for p in pics) == 0)
again = [low.infer(p) for p in pics]
check("the same picture twice gives the same boxes", all(a.shape == b.shape and np.allclose(a, b, atol=1e-3) for a, b in zip(ref, again)))
ms = float(np.median(det.ms + low.ms))
print(f"     {ms:.1f} ms per picture on this computer")

print("2. the network in a child process (the companion's person.process: true)")
t0 = time.monotonic()
ch = P.DetectorChild(MODEL, "nanodet", SIZE, 0.03, threads=2)
first = ch.infer(pics[0])
t_first = time.monotonic() - t0
got = [first] + [ch.infer(p) for p in pics[1:]]
check("child answers; same boxes as in this process", all(a.shape == b.shape and np.allclose(a, b, atol=0.5) for a, b in zip(ref, got)),
      f"first answer after {t_first:.1f} s, then {float(np.median(ch.ms[1:])):.1f} ms per picture")
check("the child is one process and was started once", ch.restarts == 0 and ch.p is not None and ch.p.poll() is None)
pid = ch.p.pid
ch.p.kill()
ch.p.wait(timeout=3)
try:
    ch.infer(pics[0])
    raised = False
except (ConnectionError, OSError):
    raised = True
check("child killed: infer raises (the detector thread counts an error, the flight goes on)", raised)
ch.restart_s = 0.2
time.sleep(0.3)
try:
    back = ch.infer(pics[0])
except (ConnectionError, OSError):  # the call that found it dead may be the one above or this one
    time.sleep(0.3)
    back = ch.infer(pics[0])
check("a new child is started and answers again", ch.p is not None and ch.p.pid != pid and np.allclose(back, ref[0], atol=0.5), f"restarts {ch.restarts}")
ch.close()
check("close() ends the child", ch.p is None)
try:
    P.DetectorChild(MODEL + ".missing")
    miss = False
except FileNotFoundError:
    miss = True
check("a missing model file is reported when the detector is built, not in flight", miss)
d1, d2 = P.make_detector({"model": MODEL, "size": SIZE, "process": False}), P.make_detector({"model": MODEL, "size": SIZE, "process": True, "threads": 1})
check("make_detector follows person.process", isinstance(d1, P.PersonDetector) and isinstance(d2, P.DetectorChild))
d2.close()

print("3. detector thread with the real network")
th = P.PersonThread(lambda: (frame[0], stamp[0]), P.make_detector({"model": MODEL, "size": SIZE, "process": True, "threads": 2}), P.Lens(), hz=20)
frame, stamp = [np.full((480, 640, 3), 120, np.uint8)], [0.0]
th.start()
t_end = time.monotonic() + 20
while th.frames < 6 and time.monotonic() < t_end:
    stamp[0] = time.monotonic()
    time.sleep(0.05)
wins = set()
for _ in range(8):
    stamp[0] = time.monotonic()
    time.sleep(0.12)
    wins.add(th.window)
check("the thread runs frames through the child and searches window by window", th.frames >= 6 and th.errors == 0 and len(wins) >= 3, f"{th.frames} frames, windows {sorted(wins)}")
th.stop()
check("stop() ends the thread's child", th.detector.p is None)

if FRAMES:
    print(f"4. frames with a person ({FRAMES})")
    files = sorted(glob.glob(os.path.join(FRAMES, "*.jpg")))[:150]
    th = P.PersonThread(None, P.PersonDetector(MODEL, "nanodet", SIZE, 0.35), P.Lens())
    th.alt_m = 1.0
    found, rng = 0, []
    for k, f in enumerate(files):
        obs = th.step(cv2.imread(f), 1.0 + 0.2 * k)
        best = max(obs, key=lambda o: o.score, default=None)
        if best is not None:
            found += 1
            th.hint(best.bearing_deg, best.top_deg, best.bot_deg, 1.0 + 0.2 * k)  # as the follow layer does
            if best.range_m is not None:
                rng.append(best.range_m)
    check("the person is found in most frames", len(files) > 0 and found >= 0.6 * len(files), f"{found} of {len(files)}")
    med = float(np.median(rng)) if rng else 0.0
    dev = float(np.median(np.abs(np.diff(rng)))) if len(rng) > 2 else 9.0
    check("their distance is plausible and steady from frame to frame", 1.0 < med < 9.0 and dev < 0.15 * med, f"median {med:.2f} m, frame-to-frame change {dev:.2f} m (median)")
else:
    print("4. frames with a person: skipped (ECPS_PERSON_FRAMES not set)")

print(f"\n{ok_n}/{ok_n + bad_n} passed")
sys.exit(1 if bad_n else 0)
