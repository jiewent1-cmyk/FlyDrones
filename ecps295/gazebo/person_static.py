"""Camera frames of the Gazebo people at known places (2026-12-06), for the detector check without a flight.

    /usr/bin/python3 person_static.py --world ecps295_cage20_pp_still --shm /dev/shm/ecps295_pp_rgb --out <dir>

World: gen_person_world.py --still (no gravity, the drone 1.0 m up, nose north; no SITL). One person at a time is
put at each distance, bearing and facing; the colour frame goes to <dir>/NNNN.png and the truth to <dir>/truth.csv.
person_static_eval.py (conda python) then runs the detector on the frames.
"""
import argparse
import csv
import math
import sys
import time
from pathlib import Path

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from person_mover import PARK, GzWorld  # noqa: E402
from shm_frames import ShmFrame  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--world", required=True)
ap.add_argument("--shm", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--dists", default="1.0,1.5,2.0,2.5,3.0,4.0,5.0,6.0,7.0,8.0")
ap.add_argument("--bearings", default="0,25,50")
ap.add_argument("--facings", default="0,90,180", help="0 = facing the drone, 90 = side view, 180 = back view")
ap.add_argument("--settle", type=float, default=0.5)
a = ap.parse_args()

out = Path(a.out)
out.mkdir(parents=True, exist_ok=True)
gz = GzWorld(a.world)
if not gz.wait_clock():
    raise SystemExit("no simulation clock")
fr = ShmFrame(a.shm)
for name in PARK:
    gz.park(name)


def grab():
    t0 = time.time()
    seq0 = fr.seq
    while time.time() - t0 < 3.0:
        fr.read()
        if fr.img is not None and fr.seq != seq0:
            return fr.img.copy()
        time.sleep(0.02)
    return None


rows = []
k = 0
time.sleep(1.0)
d = gz.drone
print("drone (north, east, up, heading deg):", None if d is None else [round(d[0], 3), round(d[1], 3), round(d[2], 3), round(math.degrees(d[3]), 1)], flush=True)
dn, de, dup, dhead = d if d is not None else (0.0, 0.0, 1.0, 0.0)
img = grab()
if img is not None:
    Image.fromarray(img).save(out / "empty.png")
for name in PARK:
    for dist in (float(v) for v in a.dists.split(",")):
        for b in (float(v) for v in a.bearings.split(",")):
            for f in (float(v) for v in a.facings.split(",")):
                wb = dhead + math.radians(b)
                n, e = dn + dist * math.cos(wb), de + dist * math.sin(wb)
                head = wb + math.pi + math.radians(f)  # facing 0: toward the drone
                ok = gz.set_pose(name, n, e, 0.0, head)
                time.sleep(a.settle)
                img = grab()
                if img is None:
                    print("no frame", name, dist, b, f, flush=True)
                    continue
                Image.fromarray(img).save(out / f"{k:04d}.png")
                rows.append({"k": k, "name": name, "dist": dist, "bearing": b, "facing": f, "n": round(n, 3), "e": round(e, 3),
                             "cam_up": round(dup, 3), "set_ok": int(ok)})
                k += 1
    gz.park(name)
    time.sleep(0.3)
    print(name, "done,", k, "frames", flush=True)
with open(out / "truth.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
    w.writeheader()
    w.writerows(rows)
print("wrote", len(rows), "frames to", out)
