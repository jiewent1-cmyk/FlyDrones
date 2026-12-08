"""Retina statistics v4 vs v5 on the same twin sequences.

Fly s7_w2map (v4) in the twin on lowbox_s0..N-1 (flow_dr(k), seed k, 60 s), log the camera pose of every tick, then
re-render each pose and run three retinas on the same scenes:
  v4_96   twin-native 96 x 72 render -> EcpsRetina(s7_w2map)       (what the twin's v4 sees)
  v4_192  192 x 144 render -> EcpsRetina(s7_w2map) (resizes to 96)  (what Gazebo / the Pi give v4)
  v5      192 x 144 render -> EcpsRetina(s7_w2map_v5)
cd ecps295 && PYTHONPATH=../src:. python3 experiments/brain_v5_20261207/retina_stats.py [n_worlds] [seconds] [overrides-json]
"""
import json
import sys
from pathlib import Path

import numpy as np

E = Path(__file__).resolve().parents[2]  # ecps295/
sys.path.insert(0, str(E))
from ecps_retina import EcpsRetina  # noqa: E402

from flydrones.config import load_config  # noqa: E402
from rl import episode  # noqa: E402
from rl.batch import world_path  # noqa: E402
from rl.twin import TwinCamera, TwinDrone, World, flow_dr  # noqa: E402

N = int(sys.argv[1]) if len(sys.argv) > 1 else 4
SEC = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
V4 = str(E / "minifly" / "s7_w2map.yaml")
V5 = str(E / "minifly" / "s7_w2map_v5.yaml")
over = json.loads(sys.argv[3]) if len(sys.argv) > 3 else {}
LOG = []
_frame = TwinDrone.frame


def frame(self):
    LOG.append((self.view, self.pos.copy(), float(self.yaw), float(np.degrees(self.yaw_rate))))
    return _frame(self)


TwinDrone.frame = frame

stats = {k: {} for k in ("v4_96", "v4_192", "v5")}


def add(tag, name, v):
    stats[tag].setdefault(name, []).append(v)


for k in range(N):
    LOG.clear()
    world = World.from_layout(world_path(f"lowbox_s{k}"))
    r = episode.run_episode(V4, world, seed=k, seconds=SEC, dyn_over=flow_dr(k), overrides=over)
    poses = list(LOG)
    cams = {"96": TwinCamera(96, 72, seed=k), "192": TwinCamera(192, 144, seed=k)}
    rets = {"v4_96": EcpsRetina.from_config(load_config(V4)), "v4_192": EcpsRetina.from_config(load_config(V4)),
            "v5": EcpsRetina.from_config(load_config(V5))}
    for view, pos, yaw, yr in poses:
        f96 = cams["96"].render(view, pos, yaw)
        f192 = cams["192"].render(view, pos, yaw)
        for tag, img in (("v4_96", f96), ("v4_192", f192), ("v5", f192)):
            ret = rets[tag]
            ret.yaw_rate_dps = yr
            vf = ret.encode(img)
            for feat in ("ftb", "btf", "up", "down", "loom", "loom_speed", "blank", "near", "brightness"):
                add(tag, feat, float(np.mean([vf.eyes[e].grids[feat].mean() for e in "LR"])))
            add(tag, "loom_max", max(float(vf.eyes[e].grids["loom"].max()) for e in "LR"))
            add(tag, "expansion", vf.expansion)
            add(tag, "rotation", vf.rotation)
            add(tag, "vertical", vf.vertical)
            add(tag, "blank_frac", max(ret.last_blank["frac_L"], ret.last_blank["frac_R"]))
            add(tag, "near_f", 0.5 * (ret.last_near["f_L"] + ret.last_near["f_R"]))
            if "loom_local" in vf.eyes["L"].grids:
                ll = np.stack([vf.eyes[e].grids["loom_local"] for e in "LR"])
                add(tag, "loom_local", float(ll.mean()))
                add(tag, "loom_local_max", float(ll.max()))
                add(tag, "loom_local_on", float((ll > 0).mean()))
                add(tag, "loom_speed_local", float(np.mean([vf.eyes[e].grids["loom_speed_local"].mean() for e in "LR"])))
    print(f"world {k}: {len(poses)} frames, contacts {r['contact_episodes']} escapes {r['escapes']}", flush=True)

names = sorted(set().union(*[set(v) for v in stats.values()]))
print(f"{'feature':18s} " + " ".join(f"{t:>22s}" for t in stats))
for n in names:
    cells = []
    for t in stats:
        a = np.array(stats[t].get(n, []))
        cells.append(f"{a.mean():9.4f} p95 {np.percentile(a, 95):7.4f}" if a.size else " " * 22)
    print(f"{n:18s} " + " ".join(f"{c:>22s}" for c in cells))
for n in ("ftb", "btf", "up", "down", "rotation", "vertical", "expansion", "loom", "blank_frac", "near_f"):
    a, b = np.array(stats["v4_192"][n]), np.array(stats["v5"][n])
    c = np.corrcoef(a, b)[0, 1] if a.std() > 0 and b.std() > 0 else float("nan")
    print(f"corr v4_192~v5 {n:12s} {c:.3f}  ratio of means {b.mean() / (a.mean() + 1e-12):.3f}")
for n in ("loom", "blank"):
    for t in stats:
        a = np.array(stats[t][n])
        print(f"{t:7s} {n:6s} on-fraction {(a > 0).mean():.3f}  >0.5 {(a > 0.5).mean():.3f}")
np.savez(str(Path(__file__).resolve().parent / "results" / "retina_stats.npz"), **{f"{t}__{n}": np.array(v) for t in stats for n, v in stats[t].items()})
