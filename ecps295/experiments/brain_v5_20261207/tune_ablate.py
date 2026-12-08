"""MiniFly v5 twin ablation (2026-12-07): which v5 change raises the shield clamps (306 -> 603 in twin_smoke) and the
vision-only contacts? One change at a time against v5 as committed (c3383db), on lowbox_s0..31 (tuning worlds; the
Gazebo acceptance worlds lowbox_s50..149 and cage20 are not used), 90 s, brain seed k, flow_dr(k), shield on and
vision only (as twin_smoke.py).

Arms
  v4         s7_w2map (reference)
  v5         s7_w2map_v5 as committed
  v5_glob    v5 grid, but LPLC2 / LC4 on the global loom / loom_speed and no per-patch weights (minifly_v5g.npz):
             isolates the retinotopic looming pathway from the denser grid
  v5_near2   ecps_near.gain 3.0 -> 2.0 (near_f measured 1.49x v4)
  v5_floor14 vision.local.floor 0.10 -> 0.14 (fewer per-patch looming false alarms)
  v5_rowlo   bottom patch row (floor) weight 0.8 -> 0.4 (minifly_v5r.npz)

  cd ecps295 && PYTHONPATH=../src:. python3 experiments/brain_v5_20261207/tune_ablate.py --procs 10 --out OUT.jsonl
  ... --report
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from multiprocessing import get_context
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import twin_smoke as ts  # noqa: E402  (sets the thread / fork environment, puts ecps295/ on sys.path)

import numpy as np  # noqa: E402

E = ts.E
GLOB_INPUTS = {f"{t}_{s}": {"feature": f} for t, f in (("LPLC2", "loom"), ("LC4", "loom_speed")) for s in "LR"}
ARMS = {
    "v4": (ts.V4, None),
    "v5": (ts.V5, None),
    "v5_glob": (ts.V5, {"brain": {"source": str(E / "minifly" / "minifly_v5g.npz")}, "inputs": GLOB_INPUTS}),
    "v5_near2": (ts.V5, {"vision": {"ecps_near": {"gain": 2.0}}}),
    "v5_floor14": (ts.V5, {"vision": {"local": {"floor": 0.14}}}),
    "v5_rowlo": (ts.V5, {"brain": {"source": str(E / "minifly" / "minifly_v5r.npz")}}),
}
MODES = {"shield": None, "vision": ts.OFF}


def build_brains() -> None:
    """v5 connectome variants next to the configs (same seed 7 as minifly_v5.npz)."""
    import my_minifly

    for name, kw in (("minifly_v5g.npz", {"loom_patches": None}), ("minifly_v5r.npz", {"loom_rows": (0.8, 1.4, 0.4)})):
        p = E / "minifly" / name
        if not p.exists():
            my_minifly.v5(7, **kw).save(str(p))
            print("built", p, flush=True)


def jobs(seeds: range, arms: list[str]) -> list[dict]:
    from rl.episode import deep_merge
    from rl.twin import flow_dr

    J = []
    for k in seeds:  # world-major: partial results stay balanced over arms
        for arm in arms:
            variant, over = ARMS[arm]
            for mode, mo in MODES.items():
                o = deep_merge(json.loads(json.dumps(over or {})), json.loads(json.dumps(mo or {})))
                J.append({"tag": f"{arm}/{mode}", "variant": variant, "overrides": o or None, "seconds": 90.0, "seed": k,
                          "world": f"lowbox_s{k}", "dyn_over": flow_dr(k), "twin_ss": 1})
    return J


def report(R: list[dict]) -> None:
    R = [r for r in R if "error" not in r]
    seeds = sorted({r["seed"] for r in R})
    keys = ("contact_episodes", "shield_clamp_ticks", "coverage", "saccade_onsets", "near_miss_episodes", "min_clearance_m",
            "path_m", "brain_ms_p50", "retina_ms_p50")
    print(f"{'arm/mode':18s} {'n':>3s} {'runs_c':>6s} " + " ".join(f"{k[:12]:>12s}" for k in keys))
    for arm in ARMS:
        for mode in MODES:
            A = [r for r in R if r["tag"] == f"{arm}/{mode}"]
            if not A:
                continue
            cells = []
            for k in keys:
                v = [r[k] for r in A if r.get(k) is not None]
                if not v:
                    cells.append(f"{'-':>12s}")
                elif k in ("contact_episodes", "shield_clamp_ticks", "saccade_onsets", "near_miss_episodes"):
                    cells.append(f"{sum(v):>12d}")
                else:
                    cells.append(f"{np.mean(v):>12.3f}")
            runs_c = sum(1 for r in A if r["contact_episodes"] > 0)
            print(f"{arm + '/' + mode:18s} {len(A):3d} {runs_c:6d} " + " ".join(cells))
    print(f"seeds {seeds[0]}..{seeds[-1]} ({len(seeds)}); counts are totals, others means per run")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--procs", type=int, default=10)
    ap.add_argument("--seeds", type=int, nargs=2, default=(0, 32), help="lowbox_s<a>..<b-1>; keep b <= 50")
    ap.add_argument("--arms", nargs="+", default=list(ARMS))
    ap.add_argument("--out", required=True)
    ap.add_argument("--report", action="store_true")
    a = ap.parse_args()
    out = Path(a.out)
    if a.report:
        report([json.loads(x) for x in open(out)])
        return
    if a.seeds[1] > 50:
        sys.exit("lowbox_s50.. are held out for the Gazebo acceptance test")
    build_brains()
    done = set()
    if out.exists():
        done = {(r["tag"], r["seed"]) for r in map(json.loads, open(out)) if "error" not in r}
    J = [j for j in jobs(range(*a.seeds), a.arms) if (j["tag"], j["seed"]) not in done]
    print(len(J), "episodes to run", flush=True)
    t0 = time.time()
    with open(out, "a") as f, get_context("fork").Pool(a.procs) as pool:
        for r in pool.imap_unordered(ts._job, J):
            f.write(json.dumps(r) + "\n")
            f.flush()
            print(r.get("tag"), r.get("seed"), "error " + r["error"] if "error" in r else
                  f"contacts {r['contact_episodes']} clamp {r.get('shield_clamp_ticks')} cov {r.get('coverage')} "
                  f"wall {r['wall_s']} s", flush=True)
    print(f"{len(J)} episodes in {time.time() - t0:.0f} s")
    report([json.loads(x) for x in open(out)])


if __name__ == "__main__":
    main()
