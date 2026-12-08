"""MiniFly v5 twin smoke test (2026-12-07): v4 (s7_w2map) vs v5 (s7_w2map_v5) on lowbox_s0..15, 90 s, brain seed k,
flow-EKF nav flow_dr(k) as experiments/x5_20261124/twin_sweep.py sets them up; shield on (the deployed S7 map shield +
ToF -> LCn) and shield off (vision only: no shield, no ToF into the brain). Brain tick and retina wall time per tick are
measured in each episode. lowbox_s50..149 and cage20 are held out for the Gazebo acceptance test: not used here.

  cd ecps295 && PYTHONPATH=../src:. python3 experiments/brain_v5_20261207/twin_smoke.py --procs 6 [--worlds 16]
      [--twin-ss-v5 1] [--out experiments/brain_v5_20261207/results/twin_smoke.jsonl] [--report]
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from multiprocessing import get_context
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OBJC_DISABLE_INITIALIZE_FORK_SAFETY", "YES")  # macOS: re-forked pool workers crashed
E = Path(__file__).resolve().parents[2]  # ecps295/
sys.path.insert(0, str(E))

import numpy as np  # noqa: E402

V4 = str(E / "minifly" / "s7_w2map.yaml")
V5 = str(E / "minifly" / "s7_w2map_v5.yaml")
OFF = {"ecps_pilot": {"struct": {"shield": {"enabled": False}}}, "vision": {"ecps_tof": {"enabled": False}}}
ARMS = {"v4_shield": (V4, None), "v5_shield": (V5, None), "v4_vision": (V4, OFF), "v5_vision": (V5, OFF)}


ACC: dict[str, list] = {"brain": [], "retina": []}  # per process; cleared at the start of every job


def _job(job: dict) -> dict:
    os.environ["TWIN_SS"] = str(job.get("twin_ss", 1))
    from ecps_retina import EcpsRetina
    from rl import batch

    from flydrones.brain import Brain

    acc = ACC

    def timed(cls, meth, key):
        f = getattr(cls, meth)
        if getattr(f, "_timed", False):
            return

        def g(self, *a, **k):
            t0 = time.perf_counter()
            r = f(self, *a, **k)
            acc[key].append(time.perf_counter() - t0)
            return r

        g._timed = True
        setattr(cls, meth, g)

    timed(Brain, "tick", "brain")
    timed(EcpsRetina, "encode", "retina")
    acc["brain"].clear()
    acc["retina"].clear()
    r = batch._job(job)
    for k, v in acc.items():
        v = v[40:] if len(v) > 80 else v  # skip warm-up / settle
        if v:
            r[f"{k}_ms_p50"] = round(1000 * float(np.median(v)), 2)
            r[f"{k}_ms_p95"] = round(1000 * float(np.percentile(v, 95)), 2)
    return r


def jobs(n_worlds: int, ss_v5: int) -> list[dict]:
    from rl.twin import flow_dr

    J = []
    for tag, (variant, over) in ARMS.items():
        for k in range(n_worlds):
            J.append({"tag": tag, "variant": variant, "overrides": over, "seconds": 90.0, "seed": k, "world": f"lowbox_s{k}",
                      "dyn_over": flow_dr(k), "twin_ss": ss_v5 if tag.startswith("v5") else 1})
    return J


def report(R: list[dict]) -> None:
    R = [r for r in R if "error" not in r]
    keys = ("contact_episodes", "shield_clamp_ticks", "coverage", "saccade_onsets", "escapes", "near_miss_episodes",
            "min_clearance_m", "path_m", "false_alarms_per_min", "brain_ms_p50", "retina_ms_p50", "wall_s")
    print(f"{'arm':10s} {'n':>3s} " + " ".join(f"{k[:14]:>14s}" for k in keys))
    for tag in ARMS:
        A = [r for r in R if r["tag"] == tag]
        if not A:
            continue
        cells = []
        for k in keys:
            v = [r[k] for r in A if r.get(k) is not None]
            if not v:
                cells.append(f"{'-':>14s}")
            elif k in ("contact_episodes", "shield_clamp_ticks", "saccade_onsets", "escapes", "near_miss_episodes"):
                cells.append(f"{sum(v):>6d} ({np.mean(v):5.1f})")
            else:
                cells.append(f"{np.mean(v):>14.3f}")
        runs_c = sum(1 for r in A if r["contact_episodes"] > 0)
        print(f"{tag:10s} {len(A):3d} " + " ".join(cells) + f"   runs with contact {runs_c}")
    print("(counts: total (mean per run); others: mean per run)")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--procs", type=int, default=6)
    ap.add_argument("--worlds", type=int, default=16)
    ap.add_argument("--twin-ss-v5", type=int, default=1)
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent / "results" / "twin_smoke.jsonl"))
    ap.add_argument("--arms", nargs="+", default=list(ARMS))
    ap.add_argument("--report", action="store_true")
    a = ap.parse_args()
    out = Path(a.out)
    if a.report:
        report([json.loads(x) for x in open(out)])
        return
    out.parent.mkdir(parents=True, exist_ok=True)
    done = set()
    if out.exists():
        done = {(r["tag"], r["seed"]) for r in map(json.loads, open(out)) if "error" not in r}
    J = [j for j in jobs(a.worlds, a.twin_ss_v5) if j["tag"] in a.arms and (j["tag"], j["seed"]) not in done]
    print(len(J), "episodes to run", flush=True)
    t0 = time.time()
    with open(out, "a") as f, get_context("fork").Pool(a.procs) as pool:
        for r in pool.imap_unordered(_job, J):
            f.write(json.dumps(r) + "\n")
            f.flush()
            print(r.get("tag"), r.get("seed"), "error" if "error" in r else f"contacts {r['contact_episodes']} "
                  f"sacc {r.get('saccade_onsets')} cov {r.get('coverage')} brain {r.get('brain_ms_p50')} ms wall {r['wall_s']} s",
                  flush=True)
    print(f"{len(J)} episodes in {time.time() - t0:.0f} s")
    report([json.loads(x) for x in open(out)])


if __name__ == "__main__":
    main()
