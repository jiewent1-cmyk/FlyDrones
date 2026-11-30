"""x5 drift study (2026-11-27): the s7_w2map shield under an uncompensated steady drift in the fast twin. Episode set-up of
scripts/classic_twin_eval.py (s7_w2map overrides on v4, lowbox_s<k>, brain seed k, rl.hw_arms.flow_dr(k), arm intact)
plus rl.twin ood="wind" with the drift magnitude set per run (ood_drift) and small gusts (ood_gust, default 0.03 = the
in-distribution wind). drift 0 runs without ood at all.

cd ecps295 && PYTHONPATH=../src:. nice -n 19 python scripts/x5_drift_eval.py --tag base --drift 0.06 --k0 0 --n 16 --out x.jsonl
  --shield '{"drift": {"enabled": true, "cancel": true}}'   deep-merged into ecps_pilot.struct.shield
python scripts/x5_drift_eval.py --report --out x.jsonl
"""

from __future__ import annotations

import argparse
import json
import os
import statistics
import sys
from pathlib import Path

E = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(E))
os.environ.setdefault("TWIN_V3", "half")

from rl import hw_arms  # noqa: E402
from rl import shield_screen as ss  # noqa: E402
from rl.batch import run_jobs  # noqa: E402
from rl.episode import deep_merge  # noqa: E402


def jobs(tag: str, drift: float, gust: float, shield: dict, k0: int, n: int, seconds: float) -> list[dict]:
    ov = deep_merge(ss.CONDS["s7_w2map"][2], {"ecps_pilot": {"struct": {"shield": shield}}}) if shield else ss.CONDS["s7_w2map"][2]
    J = []
    for k in range(k0, k0 + n):
        dyn = hw_arms.flow_dr(k)
        if drift > 0:
            dyn = {**dyn, "ood": "wind", "ood_drift": drift, "ood_gust": gust}
        J.append({"tag": tag, "drift": drift, "variant": ss.V4, "arm": "intact", "overrides": ov, "seconds": seconds, "seed": k,
                  "world": f"lowbox_s{k}", "dyn_over": dyn})
    return J


def report(path: str) -> None:
    R = [json.loads(l) for l in open(path)]
    keys = sorted({(r["tag"], r["drift"]) for r in R}, key=lambda q: (q[1], q[0]))
    cols = ("n", "err", "contact_eps", "contacts", "near_eps", "med_min_clr", "coverage", "path_m", "med_clamp")
    print(f"{'tag':12s} {'drift':>6s} " + " ".join(f"{c:>11s}" for c in cols))
    for tag, dr in keys:
        rs = [r for r in R if r["tag"] == tag and r["drift"] == dr]
        ok = [r for r in rs if "error" not in r]
        if not ok:
            print(f"{tag:12s} {dr:6.2f} no results ({len(rs)} errors)")
            continue
        row = (len(ok), len(rs) - len(ok), sum(r["contact_episodes"] > 0 for r in ok), sum(r["contact_episodes"] for r in ok),
               sum(r["near_miss_episodes"] > 0 for r in ok), statistics.median(r["min_clearance_m"] for r in ok),
               statistics.mean(r["coverage"] for r in ok), statistics.mean(r["path_m"] for r in ok),
               statistics.median(r.get("shield_clamp_ticks", 0) for r in ok))
        print(f"{tag:12s} {dr:6.2f} " + " ".join(f"{v:11d}" if isinstance(v, int) else f"{v:11.3f}" for v in row))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="base")
    ap.add_argument("--drift", type=float, default=0.0)
    ap.add_argument("--gust", type=float, default=0.03)
    ap.add_argument("--shield", default="", help="JSON deep-merged into ecps_pilot.struct.shield")
    ap.add_argument("--k0", type=int, default=0)
    ap.add_argument("--n", type=int, default=32)
    ap.add_argument("--seconds", type=float, default=90.0)
    ap.add_argument("--procs", type=int, default=3)
    ap.add_argument("--out", required=True)
    ap.add_argument("--report", action="store_true")
    a = ap.parse_args()
    if not a.report:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        run_jobs(jobs(a.tag, a.drift, a.gust, json.loads(a.shield) if a.shield else {}, a.k0, a.n, a.seconds), a.procs, a.out)
    report(a.out)


if __name__ == "__main__":
    main()
