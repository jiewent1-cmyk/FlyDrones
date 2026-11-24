"""Control C vs intact in the fast twin, as the N3 std set flies it (rl/n3m_eval.py): s7_w2map shield / ToF overrides on
minifly/v4.yaml, lowbox_s<k> with brain seed k and flow-EKF nav rl.hw_arms.flow_dr(k). Same worlds and seeds for every arm.

cd ecps295 && PYTHONPATH=../src:. nice -n 19 python scripts/classic_twin_eval.py --n 8 --seconds 90 --procs 4
  --classic '{"T_brake": 2.0}'   overrides cfg["classic"] for the classic arm (defaults: classic_ctrl.CLASSIC_DEFAULT)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

E = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(E))

from rl import hw_arms  # noqa: E402
from rl import shield_screen as ss  # noqa: E402
from rl.batch import run_jobs  # noqa: E402
from rl.episode import deep_merge  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--arms", nargs="+", default=["intact", "classic"])
    ap.add_argument("--n", type=int, default=8, help="lowbox_s0 .. lowbox_s<n-1>")
    ap.add_argument("--seconds", type=float, default=90.0)
    ap.add_argument("--procs", type=int, default=4)
    ap.add_argument("--classic", default="", help="JSON overrides of cfg['classic']")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    base = ss.CONDS["s7_w2map"][2]
    J = []
    for arm in a.arms:
        ov = deep_merge(base, {"classic": json.loads(a.classic)}) if arm == "classic" and a.classic else base
        for k in range(a.n):
            J.append({"tag": arm, "variant": ss.V4, "arm": arm, "overrides": ov, "seconds": a.seconds, "seed": k,
                      "world": f"lowbox_s{k}", "dyn_over": hw_arms.flow_dr(k)})
    res = run_jobs(J, a.procs, a.out or None)
    cols = ("contacts", "near", "coverage", "path_m", "shield_ticks", "escapes", "fwd_mean", "min_clr", "nan/err")
    print(f"{'arm':8s} {'world':10s} " + " ".join(f"{c:>12s}" for c in cols))
    for arm in a.arms:
        rs = sorted((r for r in res if r["tag"] == arm), key=lambda r: r["seed"])
        tot = []
        for r in rs:
            if "error" in r:
                print(f"{arm:8s} {r['world']:10s} ERROR {r['error']}")
                continue
            bad = sum(1 for v in r.values() if isinstance(v, float) and not math.isfinite(v))
            row = (r["contact_episodes"], r["near_miss_episodes"], r["coverage"], r["path_m"], r.get("shield_clamp_ticks", 0),
                   r["escapes"], r["fwd_mean"], r["min_clearance_m"], bad)
            tot.append(row)
            print(f"{arm:8s} {r['world']:10s} " + " ".join(f"{float(v):12.3f}" for v in row))
        if tot:
            n = len(tot)
            print(f"{arm:8s} {'SUM/MEAN':10s} " + " ".join(
                f"{(sum(t[i] for t in tot) if i in (0, 1, 4, 5, 8) else sum(t[i] for t in tot) / n):12.3f}" for i in range(len(cols))))
            print(f"{arm:8s} errors {len(rs) - n}")


if __name__ == "__main__":
    main()
