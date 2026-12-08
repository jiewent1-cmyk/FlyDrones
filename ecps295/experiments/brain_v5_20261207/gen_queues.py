"""Gazebo queues of the MiniFly v5 validation (2026-12-07, PREREG.md). Writes <out>/{v5smoke,v5n,v5s,v5f}.txt in the
x5 queue format: `tag world config@arm seed options`. Lines are world-major (all arms of one world next to each other),
cage20 worlds interleaved among the lowbox ones, so an interrupted queue stays paired and covers both scenarios.

  python3 gen_queues.py OUT_DIR
"""

from __future__ import annotations

import sys
from pathlib import Path

P = "--mode patrol --seconds 120 --cruise 0.5 --max-forward 0.5 --fence-turn --ext-height"
P8 = P.replace("--cruise 0.5 --max-forward 0.5", "--cruise 0.8 --max-forward 0.8")


def interleave(lowbox: list, cage: list, every: int) -> list:
    out, cage = [], list(cage)
    for i, w in enumerate(lowbox):
        out.append(w)
        if i % every == every - 1 and cage:
            out.append(cage.pop(0))
    return out + cage


def lines(worlds: list, arms: list, opts: str = P) -> list[str]:
    return [f"v5x_{a}__{name} {world} {cfg}@intact {seed} {opts}" for name, world, seed in worlds for a, cfg in arms]


def main() -> None:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    # N5 held-out set (x5 q2): lowbox_s50..149 with brain seed s + 200, cage20 with seeds 16..47
    n5 = interleave([(f"lowbox_s{s}", f"lowbox_s{s}", s + 200) for s in range(50, 150)],
                    [(f"cage20_k{k}", "cage20", k) for k in range(16, 48)], 3)
    # 40 stress worlds (S1, S2) and the 66 x5 q1 control worlds (S3)
    s40 = interleave([(f"lowbox_s{s}", f"lowbox_s{s}", s) for s in range(30)], [(f"cage20_k{k}", "cage20", k) for k in range(10)], 3)
    q1 = interleave([(f"lowbox_s{s}", f"lowbox_s{s}", s) for s in range(50)], [(f"cage20_k{k}", "cage20", k) for k in range(16)], 3)
    main_arms = [("w2", "s7_w2map"), ("w2v5", "s7_w2map_v5"), ("v4", "v4"), ("v5", "v5"), ("v5g", "v5g")]
    q = {}
    q["v5n"] = lines(n5, main_arms)
    q["v5s"] = (lines(s40, [("w2r12", "s7_w2map_r12"), ("w2v5r12", "s7_w2map_v5_r12"),
                           ("w2r08", "s7_w2map_r08"), ("w2v5r08", "s7_w2map_v5_r08")])
                + [ln.replace("v5x_", "v5x_c8", 1) for ln in lines(s40, [("w2", "s7_w2map"), ("w2v5", "s7_w2map_v5")], P8)]
                + [ln.replace("v5x_", "v5x_q1", 1) for ln in lines(q1, [("w2", "s7_w2map"), ("w2v5", "s7_w2map_v5")])])
    q["v5f"] = [ln.replace("v5x_", "v5x_f10", 1) for ln in lines(s40, [("w2", "s7_w2map"), ("w2v5", "s7_w2map_v5")])]
    # smoke: every config once, on a tuning world (not held out), 60 s
    cfgs = sorted({ln.split()[2] for k in ("v5n", "v5s") for ln in q[k]})
    q["v5smoke"] = [f"v5x_smoke_{c.split('@')[0]} lowbox_s1 {c} 1 {P.replace('--seconds 120', '--seconds 60')}" for c in cfgs]
    tags = [ln.split()[0] for k in q for ln in q[k]]
    assert len(tags) == len(set(tags)), "duplicate tags"
    for k, v in q.items():
        (out / f"{k}.txt").write_text("\n".join(v) + "\n")
        print(k, len(v))


if __name__ == "__main__":
    main()
