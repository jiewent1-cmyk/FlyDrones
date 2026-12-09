"""Analysis of the MiniFly v5 Gazebo validation, exactly as fixed in PREREG.md (2026-12-07).

  python3 analyze.py RUNS_DIR [--dump OUT.jsonl]     # RUNS_DIR holds v5x_<arm>__<world>/run.json

Primary 1 and 2 and secondary S0 use the v5n queue (N5 held-out worlds); S1-S3 the v5s / v5f queues, reported when
their runs exist. Only the standard library (math.comb for the exact tests).
"""

from __future__ import annotations

import argparse
import json
import statistics as st
import sys
from math import comb
from pathlib import Path

N5 = [f"lowbox_s{s}" for s in range(50, 150)] + [f"cage20_k{k}" for k in range(16, 48)]
S40 = [f"lowbox_s{s}" for s in range(30)] + [f"cage20_k{k}" for k in range(10)]
Q1 = [f"lowbox_s{s}" for s in range(50)] + [f"cage20_k{k}" for k in range(16)]
KEEP = ("contact_episodes", "near_miss_episodes", "min_clearance_m", "coverage", "path_m", "shield_clamp_ticks",
        "escapes", "sim_s", "wall_s", "brain_ms_p50_p95_max", "compute_ms_p50_p95_max", "variant")


def binom_tail_ge(k: int, n: int) -> float:
    """P(X >= k), X ~ Bin(n, 1/2)."""
    return sum(comb(n, i) for i in range(k, n + 1)) / 2 ** n if n else 1.0


def mcnemar(a: dict, b: dict, worlds: list[str]) -> dict:
    """Paired contact runs: b10 = a contact, b not; b01 = b contact, a not. One-sided p for 'b more' and 'b fewer',
    two-sided p (exact, doubled smaller tail, capped at 1)."""
    pairs = [w for w in worlds if w in a and w in b]
    ca = {w: a[w]["contact_episodes"] > 0 for w in pairs}
    cb = {w: b[w]["contact_episodes"] > 0 for w in pairs}
    b10 = sum(ca[w] and not cb[w] for w in pairs)
    b01 = sum(cb[w] and not ca[w] for w in pairs)
    n = b10 + b01
    p_more, p_fewer = binom_tail_ge(b01, n), binom_tail_ge(b10, n)
    return {"pairs": len(pairs), "a_only": b10, "b_only": b01, "p_b_more": p_more, "p_b_fewer": p_fewer,
            "p_two": min(1.0, 2 * min(p_more, p_fewer))}


def holm(ps: list[float]) -> list[float]:
    order = sorted(range(len(ps)), key=lambda i: ps[i])
    out, run = [0.0] * len(ps), 0.0
    for r, i in enumerate(order):
        run = max(run, min(1.0, (len(ps) - r) * ps[i]))
        out[i] = run
    return out


def wilcoxon(a: dict, b: dict, worlds: list[str], key: str) -> dict:
    """Paired Wilcoxon signed-rank on b - a (zero differences dropped, average ranks for ties, normal approximation
    with tie correction and continuity correction; two-sided p)."""
    from math import erf, sqrt

    d = [(b[w][key] or 0) - (a[w][key] or 0) for w in worlds if w in a and w in b]
    d = [x for x in d if x != 0]
    n = len(d)
    if n == 0:
        return {"n": 0, "W+": 0, "z": 0.0, "p_two": 1.0, "median_diff": 0}
    order = sorted(range(n), key=lambda i: abs(d[i]))
    ranks, i, ties = [0.0] * n, 0, 0.0
    while i < n:
        j = i
        while j + 1 < n and abs(d[order[j + 1]]) == abs(d[order[i]]):
            j += 1
        for k in range(i, j + 1):
            ranks[order[k]] = (i + j) / 2 + 1
        t = j - i + 1
        ties += t ** 3 - t
        i = j + 1
    wp = sum(r for r, x in zip(ranks, d) if x > 0)
    mu, var = n * (n + 1) / 4, n * (n + 1) * (2 * n + 1) / 24 - ties / 48
    z = (abs(wp - mu) - 0.5) / sqrt(var) if var > 0 else 0.0
    p = min(1.0, 2 * (1 - 0.5 * (1 + erf(max(z, 0) / sqrt(2)))))
    return {"n": n, "W+": wp, "z": round(z if wp >= mu else -z, 3), "p_two": p, "median_diff": st.median(d)}


def load(runs: Path) -> dict:
    """{arm: {world: record}} for every non-smoke v5x run."""
    R: dict = {}
    for p in sorted(runs.glob("v5x_*/run.json")):
        tag = p.parent.name[4:]
        if tag.startswith("smoke"):
            continue
        arm, world = tag.split("__")
        r = json.loads(p.read_text())
        R.setdefault(arm, {})[world] = {k: r.get(k) for k in KEEP}
    return R


def summ(A: dict, worlds: list[str]) -> dict:
    rs = [A[w] for w in worlds if w in A]
    lb = [r for w, r in zip([w for w in worlds if w in A], rs) if w.startswith("lowbox")]
    cg = [r for w, r in zip([w for w in worlds if w in A], rs) if w.startswith("cage20")]

    def med(xs, k):
        v = [r[k] for r in xs if r.get(k) is not None]
        return round(st.median(v), 3) if v else None

    def p50(xs, k):
        v = [r[k][0] for r in xs if r.get(k)]
        return round(st.median(v), 2) if v else None

    return {"n": len(rs), "n_lowbox": len(lb), "n_cage": len(cg),
            "contact_runs": sum(r["contact_episodes"] > 0 for r in rs),
            "contact_runs_lowbox": sum(r["contact_episodes"] > 0 for r in lb),
            "contact_runs_cage": sum(r["contact_episodes"] > 0 for r in cg),
            "contact_episodes": sum(r["contact_episodes"] for r in rs),
            "near_miss_runs": sum((r["near_miss_episodes"] or 0) > 0 for r in rs),
            "near_miss_episodes": sum(r["near_miss_episodes"] or 0 for r in rs),
            "cov_med": med(rs, "coverage"), "cov_med_lowbox": med(lb, "coverage"),
            "path_med": med(rs, "path_m"), "path_med_lowbox": med(lb, "path_m"),
            "min_clear_med": med(rs, "min_clearance_m"),
            "clamp_ticks": sum(r["shield_clamp_ticks"] or 0 for r in rs),
            "brain_ms_p50": p50(rs, "brain_ms_p50_p95_max"), "compute_ms_p50": p50(rs, "compute_ms_p50_p95_max"),
            "short_runs": sum((r["sim_s"] or 0) < 114 for r in rs)}


def line(name: str, s: dict) -> str:
    return (f"  {name:9s} n {s['n']:3d}  contact runs {s['contact_runs']:3d} (lowbox {s['contact_runs_lowbox']}/"
            f"{s['n_lowbox']}, cage {s['contact_runs_cage']}/{s['n_cage']})  episodes {s['contact_episodes']:3d}  "
            f"near-miss runs {s['near_miss_runs']:3d}  cov med {s['cov_med']} (lowbox {s['cov_med_lowbox']})  "
            f"path med {s['path_med']} (lowbox {s['path_med_lowbox']})  min clear med {s['min_clear_med']}  "
            f"clamp {s['clamp_ticks']}  brain p50 {s['brain_ms_p50']} ms  compute p50 {s['compute_ms_p50']} ms"
            + (f"  SHORT {s['short_runs']}" if s["short_runs"] else ""))


def mc(name: str, m: dict) -> str:
    return (f"  {name:22s} pairs {m['pairs']}  only-first {m['a_only']}  only-second {m['b_only']}  "
            f"p(second more) {m['p_b_more']:.4f}  p(second fewer) {m['p_b_fewer']:.4f}  p two-sided {m['p_two']:.4f}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("runs")
    ap.add_argument("--dump")
    a = ap.parse_args()
    R = load(Path(a.runs).expanduser())
    if a.dump:
        with open(a.dump, "w") as f:
            for arm in sorted(R):
                for w in sorted(R[arm]):
                    f.write(json.dumps({"arm": arm, "world": w, **R[arm][w]}) + "\n")
    print("runs per arm:", {k: len(v) for k, v in sorted(R.items())})
    if not all(k in R for k in ("w2", "w2v5", "v4", "v5", "v5g")):
        sys.exit("v5n arms incomplete")

    print("\nN5 held-out worlds (132): lowbox_s50..149 seed s+200, cage20 seeds 16..47")
    S = {k: summ(R[k], N5) for k in ("w2", "w2v5", "v4", "v5", "v5g")}
    for k, s in S.items():
        print(line(k, s))
    missing = {k: [w for w in N5 if w not in R[k]] for k in S}
    if any(missing.values()):
        print("  missing:", {k: v for k, v in missing.items() if v})

    print("\nPrimary 1: no safety regression, shield on (w2v5)")
    s, m1 = S["w2v5"], mcnemar(R["w2"], R["w2v5"], N5)
    c1 = s["contact_runs_lowbox"] <= 4
    c2 = s["contact_runs_cage"] <= 1
    c3 = (s["cov_med_lowbox"] or 0) >= 0.35 and (s["path_med_lowbox"] or 0) >= 20
    c4 = m1["p_b_more"] > 0.05
    print(f"  1 lowbox contact runs {s['contact_runs_lowbox']}/{s['n_lowbox']} <= 4: {'PASS' if c1 else 'FAIL'}")
    print(f"  2 cage20 contact runs {s['contact_runs_cage']}/{s['n_cage']} <= 1: {'PASS' if c2 else 'FAIL'}")
    print(f"  3 lowbox median coverage {s['cov_med_lowbox']} >= 0.35 and path {s['path_med_lowbox']} >= 20 m: "
          f"{'PASS' if c3 else 'FAIL'}")
    print(mc("4 w2 -> w2v5", m1) + f": {'PASS' if c4 else 'FAIL'} (needs p(second more) > 0.05)")
    print(f"  PRIMARY 1: {'PASS' if c1 and c2 and c3 and c4 else 'FAIL'}")

    print("\nPrimary 2: better vision, no range sensing (v4 vs v5)")
    m2 = mcnemar(R["v4"], R["v5"], N5)
    t = m2["p_b_fewer"] < 0.05
    cv = (S["v5"]["cov_med"] or 0) >= 0.9 * (S["v4"]["cov_med"] or 0)
    print(mc("v4 -> v5", m2) + f": {'significant' if t else 'not significant'} (needs p(second fewer) < 0.05)")
    print(f"  coverage median v5 {S['v5']['cov_med']} >= 0.9 x v4 {S['v4']['cov_med']} "
          f"(= {0.9 * (S['v4']['cov_med'] or 0):.3f}): {'yes' if cv else 'no'}")
    print(f"  PRIMARY 2 ('v5 sees better'): {'SUPPORTED' if t and cv else 'NOT SUPPORTED'}")

    print("\nS0 mechanism (two-sided exact McNemar, Holm over the 2 tests)")
    ms = [mcnemar(R["v5"], R["v5g"], N5), mcnemar(R["v4"], R["v5g"], N5)]
    for name, m, ph in zip(("v5 -> v5g", "v4 -> v5g"), ms, holm([m["p_two"] for m in ms])):
        print(mc(name, m) + f"  Holm {ph:.4f}")

    fam = []
    for title, pairs, worlds in (
            ("S1 ToF range 1.2 m", ("w2r12", "w2v5r12"), S40), ("S1 ToF range 0.8 m", ("w2r08", "w2v5r08"), S40),
            ("S2 cruise 0.8", ("c8w2", "c8w2v5"), S40), ("S2 flow noise fl10", ("f10w2", "f10w2v5"), S40),
            ("S3 q1 control worlds", ("q1w2", "q1w2v5"), Q1)):
        if not all(k in R for k in pairs):
            print(f"\n{title}: not run yet")
            continue
        print(f"\n{title}")
        for k in pairs:
            print(line(k, summ(R[k], worlds)))
        fam.append((title, mcnemar(R[pairs[0]], R[pairs[1]], worlds)))
        if title.startswith("S3"):
            wx = wilcoxon(R[pairs[0]], R[pairs[1]], worlds, "shield_clamp_ticks")
            print(f"  clamp ticks w2 -> w2v5, paired Wilcoxon: n nonzero {wx['n']}  median diff {wx['median_diff']}  "
                  f"z {wx['z']}  p two-sided {wx['p_two']:.4f}")
    if fam:
        print("\nS1-S3 contact runs w2 -> w2v5 (two-sided exact McNemar, Holm over the family)")
        for (title, m), ph in zip(fam, holm([m["p_two"] for _, m in fam])):
            print(mc(title, m) + f"  Holm {ph:.4f}")


if __name__ == "__main__":
    main()
