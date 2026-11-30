"""x5 queues 2 and 3 (2026-11-24).
q2  N5 acceptance on worlds and brain seeds never used before: lowbox_s50..149 (brain seed s + 200), cage20 seeds 16..47.
    Arms: final hardware (s7_w2map), current airframe (front board only, s7_w1map_rtl), no range sensing (v4).
q3  N4 stress, one factor at a time, on lowbox_s0..29 + cage20 seeds 0..9 with a same-batch reference:
    q3   ToF boards degraded through the config (noise 0.03 / 0.06 m, range 2.0 / 1.2 m, 5 Hz)
    q3f5 / q3f10   optical-flow noise SIM_FLOW_RND 0.25 / 0.5 (5x / 10x), each with its own reference line set
    q3d3 / q3d6    uncommanded drift 0.03 / 0.06 m/s (ECPS_DRIFT_MPS)
    q3c  cruise speed 0.35 / 0.65 / 0.8 (the 0.5 reference is in q3)
"""
import sys

P = "--mode patrol --seconds 120 --cruise {c} --max-forward {c} --fence-turn --ext-height"


def inter(lb, cg, every=3):
    out, cg = [], list(cg)
    for i, w in enumerate(lb):
        out.append(w)
        if i % every == every - 1 and cg:
            out.append(cg.pop(0))
    return out + cg


def emit(path, prefix, arms, worlds, cruise=0.5):
    with open(path, "w") as f:
        for name, world, seed in worlds:
            for a, variant in arms:
                f.write(f"{prefix}_{a}__{name} {world} {variant} {seed} {P.format(c=cruise)}\n")


held = inter([(f"lowbox_s{s}", f"lowbox_s{s}", s + 200) for s in range(50, 150)], [(f"cage20_k{k}", "cage20", k) for k in range(16, 48)])
emit("q2.txt", "x5n", [("w2", "s7_w2map@intact"), ("w1", "s7_w1map_rtl@intact"), ("v4", "v4@intact")], held)
st = inter([(f"lowbox_s{s}", f"lowbox_s{s}", s) for s in range(30)], [(f"cage20_k{k}", "cage20", k) for k in range(10)])
emit("q3.txt", "x5s", [("ref", "s7_w2map@intact")] + [(v, f"x5_{v}@intact") for v in ("tofn3", "tofn6", "tofr20", "tofr12", "tofhz5")], st)
for q, tag in (("q3f5", "fl5"), ("q3f10", "fl10"), ("q3d3", "dr3"), ("q3d6", "dr6")):
    emit(f"{q}.txt", "x5s", [(tag, "s7_w2map@intact")], st)
with open("q3c.txt", "w") as f:
    for name, world, seed in st:
        for c in (0.35, 0.65, 0.8):
            f.write(f"x5s_c{int(c * 100)}__{name} {world} s7_w2map@intact {seed} {P.format(c=c)}\n")
