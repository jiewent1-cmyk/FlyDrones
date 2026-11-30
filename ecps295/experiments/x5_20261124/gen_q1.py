"""x5 queue 1 (2026-11-24): do the brain and its wiring still matter once the range shield is on?

Final hardware (front + rear 8x8 ToF + local 3D map shield, s7_w2map) with every control arm of rl/arms.py, plus the
current real airframe (front board only, s7_w1map_rtl). Same worlds and brain seeds for every arm (paired).
Lines are ordered world-major, so all arms of one world run within minutes of each other (same-day pairing) and an
interrupted batch stays balanced.
  lowbox_s0..49 with brain seed k = s, cage20 with seeds 0..15  ->  66 runs per arm
"""
P = "--mode patrol --seconds 120 --cruise 0.5 --max-forward 0.5 --fence-turn --ext-height"
ARMS = [("w2", "s7_w2map@intact"), ("w1", "s7_w1map_rtl@intact"), ("boff", "s7_w2map@brainoff"), ("nolm", "s7_w2map@noloom"),
        ("byp", "s7_w2map@bypass"), ("black", "s7_w2map@black"), ("frozen", "s7_w2map@frozen")]
ARMS += [(f"shf{k}", f"s7_w2map@shuffle{k}") for k in range(1, 6)]
worlds = [(f"lowbox_s{s}", f"lowbox_s{s}", s) for s in range(50)] + [(f"cage20_k{k}", "cage20", k) for k in range(16)]
# interleave cage20 among the lowbox worlds so an early stop still has both scenarios
order = []
lb, cg = worlds[:50], worlds[50:]
for i in range(50):
    order.append(lb[i])
    if i % 3 == 2 and cg:
        order.append(cg.pop(0))
order += cg
for name, world, seed in order:
    for a, variant in ARMS:
        print(f"x5a_{a}__{name} {world} {variant} {seed} {P}")
