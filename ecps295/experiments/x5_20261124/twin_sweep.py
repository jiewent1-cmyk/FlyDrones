"""x5 fast-twin side jobs (2026-11-26), run next to the Gazebo queue on 2 niced processes.

  shuffle: null distribution of the wiring effect: intact, brainoff, bypass and shuffle1..30 on lowbox_s0..31 (cruise 0.5)
  speed:   speed-coverage Pareto: intact, bypass, classic default, classic x5c_s2 best, cruise 0.3..0.8 on lowbox_s0..23
Same set-up as scripts/classic_twin_eval.py (N3 std set: s7_w2map shield, flow-EKF nav flow_dr(k), brain seed k).
Results are appended to ~/sim/x5/results/twin_<mode>.jsonl; finished (tag, seed) pairs are skipped on a restart.
"""
import json, os, sys
from pathlib import Path
E = Path.home() / "sim/wt/x5c/ecps295"
sys.path.insert(0, str(E)); os.chdir(E)
from rl import hw_arms, params
from rl import shield_screen as ss
from rl.batch import run_jobs
from rl.episode import deep_merge

mode = sys.argv[1]; procs = int(sys.argv[2]) if len(sys.argv) > 2 else 2
out = Path.home() / f"sim/x5/results/twin_{mode}.jsonl"
base = ss.CONDS["s7_w2map"][2]
runs = []  # (tag, arm, overrides, n worlds)
if mode == "shuffle":
    arms = ["intact", "brainoff", "bypass"] + [f"shuffle{k}" for k in range(1, 31)]
    runs = [(a, a, base, 32) for a in arms]
elif mode == "speed":
    params.set_space("classic")
    cls2 = params.full_overrides(json.load(open("rl/out/x5c_s2/best_val.json"))["z"], "classic")
    cls2 = {"classic": cls2["classic"]}  # controller rules only; speed comes from the sweep
    for c in (0.3, 0.4, 0.5, 0.6, 0.7, 0.8):
        sp = {"decoder": {"cruise": c}, "safety": {"max_forward": c}}
        runs += [(f"intact@{c}", "intact", deep_merge(base, sp), 24), (f"bypass@{c}", "bypass", deep_merge(base, sp), 24),
                 (f"cls0@{c}", "classic", deep_merge(base, sp), 24), (f"cls2@{c}", "classic", deep_merge(deep_merge(base, cls2), sp), 24)]
else:
    sys.exit("mode: shuffle | speed")
done = set()
if out.exists():
    for l in open(out):
        r = json.loads(l)
        if "error" not in r: done.add((r["tag"], r["seed"]))
J = [{"tag": t, "variant": ss.V4, "arm": a, "overrides": ov, "seconds": 90.0, "seed": k, "world": f"lowbox_s{k}",
      "dyn_over": hw_arms.flow_dr(k)} for t, a, ov, n in runs for k in range(n) if (t, k) not in done]
print(mode, len(J), "episodes to run", flush=True)
run_jobs(J, procs, str(out))
print(mode, "done", flush=True)
