"""Job lists of the person-follow Gazebo study (2026-12-06). usage: python3 gen_matrix.py <out dir>

Line format (scripts/person/run_matrix_person.sh): <tag> <world> <variant> <seed> <scenario> <run_g4 args...>
  shake.txt   every scenario once (harness check)
  main.txt    every scenario at 5 and 3 frames per second, the key ones at 2; gray frames for the two-people cases;
              two flights with the detector in the companion's child process; the short person with the body-height rule alone
  empty.txt   nobody in the world: false locks
"""
import sys
from pathlib import Path

BASE = "--mode patrol --cruise 0.5 --max-forward 0.5 --fence-turn --ext-height --track-at 6"
VARIANT = "s7_w2map"
ARMS = {"d5": "--person-hz 5 --person-delay 0.15", "d3": "--person-hz 3 --person-delay 0.30", "d2": "--person-hz 2 --person-delay 0.45"}
SCN = ["stand_in", "stand_out", "stand_far", "stand_f", "stand_short", "approach_short", "orbit_out", "orbit_in", "walk_by", "approach_slow", "approach_fast", "cross", "pair",
       "leave", "behind"]
KEY = ["stand_in", "orbit_in", "walk_by", "approach_fast", "cross", "behind"]
SECONDS = {"leave": 110, "pair": 100, "cross": 110, "behind": 90}


def line(tag, world, seed, scn, arm, extra=""):
    return f"{tag} {world} {VARIANT} {seed} {scn} {BASE} --seconds {SECONDS.get(scn, 100)} {ARMS[arm]} {extra}".rstrip()


out = Path(sys.argv[1])
shake = [line(f"pp_shake_{s}", "cage20_pp", 1, s, "d5") for s in SCN]
main = []
for arm, scns, seeds in (("d5", SCN, (1, 2)), ("d3", SCN, (1,)), ("d2", KEY, (1,))):
    main += [line(f"pp_{arm}_{s}_s{k}", "cage20_pp", k, s, arm) for s in scns for k in seeds]
main += [line(f"pp_g5_{s}_s{k}", "cage20_pp", k, s, "d5", "--person-gray") for s in ("cross", "pair") for k in (1,)]
main += [line(f"pp_h5_{s}_s{k}", "cage20_pp", k, s, "d5", """--person-cfg {"feet_deg":90}""") for s in ("stand_short", "approach_short") for k in (1,)]  # height rule alone
main += [line(f"pp_c5_{s}_s1", "cage20_pp", 1, s, "d5", """--person-cfg {"process":true}""") for s in ("stand_in", "walk_by")]  # detector child process
empty = [f"pp_empty_{w}_s{k} {w}_pp {VARIANT} {k} empty {BASE} --seconds 120 {ARMS['d5']}" for w in ("cage20", "lowbox_s0", "flat") for k in (1,)]
for name, rows in (("shake", shake), ("main", main), ("empty", empty)):
    (out / f"{name}.txt").write_text("\n".join(rows) + "\n")
    print(name, len(rows))
