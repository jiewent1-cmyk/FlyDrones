#!/usr/bin/env python3
"""Matrix of the Gazebo net-detector study (2026-12-04): one line per flight, format of scripts/trk/run_matrix_trk.sh.

    python3 gen_matrix.py > main.txt
    python3 gen_matrix.py far > far.txt      # detection range by analysis width (run with 2 instances: the 640 px
                                             # detector threads load the simulation PC)
    python3 gen_matrix.py confirm > confirm.txt   # head-on, looming-blind, other seeds: flown again after the detector
                                             # got its exposure step (the main matrix had flown without it)

Arms
  see / blind   the brain as flown, or with its looming reactions off (no brake, no saccade, no giant-fibre escape, no
                looming term in the yaw). In Gazebo the brain's looming cells see the rendered net and turn the drone
                away 0.3 to 0.5 m in front of it, at every strand thickness tried; on the real drone (2026-12-03) they
                fired in the last 0.1 to 0.2 m and the drone flew into the net. "blind" stands for that real behaviour,
                so that the net layer is tested on its own.
  observe / act the detector only reports, or the pilot's net layer acts.
Every flight: emulated ToF blind to the net walls (--tof-no-net), s7_w2map, flow navigation, cruise 0.25 m/s.
"""
import sys

BASE = "--mode patrol --seconds {s} --cruise 0.5 --max-forward 0.5 --fence-turn --ext-height --tof-no-net"
BLIND = (" --set decoder.brake_terms={} --set decoder.ecps.saccade.enabled=false --set decoder.escape.terms=[]"
         " --set decoder.axes.yaw.terms.DNp03_L=0 --set decoder.axes.yaw.terms.DNp03_R=0")
SHADOW = " --net-shadow 320,640"
lines = []


def add(tag: str, world: str, seed: int, secs: int, brain: str, net: str, extra: str = "") -> None:
    args = BASE.format(s=secs) + (BLIND if brain == "blind" else "") + f" --net {net}" + extra
    lines.append(f"net_{tag}_{brain[0]}{net[0]}_s{seed} {world} s7_w2map {seed} {args}")


# H  head-on at the north net 1.55 m from the take-off point, two strand thicknesses
for world, name in (("net_n", "h17"), ("net_n_t10", "h10")):
    for brain in ("see", "blind"):
        for net in ("observe", "act"):
            for seed in (1, 2, 3, 4):
                add(name, world, seed, 45, brain, net, SHADOW if net == "observe" else "")
# G  other geometries: 30 and 55 deg off the normal, into a corner, and the 3.05 m cage (every net inside the fence)
for world, name, secs in (("net_n30", "g30", 45), ("net_n55", "g55", 45), ("net_ne", "gne", 45), ("net_s10", "s10", 60)):
    for seed in (1, 2):
        add(name, world, seed, secs, "blind", "observe")
    for seed in (1, 2, 3, 4):
        add(name, world, seed, secs, "blind", "act")
for seed in (1, 2):
    add("s10", "net_s10", seed, 60, "see", "observe")
    add("s10", "net_s10", seed, 60, "see", "act")
# T  later reports: how close may the first report come and the drone still stops
for trig in (0.6, 0.45, 0.35):
    for seed in (1, 2, 3):
        add(f"t{int(trig * 100)}", "net_n", seed, 30, "blind", "act", f" --net-set trigger_m={trig}")
# V  visibility: strand thickness, mesh size, what stands behind the net
for world in ("net_n_t30", "net_n_t13", "net_n_t07", "net_n_t05", "net_n_m50", "net_n_m100", "net_n_bright", "net_n_mid", "net_n_dark"):
    for seed in (1, 2):
        add("v" + world.removeprefix("net_n_"), world, seed, 30, "blind", "act", SHADOW)
# C  the usual cage20 flight (boxes, centred take-off, nets 3.05 m away): does the layer disturb a normal patrol
for seed in (1, 2, 3, 4, 5):
    add("c", "net_c", seed, 120, "see", "observe")
    add("c", "net_c", seed, 120, "see", "act")
if "far" in sys.argv[1:]:
    # F  a 3 m straight approach to the net (fence widened to 4 m, no fence turn, looming-blind brain, layer off): at what
    #    distance does each analysis width first see the mesh
    lines.clear()
    far = BASE.replace(" --fence-turn", "").format(s=22) + BLIND + " --set safety.geofence_radius_m=4.0 --net observe" + SHADOW
    for world in ("net_open", "net_open_t10", "net_open_t07", "net_open_t05"):
        for seed in (1, 2):
            lines.append(f"net_f{world.removeprefix('net_open').lstrip('_') or 't17'}_bo_s{seed} {world} s7_w2map {seed} {far}")
if "confirm" in sys.argv[1:]:
    lines.clear()
    for world, name in (("net_n", "x17"), ("net_n_t10", "x10")):
        for net in ("observe", "act"):
            for seed in (5, 6):
                add(name, world, seed, 30, "blind", net)
print("\n".join(lines))
