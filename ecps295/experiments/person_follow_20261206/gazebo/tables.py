#!/usr/bin/env python
"""Tables of the Gazebo flights of the person-following study, from flights.csv (collect.py). Prints Markdown.

    python tables.py [flights.csv]
"""
import csv
import statistics
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
rows = list(csv.DictReader(open(sys.argv[1] if len(sys.argv) > 1 else HERE / "flights.csv")))
ok = [r for r in rows if r["ok"] == "1"]
ORDER = ["stand_in", "stand_f", "stand_short", "stand_out", "stand_far", "orbit_in", "orbit_out", "walk_by", "leave", "approach_slow", "approach_fast",
         "approach_short", "approach_kick", "cross", "pair", "behind"]
ARMS = [("d5", "5 Hz / 0.15 s"), ("d3", "3 Hz / 0.30 s"), ("d2", "2 Hz / 0.45 s"), ("g5", "5 Hz, gray frames"), ("h5", "5 Hz, body-height rule alone"),
        ("c5", "5 Hz, detector in the child process"), ("x1", "5 Hz, repeat with every box recorded"), ("x2", "5 Hz, repeat with every box recorded"),
        ("w5", "5 Hz, colour weight 2.0 in the match (feat_weight)"), ("f5", "5 Hz, with the in-front rule alone"), ("fg", "5 Hz, gray frames, with the in-front rule alone"),
        ("f3", "3 Hz, with the in-front rule alone"), ("k5", "5 Hz, final code of 12-06"), ("kg", "5 Hz, gray frames, final code of 12-06"), ("k3", "3 Hz, final code of 12-06"),
        ("o5", "5 Hz, code of 12-06, forced escape"), ("o3", "3 Hz, code of 12-06, forced escape"),
        ("n5", "5 Hz, code of 12-07 (side-cut rule, lead limits)"), ("n3", "3 Hz, code of 12-07 (side-cut rule, lead limits)"),
        ("m5", "5 Hz, code of 12-07 b (people in the range shield, distance re-anchor on a walk-off)"),
        ("m3", "3 Hz, code of 12-07 b (people in the range shield, distance re-anchor on a walk-off)"),
        ("q5", "5 Hz, code of 12-07 c (b + re-anchor after an occlusion)"), ("q3", "3 Hz, code of 12-07 c (b + re-anchor after an occlusion)")]


def num(s):
    return None if s in ("", "None", None) else float(s)


CODE = {"o": "12-06", "n": "12-07", "m": "12-07 b", "q": "12-07 c"}


def arm_of(r):
    return r["tag"].split("_")[1]


def cell(vals, fmt="{:.2f}", pct=False):
    v = [x * (100.0 if pct else 1.0) for x in vals if x is not None]
    if not v:
        return "-"
    return " / ".join(fmt.format(x) for x in v)


print(f"{len(rows)} flights in the lists, {len(ok)} with a result\n")
print("### Validity\n")
rtf = [num(r.get("ps_rtf")) for r in ok if num(r.get("ps_rtf")) is not None]
fdt = defaultdict(list)
age = defaultdict(list)
for r in ok:
    if num(r.get("ps_frame_dt_med_s")) is not None:
        fdt[r["ps_hz"]].append(num(r["ps_frame_dt_med_s"]))
        age[r["ps_hz"]].append(num(r["ps_age_med_s"]))
print(f"- real-time factor in flight: median {statistics.median(rtf):.2f}, range {min(rtf):.2f} to {max(rtf):.2f}")
for hz in sorted(fdt, key=float, reverse=True):
    print(f"- {float(hz):g} Hz arm: frame interval median {statistics.median(fdt[hz]):.3f} s of simulated time, frame age at use {statistics.median(age[hz]):.3f} s"
          f" ({len(fdt[hz])} flights)")
print(f"- mover: {sum(int(num(r.get('ps_mover_sent')) or 0) for r in ok)} poses sent, {sum(int(num(r.get('ps_mover_failed')) or 0) for r in ok)} failed")
print(f"- detector errors: {sum(int(num(r.get('ps_errors')) or 0) for r in ok)}; contacts with the world: {sum(int(num(r.get('contact_episodes')) or 0) for r in ok)} episodes;"
      f" EKF position error max {max(num(r['ekf_err_xy_max_m']) for r in ok if num(r.get('ekf_err_xy_max_m')) is not None):.2f} m;"
      f" farthest from take-off {max(num(r['radius_true_max_m']) for r in ok if num(r.get('radius_true_max_m')) is not None):.2f} m")

for arm, name in ARMS:
    sel = [r for r in ok if arm_of(r) == arm and r["scenario"] != "empty"]
    if not sel:
        continue
    print(f"\n### {name}\n")
    print("| Scenario | Lock after s | Estimate on the first-locked person % | On the other person % | Distance to the scenario's main person m (median in FOLLOW) | "
          "Facing error to them deg (median) | Nearest to anybody m | Advance on a person within 1.5 m s | Under 1.2 m s | Touch | "
          "Range error % (median abs) | Found in view % | Frames with a stray box | End state |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for s in ORDER:
        g = sorted((r for r in sel if r["scenario"] == s), key=lambda r: r["tag"])
        if not g:
            continue
        ts = [None if num(r["ps_t_follow"]) is None else num(r["ps_t_follow"]) - num(r["ps_t_start"]) for r in g]
        found = [None if not num(r["ps_inview"]) else num(r["ps_inview_hit"]) / num(r["ps_inview"]) for r in g]
        two = any(num(r["ps_on_other"]) for r in g) or s in ("cross", "pair", "behind")
        print(f"| {s} | {cell(ts, '{:.1f}')} | {cell([num(r['ps_on_first']) for r in g], '{:.0f}', True)} | "
              f"{cell([num(r['ps_on_other']) for r in g], '{:.0f}', True) if two else '-'} | {cell([num(r['ps_follow_range_med_m']) for r in g])} | "
              f"{cell([num(r['ps_follow_face_med_deg']) for r in g], '{:.1f}')} | {cell([num(r['ps_near_min_m']) for r in g])} | "
              f"{cell([num(r['ps_adv_s']) for r in g], '{:.2f}')} | {cell([num(r['ps_under_1p2_s']) for r in g], '{:.1f}')} | "
              f"{' / '.join('yes' if r['ps_touch'] == 'True' else 'no' for r in g)} | {cell([num(r['ps_range_rel_med']) for r in g], '{:.0f}', True)} | "
              f"{cell(found, '{:.0f}', True)} | {' / '.join(str(int(num(r['ps_stray_frames']) or 0)) for r in g)} | {' / '.join(r['ps_final_state'] for r in g)} |")

ap = [r for r in ok if r["scenario"].startswith("approach") and r["scenario"] != "approach_kick"]
if ap:
    print("\n### A person within 1 m of the drone (approach flights)\n")
    print("| Code | Flights | Nose more than 45 deg off them: flights, s | The layer turning away from them: flights, s | An escape of the brain meanwhile: flights | More than one lock |")
    print("|---|---|---|---|---|---|")
    for name, arms in (("12-06, as committed (d, h) and with the in-front rule alone (f)", ("d5", "d3", "d2", "h5", "f5", "f3")),
                       ("12-06, final (k)", ("k5", "k3")), ("12-07 (n)", ("n5", "n3")), ("12-07 b (m)", ("m5", "m3")), ("12-07 c (q)", ("q5", "q3"))):
        g = [r for r in ap if arm_of(r) in arms]
        if not g:
            continue
        aw, wr = [num(r["ps_near1_away_s"]) for r in g], [num(r["ps_near1_wrong_s"]) for r in g]
        print(f"| {name} | {len(g)} | {sum(x > 0 for x in aw)}, {' / '.join(f'{x:.1f}' for x in sorted(aw) if x > 0) or '-'} | "
              f"{sum(x > 0 for x in wr)}, {' / '.join(f'{x:.2f}' for x in sorted(wr) if x > 0) or '-'} | "
              f"{sum(num(r['ps_near1_escape_s']) > 0 for r in g)} | {sum(int(num(r['ps_locks'])) > 1 for r in g)} |")
kk = sorted((r for r in ok if r["scenario"] == "approach_kick"), key=lambda r: (arm_of(r)[1], "onmq".index(arm_of(r)[0]), r["tag"]))
if kk:
    print("\n### After a forced escape (approach_kick: two per flight, 2.0 s at the full yaw rate, the person walking up)\n")
    print("| Flight | Code | Hz | Escape lasted s (with the brain's own) | Nose off them at most deg | Facing them again after s | Layer turning the wrong way s | "
          "Lost them after it | Locks | Nearest m | Advance s |")
    print("|---|---|---|---|---|---|---|---|---|---|---|")
    sp = lambda v: str(v).replace("/", " / ")  # noqa: E731
    for r in kk:
        print(f"| {r['tag'][3:]} | {CODE[arm_of(r)[0]]} | {float(r['ps_hz']):g} | {sp(r['ps_kick_esc_s'])} | {sp(r['ps_kick_off_deg'])} | "
              f"{sp(r['ps_kick_back_s'])} | {sp(r['ps_kick_wrong_s'])} | {r['ps_kick_lost']} of {r['ps_kick_n']} | {r['ps_locks']} | "
              f"{r['ps_near_min_m']} | {r['ps_adv_s']} |")
    for tag, code in CODE.items():
        g = [r for r in kk if arm_of(r)[0] == tag]
        bk = [float(x) for r in g for x in r["ps_kick_back_s"].split("/") if x]
        wr = [float(x) for r in g for x in r["ps_kick_wrong_s"].split("/") if x]
        if bk:
            print(f"\n{code}: {len(bk)} escapes in {len(g)} flights; facing them again after median {statistics.median(bk):.2f} s, worst {max(bk):.2f} s;"
                  f" the layer turning the wrong way after {sum(w > 0 for w in wr)} of them, {sum(wr):.2f} s in all; lost them after"
                  f" {sum(int(r['ps_kick_lost']) for r in g)}; flights with more than one lock {sum(int(num(r['ps_locks'])) > 1 for r in g)}")

emp = [r for r in ok if r["scenario"] == "empty"]
if emp:
    print("\n### Nobody in the world\n")
    print("| World | Detector frames | Frames with a box | Boxes | Locks | End state |")
    print("|---|---|---|---|---|---|")
    for r in emp:
        print(f"| {r['world']} | {r['ps_det_frames']} | {r['ps_stray_frames']} | {r['ps_stray_boxes']} | {r['ps_locks']} | {r['ps_final_state']} |")
bad = [r for r in rows if r["ok"] != "1"]
if bad:
    print("\nNo result:", ", ".join(r["tag"] for r in bad))
