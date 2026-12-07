"""One row per Gazebo flight of the person-follow study. usage: python3 collect.py <runs dir> <out.csv> <matrix.txt> [...]

Reads <runs dir>/<tag>/run.json (run_g4.py + person_gz.py) and rtf.log for every tag of the job lists, and scores from
the ticks in run.csv whom the estimate stood for (person_scn.score_identity: the same function person_gz.py puts in
run.json; the flights of 2026-12-06 were flown before it existed and have an older score there) and what the drone did
with a person within 1 m (person_scn.score_near), and after a forced escape (person_scn.score_kick, scenario approach_kick).
"""
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from person_scn import score_identity, score_kick, score_near  # noqa: E402

KEYS = ["ps_scenario", "ps_follow", "ps_hz", "ps_delay_s", "ps_gray", "ps_child", "ps_child_restarts", "ps_mover_sent", "ps_mover_failed", "ps_final_state", "ps_t_start", "ps_t_follow", "ps_locks",
        "ps_det_frames", "ps_inview", "ps_inview_hit", "ps_stray_boxes", "ps_stray_frames", "ps_age_med_s", "ps_frame_dt_med_s", "ps_frame_dt_p95_s", "ps_det_ms_p50", "ps_period_s", "ps_rtf",
        "ps_range_err_med_m", "ps_range_abs_med_m", "ps_range_abs_p90_m", "ps_range_rel_med", "ps_bearing_abs_med_deg",
        "ps_first_lock", "ps_on_first", "ps_on_target", "ps_on_other", "ps_with_estimate", "ps_follow_range_med_m", "ps_follow_range_min_m", "ps_follow_face_med_deg",
        "ps_follow_face_p90_deg", "ps_end_range_m", "ps_end_face_deg", "ps_near_min_m", "ps_near_min_t", "ps_near_min_state",
        "ps_under_1p2_s", "ps_under_0p8_s", "ps_touch", "ps_adv_ticks", "ps_adv_s", "ps_back_s", "ps_errors", "ps_status",
        "contact_episodes", "near_miss_episodes", "min_clearance_m", "radius_true_max_m", "escapes", "fence_turn_s", "ekf_err_xy_max_m",
        "path_m", "ps_kicks"]

runs, out = Path(sys.argv[1]), sys.argv[2]
rows = []
for m in sys.argv[3:]:
    for line in open(m):
        p = line.split()
        if not p or p[0].startswith("#"):
            continue
        tag, world, seed, scn = p[0], p[1], p[3], p[4]
        r = {"tag": tag, "world": world, "seed": seed, "scenario": scn, "ok": 0}
        try:
            j = json.load(open(runs / tag / "run.json"))
        except (OSError, ValueError):
            rows.append(r)
            continue
        r["ok"] = 1
        r.update({k: j.get(k) for k in KEYS})
        st = j.get("ps_state_s") or {}
        r.update({f"s_{k.lower()}": st.get(k, 0.0) for k in ("SEARCH", "FOLLOW", "LOST", "FAILED")})
        r["rules"] = json.dumps(j.get("ps_rules") or {})
        r["adv_first"] = json.dumps(j.get("ps_adv_first"))
        r["log"] = " | ".join(f"{t:.1f} {s}" for t, s in (j.get("ps_log") or []))[:1500]
        try:
            with open(runs / tag / "run.csv") as fh:
                ticks = list(csv.DictReader(fh))
            r.update(score_identity(ticks, j.get("ps_t_follow")))
            r.update(score_near(ticks, j.get("ps_t_start")))
            if ticks and "kick" in ticks[0]:
                r.update(score_kick(ticks))
        except OSError:
            pass
        r["rtf"] = None
        rp = runs / tag / "rtf.log"
        if rp.exists():
            for ln in open(rp):
                if ln.startswith("RTF run"):
                    r["rtf"] = float(ln.split()[2])
        rows.append(r)
fields = []
for r in rows:
    fields += [k for k in r if k not in fields]
with open(out, "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=fields)
    w.writeheader()
    w.writerows(rows)
print(len(rows), "rows,", sum(r["ok"] for r in rows), "with a result ->", out)
