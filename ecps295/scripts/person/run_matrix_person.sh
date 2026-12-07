# usage: run_matrix_person.sh <matrix file> <log>     each line: <tag> <world> <variant> <seed> <scenario> <run_g4 args...>
# 2026-12-06 person-follow copy of scripts/trk/run_matrix_trk.sh: one flight per line through gz_g4_person.sh, one summary
# line per flight in <log>. NAV / EXTRA_PARM come from the environment (the study's env.sh).
H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
M=$(cd "$H/../.." && pwd)/minifly
while read -r tag world variant seed scn args; do
  [ -z "$tag" ] || [ "${tag:0:1}" = "#" ] && continue
  arm=intact; [[ $variant == *@* ]] && { arm=${variant#*@}; variant=${variant%%@*}; }
  mods="--config $M/$variant.yaml --decoder ecps --pilot ecps --retina ecps"
  SCN=$scn ECPS_ARM=$arm bash $H/gz_g4_person.sh ecps295_$world.sdf $tag "$args --seed $seed $mods --out run" > /dev/null 2>&1
  /usr/bin/python3 - "$tag" "$HOME/sim/runs/$tag/run.json" <<'PY' >> "$2"
import json, os, sys
tag, path = sys.argv[1], sys.argv[2]
try:
    j = json.load(open(path))
except Exception as e:
    print(f"{tag} FAILED {e!r}"); sys.exit()
keys = ["ps_scenario", "ps_hz", "ps_final_state", "ps_t_follow", "ps_locks", "ps_first_lock", "ps_on_first", "ps_on_target", "ps_on_other", "ps_follow_range_med_m",
        "ps_follow_face_med_deg", "ps_end_range_m", "ps_near_min_m", "ps_touch", "ps_adv_s", "ps_inview", "ps_inview_hit", "ps_stray_frames",
        "ps_range_abs_med_m", "ps_frame_dt_med_s", "ps_age_med_s", "ps_rtf", "radius_true_max_m", "contact_episodes", "escapes", "ekf_err_xy_max_m"]
rtf = None
rp = path.replace("run.json", "rtf.log")
for line in open(rp) if os.path.exists(rp) else []:
    if line.startswith("RTF run"):
        rtf = line.split()[2]
print(tag, " ".join(f"{k}={j.get(k)}" for k in keys), f"rtf_run={rtf}")
PY
done < "$1"
echo DONE >> "$2"
