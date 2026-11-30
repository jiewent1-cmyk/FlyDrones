#!/usr/bin/env python3
"""Build the compact result tables of the x5 campaign (2026-11-24 .. 11-28) from the run directories on the sim PC.

  runs.csv   one row per Gazebo flight: queue, tag, arm label, world, seed, flight options, queue environment
             (drift, flow noise parameters, ...) and the scalar metrics of run.json
  twin.csv   one row per fast-twin episode of twin_sweep.py (results/twin_speed.jsonl, twin_shuffle.jsonl), scalars only

Run on the sim PC:  python3 build_tables.py [--runs ~/sim/runs] [--x5 ~/sim/x5]
Standard library only. The per-run directories are not in git; these two files are what the figures and the report use.
"""
import argparse
import csv
import json
import re
from pathlib import Path

RUN_FIELDS = ["contact_episodes", "near_miss_episodes", "min_clearance_m", "coverage", "path_m", "fence_turn_s",
              "escapes", "ekf_err_xy_max_m", "ekf_err_xy_final_m", "radius_true_max_m", "over_box_s",
              "shield_clamp_ticks", "shield_retreat_ticks", "shield_unstick_ticks", "shield_map_ticks",
              "shield_drift_ticks", "struct_vetoes", "drift_mps", "drift_dir_deg", "hold_mode", "hold_ticks",
              "brake_onset_clearance_m", "escape_onset_clearance_m", "final_clearance_m", "fc_land", "sim_s", "wall_s"]
TWIN_SKIP = {"escape_triggers", "escape_at", "contact_where", "dyn_over", "variant"}


def queue_env(path):
    """KEY=value pairs of a queue's .env file (export lines), $HOME-paths shortened to the file name."""
    env = {}
    if path.exists():
        for line in path.read_text().splitlines():
            m = re.match(r"\s*export\s+(\w+)=(.*)", line)
            if m:
                env[m.group(1)] = ",".join(Path(p).name for p in m.group(2).split(",") if not p.startswith("$BASE"))
    return env


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", default=str(Path.home() / "sim" / "runs"))
    ap.add_argument("--x5", default=str(Path.home() / "sim" / "x5"))
    ap.add_argument("--out", default=str(Path(__file__).parent))
    a = ap.parse_args()
    runs, x5, out = Path(a.runs), Path(a.x5), Path(a.out)

    rows = []
    for log in sorted(runs.glob("matrix_q*.log")):
        q = log.stem[len("matrix_"):]
        qtxt = x5 / f"{q}.txt"
        if not qtxt.exists():
            continue
        lines = {l.split()[0]: l.split() for l in qtxt.read_text().splitlines() if l.strip() and not l.startswith("#")}
        env = queue_env(x5 / f"{q}.env")
        status = {}
        for l in log.read_text().splitlines():
            if l.strip() and not l.startswith("DONE"):
                status[l.split()[0]] = "FAILED" if " FAILED " in l else "ok"
        for tag, parts in lines.items():
            if tag not in status:
                continue  # never flown (q9n was stopped by hand on 2026-11-28)
            opts = " ".join(parts[4:])
            sec = re.search(r"--seconds (\S+)", opts)
            cru = re.search(r"--cruise (\S+)", opts)
            row = {"queue": q, "tag": tag, "label": tag.split("__")[0], "world": parts[1], "variant": parts[2],
                   "seed": parts[3], "seconds": sec and sec.group(1), "cruise": cru and cru.group(1),
                   "status": status[tag], "env_drift": env.get("ECPS_DRIFT_MPS", ""),
                   "env_drift_hold": env.get("ECPS_DRIFT_HOLD", ""), "env_extra_parm": env.get("EXTRA_PARM", "")}
            try:
                j = json.loads((runs / tag / "run.json").read_text())
            except (OSError, ValueError):
                j = {}
            for k in RUN_FIELDS:
                row[k] = j.get(k, "")
            rows.append(row)
    cols = list(rows[0].keys())
    with open(out / "runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)
    print(f"runs.csv: {len(rows)} rows, {sum(r['status'] == 'ok' for r in rows)} ok")

    trows = []
    for mode in ("speed", "shuffle"):
        p = x5 / "results" / f"twin_{mode}.jsonl"
        if not p.exists():
            continue
        for line in p.read_text().splitlines():
            if not line.strip():
                continue
            j = json.loads(line)
            r = {"sweep": mode}
            r.update({k: v for k, v in j.items() if k not in TWIN_SKIP and not isinstance(v, (list, dict))})
            trows.append(r)
    tcols = []
    for r in trows:
        tcols += [k for k in r if k not in tcols]
    with open(out / "twin.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=tcols)
        w.writeheader()
        w.writerows(trows)
    print(f"twin.csv: {len(trows)} rows")


if __name__ == "__main__":
    main()
