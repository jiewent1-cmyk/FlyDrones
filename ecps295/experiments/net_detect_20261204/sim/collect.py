#!/usr/bin/env python3
"""One CSV row per Gazebo run of the net-detector study (run_g4 --net ...), from run.json and run.csv in ~/sim/runs/<tag>.

    python3 collect.py <matrix.txt> [<matrix.txt> ...] > runs.csv        (standard library only)

Distances: gap = body centre to the nearest net wall (truth); the prop tips are 0.13 m out, the camera about 0.09 m
ahead of the centre. A run is valid when it flew its simulated time, or ended early after at least 5 s in the air (a
crash is a result), and no wall-clock watchdog fired (camera stale, brain stalled: the simulation PC was overloaded).
floor_s = time below 0.15 m after the first second (the drone lying on the floor).
"""
import csv
import json
import os
import re
import sys

RUNS = os.path.expanduser("~/sim/runs")
PROP = 0.13
FIELDS = ["tag", "batch", "world", "mode", "seed", "trigger_m", "valid", "sim_s", "flown_s", "floor_s", "rtf", "strand_mm", "mesh_cm", "backdrop",
          "n_reports", "false_reports", "rep_t", "rep_dist_m", "rep_gap_m", "hit_gap_m", "hit320_gap_m", "hit640_gap_m",
          "brain_gap_m", "min_gap_m", "net_clear_m", "net_contact", "net_near", "stop_m", "dwell_s", "net_turn_s",
          "fence_turn_s", "path_m", "coverage", "escapes", "contact_episodes", "min_clearance_m", "det_ms_p50", "det_ms_p95",
          "compute_ms_p95", "fc_land"]


def f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def one(tag: str, batch: str, world: str, seed: str, args: str) -> dict:
    d = os.path.join(RUNS, tag)
    row = dict.fromkeys(FIELDS, "")
    row.update(tag=tag, batch=batch, world=world, seed=seed)
    m = re.search(r"--net (\w+)", args)
    row["mode"] = m.group(1) if m else "off"
    try:
        j = json.load(open(os.path.join(d, "run.json")))
        rows = list(csv.DictReader(open(os.path.join(d, "run.csv"))))
    except Exception as e:  # noqa: BLE001
        row["valid"] = f"0 ({type(e).__name__})"
        return row
    want = f(re.search(r"--seconds (\S+)", args).group(1))
    n = j.get("net") or {}
    lay = {}
    try:
        lay = json.load(open(os.path.expanduser(f"~/sim/wt/net/ecps295/gazebo/worlds/ecps295_{world}.layout.json"))).get("net", {})
    except Exception:  # noqa: BLE001
        pass
    rtf = ""
    try:
        for line in open(os.path.join(d, "rtf.log")):
            if line.startswith("RTF run"):
                rtf = line.split()[2]
    except OSError:
        pass
    gaps = [(f(r["t"]), f(r.get("net_gap"))) for r in rows]
    gaps = [(t, g) for t, g in gaps if g is not None]
    reps = n.get("reports") or []
    first = reps[0] if reps else None

    def first_gap(col, cond):
        for r in rows:
            v = f(r.get(col))
            if v is not None and cond(v) and f(r.get("net_gap")) is not None:
                return round(f(r["net_gap"]), 3)
        return ""

    brain = ""
    for r in rows:  # the brain's own first escape within 1.2 m of a net
        g = f(r.get("net_gap"))
        if g is not None and g < 1.2 and r.get("escape") == "1":
            brain = round(g, 3)
            break
    stop = ""
    if first is not None and first.get("gap_m") is not None:
        after = [g for t, g in gaps if first["t"] <= t <= first["t"] + 4.0]
        stop = round(first["gap_m"] - min(after), 3) if after else ""
    # as ~/sim/x5/runq.sh: the flight must have run its simulated time, and no wall-clock watchdog may have fired under load
    stale = [e[1] for e in j.get("watchdog_events", []) if "stale" in e[1] or "stalled" in e[1]]
    flown = f(rows[-1]["t"]) if rows else 0.0  # a flight that ends early after flying is a result (crash), not a failed run
    valid = int((j.get("sim_s", 0) >= 0.95 * want or flown >= 5.0) and not (stale and not j.get("fc_land")))
    floor = round(sum(1 for r in rows if (f(r["alt"]) or 0.0) < 0.15 and f(r["t"]) > 1.0) / 20.0, 1)  # lying on the floor
    mg = min((g for _, g in gaps), default=None)
    clear = [g - PROP for _, g in gaps]
    row.update(
        trigger_m=(n.get("settings") or {}).get("trigger_m", ""),
        valid=valid, sim_s=j.get("sim_s", ""), flown_s=flown, floor_s=floor, rtf=rtf,
        strand_mm=round(1000 * lay["strand_m"], 2) if "strand_m" in lay else "", mesh_cm=round(100 * lay["mesh_m"], 1) if "mesh_m" in lay else "",
        backdrop=lay.get("backdrop") if lay.get("backdrop") is not None else "",
        n_reports=len(reps), false_reports=sum(1 for r in reps if (r.get("gap_m") or 0) > 1.5),
        rep_t=first["t"] if first else "", rep_dist_m=first["dist_m"] if first else "", rep_gap_m=first["gap_m"] if first else "",
        hit_gap_m=first_gap("net_cells", lambda v: v >= n.get("settings", {}).get("cells_min", 8.0)),
        hit320_gap_m=first_gap("net320_hit", lambda v: v >= 1), hit640_gap_m=first_gap("net640_hit", lambda v: v >= 1),
        brain_gap_m=brain, min_gap_m="" if mg is None else round(mg, 3), net_clear_m="" if mg is None else round(mg - PROP, 3),
        net_contact=int(mg is not None and mg - PROP < 0), net_near=sum(1 for p, q in zip(clear, clear[1:]) if p >= 0.1 > q),
        stop_m=stop, dwell_s=round(sum(1 for _, g in gaps if g < 0.8) / 20.0, 1), net_turn_s=n.get("turn_s", ""),
        fence_turn_s=j.get("fence_turn_s", ""), path_m=j.get("path_m", ""), coverage=j.get("coverage", ""), escapes=j.get("escapes", ""),
        contact_episodes=j.get("contact_episodes", ""), min_clearance_m=j.get("min_clearance_m", ""),
        det_ms_p50=(n.get("det_ms_p50_p95_max") or ["", ""])[0], det_ms_p95=(n.get("det_ms_p50_p95_max") or ["", ""])[1],
        compute_ms_p95=(j.get("compute_ms_p50_p95_max") or ["", ""])[1], fc_land=int(bool(j.get("fc_land"))),
    )
    return row


if __name__ == "__main__":
    w = csv.DictWriter(sys.stdout, fieldnames=FIELDS)
    w.writeheader()
    for path in sys.argv[1:]:
        batch = os.path.basename(path).rsplit(".", 1)[0]
        for line in open(path):
            if not line.strip() or line.startswith("#"):
                continue
            tag, world, _variant, seed, args = line.split(None, 4)
            w.writerow(one(tag, batch, world, seed, args))
