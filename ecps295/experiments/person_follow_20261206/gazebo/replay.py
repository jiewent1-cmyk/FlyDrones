"""Replay Gazebo detector logs offline with PersonFollow and the recorded drone trajectory.

Run with PYTHONPATH=src:ecps295 and pass one or more run directories. The logs provide
EKF position, truth yaw, rounded box readings and colour overlap with the original lock.
Older logs contain only boxes matched to a true person and omit colour. Box width is
approximated when reconstructing range bounds. The replay holds the drone trajectory fixed.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import types
from pathlib import Path
from statistics import median
from unittest.mock import patch

import numpy as np

import ecps_person as P
from flydrones.motor import FlightCommand
from person_gz import PRESETS
from person_sim import make_pilot

HERE = Path(__file__).resolve().parent


def flight_cfgs() -> dict[str, dict]:
    """The layer's configuration of every flight of the job lists (gazebo/lists/*.txt): the preset and the layer
    section of the --person-cfg the flight was started with."""
    out: dict[str, dict] = {}
    for path in sorted((HERE / "lists").glob("*.txt")):
        for line in path.read_text().splitlines():
            tag, _, args = line.partition(" ")
            if not tag or tag.startswith("#"):
                continue
            _, sep, cfg = args.partition("--person-cfg ")
            out[tag] = json.JSONDecoder().raw_decode(cfg.lstrip())[0] if sep else {}
    return out


CFGS = flight_cfgs()


class Flight:
    """The controller ticks and detector frames from one flight."""

    def __init__(self, run_dir: str):
        self.dir = Path(run_dir)
        with (self.dir / "run.csv").open(newline="") as fh:
            self.rows = list(csv.DictReader(fh))
        self.frames = json.loads((self.dir / "person_frames.json").read_text())
        self.meta = json.loads((self.dir / "run.json").read_text())
        self.legacy = all("obs" not in f for f in self.frames)
        self.by_t = {f["t"]: f for f in self.frames}

    def pose(self, row) -> tuple[float, float, float, float]:
        return (float(row["ekf_north"] or row["north"]), float(row["ekf_east"] or row["east"]),
                float(row["true_yaw"] or 0.0), float(row["ekf_alt"] or row["alt"] or 1.0))

    def layer_cfg(self) -> dict:
        cfg = CFGS.get(self.dir.name, {})
        return {**PRESETS.get(cfg.get("preset", ""), {}), **(cfg.get("layer") or {})}


def frame_boxes(frame: dict) -> tuple[list[P.PersonObs], dict[int, float]]:
    """Reconstruct boxes and attach the recorded colour overlaps to this frame."""
    people = [p for p in frame["people"] if p["hit"]]
    boxes = frame.get("obs")
    if boxes is None:
        # Older logs have the best box per person. Two truth entries may refer to the same box.
        boxes = list(dict.fromkeys(
            (round(p["b"] + p["db"], 2), p["range"], p["score"], p["how"], None, p["cut"])
            for p in people
        ))
    obs, overlaps = [], {}
    for bearing, rng, score, how, sim, *cuts in boxes:
        # The same detection is logged against truth with its top and bottom angles.
        matches = [p for p in people if p["score"] == score and p["range"] == rng
                   and abs((bearing - p["b"] - p["db"] + 180) % 360 - 180) <= 0.02]
        person = matches[0] if matches else None
        cut_hint = person["cut"] if person else None
        cut, _, wcut = ((cuts[0] if cuts else cut_hint) or "").partition("/")
        top, bot = (person["top"], person["bot"]) if person else (30.0, -30.0)
        width = 2.0 * math.degrees(math.atan(0.225 / max(person["d"], 0.3))) if person else 30.0
        feat = np.array([1.0], dtype=np.float32) if sim is not None else None
        if feat is not None:
            overlaps[id(feat)] = sim
        box = P.PersonObs(frame["stamp"], bearing, top, bot, width, score, (0.0, 0.0, 0.0, 0.0),
                          cut=cut, wcut=wcut, feat=feat, range_m=rng, how=how)
        box.max_m = P.person_max_range(box)
        obs.append(box)
    return obs, overlaps


class Source:
    """The detector of the flight, as the layer sees it: the newest frame's boxes and its stamp."""

    def __init__(self):
        self.obs: list[P.PersonObs] = []
        self.stamp = 0.0
        self.alt_m: float | None = None
        self.wide_every = 3

    def latest_all(self):
        return self.obs, self.stamp

    def hint(self, *a, **k) -> None:
        pass

    def no_hint(self) -> None:
        pass


def replay(fl: Flight, t0: float = 0.0, t1: float = 1e9, layer: dict | None = None) -> dict:
    """Feed the recorded frames into a fresh PersonFollow and return its trace and events."""
    pilot = make_pilot({**fl.layer_cfg(), **(layer or {})}, fence=2.0)
    tg = pilot.target
    src = tg.source = Source()
    start_t = float(fl.meta.get("ps_t_start", 6.0))
    started = False
    trace = []
    overlaps = {}
    with patch.object(P, "feat_sim", lambda feat, _: overlaps.get(id(feat))):
        for row in fl.rows:
            t = float(row["t"])
            if t > t1:
                break
            if not started and t >= start_t:
                tg.start(start_t)
                started = True
            frame = fl.by_t.get(t)
            if frame is not None:
                src.obs, overlaps = frame_boxes(frame)
                src.stamp = frame["stamp"]
            n, e, yaw, alt = fl.pose(row)
            tel = types.SimpleNamespace(t=t, x_m=n, y_m=e, yaw_deg=yaw, alt_m=alt)
            tg.update(pilot, FlightCommand(forward=0.5), tel, t)
            if t >= t0:
                trace.append(dict(t=t, st=tg.state, lock=tg.locks, est=tg.est, rec=row))
    return dict(trace=trace, locks=tg.locks, events=tg.log)


def compare(fl: Flight, rp: dict) -> dict:
    """The recorded states and estimate against the replayed ones."""
    rec_states, rep_states = [], []
    est_err, rng_err, rng_err_rec = [], [], []
    for r in rp["trace"]:
        rec = r["rec"]
        rec_states.append(rec["trk"])
        rep_states.append(r["st"])
        if r["est"] and rec.get("est_n"):
            est_err.append(math.hypot(r["est"][0] - float(rec["est_n"]), r["est"][1] - float(rec["est_e"])))
        tr = rec.get("true_range")
        if tr:
            n, e, _, _ = fl.pose(rec)
            if r["est"]:
                d = math.hypot(r["est"][0] - n, r["est"][1] - e)
                rng_err.append(abs(d - float(tr)))
            if rec.get("est_n"):
                d = math.hypot(float(rec["est_n"]) - n, float(rec["est_e"]) - e)
                rng_err_rec.append(abs(d - float(tr)))
    same = sum(1 for a, b in zip(rec_states, rep_states) if a == b)
    return dict(n=len(rec_states), same=same, rec=rec_states, rep=rep_states,
                est_err=max(est_err) if est_err else None, rng_err=rng_err,
                rng_err_med=median(rng_err) if rng_err else None,
                rng_err_rec=median(rng_err_rec) if rng_err_rec else None,
                rng_err_rec_max=max(rng_err_rec) if rng_err_rec else None)


def changes(states: list[str], times: list[float]) -> list[str]:
    out = []
    for i, s in enumerate(states):
        if i == 0 or s != states[i - 1]:
            out.append(f"{states[i - 1] if i else '-'}->{s}@{times[i]:.2f}")
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+", help="run directories (~/sim/runs/pp_*)")
    ap.add_argument("--csv", default="", help="write one row per tick of every flight")
    ap.add_argument("--layer", default="{}", help="JSON: the layer's configuration of the replay (over the flight's)")
    ap.add_argument("--t0", type=float, default=0.0)
    ap.add_argument("--t1", type=float, default=1e9)
    a = ap.parse_args()
    layer = json.loads(a.layer)
    rows_out = []
    for run in a.runs:
        fl = Flight(run)
        rp = replay(fl, a.t0, a.t1, layer)
        cm = compare(fl, rp)
        name = fl.dir.name
        times = [r["t"] for r in rp["trace"]]
        print(f"\n== {name}  scenario {fl.meta.get('ps_scenario')} {fl.meta.get('ps_hz')} Hz  "
              f"locks: recorded {fl.meta.get('ps_locks')}, replay {rp['locks']}")
        print(f"   states equal on {cm['same']} of {cm['n']} ticks; "
              f"LOST ticks recorded {sum(1 for s in cm['rec'] if s == 'LOST')}, "
              f"replay {sum(1 for s in cm['rep'] if s == 'LOST')}")
        if fl.legacy:
            print("   legacy log, replay uses only boxes matched to truth")
        print("   recorded:", " ".join(changes(cm["rec"], times)))
        print("   replayed:", " ".join(changes(cm["rep"], times)))
        if cm["est_err"] is not None:
            print(f"   worst estimate difference from the recording: {cm['est_err']:.2f} m")
        if cm["rng_err"]:
            print(f"   replay range error: median {cm['rng_err_med']:.2f} m, worst {max(cm['rng_err']):.2f} m")
        if cm["rng_err_rec"] is not None:
            print(f"   recorded range error: median {cm['rng_err_rec']:.2f} m, worst {cm['rng_err_rec_max']:.2f} m")
        for r in rp["trace"]:
            n, e = r["est"] if r["est"] is not None else (None, None)
            rows_out.append(dict(run=name, t=r["t"], state=r["st"], rec_state=r["rec"]["trk"],
                                 lock=r["lock"], est_n=n, est_e=e))
    if a.csv:
        with open(a.csv, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=["run", "t", "state", "rec_state", "lock", "est_n", "est_e"])
            w.writeheader()
            w.writerows(rows_out)


if __name__ == "__main__":
    main()
