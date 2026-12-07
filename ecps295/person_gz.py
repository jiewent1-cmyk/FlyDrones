"""Gazebo side of the person-follow test (2026-12-06, run_g4.py --person <truth file>).

The drone's colour camera (cam_bridge 640x480 rgb stream, a 120 deg equidistant lens pitched 12 deg down) feeds the
companion's own PersonThread and detector; PersonFollow sits in the pilot's target slot as on the Pi. The detector's
pace and delay are set here (--person-hz, --person-delay): the Pi needs about 0.2 to 0.5 s per frame, this PC 0.01 s.
Both are counted in simulated time (SimClock): two flights side by side run at 0.9 of real time and three at 0.7, and a
detector paced by the wall clock was that much faster than asked. The frame stamps and the layer's clock (tel.t) are
on the same clock, so every timing rule of the layer sees the detector it would see at real-time factor 1.
gazebo/person_mover.py moves the people and writes where they are; this module reads that file each tick, tells the
mover the flight time and the drone's place each tick, and scores the flight against the truth (SIM_STATE and the mover's places).
"""
from __future__ import annotations

import dataclasses
import json
import math
import os
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
from ecps_person import DetectorChild, Lens, PersonDetector, PersonFollow, PersonThread, feat_sim
from person_scn import scenario as _scenario
from person_scn import score_identity, score_kick
from shm_frames import ShmFrame

from flydrones.motor import FlightCommand

GZ_LENS = {"f_frac": 0.4775, "k": 0.001, "pitch_deg": 12.0}  # model.sdf front_camera
NEAR_ADV, CONE = 1.5, 45.0  # as sim/logic_mc.py: a person this near and this far off the nose or less
BODY_M = 0.45  # centre of a person to the centre of the drone at touch (body radius 0.25-0.30 m, airframe 0.17 m)
# layer settings by name, for --person-cfg {"preset":"<name>"} in a job list (a list line carries no JSON with commas)
PRESETS = {"before_1207": {"side_cut_m": 0.0, "lead_min_m": 0.0, "lead_full_m": 0.0, "lead_max": 9.0}}  # as flown on 12-06


def _wrap(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


class SimClock:
    """Simulated time for the threads beside the control loop. The loop sets it each tick (the flight time, which
    run_g4.py counts on the FC's clock = Gazebo's); between two ticks it runs on with the wall clock at the rate
    measured so far, by less than one tick, so it never steps back."""

    def __init__(self, tick_s: float = 0.05):
        self.t: float | None = None
        self.w = time.monotonic()
        self.rate, self.tick = 1.0, float(tick_s)
        self.first: tuple[float, float] | None = None  # (flight time, wall) of the first tick

    def set(self, t: float) -> None:
        w = time.monotonic()
        if self.t is None:
            self.first = (t, w)
        elif t > self.t and w > self.w:
            self.rate += 0.1 * (min(1.5, (t - self.t) / (w - self.w)) - self.rate)
        self.t, self.w = t, w

    def now(self) -> float:
        if self.t is None:
            return 0.0
        return self.t + min(0.98 * self.tick, (time.monotonic() - self.w) * self.rate)

    def rtf(self) -> float | None:
        """Simulated seconds per wall second since the first tick."""
        if self.first is None or self.w <= self.first[1]:
            return None
        return (self.t - self.first[0]) / (self.w - self.first[1])

    def wait(self, until: float, stop: threading.Event, max_wall_s: float = 20.0) -> None:
        w0 = time.monotonic()
        while self.now() < until and not stop.is_set() and time.monotonic() - w0 < max_wall_s:
            time.sleep(0.002)


class _Paced:
    """A detector that answers no sooner than delay_s of simulated time after the call (the Pi's time per frame)."""

    def __init__(self, det, delay_s: float, clock: SimClock | None = None, stop: threading.Event | None = None):
        self.det, self.delay, self.size = det, float(delay_s), det.size
        self.clock, self.stop = clock, stop or threading.Event()
        self.ms: list[float] = []

    def close(self) -> None:
        if hasattr(self.det, "close"):
            self.det.close()

    def infer(self, sq):
        c0 = time.perf_counter()
        s0 = self.clock.now() if self.clock is not None and self.clock.t is not None else None
        out = self.det.infer(sq)
        used = time.perf_counter() - c0
        self.ms.append(used * 1000)
        if s0 is not None:
            self.clock.wait(s0 + self.delay, self.stop)
        elif used < self.delay:  # before the first tick (the warm-up call)
            time.sleep(self.delay - used)
        return out


class _SimFollow(PersonFollow):
    """PersonFollow on the simulated clock: tel.t (the wall clock in run_g4.py) is replaced by SimClock.now(), the
    clock the frames are stamped with."""

    clock: SimClock | None = None
    kick_yaw: float = 0.0  # GzPerson._kick_step: the brain's command is replaced by an escape turning this way

    def update(self, pilot, cmd, tel, t):
        if self.clock is not None and self.clock.t is not None:
            tel = dataclasses.replace(tel, t=self.clock.now())
        if self.kick_yaw:
            cmd = FlightCommand(throttle=cmd.throttle, yaw=self.kick_yaw, forward=0.0, escape=True, note="kick")
        return super().update(pilot, cmd, tel, t)


class GzPerson:
    def __init__(self, truth_path: str, shm: str, pcfg: dict | None = None, out_dir: str = ".", hz: float = 5.0,
                 delay_s: float = 0.15, gray: bool = False):
        c = dict(pcfg or {})
        self.truth_path, self.out = truth_path, Path(out_dir)
        self.frame = ShmFrame(shm)
        self.gray = gray
        model = os.path.expanduser(str(c.get("model", "~/models/ecps295/nanodet-plus-m_320.onnx")))
        import cv2

        cv2.setNumThreads(int(c.get("threads", 2)))  # the network on every core at once stalls Gazebo's lock step with SITL
        # "process": true runs the network in the child process the companion uses on the Pi (ecps_person.py --serve)
        mk = DetectorChild if c.get("process") else PersonDetector
        self.child = bool(c.get("process"))
        self.clock = SimClock()
        self._stop = threading.Event()
        self._th: threading.Thread | None = None
        self.det = _Paced(mk(model, c.get("kind", "nanodet"), int(c.get("size", 320)), float(c.get("score", 0.35))), delay_s, self.clock, self._stop)
        self.det.infer(np.zeros((self.det.size, self.det.size, 3), np.uint8))  # load and warm up before the flight
        self.det.ms.clear()
        self.hz, self.delay = float(hz), float(delay_s)
        self.src = PersonThread(self._grab, self.det, Lens(**{**GZ_LENS, **(c.get("lens") or {})}), hz=self.hz,
                                **{k: v for k, v in c.items() if k in ("band", "zoom", "min_side", "wide_every", "height_m", "feet_deg")})
        self._stamp = 0.0
        self._bgr = None
        self.started = False
        self.t_start = None
        self.cur: dict = {}
        self.people: list[dict] = []
        self.follow = None
        self.scenario = ""
        self._hist: deque = deque(maxlen=120)  # (simulated time, north, east, yaw deg, {name: (n, e)}, up, pitch deg)
        self._seen_stamp = 0.0
        self.dets: list[dict] = []  # one row per detector frame
        self.saved = 0
        self.mover, self._mover0 = (0, 0), None  # set_pose calls of the mover: sent, failed
        self._preset = dict(PRESETS[c["preset"]]) if c.get("preset") else {}
        self._kick: dict | None = None  # the scenario's "kick", once the mover has told its name
        self._kick_until, self._kick_armed, self._kick_dir, self.kicks = None, True, -1.0, 0

    # ------------------------------------------------------------------ wiring
    def attach(self, pilot, layer: dict | None = None) -> None:
        pilot.person_src = self.src
        pilot.target = _SimFollow({**self._preset, **(layer or {})})
        pilot.target.clock = self.clock
        pilot.target.on_event = pilot._event
        pilot.target.source = self.src
        self._tg = pilot.target
        self._th = threading.Thread(target=self._loop, name="person", daemon=True)
        self._th.start()

    def _loop(self) -> None:
        """PersonThread._run on the simulated clock: one frame every 1 / hz of simulated time."""
        c, src = self.clock, self.src
        while c.t is None and not self._stop.is_set():  # the clock starts with the first tick
            time.sleep(0.01)
        nxt, last = c.now(), -1.0
        src.status = "running"
        while not self._stop.is_set():
            nxt += 1.0 / self.hz
            c.wait(nxt, self._stop, 3600.0)
            nxt = max(nxt, c.now() - 1.0 / self.hz)  # no burst after a stall
            try:
                img, stamp = self._grab()
            except Exception:  # noqa: BLE001
                src.errors += 1
                continue
            if img is None or stamp <= last:
                continue
            last = stamp
            c0 = time.perf_counter()
            try:
                src.step(img, stamp)
                src.status = "running"
            except Exception as e:  # noqa: BLE001 - as PersonThread._run: nobody is seen, the layer goes to LOST / SEARCH
                src.errors += 1
                src.status = f"{type(e).__name__}: {e}"[:60]
                src.obs, src.stamp = [], stamp
                continue
            if len(src.det_ms) < 50000:
                src.det_ms.append((time.perf_counter() - c0) * 1000)

    def _grab(self):
        if self.frame.read() and self.frame.img is not None:
            img = self.frame.img
            if img.ndim == 3:
                img = np.ascontiguousarray(img[..., ::-1])  # the bridge writes RGB, the camera pipeline is BGR
                if self.gray:  # the console recordings' case: no colour signature
                    g = (img[..., 0].astype(np.uint16) * 29 + img[..., 1].astype(np.uint16) * 150 + img[..., 2].astype(np.uint16) * 77) >> 8
                    img = g.astype(np.uint8)
            self._bgr, self._stamp = img, self.clock.now()
        return self._bgr, self._stamp

    def start(self, pilot, t: float) -> None:
        pilot.track_start(t)
        self.started, self.t_start = True, round(t, 2)

    def stop(self) -> None:
        self._stop.set()
        if self._th is not None:
            self._th.join(timeout=3)
        self.src.stop()

    # ------------------------------------------------------------------ per tick
    def _truth(self) -> None:
        try:
            j = json.load(open(self.truth_path))
        except (OSError, ValueError):
            return
        self.people, self.follow, self.scenario = j.get("people", []), j.get("follow"), j.get("scenario", "")
        self.cur["scn_t"] = j.get("ts")
        self.mover = (j.get("sent", 0), j.get("fails", 0))
        if self.started and self._mover0 is None:
            self._mover0 = self.mover

    def step(self, t: float, drone) -> None:
        self.clock.set(t)
        self.cur = {}
        self._truth()
        tru = drone.truth_ned()
        s = drone.m.messages.get("SIM_STATE") if drone.m is not None else None
        if tru is None or s is None:
            return
        n, e, _up = tru
        yaw = math.degrees(s.yaw)
        tmp = self.truth_path + ".drone.tmp"  # the mover's clock and the drone's place (it subscribes to nothing: see GzWorld)
        with open(tmp, "w") as f:
            json.dump({"t": round(t, 3), "go": self.t_start, "n": round(n, 3), "e": round(e, 3)}, f)
        os.replace(tmp, self.truth_path + ".drone")
        near, ahead = None, None
        for p in self.people:
            d = math.hypot(p["n"] - n, p["e"] - e)
            b = _wrap(math.degrees(math.atan2(p["e"] - e, p["n"] - n)) - yaw)
            near = d if near is None else min(near, d)
            if abs(b) < CONE:
                ahead = d if ahead is None else min(ahead, d)
            if p["name"] == self.follow:
                self.cur.update(true_range=round(d, 3), true_bearing=round(b, 2), pf_n=p["n"], pf_e=p["e"], pf_v=p.get("v", 0.0))
            else:
                self.cur.update(po_range=round(d, 3), po_bearing=round(b, 2), po_n=p["n"], po_e=p["e"])
        self.cur.update(p_near=None if near is None else round(near, 3), p_ahead=None if ahead is None else round(ahead, 3), true_yaw=round(yaw, 2),
                        true_pitch=round(math.degrees(s.pitch), 2), true_roll=round(math.degrees(s.roll), 2))
        self._hist.append((t, n, e, yaw, {p["name"]: (p["n"], p["e"]) for p in self.people}, _up, math.degrees(s.pitch)))
        self._kick_step(t)
        obs, stamp = self.src.latest_all()
        if stamp > self._seen_stamp:  # a new detector frame: score it against the truth of its own moment
            self._seen_stamp = stamp
            h = min(self._hist, key=lambda q: abs(q[0] - stamp))
            row = {"t": round(t, 3), "stamp": round(stamp, 3), "age": round(self.clock.now() - stamp, 3), "n_obs": len(obs), "wide": int(self.src.wide),
                   "win": "/".join(str(v) for v in (self.src.window or ())), "up": round(h[5], 3), "pitch": round(h[6], 2), "people": []}
            for name, (pn, pe) in h[4].items():
                d = math.hypot(pn - h[1], pe - h[2])
                b = _wrap(math.degrees(math.atan2(pe - h[2], pn - h[1])) - h[3])
                m = [o for o in obs if abs(_wrap(o.bearing_deg - b)) < 8.0]
                o = max(m, key=lambda q: q.score) if m else None
                row["people"].append({"name": name, "d": round(d, 3), "b": round(b, 2), "hit": o is not None,
                                      "score": None if o is None else round(o.score, 3),
                                      "range": None if o is None or o.range_m is None else round(o.range_m, 3),
                                      "how": None if o is None else o.how, "db": None if o is None else round(_wrap(o.bearing_deg - b), 2),
                                      "top": None if o is None else round(o.top_deg, 2), "bot": None if o is None else round(o.bot_deg, 2),
                                      "ground": None if o is None or o.ground_m is None else round(o.ground_m, 3),
                                      "cut": None if o is None else o.cut + "/" + o.wcut})
            row["stray"] = sum(1 for o in obs if all(abs(_wrap(o.bearing_deg - q["b"])) >= 8.0 for q in row["people"]))
            # every box of the frame: bearing, distance, score, rule, colour overlap with the followed person's signature
            # as the layer holds it before this frame (None: gray frame or nobody followed)
            tm = getattr(getattr(self, "_tg", None), "_tmpl", None)
            row["obs"] = [[round(o.bearing_deg, 2), None if o.range_m is None else round(o.range_m, 3), round(o.score, 3), o.how,
                           None if feat_sim(o.feat, tm) is None else round(feat_sim(o.feat, tm), 3), o.cut + "/" + o.wcut] for o in obs]
            self.dets.append(row)
            if self.saved < 8 and self._bgr is not None and (obs or len(self.dets) % 40 == 1):
                self._save(obs)
            if len(self.dets) in (120, 200, 280) and self._bgr is not None:  # raw frames with their row, for a look afterwards
                import cv2

                cv2.imwrite(str(self.out / f"person_raw_{len(self.dets)}.png"), self._bgr)

    def _kick_step(self, t: float) -> None:
        """Scenario key "kick" {"within", "rearm", "s"}: when the followed person comes within `within` m, the brain's
        command is replaced for `s` seconds by a turn at the full yaw rate marked as an escape (right, then left, in
        turn). The brain's own escapes did this by chance in 4 of 19 approach flights on 12-06; the layer passes an
        escape through, and what it does once the escape is over is the test. Armed again beyond `rearm` m."""
        if self._kick is None:
            if not self.scenario:
                return
            self._kick = _scenario(self.scenario).get("kick") or {}
        k, d, tg = self._kick, self.cur.get("true_range"), getattr(self, "_tg", None)
        if not k or tg is None:
            return
        if self._kick_until is not None and t >= self._kick_until:
            self._kick_until = None
        if d is not None and self.started:
            if self._kick_armed and self._kick_until is None and d < k["within"]:
                self._kick_dir, self._kick_until, self._kick_armed = -self._kick_dir, t + k["s"], False
                self.kicks += 1
            elif not self._kick_armed and d > k["rearm"]:
                self._kick_armed = True
        tg.kick_yaw = self._kick_dir if self._kick_until is not None else 0.0
        self.cur["kick"] = int(tg.kick_yaw)

    def _save(self, obs) -> None:
        import cv2

        img = self._bgr.copy() if self._bgr.ndim == 3 else cv2.cvtColor(self._bgr, cv2.COLOR_GRAY2BGR)
        h, w = img.shape[:2]
        for o in obs:
            x0, y0, x1, y1 = o.box
            cv2.rectangle(img, (int(x0 * w), int(y0 * h)), (int(x1 * w), int(y1 * h)), (255, 0, 255), 2)
            cv2.putText(img, f"{o.score:.2f} {'' if o.range_m is None else f'{o.range_m:.1f}m'} {o.how}", (int(x0 * w), max(12, int(y0 * h) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 255), 1)
        cv2.imwrite(str(self.out / f"person_{self.saved}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        self.saved += 1

    KEYS = ("true_range", "true_bearing", "pf_n", "pf_e", "pf_v", "po_range", "po_bearing", "po_n", "po_e", "p_near", "p_ahead", "true_yaw",
            "true_pitch", "true_roll", "scn_t", "kick")

    def row(self, pilot) -> dict:
        tg = pilot.target
        r = {"trk": tg.state, **{k: self.cur.get(k) for k in self.KEYS}}
        r["est_n"], r["est_e"] = (round(tg.est[0], 3), round(tg.est[1], 3)) if tg.est else (None, None)
        r["goal_n"], r["goal_e"] = (round(tg.goal[0], 3), round(tg.goal[1], 3)) if tg.goal else (None, None)
        r["ps_seen"], r["ps_locked"], r["ps_period"] = tg.seen_n, int(getattr(tg, "_locked", False)), round(getattr(tg, "_period", 0.0), 3)
        return r

    def done(self, pilot, t: float, hold_s: float) -> bool:
        return False  # the flight runs its full time: what happens after FAILED or LOST is part of the test

    # ------------------------------------------------------------------ scoring
    def summary(self, pilot, rows: list[dict], mode: str) -> dict:
        tg = pilot.target
        fl = [r for r in rows if r["phase"] == mode and self.t_start is not None and r["t"] >= self.t_start]
        log = list(tg.log)
        first = lambda key: next((t for t, s in log if s.startswith(key)), None)  # noqa: E731
        out = {"ps_scenario": self.scenario, "ps_follow": self.follow, "ps_hz": self.hz, "ps_delay_s": self.delay, "ps_gray": self.gray, "ps_child": self.child,
               "ps_child_restarts": getattr(self.det.det, "restarts", None), "ps_clock": "sim",
               "ps_rtf": None if self.clock.rtf() is None else round(self.clock.rtf(), 3),
               "ps_log": log, "ps_final_state": tg.state, "ps_t_start": self.t_start, "ps_t_follow": first("target: follow"),
               "ps_locks": tg.locks, "ps_frames": self.src.frames, "ps_frames_hit": self.src.hits, "ps_hinted": self.src.hinted,
               "ps_errors": self.src.errors, "ps_status": self.src.status,
               "ps_det_ms_p50": round(float(np.median(self.det.ms)), 1) if self.det.ms else None,
               "ps_period_s": round(float(getattr(tg, "_period", 0.0)), 3),
               "ps_mover_sent": self.mover[0] - (self._mover0 or (0, 0))[0], "ps_mover_failed": self.mover[1] - (self._mover0 or (0, 0))[1]}
        dt = float(np.median(np.diff([r["t"] for r in fl]))) if len(fl) > 2 else 0.05
        # --- the detector against the truth, frame by frame
        frames = [d for d in self.dets if self.t_start is not None and d["t"] >= self.t_start]
        pp = [(d, p) for d in frames for p in d["people"]]
        inview = [(d, p) for d, p in pp if abs(p["b"]) < 55.0 and p["d"] < 9.0]
        hit = [(d, p) for d, p in inview if p["hit"]]
        rng = [(p["range"] - p["d"], p["d"], p["how"]) for d, p in hit if p["range"] is not None]
        out.update(ps_det_frames=len(frames), ps_inview=len(inview), ps_inview_hit=len(hit),
                   ps_stray_boxes=sum(d["stray"] for d in frames), ps_stray_frames=sum(d["stray"] > 0 for d in frames),
                   ps_age_med_s=round(float(np.median([d["age"] for d in frames])), 3) if frames else None,
                   ps_frame_dt_med_s=round(float(np.median(np.diff([d["stamp"] for d in frames]))), 3) if len(frames) > 2 else None,
                   ps_frame_dt_p95_s=round(float(np.percentile(np.diff([d["stamp"] for d in frames]), 95)), 3) if len(frames) > 2 else None)
        if rng:
            er = np.array([x[0] for x in rng])
            rel = np.array([x[0] / max(x[1], 0.3) for x in rng])
            out.update(ps_range_err_med_m=round(float(np.median(er)), 3), ps_range_abs_med_m=round(float(np.median(np.abs(er))), 3),
                       ps_range_abs_p90_m=round(float(np.percentile(np.abs(er), 90)), 3), ps_range_rel_med=round(float(np.median(np.abs(rel))), 3),
                       ps_bearing_abs_med_deg=round(float(np.median([abs(p["db"]) for d, p in hit])), 2),
                       ps_rules={h: sum(1 for x in rng if x[2] == h) for h in sorted({x[2] for x in rng})})
        # --- the flight
        st = [r["trk"] for r in fl]
        out["ps_state_s"] = {s: round(st.count(s) * dt, 1) for s in sorted(set(st))}
        tf = out["ps_t_follow"]
        after = [r for r in fl if tf is not None and r["t"] >= tf]
        if after:
            out.update(score_identity(fl, tf))
            fo = [r for r in after if r["trk"] == "FOLLOW" and r.get("true_range") is not None]
            if fo:
                out.update(ps_follow_range_med_m=round(float(np.median([r["true_range"] for r in fo])), 3),
                           ps_follow_range_min_m=round(min(r["true_range"] for r in fo), 3),
                           ps_follow_face_med_deg=round(float(np.median([abs(r["true_bearing"]) for r in fo])), 1),
                           ps_follow_face_p90_deg=round(float(np.percentile([abs(r["true_bearing"]) for r in fo], 90)), 1))
        end = [r for r in fl if r.get("true_range") is not None][-int(5.0 / dt):]
        if end:
            out.update(ps_end_range_m=round(float(np.median([r["true_range"] for r in end])), 3),
                       ps_end_face_deg=round(float(np.median([abs(r["true_bearing"]) for r in end])), 1))
        nr = [r for r in fl if r.get("p_near") is not None]
        if nr:
            k = min(range(len(nr)), key=lambda q: nr[q]["p_near"])
            adv = [r for r in nr if r.get("p_ahead") is not None and r["p_ahead"] < NEAR_ADV and r["cmd_forward"] > 0.02]
            out.update(ps_near_min_m=nr[k]["p_near"], ps_near_min_t=nr[k]["t"], ps_near_min_state=nr[k]["trk"],
                       ps_under_1p2_s=round(sum(r["p_near"] < 1.2 for r in nr) * dt, 1), ps_under_0p8_s=round(sum(r["p_near"] < 0.8 for r in nr) * dt, 1),
                       ps_touch=bool(nr[k]["p_near"] < BODY_M), ps_adv_ticks=len(adv), ps_adv_s=round(len(adv) * dt, 2),
                       ps_adv_first=None if not adv else [adv[0]["t"], adv[0]["trk"], adv[0]["p_ahead"], round(adv[0]["cmd_forward"], 2)],
                       ps_back_s=round(sum(r["cmd_forward"] < -0.02 for r in nr if r.get("p_ahead") is not None and r["p_ahead"] < 1.2) * dt, 1))
        if self._kick:
            out.update(ps_kicks=self.kicks, **score_kick(fl, dt))
        with open(self.out / "person_frames.json", "w") as f:
            json.dump(self.dets, f)
        return out
