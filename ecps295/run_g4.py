"""S12-G4: MiniFly sees the Gazebo camera and (optionally) flies ArduPilot SITL in Gazebo.

modes
  probe     open loop: the brain watches but its commands are ignored; a script moves the drone (yaw right/left,
            climb, descend, approach a box). Checks that the decoded command opposes each self-motion and that
            looming neurons fire on approach.
  hover     closed loop, cruise 0: MiniFly holds height/heading from optic flow (+ haltere yaw rate)
  approach  closed loop with a forward cruise toward the boxes: looming should brake / trigger escape

needs gazebo/cam_bridge.py running (gz_g4.sh starts everything)
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import multiprocessing as mp
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import sitl_util as su
from envs import ECPS295_DYN, ECPS295_SAFETY_20FT, TAKEOFF_ALT_M
from gz_camera_drone import GazeboCameraMavlinkDrone
from world_layout import room_from_layout

from flydrones.brain import Brain, load_connectome
from flydrones.config import load_config
from flydrones.motor.command import FlightCommand
from flydrones.runtime import Pilot

ap = argparse.ArgumentParser()
ap.add_argument("--mode", choices=["probe", "hover", "approach", "patrol", "hovertest", "console"], required=True)
ap.add_argument("--url", default="tcp:127.0.0.1:5760")
ap.add_argument("--seconds", type=float, default=40)
ap.add_argument("--cruise", type=float, default=0.5, help="approach: decoder.cruise (x safety max_forward x v_max)")
ap.add_argument("--max-forward", type=float, default=0.6, help="approach: safety.max_forward")
ap.add_argument("--seed", type=int, default=0)
ap.add_argument("--config", default="", help="MiniFly variant YAML (ecps295/minifly/v*.yaml), merged over defaults")
ap.add_argument("--decoder", choices=["upstream", "ecps"], default="upstream", help="ecps = ecps_decoder.EcpsDecoder")
ap.add_argument("--pilot", choices=["upstream", "ecps"], default="upstream", help="ecps = ecps_pilot.EcpsPilot (watchdogs)")
ap.add_argument("--fence-turn", action="store_true", help="EcpsPilot: yaw back toward the centre at the geofence")
ap.add_argument("--retina", choices=["upstream", "ecps"], default="upstream", help="ecps = ecps_retina.EcpsRetina (+blank)")
ap.add_argument("--gif", default="", help="render the brain dashboard to this GIF after the flight")
ap.add_argument("--gif-every", type=int, default=3)
ap.add_argument("--freeze-cam-at", type=float, default=-1, help="fault injection: camera stops updating at t [s]")
ap.add_argument("--record-frames", default="", help="save the colour drone camera as JPEG each tick (pil_replay.py input)")
ap.add_argument("--live", action="store_true", help="start monitor.py (dashboard + Gazebo view) unless it is running")
ap.add_argument("--port", type=int, default=5799, help="tick stream for monitor.py; 0 = off")
ap.add_argument("--layout", default="", help="<world>.layout.json from make_quad.py: draws the obstacles in ROOM")
ap.add_argument("--nav", choices=["gps", "flow"], default="gps", help="flow = 3901-L0X flow + ToF EKF, no GPS (gz_g4.sh NAV=)")
ap.add_argument(
    "--ext-height",
    action="store_true",
    help="companion supplies the FC height (VISION_POSITION_ESTIMATE z; needs sitl/variants/G_extnav_height.parm)",
)
ap.add_argument("--ext-drop-at", type=float, default=-1, help="fault: stop the companion height at t [s] (flight time)")
ap.add_argument("--ext-drop-for", type=float, default=0, help="fault: resume the companion height after this [s]; 0 = never")
ap.add_argument("--mute-at", type=float, default=-1, help="fault: companion hangs at t [s]: nothing is sent any more")
ap.add_argument(
    "--set",
    action="append",
    default=[],
    metavar="KEY.PATH=VALUE",
    help="config override after --config (ablations), e.g. --set vision.ecps_blank.gain=0; VALUE is parsed as YAML",
)
ap.add_argument("--shm", default="/dev/shm/ecps295_cam", help="camera shm written by cam_bridge.py (per instance)")
ap.add_argument("--home", default="33.6430,-117.8420,20", help="SITL --home (Gazebo origin) for SIM_STATE truth")
ap.add_argument("--out", default="g4")
ap.add_argument("--track", default="", help="2026-10-18 target tracking: <world>_mk.marker.json (trk_gz.py)")
ap.add_argument("--track-at", type=float, default=6.0, help="flight time [s] of pilot.track_start()")
ap.add_argument("--track-hold", type=float, default=10.0, help="end the run this long after target: arrived")
ap.add_argument("--rtl-at", type=float, default=-1.0, help="2026-10-22: pilot.rtl_start() at this flight time [s] (-1 = off)")
ap.add_argument("--landmark", default="", help="2026-10-22 landmark position fix: JSON config merged over {enabled: true}"
                " ('{}' = defaults); detections from --track's GzMarker")
ap.add_argument("--shm-rgb", default="/dev/shm/ecps295_cam_rgb", help="colour drone camera (cam_bridge rgb stream)")
ap.add_argument("--net", choices=["off", "observe", "act"], default="off",
                help="2026-12-04 cage-net detector (ecps_net.py) on the brain's camera frame, --pilot ecps only:"
                " observe = report and log, act = the pilot's net layer stops and turns back")
ap.add_argument("--net-set", action="append", default=[], metavar="KEY=VALUE", help="ecps_net setting (YAML value), e.g. trigger_m=0.6")
ap.add_argument("--net-shadow", default="", help="other analysis widths run alongside on the colour camera and only logged, e.g."
                " 320,640. Each reports cells of the same size in pixels as the main detector, i.e. trigger_m x width / 192:"
                " from how far that width resolves the mesh")
ap.add_argument("--tof-no-net", action="store_true",
                help="the emulated ToF (ranges, 3D map, shield) does not see the net walls, as on the real drone (2026-12-03: no"
                " valid zone at any distance from the net); the clearance metric still counts them")
ap.add_argument("--person", default="", help="2026-12-06 person follow: the truth file gazebo/person_mover.py writes (person_gz.py);"
                " starts at --track-at like --track")
ap.add_argument("--person-hz", type=float, default=5.0, help="detector frames per second (the Pi: about 5 at a 320 input)")
ap.add_argument("--person-delay", type=float, default=0.15, help="seconds the detector takes per frame")
ap.add_argument("--person-gray", action="store_true", help="feed the detector gray frames (no colour signature)")
ap.add_argument("--person-cfg", default="{}", help="JSON merged over the person config: model, size, score, lens {...}, layer {...}")
a = ap.parse_args()

cfg = load_config(a.config or None, {"safety": dict(ECPS295_SAFETY_20FT), "brain": {"seed": a.seed}})
for item in a.set:  # ablation overrides, applied last
    import yaml

    path, _, value = item.partition("=")
    node = cfg
    *parents, leaf = path.split(".")
    for k in parents:
        node = node.setdefault(k, {})
    node[leaf] = yaml.safe_load(value)
_src = str(cfg["brain"]["source"])
if a.config and _src.endswith(".npz") and not Path(_src).is_absolute():  # brain file next to the variant YAML
    cfg["brain"]["source"] = str(Path(a.config).resolve().parent / _src)
if a.mode in ("approach", "patrol"):
    cfg["decoder"]["cruise"] = a.cruise
    cfg["safety"]["max_forward"] = a.max_forward
ARM = os.environ.get("ECPS_ARM", "intact")  # rl.arms control arm (as the server copy)
from rl import arms as _arms  # noqa: E402

brain = Brain(_arms.connectome_for(load_connectome(cfg["brain"]["source"]), ARM), cfg)
dyn = {k: ECPS295_DYN[k] for k in ("v_max", "vz_max", "yaw_rate_max_dps")}
dyn.update(cfg.get("ecps_drone", {}) or {})  # e.g. a faster yaw limit for saccades
drone = GazeboCameraMavlinkDrone(
    a.url,
    passive=(a.mode in ("probe", "hovertest")),
    takeoff_alt=TAKEOFF_ALT_M,
    nav=a.nav,
    shm=a.shm,
    ext_height=a.ext_height,
    origin=tuple(float(v) for v in a.home.split(",")[:3]),
    **dyn,
)
if a.pilot == "ecps":
    from ecps_pilot import EcpsPilot

    pilot = EcpsPilot(brain, drone, cfg, fence_turn=a.fence_turn, **(cfg.get("ecps_pilot", {}) or {}))
else:
    pilot = Pilot(brain, drone, cfg)
if a.retina == "ecps":
    from ecps_retina import EcpsRetina

    pilot.retina = EcpsRetina.from_config(cfg)
if a.decoder == "ecps":
    from ecps_decoder import EcpsDecoder

    pilot.decoder = EcpsDecoder(cfg)
_arms.install(ARM, brain, pilot, drone, cfg, a.seed)
if getattr(drone, "drift_mps", 0.0) > 0:  # N4 drift stress: paired runs (same brain seed) drift the same way
    import random as _random

    drone.drift_dir = _random.Random(77_000 + a.seed).uniform(0.0, 2 * math.pi)
HZ = cfg["control"]["hz"]
TRK = None  # 2026-10-18 target tracking (trk_gz.py): marker detection on the colour camera, truth scoring
if a.track:
    from trk_gz import GzMarker

    TRK = GzMarker(a.track, a.shm_rgb, cfg.get("marker", {}), out_dir=str(Path(a.out).resolve().parent))
    pilot.target.source = TRK
if a.person:  # 2026-12-06: PersonFollow in the target slot, the real detector on the Gazebo camera
    from person_gz import GzPerson

    assert not a.track and a.pilot == "ecps", "--person needs --pilot ecps and no --track"
    _pc = {**(cfg.get("person") or {}), **json.loads(a.person_cfg)}
    TRK = GzPerson(a.person, a.shm_rgb, _pc, out_dir=str(Path(a.out).resolve().parent), hz=a.person_hz, delay_s=a.person_delay,
                   gray=a.person_gray)
    TRK.attach(pilot, _pc.get("layer"))
if a.landmark:
    from ecps_landmark import LandmarkFix

    assert TRK is not None, "--landmark needs --track <marker.json> for the detections"
    pilot.landmark = LandmarkFix({"enabled": True, **json.loads(a.landmark)})
    pilot.landmark.source = TRK
RTL_DONE = [False]

if a.layout:
    drone.room = room_from_layout(a.layout)  # read by the dashboard ROOM panel
METRIC_ROOM = getattr(drone, "room", None)  # clearance / contact metric: every layout box, the net walls included
if a.tof_no_net and METRIC_ROOM is not None:
    import copy as _copy

    from mavlink_twin import _box_name

    drone.room = _copy.copy(METRIC_ROOM)  # what the emulated ToF sees: no net walls
    drone.room.boxes = [b for b in METRIC_ROOM.boxes if not _box_name(b).startswith("net_")]

NET = None  # 2026-12-04 cage-net detector on the brain's frame; stepped from tick(), not on a thread: runs repeat exactly
NET_SHADOW: dict = {}  # analysis width -> detector thread on the colour camera, logged only
NET_EVERY = 1
if a.net != "off":
    import yaml
    from ecps_net import NetGuard, NetThread

    assert a.pilot == "ecps", "--net needs --pilot ecps"
    _ncfg = {"enabled": True, "act": a.net == "act"}
    for item in a.net_set:
        _k, _, _v = item.partition("=")
        _ncfg[_k] = yaml.safe_load(_v)
    pilot.net = NetGuard(_ncfg)
    NET = NetThread(lambda: (None, 0.0), _ncfg)
    NET_EVERY = max(1, round(HZ / NET.hz))

    class _NetNow:
        """NetThread stamps its frames with flight time (simulated seconds, so the report's hold time is simulated time);
        the pilot layer checks freshness on the wall clock. The detector is stepped every NET_EVERY ticks: always fresh."""

        watch = NET.watch

        def latest(self):
            return NET.near, NET.obs, time.monotonic()

    pilot.net.source = _NetNow()
    if a.net_shadow:
        from shm_frames import ShmFrame

        _rgb = ShmFrame(a.shm_rgb)

        def _gray_full():
            _rgb.read()
            if _rgb.img is None:
                return None, 0.0
            return (_rgb.img @ np.array([0.299, 0.587, 0.114])).astype(np.uint8), _rgb.last_new

        for _w in a.net_shadow.split(","):
            NET_SHADOW[int(_w)] = NetThread(_gray_full, {**_ncfg, "width": int(_w), "cpus": "",
                                                         "trigger_m": NET.detector.trigger_m * int(_w) / 192}).start()


def _net_truth(north: float, east: float, yaw: float) -> tuple[float | None, float | None]:
    """Truth for the net columns: distance from the body centre to the nearest net wall, and to a net wall along the
    heading (None beyond 6 m), m."""
    gap, ahead = None, None
    dn, de = math.cos(yaw), math.sin(yaw)
    for b in METRIC_ROOM.boxes if METRIC_ROOM else []:
        if not _net_name(b).startswith("net_"):
            continue
        g = math.hypot(max(b.lo[0] - north, 0.0, north - b.hi[0]), max(b.lo[1] - east, 0.0, east - b.hi[1]))
        gap = g if gap is None else min(gap, g)
        t0, t1 = 0.0, 6.0
        for p_, d_, lo, hi in ((north, dn, b.lo[0], b.hi[0]), (east, de, b.lo[1], b.hi[1])):
            if abs(d_) < 1e-9:
                if not lo <= p_ <= hi:
                    t0 = math.inf
                    break
            else:
                u, v = (lo - p_) / d_, (hi - p_) / d_
                t0, t1 = max(t0, min(u, v)), min(t1, max(u, v))
        if t0 <= t1:
            ahead = t0 if ahead is None else min(ahead, t0)
    return gap, ahead


def _net_name(b) -> str:
    v = getattr(b, "name", None)
    return v if isinstance(v, str) else ""


def _net_row(north: float, east: float, note: str) -> dict:
    if NET is None:
        return {}
    s_ = drone.m.messages.get("SIM_STATE") if drone.m is not None else None
    gap, ahead = _net_truth(north, east, s_.yaw if s_ is not None else 0.0)
    o = NET.obs
    row = {
        "net": pilot.net.state(),
        "net_cells": round(o.cells, 1) if o is not None else None,
        "net_all": round(o.all_cells, 1) if o is not None else None,
        "net_d": round(o.dist_m, 2) if o is not None and o.dist_m is not None else None,
        "net_gap": None if gap is None else round(gap, 3),
        "net_ahead": None if ahead is None else round(ahead, 3),
        "note": note,
    }
    for w, th in NET_SHADOW.items():
        so = th.obs
        row[f"net{w}_cells"] = round(so.cells, 1) if so is not None else None
        row[f"net{w}_d"] = round(so.dist_m, 2) if so is not None and so.dist_m is not None else None
        row[f"net{w}_hit"] = int(so.hit) if so is not None else None
    return row

PIL = os.environ.get("ECPS_PIL")  # 2026-10-16 processor-in-the-loop: the brain runs on the Orange Pi (pil_rog.py)
pil = None
if PIL:
    from pil_rog import PilRog

    _sh = getattr(getattr(pilot, "struct", None), "shield", None)
    pil = PilRog(PIL, drone, a.shm, list(getattr(_sh, "map_sensors", None) or []), jpeg=os.environ.get("ECPS_PIL_RAW") != "1",
                 chase=os.environ.get("ECPS_PIL_CHASE", "") if a.mode == "console" else "")
    pil.session = a.mode == "console"  # several flights: go 1 -> 0 is a landing, not the end (the Pi companion stays up)
if a.mode == "console" and pil is None:
    raise SystemExit("--mode console needs ECPS_PIL (the companion + ground console run on the Pi)")

HT = None  # 2026-10-18 hover-precision test (hover_test.py): scripted setpoints, ECPS_HOLD=vel|pos
if a.mode == "hovertest":
    from hover_test import PLAN as HT_PLAN, HoverTest

    HT = HoverTest(drone, os.environ.get("ECPS_HOLD", "vel"))

PROP_TIP_R = 0.13  # body centre to prop tip: 0.08 m arm diagonal + 0.0508 m prop radius


def clearance(north: float, east: float, alt: float) -> float:
    """Horizontal gap between the prop disc and the nearest obstacle that reaches the drone's height (NED room)."""
    room = METRIC_ROOM
    best = float("inf")
    for b in room.boxes if room else []:
        if b.hi[2] < alt - 0.03:  # drone is above it
            continue
        dx = max(b.lo[0] - north, 0.0, north - b.hi[0])
        dy = max(b.lo[1] - east, 0.0, east - b.hi[1])
        best = min(best, (dx * dx + dy * dy) ** 0.5 - PROP_TIP_R)
    return best


TOF_TAN, TOF_DZ = math.tan(math.radians(13.5)), 0.015  # 27 deg cone, sensor below the body origin


def box_under(north: float, east: float, alt: float, min_step: float = 0.12) -> bool:
    """A box under the ToF cone whose top is >= min_step below the sensor (what corrupts the flow EKF height)."""
    room = getattr(drone, "room", None)
    h = alt - TOF_DZ
    for b in room.boxes if room else []:
        if (
            b.hi[2] < h - min_step
            and math.hypot(max(b.lo[0] - north, 0.0, north - b.hi[0]), max(b.lo[1] - east, 0.0, east - b.hi[1]))
            <= max(0.0, h) * TOF_TAN
        ):
            return True
    return False


def _publish(q, port: int, hello: dict) -> None:
    """Forked child: serves ticks to monitor.py clients; ticks are dropped while no monitor is connected."""
    import threading
    from multiprocessing.connection import Listener

    try:
        lis = Listener(("127.0.0.1", port), authkey=b"ecps295")
    except OSError as e:
        print(f"tick stream disabled ({e})", flush=True)
        while q.get() is not None:
            pass
        return
    clients, lock = [], threading.Lock()

    def accept():
        while True:
            try:
                c = lis.accept()
                c.send(("hello", hello))
            except OSError:
                return
            with lock:
                clients.append(c)

    threading.Thread(target=accept, daemon=True).start()
    while (item := q.get()) is not None:
        with lock:
            for c in list(clients):
                try:
                    c.send(item)
                except OSError:
                    clients.remove(c)
    with lock:
        for c in clients:
            c.close()
    lis.close()


class TickPublisher:
    def __init__(self, port: int, hello: dict):
        ctx = mp.get_context("fork")
        self.q = ctx.Queue()
        self.proc = ctx.Process(target=_publish, args=(self.q, port, hello), daemon=True)
        self.proc.start()

    def put(self, info) -> None:
        self.q.put(("tick", info))

    def close(self, summary: dict) -> None:
        self.q.put(("end", summary))
        self.q.put(None)
        self.proc.join(timeout=5)


# fork before any pymavlink / brain threads exist
pub = (
    TickPublisher(a.port, {"cfg": cfg, "title": f"MiniFly in Gazebo ({a.mode})", "layout": a.layout, "mode": a.mode})
    if a.port
    else None
)
if a.live and subprocess.run(["pgrep", "-f", "ecps295/monito[r].py"], capture_output=True).returncode != 0:
    here = Path(__file__).resolve().parent
    subprocess.Popen(
        [sys.executable, str(here / "monitor.py"), "--port", str(a.port)],
        start_new_session=True,
        stdout=subprocess.DEVNULL,
        stderr=open("monitor.log", "w"),
    )
DT = 1.0 / HZ

rows: list[dict] = []
tick_dt_ms: list[float] = []
infos: list = []
pos = {"x": 0.0, "y": 0.0}  # EKF estimate (what the pilot and fence see)


rec = None
if a.record_frames:
    import cv2
    from shm_frames import ShmFrame

    Path(a.record_frames).mkdir(parents=True, exist_ok=True)
    rec = ShmFrame(a.shm_rgb)  # this instance's colour stream (was the single-instance path: nothing recorded with INST=n)


def tick(t: float, dt: float, phase: str):
    if 0 <= a.ext_drop_at <= t:
        resumed = a.ext_drop_for > 0 and t >= a.ext_drop_at + a.ext_drop_for
        if drone.ext_paused == resumed:
            drone.ext_paused = not resumed
            print(f"fault injection: companion height {'stopped' if drone.ext_paused else 'resumed'} at t={t:.1f} s", flush=True)
    if 0 <= a.mute_at <= t and not drone.mute:
        drone.mute = True
        print(f"fault injection: companion hung at t={t:.1f} s", flush=True)
    if 0 <= a.freeze_cam_at <= t and not drone.frozen:
        drone.frozen = True
        print(f"fault injection: camera frozen at t={t:.1f} s", flush=True)
    if TRK is not None:
        if not TRK.started and t >= a.track_at:
            if hasattr(TRK, "start"):  # person_gz: also tells the mover that the scenario's clock runs
                TRK.start(pilot, t)
            else:
                pilot.track_start(t)
                TRK.started, TRK.t_start = True, round(t, 2)
        TRK.step(t, drone)
    if a.rtl_at >= 0 and not RTL_DONE[0] and t >= a.rtl_at:
        RTL_DONE[0] = pilot.rtl_start(f"test at {a.rtl_at:.0f} s", t)
    if HT is not None:
        HT.step()
    if NET is not None and len(rows) % NET_EVERY == 0 and drone.cam.img is not None:
        NET.step(drone.cam.img, t)  # the frame the brain saw on the previous tick (50 ms old, as a detector thread's would be)
    c0 = time.perf_counter()
    info = pilot.tick(t, dt) if pil is None else pil.info(drone.telemetry())
    compute_ms = (time.perf_counter() - c0) * 1000
    if rec is not None:
        rec.read()
        if rec.img is not None:  # ELP streams MJPEG: store as JPEG so the replay also pays the decode
            cv2.imwrite(f"{a.record_frames}/{len(rows):05d}.jpg", rec.img[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 85])
    tel = info.tel
    lp = drone.m.messages.get("LOCAL_POSITION_NED")
    if lp is not None:
        pos["x"], pos["y"] = lp.x, lp.y
    # metrics use simulator truth: under optical flow the EKF position drifts away from where the drone really is
    tru = drone.truth_ned()
    tn, te, ta = tru if tru is not None else (pos["x"], pos["y"], tel.alt_m or 0.0)
    rows.append(
        {
            "t": round(t, 3),
            "phase": phase,
            **({"wall": round(time.time(), 3)} if a.mode == "console" else {}),  # console sessions: align with the client's log
            "alt": round(ta, 3),
            "north": round(tn, 3),
            "east": round(te, 3),
            "ekf_alt": tel.alt_m,
            "ekf_north": pos["x"],
            "ekf_east": pos["y"],
            "ekf_err_xy": round(math.hypot(pos["x"] - tn, pos["y"] - te), 3),
            "rng": drone.rangefinder_m(),
            "baro": drone.baro_m(),
            "ext_h": None if drone.ext_h_m is None else round(drone.ext_h_m, 3),
            "ext_src": drone.ext_src,
            "mute": int(drone.mute),
            "ventral": round(getattr(pilot.retina, "ventral", None).level, 2) if hasattr(pilot.retina, "ventral") else 0.0,
            "box_under": int(box_under(tn, te, ta)),
            "hold": int(getattr(drone, "hold_anchor", None) is not None),
            "tof": round(max(getattr(pilot.retina, "last_tof", {"L": 0.0}).values()), 2),  # S5 retina input
            "h_est": None if getattr(pilot, "last_height_est", None) is None else round(pilot.last_height_est, 3),
            "fc_mode": getattr(drone.m.messages.get("HEARTBEAT"), "custom_mode", -1),
            "yaw_rate_dps": tel.yaw_rate_dps,
            "raw_throttle": info.raw.throttle,
            "raw_yaw": info.raw.yaw,
            "raw_forward": info.raw.forward,
            "cmd_throttle": info.cmd.throttle,
            "cmd_yaw": info.cmd.yaw,
            "cmd_forward": info.cmd.forward,
            "cmd_lateral": getattr(info.cmd, "lateral", 0.0),
            **_shield_dbg(pilot),
            "escape": int(info.cmd.escape),
            "wp_idx": getattr(pilot, "wp_idx", -1) if getattr(pilot, "wp_on", False) else -1,
            "frame_age_ms": round(drone.frame_age_s() * 1000, 1),
            "brain_rtf": info.rtf,
            "clearance": round(clearance(tn, te, ta), 3),
            "frozen": int(drone.frozen),
            "compute_ms": round(compute_ms, 2),  # whole Pilot.tick: frame, retina, brain, decoder, safety, send
            "brain_ms": round(dt * 1000 / info.rtf, 2) if info.rtf > 0 else float("nan"),
            **{k: round(v, 2) for k, v in info.rates.items() if k.startswith(("DN", "MDN"))},
            **(pil.row() if pil is not None else {}),
            **(TRK.row(pilot) if TRK is not None else {}),
            "rtl": getattr(pilot, "rtl_state", ""),
            "lm_dn": round(pilot.landmark.offset[0], 3) if a.landmark else None,
            "lm_de": round(pilot.landmark.offset[1], 3) if a.landmark else None,
            **_net_row(tn, te, info.cmd.note),
        }
    )
    if a.gif:
        infos.append(info)
    if pub:
        pub.put(info)
    return info


clock = {"t": 0.0}  # flight time across phases


def _shield_dbg(pilot) -> dict:
    """2026-10-15 debug columns: what the range shield saw this tick (nearest constraint reading / body bearing, number of
    constraints the requested command violated); empty without a shield."""
    sh = getattr(getattr(pilot, "struct", None), "shield", None)
    if sh is None:
        return {}
    d, b, n = getattr(sh, "dbg", (None, None, 0))
    return {"sh_near": d, "sh_brg": b, "sh_bind": n}


SIMCLOCK = os.environ.get("ECPS_SIMCLOCK") == "1"  # 2026-10-15: pace the brain by simulated time (see _run_phase_sim)
pace = {"sim_s": 0.0, "wall_s": 0.0}


def _sim_now() -> float | None:
    """Simulated time (s) from the FC's time_boot_ms (SITL runs in lockstep with Gazebo). Reading telemetry refreshes the
    cached MAVLink messages; the pilot reads the same cache, so nothing is lost."""
    drone.telemetry()
    ts = [getattr(drone.m.messages.get(k), "time_boot_ms", None) for k in ("ATTITUDE", "LOCAL_POSITION_NED")] if drone.m is not None else []
    ts = [x for x in ts if x is not None]
    return max(ts) / 1000.0 if ts else None


def _run_phase_sim(phase: str, secs: float, s0: float) -> bool:
    """Tick every DT of simulated time for secs of simulated time; dt passed to the brain is simulated time."""
    last, last_wall, w0 = s0, time.monotonic(), time.monotonic()
    # flydrones SafetyGovernor times max_flight_s on tel.t = wall clock: at RTF ~0.8 it landed the drone after ~90 s simulated
    pilot.safety.max_flight = max(pilot.safety.max_flight, 3 * secs + 60)
    while True:
        now = _sim_now()
        if time.monotonic() - w0 > 3 * secs + 60:
            print(f"simclock: wall-clock guard hit in {phase} (sim {0 if now is None else now - s0:.1f} of {secs} s)", flush=True)
            return True
        if now is None or now - last < DT - 1e-6:
            if now is not None and now - s0 >= secs:
                break
            time.sleep(0.002)
            continue
        if now - s0 >= secs:
            break
        dt = min(0.25, now - last)
        w = time.monotonic()
        tick_dt_ms.append((w - last_wall) * 1000)
        last, last_wall = now, w
        tick(clock["t"], dt, phase)
        clock["t"] += dt
        if pilot.safety.land_requested:
            pace["sim_s"] += now - s0; pace["wall_s"] += time.monotonic() - w0
            return False
        if _wp_finished():
            break
    pace["sim_s"] += last - s0; pace["wall_s"] += time.monotonic() - w0
    return True


def _wp_finished(hold_s: float = 3.0) -> bool:
    """2026-10-17 waypoint flight: end the run hold_s after the last point (the drone hovers meanwhile)."""
    if getattr(pilot, "rtl_state", "OFF") != "OFF":  # returning home: the run ends with its LAND request
        return False
    if TRK is not None:  # tracking flies through the waypoint layer: its wp_done_t is not the end of the run
        return TRK.done(pilot, clock["t"], a.track_hold)
    done = getattr(pilot, "wp_done_t", None)
    return done is not None and clock["t"] - done > hold_s


def run_phase(phase: str, secs: float, vx=0.0, vz_up=0.0, yaw_dps=0.0):
    """Tick the brain at HZ for secs; in probe mode also drive the vehicle with a scripted body velocity."""
    if SIMCLOCK and a.mode != "probe":
        s0 = _sim_now()
        if s0 is not None:
            return _run_phase_sim(phase, secs, s0)
    t_end = time.monotonic() + secs
    last = time.monotonic()
    while time.monotonic() < t_end:
        now = time.monotonic()
        dt = min(0.25, max(1e-3, now - last))
        tick_dt_ms.append((now - last) * 1000)
        last = now
        if a.mode == "probe":
            su.send_vel(drone.m, vx, 0, -vz_up, math.radians(yaw_dps))
        tick(clock["t"], dt, phase)
        clock["t"] += dt
        if pilot.safety.land_requested:
            return False
        if _wp_finished():
            break
        sl = DT - (time.monotonic() - now)
        if sl > 0:
            time.sleep(sl)
    return True


def _wait_estop_reset(t_end: float) -> bool:
    """A kill or E-stop latches the console; the sim pilot only takes off again once the operator reset it (the Pi
    status carries the latch), else the scripted re-arm made the reset fail ('FC still armed', 10-21 test)."""
    said = False
    while time.monotonic() < t_end:
        if int((pil.status or {}).get("es", 0)) == 0:
            return True
        if not said:
            print("console: E-stop latched, waiting for the reset on the console", flush=True)
            said = True
        drone.telemetry()
        time.sleep(0.2)
    return False


def _upright() -> None:
    """After a kill in the air the airframe lies on its side ('Arm: Leaning'): the sim pilot sets it back upright
    where it lies (Gazebo set_pose, same x / y / yaw), as a pilot would pick it up."""
    import subprocess

    att = drone.m.messages.get("ATTITUDE")
    if att is None or max(abs(att.roll), abs(att.pitch)) < math.radians(12):
        return
    model, world = os.environ.get("ECPS_GZ_MODEL", "ecps295_quad_monitor"), Path(a.layout).name.replace(".layout.json", "")
    out = subprocess.run(["gz", "model", "-m", model, "-p"], capture_output=True, text=True, timeout=10).stdout
    rows = [r.strip().strip("[]").split() for r in out.splitlines() if r.strip().startswith("[") and len(r.split()) == 3]
    if len(rows) < 2:
        print(f"console: upright: no pose for {model}", flush=True)
        return
    x, y = float(rows[0][0]), float(rows[0][1])
    yaw = float(rows[1][2])
    req = (f'name: "{model}" position {{x: {x} y: {y} z: 0.06}} '
           f"orientation {{x: 0 y: 0 z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}")
    r = subprocess.run(["gz", "service", "-s", f"/world/{world}/set_pose", "--reqtype", "gz.msgs.Pose", "--reptype",
                        "gz.msgs.Boolean", "--timeout", "3000", "--req", req], capture_output=True, text=True, timeout=10)
    print(f"console: airframe set upright at {x:+.2f}, {y:+.2f} (tilt was {math.degrees(max(abs(att.roll), abs(att.pitch))):.0f} deg): "
          f"{r.stdout.strip() or r.stderr.strip()}", flush=True)
    t1 = time.monotonic()
    while time.monotonic() - t1 < 4:  # let the attitude estimate settle before arming
        drone.telemetry()
        time.sleep(0.1)


def console_session(secs: float) -> None:
    """2026-10-21 Gazebo ground-console session: this script plays the RC pilot. After each take-off it hands over
    (pil.go = 1, as the pilot's switch to GUIDED); the operator flies with the console app through the Pi companion.
    Once the FC is disarmed (the operator landed, or E-stop) it takes off again RETAKEOFF_S later, until secs of wall
    clock have passed."""
    t_end, flights = time.monotonic() + secs, 1
    pil.go = 1
    print(f"console: flight {flights} handed over to the companion", flush=True)
    try:
        _console_flights(t_end, flights)
    except KeyboardInterrupt:  # gzc.sh stop / the verification runner: land and still write run.csv / run.json
        print("console: session stopped (SIGINT)", flush=True)


def _console_flights(t_end: float, flights: int) -> None:
    while time.monotonic() < t_end:
        run_phase("console", 1.0)
        if drone.m.motors_armed():
            continue
        pil.go = 0
        print(f"console: flight {flights} ended (disarmed), take-off again in {RETAKEOFF_S:.0f} s", flush=True)
        t1 = time.monotonic()
        while time.monotonic() - t1 < RETAKEOFF_S:
            drone.telemetry()
            time.sleep(0.1)
        if not _wait_estop_reset(t_end) or time.monotonic() >= t_end:
            break
        _upright()
        try:
            drone.takeoff()
        except Exception as e:  # noqa: BLE001 - keep the session alive, try again after the pause
            print(f"console: take-off failed ({e}), retrying", flush=True)
            continue
        flights += 1
        pil.go = 1
        print(f"console: flight {flights} handed over to the companion", flush=True)
    print(f"console: session over after {flights} flight(s)", flush=True)


RETAKEOFF_S = float(os.environ.get("ECPS_CONSOLE_RETAKEOFF_S", "10"))
drone.connect()
print("warming up the brain on the ground...", flush=True)
pilot.warmup(pilot.decoder.settle_s + 0.1, DT)
if pil is not None:
    pil.start()
drone.takeoff()
print(f"airborne at {drone.telemetry().alt_m:.2f} m, frames so far {drone.frames_new}", flush=True)
try:
    if a.mode == "probe":
        plan = [
            ("hover", 5),
            ("yaw_right", 4, 0, 0, 30),
            ("hover", 3),
            ("yaw_left", 4, 0, 0, -30),
            ("hover", 3),
            ("climb", 2.0, 0, 0.2),
            ("hover", 3),
            ("descend", 2.0, 0, -0.2),
            ("hover", 3),
            ("approach", 3.0, 0.3),
            ("hover", 2),
            ("back", 3.0, -0.3),
            ("hover", 2),
        ]
        for p in plan:
            print("phase", p[0], flush=True)
            if not run_phase(p[0], p[1], *p[2:]):
                break
    elif HT is not None:
        for name, secs, kind, arg in HT_PLAN:
            print("phase", name, flush=True)
            HT.begin(name, kind, arg)
            if not run_phase(name, secs):
                break
    elif a.mode == "console":
        console_session(a.seconds)
    else:
        if pil is not None:
            pil.go = 1
        run_phase(a.mode, a.seconds)
finally:
    if pil is not None:
        pil.stop()  # go = 0: the Pi releases control before we land
    drone.mute = False  # the run is over: land normally
    drone.send(FlightCommand.hover("stop"))
    drone.passive = False
    drone.land()
    LANDED = None
    t0 = time.time()
    while time.time() - t0 < 20 and drone.m.motors_armed():
        drone.m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
    LANDED = drone.truth_ned()  # 2026-10-22 return-home scoring: where the drone touched down (SIM_STATE)

with open(f"{a.out}.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
    w.writeheader()
    w.writerows(rows)

alts = [r["alt"] for r in rows if r["alt"] is not None]


def flight_metrics() -> dict:
    """Obstacle clearances from the layout (prop tip to surface, m); negative = contact."""
    cl = [r["clearance"] for r in rows]
    if not cl or cl[0] == float("inf"):
        return {}
    cruise_cmd = min(cfg["decoder"]["cruise"], cfg["safety"]["max_forward"])

    def first(cond):
        r = next((r for r in rows if cond(r)), None)
        return None if r is None else round(r["clearance"], 3)

    return {
        "min_clearance_m": round(min(cl), 3),
        "contact": min(cl) < 0,
        "brake_onset_clearance_m": first(lambda r: r["clearance"] < 1.2 and r["cmd_forward"] < 0.5 * cruise_cmd)
        if cruise_cmd > 0
        else None,
        "escape_onset_clearance_m": first(lambda r: r["escape"]),
        "final_clearance_m": round(cl[-1], 3),
        **patrol_metrics(cl),
    }


def patrol_metrics(cl: list) -> dict:
    """Collision episodes, near misses, path and coverage (0.5 m cells inside the geofence)."""
    episodes = sum(1 for p, q in zip(cl, cl[1:]) if p >= 0 > q) + (1 if cl[0] < 0 else 0)
    near = sum(1 for p, q in zip(cl, cl[1:]) if p >= 0.1 > q)
    pts = [(r["north"], r["east"]) for r in rows]
    path = sum(math.hypot(b[0] - a_[0], b[1] - a_[1]) for a_, b in zip(pts, pts[1:]))
    fence, cell = cfg["safety"]["geofence_radius_m"], 0.5
    k = int(math.ceil(fence / cell))
    allowed = {(i, j) for i in range(-k, k) for j in range(-k, k) if math.hypot((i + 0.5) * cell, (j + 0.5) * cell) <= fence}
    visited = {(math.floor(n / cell), math.floor(e / cell)) for n, e in pts} & allowed
    return {
        "contact_episodes": episodes,
        "near_miss_episodes": near,
        "path_m": round(path, 1),
        "coverage": round(len(visited) / max(1, len(allowed)), 3),
        "fence_turn_s": round(getattr(pilot, "fence_turn_ticks", 0) / HZ, 1),
    }


summary = {
    "mode": a.mode,
    "world": (Path(a.layout).name.removesuffix(".layout.json") if a.layout else ""),
    "ticks": len(rows),
    "frames_new": drone.frames_new,
    "frames_repeated": drone.frames_repeated,
    "frame_age_ms_p95": float(np.percentile([r["frame_age_ms"] for r in rows], 95)),
    "brain_rtf_min": float(min(r["brain_rtf"] for r in rows if r["brain_rtf"] == r["brain_rtf"])),
    "alt_min": min(alts),
    "alt_max": max(alts),
    "north_max": max(r["north"] for r in rows),
    "escapes": sum(1 for p, q in zip(rows, rows[1:]) if q["escape"] and not p["escape"]),
    "nav": a.nav,
    # EKF vs truth (flow: integrated drift); radius_true_max vs geofence shows how far the drifting fence lets it go
    "ekf_err_xy_max_m": round(max(r["ekf_err_xy"] for r in rows), 3),
    "ekf_err_xy_final_m": rows[-1]["ekf_err_xy"],
    "ekf_err_alt_max_m": round(max(abs((r["ekf_alt"] or 0.0) - r["alt"]) for r in rows), 3),
    "radius_true_max_m": round(max(math.hypot(r["north"], r["east"]) for r in rows), 2),
    # S7d / v4: time over low obstacles (truth), whether the FC took over (LAND = 9, e.g. after the 1.3 m hard fence)
    "over_box_s": round(sum(r["box_under"] for r in rows) / HZ, 1),
    "alt_true_max_m": round(max(r["alt"] for r in rows), 2),
    "fc_land": any(r["fc_mode"] == 9 for r in rows),
    "height_guard_s": round(getattr(pilot, "hg_ticks", 0) / HZ, 1),
    "ext_height": a.ext_height,
    "overrides": a.set,
    "arm": ARM,
    # companion height vs truth (alt = body origin; the ToF sits 15 mm lower)
    "ext_h_err_max_m": max((abs(r["ext_h"] - (r["alt"] - TOF_DZ)) for r in rows if r["ext_h"] is not None), default=None),
    "ventral_events": getattr(getattr(pilot.retina, "ventral", None), "events", [])[:40],
    **flight_metrics(),
    "safety_events": pilot.safety.events,
    "variant": Path(a.config).stem if a.config else "v0",
    "decoder": a.decoder,
    "escape_log": getattr(pilot.decoder, "escapes", []),
    "watchdog_events": getattr(pilot, "watchdog_events", []),
    "pilot": a.pilot,
    "retina": a.retina,
    "tick_interval_ms_p50_p95_max": [round(float(np.percentile(tick_dt_ms[1:], q)), 1) for q in (50, 95, 100)],
    # compute budget per 50 ms tick (TechRoute §7.1: <= 25 ms on the Orange Pi)
    "compute_ms_p50_p95_max": [round(float(np.percentile([r["compute_ms"] for r in rows], q)), 2) for q in (50, 95, 100)],
    "brain_ms_p50_p95_max": [round(float(np.nanpercentile([r["brain_ms"] for r in rows], q)), 2) for q in (50, 95, 100)],
}
if pub:
    pub.close(summary)

if a.mode == "probe":
    # compare each motion phase with the hover just before it
    def mean(rs, k):
        return float(np.mean([r[k] for r in rs])) if rs else float("nan")

    keys = ["raw_throttle", "raw_yaw", "DNg02_L", "DNg02_R", "DNp03_L", "DNp03_R", "DNp01_L", "DNp01_R"]
    table = {}
    prev_hover: list = []
    i = 0
    while i < len(rows):
        ph = rows[i]["phase"]
        j = i
        while j < len(rows) and rows[j]["phase"] == ph:
            j += 1
        seg = rows[i:j]
        if ph == "hover":
            prev_hover = seg[len(seg) // 3 :]  # skip the transient after the previous motion
        else:
            table[ph] = {k: round(mean(seg[len(seg) // 4 :], k) - mean(prev_hover, k), 3) for k in keys}
            table[ph]["escapes"] = sum(1 for p, q in zip(seg, seg[1:]) if q["escape"] and not p["escape"])
        i = j
    checks = {
        "yaw_right -> yaw cmd < 0 (oppose)": table.get("yaw_right", {}).get("raw_yaw", 0) < 0,
        "yaw_left -> yaw cmd > 0 (oppose)": table.get("yaw_left", {}).get("raw_yaw", 0) > 0,
        "climb -> throttle cmd < 0 (oppose)": table.get("climb", {}).get("raw_throttle", 0) < 0,
        "descend -> throttle cmd > 0 (oppose)": table.get("descend", {}).get("raw_throttle", 0) > 0,
        "approach -> looming DNs up": (table.get("approach", {}).get("DNp03_L", 0) + table.get("approach", {}).get("DNp03_R", 0))
        > 1,
    }
    summary["probe_delta_vs_hover"] = table
    summary["probe_checks"] = checks
if getattr(pilot, "struct", None) is not None:  # 2026-10-13 ecps_struct counters (S2 vetoes, S3 pushes, S4 shield)
    summary.update(pilot.struct.summary())
summary["drift_mps"] = getattr(drone, "drift_mps", 0.0)  # N4 drift stress (ECPS_DRIFT_MPS), 0 = off
summary["drift_dir_deg"] = round(math.degrees(getattr(drone, "drift_dir", 0.0)), 1)
summary["shield_drift_ticks"] = getattr(getattr(getattr(pilot, "struct", None), "shield", None), "drift_ticks", 0)
if pil is not None:
    summary.update(pil.summary())
if HT is not None:
    summary["hold"] = HT.hold
    summary["hold_sent"] = HT.sent
summary["hold_mode"] = getattr(drone, "hold", "vel")  # 2026-10-20 ECPS_HOLD=pos hover hold
summary["hold_ticks"] = getattr(drone, "hold_ticks", 0)
summary["simclock"] = SIMCLOCK  # 2026-10-15: brain paced by simulated time
if NET is not None:  # 2026-12-04 cage-net detector: what it reported, checked against the truth distance to the net walls
    _gaps = [r["net_gap"] for r in rows if r.get("net_gap") is not None]
    _reps = []
    for _t, _d, _c, _x, _y in pilot.net.log:
        _r = min(rows, key=lambda r: abs(r["t"] - _t))
        _reps.append({"t": _t, "dist_m": _d, "cells": _c, "gap_m": _r.get("net_gap"), "ahead_m": _r.get("net_ahead"),
                      "clearance_m": _r["clearance"], "north": _r["north"], "east": _r["east"]})
    summary["net"] = {
        "mode": a.net,
        "settings": {k: NET.detector.cfg[k] for k in ("trigger_m", "cells_min", "contrast_min", "snr_min", "scale_m")},
        "tof_no_net": a.tof_no_net,
        "frames": NET.frames,
        "hits": NET.hits,
        "det_ms_p50_p95_max": [round(float(np.percentile(NET.det_ms, q)), 2) for q in (50, 95, 100)] if NET.det_ms else None,
        "reports": _reps,
        "n_reports": len(_reps),
        "turn_ticks": pilot.net.ticks,
        "turn_s": round(sum(1 for r in rows if r.get("note") == "net turn-back") / HZ, 1),
        "min_gap_m": round(min(_gaps), 3) if _gaps else None,  # body centre to the nearest net wall
        "net_contact": bool(_gaps) and min(_gaps) - PROP_TIP_R < 0,  # a prop tip reached a net wall
        "shadow": {str(w): {"frames": th.frames, "hits": th.hits, "errors": th.errors, "status": th.status,
                            "det_ms_p50_p95": [round(float(np.percentile(th.det_ms, q)), 2) for q in (50, 95)] if th.det_ms else None}
                   for w, th in NET_SHADOW.items()},
    }
    for _th in NET_SHADOW.values():
        _th.stop()
summary["sim_s"], summary["wall_s"] = round(pace["sim_s"], 1), round(pace["wall_s"], 1)
summary["tof_cone3d"] = os.environ.get("ECPS_TOF_CONE3D") == "1"  # N1b: Gazebo ToF emulation = full cone (else planar fan)
summary["tof_retina"] = bool(getattr(getattr(pilot, "retina", None), "tof_on", False))  # N1c: S5 active
if getattr(pilot, "wp_on", False):  # 2026-10-17 waypoint flight, scored on truth (the pilot only sees the EKF)
    _pts, _r = pilot.wp_points, pilot.wp_radius
    _fly_alt = float(np.median([r["alt"] for r in rows]))
    _wp = []
    for i, (n, e) in enumerate(_pts):
        act = [r for r in rows if r["wp_idx"] == i]
        ev = next((x for x in pilot.wp_log if x[1] == i), None)
        at = None
        if ev is not None:  # truth distance at the tick the pilot declared the point
            r_ev = min(rows, key=lambda r: abs(r["t"] - ev[0]))
            at = round(math.hypot(r_ev["north"] - n, r_ev["east"] - e), 3)
        _wp.append(
            {
                "point": [n, e],
                "result": ev[2] if ev else "pending",
                "t": ev[0] if ev else None,
                "true_err_at_m": at,
                "true_min_dist_m": round(min(math.hypot(r["north"] - n, r["east"] - e) for r in act), 3) if act else None,
                "blocked": bool(clearance(n, e, _fly_alt) < 0.0),  # a box taller than the flight height covers the point
            }
        )
    summary["waypoints"] = _wp
    summary["wp_total"] = len(_pts)
    summary["wp_reached"] = sum(w["result"] == "reached" for w in _wp)
    summary["wp_skipped"] = sum(w["result"] == "skipped" for w in _wp)
    summary["wp_blocked"] = sum(w["blocked"] for w in _wp)
    summary["wp_done_t"] = pilot.wp_done_t
    summary["wp_true_err_med_m"] = (
        round(float(np.median([w["true_err_at_m"] for w in _wp if w["result"] == "reached"])), 3) if summary["wp_reached"] else None
    )
    summary["wp_bias_s"] = round(pilot.wp_ticks / HZ, 1)
if TRK is not None:
    summary.update(TRK.summary(pilot, rows, a.mode))
    if hasattr(TRK, "stop"):
        TRK.stop()
if a.rtl_at >= 0:  # 2026-10-22 return home: start point = the truth at the first row
    r0 = rows[0]
    summary["rtl_log"] = [e for e in pilot.watchdog_events if e[1].startswith("rtl")]
    summary["rtl_started"] = RTL_DONE[0]
    if LANDED is not None and r0.get("north") is not None:
        summary["rtl_landed_dist_m"] = round(math.hypot(LANDED[0] - r0["north"], LANDED[1] - r0["east"]), 3)
    st = [r for r in rows if r.get("rtl") == "RETURN"]
    summary["rtl_from_m"] = round(math.hypot(st[0]["north"] - r0["north"], st[0]["east"] - r0["east"]), 3) if st else None
    summary["rtl_return_s"] = round(st[-1]["t"] - st[0]["t"], 2) if st else None
if a.landmark:
    summary["landmark"] = pilot.landmark.summary()
json.dump(summary, open(f"{a.out}.json", "w"), indent=1)
print(json.dumps(summary, indent=1))

if a.gif and infos:
    from flydrones.viz import Dashboard, save_gif

    dash = Dashboard(brain, [pilot], title=f"MiniFly in Gazebo ({a.mode})")
    frames = []
    for k, info in enumerate(infos):
        if k % a.gif_every == 0:
            frames.append(dash.render([info]))
        else:
            dash.push([info])
    save_gif(frames, a.gif, fps=int(HZ / a.gif_every))
    print(f"saved {len(frames)} dashboard frames -> {a.gif}")
