#!/usr/bin/env python3
"""ECPS295 companion runtime for the Orange Pi Zero 3W: the run_g4.py control loop with the real drone backend.

    camera thread --+
    ToF threads x2 -+--> 20 Hz loop: EcpsRetina -> MiniFly v4 -> EcpsDecoder -> SafetyGovernor -> EcpsPilot watchdogs
    MAVLink (router)+                -> RangeShield + LocalMap (w2map) -> MAVLink (velocity, only while in control)
                                     + route-B height (VISION_POSITION_ESTIMATE z) + heartbeat (sysid 254)

Modes
  bench   no flight controller (BenchDrone): sensors + brain + safety layer only; for the bench and for profiling
  shadow  flight controller connected; heartbeat + route-B height are sent, velocity commands are NOT (logged only)
  guided  as shadow, and velocity commands / watchdog LAND are sent while the FC is in GUIDED and armed
          (the pilot takes off and hands over with the mode switch; the companion never arms or takes off)

Every run writes <log-dir>/<stamp>_<mode>/: ticks.csv (one row per tick, with per-stage timing), system.csv (1 Hz:
temperatures, CPU clocks, load, RSS), run.json (config, summary, timing percentiles, watchdog events).

Ground console (2026-10-17, optional): --console PORT (default: hw config console.port, 0 = off) streams the brain,
camera, local 3D map and flight state to the Mac console (deploy/console) and takes guidance and the emergency stop
back; see console_link.py. Without a console connected the control path is unchanged.

Target tracking (2026-10-18, optional): hw config `marker.enabled` starts an ArUco detector thread on the A55 cores
(ecps295/ecps_target.py) on the full camera frame; the console's TRACK mode (or --track, tests) starts the pilot's
target layer: search, fly to standoff_m in front of the marker, hover facing it.
Person following (2026-12-06, optional): hw config `person.enabled` starts the person detector (ecps295/ecps_person.py,
a small network on the A55 cores, in a child process with person.process); with person.follow the console's TRACK
follows a person in place of the marker: search, face them, keep standoff_m away. Needs the model file (person.model).
"""

from __future__ import annotations

import os

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import argparse  # noqa: E402
import csv  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import signal  # noqa: E402
import sys  # noqa: E402
import time  # noqa: E402
import traceback  # noqa: E402
from pathlib import Path  # noqa: E402

ROOT = Path(os.environ.get("ECPS_ROOT", "/opt/ecps295"))
sys.path[:0] = [str(Path(__file__).resolve().parent), str(ROOT / "ecps295"), str(ROOT / "src")]

import numpy as np  # noqa: E402
import yaml  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--mode", choices=["bench", "shadow", "guided"], default="bench")
ap.add_argument("--hw", default=str(ROOT / "config" / "companion.yaml"), help="hardware config (camera, ToF, MAVLink)")
ap.add_argument("--config", default="", help="MiniFly variant YAML (default: hw config 'model')")
ap.add_argument("--url", default="", help="MAVLink URL (default: hw config mavlink.url)")
ap.add_argument("--camera", default="", help="uvc | sim | replay:<dir> | shm:<cam_bridge file> | off | sitl_marker:<n,e,up,yaw[,id]> (SITL tests; default: hw config)")
ap.add_argument("--tof", default="", help="real | sim | off | sitl:<layout.json> (SITL tests; default: hw config)")
ap.add_argument("--seconds", type=float, default=0, help="stop after this long; 0 = until SIGINT / SIGTERM")
ap.add_argument("--cruise", type=float, default=0.5)
ap.add_argument("--max-forward", type=float, default=0.5)
ap.add_argument("--seed", type=int, default=0)
ap.add_argument("--no-fence-turn", action="store_true")
ap.add_argument("--affinity", default="", help="CPU list for the process, e.g. 6,7 (A76) or 0-5 (A55)")
ap.add_argument("--log-dir", default=str(ROOT / "logs"))
ap.add_argument("--tag", default="")
ap.add_argument("--quiet", action="store_true")
ap.add_argument("--pil", type=int, default=0, metavar="PORT",
                help="processor-in-the-loop: camera + ToF from Gazebo over UDP on this port (pil_link.py); control only while"
                     " the simulation PC sets go")
ap.add_argument("--set", action="append", default=[], metavar="KEY.PATH=VALUE", help="config override (YAML value)")
ap.add_argument("--track", action="store_true", help="tests: start target tracking at every hand-over (needs hw marker.enabled)")
ap.add_argument("--sitl", action="store_true",
                help="tests: allow simulated / SITL sensor sources in guided mode; the FC must prove it is a simulator "
                     "(SIM_STATE within 15 s of connecting, never sent by a real FC) or the companion exits")
ap.add_argument("--rtl-after", type=float, default=0.0, help="tests: return home and land this long [s] after each hand-over (0 = off)")
ap.add_argument("--console", type=int, default=-1, metavar="PORT",
                help="ground console link on this UDP port (console_link.py); 0 = off (default: hw config console.port)")
a = ap.parse_args()


def cpus(spec: str) -> set[int]:
    out: set[int] = set()
    for part in spec.split(","):
        lo, _, hi = part.partition("-")
        out.update(range(int(lo), int(hi or lo) + 1))
    return out


if a.affinity:
    os.sched_setaffinity(0, cpus(a.affinity))  # before any thread starts: the threads inherit it

hw = yaml.safe_load(open(a.hw)) if Path(a.hw).exists() else {}
model = a.config or str(ROOT / "ecps295" / "minifly" / hw.get("model", "s7_w2map.yaml"))
cam_src = a.camera or hw.get("camera", {}).get("source", "uvc")
tof_src = a.tof or hw.get("tof", {}).get("source", "real")
url = a.url or hw.get("mavlink", {}).get("url", "udpin:127.0.0.1:14560")
if a.mode == "guided":
    if (a.pil or cam_src != "uvc" or tof_src != "real") and not a.sitl:
        ap.error("guided mode requires physical UVC camera and real ToF; PIL, sim, replay, and SITL sources are disabled"
                 " (simulator tests: --sitl)")
    if str((hw.get("survey_cam") or {}).get("source", "off")) not in ("off", "uvc") and not a.sitl:
        ap.error("guided mode requires the physical survey camera (survey_cam.source uvc or off); simulator tests: --sitl")
    if float(os.environ.get("ECPS_DRIFT_MPS", "0") or 0) != 0:
        ap.error("guided mode refuses the ECPS_DRIFT_MPS test hook")

import camera as camera_mod  # noqa: E402
import tof_vl53l7cx as tof_mod  # noqa: E402
from ecps_decoder import EcpsDecoder  # noqa: E402
from ecps_pilot import EcpsPilot  # noqa: E402
from ecps_retina import EcpsRetina  # noqa: E402
from envs import ECPS295_DYN, ECPS295_SAFETY_20FT  # noqa: E402
from real_drone import BenchDrone, RealDrone  # noqa: E402

from flydrones.brain import Brain, load_connectome  # noqa: E402
from flydrones.config import load_config  # noqa: E402
from flydrones.motor.command import FlightCommand  # noqa: E402

# ------------------------------------------------------------------ model (as run_g4.py --mode patrol --pilot/retina/decoder ecps)
cfg = load_config(model, {"safety": dict(ECPS295_SAFETY_20FT), "brain": {"seed": a.seed}})
for item in a.set:
    path, _, value = item.partition("=")
    node = cfg
    *parents, leaf = path.split(".")
    for k in parents:
        node = node.setdefault(k, {})
    node[leaf] = yaml.safe_load(value)
src = str(cfg["brain"]["source"])
if src.endswith(".npz") and not Path(src).is_absolute():
    cfg["brain"]["source"] = str(Path(model).resolve().parent / src)
cfg["decoder"]["cruise"] = a.cruise
cfg["safety"]["max_forward"] = a.max_forward
brain = Brain(load_connectome(cfg["brain"]["source"]), cfg)
dyn = {k: ECPS295_DYN[k] for k in ("v_max", "vz_max", "yaw_rate_max_dps")}
dyn.update(cfg.get("ecps_drone", {}) or {})

stop = {"flag": False}  # set by SIGTERM / SIGINT; checked while waiting for the FC as well as by the control loop
signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))
signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
# SITL fault injection only. Guided mode leaves SIGUSR1 at its normal process-termination behavior, except in simulator
# tests that ask for it (--sitl and ECPS_TEST_SIGUSR1_TOF=1: scripts/sitl_hil_rog.py T9 / T10, front ToF frozen)
if a.mode != "guided" or (a.sitl and os.environ.get("ECPS_TEST_SIGUSR1_TOF") == "1"):
    signal.signal(signal.SIGUSR1, lambda *_: [getattr(x, "_stop", None) and x._stop.set() for x in [tofs.get(0)] if x is not None])
# SITL only (--sitl and ECPS_TEST_SIGUSR2_STALL=1, scripts/sitl_hil_rog.py T12): SIGUSR2 hangs the main loop for
# ECPS_TEST_STALL_S seconds (default 10)
stall_req = [0.0]
if a.sitl and os.environ.get("ECPS_TEST_SIGUSR2_STALL") == "1":
    _stall_s = float(os.environ.get("ECPS_TEST_STALL_S", "10"))
    signal.signal(signal.SIGUSR2, lambda *_: stall_req.__setitem__(0, _stall_s))

# ------------------------------------------------------------------ sensors
link = None
if a.pil:  # Gazebo on the simulation PC instead of the camera and the ToF sensors
    from pil_link import PilLink

    link = PilLink(a.pil).start()
    cam_src = tof_src = f"pil:{a.pil}"
mk_cfg = dict(hw.get("marker") or {})
if link:
    cam = link.cam
elif cam_src.startswith("sitl_marker:"):  # SITL tests: the camera rendered from SIM_STATE + one marker (sitl_marker.py)
    import sitl_marker

    cam = sitl_marker.make(cam_src, hw.get("camera", {}), mk_cfg)
else:
    cam = camera_mod.make(cam_src, hw.get("camera", {}))
tofs = {}
for name, tc in (hw.get("tof", {}).get("sensors", {}) or {}).items():
    tc = dict(tc)
    bearing = int(tc.pop("bearing", 0)) % 360
    if link:
        s = link.tof(bearing, name, **tc)
    elif tof_src.startswith("sitl:"):  # SITL tests: ToF emulated from SIM_STATE + a world layout (sitl_world.py)
        import sitl_world

        s = sitl_world.make(tc, name, tof_src, bearing)
    else:
        s = tof_mod.make(tc, name, tof_src)
    if s is not None:
        tofs[bearing] = s
for s in [cam, *tofs.values()]:
    if s is not None:
        s.start()

if a.mode == "bench":
    drone = BenchDrone(cam, tofs, **dyn)
else:
    mv = hw.get("mavlink", {})
    # flight time limit: RealDrone hovers and hands back to the pilot instead of the governor's LAND in place
    max_flight_s = float(cfg["safety"].get("max_flight_s", 120))
    cfg["safety"]["max_flight_s"] = 1e9
    drone = RealDrone(url, cam, tofs, allow_cmd=(a.mode == "guided"), ext_height=bool(mv.get("ext_height", True)),
                      fc_sysid=int(mv.get("fc_sysid", 1)), stream_hz=float(mv.get("stream_hz", 20)),
                      handover_alt_m=float(mv.get("handover_alt_m", 0.3)),
                      home_frame=bool(mv.get("home_frame", True)),
                      rangefinder_hz=float(mv.get("rangefinder_hz", 20)), guard=hw.get("guard", {}),
                      max_flight_s=max_flight_s, stop_check=lambda: stop["flag"],
                      ekf_origin=tuple(mv.get("ekf_origin", (33.6430, -117.8420, 20.0))), **dyn)
for s in [*tofs.values(), cam]:  # sitl_world / sitl_marker sources read SIM_STATE through the drone's MAVLink connection
    if s is not None and hasattr(s, "bind"):
        s.bind(drone)
if link is not None and a.mode != "bench":  # PIL: take control only during the simulation PC's patrol phase
    _gate = drone.in_control
    drone.in_control = lambda: _gate() and link.go
pilot = EcpsPilot(brain, drone, cfg, fence_turn=not a.no_fence_turn, **(cfg.get("ecps_pilot", {}) or {}))
pilot.retina = EcpsRetina.from_config(cfg)
pilot.decoder = EcpsDecoder(cfg)
pilot.wp_active = False  # waypoint mission (if configured) starts when we take control
marker = None
if hw.get("landmark") and hasattr(pilot, "landmark"):  # 2026-10-22 landmark position fix: the site's markers live in hw
    from ecps_landmark import LandmarkFix

    pilot.landmark = LandmarkFix(hw["landmark"])
lm_on = bool(getattr(getattr(pilot, "landmark", None), "enabled", False))
if hw.get("gps_anchor") and hasattr(pilot, "gps_anchor"):  # 2026-11-23 GPS bounds the flow drift (ecps295/ecps_gps_anchor.py)
    from ecps_gps_anchor import GpsAnchor

    pilot.gps_anchor = GpsAnchor(hw["gps_anchor"])
ga_on = bool(getattr(getattr(pilot, "gps_anchor", None), "enabled", False))
if ga_on:
    drone.gps_stream_hz = float(hw["gps_anchor"].get("stream_hz", 5.0))  # requested with the next stream request
    print(f"ecps_companion: GPS anchor on ({hw['gps_anchor']})", flush=True)
person = None  # 2026-12-06 person detection and following (ecps295/ecps_person.py): hw config `person:`
ps_cfg = dict(hw.get("person") or {})
ps_follow = False
if ps_cfg.get("enabled") and cam is not None and hasattr(pilot, "target"):
    from ecps_person import Lens, PersonFollow, PersonThread, make_detector

    try:  # the model file is not in the repository: without it the detector does not start and TRACK stays as it was
        ps_det = make_detector(ps_cfg)
    except Exception as e:  # noqa: BLE001
        print(f"ecps_companion: person.enabled but the detector did not start ({type(e).__name__}: {e})", flush=True)
    else:
        person = PersonThread(lambda: (cam.last_bgr, cam.stamp), ps_det, Lens(**(ps_cfg.get("lens") or {})),
                              **{k: ps_cfg[k] for k in ("hz", "cpus", "band", "zoom", "min_side", "wide_every", "height_m", "shoulder_m", "feet_deg") if k in ps_cfg}).start()
        pilot.person_src = person  # the console shows who the camera sees, followed or not
        ps_follow = bool(ps_cfg.get("follow", True))
        if ps_follow:  # the console's TRACK follows a person; the ArUco layer is replaced (landmarks keep their detector)
            pilot.target = PersonFollow(ps_cfg.get("layer") or {})
            pilot.target.on_event = pilot._event
            pilot.target.source = person
        print(f"ecps_companion: person detector on ({ps_cfg.get('kind', 'nanodet')} {ps_cfg.get('size', 320)} px, "
              f"{'child process' if ps_cfg.get('process') else 'in process'}, TRACK {'follows a person' if ps_follow else 'stays on the marker'})", flush=True)
if mk_cfg.get("enabled") and cam is not None and hasattr(pilot, "target") and (lm_on or not ps_follow):
    from ecps_target import MarkerDetector, MarkerThread

    # full-resolution frame (camera.py keeps it as last_bgr); the detector thread moves itself to the A55 cores.
    # With landmarks the detector reports every id; the target layer still only sees marker_id (MarkerThread.latest)
    det_cfg = dict(mk_cfg, marker_id=None) if lm_on else mk_cfg
    marker = MarkerThread(lambda: (cam.last_bgr, cam.stamp), MarkerDetector(**det_cfg), hz=float(mk_cfg.get("hz", 10)),
                          cpus=str(mk_cfg.get("cpus", "0-5")), target_id=mk_cfg.get("marker_id")).start()
    if not ps_follow:
        pilot.target.source = marker
    if lm_on:
        pilot.landmark.source = marker
elif lm_on:
    print("ecps_companion: landmark.enabled but no marker detector (marker.enabled, camera): no position fix", flush=True)
net = None
net_cfg = dict(hw.get("net_guard") or {})
if net_cfg.get("enabled") and cam is not None and hasattr(pilot, "net"):  # 2026-12-04 cage net seen by the camera (ecps_net.py)
    from ecps_net import NetGuard, NetThread

    net_cfg.setdefault("process", True)  # 2026-12-07 the detector runs in a child process: its python must not hold
    # the interpreter lock of the 20 Hz control loop
    pilot.net = NetGuard(net_cfg)
    pilot.net.ctl = False  # until the control loop sees the hand-over
    # the brain's own gray frame, or (net_guard.width set to another size) the full camera frame, resized by the thread
    net_full = int(net_cfg.get("width", 0) or 0) not in (0, int(getattr(cam, "out", (0, 0))[0]))
    net = NetThread((lambda: (cam.last_bgr, cam.stamp)) if net_full else (lambda: (cam.img, cam.stamp)), net_cfg).start()
    pilot.net.source = net
    print(f"ecps_companion: net guard on ({'acts' if pilot.net.act else 'observe only'}; report at {net.detector.trigger_m} m, "
          f"{'full camera frame -> ' + str(net.width) + ' px' if net_full else 'brain frame'}, {net.hz:g} Hz, "
          f"{'child process' if net.process else 'in process'})", flush=True)

trk_src = person if ps_follow else marker  # what TRACK runs on (None: no tracking in this run)


def person_row(th) -> dict:
    """ticks.csv: what the person detector saw in its last frame (people, the nearest one's distance and the rule
    that gave it, the window it looked through)."""
    obs, stamp = th.latest_all()
    near = min((o for o in obs if o.range_m is not None), key=lambda o: o.range_m, default=None)
    w = th.window
    return {"ps_n": len(obs), "ps_age": round(time.monotonic() - stamp, 2) if stamp else "",
            "ps_near": round(near.range_m, 2) if near is not None else "", "ps_how": near.how if near is not None else "",
            "ps_bearing": round(near.bearing_deg, 1) if near is not None else "", "ps_score": round(near.score, 2) if near is not None else "",
            "ps_win": w[2] if w else ""}


HZ = float(cfg["control"]["hz"])
DT = 1.0 / HZ
# Brain dt bound (2026-10-16): the brain simulates the wall time since the last tick, so one overrun makes the next tick
# dearer and the loop can spiral (A55: 265 ms ticks, report 4.3). Simulate at most 2 ticks' worth; the 116 Gazebo
# acceptance runs of s7_w2map never had a tick gap above 55.5 ms, so this changes nothing they exercised.
DT_MAX = 2 * DT

# ------------------------------------------------------------------ per-stage timers (wrap bound methods on the instances)
stage_ms: dict[str, float] = {}


def timed(obj, attr: str, name: str) -> None:
    fn = getattr(obj, attr)

    def w(*args, **kw):
        c0 = time.perf_counter()
        try:
            return fn(*args, **kw)
        finally:
            stage_ms[name] = stage_ms.get(name, 0.0) + (time.perf_counter() - c0) * 1000

    setattr(obj, attr, w)


timed(drone, "frame", "frame")
timed(pilot.retina, "encode", "retina")
timed(drone, "telemetry", "telemetry")
timed(pilot.encoder, "encode", "encoder")
timed(pilot.brain, "tick", "brain")
timed(pilot.decoder, "update", "decoder")
timed(pilot.safety, "filter", "governor")
shield = getattr(getattr(pilot, "struct", None), "shield", None)
if pilot.struct is not None:
    timed(pilot.struct, "filter", "struct")  # includes map + shield
if shield is not None and getattr(shield, "map", None) is not None:
    timed(shield, "_map_update", "map")
timed(drone, "send", "send")
timed(drone, "land", "land")
STAGES = ["frame", "retina", "telemetry", "encoder", "brain", "decoder", "governor", "struct", "map", "send"]

# ------------------------------------------------------------------ ground console (console_link.py; after the timers: it wraps them)
console = None
console_port = a.console if a.console >= 0 else int((hw.get("console") or {}).get("port", 0) or 0)
if console_port:
    import console_link

    # 2026-11-03: the optional nadir survey camera, only for the console's still command (absent section: none)
    survey_cam = camera_mod.make_survey(hw.get("survey_cam"))
    console = console_link.make(console_port, pilot=pilot, drone=drone, cam=cam, tofs=tofs, cfg=cfg,
                                console_cfg=hw.get("console") or {}, survey_cam=survey_cam,
                                run_info={"mode": a.mode, "model": Path(model).name, "seed": a.seed, "hz": HZ,
                                          "camera": cam_src, "tof": tof_src, "tag": a.tag})

# ------------------------------------------------------------------ logging
stamp = time.strftime("%Y%m%d_%H%M%S")
out = Path(a.log_dir) / f"{stamp}_{a.mode}{'_' + a.tag if a.tag else ''}"
out.mkdir(parents=True, exist_ok=True)
fcsv = open(out / "ticks.csv", "w", newline="")


def _hold_cols(d) -> dict:
    ht = getattr(d, "hold_target", None)
    oc = getattr(d, "_off_cmd", (0.0, 0.0))
    osc = getattr(d, "osc", None)
    return {"hold_n": round(ht[0], 3) if ht else "", "hold_e": round(ht[1], 3) if ht else "",
            "hold_z": round(ht[2], 3) if ht else "", "hold_off_n": round(oc[0], 3), "hold_off_e": round(oc[1], 3),
            "hold_clamp": int(bool(getattr(d, "hold_clamped", False)) and ht is not None),
            "osc_hz": round(osc.freq_hz, 2) if osc is not None and osc.freq_hz else "",
            "osc_deg": round(osc.amp_deg, 1) if osc is not None else "",
            "osc_alarm": osc.alarm if osc is not None else ""}
fsys = open(out / "system.csv", "w", newline="")
wsys = None
TZ = sorted(Path("/sys/class/thermal").glob("thermal_zone*"))


def sysinfo() -> dict:
    d = {"t": round(time.monotonic() - T0, 2)}
    for z in TZ:
        try:
            d[f"T_{(z / 'type').read_text().strip().replace('_thermal_zone', '').replace('_zone', '')}"] = (
                int((z / "temp").read_text()) / 1000
            )
        except OSError:
            pass
    for c in (0, 6):
        try:
            d[f"MHz_cpu{c}"] = int(Path(f"/sys/devices/system/cpu/cpu{c}/cpufreq/scaling_cur_freq").read_text()) // 1000
        except OSError:
            pass
    d["load1"] = os.getloadavg()[0]
    try:
        d["rss_mb"] = round(int(open("/proc/self/statm").read().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 2**20, 1)
    except OSError:
        pass
    return d


# ------------------------------------------------------------------ run
print(f"ecps_companion: mode={a.mode} model={Path(model).name} camera={cam_src} tof={tof_src} url={url if a.mode != 'bench' else '-'}"
      f" affinity={sorted(os.sched_getaffinity(0))} log={out}", flush=True)
drone.connect()
if a.sitl and isinstance(drone, RealDrone):
    # 2026-10-22: --sitl lifts the guided-mode source check only against a simulator: SITL streams SIM_STATE when asked,
    # a real FC never does. No SIM_STATE -> exit before anything is commanded.
    _fc = int(hw.get("mavlink", {}).get("fc_sysid", 1))
    _t_end = time.monotonic() + 15.0
    _req = 0.0
    while drone.m.messages.get("SIM_STATE") is None and time.monotonic() < _t_end:
        if time.monotonic() - _req > 1.0:
            drone.m.mav.command_long_send(_fc, 1, 511, 0, 108, 2e5, 0, 0, 0, 0, 0)  # SET_MESSAGE_INTERVAL SIM_STATE 5 Hz
            _req = time.monotonic()
        drone._pump(0.1)
    if drone.m.messages.get("SIM_STATE") is None:
        print("ecps_companion: --sitl but the FC sends no SIM_STATE (not a simulator): refusing to run", flush=True)
        sys.exit(2)
    print("ecps_companion: --sitl, FC is a simulator (SIM_STATE): simulated sources allowed, FC parameter check skipped", flush=True)
elif a.mode == "guided" and isinstance(drone, RealDrone):
    drone.verify_flight_parameters(str(ROOT / "config" / "fc_flight.parm"))
# 2026-12-02: FC battery profile (2S / 3S, companion/battery_profile.py), shadow and guided, before the main loop.
# --sitl runs skip it unless the config asks (battery_profile.sitl: true, the SITL profile test).
_bp = hw.get("battery_profile", {}) or {}
if isinstance(drone, RealDrone) and a.mode in ("shadow", "guided") and (not a.sitl or _bp.get("sitl", False)):
    _bst = drone.check_battery_profile(str(_bp.get("dir") or ROOT / "config" / "fc_profiles"), _bp)
    if a.mode == "guided" and _bst.state in ("blocked", "changed"):
        raise RuntimeError(f"refusing guided: battery profile {_bst.state}: {_bst.reason}")
T0 = time.monotonic()
frame_log = None  # 2026-12-06 full-resolution frames of the run (frame_log.py); off unless hw frame_log.enabled
if (hw.get("frame_log") or {}).get("enabled") and cam is not None:
    from frame_log import FrameLog

    frame_log = FrameLog(lambda: (cam.last_bgr, cam.stamp), out, armed=drone.armed, **{k: v for k, v in hw["frame_log"].items() if k != "enabled"}).start()
    print(f"ecps_companion: frame log on ({hw['frame_log']})", flush=True)
print("warming up the brain...", flush=True)
pilot.warmup(pilot.decoder.settle_s + 0.1, DT)
w = None
rows_n = 0
compute: list[float] = []
period: list[float] = []
stage_hist: dict[str, list[float]] = {k: [] for k in STAGES}
control_s = 0.0
was_in = False
wp_seen: list = [0]  # watchdog events already scanned for waypoint / target progress
was_track = False
inc_since: float | None = None  # --rtl-after: control time of the current hand-over
events: list = []
t_flight = 0.0
nxt = time.monotonic()
last = nxt
last_sys = 0.0
deadline_miss = 0
dt_clamped = 0
# 2026-11-23 (audit P2-9, P2-3). A tick over its 50 ms deadline SLOW_N times in a row: hover until GOOD_N ticks in a
# row are in time again. An exception in a tick: hover, try the next tick; TICK_ERR_MAX in a row: LAND and stop
# (systemd restarts the service in shadow mode).
SLOW_N, GOOD_N, TICK_ERR_MAX = 20, 20, 10
slow_run = good_run = tick_err_run = tick_errors = 0
try:
    while not stop["flag"] and (a.seconds <= 0 or time.monotonic() - T0 < a.seconds) and not (link is not None and link.finished):
        if stall_req[0] > 0:  # test: a hung main loop (the heartbeat thread goes on)
            time.sleep(stall_req[0])
            stall_req[0] = 0.0
            nxt = time.monotonic()
        nxt += DT
        now = time.monotonic()
        dt = min(DT_MAX, max(1e-3, now - last))
        dt_clamped += now - last > DT_MAX
        period.append((now - last) * 1000)
        last = now
        stage_ms.clear()
        c0 = time.perf_counter()
        try:
            info = pilot.tick(t_flight, dt)
            tick_err_run = 0
        except Exception as e:  # noqa: BLE001 - one bad tick must not end the process in the air
            tick_errors += 1
            tick_err_run += 1
            if tick_err_run == 1 or tick_err_run == TICK_ERR_MAX:
                traceback.print_exc()
            print(f"[{now - T0:7.1f}] tick failed ({tick_err_run} in a row): {type(e).__name__}: {e}", flush=True)
            try:
                if tick_err_run >= TICK_ERR_MAX and a.mode != "bench":
                    drone.land()
                elif a.mode != "bench":
                    drone.send(FlightCommand.hover("tick failed"))
            except Exception:  # noqa: BLE001
                pass
            if tick_err_run >= TICK_ERR_MAX:
                raise
            nxt = max(nxt, time.monotonic())
            time.sleep(max(0.0, nxt - time.monotonic()))
            continue
        cms = (time.perf_counter() - c0) * 1000
        t_flight += dt
        inc = drone.in_control()
        if inc != was_in:
            events.append((round(now - T0, 2), "companion in control" if inc else "control released"))
            print(f"[{now - T0:7.1f}] {'IN CONTROL (GUIDED, armed)' if inc else 'control released'}", flush=True)
            was_in = inc
        if a.track and trk_src is not None and inc and not was_track:
            pilot.track_start()  # tests: track from every hand-over (the console's TRACK does this otherwise)
        was_track = inc
        if a.rtl_after > 0:
            inc_since = (inc_since if inc_since is not None else control_s) if inc else None
            if inc and inc_since is not None and control_s - inc_since > a.rtl_after and getattr(pilot, "rtl_state", None) == "OFF":
                pilot.rtl_start(f"test {a.rtl_after:.0f} s after the hand-over")
                inc_since = float("inf")  # once per hand-over
        if not inc:  # not flying under our control: watchdog land / flight timer start only when we take over
            pilot.safety.land_requested = False
            pilot.safety._start = None
        else:
            control_s += dt
        pilot.wp_active = inc  # waypoints only advance under our control; the pilot's flying pauses the mission
        pilot.net.ctl = inc  # net layer: a turn is only started and kept under our control (reports are logged either way)
        if getattr(pilot, "wp_on", False) or (trk_src is not None and pilot.target.active) or getattr(pilot, "rtl_state", "OFF") != "OFF":
            for ev in pilot.watchdog_events[wp_seen[0]:]:
                if ev[1].startswith(("waypoint", "target", "rtl")):  # tell the pilot (Mission Planner / OSD)
                    print(f"[{now - T0:7.1f}] {ev[1]}", flush=True)
                    if hasattr(drone, "_text"):
                        drone._text(f"ECPS: {ev[1]}", 0.0)
            wp_seen[0] = len(pilot.watchdog_events)
        compute.append(cms)
        if cms > DT * 1000:
            deadline_miss += 1
            slow_run, good_run = slow_run + 1, 0
            if slow_run == SLOW_N and not pilot.ext_stop:
                pilot.ext_stop = "control loop slow"
                print(f"[{now - T0:7.1f}] control loop slow ({SLOW_N} ticks over {DT * 1000:.0f} ms in a row) -> hover", flush=True)
        else:
            slow_run, good_run = 0, good_run + 1
            if pilot.ext_stop and good_run >= GOOD_N:
                pilot.ext_stop = ""
                print(f"[{now - T0:7.1f}] control loop in time again", flush=True)
        for k in STAGES:
            stage_hist[k].append(stage_ms.get(k, 0.0))
        cmd = info.cmd
        tf = tofs.get(0)
        tr = tofs.get(180)
        row = {
            "t": round(now - T0, 3),
            "mono": round(now, 4),  # CLOCK_MONOTONIC, comparable with other processes on the Pi
            "dt_ms": round(dt * 1000, 2),
            "compute_ms": round(cms, 2),
            **{f"ms_{k}": round(stage_ms.get(k, 0.0), 3) for k in STAGES},
            "fc_mode": drone.fc_mode(),
            "armed": int(drone.armed()),
            "in_control": int(inc),
            "alt": info.tel.alt_m,
            "x": info.tel.x_m,
            "y": info.tel.y_m,
            "yaw": info.tel.yaw_deg,
            "rng": drone.rangefinder_m(),
            "ext_h": getattr(drone, "ext_h_m", None),
            "ext_src": getattr(drone, "ext_src", ""),
            "frame_age_ms": round(min(drone.frame_age_s(), 99) * 1000, 1),
            "tof_f_age_ms": round(min(tf.age_s(), 99) * 1000, 1) if tf else "",
            "tof_r_age_ms": round(min(tr.age_s(), 99) * 1000, 1) if tr else "",
            "tof_f_min": round(float(np.nanmin(tf.frame)), 3) if tf is not None and tf.frame is not None and np.isfinite(tf.frame).any() else "",
            "raw_forward": round(info.raw.forward, 3),
            "raw_yaw": round(info.raw.yaw, 3),
            "cmd_forward": round(cmd.forward, 3),
            "cmd_lateral": round(getattr(cmd, "lateral", 0.0), 3),
            "cmd_yaw": round(cmd.yaw, 3),
            "cmd_throttle": round(cmd.throttle, 3),
            "escape": int(cmd.escape),
            "note": cmd.note,
            "guard": getattr(drone, "guard_note", "") or (drone.height_guard.note() if hasattr(drone, "height_guard") else ""),
            **({"trk_state": pilot.target.state,
                "trk_range": round(pilot.target.last_det.range_m, 3) if getattr(pilot.target.last_det, "range_m", None) is not None else "",
                "trk_bearing": round(pilot.target.last_det.bearing_deg, 1) if pilot.target.last_det is not None else "",
                "trk_n": round(pilot.target.est[0], 3) if pilot.target.est is not None else "",
                "trk_e": round(pilot.target.est[1], 3) if pilot.target.est is not None else ""} if trk_src is not None else {}),
            **(person_row(person) if person is not None else {}),
            "rtl": getattr(pilot, "rtl_state", ""),
            # 2026-12-02 hover hold (ECPS_HOLD=pos): the position target sent this tick (FC LOCAL_NED), the offset it
            # applies (slewed landmark / GPS offset), whether the 0.4 m clamp cut it (blank target = no position hold;
            # read with in_control: the target of the last hold stays until the next one); oscillation monitor state
            **_hold_cols(drone),
            **({"net": pilot.net.state(), "net_cells": round(net.obs.cells, 1) if net.obs is not None else "",
                "net_all": round(net.obs.all_cells, 1) if net.obs is not None else "",
                "net_d": round(net.obs.dist_m, 2) if net.obs is not None and net.obs.dist_m is not None else ""}
               if net is not None else {}),
            **({"lm_dn": round(pilot.landmark.offset[0], 3), "lm_de": round(pilot.landmark.offset[1], 3), "lm_fixes": pilot.landmark.fixes}
               if lm_on else {}),
            **({"ga_dn": round(pilot.gps_anchor.offset[0], 3), "ga_de": round(pilot.gps_anchor.offset[1], 3),
                "ga_state": pilot.gps_anchor.state} if ga_on else {}),
            **{k: round(v, 1) for k, v in info.rates.items() if k.startswith(("DN", "MDN"))},
        }
        if w is None:
            w = csv.DictWriter(fcsv, fieldnames=list(row.keys()), extrasaction="ignore")
            w.writeheader()
        w.writerow(row)
        rows_n += 1
        if console is not None:
            console.on_tick(info, row, inc, now)
        if link is not None:
            link.send_status({
                "t": row["t"], "ctl": int(inc), "cms": row["compute_ms"], "fage": row["frame_age_ms"],
                "tage": row["tof_f_age_ms"], "rtf": round(info.rtf, 3), "note": cmd.note[:40],
                "cmd": [row["cmd_forward"], row["cmd_lateral"], row["cmd_yaw"], row["cmd_throttle"], row["escape"]],
                "raw": [row["raw_forward"], row["raw_yaw"], round(info.raw.throttle, 3)],
                "rates": {k: round(v, 1) for k, v in info.rates.items() if k.startswith(("DN", "MDN"))},
                "es": int(getattr(console, "estop", 0) or 0),  # console E-stop latch: the sim pilot waits for its reset
            })
        if now - last_sys >= 1.0:
            last_sys = now
            si = sysinfo()
            if wsys is None:
                wsys = csv.DictWriter(fsys, fieldnames=list(si.keys()), extrasaction="ignore")
                wsys.writeheader()
            wsys.writerow(si)
            fsys.flush()
            fcsv.flush()
            if not a.quiet:
                print(f"[{si['t']:7.1f}] {drone.fc_mode():>8} ctl={int(inc)} tick p50/max {np.median(compute[-20:]):5.1f}/"
                      f"{max(compute[-20:]):5.1f} ms  fwd {cmd.forward:+.2f} yaw {cmd.yaw:+.2f} {cmd.note[:40]:40s}"
                      f" T_cpub {si.get('T_cpub', 0):.0f}C", flush=True)
        sl = nxt - time.monotonic()
        if sl > 0:
            time.sleep(sl)
        else:
            nxt = time.monotonic()  # overran: do not try to catch up with a burst of ticks
finally:
    try:
        if a.mode != "bench":
            drone.send(FlightCommand.hover("companion stop"))
    except Exception:
        pass
    if isinstance(drone, RealDrone):
        drone.stop_heartbeat()  # let FS_GCS_TIMEOUT take effect after shutdown
    sensors = [x for x in [marker, net, person, frame_log, cam, *tofs.values()] if x is not None]
    for s in sensors:  # signal every thread first so their join timeouts overlap (systemd TimeoutStopSec)
        ev = getattr(s, "_stop", None)
        if ev is not None:
            ev.set()
    for s in sensors:
        s.stop()
    if link is not None:
        link.stop()
    if console is not None:
        console.stop()
    fcsv.close()
    fsys.close()


def pct(x, qs=(50, 95, 99, 100)):
    if not x:
        return {}
    v = np.asarray(x, float)
    return {f"p{q}": round(float(np.percentile(v, q)), 3) for q in qs} | {"mean": round(float(v.mean()), 3)}


summary = {
    "mode": a.mode,
    "model": model,
    "camera": cam_src,
    "tof": tof_src,
    "hz": HZ,
    "affinity": sorted(os.sched_getaffinity(0)),
    "ticks": rows_n,
    "wall_s": round(time.monotonic() - T0, 2),
    "deadline_miss": deadline_miss,
    "tick_errors": tick_errors,
    "compute_ms": pct(compute),
    "period_ms": pct(period[1:]),
    "stage_ms": {k: pct(v) for k, v in stage_hist.items() if any(v)},
    "camera_frames": getattr(cam, "frames", 0),
    "camera_decode_ms": pct(getattr(cam, "decode_ms", [])),
    "tof": {
        n.name: {"frames": n.frames, "errors": n.errors, "status": n.status, "read_ms": pct(n.read_ms),
                 "init_s": getattr(n, "init_s", None)}
        for n in tofs.values()
    },
    "frames_new": drone.frames_new,
    "frames_repeated": drone.frames_repeated,
    "cmd_sent": drone.cmd_sent,
    "cmd_blocked": drone.cmd_blocked,
    "land_sent": drone.land_sent,
    "control_s": round(control_s, 2),
    "events": events,
    "watchdog_events": pilot.watchdog_events[-200:],
    "guard_events": getattr(drone, "guard_events", [])[-200:],
    "guard_ticks": getattr(drone, "guard_ticks", {}),
    "dt_clamped_ticks": dt_clamped,
    "safety_events": pilot.safety.events[-200:],
    "struct": pilot.struct.summary() if pilot.struct is not None else {},
    "pil": {"rx": link.rx, "go_changes": link.go_changes[:50]} if link is not None else None,
    "console": console.summary() if console is not None else None,
    "marker": {"frames": marker.frames, "hits": marker.hits, "errors": marker.errors, "status": marker.status,
               "det_ms": pct(marker.det_ms), "fixes": pilot.target.fixes, "state": pilot.target.state,
               "est": pilot.target.est, "log": pilot.target.log[-100:]} if marker is not None else None,
    "net": {"frames": net.frames, "hits": net.hits, "errors": net.errors, "status": net.status, "det_ms": pct(net.det_ms),
            "child": net.process, "restarts": getattr(net.child, "restarts", 0),
            "act": pilot.net.act, "reports": pilot.net.reports, "ticks": pilot.net.ticks, "log": pilot.net.log[-100:]} if net is not None else None,
    "person": {"frames": person.frames, "hits": person.hits, "hinted": person.hinted, "errors": person.errors, "status": person.status,
               "frame_ms": pct(person.det_ms), "net_ms": pct(getattr(person.detector, "ms", [])),
               "restarts": getattr(person.detector, "restarts", 0), "follow": ps_follow,
               **({"fixes": pilot.target.fixes, "locks": pilot.target.locks, "state": pilot.target.state, "est": pilot.target.est,
                   "log": pilot.target.log[-100:]} if ps_follow else {})} if person is not None else None,
    "frame_log": frame_log.summary() if frame_log is not None else None,
    "landmark": pilot.landmark.summary() if lm_on else None,
    "gps_anchor": pilot.gps_anchor.summary() if ga_on else None,
    "rtl": [e for e in pilot.watchdog_events if e[1].startswith("rtl")][-50:],
}
json.dump({"args": vars(a), "hw": hw, "summary": summary}, open(out / "run.json", "w"), indent=1, default=str)
print(json.dumps({k: summary[k] for k in ("ticks", "deadline_miss", "compute_ms", "period_ms")}), flush=True)
print(f"log: {out}", flush=True)
