"""2026-12-04 cage-net detection (ecps_net.py) and the pilot's net layer, no simulator and no flight controller.

Part 1  the detector on drawn images: a lattice of thin dark lines is reported with the right distance; texture, single
        lines, bars without cross lines, a window of four panes and a mesh too fine for the trigger distance are not.
Part 2  the detector on camera frames of 2026-12-03 (experiments/net_detect_20261204/frames_20261203_*.npy: the approach
        that ended in the net, and frames of the same flights away from the nets).
Part 3  NetWatch (confirmation, release) and NetGuard (the pilot layer) with a stand-in detector.
Part 4  the whole EcpsPilot.tick with the built-in brain and the python sim drone.
Part 5  the C kernels (ecps295/_net_kernel.c): the same numbers as the numpy stages, on the recorded frames and on
        drawn ones.
Part 6  the detector in a child process: the same observations, and a child that dies is started again.
"""
# run: PYTHONPATH=src:ecps295 python ecps295/net_guard_test.py
import json
import math
import sys
import time
import types
from pathlib import Path

import ecps_net
import numpy as np
from ecps_net import DEFAULTS, NetDetector, NetGuard, NetObs, NetThread, NetWatch

from flydrones.motor.command import FlightCommand

ok = n = 0


def check(name, cond, detail=""):
    global ok, n
    n += 1
    ok += bool(cond)
    print(("PASS " if cond else "FAIL ") + name + ("" if cond else f"  {detail}"))


# ---------------------------------------------------------------- 1 drawn images
W, H = 192, 144
rng = np.random.default_rng(1)


def background(level=200.0, rough=8.0):
    """bright, slowly varying, a little sensor noise"""
    coarse = rng.normal(0.0, rough, (H // 16 + 2, W // 16 + 2))
    big = np.kron(coarse, np.ones((16, 16)))[:H, :W]
    return level + big + rng.normal(0.0, 2.0, (H, W))


def mesh(period, tilt_deg=0.0, depth=0.45, grow=0.0, img=None, box=None):
    """lattice of dark lines about one pixel wide. grow: the period grows by this fraction from the left to the right
    edge (a net seen at an angle). box = (x0, y0, x1, y1) limits it to a part of the image."""
    img = background() if img is None else img.copy()
    yy, xx = np.mgrid[0:H, 0:W].astype(np.float64)
    a = math.radians(tilt_deg)
    u = xx * math.cos(a) + yy * math.sin(a)
    v = -xx * math.sin(a) + yy * math.cos(a)
    p = period * (1.0 + grow * xx / W)
    du = np.abs((u / p + 0.5) % 1.0 - 0.5) * p  # distance to the nearest vertical strand, pixels
    dv = np.abs((v / p + 0.5) % 1.0 - 0.5) * p
    line = np.clip(1.0 - np.minimum(du, dv), 0.0, 1.0)
    if box is not None:
        m = np.zeros((H, W), bool)
        m[box[1]:box[3], box[0]:box[2]] = True
        line = np.where(m, line, 0.0)
    return np.clip(img * (1.0 - depth * line), 0, 255).astype(np.uint8)


det = NetDetector()
trig = det.trigger_px(W)
check("trigger: the net of 2026-12-03 at 0.86 m is 8 px in the 192 px frame", 7.9 < trig <= 8.0, trig)
for p in (10, 14, 20, 30):
    o = det.analyse(mesh(p))
    want = det.k * W / p
    check(f"mesh of {p} px: reported, distance {want:.2f} m", o.hit and o.dist_m is not None and abs(o.dist_m - want) < 0.2 * want,
          (o.hit, o.cells, o.dist_m))
o = det.analyse(mesh(12, tilt_deg=10.0))
check("mesh tilted by 10 deg (the drone banks): reported", o.hit, (o.cells, o.period_px))
o = det.analyse(mesh(10, grow=0.6))
check("mesh seen at an angle (10 px on the left, 16 px on the right): reported", o.hit and 10 <= o.period_px <= 17, (o.cells, o.period_px))
o = det.analyse(mesh(12, box=(96, 0, 192, 80)))
check("mesh in the upper right part only: reported, on the right side", o.hit and o.side > 0.2, (o.cells, o.side))
o = det.analyse(mesh(12, box=(0, 0, 96, 80)))
check("mesh in the upper left part only: reported, on the left side", o.hit and o.side < -0.2, (o.cells, o.side))
o = det.analyse(mesh(6.5))
check("mesh of 6.5 px (a net farther away than the trigger distance): not reported", not o.hit, (o.cells, o.all_cells))
o = det.analyse(background().astype(np.uint8))
check("plain bright background: nothing", not o.hit and o.cells < 1, o.cells)
grass = np.clip(90 + rng.normal(0, 25, (H, W)), 0, 255)
grass = (grass + np.roll(grass, 1, 0) + np.roll(grass, 1, 1)) / 3
o = det.analyse(grass.astype(np.uint8))
check("rough texture (grass): nothing", not o.hit and o.cells < 4, o.cells)
img = background()
for x in (20, 47, 61, 120, 170):  # posts and cables at irregular distances
    img[:, x] *= 0.5
for y in (30, 95):
    img[y, :] *= 0.5
o = det.analyse(np.clip(img, 0, 255).astype(np.uint8))
check("posts and cables at irregular distances: not reported", not o.hit, o.cells)
img = background()
img[:, 6::12] *= 0.5  # railing: bars only
o = det.analyse(np.clip(img, 0, 255).astype(np.uint8))
check("bars without cross lines (railing): not reported", not o.hit, o.cells)
o = det.analyse(mesh(30, box=(60, 30, 122, 92)))
check("a window of four panes: not reported", not o.hit, o.cells)
dark = background(level=45.0, rough=3.0)
dark[:40] = 240.0  # bright sky above: the frame as a whole is exposed normally
o = det.analyse(mesh(12, img=dark, depth=0.1, box=(0, 40, W, H)))
check("net in front of a dark background under a bright sky (4.5 gray levels of contrast): not seen, the known blind spot", not o.hit, o.cells)
o = det.analyse(mesh(12, img=background(level=45.0, rough=3.0), depth=0.1))
check("the whole frame dark (dusk, under-exposed): the exposure step brings the net back", o.hit, o.cells)
check("... and without that step it is not seen", not NetDetector({"expose_to": 0}).analyse(mesh(12, img=background(level=45.0, rough=3.0), depth=0.1)).hit)

# another analysis width: the same scene at twice the resolution, same distance
try:
    import cv2  # noqa: F401

    th = NetThread(lambda: (None, 0.0), {"width": 384})
    big = np.kron(mesh(10), np.ones((4, 4), np.uint8))  # 768 x 576 "camera frame", mesh of 40 px
    o = th.step(big, 1.0)  # resized to 384 px: 20 px mesh
    want = th.detector.k * 384 / 20
    check("width 384 from a larger frame: reported at the same distance scale", o.hit and abs(o.dist_m - want) < 0.2 * want, (o.hit, o.dist_m, want))
    check("the 192 px frame is analysed as it is by default", NetThread(lambda: (None, 0.0), {}).prepare(mesh(10)).shape == (H, W))
except ImportError:
    print("SKIP width test (no OpenCV)")

# ---------------------------------------------------------------- 2 camera frames of 2026-12-03
fx = Path(__file__).resolve().parent / "experiments" / "net_detect_20261204"
if (fx / "frames_20261203_approach.npy").exists():
    meta = json.loads((fx / "frames_20261203.json").read_text())
    z = {"approach": np.load(fx / "frames_20261203_approach.npy"), "away": np.load(fx / "frames_20261203_away.npy")}
    th = NetThread(lambda: (None, 0.0), {})
    first = None
    far_hits = 0
    for f, t, d in zip(z["approach"], meta["approach_t_s"], meta["approach_to_contact_m"]):
        o = th.step(f, float(t))
        far_hits += bool(th.near and d > 0.7)
        if th.near and first is None:
            first = float(d)
    check("approach of 2026-12-03 15:25: the net is reported at least 0.45 m before the contact", first is not None and first >= 0.45, first)
    check("... and not while it is still more than 0.7 m away (the mesh is not resolved in the 192 px frame)", far_hits == 0, far_hits)
    for k_, lim in ((0.5, 0.45), (0.25, 0.35)):  # the camera's exposure is not under our control
        th = NetThread(lambda: (None, 0.0), {})
        first = None
        for f, t, d in zip(z["approach"], meta["approach_t_s"], meta["approach_to_contact_m"]):
            th.step((f.astype(np.float32) * k_).astype(np.uint8), float(t))
            if th.near and first is None:
                first = float(d)
        check(f"the same approach at {k_:g} x the brightness: reported at least {lim} m before the contact", first is not None and first >= lim, first)
    th = NetThread(lambda: (None, 0.0), {"expose_to": 0})
    first = None
    for f, t, d in zip(z["approach"], meta["approach_t_s"], meta["approach_to_contact_m"]):
        th.step((f.astype(np.float32) * 0.5).astype(np.uint8), float(t))
        if th.near and first is None:
            first = float(d)
    check("... which the exposure step is for (without it: later than 0.3 m, or not at all)", first is None or first < 0.3, first)
    th = NetThread(lambda: (None, 0.0), {})
    hits = sum(th.step(f, 100.0 + 0.1 * i).hit for i, f in enumerate(z["away"]))
    check(f"{len(z['away'])} frames away from the nets (the ones that came closest to a report): no hit", hits == 0, hits)
    th = NetThread(lambda: (None, 0.0), {})
    hits = sum(th.step((f.astype(np.float32) * 0.4).astype(np.uint8), 200.0 + 0.1 * i).hit for i, f in enumerate(z["away"]))
    check("... nor at 0.4 x the brightness", hits == 0, hits)
else:
    print("SKIP camera frames (frames_20261203_approach.npy not found)")


# ---------------------------------------------------------------- 3 NetWatch and NetGuard
def obs(stamp, hit, dist=0.6, side=0.0, cells=9.0):
    return NetObs(stamp=stamp, cells=cells if hit else 0.0, all_cells=cells, period_px=11.0 if hit else 0.0,
                  dist_m=dist if hit else None, side=side, hit=hit)


w = NetWatch()
check("watch: one hit alone is not a report", w.update(obs(0.0, True)) is False and w.update(obs(0.1, False)) is False and w.update(obs(0.2, False)) is False)
r = [w.update(obs(1.0, True)), w.update(obs(1.1, False)), w.update(obs(1.2, True))]
check("watch: 2 hits within 0.5 s report the net", r == [False, False, True] and w.reports == 1, r)
check("watch: the report holds through a gap of 0.9 s", w.update(obs(1.5, False)) is True and w.update(obs(2.1, False)) is True)
check("watch: it ends 1.0 s after the last hit", w.update(obs(2.3, False)) is False)
check("watch: and needs two new hits to come back", w.update(obs(2.4, True)) is False and w.update(obs(2.5, True)) is True and w.reports == 2)
w.update(obs(2.6, True, dist=0.45, side=0.5))
w2 = NetWatch()
r = [w2.update(obs(0.1 * i, i in (0, 6))) for i in range(8)]
check("watch: two hits 0.6 s apart are not a report", not any(r), r)
w2 = NetWatch()
r = [w2.update(obs(0.1 * i, i in (0, 5))) for i in range(6)]
check("watch: two hits 0.5 s apart are", r[-1] is True and not any(r[:-1]), r)
w2 = NetWatch()
r = [w2.update(obs(0.17 * i, i in (0, 2))) for i in range(4)]  # a detector that only manages 6 frames a second
check("watch: the window is time, not frames: hits 0.34 s apart at 6 Hz report the net", r == [False, False, True, True], r)
check("watch: keeps the smallest distance of the report and the last side", w.dist_m == 0.45 and w.side == 0.5, (w.dist_m, w.side))


class Src:
    """stand-in for NetThread"""

    def __init__(self):
        self.o, self.near, self.stamp, self.watch = None, False, 0.0, None

    def set(self, near, stamp, dist=0.6, side=0.0):
        self.near, self.stamp, self.o = near, stamp, obs(stamp, near, dist, side)

    def latest(self):
        return self.near, self.o, self.stamp


def guard(**cfg):
    g = NetGuard({"enabled": True, **cfg})
    g.source = Src()
    ev = []
    return g, g.source, ev, (lambda t, what: ev.append(what))


T = lambda x, y, yaw: types.SimpleNamespace(x_m=x, y_m=y, yaw_deg=yaw)  # noqa: E731
cruise = FlightCommand(throttle=0.1, yaw=0.05, forward=0.5, note="")

g, s, ev, e = guard()
check("guard: off by default", DEFAULTS["enabled"] is False and NetGuard().filter(cruise, T(1, 1, 45), 0.0, e) is cruise)
check("guard: no report, command unchanged", g.filter(cruise, T(1, 1, 45), 0.0, e, now=10.0) is cruise and g.state() == 0)
s.set(True, 10.0)
r = g.filter(cruise, T(1.0, 1.0, 100.0), 1.0, e, now=10.05)  # heading 100 deg, home is at 225 deg: turn right
check("guard: net ahead -> no forward motion, yaw toward the take-off point, vertical command kept",
      r.forward == 0.0 and r.yaw == 1.0 and r.throttle == 0.1 and r.note == "net turn-back" and g.state() == 2, r)
check("guard: logged once (report + turn)", ev == ["net ahead 0.6 m", "net: turning back"] and g.reports == 1 and len(g.log) == 1, ev)
r = g.filter(cruise, T(1.0, 1.0, 200.0), 1.1, e, now=10.1)  # 25 deg off the bearing home, net still in view
check("guard: facing inward but the net is still reported -> turns away from it, still no forward", r.forward == 0.0 and abs(r.yaw) == 0.5 and g.back == "side", (r, g.back))
s.set(False, 10.2)
r = g.filter(cruise, T(1.0, 1.0, 200.0), 1.2, e, now=10.25)
check("guard: report over -> the brain's command again", r is cruise and g.state() == 0, (r, g.back))

g, s, ev, e = guard()
s.set(True, 10.0)
g.filter(cruise, T(1.0, 1.0, 45.0), 1.0, e, now=10.05)
s.set(False, 10.3)
r = g.filter(cruise, T(1.0, 1.0, 80.0), 1.3, e, now=10.35)
check("guard: the turn toward the take-off point goes on after the net left the view", g.back == "home" and r.forward == 0.0 and r.yaw != cruise.yaw, (g.back, r))
r = g.filter(cruise, T(1.0, 1.0, 190.0), 2.5, e, now=11.5)
check("guard: ... until the drone faces inward", r is cruise and g.back == "")
s.set(True, 20.0)
g.filter(cruise, T(1.0, 1.0, 45.0), 10.0, e, now=20.05)
s.set(False, 20.3)
r = g.filter(cruise, T(1.0, 1.0, 46.0), 18.5, e, now=28.5)
check("guard: a turn that does not finish is given up after 8 s", r is cruise and g.back == "")

g, s, ev, e = guard()
s.set(True, 10.0, side=0.6)
r = g.filter(cruise, T(0.1, 0.1, 45.0), 1.0, e, now=10.05)
check("guard: next to the take-off point (no bearing home): turn left, away from a net on the right", r.yaw == -0.5 and r.forward == 0.0 and g.back == "side", r)
s.set(True, 10.1, side=-0.6)
check("guard: the direction of that turn is kept when the net drifts to the other side of the image", g.filter(cruise, T(0.1, 0.1, 45.0), 1.1, e, now=10.15).yaw == -0.5)
r = g.filter(cruise, types.SimpleNamespace(x_m=None, y_m=None, yaw_deg=None), 1.2, e, now=10.15)
check("guard: no EKF position: still stops and turns away", r.forward == 0.0 and r.yaw == -0.5, r)
g, s, ev, e = guard()
s.set(True, 10.0, side=-0.6)
check("guard: a net on the left: turn right", g.filter(cruise, T(0.1, 0.1, 45.0), 1.0, e, now=10.05).yaw == 0.5)

g, s, ev, e = guard()
s.set(True, 10.0)
sacc = FlightCommand(throttle=0.0, yaw=-0.8, forward=0.3, escape=True, note="saccade left")
r = g.filter(sacc, T(1.0, 1.0, 45.0), 1.0, e, now=10.05)
check("guard: a saccade keeps its yaw, only the forward motion is stopped", r.yaw == -0.8 and r.forward == 0.0 and r.escape and r.note == "saccade left", r)
ret = FlightCommand(forward=-0.4, escape=True, note="retreat")
r = g.filter(ret, T(1.0, 1.0, 45.0), 1.05, e, now=10.05)
check("guard: backing away is not touched", r.forward == -0.4 and r.yaw == 0.0 and r.note == "retreat", r)
g2, s2, ev2, e2 = guard()
s2.set(True, 10.0)
hold = FlightCommand.hover("console: hold")
r = g2.filter(hold, T(1.0, 1.0, 45.0), 1.0, e2, now=10.05)
check("guard: console HOLD: nothing to stop, no spin on the spot", (r.forward, r.yaw, r.note) == (0.0, 0.0, "console: hold") and g2.back == "" and g2.ticks == 0, r)
man = FlightCommand(throttle=0.2, yaw=0.3, forward=0.6, lateral=0.4, note="console: manual")
r = g2.filter(man, T(1.0, 1.0, 45.0), 1.1, e2, now=10.05)
check("guard: console manual sticks: forward blocked, yaw / sideways / height left to the operator",
      (r.forward, r.yaw, r.lateral, r.throttle, r.note) == (0.0, 0.3, 0.4, 0.2, "net ahead: forward blocked") and g2.back == "", r)

g, s, ev, e = guard()
s.set(True, 10.0)
check("guard: a report older than stale_s is not acted on (detector stopped)", g.filter(cruise, T(1, 1, 45), 1.0, e, now=10.6) is cruise and g.state() == 0)
g, s, ev, e = guard(act=False)
s.set(True, 10.0)
r = g.filter(cruise, T(1.0, 1.0, 45.0), 1.0, e, now=10.05)
check("guard: act false: logs the net, changes nothing", r is cruise and ev == ["net ahead 0.6 m (observe only)"] and g.state() == 1 and g.ticks == 0, (r, ev))
g, s, ev, e = guard()
g.ctl = False
s.set(True, 10.0)
r = g.filter(cruise, T(1.0, 1.0, 45.0), 1.0, e, now=10.05)
check("guard: companion not in control (the pilot flies): the net is logged, nothing is changed or latched",
      r is cruise and ev == ["net ahead 0.6 m"] and g.state() == 1 and g.back == "", (r, ev, g.back))
g.ctl = True
r = g.filter(cruise, T(1.0, 1.0, 45.0), 1.1, e, now=10.1)
check("guard: ... and acts from the hand-over on if the net is still there", r.forward == 0.0 and g.back == "home" and ev[-1] == "net: turning back", (r, ev))
g, s, ev, e = guard(turn=False)
s.set(True, 10.0)
r = g.filter(cruise, T(1.0, 1.0, 45.0), 1.0, e, now=10.05)
check("guard: turn false: stops, does not yaw", r.forward == 0.0 and r.yaw == cruise.yaw, r)
g = NetGuard({"enabled": True})
check("guard: no detector attached: command unchanged", g.filter(cruise, T(1, 1, 45), 0.0, e) is cruise)


# ---------------------------------------------------------------- 4 the whole EcpsPilot.tick
def tick_run(seconds, net_cfg, near_from=None, near_to=None, start=(1.0, 0.0, 1.0)):
    """Python sim drone 1.0 m north of the take-off point, heading north (outward). The brain runs, but its command is
    replaced by a steady cruise (without a camera it would not fly forward), so the test is about the layers after it.
    A stand-in detector reports a net from near_from to near_to. Returns the pilot and (t, x, y, yaw, forward, yaw
    command, note) per tick."""
    from ecps_pilot import EcpsPilot
    from envs import ECPS295_SAFETY_20FT, TwinSimDrone

    from flydrones.brain import Brain, load_connectome
    from flydrones.config import load_config
    from flydrones.drones.sim import Room

    class NedTwin(TwinSimDrone):
        """SimDrone counts yaw counter-clockwise with y to the left; the pilot's layers expect the FC's frame (north / east,
        yaw clockwise). Mirror the telemetry so that a positive yaw command raises yaw_deg, as on the aircraft."""

        def telemetry(self):
            tel = super().telemetry()
            tel.y_m, tel.yaw_deg = -tel.y_m, (-tel.yaw_deg) % 360
            return tel

    cfg = load_config(None, {"safety": {**ECPS295_SAFETY_20FT, "max_flight_s": 1e9}, "brain": {"seed": 0}})
    cfg["control"]["takeoff"] = False
    drone = NedTwin(Room(), start=start, seed=0)  # empty 6 m room (the default one has a chair 1.2 m north)
    drone.has_camera = False
    kw = {} if net_cfg is None else {"net": net_cfg}
    pilot = EcpsPilot(Brain(load_connectome(cfg["brain"]["source"]), cfg), drone, cfg, fence_turn=True, **kw)
    pilot.decoder.update = lambda rates, dt: FlightCommand(forward=0.5)  # 0.25 m/s, the real drone's cruise
    src = Src()
    pilot.net.source = src
    drone.start_hovering()
    dt, t, hist = 1.0 / cfg["control"]["hz"], 0.0, []
    import time as _time

    while t < seconds:
        if near_from is not None:
            src.set(near_from <= t < near_to, _time.monotonic())
        info = pilot.tick(t, dt)
        drone.step(dt)
        hist.append((t, info.tel.x_m, info.tel.y_m, info.tel.yaw_deg, info.cmd.forward, info.cmd.yaw, info.cmd.note))
        t += dt
    return pilot, hist


p, h = tick_run(4.0, {"enabled": True})
x_free = h[-1][1]
check("tick: without a net the drone flies outward (reference)", max(r[1] for r in h) > 1.5 and p.net.reports == 0, x_free)
p, h = tick_run(14.0, {"enabled": True}, near_from=1.0, near_to=2.5)  # the sim turns at 18 deg/s: 120 deg take 7 s
seen = [r for r in h if 1.1 <= r[0] < 2.5]
x_at = [r[1] for r in h if r[0] >= 1.0][0]
x_max = max(r[1] for r in h)
check("tick: while the net is reported no forward command is sent", all(r[4] <= 0.0 for r in seen), [r[4] for r in seen][:5])
check("tick: the drone stops within 0.15 m of where the net was reported", x_max - x_at < 0.15, (x_at, x_max))
check("tick: and stays inside the fence turn (it is the net layer that acts)", x_max < 1.6 and not any("fence" in e[1] for e in p.watchdog_events), (x_max, p.watchdog_events))
check("tick: it turns back toward the take-off point", any(r[6] == "net turn-back" for r in h) and h[-1][1] < x_max - 0.2 and p.net.back == "",
      (h[-1][1], x_max, p.net.back))
check("tick: logged as watchdog events", [e[1] for e in p.watchdog_events if e[1].startswith("net")][:2] == ["net ahead 0.6 m", "net: turning back"], p.watchdog_events)
p, h = tick_run(4.0, {"enabled": True, "act": False}, near_from=1.0, near_to=2.5)
check("tick: observe only: same path as without a net, the report is logged", abs(h[-1][1] - x_free) < 1e-9 and p.net.reports == 1
      and any("observe only" in e[1] for e in p.watchdog_events), (h[-1][1], x_free, p.watchdog_events))
p, h = tick_run(4.0, None, near_from=1.0, near_to=2.5)
check("tick: off unless configured (same path, no event)", abs(h[-1][1] - x_free) < 1e-9 and p.net.enabled is False
      and not any(e[1].startswith("net") for e in p.watchdog_events), (h[-1][1], p.watchdog_events))

# ---------------------------------------------------------------- 5 the C kernels
class no_kernel:
    """the numpy stages of the detector (the C kernels are switched off)"""

    def __enter__(self):
        self.k, self.t = ecps_net._KERNEL, ecps_net._KERNEL_TRIED
        ecps_net._KERNEL, ecps_net._KERNEL_TRIED = None, True
        return self

    def __exit__(self, *a):
        ecps_net._KERNEL, ecps_net._KERNEL_TRIED = self.k, self.t


def synth_frames(count=200):
    """noise, gradients, lattices of several sizes and angles, 192x144 and 320x240, and dark frames (the exposure
    step then runs)"""
    r = np.random.default_rng(20261207)
    out = []
    for i in range(count):
        h, w = (240, 320) if i % 3 == 0 else (144, 192)
        k = i % 6
        if k == 0:
            img = r.integers(0, 256, (h, w), dtype=np.uint8)
        elif k == 1:
            img = np.clip(np.linspace(0, 255, w)[None, :] + r.normal(0, 6, (h, w)), 0, 255).astype(np.uint8)
        elif k == 2:
            img = np.clip(r.normal(200, 12, (h, w)), 0, 255).astype(np.uint8)
        elif k == 3:
            p = float(r.uniform(6, 30))
            a = math.radians(r.uniform(-25, 25))
            yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
            u = xx * math.cos(a) + yy * math.sin(a)
            v = -xx * math.sin(a) + yy * math.cos(a)
            du = np.abs((u / p + 0.5) % 1.0 - 0.5) * p
            dv = np.abs((v / p + 0.5) % 1.0 - 0.5) * p
            line = np.clip(1.0 - np.minimum(du, dv), 0.0, 1.0)
            img = np.clip(200 * (1.0 - 0.45 * line) + r.normal(0, 3, (h, w)), 0, 255).astype(np.uint8)
        elif k == 4:
            img = np.clip(r.integers(0, 256, (h, w)).astype(np.float32) * 0.6, 0, 255).astype(np.uint8)  # dusk
        else:
            img = np.clip(np.linspace(40, 210, h)[:, None] + r.normal(0, 8, (h, w)), 0, 255).astype(np.uint8)
        out.append(img)
    return out


all_frames = []
if (fx / "frames_20261203_approach.npy").exists():
    all_frames += [np.asarray(f) for f in np.load(fx / "frames_20261203_approach.npy")]
    all_frames += [np.asarray(f) for f in np.load(fx / "frames_20261203_away.npy")]
all_frames += synth_frames()
check(f"exactness: {len(all_frames)} frames to compare (the recorded ones and drawn ones)", len(all_frames) >= 200, len(all_frames))

if ecps_net._kernel() is None:
    print("SKIP C kernels (not built: the numpy stages are used)")
else:
    det_c, det_n = NetDetector({}), NetDetector({})
    bad_stage, bad_obs, bad_mask, worst = [], [], [], ""
    for i, f in enumerate(all_frames):
        g = np.ascontiguousarray(f, np.float32)
        with no_kernel():
            td_n = ecps_net.thin_dark(g)
            al_n = ecps_net.along_line(td_n)
            bm_n = ecps_net._box_median(al_n)
            m_n = ecps_net._grow_rows(ecps_net.strand_mask(al_n, det_n.contrast_min, det_n.snr_min), det_n.bridge)
            w_n, n_n = ecps_net.cells_along_rows(m_n, det_n.similar)
            o_n = det_n.analyse(f)
            msk_n = det_n.last_masks
        td_c = ecps_net.thin_dark(g)
        al_c = ecps_net.along_line(td_c)
        bm_c = ecps_net._box_median(al_c)
        m_c = ecps_net._grow_rows(ecps_net.strand_mask(al_c, det_c.contrast_min, det_c.snr_min), det_c.bridge)
        w_c, n_c = ecps_net.cells_along_rows(m_c, det_c.similar)
        o_c = det_c.analyse(f)
        msk_c = det_c.last_masks
        if not (np.array_equal(td_n, td_c) and np.array_equal(al_n, al_c) and np.array_equal(bm_n, bm_c)):
            bad_stage.append(i)
        if not (np.array_equal(w_n, w_c) and np.array_equal(n_n, n_c)):
            bad_stage.append(i)
        same = all(getattr(o_c, k) == getattr(o_n, k) for k in ("cells", "all_cells", "period_px", "dist_m", "side", "hit"))
        if not same:
            bad_obs.append(i)
            worst = f"frame {i}: {o_c} vs {o_n}"
        if not all(np.array_equal(a, b) for a, b in zip(msk_n, msk_c)):
            bad_mask.append(i)
    check("exactness: the C stages give the same numbers as the numpy stages (along_line, cells_along_rows, ...)",
          not bad_stage, bad_stage[:5])
    check("exactness: the detector's observations do not change", not bad_obs, worst)
    check("exactness: the detector's masks do not change", not bad_mask, bad_mask[:5])

# ---------------------------------------------------------------- 6 the child process
class RecThread(NetThread):
    """NetThread that keeps every observation it made (the thread path, not step())"""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.seen: list[NetObs] = []

    def step(self, img, stamp):
        o = super().step(img, stamp)
        self.seen.append(o)
        return o


class Grab:
    """the frames one by one, with rising stamps"""

    def __init__(self, frames):
        self.frames, self.i = frames, 0

    def __call__(self):
        if self.i >= len(self.frames):
            return None, 0.0
        f = self.frames[self.i]
        self.i += 1
        return f, 0.1 * self.i


ref = [NetThread(lambda: (None, 0.0), {}).step(f, 0.1 * (i + 1)) for i, f in enumerate(all_frames[:60])]
if ecps_net._kernel() is None:
    print("SKIP child process (the C kernels are not built)")
th_c = RecThread(Grab(all_frames[:60]), {"process": True, "hz": 200}).start()
t0 = time.time()
while th_c.frames < len(all_frames[:60]) and time.time() - t0 < 60:
    time.sleep(0.05)
th_c.stop()
check(f"child process: {len(all_frames[:60])} frames through the thread (the child answers every one)",
      len(th_c.seen) == len(ref), (len(th_c.seen), len(ref)))
if len(th_c.seen) == len(ref):
    same = all(all(getattr(a, k) == getattr(b, k) for k in ("cells", "all_cells", "period_px", "dist_m", "side", "hit"))
               for a, b in zip(th_c.seen, ref))
    check("child process: the same observations as in the thread", same,
          [(a.cells, b.cells) for a, b in zip(th_c.seen, ref) if a.cells != b.cells][:3])
    check("child process: the same hits", sum(o.hit for o in th_c.seen) == sum(o.hit for o in ref),
          (sum(o.hit for o in th_c.seen), sum(o.hit for o in ref)))

# a child that dies is started again
th = NetThread(lambda: (None, 0.0), {"process": True, "restart_s": 0.2})
f0 = all_frames[0]
o1 = th.step(f0, 1.0)
child = th.child
dead = False
try:
    child.p.kill()
    child.p.wait(timeout=2)
    # restart_s counts from the child's start; on the Orange Pi a child takes longer than 0.2 s to start (python from
    # the SD card), so pretend it started just now: within restart_s the dead child is reported, not restarted
    child._last_start = time.monotonic()
    th.step(f0, 2.0)  # the dead child is not used
except ConnectionError:
    dead = True
time.sleep(0.3)
o2 = th.step(f0, 3.0)
check("child process: a child that died is seen (the frame is not answered)", dead, th.status)
check("child process: ... and a new one is started (at most every restart_s)",
      th.child is child and th.child.restarts == 1 and th.child.p is not None and th.child.p.poll() is None,
      (th.child.restarts, th.status))
check("child process: the observations of the new child are the same", (o2.cells, o2.dist_m) == (o1.cells, o1.dist_m),
      (o1, o2))
th.stop()


class Endless:
    """the same frame, with rising stamps"""

    def __init__(self, f):
        self.f, self.i = f, 0

    def __call__(self):
        self.i += 1
        return self.f, 0.1 * self.i


th = NetThread(Endless(all_frames[0]), {"process": True, "hz": 50, "restart_s": 0.2}).start()
t0 = time.time()
while th.child is None and time.time() - t0 < 20:
    time.sleep(0.05)
th.child.p.kill()
th.child.p.wait(timeout=2)
t0 = time.time()
while th.errors == 0 and time.time() - t0 < 20:
    time.sleep(0.05)
check("child process: the thread counts the error and says why", th.errors > 0 and th.status.startswith("child:"),
      (th.errors, th.status))
before = th.frames
t0 = time.time()
while th.frames <= before + 2 and time.time() - t0 < 30:
    time.sleep(0.05)
check("child process: the thread starts a new child and goes on",
      th.frames > before + 2 and th.child.p is not None and th.child.p.poll() is None, (th.frames, th.status))
th.stop()

print(f"{ok}/{n} passed")
sys.exit(0 if ok == n else 1)
