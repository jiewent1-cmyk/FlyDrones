"""Offline stand-in for the camera and the detection network of person following (ecps295/ecps_person.py), and a
point-mass closed loop around PersonThread + PersonFollow. Used by scripts/person_follow_test.py and by the Monte
Carlo in experiments/person_follow_20261206/sim.

Scene     people on the ground (position as a function of time, height, colour); frame() paints them into a camera
          frame through the Lens and remembers their boxes.
StandIn   infer() of a "network" that reports every person at least min_in_px tall in the window it is shown, with
          misses, box jitter and false boxes. No image understanding: it reads the Scene's boxes.
fly()     20 Hz loop: the frame is taken and its window picked at detector rate, the answer arrives `latency` later,
          PersonFollow shapes the brain's command, a point mass with the twin's speed and yaw lags flies it.
"""
import math
import types

import numpy as np
import ecps_person as P
import ecps_pilot

from flydrones.motor import FlightCommand

W, H = 640, 480
LENS = P.Lens()  # the real camera: f = 0.32 x width, k = 0.8, pitched 12 deg down
YAW_DPS, V_MAX, TAU_V, TAU_YAW = 60.0, 0.5, 0.6, 0.12


class Person:
    def __init__(self, pos, height=1.7, colour=(40, 40, 200), hidden=lambda t: False):
        self.pos = pos if callable(pos) else (lambda t, p=pos: p)
        self.height, self.colour, self.hidden = height, colour, hidden


class Scene:
    """Paints the people into a frame and remembers their boxes (frame pixels) for the stand-in network."""

    def __init__(self, people, miss=0.1, jitter=0.03, min_in_px=22, false_boxes=None, seed=1, gray=False, merge=None):
        self.people, self.miss, self.jitter, self.min_in_px, self.false_boxes = people, miss, jitter, min_in_px, false_boxes
        self.rng, self.gray = np.random.default_rng(seed), gray
        # merge: two people whose boxes overlap by more than this share of the farther one's box come out as ONE box
        # around both, as the real network gives them (Gazebo, 12-06). None: the farther one is only hidden when
        # covered by more than 0.6
        self.merge = merge
        self.truth: list = []
        self.t = 0.0

    def frame(self, t, x, y, yaw_deg, alt):
        img = np.full((H, W) if self.gray else (H, W, 3), 110, np.uint8)
        boxes = []
        for i, p in enumerate(self.people):
            n, e = p.pos(t)
            d = math.hypot(n - x, e - y)
            b = P._wrap(math.atan2(e - y, n - x) - math.radians(yaw_deg))
            if abs(b) > math.radians(100) or d < 0.3:
                continue
            hw = math.atan(0.225 / d)
            top, bot = LENS.pixel(b, math.atan2(p.height - alt, d), W, H), LENS.pixel(b, math.atan2(-alt, d), W, H)
            mid = math.atan2(p.height / 2 - alt, d)
            lf, rt = LENS.pixel(b - hw, mid, W, H), LENS.pixel(b + hw, mid, W, H)
            if None in (top, bot, lf, rt):
                continue
            bx = [min(lf[0], rt[0]), top[1], max(lf[0], rt[0]), bot[1]]
            cl = [max(0.0, bx[0]), max(0.0, bx[1]), min(float(W), bx[2]), min(float(H), bx[3])]
            if cl[2] - cl[0] < 2 or cl[3] - cl[1] < 4:
                continue
            boxes.append((d, cl, i, p.hidden(t)))
        boxes.sort(key=lambda q: -q[0])  # far first: nearer people are painted over them
        self.truth = []
        for k, (d, cl, i, hid) in enumerate(boxes):
            for d2, c2, _, h2 in boxes[k + 1:]:  # hidden behind a nearer person?
                ov = max(0.0, min(cl[2], c2[2]) - max(cl[0], c2[0])) * max(0.0, min(cl[3], c2[3]) - max(cl[1], c2[1]))
                if self.merge is not None and not h2 and not hid and ov > self.merge * (cl[2] - cl[0]) * (cl[3] - cl[1]):
                    c2[0], c2[1], c2[2], c2[3] = min(cl[0], c2[0]), min(cl[1], c2[1]), max(cl[2], c2[2]), max(cl[3], c2[3])
                    hid = True  # one box around both, carried by the nearer person
                hid = hid or (not h2 and ov > 0.6 * (cl[2] - cl[0]) * (cl[3] - cl[1]))
            if not self.people[i].hidden(t):
                c = self.people[i].colour
                img[int(cl[1]):int(cl[3]), int(cl[0]):int(cl[2])] = (sum(c) // 3) if self.gray else c
            self.truth.append((cl, i, hid))
        self.t = t
        return img


class StandIn:
    """infer() of a network that finds every person at least min_in_px tall in the window it is shown."""

    size = 320

    def __init__(self, scene, thread):
        self.scene, self.thread = scene, thread

    def infer(self, sq):
        s, (x0, y0, side) = self.scene, self.thread.window
        k = self.size / side
        out = []
        for cl, _i, hid in s.truth:
            ix0, iy0, ix1, iy1 = max(cl[0], x0), max(cl[1], y0), min(cl[2], x0 + side), min(cl[3], y0 + side)
            if hid or ix1 <= ix0 or iy1 <= iy0:
                continue
            vis = (ix1 - ix0) * (iy1 - iy0) / ((cl[2] - cl[0]) * (cl[3] - cl[1]))
            if vis < 0.4 or (iy1 - iy0) * k < s.min_in_px or s.rng.random() < s.miss:
                continue
            j = s.jitter * (iy1 - iy0)
            e = [ix0 + (s.rng.normal(0, j) if ix0 > x0 + 1 else 0), iy0 + (s.rng.normal(0, j) if iy0 > y0 + 1 else 0),
                 ix1 + (s.rng.normal(0, j) if ix1 < x0 + side - 1 else 0), iy1 + (s.rng.normal(0, j) if iy1 < y0 + side - 1 else 0)]
            out.append([(e[0] - x0) * k, (e[1] - y0) * k, (e[2] - x0) * k, (e[3] - y0) * k, 0.45 + 0.5 * vis * min(1.0, (iy1 - iy0) * k / 50)])
        for fx0, fy0, fx1, fy1, sc in (s.false_boxes(s.t, s.rng) if s.false_boxes else []):
            if fx0 >= x0 and fy0 >= y0 and fx1 <= x0 + side and fy1 <= y0 + side:
                out.append([(fx0 - x0) * k, (fy0 - y0) * k, (fx1 - x0) * k, (fy1 - y0) * k, sc])
        return np.array(out, np.float32).reshape(-1, 5)


def make_pilot(tcfg=None, fence=2.0):
    p = ecps_pilot.EcpsPilot.__new__(ecps_pilot.EcpsPilot)
    p.watchdog_events = []
    p.wp_on, p.wp_points, p.wp_radius = False, [], 0.4
    p.wp_gain, p.wp_brain_w, p.wp_slow_r, p.wp_min_fwd = 1.0, 1.0, 0.8, 0.3
    p.wp_min_alt, p.wp_alt_gain, p.wp_alt_max_climb, p.wp_alt_ticks = 0.0, 1.5, 0.3, 0
    p.wp_post_escape, p.wp_stuck_s, p.wp_stuck_dm = 1.0, 30.0, 0.25
    p.wp_idx, p.wp_active, p.wp_log, p.wp_done_t, p.wp_ticks = 0, True, [], None, 0
    p._wp_best, p._wp_best_t, p._wp_escape_t = float("inf"), 0.0, -1e9
    p.safety = types.SimpleNamespace(fence=fence)
    p._t = 0.0
    p.target = P.PersonFollow(tcfg)
    p.target.on_event = p._event
    return p


def fly(people, secs, tcfg=None, yaw0=0.0, xy0=(0.0, 0.0), fence=2.0, alt=1.0, active=lambda t: True, brain=None, start_t=0.5,
        det_hz=5.0, latency=0.15, thread_lens=None, thread_kw=None, **scene_kw):
    """-> (pilot, trace, thread). thread_lens: the lens the detector believes in (the scene is always painted through
    LENS), to see what a wrong calibration does. scene_kw: miss, jitter, min_in_px, false_boxes, seed, gray."""
    p = make_pilot(tcfg, fence)
    scene = Scene(people, **scene_kw)
    th = P.PersonThread(None, None, thread_lens or LENS, hz=det_hz, **(thread_kw or {}))
    th.detector = StandIn(scene, th)
    p.target.source = th
    (x, y), yaw, v, yr = xy0, yaw0, 0.0, 0.0
    t, dt, nxt, pending, started = 0.0, 0.05, 0.0, None, False
    tr = []
    while t < secs:
        if not started and t >= start_t:
            p.track_start(t)
            started = True
        p.wp_active = active(t)
        if pending is not None and t >= pending[1] + latency:  # the network's answer for the frame taken `latency` ago
            th.obs, th.stamp = pending
            pending = None
        if pending is None and t >= nxt:
            keep = (th.obs, th.stamp)
            th.step(scene.frame(t, x, y, yaw, alt), t)  # window picked and frame taken now
            pending, (th.obs, th.stamp) = (th.obs, th.stamp), keep
            nxt = t + 1.0 / det_hz
        tel = types.SimpleNamespace(t=t, x_m=x, y_m=y, yaw_deg=yaw, alt_m=alt)
        cmd = FlightCommand(throttle=0.0, yaw=0.0, forward=0.5) if brain is None else brain(t, x, y, yaw)
        raw = cmd
        p._t = t
        if p.target.active:
            cmd = p.target.update(p, cmd, tel, t)
        if p.wp_on:
            cmd = p._waypoint(cmd, tel, t)
        if p.wp_active:
            yr += (cmd.yaw * YAW_DPS - yr) * (1 - math.exp(-dt / TAU_YAW))
            v += (cmd.forward * V_MAX - v) * (1 - math.exp(-dt / TAU_V))
            yaw = (yaw + yr * dt + 180) % 360 - 180
            x, y = x + v * math.cos(math.radians(yaw)) * dt, y + v * math.sin(math.radians(yaw)) * dt
        pp = [q.pos(t) for q in people]
        tr.append(types.SimpleNamespace(t=t, x=x, y=y, yaw=yaw, st=p.target.state, cmd=cmd, raw=raw, people=pp, lock=p.target.locks,
                                        d=[math.hypot(q[0] - x, q[1] - y) for q in pp], est=p.target.est,
                                        face=[abs(math.degrees(P._wrap(math.atan2(q[1] - y, q[0] - x) - math.radians(yaw)))) for q in pp]))
        t += dt
    return p, tr, th


def events(p):
    return [e[1] for e in p.watchdog_events]


def after(tr, t0):
    return [a for a in tr if a.t >= t0]
