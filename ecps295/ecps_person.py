"""Person detection and following (2026-12-06): the camera finds people, the drone turns to one and keeps its distance.

Lens            the real camera is a wide angle with barrel distortion. Model: a point theta off the optical axis lands
                r = f tan(k theta) / k pixels from the image centre (k = 1 pinhole, 0.5 stereographic, toward 0
                equidistant). Measured on the 12-03 flights from the image shift per degree of yaw in 43 turns:
                f = 0.32 x image width and k = 0.8, which is 129 deg across (experiments/person_follow_20261206).
                The 70 deg in the hw config's `marker:` section is not this camera.
PersonDetector  a small detection network (ONNX, run by cv2.dnn; NanoDet-Plus or YOLOX output layout), class person
                only, on one square window of the frame. The model file is not in the repository (person.model).
DetectorChild   the same detector in a child process (`python ecps_person.py --serve`): the network then runs on its
                own CPUs with its own OpenCV threads and never holds the control loop's interpreter lock.
windows         a person 6 m away is 58 pixels tall in the 640x480 frame; shrinking the whole frame to the network
                input (320) would leave 29. So the detector looks through windows. No person known: the whole frame,
                then three windows along the horizon (people far away stand on the horizon line), in turn. A person
                            known (PersonThread.hint): a window around where that person is expected, twice their height, and
                every third frame the whole frame again, so that anybody else who comes near is seen as well.
PersonObs       one person in one frame, as angles in the body frame (camera pitch undone): bearing, elevation of the
                top and the bottom of the box, width, the frame / window edges the box touches, a colour signature
                of the torso, and the distance from person_range().
person_range()  distance from those angles. Head and feet in view: the assumed body height over the angle it spans
                (does not need the altitude and hardly the pitch). Feet cut off: the head's elevation with the
                camera's height. Head cut off: the feet's depression. A box much wider than a standing person at
                that distance (legs hidden behind something, sitting): the shoulder width decides, so a half-seen
                person reads nearer, never farther.
PersonThread    grabs the newest frame at hz, picks the window, runs the detector, keeps the list of PersonObs.
PersonFollow    the pilot's target layer in place of the ArUco TargetTrack (hw config person.enabled): the ground
                console's TRACK starts it. It never takes off, lands or leaves the safety stack.
  SEARCH   hover and yaw slowly. A person seen lock_n times in lock_s at one place (and never missing twice in a
           row) becomes the one to follow; with several in view, the nearest. After a full turn without anyone:
           relocate toward the take-off point and turn again (as TargetTrack); after search_s: FAILED.
  FOLLOW   the person's position on the ground (map frame, from the pose at the frame's time) is filtered together
           with their velocity. Each new frame is matched to the prediction by bearing, distance and colour, so
           another person walking by does not take over. The drone faces the person and flies forward or back to
           stay standoff_m away. The point it holds is clipped inside the geofence: a person outside the fence (the
           pilot beyond the net) is faced from the fence edge. standoff_m below MIN_STANDOFF_M is raised to it.
  LOST     not seen for lost_s: no forward motion, keep facing where the person is predicted to be for
           reacquire_s, accepting only a match to the lost person; then SEARCH, turning the way they went.
  FAILED   nobody found within search_s: hover (the console / pilot decides).
keeping off     in every state (PersonFollow._keep_off): everybody seen near, followed or not, is remembered at
                their place on the map for shield_s. Nearer than standoff_m - 0.2 m and ahead: no forward motion.
                Nearer than near_m: the drone backs off (inside the fence). A search leg toward the take-off point
                stops for anyone ahead. A sighting that is `age` old counts as a circle (the person may have
                walked), a frame without them does not clear them, and a box cut by the edges counts at the
                farthest distance its visible part allows (PersonObs.max_m). The drone backs off at back_max
                (0.3 m/s commanded, about 0.15 m/s flown): slower than a person walks, so somebody walking at it
                gets closer than the standoff. The camera does not see behind or beside the drone.
slow detector   the timing rules stretch with the detector's measured frame interval, and above slow_s per frame
                (0.4 s, 2.5 Hz) the drone only turns to people and backs off: no flying toward anyone, no search
                legs. Monte Carlo (experiments/person_follow_20261206): at 5 Hz the drone flew toward a person
                within 1.5 m ahead in 1 % of the flights, at 3 Hz in 6 %, at 2 Hz without this rule in 18 %.
Brain escapes win, and the fence turn, the range shield and the governor come after this layer as always.
Events go to pilot.watchdog_events as "target: ..." like the marker layer's.

Not handled: the drone's pitch and roll (frames taken while accelerating read a few per cent off), people who are
not standing, and anyone nearer than the camera can frame (both box ends cut: the shoulder width is all there is).
"""

from __future__ import annotations

import math
import os
import struct
import subprocess
import sys
import threading
import time
from dataclasses import dataclass

import cv2
import numpy as np
from ecps_target import TargetTrack

from flydrones.motor import FlightCommand

MIN_STANDOFF_M = 1.5  # the layer never holds a point nearer to a person than this, whatever the config says
PAD = 114  # gray level of the padding where a window reaches past the frame


def _wrap(a: float) -> float:
    """angle in radians to -pi .. pi"""
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------------------------------------- lens
class Lens:
    """Pixel <-> direction in the body frame (bearing clockwise from the nose, elevation up), both in radians."""

    def __init__(self, f_frac: float = 0.32, k: float = 0.8, pitch_deg: float = 12.0, cx: float = 0.5, cy: float = 0.5, **_):
        self.f_frac, self.k = float(f_frac), max(1e-3, float(k))
        self.pitch = math.radians(float(pitch_deg))  # nose-down mount
        self.cx, self.cy = float(cx), float(cy)

    def ray(self, u: float, v: float, w: int, h: int) -> tuple[float, float]:
        f = self.f_frac * w
        du, dv = u - self.cx * w, v - self.cy * h
        r = math.hypot(du, dv)
        th = math.atan(self.k * r / f) / self.k
        s = math.sin(th) / r if r > 1e-9 else 0.0
        x, y, z = s * du, s * dv, math.cos(th)  # camera: x right, y down, z forward
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        fwd, down = z * cp - y * sp, z * sp + y * cp
        return math.atan2(x, fwd), math.atan2(-down, math.hypot(fwd, x))

    def pixel(self, bearing: float, elev: float, w: int, h: int) -> tuple[float, float] | None:
        """None: the direction is outside what the lens can image."""
        fwd, right, down = math.cos(elev) * math.cos(bearing), math.cos(elev) * math.sin(bearing), -math.sin(elev)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        z, y, x = fwd * cp + down * sp, -fwd * sp + down * cp, right
        th = math.atan2(math.hypot(x, y), z)
        if self.k * th > math.radians(88):
            return None
        r = self.f_frac * w * math.tan(self.k * th) / self.k
        n = math.hypot(x, y)
        if n < 1e-12:
            return self.cx * w, self.cy * h
        return self.cx * w + r * x / n, self.cy * h + r * y / n

    def horizon_row(self, w: int, h: int) -> float:
        p = self.pixel(0.0, 0.0, w, h)
        return h / 2.0 if p is None else p[1]


# ------------------------------------------------------------------------------------------------- observations
@dataclass
class PersonObs:
    stamp: float  # monotonic time of the frame
    bearing_deg: float  # centre of the box, clockwise from the nose
    top_deg: float  # elevation of the top of the box (up positive)
    bot_deg: float  # elevation of its bottom
    width_deg: float  # horizontal angle the box spans
    score: float
    box: tuple[float, float, float, float]  # x0, y0, x1, y1 as fractions of the frame (console overlay, logs)
    cut: str = ""  # frame edges the box touches: t b l r
    wcut: str = ""  # window edges it touches that are not frame edges (the person may reach past the window)
    feat: np.ndarray | None = None  # colour signature of the torso; None on a gray frame
    range_m: float | None = None
    how: str = ""  # the rule that gave range_m: height | head | feet | width
    ground_m: float | None = None  # the feet rule alone, where it applies (kept for the logs)
    max_m: float | None = None  # person_max_range(): they are not farther than this, whatever the edges hide
    track: int = 0  # PersonFollow: number of the lock this observation was matched to

    # the console link and the companion's CSV read these of a marker Detection
    @property
    def marker_id(self) -> int:
        return self.track

    @property
    def below_m(self) -> float:
        return 0.0


def person_range(o: PersonObs, cam_alt: float | None, height_m: float = 1.7, shoulder_m: float = 0.45,
                 wide_k: float = 1.8, feet_deg: float = 12.0) -> tuple[float | None, str, float | None]:
    """(distance m or None, rule, distance by the feet rule or None). cam_alt: camera above the ground the person stands on."""
    tt, tb = math.tan(math.radians(o.top_deg)), math.tan(math.radians(o.bot_deg))
    edges = o.cut + o.wcut
    top_ok, bot_ok, side_ok = "t" not in edges, "b" not in edges, "l" not in edges and "r" not in edges
    wa = 2.0 * math.tan(math.radians(max(0.0, o.width_deg)) / 2.0)
    r_w = shoulder_m / wa if wa > 1e-6 and side_ok else None
    r, how = None, ""
    if top_ok and bot_ok and tt - tb > 1e-3:
        r, how = height_m / (tt - tb), "height"
    elif top_ok and not bot_ok and cam_alt is not None and o.top_deg > 6.0 and height_m > cam_alt:
        r, how = (height_m - cam_alt) / tt, "head"
    elif bot_ok and not top_ok and cam_alt is not None and o.bot_deg < -6.0:
        r, how = cam_alt / -tb, "feet"
    if r_w is not None and (r is None or r > wide_k * r_w):
        r, how = (r_w if r is None else wide_k * r_w), "width"
    ground = cam_alt / -tb if bot_ok and cam_alt is not None and o.bot_deg < -3.0 else None
    # the height rule reads anybody shorter than height_m too far (a child, somebody sitting or crouching: 1.2 m of
    # body reads 42 % far), and the layer would then stop that much too close. Where the feet are seen steeply enough
    # to trust the ground under them (feet_deg below the horizon: within 4.7 m from 1 m up) and the two distances
    # differ by more than the rules' own scatter (7 %), the nearer one stands
    if how == "height" and ground is not None and o.bot_deg < -feet_deg and ground < 0.93 * r:
        r, how = ground, "feet"
    return r, how, ground


def person_max_range(o: PersonObs, height_m: float = 1.7, reach_m: float = 0.9) -> float | None:
    """The farthest this person can be. What the box shows of them is part of a body height_m tall and at most
    reach_m wide, so the height (and the reach) over the angle the box spans is an upper bound of the distance, also
    when an edge of the frame or of the window cuts the box and person_range() has no rule left to apply."""
    tt, tb = math.tan(math.radians(o.top_deg)), math.tan(math.radians(o.bot_deg))
    m = height_m / (tt - tb) if tt - tb > 1e-3 else None
    wa = 2.0 * math.tan(math.radians(max(0.0, min(170.0, o.width_deg))) / 2.0)
    if wa > 1e-6:
        m = reach_m / wa if m is None else min(m, reach_m / wa)
    return m


def torso_feat(img: np.ndarray, x0: float, y0: float, x1: float, y1: float) -> np.ndarray | None:
    """Colour signature of the torso (hue x saturation of the coloured pixels, brightness of the others), sum 1."""
    if img.ndim != 3:
        return None
    w, h = x1 - x0, y1 - y0
    a, b = int(max(0, x0 + 0.25 * w)), int(min(img.shape[1], x1 - 0.25 * w))
    c, d = int(max(0, y0 + 0.15 * h)), int(min(img.shape[0], y0 + 0.55 * h))
    if b - a < 3 or d - c < 3:
        return None
    hsv = cv2.cvtColor(img[c:d, a:b], cv2.COLOR_BGR2HSV).reshape(-1, 3)
    col = (hsv[:, 1] > 60) & (hsv[:, 2] > 40)
    f = np.zeros(8 * 3 + 4, np.float32)
    if col.any():
        hb = np.minimum(hsv[col, 0].astype(np.int32) * 8 // 180, 7)
        sb = np.minimum((hsv[col, 1].astype(np.int32) - 60) * 3 // 196, 2)
        f[:24] = np.bincount(hb * 3 + sb, minlength=24)
    if (~col).any():
        f[24:] = np.bincount(np.minimum(hsv[~col, 2].astype(np.int32) // 64, 3), minlength=4)
    s = float(f.sum())
    return f / s if s > 0 else None


def feat_sim(a: np.ndarray | None, b: np.ndarray | None) -> float | None:
    """Overlap of two signatures, 0 .. 1 (None when one is missing)."""
    return None if a is None or b is None else float(np.minimum(a, b).sum())


# ----------------------------------------------------------------------------------------------------- detector
def decode_nanodet(out: np.ndarray, size: int, score: float, cls: int = 0, reg_max: int = 7) -> np.ndarray:
    """NanoDet-Plus output (N, classes + 4 * (reg_max + 1)): class scores, then for each box side the distance to it
    from the cell's point as a distribution over reg_max + 1 bins (in strides). -> (M, 5): x0, y0, x1, y1, score."""
    out = out.reshape(-1, out.shape[-1])
    nb = reg_max + 1
    nc = out.shape[1] - 4 * nb
    pts = []
    for s in (8, 16, 32, 64):
        g = math.ceil(size / s)
        yy, xx = np.mgrid[0:g, 0:g]
        pts.append(np.stack([xx.ravel() * s, yy.ravel() * s, np.full(g * g, s)], 1))
    pts = np.concatenate(pts).astype(np.float32)
    if len(pts) != len(out):
        raise ValueError(f"nanodet output has {len(out)} cells, input {size} gives {len(pts)}")
    sc = out[:, cls]
    keep = sc >= score
    if not keep.any():
        return np.zeros((0, 5), np.float32)
    d = out[keep, nc:].reshape(-1, 4, nb)
    d = np.exp(d - d.max(axis=2, keepdims=True))
    d = (d / d.sum(axis=2, keepdims=True)) @ np.arange(nb, dtype=np.float32)  # expected bin
    p = pts[keep]
    d = d * p[:, 2:3]
    return np.column_stack([p[:, 0] - d[:, 0], p[:, 1] - d[:, 1], p[:, 0] + d[:, 2], p[:, 1] + d[:, 3], sc[keep]]).astype(np.float32)


def decode_yolox(out: np.ndarray, size: int, score: float, cls: int = 0) -> np.ndarray:
    """YOLOX output (N, 5 + classes): centre and log size in strides relative to the cell, objectness, class scores."""
    out = out.reshape(-1, out.shape[-1])
    grid = []
    for s in (8, 16, 32):
        g = size // s
        yy, xx = np.mgrid[0:g, 0:g]
        grid.append(np.stack([xx.ravel(), yy.ravel(), np.full(g * g, s)], 1))
    grid = np.concatenate(grid).astype(np.float32)
    if len(grid) != len(out):
        raise ValueError(f"yolox output has {len(out)} cells, input {size} gives {len(grid)}")
    sc = out[:, 4] * out[:, 5 + cls]
    keep = sc >= score
    if not keep.any():
        return np.zeros((0, 5), np.float32)
    o, g = out[keep], grid[keep]
    cx, cy = (o[:, 0] + g[:, 0]) * g[:, 2], (o[:, 1] + g[:, 1]) * g[:, 2]
    w, h = np.exp(np.minimum(o[:, 2], 10.0)) * g[:, 2], np.exp(np.minimum(o[:, 3], 10.0)) * g[:, 2]
    return np.column_stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2, sc[keep]]).astype(np.float32)


class PersonDetector:
    """People in one square image of side `size`: infer(square BGR) -> (M, 5) x0, y0, x1, y1, score in its pixels."""

    MEAN = np.array([103.53, 116.28, 123.675], np.float32)  # NanoDet-Plus: BGR mean / std of ImageNet
    STD = np.array([57.375, 57.12, 58.395], np.float32)

    def __init__(self, model: str, kind: str = "nanodet", size: int = 320, score: float = 0.35, nms: float = 0.5, **_):
        if kind not in ("nanodet", "yolox"):
            raise ValueError(f"person.kind must be nanodet or yolox, got {kind}")
        if not os.path.isfile(model):
            raise FileNotFoundError(f"person detector model not found: {model}")
        self.kind, self.size, self.score, self.nms = kind, int(size), float(score), float(nms)
        self.net = cv2.dnn.readNetFromONNX(model)
        self.ms: list[float] = []

    def infer(self, sq: np.ndarray) -> np.ndarray:
        c0 = time.perf_counter()
        if sq.ndim == 2:
            sq = cv2.cvtColor(sq, cv2.COLOR_GRAY2BGR)
        if sq.shape[0] != self.size or sq.shape[1] != self.size:
            sq = cv2.resize(sq, (self.size, self.size), interpolation=cv2.INTER_LINEAR)
        x = sq.astype(np.float32)
        if self.kind == "nanodet":
            x = (x - self.MEAN) / self.STD
        self.net.setInput(np.ascontiguousarray(x.transpose(2, 0, 1)[None]))
        out = np.asarray(self.net.forward())
        b = (decode_nanodet if self.kind == "nanodet" else decode_yolox)(out, self.size, self.score)
        if len(b) > 1:
            xywh = np.column_stack([b[:, 0], b[:, 1], b[:, 2] - b[:, 0], b[:, 3] - b[:, 1]])
            b = b[np.asarray(cv2.dnn.NMSBoxes(xywh.tolist(), b[:, 4].tolist(), self.score, self.nms), int).ravel()]
        if len(self.ms) < 50000:
            self.ms.append((time.perf_counter() - c0) * 1000)
        return b


class DetectorChild:
    """PersonDetector.infer in a child process: `python ecps_person.py --serve ...`, one square image in, boxes out.

    The child sets its own CPU affinity and OpenCV thread count before the network is built, so the network's worker
    threads stay off the brain's cores, and its Python never competes with the control loop for the interpreter lock.
    A child that died or stopped answering is started again (at most every restart_s); meanwhile infer() raises.
    The child says "ready" (count -2) once the network is loaded and has run once; the first infer() waits up to
    start_s for that (Python and OpenCV start slowly from an SD card), later ones timeout_s for their answer.
    """

    READY = -2

    def __init__(self, model: str, kind: str = "nanodet", size: int = 320, score: float = 0.35, nms: float = 0.5,
                 cpus: str = "", threads: int = 1, timeout_s: float = 3.0, restart_s: float = 5.0, start_s: float = 30.0, **_):
        if not os.path.isfile(model):
            raise FileNotFoundError(f"person detector model not found: {model}")
        self.size, self.timeout, self.restart_s, self.start_s = int(size), float(timeout_s), float(restart_s), float(start_s)
        self._ready = False
        self.cmd = [sys.executable, os.path.abspath(__file__), "--serve", "--model", model, "--kind", kind, "--size", str(size),
                    "--score", str(score), "--nms", str(nms), "--cpus", cpus, "--threads", str(threads)]
        self.ms: list[float] = []
        self.restarts = -1
        self.p: subprocess.Popen | None = None
        self._last_start = -1e9
        self._start()

    def _start(self) -> None:
        self.close()
        self._last_start = time.monotonic()
        self._ready = False
        self.restarts += 1
        # the child imports this module as a script: give it the import paths this process found its modules on
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([p for p in sys.path if p] + [os.environ.get("PYTHONPATH", "")]).strip(os.pathsep))
        self.p = subprocess.Popen(self.cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0, env=env)

    def _read(self, n: int, deadline: float) -> bytes:
        import select

        buf = b""
        fd = self.p.stdout.fileno()
        while len(buf) < n:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([fd], [], [], left)[0]:
                raise TimeoutError("person detector child did not answer")
            chunk = os.read(fd, n - len(buf))
            if not chunk:
                raise ConnectionError("person detector child closed its output")
            buf += chunk
        return buf

    def infer(self, sq: np.ndarray) -> np.ndarray:
        if self.p is None or self.p.poll() is not None:
            if time.monotonic() - self._last_start < self.restart_s:
                raise ConnectionError("person detector child is not running")
            self._start()
        c0 = time.perf_counter()
        if sq.ndim == 2:
            sq = cv2.cvtColor(sq, cv2.COLOR_GRAY2BGR)
        if sq.shape[0] != self.size or sq.shape[1] != self.size:
            sq = cv2.resize(sq, (self.size, self.size), interpolation=cv2.INTER_LINEAR)
        try:
            if not self._ready:  # nothing is written before the child reads: a child stuck at start cannot block us
                (n,) = struct.unpack("<i", self._read(4, self._last_start + self.start_s))
                if n != self.READY:
                    raise ConnectionError(f"person detector child said {n} at start")
                self._ready = True
                c0 = time.perf_counter()
            self.p.stdin.write(np.ascontiguousarray(sq, np.uint8).tobytes())
            self.p.stdin.flush()
            deadline = time.monotonic() + self.timeout
            (n,) = struct.unpack("<i", self._read(4, deadline))
            b = np.frombuffer(self._read(20 * n, deadline), np.float32).reshape(n, 5).copy() if n > 0 else np.zeros((0, 5), np.float32)
        except (OSError, TimeoutError, ConnectionError):
            self.close()  # out of step with the child: the next call starts a new one
            raise
        if n < 0:
            raise RuntimeError("person detector child reported an error")
        if len(self.ms) < 50000:
            self.ms.append((time.perf_counter() - c0) * 1000)
        return b

    def close(self) -> None:
        if self.p is not None:
            try:
                self.p.kill()
                self.p.wait(timeout=2)
            except Exception:  # noqa: BLE001 - shutting down
                pass
            self.p = None


def _serve(argv: list[str]) -> int:
    """Child process of DetectorChild: size * size * 3 bytes in (BGR), int32 count + count * 5 float32 out."""
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--kind", default="nanodet")
    ap.add_argument("--size", type=int, default=320)
    ap.add_argument("--score", type=float, default=0.35)
    ap.add_argument("--nms", type=float, default=0.5)
    ap.add_argument("--cpus", default="")
    ap.add_argument("--threads", type=int, default=1)
    a = ap.parse_args(argv)
    if a.cpus and hasattr(os, "sched_setaffinity"):
        cpus = set()
        for part in a.cpus.split(","):
            lo, _, hi = part.partition("-")
            cpus.update(range(int(lo), int(hi or lo) + 1))
        try:
            os.sched_setaffinity(0, cpus)
        except OSError as e:
            print(f"ecps_person child: affinity {a.cpus}: {e}", file=sys.stderr, flush=True)
    cv2.setNumThreads(max(1, a.threads))
    det = PersonDetector(a.model, a.kind, a.size, a.score, a.nms)
    fin, fout, n = sys.stdin.buffer, sys.stdout.buffer, a.size * a.size * 3
    det.infer(np.zeros((a.size, a.size, 3), np.uint8))  # the first run allocates: not on a flight frame
    det.ms.clear()
    fout.write(struct.pack("<i", DetectorChild.READY))
    fout.flush()
    while True:
        buf = fin.read(n)
        if len(buf) < n:
            return 0  # the parent closed the pipe
        try:
            b = det.infer(np.frombuffer(buf, np.uint8).reshape(a.size, a.size, 3))
            fout.write(struct.pack("<i", len(b)) + np.ascontiguousarray(b, np.float32).tobytes())
        except Exception as e:  # noqa: BLE001 - tell the parent, keep serving
            print(f"ecps_person child: {type(e).__name__}: {e}", file=sys.stderr, flush=True)
            fout.write(struct.pack("<i", -1))
        fout.flush()


# ------------------------------------------------------------------------------------------------------ windows
def take_window(img: np.ndarray, x0: int, y0: int, side: int, size: int) -> np.ndarray:
    """The square (x0, y0, side) of the frame as a size x size image; parts outside the frame are gray."""
    h, w = img.shape[:2]
    xa, ya, xb, yb = max(0, x0), max(0, y0), min(w, x0 + side), min(h, y0 + side)
    crop = img[ya:yb, xa:xb]
    if xb - xa != side or yb - ya != side:
        full = np.full((side, side) + img.shape[2:], PAD, img.dtype)
        full[ya - y0:yb - y0, xa - x0:xb - x0] = crop
        crop = full
    if side == size:
        return crop
    return cv2.resize(crop, (size, size), interpolation=cv2.INTER_AREA if side > size else cv2.INTER_LINEAR)


def search_windows(w: int, h: int, horizon: float, band: int) -> list[tuple[int, int, int]]:
    """The whole frame (a square of the longer side, padded), then squares of side `band` along the horizon."""
    out = [(0, 0, max(w, h))]
    band = min(band, h, w)
    y0 = int(min(max(0, round(horizon - band / 2)), h - band))
    n = max(1, math.ceil((w - band) / (band * 0.85)) + 1)  # neighbours overlap by at least 15 %
    for i in range(n):
        out.append((int(round(i * (w - band) / max(1, n - 1))), y0, band))
    return out


def hint_window(w: int, h: int, u: float, v: float, hpx: float, zoom: float, min_side: int) -> tuple[int, int, int]:
    """A square around an expected person (centre u, v; hpx tall), `zoom` times their height, kept inside the frame."""
    side = int(min(max(min_side, zoom * hpx), max(w, h)))
    if side > min(w, h):
        return 0, 0, max(w, h)
    return int(min(max(0, round(u - side / 2)), w - side)), int(min(max(0, round(v - side / 2)), h - side)), side


# ------------------------------------------------------------------------------------------------------- thread
class PersonThread:
    """Detector on its own thread: latest_all() -> (list of PersonObs of the last frame, that frame's stamp).

    step(img, stamp) does one frame and is what the simulators and the tests call inline. alt_m (camera above the
    ground, set by PersonFollow each tick) feeds the range rules that need it.
    """

    def __init__(self, grab, detector, lens: Lens | None = None, hz: float = 5.0, cpus: str = "", band: int = 240,
                 zoom: float = 2.0, min_side: int = 160, hint_s: float = 0.6, miss_n: int = 2, wide_every: int = 3,
                 height_m: float = 1.7, shoulder_m: float = 0.45, min_px: float = 14.0, feet_deg: float = 12.0, **_):
        self.grab, self.detector, self.lens = grab, detector, lens or Lens()
        self.feet_deg = float(feet_deg)  # person_range(): how steeply the feet must be seen for the feet rule to count
        self.hz, self.cpus, self.band, self.zoom, self.min_side = float(hz), cpus, int(band), float(zoom), int(min_side)
        self.hint_s, self.miss_n, self.min_px, self.wide_every = float(hint_s), int(miss_n), float(min_px), max(2, int(wide_every))
        self.height_m, self.shoulder_m = float(height_m), float(shoulder_m)
        self.alt_m: float | None = None
        self.obs: list[PersonObs] = []
        self.stamp = 0.0
        self.window: tuple[int, int, int] | None = None  # of the last frame (x0, y0, side)
        self.frames = self.hits = self.errors = self.hinted = 0
        self.det_ms: list[float] = []
        self.status = "init"
        self._hint: tuple[float, float, float, float] | None = None  # bearing, top, bottom (deg, body frame), monotonic
        self.wide = True  # the last frame's window was the whole frame
        self._miss = 0
        self._cycle = 0
        self._k = 0
        self._force_wide = False
        self._last_frame = 0.0
        self._stop = threading.Event()
        self._th: threading.Thread | None = None

    # ------------------------------------------------------------------ interface of a target source
    def latest_all(self):
        return self.obs, self.stamp

    def latest(self):
        """(the nearest person of the last frame or None, stamp): what a marker source's latest() is to the console."""
        o = [p for p in self.obs if p.range_m is not None]
        return (min(o, key=lambda p: p.range_m) if o else (self.obs[0] if self.obs else None)), self.stamp

    def hint(self, bearing_deg: float, top_deg: float, bot_deg: float, now: float | None = None) -> None:
        """Where a person is expected in the next frame (body frame): the detector looks there."""
        self._hint = (float(bearing_deg), float(top_deg), float(bot_deg), time.monotonic() if now is None else now)

    def no_hint(self) -> None:
        self._hint = None

    # ------------------------------------------------------------------ one frame
    def _pick(self, w: int, h: int, stamp: float) -> tuple[tuple[int, int, int], bool]:
        hn = self._hint
        wins = search_windows(w, h, self.lens.horizon_row(w, h), self.band)
        if hn is None or stamp - hn[3] > self.hint_s:
            self._cycle = (self._cycle + 1) % len(wins)
            self._k = 0
            return wins[self._cycle], False
        self._k += 1
        if self._force_wide:
            self._force_wide, self._cycle = False, 0
            return wins[0], False
        if self._k % self.wide_every:
            b = math.radians(hn[0])
            top, bot = self.lens.pixel(b, math.radians(hn[1]), w, h), self.lens.pixel(b, math.radians(hn[2]), w, h)
            if top is not None and bot is not None and -0.2 * w < top[0] < 1.2 * w:
                u, v = (top[0] + bot[0]) / 2, (top[1] + bot[1]) / 2
                return hint_window(w, h, u, v, abs(bot[1] - top[1]), self.zoom, self.min_side), True
        # every wide_every-th frame, and when the expected place is out of view: the whole frame, so that anybody near
        # is seen; once the person has been missing from their window miss_n times, the horizon windows take turns too
        self._cycle = (self._cycle + 1) % len(wins) if self._miss >= self.miss_n else 0
        return wins[self._cycle], False

    def step(self, img: np.ndarray, stamp: float) -> list[PersonObs]:
        h, w = img.shape[:2]
        win, hinted = self._pick(w, h, stamp)
        x0, y0, side = win
        size = self.detector.size
        self.window = win
        boxes = self.detector.infer(take_window(img, x0, y0, side, size))
        k = side / size
        obs: list[PersonObs] = []
        for bx0, by0, bx1, by1, sc in np.asarray(boxes, float).reshape(-1, 5):
            wcut = ("l" if bx0 < 2 else "") + ("t" if by0 < 2 else "") + ("r" if bx1 > size - 2 else "") + ("b" if by1 > size - 2 else "")
            fx0, fy0, fx1, fy1 = x0 + bx0 * k, y0 + by0 * k, x0 + bx1 * k, y0 + by1 * k
            cut = ("l" if fx0 < 2 else "") + ("t" if fy0 < 2 else "") + ("r" if fx1 > w - 2 else "") + ("b" if fy1 > h - 2 else "")
            fx0, fy0, fx1, fy1 = max(0.0, fx0), max(0.0, fy0), min(float(w), fx1), min(float(h), fy1)
            if fy1 - fy0 < self.min_px or fx1 - fx0 < 3:
                continue
            xc, yc = (fx0 + fx1) / 2, (fy0 + fy1) / 2
            bearing = self.lens.ray(xc, yc, w, h)[0]
            top, bot = self.lens.ray(xc, fy0, w, h)[1], self.lens.ray(xc, fy1, w, h)[1]
            width = _wrap(self.lens.ray(fx1, yc, w, h)[0] - self.lens.ray(fx0, yc, w, h)[0])
            o = PersonObs(stamp, math.degrees(bearing), math.degrees(top), math.degrees(bot), math.degrees(width), float(sc),
                          (fx0 / w, fy0 / h, fx1 / w, fy1 / h), cut, "".join(c for c in wcut if c not in cut),
                          torso_feat(img, fx0, fy0, fx1, fy1))
            o.range_m, o.how, o.ground_m = person_range(o, self.alt_m, self.height_m, self.shoulder_m, feet_deg=self.feet_deg)
            o.max_m = person_max_range(o, self.height_m)
            obs.append(o)
        obs.sort(key=lambda p: -p.score)
        self._miss = 0 if obs else self._miss + hinted  # frames in a row with the expected person's window empty
        # the window was sized for a person farther away than the one in it (its top or bottom edge cuts the box):
        # the next frame is the whole one, where their full height gives the distance
        self._force_wide = hinted and any("t" in o.wcut or "b" in o.wcut for o in obs)
        self.frames += 1
        self.hits += bool(obs)
        self.hinted += hinted
        self.wide = side >= max(w, h)
        self.obs, self.stamp = obs, stamp
        return obs

    # ------------------------------------------------------------------ thread
    def start(self) -> "PersonThread":
        self._th = threading.Thread(target=self._run, name="person", daemon=True)
        self._th.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        if self._th is not None:
            self._th.join(timeout=2)
        if hasattr(self.detector, "close"):
            self.detector.close()

    def _run(self) -> None:
        if self.cpus and hasattr(os, "sched_setaffinity"):  # this thread only (Linux: pid 0 = the calling thread)
            cpus = set()
            for part in self.cpus.split(","):
                lo, _, hi = part.partition("-")
                cpus.update(range(int(lo), int(hi or lo) + 1))
            try:
                os.sched_setaffinity(0, cpus)
            except OSError as e:
                self.status = f"affinity {self.cpus}: {e}"
        nxt = time.monotonic()
        self.status = "running" if self.status == "init" else self.status
        while not self._stop.is_set():
            nxt += 1.0 / self.hz
            self._stop.wait(max(0.0, nxt - time.monotonic()))
            nxt = max(nxt, time.monotonic() - 1.0 / self.hz)  # no burst after a stall
            try:
                img, stamp = self.grab()
            except Exception:  # noqa: BLE001 - a camera hiccup: count, keep going
                self.errors += 1
                continue
            if img is None or stamp <= self._last_frame:
                continue
            self._last_frame = stamp
            c0 = time.perf_counter()
            try:
                self.step(img, stamp)
                self.status = "running"
            except Exception as e:  # noqa: BLE001 - detector trouble: nobody is seen, the layer goes to LOST / SEARCH
                self.errors += 1
                self.status = f"{type(e).__name__}: {e}"[:60]
                self.obs, self.stamp = [], stamp
                continue
            if len(self.det_ms) < 50000:
                self.det_ms.append((time.perf_counter() - c0) * 1000)


def make_detector(cfg: dict):
    """PersonDetector in this process, or DetectorChild when person.process is true (the companion on the Pi)."""
    c = dict(cfg)
    c["model"] = os.path.expanduser(str(c.get("model", "")))
    return DetectorChild(**c) if c.get("process") else PersonDetector(**c)


# -------------------------------------------------------------------------------------------------- pilot layer
class PersonFollow(TargetTrack):
    """EcpsPilot.target for people (states and safety rules in the module text). Source: a PersonThread, or anything
    with latest_all() -> (list of PersonObs, stamp) and optionally hint() / no_hint() / alt_m."""

    kind = "person"

    def __init__(self, cfg: dict | None = None):
        c = dict(cfg or {})
        super().__init__({"standoff_m": 2.0, "search_s": 40.0, "lost_s": 1.2, "max_age_s": 0.8, "min_range_m": 0.4, "max_range_m": 9.0,
                          "fence_margin_m": 0.4, "escape_trust_deg": 0.0, "face_gain": 1.5, "hold_gain": 0.8,
                          "hold_deadband_m": 0.2, "hold_resume_m": 0.35, **c})
        self.standoff = max(MIN_STANDOFF_M, self.standoff)
        self.min_score = float(c.get("min_score", 0.35))
        self.lock_score = float(c.get("lock_score", 0.5))  # a person must be this clear to become the one to follow
        self.lock_n, self.lock_s = int(c.get("lock_n", 4)), float(c.get("lock_s", 2.0))
        self.lock_miss = int(c.get("lock_miss", 2))  # frames in a row without the candidate: dropped
        self.lock_gate_deg, self.lock_gate_m = float(c.get("lock_gate_deg", 5.0)), float(c.get("lock_gate_m", 0.3))
        self.shield_deg = float(c.get("shield_deg", 50.0))  # anyone this far off the nose or less counts as ahead
        self.gate_deg = float(c.get("gate_deg", 4.0))  # bearing gate: this, plus what gate_m sideways is at their distance
        self.gate_m, self.gate_lat_mps = float(c.get("gate_m", 0.4)), float(c.get("gate_lat_mps", 1.2))  # ... growing with time
        self.gate_ratio = float(c.get("gate_ratio", 1.4))  # SEARCH: a candidate's distance from frame to frame, either way
        # FOLLOW: measured against expected distance, gate_r of it + gate_r_m. Somebody who walks past in front of the
        # followed person is nearer by more than that and is not taken for them; only after occl_s without a match
        # is anyone near the expected bearing accepted again (the person may have come much closer meanwhile)
        self.gate_r, self.gate_r_m, self.occl_s = float(c.get("gate_r", 0.25)), float(c.get("gate_r_m", 0.2)), float(c.get("occl_s", 2.0))
        self.shield_s = float(c.get("shield_s", 2.0))  # somebody seen ahead counts this long after the last sighting
        self.gate_close_mps = float(c.get("gate_close_mps", 1.4))  # FOLLOW without colour: how fast the nearer gate opens
        # FOLLOW with somebody else in front: a second person seen within front_deg of the followed one's direction and
        # nearer than them by more than front_gate of the distance (front_gate_m at least) is "in front" for front_s.
        # Meanwhile a box whose distance is closer to that person's last reading than to the followed person's last
        # reading is not taken for the followed person, whatever its colour. Where two people overlap in the picture
        # the network gives ONE box, at the front person's distance and with both people's colours: the gates above
        # let it in, the estimate moved onto the front person and stayed (Gazebo 12-06: in every flight in which
        # somebody crossed 0.9 m in front at 5 Hz). The test is between two readings, not against the estimate: a
        # one-sided gate on the estimate lets the far readings in and keeps the near ones out, and the estimate
        # walks away from the person. A box whose colour is clearly the followed person's (front_sim; the one box around
        # two people has 0.5 of it in Gazebo, the followed person alone 0.8 to 1.0) is taken at any distance
        self.front_deg, self.front_s = float(c.get("front_deg", 30.0)), float(c.get("front_s", 1.5))
        self.front_gate, self.front_gate_m = float(c.get("front_gate", 0.12)), float(c.get("front_gate_m", 0.2))
        self.front_sim = float(c.get("front_sim", 0.75))
        self.close_mps = float(c.get("ahead_close_mps", 0.8))  # ... and may have walked this fast since, any way,
        self.close_s = float(c.get("ahead_close_s", 0.6))  # for this long at most (see _keep_off)
        # a detector slower than this (seconds per frame) only lets the drone turn to people and back off from them:
        # no flying toward anyone. Monte Carlo (experiments/person_follow_20261206/sim): at 5 Hz the drone advanced on
        # a person within 1.5 m in 1 % of the flights, at 3 Hz in 6 %, at 2 Hz in 18 %, at 1 Hz in 30 %
        self.slow_s = float(c.get("slow_s", 0.4))
        self.min_sim = float(c.get("min_sim", 0.25))  # colour overlap below this: not the followed person (colour frames)
        self.w_feat = float(c.get("feat_weight", 1.0))
        self.reacq_sim = float(c.get("reacquire_sim", 0.5))  # LOST: colour overlap a candidate needs (colour frames)
        self.reacquire_s = float(c.get("reacquire_s", 4.0))
        self.coast_s = float(c.get("coast_s", 1.5))  # the prediction moves on with the last velocity this long
        self.a_los, self.a_perp = float(c.get("alpha_los", 0.5)), float(c.get("alpha_perp", 0.6))
        self.b_los, self.b_perp = float(c.get("beta_los", 0.2)), float(c.get("beta_perp", 0.2))
        self.v_max = float(c.get("person_v_max", 2.0))
        self.follow_max, self.back_max = float(c.get("follow_max", 0.5)), float(c.get("back_max", 0.3))
        self.face_fwd = math.radians(float(c.get("face_fwd_deg", 35.0)))  # forward / back only while facing the person
        self.yaw_full_dps = float(c.get("yaw_full_dps", 60.0))  # yaw rate at yaw command 1 (for the lead term)
        self.lead = bool(c.get("lead", True))
        # the lead term is the estimate's speed across the line of sight divided by the distance: inside 1 m a wrong
        # speed of 0.5 m/s is 30 to 70 deg/s of turn. And the speed is wrong there: a person that near and off to the
        # side does not fit the frame, the box is cut at the frame's edge, its centre reads up to 25 deg toward the
        # middle, and the estimate jumps there. Gazebo 12-06 (3 Hz, after an escape of the brain had turned the drone
        # 60 deg off a person 0.6 m away): the lead term outweighed the facing term and turned the drone the wrong way
        # until the person was out of the frame. None of it nearer than lead_min_m, all of it from lead_full_m, and
        # never more than lead_max of the yaw command (lead_min_m 0, lead_full_m 0, lead_max 9: as it was)
        self.lead_min_m, self.lead_full_m = float(c.get("lead_min_m", 1.0)), float(c.get("lead_full_m", 1.5))
        self.lead_max = float(c.get("lead_max", 0.7))
        # a box cut by the left or the right edge of the frame (or of the detector's window) shows a part of the person:
        # its centre is nearer the middle of the frame than theirs, by half a shoulder width at most (see _match). 0: off
        self.side_cut_m = float(c.get("side_cut_m", 0.225))
        self.reacq_anchor = bool(c.get("reacq_anchor", True))  # matched again after occl_s: the estimate goes to the reading (see _match)
        self.near_m = float(c.get("near_m", 1.2))  # a person nearer than this is reported
        self.range_shield = bool(c.get("range_shield", True))
        self.person_m = float(c.get("person_m", 1.5))
        self.height_m = float(c.get("height_m", 1.7))
        self.cam_up = float(c.get("camera_up_m", 0.0))  # camera above the altitude reference
        self.vel = (0.0, 0.0)
        self.seen_n = 0  # people in the last frame used
        self.locks = 0
        self._locked = False
        self._est_t = 0.0
        self._cand: dict | None = None
        self._tmpl: np.ndarray | None = None
        self._search_dir = 1.0
        self._near = False
        self._ahead: list[tuple[float, float, float]] = []  # people seen lately: north, east (map), frame time
        self._frame_people: list[tuple[float, float, float]] = []
        self._r_t = 0.0  # frame time of the followed person's last measured distance
        self._front_t = -1e9  # frame time of the last sighting of somebody else in front of the followed person
        self._front_r = 0.0  # ... and their distance in it
        self._far: tuple[float, float] | None = None  # stamp and range of a pending far-side match
        self._lock_r: float | None = None  # the followed person's last distance reading
        self._xy: tuple[float, float] | None = None  # the drone's place at the last update
        self._fix_ne: tuple[float, float] | None = None  # the estimate at the last match
        self._wide0: int | None = None  # the source's own wide_every (see _send_hint)
        self._period = 0.2  # the detector's frame interval, smoothed: the timing rules stretch with a slow detector
        self._seen_stamp = 0.0

    # ------------------------------------------------------------------ control from the console / tests
    def start(self, t: float = 0.0) -> None:
        self._unlock()
        self._ahead = []
        self._frame_people = []
        self._search_dir = 1.0
        super().start(t)

    def stop(self, t: float = 0.0, pilot=None) -> None:
        super().stop(t, pilot)
        self._unlock()
        if hasattr(self.source, "no_hint"):
            self.source.no_hint()

    def _unlock(self) -> None:
        self.est, self.vel, self.goal, self.last_det = None, (0.0, 0.0), None, None
        self._locked, self._cand, self._tmpl, self._holding_still, self._near = False, None, None, False, False
        self._front_t, self._lock_r, self._fix_ne = -1e9, None, None
        self._far = None

    def console_det(self, now: float | None = None) -> PersonObs | None:
        """The followed person's last observation while it is fresh (the console's "seen" line and box)."""
        d = self.last_det
        now = time.monotonic() if now is None else now
        return d if d is not None and self._locked and now - d.stamp < 1.0 else None

    # ------------------------------------------------------------------ estimate
    def _coast(self, tm: float) -> tuple[float, float, bool]:
        """Where the followed person is expected at tm: the last estimate moved on with the last velocity, for coast_s
        at most -> (north, east, stopped short of the drone)."""
        dt = min(max(0.0, tm - self._est_t), self.coast_s)
        en, ee = self.est
        dn, de = self.vel[0] * dt, self.vel[1] * dt
        go = full = math.hypot(dn, de)
        if self._xy is not None and go > 1e-6:
            # a person who was walking at the drone when last seen has not walked through it: the prediction stops
            # min_range short of the drone on its way. Gazebo 12-06: a person walked up to 0.6 m and stopped, the
            # prediction went on at 0.8 m/s through the drone's own place, no box matched it any more, and the drone
            # turned its back on the person standing in front of it (4 of 11 approach flights)
            un, ue = dn / go, de / go
            b = (self._xy[0] - en) * un + (self._xy[1] - ee) * ue  # along the way: where it passes the drone
            c = (self._xy[0] - en) ** 2 + (self._xy[1] - ee) ** 2 - self.min_range ** 2
            if c <= 0.0:
                go = 0.0  # already that near
            elif b > 0.0 and b * b - c > 0.0:
                go = min(go, b - math.sqrt(b * b - c))
            dn, de = un * go, ue * go
        return en + dn, ee + de, go < full - 1e-6

    def _predict(self, tm: float) -> tuple[float, float]:
        return self._coast(tm)[:2]

    def _fix(self, now_mono: float) -> bool:
        """Match the newest frame's people to the lock (or build one); True when the followed person was seen in it."""
        src = self.source
        if src is None:
            return False
        obs, stamp = src.latest_all()
        if stamp > self._seen_stamp:  # the detector's pace, from every frame it gives (used or too old to use)
            if 0.0 < self._seen_stamp and stamp - self._seen_stamp < 3.0:
                self._period += 0.3 * (stamp - self._seen_stamp - self._period)
            self._seen_stamp = stamp
        if stamp <= self._used_stamp or now_mono - stamp > max(self.max_age, 2.0 * self._period):
            return False
        self._used_stamp = stamp
        p = self._pose_at(stamp)
        if p is None:
            return False
        _, x, y, yaw, _alt = p
        seen = []
        for o in obs:
            if o.score < self.min_score or (o.range_m is not None and o.range_m > self.max_range):
                continue
            seen.append((o, math.radians(yaw + o.bearing_deg), None if o.range_m is None else max(self.min_range, o.range_m)))
        self.seen_n = len(seen)
        # everybody seen near, followed or not, is remembered at their place on the map for shield_s: _keep_off()
        # works from that. A frame in which somebody is not seen (a miss, a window around someone else) does not
        # clear them; a new sighting with a distance replaces an old one at the same place. No distance rule
        # applied (box cut by the edges): the upper bound max_m stands in, so a person too near to frame still
        # counts; a bound only adds (the window around the followed person shows a slice of a bystander, and what
        # that slice allows is farther than where the whole frame put them)
        keep = [a for a in self._ahead if stamp - a[2] < self.shield_s]
        self._frame_people = []
        for o, wb, r in seen:
            rb = r if r is not None else (None if o.max_m is None else max(self.min_range, o.max_m))
            if rb is None or rb > self.standoff + 1.5:
                continue
            pn, pe = x + rb * math.cos(wb), y + rb * math.sin(wb)
            self._frame_people.append((pn, pe, stamp))
            if r is not None:
                keep = [a for a in keep if math.hypot(a[0] - pn, a[1] - pe) > 0.7]
            keep.append((pn, pe, stamp))
        self._ahead = keep[-24:]
        return self._match(seen, x, y, stamp) if self._locked else self._acquire(seen, x, y, stamp)

    def shield_directions(self, tel) -> tuple[tuple[float, float], ...]:
        """Body-frame directions to nearby tracks and ranged boxes, including during escapes."""
        if not self.active or not self.range_shield or self.person_m <= 0:
            return ()
        x, y, yaw = tel.x_m, tel.y_m, tel.yaw_deg
        if x is None or y is None or yaw is None:
            return ()
        now = tel.t if getattr(tel, "t", None) is not None else time.monotonic()
        # Keep every box in the latest frame even if two nearby detections merged in _ahead.
        points = {(n, e): None for n, e, stamp in (*self._ahead, *self._frame_people)
                  if now - stamp <= self.shield_s}
        if self._locked and self.est is not None:
            points[self._predict(now)] = None
        h = math.radians(yaw)
        ch, sh = math.cos(h), math.sin(h)
        directions = []
        for n, e in points:
            dx, dy = n - x, e - y
            dist = math.hypot(dx, dy)
            if dist == 0.0:
                return ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0))
            if dist <= self.person_m:
                directions.append(((dx * ch + dy * sh) / dist, (dy * ch - dx * sh) / dist))
        return tuple(directions)

    def _keep_off(self, pilot, tel, now: float, fwd: float, note: str) -> tuple[float, str, bool]:
        """The rule for people ahead, in every state: -> (forward command, note, somebody is in the way). A person
        seen `age` seconds ago may have walked close_mps * age since, any way: they are somewhere in a circle of
        that radius around where they were seen, and the rule takes the point of it nearest to the drone's nose
        (the drone's own motion since is in the pose). The circle stops growing after close_s: a person standing
        at the standoff who is missed for a second must not make the drone back away. Nearer than near_m and within 45 deg of the nose: back off.
        Nearer than standoff_m - 0.2 m and within shield_deg: no forward motion. Never farther out than the fence
        margin."""
        x, y, yaw = tel.x_m, tel.y_m, math.radians(tel.yaw_deg)
        near = block = False
        for n, e, st in self._ahead:
            age = now - st
            if age > self.shield_s:
                continue
            d = math.hypot(n - x, e - y)
            walked = self.close_mps * min(max(0.0, age), self.close_s)
            off = abs(_wrap(math.atan2(e - y, n - x) - yaw)) - math.asin(min(1.0, walked / d)) if d > 0.15 else 0.0
            d -= walked
            near = near or (d < self.near_m and off <= math.radians(45.0))
            block = block or (d < self.standoff - 0.2 and off <= math.radians(self.shield_deg))
        if near:
            fwd, note = min(fwd, -self.back_max), "person: backing off"
        elif block and fwd > 0.0:
            fwd, note = 0.0, "person: someone ahead"
        rmax = pilot.safety.fence - self.fence_margin
        out = x * math.cos(yaw) + y * math.sin(yaw)  # > 0: the nose points away from the take-off point
        if rmax > 0 and math.hypot(x, y) >= rmax and fwd * out > 0:
            fwd = 0.0  # at the fence margin already: not farther out, forward or backward
        return fwd, note, near or block

    def _acquire(self, seen: list, x: float, y: float, stamp: float) -> bool:
        c = self._cand
        if c is not None and stamp - c["t0"] > max(self.lock_s, (self.lock_n + 1.5) * self._period):
            c = self._cand = None  # not confirmed in time: start over
        if c is None:
            good = [g for g in seen if g[2] is not None and g[0].score >= self.lock_score]
            if good:
                o, wb, r = min(good, key=lambda g: g[2])  # the nearest person
                self._cand = {"n": x + r * math.cos(wb), "e": y + r * math.sin(wb), "hits": 1, "miss": 0, "t0": stamp, "feat": o.feat}
            return False
        cb, cr = math.atan2(c["e"] - y, c["n"] - x), max(1e-3, math.hypot(c["n"] - x, c["e"] - y))
        gb = math.radians(self.lock_gate_deg) + math.atan(self.lock_gate_m / cr)
        m = [(abs(_wrap(wb - cb)), o, wb, r) for o, wb, r in seen
             if r is not None and abs(_wrap(wb - cb)) < gb and abs(math.log(r / cr)) < math.log(self.gate_ratio)]
        if not m:
            c["miss"] += 1
            if c["miss"] >= self.lock_miss:
                self._cand = None  # a box that does not come back at its place was not a person
            return False
        c["miss"] = 0
        _, o, wb, r = min(m, key=lambda g: g[0])
        c["n"] += 0.5 * (x + r * math.cos(wb) - c["n"])
        c["e"] += 0.5 * (y + r * math.sin(wb) - c["e"])
        c["hits"] += 1
        c["feat"] = o.feat if o.feat is not None else c["feat"]
        if c["hits"] < self.lock_n:
            return False
        self.est, self.vel, self._est_t, self._r_t, self._tmpl = (c["n"], c["e"]), (0.0, 0.0), stamp, stamp, c["feat"]
        self._lock_r, self._fix_ne = o.range_m, self.est
        self._locked, self._cand = True, None
        self.locks += 1
        o.track = self.locks
        self.last_det = o
        self.fixes += 1
        return True

    def _match(self, seen: list, x: float, y: float, stamp: float) -> bool:
        dt = max(0.0, stamp - self._est_t)
        pn, pe = self._predict(stamp)
        er, eb = max(1e-3, math.hypot(pn - x, pe - y)), math.atan2(pe - y, pn - x)
        gb = min(math.radians(70.0), math.radians(self.gate_deg) + math.atan((self.gate_m + self.gate_lat_mps * dt) / er))
        gr = self.gate_r * er + self.gate_r_m
        if dt > self.occl_s:
            gr = max(gr, 0.6 * er + 1.0)
        # nearer than expected: the followed person may have walked this way while they were matched by bearing only
        # (their window cut the box, so no frame gave a distance). Without colour, the gate opens with the time
        # spent so, at the speed a person walks; time without any match does not open it (somebody passing in front
        # hides the followed person and is not them). With colour the signature says who it is and the distance
        # may be anything nearer
        gn = gr + self.gate_close_mps * max(0.0, self._est_t - self._r_t)
        # the prediction has walked the person this much nearer (> 0) or farther since the last match. They may have
        # stopped anywhere on the way: the gate on that side reaches back to where they were matched. Without it a
        # person who walks up to the drone and stops is read 0.3 m behind the prediction and never matches again
        # (Gazebo 12-06, see _coast)
        back = math.hypot(self._fix_ne[0] - x, self._fix_ne[1] - y) - er if self._fix_ne is not None else 0.0
        front = self._lock_r is not None and stamp - self._front_t < self.front_s and dt <= self.occl_s
        # A top-cut feet reading can be 30–40% short. As the person walks away, either rule can step
        # beyond the far gate. Confirm the correction on two consecutive frames with one aligned box.
        last = self.last_det
        walkoff = (self.state == "FOLLOW" and len(seen) == 1 and last is not None
                   and last.how == "feet" and "t" in last.cut)
        best = far = None
        for o, wb, r in seen:
            if r is None and o.max_m is not None and o.max_m < er:
                r = max(self.min_range, o.max_m)  # cut by the edges: not farther than this, which is news already
            db = abs(_wrap(wb - eb))
            lr = r - er if r is not None else 0.0
            s = feat_sim(o.feat, self._tmpl)
            if s is not None and s < (self.reacq_sim if self.state == "LOST" else self.min_sim):
                continue  # somebody else where the followed person is expected (walking past in front of them)
            g = gr if lr >= 0.0 else (max(gn, 0.6 * er + 0.5) if s is not None else gn)
            if lr * back > 0.0:
                g += abs(back)
            if (front and o.range_m is not None and (s is None or s < self.front_sim)
                    and abs(o.range_m - self._front_r) < abs(o.range_m - self._lock_r)):
                continue  # the person in front, or one box around both
            if db > gb or abs(lr) > g:
                if walkoff and lr > g and db <= min(gb, math.radians(6.0)) and s is not None and s >= 0.5:
                    far = (0.0, o, wb, r, s)
                continue
            cost = (db / gb) ** 2 + (lr / g) ** 2 + (self.w_feat * (1.0 - s) if s is not None else 0.0)
            if best is None or cost < best[0]:
                best = (cost, o, wb, r, s)
        anchored = False
        if far is not None and self._far is not None:
            prev_t, prev_r = self._far
            # The detector can skip an interval without delivering a frame.
            if 0.0 < stamp - prev_t <= 2.1 * self._period and far[3] >= prev_r - 0.3:
                best, anchored = far, True
        self._far = (stamp, far[3]) if far is not None and not anchored else None
        # matched again after occl_s without a match (out of view in an escape, hidden): the estimate is that old, and
        # the person may have walked anywhere in the time. Taken only partly (alpha_los), the estimate stayed short of
        # a person who had walked off, the narrow gate of the next frames rejected every box, and the lock was lost
        # again (Gazebo 12-07: read 2.1 to 3.0 m, estimate held at 1.26 m, LOST, a search of 21 s)
        if self.reacq_anchor and best is not None and best[1].range_m is not None and dt > self.occl_s:  # a reading, not a bound
            anchored = True
        if best is not None and best[1].range_m is not None:
            measured_range = best[1].range_m
            self._lock_r = measured_range if anchored or self._lock_r is None else 0.5 * (self._lock_r + measured_range)
        # somebody else near the followed person's direction and clearly nearer than them
        if self._lock_r is not None:
            gf, near = max(self.front_gate_m, self.front_gate * self._lock_r), None
            for o, wb, r in seen:
                if (best is None or o is not best[1]) and o.range_m is not None and o.range_m < self._lock_r - gf:
                    db = abs(_wrap(wb - eb))
                    if db < math.radians(self.front_deg) and (near is None or db < near[0]):
                        near = (db, o.range_m)
            if near is not None:
                self._front_t, self._front_r = stamp, near[1]
        if best is None:
            return False
        _, o, wb, r, s = best
        if o.range_m is not None:
            self._r_t = stamp
        ln, le = math.cos(wb), math.sin(wb)  # along the line of sight; across it: (-le, ln)
        ru = er if r is None else r
        rn, re = x + ru * ln - pn, y + ru * le - pe
        a, c = rn * ln + re * le, -rn * le + re * ln
        # a box cut by one side edge: the person reaches past that edge, and their centre is on that side of the box's
        # centre by up to side_cut_m. So the box says "not nearer the middle than this", not "here": a prediction
        # within that band stands, one outside it is moved to the band's edge. Read as "here", the estimate jumped
        # toward the middle of the frame whenever the camera turned off a near person (the box of somebody 0.6 m away
        # read 10 to 19 deg toward the middle, Gazebo 12-06), and that jump was taken for a walk across: the lead
        # term and the coasted prediction then turned the drone the wrong way
        side = [e for e in "lr" if e in o.cut + o.wcut]
        if len(side) == 1 and self.side_cut_m > 0.0:
            c = min(0.0, c + self.side_cut_m) if side[0] == "r" and c < 0.0 else max(0.0, c - self.side_cut_m) if side[0] == "l" and c > 0.0 else c
        ka = 0.0 if r is None else (1.0 if anchored else self.a_los)  # no distance in this frame: the bearing still counts
        self.est = (pn + ka * a * ln - self.a_perp * c * le, pe + ka * a * le + self.a_perp * c * ln)
        if dt > 0.05:
            # The range correction reflects a measurement bias and carries no speed information.
            ga, gc = (0.0 if r is None or anchored else self.b_los / dt), self.b_perp / dt
            vn, ve = self.vel[0] + ga * a * ln - gc * c * le, self.vel[1] + ga * a * le + gc * c * ln
            v = math.hypot(vn, ve)
            k = self.v_max / v if v > self.v_max else 1.0
            self.vel = (vn * k, ve * k)
        self._est_t, self._fix_ne = stamp, self.est
        if o.feat is not None and (s is None or s > 0.4):
            self._tmpl = o.feat if self._tmpl is None else 0.9 * self._tmpl + 0.1 * o.feat
        o.track = self.locks
        self.last_det = o
        self.fixes += 1
        return True

    def _send_hint(self, tel, now: float) -> None:
        src = self.source
        if not hasattr(src, "hint"):
            return
        if self._locked:
            n, e = self._predict(now)
        elif self._cand is not None:
            n, e = self._cand["n"], self._cand["e"]
        else:
            src.no_hint()
            return
        if hasattr(src, "wide_every"):
            # somebody else near the drone: every second frame is the whole one (they are only seen there), not
            # every third. A bystander missed in two whole frames would otherwise be forgotten while still there
            if self._wide0 is None:
                self._wide0 = src.wide_every
            crowd = any(math.hypot(a[0] - tel.x_m, a[1] - tel.y_m) < self.standoff + 0.5 and math.hypot(a[0] - n, a[1] - e) > 0.7
                        and now - a[2] < self.shield_s for a in self._ahead)
            src.wide_every = 2 if crowd else self._wide0
        alt = (tel.alt_m if tel.alt_m is not None else 1.0) + self.cam_up
        d = max(0.3, math.hypot(n - tel.x_m, e - tel.y_m))
        b = _wrap(math.atan2(e - tel.y_m, n - tel.x_m) - math.radians(tel.yaw_deg))
        src.hint(math.degrees(b), math.degrees(math.atan2(self.height_m - alt, d)), math.degrees(math.atan2(-alt, d)), now)

    # ------------------------------------------------------------------ the layer
    def update(self, pilot, cmd: FlightCommand, tel, t: float) -> FlightCommand:
        if self.state == "OFF":
            return cmd
        now = tel.t if getattr(tel, "t", None) is not None else time.monotonic()
        self._poses.append((now, tel.x_m, tel.y_m, tel.yaw_deg, tel.alt_m))
        self._xy = (tel.x_m, tel.y_m)
        if self._locked and self.est is not None:
            n, e, stopped = self._coast(now)
            if stopped:
                # the prediction stopped short of the drone (_coast): the person's walking speed is over too. Kept,
                # it would turn the nose (the lead term) and the detector's window after a person who is not walking,
                # and the matches that follow would take seconds to undo it
                self.est, self.vel = (n, e), (0.0, 0.0)
        if hasattr(self.source, "alt_m") and tel.alt_m is not None:
            self.source.alt_m = tel.alt_m + self.cam_up
        fresh = self._fix(now)
        if fresh:
            self.last_fix_t = t
        self._send_hint(tel, now)
        if not pilot.wp_active:  # not under our control (pilot flying, console HOLD / MANUAL): keep watching, timers wait
            if self._locked and now - self._est_t > self.lost_s + self.reacquire_s:
                self._unlock()  # gone while we were only watching: whoever is there at the hand-over is found afresh
            self.t_state = t if self.state in ("SEARCH", "LOST") else self.t_state
            self._last_yaw = None
            if self._reloc_t is not None:
                self._reloc_t = t
            return cmd
        x, y = tel.x_m, tel.y_m

        if self._locked and self.state in ("SEARCH", "FAILED"):
            pilot.wp_on = False  # also ends a relocation leg
            self._set("FOLLOW", t, f"person at {self.est[0]:+.2f}, {self.est[1]:+.2f}, {math.hypot(self.est[0] - x, self.est[1] - y):.2f} m")
        elif self.state == "LOST" and fresh:
            self._set("FOLLOW", t, "seen again")
        lost_s = max(self.lost_s, 3.0 * self._period)
        if self.state == "FOLLOW" and t - self.last_fix_t > lost_s:
            self._set("LOST", t, f"not seen for {lost_s:.1f} s")
        if self.state == "LOST" and t - self.t_state > self.reacquire_s:
            pn, pe = self._predict(now)
            side = _wrap(math.atan2(pe - y, pn - x) - math.radians(tel.yaw_deg))
            self._search_dir = 1.0 if side >= 0 else -1.0  # turn the way they went
            self._unlock()
            self._set("SEARCH", t, "person lost")
        if self.state == "SEARCH":
            self._search_turn(pilot, tel, t)
        if self.state in ("SEARCH", "FAILED") and pilot.wp_on and self._reloc_t is None:
            pilot.wp_on = False
        if self.state == "SEARCH" and self._reloc_t is None and t - self.t_state > self.search_s:
            self._set("FAILED", t, f"nobody in {self.search_s:.0f} s -> hover")

        d = self.last_det
        if self._locked and fresh and d is not None and d.range_m is not None:  # report a person who comes close, once
            if not self._near and d.range_m < self.near_m:
                self._near = True
                self._note(t, f"target: person close ({d.range_m:.1f} m)")
            elif self._near and d.range_m > self.near_m + 0.3:
                self._near = False

        # ------------------------------------------------------------------ command shaping
        if self.state == "SEARCH" and self._reloc_t is not None:
            slow = self._period > self.slow_s
            if not slow and not self._keep_off(pilot, tel, now, 0.0, "")[2]:
                return cmd  # relocating: the waypoint layer flies toward the centre (escapes win)
            pilot.wp_on = False  # somebody in the way of the leg (the waypoint layer comes after this one): stay and turn
            self._reloc_t, self._turned, self._last_yaw, self.t_state = None, 0.0, None, t
            self.relocations = self.relocate_max if slow else self.relocations  # no legs with a detector that slow
            self._note(t, f"target: search: {'detector slow' if slow else 'somebody ahead'} -> staying here")
        if self.state == "SEARCH" and (not cmd.escape or self.search_through_escape):
            yaw = 0.0 if self._cand is not None else self._search_dir * self.search_yaw  # somebody there: hold still and look
            fwd, note, _ = self._keep_off(pilot, tel, now, min(cmd.forward, 0.0), "target search")
            return FlightCommand(throttle=cmd.throttle, yaw=yaw, forward=fwd, note=note)
        if cmd.escape:
            return cmd
        if self.state == "FAILED":
            fwd, note, _ = self._keep_off(pilot, tel, now, min(cmd.forward, 0.0), "target not found")
            return FlightCommand(throttle=cmd.throttle, yaw=0.0, forward=fwd, note=note)
        return self._servo(pilot, cmd, tel, now)

    def _servo(self, pilot, cmd: FlightCommand, tel, now: float) -> FlightCommand:
        """FOLLOW: face the person, fly to the point standoff_m short of them. LOST: face the prediction, no travel
        toward anyone. In both: back off from whoever is ahead and near."""
        x, y, yaw = tel.x_m, tel.y_m, math.radians(tel.yaw_deg)
        pn, pe = self._predict(now)
        dn, de = pn - x, pe - y
        d = max(1e-6, math.hypot(dn, de))
        err = _wrap(math.atan2(de, dn) - yaw)
        yc = self.face_gain * err / math.radians(60.0)
        if self.lead and self.state == "FOLLOW" and now - self._est_t < self.coast_s and d > self.lead_min_m:
            k = min(1.0, (d - self.lead_min_m) / max(1e-6, self.lead_full_m - self.lead_min_m))  # a person walking across:
            ld = k * math.degrees((dn * self.vel[1] - de * self.vel[0]) / (d * d)) / self.yaw_full_dps  # turn with them
            yc += max(-self.lead_max, min(self.lead_max, ld))
        yc = max(-1.0, min(1.0, yc))
        rmax = pilot.safety.fence - self.fence_margin
        fwd, note = 0.0, "person: lost"
        if self.state == "FOLLOW":
            gn, ge = pn - self.standoff * dn / d, pe - self.standoff * de / d  # behind us when the person is nearer
            r = math.hypot(gn, ge)
            if r > rmax > 0:
                gn, ge = gn * rmax / r, ge * rmax / r
            self.goal = (gn, ge)
            along = (gn - x) * math.cos(yaw) + (ge - y) * math.sin(yaw)
            if self._holding_still and abs(along) > self.hold_resume:
                self._holding_still = False
            elif not self._holding_still and abs(along) < self.hold_deadband:
                self._holding_still = True
            if not self._holding_still and abs(err) < self.face_fwd:
                fwd = max(-self.back_max, min(self.follow_max, self.hold_gain * along))
            note = ""
        if fwd > 0.0 and self._period > self.slow_s:
            fwd, note = 0.0, "person: detector slow"  # it sees people too late to fly toward them: face them only
        fwd, note, _ = self._keep_off(pilot, tel, now, fwd, note)  # somebody ahead, followed or not
        return FlightCommand(throttle=cmd.throttle, yaw=yc, forward=fwd, note=note or ("person: holding" if fwd == 0.0 else "person: following"))


if __name__ == "__main__":
    if "--serve" in sys.argv[1:]:
        sys.exit(_serve([a for a in sys.argv[1:] if a != "--serve"]))
    print(__doc__)
