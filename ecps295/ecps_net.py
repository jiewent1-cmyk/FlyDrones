"""Cage-net detection from the forward camera (2026-12-04).

Why     The drone flies inside a net cage. On 2026-12-03 it flew into the net at 0.25 m/s: the take-off point was only
        1.6 m from the net, inside the 2.0 m geofence, and the front VL53L7CX had no valid zone in any frame of the
        approach, not even 5 cm in front of the net (the strands fill a few percent of a ToF zone). The camera does see
        the net: from about 0.8 m the mesh is resolved in the 192 x 144 frame.

What    A net is a lattice of thin dark strands, about one pixel wide, equally spaced in both directions. Little else in
        a scene has that structure, so the detector looks for it directly:

        0  exposure          a dark frame is scaled up until its 95th percentile is expose_to (never down): the
                             thresholds below are gray levels, and with the frames of 2026-12-03 made 20 % darker the
                             net was reported 0.24 m before the contact instead of 0.51 m.
        1  thin dark lines   a pixel darker than both pixels two to its left and two to its right (and the same up /
                             down). Edges and wide bars do not respond, only lines up to about 3 px wide.
        2  along the line    that contrast is averaged over line_len pixels along the line (seven slopes, +-24 deg), so
                             texture (grass, leaves) falls away and a strand that runs through the image stays.
        3  strand mask       contrast >= contrast_min gray levels, >= snr_min x the median of its 16 px block (a textured
                             block has a high median: nothing passes), and a local maximum across the line.
        4  cells             every pixel looks left / right for the next vertical strand and up / down for the next
                             horizontal strand. Those four strands are its cell, w x h pixels.
        5  lattice           the cell is roughly square and it has neighbours of the same size: three equal cells in a
                             row on one axis and two on the other. Beams, cables, window frames and seams also make
                             "cells", but not three equal ones side by side.
        6  count             the pixels of a cell together weigh 1, so the sum is the number of lattice cells. Cell size
                             gives the distance: period_px = scale_m * width / distance.

        NetWatch then asks for confirm_hits hits within confirm_s before it reports the net as near, and holds that for
        clear_s after the last hit.

Limits  Measured on the console recordings of 2026-12-03 (192 x 144 JPEG, 20 fps, about 12 minutes in the air): the
        approach that ended in the net was reported 0.51 m (2.4 s) before the contact, the four other times the drone
        came close to a net were all reported, and there was no report at any other time. That is one site, one
        afternoon, one kind of light (even, no hard shadows). In Gazebo (113 flights) a drone flying at a net 1.55 m
        from its take-off point stopped 0.10 to 0.17 m after the report, every time. Known blind spots: a net in front
        of a dark background (trees, shade), strands brighter than the background, a diamond mesh (strands at 45 deg),
        an image blurred by 0.8 px or more (focus, dirt, motion), a net beside or behind the drone. So this is a second
        line behind the geofence, not a replacement. A lattice that is not a net (tiled floor, window grid) would be
        reported too. Study: experiments/net_detect_20261204/report.md.



The detector needs numpy only. NetThread (camera frames on their own thread, as ecps_target.MarkerThread) uses OpenCV
for resizing when `width` differs from the frame it is given.

Speed   On the Orange Pi (A55 core) one frame cost 55 ms, of which 41 ms were the two hot stages (along_line 20 ms,
        cells_along_rows 21 ms): numpy's per-call overhead on small arrays, not the arithmetic. Both stages are now
        also written in C (ecps295/_net_kernel.c, loaded by ecps295/_net_c.py) and give the same numbers bit for bit.
        The detector can also run in a child process (net_guard.process): its python then never competes with the
        control loop for the interpreter lock.
"""

from __future__ import annotations

import json
import math
import os
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass

import numpy as np

SLOPES = (-0.45, -0.3, -0.15, 0.0, 0.15, 0.3, 0.45)  # dx per row of the line integration: 0, +-8.5, +-17, +-24 deg

DEFAULTS = {
    "enabled": False,
    "act": True,  # False: detect and log only, the pilot does not act on it
    "width": 0,  # analysis width in pixels; 0 = the frame as it is (the 192 px frame the brain gets)
    "hz": 10.0,
    "process": False,  # the detector in a child process (its python does not hold the interpreter lock)
    "cpus": "0-5",  # NetThread affinity (Orange Pi: A55 cores, the brain keeps the A76 cores)
    "timeout_s": 2.0,  # child process: how long a frame may take
    "restart_s": 5.0,  # child process: at most one restart in this time
    "start_s": 30.0,  # child process: how long the start (numpy, the C kernels) may take
    "expose_to": 230.0,  # a frame whose 95th percentile is below this gray level is scaled up to it; 0 = off
    "expose_max": 4.0,  # largest such gain
    "line_len": 13,  # pixels along the strand over which the contrast is averaged
    "contrast_min": 8.0,  # mean contrast of a strand against both sides, gray levels of 0..255
    "snr_min": 1.6,  # ... and against the median of its 16 x 16 block
    "bridge": 2,  # pixels: a strand missing for up to 2 * bridge rows still closes its cells
    "period_min_px": 5,  # smaller cells are not resolved
    "period_max_frac": 0.25,  # largest cell as a fraction of the image width
    "square": 1.6,  # largest w / h (and h / w) of a cell
    "similar": 1.4,  # neighbouring cells count as equal up to this size ratio
    # mesh period / image width x camera distance, i.e. mesh size x focal length / image width. Fitted on the approach of
    # 2026-12-03, where neither the mesh nor the lens was measured: 0.0357 m is a 5 cm mesh through a 70 deg lens, or a
    # 7.5 cm mesh through the 120 deg equidistant lens of the Gazebo camera model. Another net or camera: fit it again.
    "scale_m": 0.0357,
    "trigger_m": 0.86,  # report a net whose cells are at least as large as a mesh at this camera distance (8 px at 192)
    "cells_min": 8.0,  # lattice cells of that size needed in one frame (2026-12-03 flights away from the nets: at most 6.3)
    "confirm_hits": 2,  # hits needed ...
    "confirm_s": 0.5,  # ... within this time (6 frames at 10 Hz)
    "clear_s": 1.0,  # the report ends this long after the last hit
    # 2 hits in 3 frames and a hold of 0.6 s were the first choice; with a net seen in only 40 % of the frames that let the
    # drone reach the net 29 times in 3000 episodes, this rule 3 times (experiments/net_detect_20261204/sim/logic_mc.py).
    # Away from the nets the 2026-12-03 frames have no single-frame hit at all, so the wider window costs no false report.
    "stale_s": 0.5,  # pilot: an observation older than this is not acted on
    "turn": True,  # pilot: yaw back toward the take-off point (False: only stop the forward motion)
    "min_home_m": 0.3,  # closer to the take-off point than this the bearing home means nothing: turn away from the net side
}


_KERNEL = None
_KERNEL_TRIED = False


def _kernel():
    """the C kernels (ecps295/_net_c.py), or None: they are optional and must give the same numbers as the numpy
    stages. ECPS_NET_C=0 keeps the numpy code."""
    global _KERNEL, _KERNEL_TRIED
    if not _KERNEL_TRIED:
        _KERNEL_TRIED = True
        try:
            import importlib.util

            p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_net_c.py")
            spec = importlib.util.spec_from_file_location("ecps_net_c", p)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            _KERNEL = mod.kernel()
        except Exception as e:  # noqa: BLE001 - the C kernels are optional
            print(f"ecps_net: C kernels not used ({type(e).__name__}: {e})", file=sys.stderr, flush=True)
            _KERNEL = None
    return _KERNEL


def _box_median(a: np.ndarray, b: int = 16) -> np.ndarray:
    """median of every b x b block, expanded back to the size of a (edge blocks reuse the last full block)"""
    k = _kernel()
    if k is not None and a.dtype == np.float32 and a.flags.c_contiguous:
        try:
            return k.box_median(a, b)
        except ValueError:
            pass  # a frame smaller than the block: numpy below
    H, W = a.shape
    hb, wb = max(1, H // b), max(1, W // b)
    blocks = a[: hb * b, : wb * b].reshape(hb, b, wb, b).transpose(0, 2, 1, 3).reshape(hb, wb, b * b)
    m = np.median(blocks, axis=2)
    yi = np.minimum(np.arange(H) // b, hb - 1)
    xi = np.minimum(np.arange(W) // b, wb - 1)
    return m[yi][:, xi]


def thin_dark(g: np.ndarray, w: int = 2) -> np.ndarray:
    """contrast of thin dark vertical lines: how much darker a pixel is than both pixels w to its left and right"""
    k = _kernel()
    if k is not None and g.dtype == np.float32 and g.flags.c_contiguous:
        return k.thin_dark(g, w)
    p = np.pad(g, ((0, 0), (w, w)), mode="edge")
    return np.maximum(np.minimum(p[:, : -2 * w], p[:, 2 * w :]) - g, 0.0)


def along_line(r: np.ndarray, length: int = 13, slopes=SLOPES) -> np.ndarray:
    """mean of r over `length` pixels along near-vertical lines through each pixel, best of the slopes"""
    k = _kernel()
    if k is not None and r.dtype == np.float32 and r.flags.c_contiguous:
        return k.along_line(r, length, slopes)
    H, W = r.shape
    h = length // 2
    m = int(math.ceil(max(abs(s) for s in slopes) * h)) + 1
    p = np.pad(r, ((h, h), (m, m)), mode="constant")
    out = np.zeros_like(r)
    acc = np.empty_like(r)
    for s in slopes:
        acc[:] = 0.0
        for k in range(-h, h + 1):
            dx = int(round(s * k))
            acc += p[h + k : h + k + H, m + dx : m + dx + W]
        np.maximum(out, acc, out=out)
    out /= 2 * h + 1
    return out


def strand_mask(la: np.ndarray, contrast_min: float, snr_min: float) -> np.ndarray:
    """vertical strands: strong enough, well above the block's texture level, and the maximum across the line (+-2 px)"""
    W = la.shape[1]
    p = np.pad(la, ((0, 0), (2, 2)), mode="constant")
    mx = np.maximum.reduce([p[:, k : k + W] for k in range(5)])
    return (la >= contrast_min) & (la >= snr_min * (_box_median(la) + 1.0)) & (la >= mx)


def _grow_rows(m: np.ndarray, r: int) -> np.ndarray:
    if r <= 0:
        return m
    p = np.pad(m, ((r, r), (0, 0)), mode="constant")
    out = np.zeros_like(m)
    for k in range(2 * r + 1):
        out |= p[k : k + m.shape[0]]
    return out


def cells_along_rows(m: np.ndarray, similar: float) -> tuple[np.ndarray, np.ndarray]:
    """m: mask of vertical strands. Per pixel: the width of its cell (distance between the strands left and right of it,
    0 = none) and how many cells of similar width stand side by side there, itself included (two looked at on each side)."""
    k = _kernel()
    if k is not None and m.dtype == np.bool_ and m.flags.c_contiguous:
        w, n = k.cells_along_rows(m.view(np.uint8), similar)
        return w, n
    H, W = m.shape
    start = m.copy()
    start[:, 1:] &= ~m[:, :-1]  # one mark per strand and row
    cols = np.arange(W, dtype=np.int32)[None, :]
    xl = np.maximum.accumulate(np.where(start, cols, -1), axis=1)
    xr = np.minimum.accumulate(np.where(start, cols, 10**6)[:, ::-1], axis=1)[:, ::-1]
    ok = (xl >= 0) & (xr < W) & (xr > xl)
    w = np.where(ok, xr - xl, 0).astype(np.int32)
    il = np.clip(xl - 1, 0, W - 1)  # a pixel of the cell on the left
    ir = np.clip(xr + 1, 0, W - 1)  # ... and on the right

    def sim(a, b):
        return (a > 0) & (b > 0) & (a <= similar * b) & (b <= similar * a)

    wl = np.where(ok & (xl >= 1), np.take_along_axis(w, il, axis=1), 0)
    wr = np.where(ok & (xr + 1 < W), np.take_along_axis(w, ir, axis=1), 0)
    l1 = sim(w, wl)
    r1 = sim(w, wr)
    l2 = l1 & sim(wl, np.where(l1, np.take_along_axis(wl, il, axis=1), 0))
    r2 = r1 & sim(wr, np.where(r1, np.take_along_axis(wr, ir, axis=1), 0))
    n = 1 + l1.astype(np.int8) + l2 + r1 + r2
    return w, np.where(w > 0, n, 0)


@dataclass
class NetObs:
    """one frame. cells / dist_m describe the lattice cells at least as large as a mesh at trigger_m; all_cells counts
    every lattice cell, also the small ones of a net farther away."""

    stamp: float = 0.0
    cells: float = 0.0
    all_cells: float = 0.0
    period_px: float = 0.0  # larger cells of the lattice (cell-weighted 75th percentile), 0 = none
    dist_m: float | None = None  # camera distance of those cells
    side: float = 0.0  # where the lattice is in the image: -1 left edge .. +1 right edge
    hit: bool = False
    ms: float = 0.0


class NetDetector:
    def __init__(self, cfg: dict | None = None):
        c = {**DEFAULTS, **(cfg or {})}
        self.cfg = c
        self.expose_to = float(c["expose_to"])
        self.expose_max = float(c["expose_max"])
        self.line_len = int(c["line_len"]) | 1
        self.contrast_min = float(c["contrast_min"])
        self.snr_min = float(c["snr_min"])
        self.bridge = int(c["bridge"])
        self.pmin = int(c["period_min_px"])
        self.pmax_frac = float(c["period_max_frac"])
        self.square = float(c["square"])
        self.similar = float(c["similar"])
        self.k = float(c["scale_m"])  # period / width * distance
        self.trigger_m = float(c["trigger_m"])
        self.cells_min = float(c["cells_min"])
        self.last_masks: tuple | None = None  # (lattice, vertical strands, horizontal strands) of the last frame, for plots

    def trigger_px(self, width: int) -> float:
        """cell size in pixels of a mesh at trigger_m"""
        return self.k * width / self.trigger_m

    def distance(self, period_px: float, width: int) -> float | None:
        return self.k * width / period_px if period_px > 0 else None

    def lattice(self, gray: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(lattice mask, cell width, cell height) per pixel"""
        g = np.ascontiguousarray(gray, dtype=np.float32)
        if self.expose_to > 0:
            p95 = float(np.percentile(g, 95))
            if p95 < self.expose_to:
                g = np.minimum(g * min(self.expose_max, self.expose_to / max(p95, 1.0)), 255.0)
        mv = strand_mask(along_line(thin_dark(g), self.line_len), self.contrast_min, self.snr_min)
        gt = np.ascontiguousarray(g.T)
        mh = strand_mask(along_line(thin_dark(gt), self.line_len), self.contrast_min, self.snr_min)  # transposed
        w, nx = cells_along_rows(_grow_rows(mv, self.bridge), self.similar)
        ht, nyt = cells_along_rows(_grow_rows(mh, self.bridge), self.similar)
        h, ny = ht.T, nyt.T
        pmax = max(self.pmin + 1, int(self.pmax_frac * g.shape[1]))
        lat = (w >= self.pmin) & (h >= self.pmin) & (w <= pmax) & (h <= pmax)
        lat &= (w <= self.square * h) & (h <= self.square * w)
        lat &= ((nx >= 3) & (ny >= 2)) | ((nx >= 2) & (ny >= 3))
        self.last_masks = (lat, mv, mh.T)
        return lat, w, h

    def analyse(self, gray: np.ndarray, stamp: float = 0.0) -> NetObs:
        c0 = time.perf_counter()
        lat, w, h = self.lattice(gray)
        o = NetObs(stamp=stamp)
        if lat.any():
            W = gray.shape[1]
            ww = w[lat].astype(np.float64)
            hh = h[lat].astype(np.float64)
            per = np.sqrt(ww * hh)
            wt = 1.0 / (ww * hh)  # the pixels of one cell add up to 1
            o.all_cells = float(wt.sum())
            near = per >= self.trigger_px(W)
            if near.any():
                o.cells = float(wt[near].sum())
                p, q = per[near], wt[near]
                order = np.argsort(p)
                cum = np.cumsum(q[order])
                o.period_px = float(p[order][min(len(p) - 1, int(np.searchsorted(cum, 0.75 * cum[-1])))])
                o.dist_m = self.distance(o.period_px, W)
                xs = np.nonzero(lat)[1][near]
                o.side = float(np.clip((np.average(xs, weights=q) - (W - 1) / 2) / (W / 2), -1.0, 1.0))
            o.hit = o.cells >= self.cells_min
        o.ms = (time.perf_counter() - c0) * 1000
        return o


class NetWatch:
    """confirm_hits hits within confirm_s report the net; the report ends clear_s after the last hit"""

    def __init__(self, cfg: dict | None = None):
        c = {**DEFAULTS, **(cfg or {})}
        self.need = int(c["confirm_hits"])
        self.confirm_s = float(c["confirm_s"])
        self.clear_s = float(c["clear_s"])
        self._hits: deque = deque(maxlen=64)  # stamps of the recent hits
        self.near = False
        self.since = 0.0  # stamp at which the current report began
        self.last_hit = -1e9
        self.dist_m: float | None = None  # smallest distance seen during the current report
        self.side = 0.0
        self.reports = 0

    def update(self, o: NetObs) -> bool:
        if o.hit:
            self._hits.append(o.stamp)
            self.last_hit = o.stamp
        while self._hits and o.stamp - self._hits[0] > self.confirm_s + 1e-6:  # inclusive: 6 frames at 10 Hz for 0.5 s
            self._hits.popleft()
        if not self.near and len(self._hits) >= self.need:
            self.near, self.since, self.dist_m, self.reports = True, o.stamp, None, self.reports + 1
        elif self.near and o.stamp - self.last_hit > self.clear_s:
            self.near = False
            self._hits.clear()
        if self.near and o.hit:
            if o.dist_m is not None and (self.dist_m is None or o.dist_m < self.dist_m):
                self.dist_m = o.dist_m
            self.side = o.side
        return self.near


class NetChild:
    """The detector in a child process: `python ecps_net.py --serve ...`, one gray frame in, one record out.

    The child's python (and the C kernels it builds) then never competes with the control loop for the interpreter
    lock: on the Orange Pi the detector thread made the 20 Hz loop's compute time go from 23 ms to 36 ms (limit 50 ms).

    The child sets its own CPU affinity before it starts working. It says "ready" (count -2) once the detector is
    built and has run once; the first frame waits up to start_s for that (python starts slowly from an SD card),
    later ones timeout_s for their answer. A child that died or stopped answering is started again, at most every
    restart_s.

    Protocol   parent -> child: H*W bytes (the gray frame, row by row)
               child -> parent: int32 status (-2 ready, 0 the answer, -1 the frame failed), then for status 0 the
                                record: 6 float64 (cells, all_cells, period_px, dist_m, side, ms) and 1 byte (hit).
                                dist_m is NaN when there is none.
    """

    READY = -2
    STATUS = struct.Struct("<i")
    REC = struct.Struct("<6d?")

    def __init__(self, cfg: dict, size: tuple[int, int], cpus: str = "", timeout_s: float = 2.0,
                 restart_s: float = 5.0, start_s: float = 30.0):
        self.cfg = dict(cfg)
        self.size = (int(size[0]), int(size[1]))  # (H, W) of the frames
        self.timeout_s, self.restart_s, self.start_s = float(timeout_s), float(restart_s), float(start_s)
        self.cpus = str(cpus or "")
        self.ms: list[float] = []
        self.restarts = -1
        self.p: subprocess.Popen | None = None
        self._last_start = -1e9
        self._ready = False
        self._start()

    def _start(self) -> None:
        self.close()
        self._last_start = time.monotonic()
        self._ready = False
        self.restarts += 1
        h, w = self.size
        self.cmd = [sys.executable, os.path.abspath(__file__), "--serve", "--cfg", json.dumps(self.cfg),
                    "--height", str(h), "--width", str(w), "--cpus", self.cpus]
        # the child imports this module as a script: give it the import paths this process found its modules on
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([p for p in sys.path if p] + [os.environ.get("PYTHONPATH", "")]).strip(os.pathsep))
        self.p = subprocess.Popen(self.cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0, env=env)

    def _read(self, n: int, deadline: float) -> bytes:
        import select

        if self.p is None:
            raise ConnectionError("net detector child is not running")
        buf = b""
        fd = self.p.stdout.fileno()
        while len(buf) < n:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([fd], [], [], left)[0]:
                raise TimeoutError("net detector child did not answer")
            chunk = os.read(fd, n - len(buf))
            if not chunk:
                raise ConnectionError("net detector child closed its output")
            buf += chunk
        return buf

    def analyse(self, gray: np.ndarray) -> tuple[float, float, float, float | None, float, bool, float]:
        """one gray frame -> (cells, all_cells, period_px, dist_m, side, hit, ms)"""
        if self.p is None or self.p.poll() is not None:
            if time.monotonic() - self._last_start < self.restart_s:
                raise ConnectionError("net detector child is not running")
            self._start()
        if gray.shape != self.size:
            raise ValueError(f"net detector child expects {self.size}, got {gray.shape}")
        try:
            if not self._ready:  # nothing is written before the child reads: a child stuck at start cannot block us
                (n,) = self.STATUS.unpack(self._read(self.STATUS.size, self._last_start + self.start_s))
                if n != self.READY:
                    raise ConnectionError(f"net detector child said {n} at start")
                self._ready = True
            data = np.ascontiguousarray(gray, np.uint8).tobytes()
            mv = memoryview(data)
            while mv:  # a pipe write can be partial
                mv = mv[self.p.stdin.write(mv) :]
            self.p.stdin.flush()
            deadline = time.monotonic() + self.timeout_s
            (st,) = self.STATUS.unpack(self._read(self.STATUS.size, deadline))
            if st != 0:
                raise RuntimeError("net detector child reported an error")
            rec = self.REC.unpack(self._read(self.REC.size, deadline))
        except (OSError, TimeoutError, ConnectionError):
            self.close()  # out of step with the child: the next call starts a new one
            raise
        cells, all_cells, period_px, dist_m, side, ms, hit = rec
        d = None if dist_m != dist_m else dist_m  # NaN: no distance
        if len(self.ms) < 50000:
            self.ms.append(ms)
        return cells, all_cells, period_px, d, side, bool(hit), ms

    def close(self) -> None:
        if self.p is not None:
            try:
                self.p.stdin.close()
            except Exception:  # noqa: BLE001 - shutting down
                pass
            try:
                self.p.kill()
                self.p.wait(timeout=2)
            except Exception:  # noqa: BLE001 - shutting down
                pass
            self.p = None


class NetThread:
    """Detector on its own thread. grab() -> (image, stamp); latest() -> (near, NetObs or None, stamp of its frame).

    With process true the detector runs in a child process (NetChild): this thread only grabs the frame, writes it
    and waits for the answer, so it never holds the interpreter lock while the detector works.
    """

    def __init__(self, grab, cfg: dict | None = None):
        c = {**DEFAULTS, **(cfg or {})}
        self.grab = grab
        self.cfg = c
        self.detector = NetDetector(c)
        self.watch = NetWatch(c)
        self.hz = float(c["hz"])
        self.cpus = str(c["cpus"] or "")
        self.width = int(c["width"])
        self.process = bool(c["process"])
        self.child: NetChild | None = None
        self.obs: NetObs | None = None
        self.near = False
        self.stamp = 0.0
        self.frames = 0
        self.hits = 0
        self.errors = 0
        self.det_ms: list[float] = []
        self.status = "init"
        self._last_frame = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._th: threading.Thread | None = None

    def latest(self):
        with self._lock:
            return self.near, self.obs, self.stamp

    def start(self) -> NetThread:
        self._th = threading.Thread(target=self._run, name="net", daemon=True)
        self._th.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        if self.child is not None:
            self.child.close()  # a thread that waits for an answer ends at once
        if self._th is not None:
            self._th.join(timeout=2)

    def prepare(self, img: np.ndarray) -> np.ndarray:
        """gray frame of the analysis width (area-averaged); colour frames are converted"""
        if img.ndim == 3:
            import cv2

            img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if self.width > 0 and img.shape[1] != self.width:
            import cv2

            hgt = max(1, int(round(img.shape[0] * self.width / img.shape[1])))
            img = cv2.resize(img, (self.width, hgt), interpolation=cv2.INTER_AREA)
        return img

    def step(self, img: np.ndarray, stamp: float) -> NetObs:
        """one frame (the thread's body; tests and replays call it directly)"""
        gray = self.prepare(img)
        if self.process:
            o = self._step_child(gray, stamp)
        else:
            o = self.detector.analyse(gray, stamp)
        near = self.watch.update(o)
        with self._lock:
            self.obs, self.near, self.stamp = o, near, stamp
        self.frames += 1
        self.hits += o.hit
        if len(self.det_ms) < 50000:
            self.det_ms.append(o.ms)
        return o

    def _child_for(self, gray: np.ndarray) -> NetChild:
        """the child process for this frame size (a new one when the camera changes its resolution)"""
        size = (int(gray.shape[0]), int(gray.shape[1]))
        if self.child is None or self.child.size != size:
            if self.child is not None:
                self.child.close()
            self.child = NetChild(self.cfg, size, cpus=self.cpus, timeout_s=float(self.cfg["timeout_s"]),
                                   restart_s=float(self.cfg["restart_s"]), start_s=float(self.cfg["start_s"]))
        return self.child

    def _step_child(self, gray: np.ndarray, stamp: float) -> NetObs:
        cells, all_cells, period_px, dist_m, side, hit, ms = self._child_for(gray).analyse(gray)
        return NetObs(stamp=stamp, cells=cells, all_cells=all_cells, period_px=period_px, dist_m=dist_m,
                      side=side, hit=hit, ms=ms)

    def _run(self) -> None:
        if not self.process and self.cpus and hasattr(os, "sched_setaffinity"):
            # this thread only (Linux: pid 0 = the calling thread); with process true the child sets its own
            want = set()
            for part in self.cpus.split(","):
                lo, _, hi = part.partition("-")
                want.update(range(int(lo), int(hi or lo) + 1))
            try:
                os.sched_setaffinity(0, want)
            except OSError as e:
                self.status = f"affinity {self.cpus}: {e}"
        nxt = time.monotonic()
        if self.status == "init":
            self.status = "running (child)" if self.process else "running"
        while not self._stop.is_set():
            nxt += 1.0 / self.hz
            self._stop.wait(max(0.0, nxt - time.monotonic()))
            nxt = max(nxt, time.monotonic() - 1.0 / self.hz)  # no burst after a stall
            try:
                img, stamp = self.grab()
                if img is None or stamp <= self._last_frame:
                    continue
                self._last_frame = stamp
                self.step(img, stamp)
            except Exception as e:  # noqa: BLE001 - a bad frame must not end the thread; the pilot sees the stamp go stale
                self.errors += 1
                what = f"{type(e).__name__}: {e}"
                self.status = f"child: {what}"[:120] if self.process else f"error: {what}"[:120]


class NetGuard:
    """Pilot layer (EcpsPilot.tick, after the fence turn). While the detector reports a net ahead the drone does not move
    forward. If something is driving it forward (patrol, go-to, return home) it also turns away, unless the brain is in
    a saccade: toward the take-off point until it faces inward (the fence turn's own test), or, when it already faces
    inward or is too close to the take-off point for that bearing to mean anything, away from the side the net is on
    until the report ends. Under the console's manual sticks only the forward motion is stopped.
    `source` is a NetThread (or anything with latest() -> (near, NetObs | None, stamp on time.monotonic's clock));
    without it the layer does nothing. With act false, or while the companion is not in control (ctl false), a net is
    only reported."""

    INWARD = math.radians(60)

    def __init__(self, cfg: dict | None = None):
        c = {**DEFAULTS, **(cfg or {})}
        self.cfg = c
        self.enabled = bool(c["enabled"])
        self.act = bool(c["act"])
        self.turn = bool(c["turn"])
        self.stale_s = float(c["stale_s"])
        self.min_home = float(c["min_home_m"])
        self.back_timeout_s = float(c.get("back_timeout_s", 8.0))
        self.source = None
        self.ctl = True  # the companion clears it while the human pilot flies: reports are still logged, no turn is kept
        self.near = False  # a fresh report of a net ahead
        self.dist_m: float | None = None
        self.cells = 0.0
        self.back = ""  # turning back: "home" (toward the take-off point) or "side" (away from the net's side)
        self._back_t = 0.0
        self._side = 0.0
        self._dir = 0.5  # yaw command of a "side" turn, fixed when the turn starts (no flipping while the net is centred)
        self.reports = 0
        self.ticks = 0  # ticks on which the command was changed
        self.log: list[tuple] = []  # (t, distance, cells, x, y) of every report

    def state(self) -> int:
        """0 nothing, 1 net ahead, 2 turning back"""
        return 2 if self.back else int(self.near)

    def _home_error(self, tel) -> float | None:
        """yaw error to the bearing of the take-off point, rad; None without a usable bearing"""
        x, y, yaw = tel.x_m, tel.y_m, tel.yaw_deg
        if x is None or y is None or yaw is None or math.hypot(x, y) < self.min_home:
            return None
        e = math.atan2(y, x) + math.pi - math.radians(yaw)  # NED: x north, y east; yaw 0 = north, clockwise
        return math.atan2(math.sin(e), math.cos(e))

    def filter(self, cmd, tel, t: float, event, now: float | None = None):
        if not self.enabled or self.source is None:
            return cmd
        near, obs, stamp = self.source.latest()
        now = time.monotonic() if now is None else now
        near = bool(near) and obs is not None and 0.0 <= now - stamp <= self.stale_s
        if near:
            watch = getattr(self.source, "watch", None)
            self.dist_m = obs.dist_m if obs.dist_m is not None else getattr(watch, "dist_m", None)
            self.cells = obs.cells
            self._side = getattr(watch, "side", obs.side)
        if near and not self.near:
            self.reports += 1
            d = self.dist_m
            if len(self.log) < 500:
                self.log.append((round(t, 2), None if d is None else round(d, 2), round(self.cells, 1), tel.x_m, tel.y_m))
            event(t, "net ahead" + ("" if d is None else f" {d:.1f} m") + ("" if self.act else " (observe only)"))
        self.near = near
        if not self.act or not self.ctl:
            self.back = ""
            return cmd
        manual = (cmd.note or "").startswith("console: manual")
        err = self._home_error(tel)
        if self.back:
            done = abs(err) < self.INWARD if self.back == "home" and err is not None else not near
            if done or manual or t - self._back_t > self.back_timeout_s:
                self.back = ""
        if near and not self.back and cmd.forward > 0.0 and not manual:
            self.back = "home" if err is not None and abs(err) >= self.INWARD else "side"
            self._back_t, self._dir = t, (-0.5 if self._side > 0.0 else 0.5)
            event(t, "net: turning back")
        if not (near or self.back):
            return cmd
        fwd = min(cmd.forward, 0.0)
        yaw_cmd, note = cmd.yaw, cmd.note
        if manual:
            note = "net ahead: forward blocked" if cmd.forward > 0.0 else cmd.note
        elif self.back and self.turn and not cmd.escape and cmd.forward > 0.0:
            # as the fence turn: not against a saccade's yaw, and no spin on the spot when nothing wants to go forward
            if self.back == "home" and err is not None:
                yaw_cmd = max(-1.0, min(1.0, err / self.INWARD))
            else:
                yaw_cmd = self._dir
            note = "net turn-back"
        if fwd != cmd.forward or yaw_cmd != cmd.yaw:
            self.ticks += 1
        return type(cmd)(throttle=cmd.throttle, yaw=yaw_cmd, forward=fwd, lateral=getattr(cmd, "lateral", 0.0),
                         escape=cmd.escape, note=note)


# -------------------------------------------------------------------------------------------------- child process
def _serve(argv: list[str]) -> int:
    """Child process of NetChild: H*W bytes of gray frame in, one record out."""
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument("--serve", action="store_true")
    ap.add_argument("--cfg", default="{}")
    ap.add_argument("--height", type=int, required=True)
    ap.add_argument("--width", type=int, required=True)
    ap.add_argument("--cpus", default="")
    a = ap.parse_args(argv)
    if a.cpus and hasattr(os, "sched_setaffinity"):  # this process only (Linux: pid 0 = the calling process)
        want = set()
        for part in a.cpus.split(","):
            lo, _, hi = part.partition("-")
            want.update(range(int(lo), int(hi or lo) + 1))
        try:
            os.sched_setaffinity(0, want)
        except OSError as e:
            print(f"ecps_net child: affinity {a.cpus}: {e}", file=sys.stderr, flush=True)
    det = NetDetector(json.loads(a.cfg))
    h, w = a.height, a.width
    n = h * w
    fin, fout = sys.stdin.buffer, sys.stdout.buffer
    det.analyse(np.zeros((h, w), np.uint8))  # the first run allocates: not on a flight frame
    fout.write(NetChild.STATUS.pack(NetChild.READY))
    fout.flush()
    while True:
        buf = fin.read(n)
        if len(buf) < n:
            return 0  # the parent closed the pipe
        try:
            o = det.analyse(np.frombuffer(buf, np.uint8).reshape(h, w))
            d = float("nan") if o.dist_m is None else float(o.dist_m)
            fout.write(NetChild.STATUS.pack(0) + NetChild.REC.pack(o.cells, o.all_cells, o.period_px, d, o.side,
                                                                     o.ms, bool(o.hit)))
        except Exception as e:  # noqa: BLE001 - tell the parent, keep serving
            print(f"ecps_net child: {type(e).__name__}: {e}", file=sys.stderr, flush=True)
            fout.write(NetChild.STATUS.pack(-1))
        fout.flush()


if __name__ == "__main__":  # the child process of NetChild
    if "--serve" in sys.argv:
        sys.exit(_serve(sys.argv[1:]))
    print(__doc__)
    sys.exit(0)
