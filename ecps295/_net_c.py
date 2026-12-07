"""C kernels of the cage-net detector (ecps295/ecps_net.py).

Why     The two hot stages of the detector (the line integration and the cell search) are numpy loops over many small
        arrays. On the Orange Pi's A55 core one frame costs 55 ms that way, of which 41 ms are these two stages:
        almost all of it numpy's per-call overhead, not the arithmetic. The same stages are written in C
        (ecps295/_net_kernel.c) and give the same numbers, bit for bit: the same order of operations, float32
        arithmetic, no fused multiply-add.

How     The library is built on demand (gcc -O3 -funroll-loops -shared -fPIC -ffp-contract=off -fno-fast-math) next to this file
        and loaded with ctypes. If the build or the load fails the numpy code is used instead and one line is printed
        on stderr. ECPS_NET_C=0 turns the C kernels off (for the tests that compare the two).
"""

from __future__ import annotations

import ctypes
import os
import platform
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SRC = HERE / "_net_kernel.c"
CFLAGS = ["-O3", "-funroll-loops", "-shared", "-fPIC", "-ffp-contract=off", "-fno-fast-math"]


def _tag() -> str:
    return f"{sys.platform}_{platform.machine()}"


def _compiler() -> list[str]:
    cc = os.environ.get("CC")
    if cc:
        return cc.split()
    return ["gcc"] if sys.platform.startswith("linux") else ["cc"]


def _build(so: Path) -> None:
    """build the library next to the source; the rename is atomic, so two starts cannot tear the file"""
    tmp = so.with_suffix(f".so.tmp{os.getpid()}")
    cmd = _compiler() + CFLAGS + ["-o", str(tmp), str(SRC)]
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=300)
        if r.returncode != 0:
            raise RuntimeError(f"{' '.join(cmd)} failed: {r.stderr.decode(errors='replace')[-400:]}")
        os.replace(tmp, so)
    finally:
        if tmp.exists():
            try:
                tmp.unlink()
            except OSError:
                pass


class Kernel:
    """the C kernels; the arrays handed in must be contiguous and of the dtype the kernel expects"""

    def __init__(self, lib):
        self.lib = lib
        f = ctypes.POINTER(ctypes.c_float)
        i = ctypes.POINTER(ctypes.c_int32)
        u8 = ctypes.POINTER(ctypes.c_uint8)
        i8 = ctypes.POINTER(ctypes.c_int8)
        lib.net_along_line.argtypes = [f, ctypes.c_int32, ctypes.c_int32, ctypes.c_int32, i, ctypes.c_int32, f]
        lib.net_along_line.restype = None
        lib.net_thin_dark.argtypes = [f, ctypes.c_int32, ctypes.c_int32, ctypes.c_int32, f]
        lib.net_thin_dark.restype = None
        lib.net_box_median.argtypes = [f, ctypes.c_int32, ctypes.c_int32, ctypes.c_int32, f]
        lib.net_box_median.restype = None
        lib.net_cells_along_rows.argtypes = [u8, ctypes.c_int32, ctypes.c_int32, ctypes.c_double, i, i8]
        lib.net_cells_along_rows.restype = None

    # ------------------------------------------------------------------ along_line
    def along_line(self, r: np.ndarray, length: int, slopes) -> np.ndarray:
        """mean of r over `length` pixels along near-vertical lines through each pixel, best of the slopes"""
        H, W = r.shape
        h = length // 2
        dx = np.array([int(round(s * k)) for s in slopes for k in range(-h, h + 1)], dtype=np.int32)
        out = np.empty((H, W), np.float32)
        self.lib.net_along_line(r.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), H, W, h,
                                dx.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)), len(slopes),
                                out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)))
        return out

    # ------------------------------------------------------------------ thin_dark
    def thin_dark(self, g: np.ndarray, w: int = 2) -> np.ndarray:
        """contrast of thin dark vertical lines: how much darker a pixel is than both pixels w to its left and right"""
        H, W = g.shape
        out = np.empty((H, W), np.float32)
        self.lib.net_thin_dark(g.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), H, W, w,
                               out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)))
        return out

    # ------------------------------------------------------------------ box median
    def box_median(self, a: np.ndarray, b: int = 16) -> np.ndarray:
        """median of every b x b block, expanded back to the size of a (edge blocks reuse the last full block)"""
        H, W = a.shape
        if H < b or W < b:  # numpy would fail on the reshape: leave it to numpy
            raise ValueError("frame smaller than the block")
        out = np.empty((H, W), np.float32)
        self.lib.net_box_median(a.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), H, W, b,
                                out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)))
        return out

    # ------------------------------------------------------------------ cells_along_rows
    def cells_along_rows(self, m: np.ndarray, similar: float) -> tuple[np.ndarray, np.ndarray]:
        """the width of the cell of every pixel and how many cells of a similar width stand side by side there"""
        H, W = m.shape
        w = np.empty((H, W), np.int32)
        n = np.empty((H, W), np.int8)
        self.lib.net_cells_along_rows(m.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)), H, W, ctypes.c_double(similar),
                                      w.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),
                                      n.ctypes.data_as(ctypes.POINTER(ctypes.c_int8)))
        return w, n


def kernel() -> Kernel | None:
    """the C kernels, or None (numpy then): the detector must work without them"""
    if os.environ.get("ECPS_NET_C", "") == "0":
        return None
    try:
        so = HERE / f"_net_kernel.{_tag()}.so"
        if not so.exists() or so.stat().st_mtime < SRC.stat().st_mtime:
            _build(so)
        return Kernel(ctypes.CDLL(str(so)))
    except Exception as e:  # noqa: BLE001 - the kernels are optional
        print(f"ecps_net: C kernels not used ({type(e).__name__}: {e})", file=sys.stderr, flush=True)
        return None
