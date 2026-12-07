"""Loader for the C kernel of LIFNetwork.run() (``_lif_kernel.c``).

Loads ``_lif_kernel.<platform>.so`` next to the source. If it is missing or older than
the .c file it is built with the system C compiler ($CC, else cc) into this directory.
Any failure (no compiler, read-only directory, load error) prints one line to stderr
and returns None, so the caller falls back to the numpy path.

The build flags matter: ``-ffp-contract=off`` keeps the compiler from fusing a*b+c
into one FMA instruction (gcc fuses by default on aarch64), which would change the
float32 results compared with numpy.
"""

from __future__ import annotations

import ctypes
import os
import platform
import shutil
import subprocess
import sys
import tempfile

_HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(_HERE, "_lif_kernel.c")
LIB = os.path.join(_HERE, f"_lif_kernel.{sys.platform}-{platform.machine()}.so")
CFLAGS = ["-std=c99", "-O2", "-shared", "-fPIC", "-ffp-contract=off", "-fno-fast-math"]
KERNEL_VERSION = 1

_lib = None
_tried = False

_P = ctypes.c_void_p
_I = ctypes.c_int64
_D = ctypes.c_double
_F = ctypes.c_float
_ARGTYPES = [
    _I, _I, _I, _I,  # n, steps, delay_steps, ref_steps
    _P, _P, _D,  # t_io, t_ms_io, dt_ms
    _P, _P, _P, _P, _P, _P,  # v, g, buf, tmp, bias, ref_left
    _F, _F, _F, _F, _F,  # v_rest, v_reset, v_th, k_v, decay_g
    _P, _P, _P, _P,  # indptr, indices, data_raw, data_ws
    _I, _F,  # nnz, w_syn
    _I, _P, _P, _F, _F,  # n_in, in_idx, in_rate, dt_s, amp
    _P,  # uniforms
    _P, _P, _P,  # acc, dense_x, dense_y
    _P, _P, _I, _P, _P,  # counts, spk_flat, spk_cap, step_nspk, step_t
    _P, _P,  # syn_events_io, nflat_out
]


def _warn(msg: str) -> None:
    print(f"flydrones.brain: LIF C kernel unavailable ({msg}); using the numpy path", file=sys.stderr)


def _build() -> None:
    cc = os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    if not cc:
        raise RuntimeError("no C compiler found")
    fd, tmp = tempfile.mkstemp(prefix=".lif_kernel_", suffix=".so", dir=_HERE)
    os.close(fd)
    try:
        r = subprocess.run([cc, *CFLAGS, "-o", tmp, SRC], capture_output=True, text=True, timeout=120)
        if r.returncode != 0:
            raise RuntimeError(f"{os.path.basename(cc)} failed: {r.stderr.strip().splitlines()[-1:] or r.returncode}")
        os.replace(tmp, LIB)  # atomic: concurrent processes never load a half-written file
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


def load(rebuild: bool = False):
    """The ctypes ``lif_run`` function, or None if the kernel cannot be built / loaded."""
    global _lib, _tried
    if _tried and not rebuild:
        return _lib
    _tried = True
    _lib = None
    try:
        stale = not os.path.exists(LIB) or os.path.getmtime(LIB) < os.path.getmtime(SRC)
        if rebuild or stale:
            _build()
        lib = ctypes.CDLL(LIB)
        lib.lif_kernel_version.restype = ctypes.c_int
        if lib.lif_kernel_version() != KERNEL_VERSION:
            raise RuntimeError(f"{os.path.basename(LIB)} has version {lib.lif_kernel_version()}, need {KERNEL_VERSION}")
        fn = lib.lif_run
        fn.restype = ctypes.c_int64
        fn.argtypes = _ARGTYPES
        _lib = fn
    except Exception as e:  # noqa: BLE001 - any failure means: use numpy
        _warn(str(e) or type(e).__name__)
    return _lib
