"""Stage profiler of the cage-net detector (ecps_net.py): numpy against the C kernels.

    PYTHONPATH=src:ecps295 python ecps295/prof_net.py [frames.npy]

One frame of the recorded approach (or the given .npy) is put through the stages of the detector, first with the
numpy code and then with the C kernels (ecps295/_net_kernel.c), and the time of every stage is printed. On the
Orange Pi (A55 core) the numpy stages cost 55 ms per frame, of which 41 ms were the two hot ones.

    ECPS_NET_C=0 python ecps295/prof_net.py     # the numpy stages only
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import ecps_net as N  # noqa: E402


def timeit(fn, n=100):
    fn()
    t0 = time.perf_counter()
    for _ in range(n):
        fn()
    return (time.perf_counter() - t0) / n * 1000


def run(det, g, frame, use_c: bool, kernel) -> dict:
    N._KERNEL, N._KERNEL_TRIED = (kernel if use_c else None), True
    out = {}
    td = N.thin_dark(g)
    out["thin_dark"] = timeit(lambda: N.thin_dark(g))
    out["along_line"] = timeit(lambda: N.along_line(td))
    al = N.along_line(td)
    out["box_median"] = timeit(lambda: N._box_median(al))
    out["strand_mask"] = timeit(lambda: N.strand_mask(al, det.contrast_min, det.snr_min))
    mv = N.strand_mask(al, det.contrast_min, det.snr_min)
    out["grow_rows"] = timeit(lambda: N._grow_rows(mv, det.bridge))
    m = N._grow_rows(mv, det.bridge)
    out["cells_along_rows"] = timeit(lambda: N.cells_along_rows(m, det.similar))
    out["percentile"] = timeit(lambda: float(np.percentile(g, 95)))
    out["lattice"] = timeit(lambda: det.lattice(frame))
    out["analyse"] = timeit(lambda: det.analyse(frame))
    return out


def main(argv: list[str]) -> int:
    path = Path(argv[0]) if argv else HERE / "experiments" / "net_detect_20261204" / "frames_20261203_approach.npy"
    if not path.exists():
        print(f"{path} not found")
        return 1
    frame = np.asarray(np.load(path)[0])
    g = np.ascontiguousarray(frame, np.float32)
    det = N.NetDetector({})
    kernel = N._kernel()
    print(f"frame {frame.shape} from {path.name}; C kernels: {'yes' if kernel else 'no'}")
    np_out = run(det, g, frame, use_c=False, kernel=kernel)
    c_out = run(det, g, frame, use_c=True, kernel=kernel) if kernel else {}
    print(f"{'stage':<18}{'numpy ms':>11}{'C ms':>11}{'speedup':>10}")
    for k in np_out:
        a = np_out[k]
        b = c_out.get(k)
        print(f"{k:<18}{a:11.3f}{b:11.3f}{a / max(b, 1e-9):9.1f}x" if b is not None else f"{k:<18}{a:11.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
