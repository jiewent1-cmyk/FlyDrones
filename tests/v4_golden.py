"""Synthetic frames and the v4 retina feature dump used by tests/test_brain_v5.py.

The golden file tests/data/retina_v4_golden.npz was written by `python tests/v4_golden.py` on 9cc45c6 (before MiniFly
v5 touched the retina); the test recomputes the features with the current code and compares them with np.array_equal.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
for p in (ROOT / "src", ROOT / "ecps295"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

GOLDEN = Path(__file__).resolve().parent / "data" / "retina_v4_golden.npz"
FEATS = ("brightness", "ftb", "btf", "up", "down", "loom", "loom_speed", "blank", "near", "ventral")


def _texture(seed: int = 3, w: int = 480, h: int = 360) -> np.ndarray:
    rng = np.random.default_rng(seed)
    img = np.zeros((h, w))
    for cell, amp in ((40, 1.0), (12, 0.6), (4, 0.3)):
        g = rng.uniform(-1, 1, (h // cell + 2, w // cell + 2))
        img += amp * np.kron(g, np.ones((cell, cell)))[:h, :w]
    return (img - img.min()) / (img.max() - img.min())


def _sample(tex: np.ndarray, cx: float, cy: float, scale: float, w: int, h: int) -> np.ndarray:
    """Bilinear view of tex: output pixel (x, y) shows tex at (cx + (x - w/2) / scale, cy + (y - h/2) / scale)."""
    x = cx + (np.arange(w) + 0.5 - w / 2) / scale
    y = cy + (np.arange(h) + 0.5 - h / 2) / scale
    X, Y = np.meshgrid(x, y)
    x0, y0 = np.floor(X).astype(int), np.floor(Y).astype(int)
    fx, fy = X - x0, Y - y0
    H, W = tex.shape
    x0, y0 = np.clip(x0, 0, W - 2), np.clip(y0, 0, H - 2)
    a, b = tex[y0, x0], tex[y0, x0 + 1]
    c, d = tex[y0 + 1, x0], tex[y0 + 1, x0 + 1]
    return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy


def frames(w: int = 192, h: int = 144) -> list[np.ndarray]:
    """24 uint8 gray frames: pan right, then pan down, then an expanding approach, then a textureless block that grows
    in the centre of the right half (blank cue), with sensor noise."""
    tex = _texture()
    rng = np.random.default_rng(5)
    out = []
    cx, cy, s = 240.0, 180.0, 1.0
    for k in range(24):
        if k < 6:
            cx += 3.0
        elif k < 12:
            cy += 2.5
        else:
            s *= 1.06
        img = _sample(tex, cx, cy, s, w, h)
        if k >= 18:
            half = int((k - 16) * w / 24)
            img[h // 2 - half // 2 : h // 2 + half // 2, w // 2 : w // 2 + half] = 0.5
        img = img + rng.standard_normal(img.shape) * 0.01
        out.append(np.clip(img * 255, 0, 255).astype(np.uint8))
    return out


def v4_features(cfg_path: str | None = None) -> dict[str, np.ndarray]:
    """Run frames() through Retina (defaults) and EcpsRetina (s7_w2map) and stack every grid and scalar."""
    from ecps_retina import EcpsRetina

    from flydrones.config import load_config
    from flydrones.senses import Retina

    cfg_path = cfg_path or str(ROOT / "ecps295" / "minifly" / "s7_w2map.yaml")
    out: dict[str, list] = {}
    for tag, r in (("up", Retina.from_config(load_config())), ("ecps", EcpsRetina.from_config(load_config(cfg_path)))):
        for k, f in enumerate(frames()):
            if tag == "ecps":
                r.yaw_rate_dps = 3.0 if k % 5 else 20.0
                r.tof = None
            vf = r.encode(f)
            for e in "LR":
                for name in FEATS:
                    g = vf.eyes[e].grids.get(name)
                    if g is not None:
                        out.setdefault(f"{tag}_{e}_{name}", []).append(np.asarray(g))
            out.setdefault(f"{tag}_scalars", []).append(np.array([vf.expansion, vf.rotation, vf.vertical], np.float64))
    return {k: np.stack(v) for k, v in out.items()}


if __name__ == "__main__":
    # the golden file must come from the code BEFORE MiniFly v5: run this from a checkout of 9cc45c6 (with this file
    # copied in), never on a tree whose retina has changed; --force to overwrite
    if GOLDEN.exists() and "--force" not in sys.argv:
        sys.exit(f"{GOLDEN} exists; it must stay the pre-v5 reference (--force to overwrite)")
    GOLDEN.parent.mkdir(parents=True, exist_ok=True)
    feats = v4_features()
    np.savez_compressed(GOLDEN, **feats)
    print(GOLDEN, {k: v.shape for k, v in feats.items()})
    print("loom max", feats["ecps_L_loom"].max(), feats["ecps_R_loom"].max(), "blank max", feats["ecps_R_blank"].max())
