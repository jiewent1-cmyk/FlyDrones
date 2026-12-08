"""MiniFly v5 (denser compound eye + retinotopic looming): v4 must not change, v5 must keep v4's mean drive.

Run: PYTHONPATH=src:ecps295 python3 -m pytest -q tests/test_brain_v5.py
"""

from __future__ import annotations

import hashlib
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
for p in (ROOT / "src", ROOT / "ecps295", Path(__file__).resolve().parent):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from ecps_retina import EcpsRetina  # noqa: E402
from my_minifly import V5_PATCHES, v2, v3, v4, v5  # noqa: E402
from v4_golden import GOLDEN, v4_features  # noqa: E402

from flydrones.brain.connectome import GroupSpec  # noqa: E402
from flydrones.brain.synthetic import build_minifly, loom_patch_multipliers  # noqa: E402
from flydrones.config import load_config  # noqa: E402
from flydrones.senses.encoder import InputEncoder  # noqa: E402

CFG_V4 = ROOT / "ecps295" / "minifly" / "s7_w2map.yaml"
CFG_V5 = ROOT / "ecps295" / "minifly" / "s7_w2map_v5.yaml"

# sha256 over (CSC data, indices, indptr, types, sides), recorded on 9cc45c6 before any v5 edit
HASH_BEFORE = {
    "build_minifly": "3137d513d2836602f36d0f1b78a939aaf949369a97bf450414bfe185086e2068",
    "v2": "9ea8e2dc7606cc288a11b49adef12a644057f2402e8582023f1e4f07039d50a0",
    "v3": "ca7802b4e00aac1a31032f3bd8cd81eafbb9c3702c1e502aa78c96f16e6b9b02",
    "v4": "c8297d70e9de020daa7a1098d8e7a3a783dc18b6964d6324fdef92575e4d3159",
}


def con_hash(c) -> str:
    W = c.weights.tocsc()
    m = hashlib.sha256()
    for a in (W.data, W.indices, W.indptr):
        m.update(np.ascontiguousarray(a).tobytes())
    m.update("|".join(c.types).encode())
    m.update("|".join(c.sides).encode())
    return m.hexdigest()


@pytest.fixture(scope="module")
def c4():
    return v4()


@pytest.fixture(scope="module")
def c5():
    return v5()


def _encoder(con, cfg):
    con.resolve_groups({k: GroupSpec.from_dict(k, v) for k, v in cfg["inputs"].items()})
    return InputEncoder(con, cfg)


def _idx(con, typ, side):
    return np.flatnonzero((con.types == typ) & (con.sides == side))


# ------------------------------------------------------------------ v4 unchanged
@pytest.mark.parametrize("name,fn", [("build_minifly", build_minifly), ("v2", v2), ("v3", v3), ("v4", v4)])
def test_v4_connectomes_unchanged(name, fn):
    assert con_hash(fn()) == HASH_BEFORE[name]


def test_v4_connectome_explicit_defaults_unchanged():
    assert con_hash(build_minifly(7, grid=(6, 8), loom_patches=None)) == HASH_BEFORE["build_minifly"]


def test_v4_retina_features_unchanged():
    gold = np.load(GOLDEN)
    now = v4_features(str(CFG_V4))
    assert set(gold.files) == set(now)
    for k in gold.files:
        assert np.array_equal(gold[k], now[k]), k


# ------------------------------------------------------------------ v5 sizes and drive
def test_v5_sizes(c5):
    for s in "LR":
        assert _idx(c5, "R1-R6", s).size == 384
        for t in ("T4a", "T4b", "T4c", "T4d"):
            assert _idx(c5, t, s).size == 192
        assert _idx(c5, "LPLC2", s).size == 24
        assert _idx(c5, "LC4", s).size == 12
    assert c5.meta["grid"] == [12, 16] and c5.meta["loom_patches"] == list(V5_PATCHES)


def test_v5_downstream_populations_as_v4(c4, c5):
    for t in sorted(set(c4.types) - {"R1-R6", "T4a", "T4b", "T4c", "T4d"}):
        for s in "LR":
            assert _idx(c5, t, s).size == _idx(c4, t, s).size, (t, s)


SEEDS = range(7, 15)  # expected in-degree = mean over brain seeds (R1-R6 -> PVLP is ~16 connections per side and seed)


@pytest.fixture(scope="module")
def many():
    return [(v4(s), v5(s)) for s in SEEDS]


def _in_degree(con, post):
    eye = ("R1-R6", "T4a", "T4b", "T4c", "T4d")
    W = (con.weights.tocsr() != 0).astype(np.int32)
    q = np.concatenate([_idx(con, post, s) for s in "LR"])
    pre_eye = np.flatnonzero(np.isin(con.types, eye))
    return W[q].sum() / q.size, W[q][:, pre_eye].sum() / q.size


@pytest.mark.parametrize("post", ["HS", "VS", "LPi_h", "LPi_v", "PVLP"])
def test_v5_in_degree_matches_v4(many, post):
    """expected number of incoming connections (all sources, and from the eye: R1-R6 + T4) within 15 % of v4"""
    a = np.mean([_in_degree(c4, post) for c4, _ in many], axis=0)
    b = np.mean([_in_degree(c5, post) for _, c5 in many], axis=0)
    assert abs(b[0] / a[0] - 1) < 0.15, (post, a, b)
    if a[1] > 0:
        assert abs(b[1] / a[1] - 1) < 0.15, (post, a, b)
    # the projection probabilities are scaled exactly: same expectation by construction
    if post == "HS":
        c5 = many[0][1]
        assert abs(_in_degree(c5, post)[1] / _in_degree(many[0][0], post)[1] - 1) < 0.15  # seed 7 itself


def test_patch_multipliers_normalised():
    m = loom_patch_multipliers((3, 4), (0.5, 0.8, 1.1, 1.6), (0.8, 1.4, 0.8))
    for s in "LR":
        assert m[s].shape == (3, 4)
        assert abs(m[s].mean() - 1.0) < 1e-12
        assert m[s][1].mean() > m[s][0].mean() and m[s][1].mean() > m[s][2].mean()  # middle row weighs most
    assert m["L"][:, 3].mean() > m["L"][:, 0].mean()  # L eye: midline = rightmost column
    assert m["R"][:, 0].mean() > m["R"][:, 3].mean()  # R eye: midline = leftmost column
    m2 = loom_patch_multipliers((3, 4), (1.0, 2.0, 3.0, 4.0), (1.0, 1.0, 1.0))
    assert abs(m2["L"].mean() - 1.0) < 1e-12


def test_v5_looming_synapses_follow_patch_multiplier(c5):
    m = loom_patch_multipliers(V5_PATCHES)
    W = c5.weights.tocsc()
    for s in "LR":
        lp, pv = _idx(c5, "LPLC2", s), _idx(c5, "PVLP", s)
        w = np.asarray(np.abs(W[pv][:, lp]).sum(axis=0)).ravel()  # synapses from each LPLC2 neuron onto PVLP
        per_patch = np.array([w[2 * p : 2 * p + 2].sum() for p in range(12)])
        # heaviest patch (frontal column, middle row) clearly above the lightest (peripheral column, top/bottom row)
        assert per_patch[np.argmax(m[s].ravel())] > 2.0 * per_patch[np.argmin(m[s].ravel())]


def test_encoder_maps_lplc2_to_patch(c5):
    cfg = load_config(str(CFG_V5))
    enc = _encoder(c5, cfg)
    assert cfg["inputs"]["LPLC2_L"]["feature"] == "loom_local" and cfg["inputs"]["LC4_R"]["feature"] == "loom_speed_local"
    assert np.array_equal(enc._cells("LPLC2_L", 12), np.arange(24) // 2)
    assert np.array_equal(enc._cells("LC4_L", 12), np.arange(12))


def _looming_frames(patch: tuple[int, int], eye: str, n: int = 10) -> list[np.ndarray]:
    """192 x 144 frames: a static textured background and an approaching textured object inside a single 4 x 4-cell
    patch. The object grows 15 % per frame (time to contact ~0.35 s at 20 Hz), its texture zooms with it, and it stays
    3 px inside the patch (box blur 2 + gradient) until its last frame fills the patch."""
    from v4_golden import _sample, _texture

    tex = _texture(seed=9)
    bg = _sample(tex, 240.0, 180.0, 1.0, 192, 144)
    pr, pc = patch
    ph, pw = 144 // 3, 96 // 4  # patch size in pixels (4 cells of 12 rows x 4 cells of 6 px)
    y0, x0 = pr * ph, (0 if eye == "L" else 96) + pc * pw
    cy, cx = y0 + ph / 2, x0 + pw / 2
    m = 3
    out = []
    for k in range(n):
        s = 1.15**k
        hy, hx = min(ph / 2 - m, 6.0 * s), min(pw / 2 - m, 6.0 * s * pw / ph)
        ya, yb, xa, xb = int(round(cy - hy)), int(round(cy + hy)), int(round(cx - hx)), int(round(cx + hx))
        img = bg.copy()
        obj = _sample(tex, 100.0, 90.0, 1.5 * s, xb - xa, yb - ya)  # texture fixed to the object, zooming with it
        img[ya:yb, xa:xb] = 0.25 + 0.5 * obj  # a darker box than the scene around it
        out.append(np.clip(img * 255, 0, 255).astype(np.uint8))
    return out


@pytest.mark.parametrize("eye,patch", [("L", (1, 3)), ("R", (0, 1)), ("L", (2, 0))])
def test_local_looming_drives_only_its_patch(c5, eye, patch):
    cfg = load_config(str(CFG_V5))
    ret = EcpsRetina.from_config(cfg)
    enc = _encoder(c5, cfg)
    p = patch[0] * 4 + patch[1]
    seen = np.zeros(24)
    other_eye = 0.0
    for f in _looming_frames(patch, eye):
        vf = ret.encode(f)
        r = enc.encode(vf)
        seen = np.maximum(seen, r[f"LPLC2_{eye}"])
        other_eye = max(other_eye, float(r[f"LPLC2_{'R' if eye == 'L' else 'L'}"].max()))
    on = np.flatnonzero(seen > 0)
    assert seen[2 * p] > 50 and seen[2 * p + 1] > 50, seen.reshape(12, 2)
    assert set(on) <= {2 * p, 2 * p + 1}, seen.reshape(12, 2)
    assert other_eye == 0.0


def test_uniform_looming_drives_pvlp_as_v4(c4, c5):
    """loom (v4) / loom_local (v5) = 0.5 everywhere -> total LPLC2 -> PVLP drive per side within 5 % of v4"""
    from flydrones.senses.retina import EyeFeatures, VisualFrame

    out = []
    for con, cfg_path, feat, shape in ((c4, CFG_V4, "loom", (6, 8)), (c5, CFG_V5, "loom_local", (3, 4))):
        cfg = load_config(str(cfg_path))
        enc = _encoder(con, cfg)
        g = np.full(shape, 0.5, np.float32)
        vf = VisualFrame({e: EyeFeatures({feat: g}) for e in "LR"})
        rates = enc.encode(vf)
        W = con.weights.tocsr()
        d = []
        for s in "LR":
            lp, pv = con.group(f"LPLC2_{s}"), _idx(con, "PVLP", s)
            d.append(float((W[pv][:, lp] @ rates[f"LPLC2_{s}"]).sum()))
        out.append(np.array(d))
    ratio = out[1].sum() / out[0].sum()
    assert abs(ratio - 1) < 0.05, (out, ratio)
