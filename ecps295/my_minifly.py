"""Custom MiniFly connectomes for the ECPS295 drone (TechRoute §10 S2).

Every variant starts from the upstream synthetic MiniFly (flydrones.brain.synthetic.build_minifly, same seed) and
only ADDS neurons and synapses, so all upstream pathways are bit-identical and the signs stay biological
(excitatory / inhibitory per cell type).

v2  LCb: "frontal blanking" columnar cells. The G4 suite showed that a plain (textureless) wall never drives the
    flow-based looming detectors: once it fills the view nothing moves and it even hides the textured floor.
    LCb cells receive EcpsRetina's `blank` feature (sudden loss of texture in the central field) and feed the
    looming integrators PVLP (-> DNp03 saccade + brake) with a weak drive to the giant fibre DNp01.

    python my_minifly.py v2 --out minifly/minifly_v2.npz
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from scipy import sparse

from flydrones.brain.connectome import Connectome
from flydrones.brain.synthetic import build_minifly


class Builder:
    """Append populations and synapses to an existing connectome (upstream neurons keep their indices)."""

    def __init__(self, base: Connectome, seed: int = 11):
        self.base = base
        self.rng = np.random.default_rng(seed)
        self.types = list(base.types)
        self.sides = list(base.sides)
        self.sign = np.sign(np.asarray(base.weights.sum(axis=0)).ravel())  # presynaptic sign per upstream neuron
        self.sign[self.sign == 0] = 1.0
        self.new_sign: list[float] = []
        self.rows: list[np.ndarray] = []
        self.cols: list[np.ndarray] = []
        self.vals: list[np.ndarray] = []

    def add(self, name: str, n: int, side: str, sign: float) -> np.ndarray:
        start = len(self.types)
        self.types += [name] * n
        self.sides += [side] * n
        self.new_sign += [sign] * n
        return np.arange(start, start + n)

    def g(self, name: str, side: str) -> np.ndarray:
        t, s = np.asarray(self.types), np.asarray(self.sides)
        return np.flatnonzero((t == name) & (s == side))

    def connect(self, pre: np.ndarray, post: np.ndarray, syn: float, p: float = 1.0, jitter: float = 0.3) -> None:
        P, Q = np.meshgrid(pre, post)
        mask = self.rng.random(P.shape) < p
        w = np.clip(np.round(syn * (1 + jitter * self.rng.standard_normal(P.shape))), 1, None)
        self.rows.append(Q[mask])
        self.cols.append(P[mask])
        self.vals.append(w[mask])

    def build(self, name: str, meta: dict) -> Connectome:
        n0, n = self.base.n, len(self.types)
        sign = np.concatenate([self.sign, np.asarray(self.new_sign, dtype=np.float32)])
        W0 = self.base.weights.tocoo()
        r = np.concatenate([W0.row, *self.rows]) if self.rows else W0.row
        c = np.concatenate([W0.col, *self.cols]) if self.cols else W0.col
        add_v = (np.concatenate(self.vals) * sign[np.concatenate(self.cols)]) if self.vals else np.zeros(0)
        v = np.concatenate([W0.data, add_v]).astype(np.float32)
        W = sparse.csc_matrix((v, (r, c)), shape=(n, n), dtype=np.float32)
        return Connectome(
            name=name,
            weights=W,
            types=np.asarray(self.types),
            sides=np.asarray(self.sides),
            superclass=None,
            body_ids=np.arange(n, dtype=np.int64),
            meta={**self.base.meta, **meta, "base": self.base.name, "added_neurons": n - n0},
        )


def v2(seed: int = 7, base: Connectome | None = None) -> Connectome:
    """base: the upstream MiniFly to add to (default build_minifly(seed); v5 passes the 12 x 16 one)."""
    b = Builder(build_minifly(seed) if base is None else base)
    for s in ("L", "R"):
        b.add("LCb", 24, s, +1.0)  # cholinergic columnar; 24 like LPLC2 (12, like LC4, did not move PVLP at all)
    for s in ("L", "R"):
        o = {"L": "R", "R": "L"}[s]
        lcb, pvlp = b.g("LCb", s), b.g("PVLP", s)
        b.connect(lcb, pvlp, 8, p=0.7)  # a bit above LPLC2 -> PVLP (6): blanking has no LC4 partner
        b.connect(lcb, b.g("DNp01", s), 2, p=1.0)  # weaker than looming (3): blanking alone rarely fires the GF
        b.connect(lcb, b.g("PVLP_inh", o), 2, p=0.5)  # joins the left/right competition for the saccade side
    return b.build("minifly-ecps-v2", {"variant": "v2", "notes": "LCb frontal-blanking input -> PVLP/DNp01"})


def v3(seed: int = 7, base: Connectome | None = None) -> Connectome:
    """v2 + LCn "near side" cells (centering response, EcpsRetina `near`).

    LCn_s -> HS_o: the near side's cells drive the OPPOSITE horizontal system, so the drone yaws away from the side
    with the stronger translational flow through the existing optomotor premotor path (HS -> DNg02 / LAL_inh). The
    signature is the same as an ordinary yaw command (one DNg02 up, the other down), so the yaw/throttle decoupling
    still holds. (A first try, LCn_s -> LAL_inh_s, only pulled one DNg02 down: the mean dropped and the decoupling
    would have added to it -> a sink of about -0.5 throttle.) Upstream optomotor alone turns TOWARD the near side.
    LCn_s -> PVLP_inh_o: the opposite DNp03 is held back, so a saccade turns away from the near side too.
    """
    b = Builder(v2(seed, base))  # v2 neurons keep their indices; LCn is appended
    for s in ("L", "R"):
        b.add("LCn", 24, s, +1.0)
    for s in ("L", "R"):
        o = {"L": "R", "R": "L"}[s]
        lcn = b.g("LCn", s)
        b.connect(lcn, b.g("HS", o), 6, p=0.8)  # like T4a -> HS
        b.connect(lcn, b.g("PVLP_inh", o), 3, p=0.5)
    return b.build("minifly-ecps-v3", {"variant": "v3", "notes": "v2 + LCn centering cells -> contra HS, contra PVLP_inh"})


def v4(seed: int = 7, base: Connectome | None = None) -> Connectome:
    """v3 + LCv "something under me" cells -> MDN "moonwalker" descending neurons (backing up).

    Without GPS the flight controller's height follows the downward ToF (EcpsRetina `ventral`: ToF + baro,
    ecps_ventral.VentralCue); flying low over a box pulled it down by 0.4-1 m and the drone climbed through the 1.3 m
    hard fence (S7d). A first v4 sent LCv into the looming integrators (PVLP -> DNp03) like LCb: the drone saccaded
    in place, stayed over the box for 5 s and the fence still fired. In Drosophila the moonwalker descending neurons
    (MDN, 2 per side) drive backward walking when the way ahead is blocked; here LCv_s -> MDN_s and EcpsDecoder's
    retreat backs the drone off along the way it came, then turns. Both sides get the same input (one ToF).
    """
    b = Builder(v3(seed, base))  # v3 neurons keep their indices; LCv and MDN are appended
    for s in ("L", "R"):
        b.add("LCv", 16, s, +1.0)
    for s in ("L", "R"):
        b.add("MDN", 2, s, +1.0)
    for s in ("L", "R"):
        b.connect(b.g("LCv", s), b.g("MDN", s), 6, p=0.8)
    return b.build("minifly-ecps-v4", {"variant": "v4", "notes": "v3 + LCv ventral obstacle cells -> MDN (retreat)"})


V5_GRID = (12, 16)
V5_PATCHES = (3, 4)
V5_LOOM_COLS = (0.5, 0.8, 1.1, 1.6)  # periphery -> midline (frontal)
V5_LOOM_ROWS = (0.8, 1.4, 0.8)  # top / middle (flight path, camera pitched 12 deg down) / bottom (floor)


def v5(seed: int = 7, grid: tuple[int, int] = V5_GRID, loom_patches: tuple[int, int] = V5_PATCHES,
       loom_cols: tuple = V5_LOOM_COLS, loom_rows: tuple = V5_LOOM_ROWS) -> Connectome:
    """v4 on a denser compound eye with retinotopic looming (2026-12-07).

    Upstream MiniFly on a 12 x 16 grid per eye (R1-R6 2 per cell = 384, T4a..d 1 per cell = 192 per eye), every
    downstream population the same size as v4 and the R1-R6 / T4 connection probabilities scaled by 48 / 192, so each
    downstream neuron gets the same expected number of synapses (and mean drive) as in v4. LPLC2 (24 per eye) and LC4
    (12 per eye) read the per-patch looming of a 3 x 4 patch grid (EcpsRetina `loom_local` / `loom_speed_local`,
    config s7_w2map_v5.yaml); their synapses onto PVLP and DNp01 are weighted per patch (frontal columns and the middle
    row more, mean 1.0, so a uniform looming field drives PVLP as in v4). LCb, LCn, LCv, MDN as in v2-v4.
    """
    base = build_minifly(seed, grid=grid, loom_patches=loom_patches, loom_cols=loom_cols, loom_rows=loom_rows)
    c = v4(seed, base)
    c.name = "minifly-ecps-v5"
    c.meta = {**c.meta, "variant": "v5", "notes": "v4 on a 12x16 eye grid + retinotopic LPLC2/LC4 (3x4 patches)"}
    return c


def v5g(seed: int = 7) -> Connectome:
    """Control for v5 (2026-12-07): the 12 x 16 eye of v5, but LPLC2 / LC4 without per-patch weights (they read the
    global loom / loom_speed in configs s7_w2map_v5g.yaml and v5g.yaml). v5 vs v5g isolates the retinotopic looming
    pathway from the denser grid."""
    c = v5(seed, loom_patches=None)
    c.name = "minifly-ecps-v5g"
    c.meta = {**c.meta, "variant": "v5g", "notes": "v5 grid, global looming (no per-patch LPLC2/LC4 weights)"}
    return c


VARIANTS = {"v2": v2, "v3": v3, "v4": v4, "v5": v5, "v5g": v5g}

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("variant", choices=list(VARIANTS))
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    con = VARIANTS[a.variant]()
    if a.variant == "v5":
        base = build_minifly(7, grid=V5_GRID, loom_patches=V5_PATCHES)
    elif a.variant == "v5g":
        base = build_minifly(7, grid=V5_GRID)
    else:
        base = build_minifly(7)
    same = (con.weights[: base.n, : base.n] != base.weights).nnz == 0
    print(con.summary())
    print(
        f"upstream block identical: {same}; added {con.n - base.n} neurons, "
        f"{con.weights.nnz - base.weights.nnz} connections -> {Path(con.save(a.out))}"
    )
