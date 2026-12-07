"""The C kernel of LIFNetwork.run() must be bit-identical to the numpy step() path.

Every comparison is exact: np.array_equal plus equality of the raw bit patterns
(so even -0.0 vs +0.0 would fail), and the RNG state must match afterwards.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest
from scipy import sparse

from flydrones.brain import _lif_c
from flydrones.brain.lif import LIFNetwork, LIFParams

ROOT = Path(__file__).resolve().parents[1]

pytestmark = pytest.mark.skipif(_lif_c.load() is None, reason="LIF C kernel could not be built here")


@pytest.fixture(autouse=True)
def _c_enabled(monkeypatch):
    monkeypatch.delenv("FLYDRONES_LIF_C", raising=False)


# ---------------------------------------------------------------- helpers
def as_c(net: LIFNetwork) -> LIFNetwork:
    """Force the C path and fail if run() ever declines it."""
    net.use_c = True
    net.c_calls = 0
    orig = net._run_c

    def spy(steps, record):
        out = orig(steps, record)
        assert out is not None, "C path declined"
        net.c_calls += 1
        return out

    net._run_c = spy
    return net


def as_py(net: LIFNetwork) -> LIFNetwork:
    net.use_c = False
    net.dense_steps = net.sparse_steps = 0
    orig = net._propagate

    def spy(spk):
        total = int((net._indptr[spk + 1] - net._indptr[spk]).sum())
        if total > 0.25 * net._indices.size:
            net.dense_steps += 1
        elif total:
            net.sparse_steps += 1
        return orig(spk)

    net._propagate = spy
    return net


def same(a: np.ndarray, b: np.ndarray, what: str) -> None:
    assert a.dtype == b.dtype and a.shape == b.shape, f"{what}: {a.dtype}{a.shape} vs {b.dtype}{b.shape}"
    assert np.array_equal(a, b), f"{what}: values differ"
    if a.dtype.kind == "f":
        u = np.uint32 if a.dtype.itemsize == 4 else np.uint64
        assert np.array_equal(a.view(u), b.view(u)), f"{what}: bit patterns differ"


def same_rng(a: np.random.Generator, b: np.random.Generator) -> bool:
    def eq(x, y):
        if isinstance(x, dict):
            return isinstance(y, dict) and x.keys() == y.keys() and all(eq(x[k], y[k]) for k in x)
        if isinstance(x, np.ndarray):
            return isinstance(y, np.ndarray) and x.dtype == y.dtype and np.array_equal(x, y)
        return type(x) is type(y) and x == y

    return eq(a.bit_generator.state, b.bit_generator.state)


def same_state(c: LIFNetwork, py: LIFNetwork) -> None:
    same(c.v, py.v, "v")
    same(c.g, py.g, "g")
    same(c._buf, py._buf, "_buf")
    same(c._tmp, py._tmp, "_tmp")
    assert type(c._t) is type(py._t) and c._t == py._t
    assert c.t_ms == py.t_ms
    assert c._ref_idx.dtype == py._ref_idx.dtype and c._ref_left.dtype == py._ref_left.dtype
    assert np.unique(py._ref_idx).size == py._ref_idx.size
    assert dict(zip(c._ref_idx.tolist(), c._ref_left.tolist())) == dict(zip(py._ref_idx.tolist(), py._ref_left.tolist()))
    assert (c.stats.steps, c.stats.spikes, c.stats.synaptic_events) == (
        py.stats.steps, py.stats.spikes, py.stats.synaptic_events)
    assert same_rng(c.rng, py.rng)


def same_out(oc, op) -> None:
    (cc, rc), (cp, rp) = oc, op
    same(cc, cp, "counts")
    assert len(rc) == len(rp), f"raster length {len(rc)} vs {len(rp)}"
    for (tc, pc), (tp, pp) in zip(rc, rp):
        assert type(tc) is type(tp) and tc == tp
        same(pc, pp, "raster positions")


def run_both(c, py, ms, record=None):
    oc, op = c.run(ms, record=record), py.run(ms, record=record)
    same_out(oc, op)
    same_state(c, py)
    return op


def random_net(n, density, seed, scale=30.0, **lif):
    rs = np.random.default_rng(seed)
    W = sparse.random(n, n, density=density, format="csc", dtype=np.float32, random_state=rs,
                      data_rvs=lambda k: (rs.standard_normal(k) * scale).astype(np.float32))
    p = LIFParams(**{"noise_mv": 0.0, **lif})
    return as_c(LIFNetwork(W, p, seed=seed)), as_py(LIFNetwork(W, p, seed=seed))


# ---------------------------------------------------------------- findings
@pytest.mark.parametrize("bitgen", [np.random.PCG64, np.random.MT19937, np.random.Philox, np.random.SFC64])
@pytest.mark.parametrize("n_in", [1, 2, 3, 7, 8, 64, 65, 201])
def test_rng_one_draw_equals_per_step_draws(bitgen, n_in):
    """rng.random((steps, n_in), float32) == steps calls of rng.random(n_in, float32), also for odd n_in
    (PCG64 hands out 32-bit halves of a 64-bit output and keeps the spare half in its state)."""
    for pre in (0, 1, 3):  # leave a buffered 32-bit half behind first
        r1, r2 = np.random.Generator(bitgen(11)), np.random.Generator(bitgen(11))
        if pre:
            r1.random(pre, dtype=np.float32)
            r2.random(pre, dtype=np.float32)
        for steps in (1, 2, 100):
            a = np.stack([r1.random(n_in, dtype=np.float32) for _ in range(steps)])
            b = r2.random((steps, n_in), dtype=np.float32)
            same(a, b, "uniforms")
            assert same_rng(r1, r2)


def test_scipy_csc_float32_matvec_accumulates_in_float32_column_order():
    """The dense path of _propagate is (W @ s) for float32 csc W: scipy's csc_matvec adds
    Yx[i] += Ax[ii] * Xx[j] into a float32 result, column by column."""
    big = np.float32(2**24)
    vals = np.array([big, 1, 1, 1], np.float32)
    x = np.ones(4, np.float32)
    fwd = sparse.csc_matrix((vals, (np.zeros(4, int), np.arange(4))), shape=(1, 4))
    rev = sparse.csc_matrix((vals[::-1].copy(), (np.zeros(4, int), np.arange(4))), shape=(1, 4))
    yf, yr = fwd @ x, rev @ x
    assert yf.dtype == np.float32
    assert yf[0] == big  # float32, column order: 2^24 + 1 rounds back to 2^24 three times
    assert yr[0] == np.float32(2**24 + 4)  # 3 + 2^24 rounds up to 2^24 + 4
    assert np.float32(np.float64(big) + 3.0) == np.float32(2**24 + 4)  # a float64 accumulator would give this


# ---------------------------------------------------------------- (a) the real brain
def _brain_pair():
    sys.path[:0] = [str(ROOT / "ecps295")]
    try:
        from envs import ECPS295_SAFETY_20FT
    finally:
        sys.path.remove(str(ROOT / "ecps295"))
    from flydrones.brain import Brain, load_connectome
    from flydrones.config import load_config

    cfg = load_config(str(ROOT / "ecps295/minifly/s7_w2map.yaml"),
                      {"safety": dict(ECPS295_SAFETY_20FT), "brain": {"seed": 0}})
    npz = ROOT / "ecps295/minifly/minifly_v4.npz"

    def connectome():
        if npz.exists():
            return load_connectome(str(npz))
        sys.path[:0] = [str(ROOT / "ecps295")]
        try:
            import my_minifly
        finally:
            sys.path.remove(str(ROOT / "ecps295"))
        return my_minifly.v4()  # deterministic (seed 7): the same graph as minifly_v4.npz

    bc, bp = Brain(connectome(), cfg), Brain(connectome(), cfg)
    as_c(bc.net)
    as_py(bp.net)
    return bc, bp


def test_real_brain_300_ticks_bit_identical():
    bc, bp = _brain_pair()
    assert (bc.net.n, bc.net.W.nnz) == (982, 6115)
    same(bc.net.bias, bp.net.bias, "bias")
    rng = np.random.default_rng(2026)
    groups = [k for k in bc.input_specs if bc.connectome.group(k).size]
    n_spikes = 0
    for tick in range(300):
        inp = {}
        for k in groups:
            r = rng.uniform(0, 200, size=bc.connectome.group(k).size)
            r[rng.random(r.size) < 0.3] = 0.0
            if rng.random() < 0.1:
                r[:] = 0.0
            inp[k] = r
        if tick % 37 == 5:
            inp = {k: 0.0 for k in groups}  # no input at all this tick
        rc, rp = bc.tick(inp, ms=50.0), bp.tick(inp, ms=50.0)
        assert rc == rp
        same(bc.last_counts, bp.last_counts, "counts")
        same_out((bc.last_counts, bc.last_raster), (bp.last_counts, bp.last_raster))
        same_state(bc.net, bp.net)
        n_spikes = bp.net.stats.spikes
    assert bc.net.c_calls == 300
    assert n_spikes > 1000 and bp.net.sparse_steps > 0


# ---------------------------------------------------------------- (b) dense propagation
def test_dense_burst_path_bit_identical():
    c, py = random_net(400, 0.05, seed=3)
    rec = np.arange(0, 400, 3)
    rs = np.random.default_rng(4)
    for i in range(40):
        if i % 4 == 0:  # synchronous burst: > 25 % of the synapses fire in one step
            idx = rs.choice(400, 260, replace=False)
            c.inject(idx, 400.0)  # dv = dt/tau_m * g = 10 mV: all of them spike in the next step
            py.inject(idx, 400.0)
        idx = rs.choice(400, 60, replace=False)
        rates = rs.uniform(0, 400, 60).astype(np.float32)
        c.set_input(idx, rates)
        py.set_input(idx, rates)
        run_both(c, py, [50.0, 7.5, 0.5, 23.3][i % 4], record=rec)
    assert py.dense_steps >= 8 and py.sparse_steps >= 10


# ---------------------------------------------------------------- (c) odd / even input counts
@pytest.mark.parametrize("n_in", [1, 2, 7, 8, 63, 64, 101])
def test_input_counts_bit_identical(n_in):
    c, py = random_net(300, 0.03, seed=n_in)
    rs = np.random.default_rng(100 + n_in)
    for i, ms in enumerate([50.0, 0.5, 1.0, 7.3, 50.0, 100.0, 0.5, 49.9, 50.0, 50.0] * 3):
        idx = rs.choice(300, n_in, replace=True)  # duplicates allowed (np.add.at)
        rates = rs.uniform(0, 200, n_in)
        rates[rs.random(n_in) < 0.2] = 0.0
        if n_in == 1:
            rates[:] = 150.0  # keep the single input alive
        c.set_input(idx, rates)
        py.set_input(idx, rates)
        run_both(c, py, ms, record=None if i % 3 == 0 else np.arange(0, 300, 2))
    assert py.stats.spikes > 0


# ---------------------------------------------------------------- (d) no input
def test_no_input_bit_identical():
    c, py = random_net(300, 0.03, seed=9)
    before = py.rng.bit_generator.state
    for i in range(20):
        if i % 5 == 0:
            idx = np.arange(i, 300, 4)
            c.inject(idx, 150.0)
            py.inject(idx, 150.0)
        run_both(c, py, 50.0, record=np.arange(300))
    assert py.rng.bit_generator.state == before and py.stats.spikes > 0


# ---------------------------------------------------------------- (e) inject / set_bias between runs
def test_inject_and_bias_between_runs():
    c, py = random_net(300, 0.03, seed=5)
    rs = np.random.default_rng(6)
    idx = rs.choice(300, 40, replace=False)
    for net in (c, py):
        net.set_input(idx, 80.0)
    for i in range(30):
        b_idx = rs.choice(300, 30, replace=False)
        mv = rs.uniform(-5, 12, 30)
        j_idx = rs.choice(300, 20)
        j_mv = float(rs.uniform(-20, 40))
        for net in (c, py):
            net.set_bias(b_idx, mv)
            if i % 2:
                net.set_bias(b_idx[:3], 3.7)
            net.inject(j_idx, j_mv)
        run_both(c, py, 50.0, record=np.arange(0, 300, 5))
    assert py.stats.spikes > 0


# ---------------------------------------------------------------- (f) mixing paths, chunked kernel, fallbacks
def test_alternating_paths_and_chunked_kernel():
    c, py = random_net(300, 0.03, seed=12)
    c._c_spk_cap = 300  # room for exactly one worst-case step: the kernel returns after every step
    idx = np.arange(0, 300, 7)
    for net in (c, py):
        net.set_input(idx, 120.0)
    for i in range(12):
        c.use_c = i % 3 != 2  # every third run through numpy on the same object
        run_both(c, py, 50.0, record=np.arange(0, 300, 2))
    c.use_c = True
    c._c_spk_cap = 1 << 20
    run_both(c, py, 2000.0, record=np.arange(0, 300, 2))  # one long run (4000 steps)
    assert c.c_calls == 9 and py.stats.spikes > 0


def test_brain_copy_uses_c_and_matches():
    c, py = random_net(200, 0.04, seed=21)
    c2, p2 = as_c(c.copy(seed=5)), as_py(py.copy(seed=5))
    p2.use_c = False
    for net in (c2, p2):
        net.set_input(np.arange(0, 200, 3), 150.0)
    for _ in range(5):
        run_both(c2, p2, 50.0, record=np.arange(200))
    assert c2.c_calls == 5


def test_built_kernel_has_no_fused_multiply_add():
    """-ffp-contract=off must hold: a fused v + x*k_v changes results (gcc fuses by default on aarch64)."""
    import re
    import shutil
    import subprocess

    objdump = shutil.which("objdump")
    if not objdump:
        pytest.skip("objdump not available")
    asm = subprocess.run([objdump, "-d", _lif_c.LIB], capture_output=True, text=True).stdout
    assert "lif_run" in asm
    fused = re.findall(r"\b(v?fn?m(?:add|sub|la|ls)\w*)\b", asm)
    assert not fused, f"fused multiply-add in {_lif_c.LIB}: {sorted(set(fused))}"


def test_noise_and_env_switch_use_numpy(monkeypatch):
    net = LIFNetwork(sparse.csc_matrix((3, 3), dtype=np.float32), LIFParams(noise_mv=0.5))
    assert net._run_c(10, None) is None
    net = LIFNetwork(sparse.csc_matrix((3, 3), dtype=np.float32), LIFParams(noise_mv=0.0))

    def boom(*a):
        raise AssertionError("C path used despite FLYDRONES_LIF_C=0")

    net._run_c = boom
    monkeypatch.setenv("FLYDRONES_LIF_C", "0")
    net.run(5.0)
