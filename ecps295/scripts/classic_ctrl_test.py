"""Offline tests of classic_ctrl.ClassicController (control C) and the `classic` arm. Plain asserts, prints N/N pass.

Sign convention (flydrones.motor.FlightCommand, rl/episode.py, rl.gates smoke "box left: saccade turns right"):
+yaw = clockwise = turn RIGHT. A nearer surface on the right (more front-to-back flow, more looming, closer ToF) must
give yaw < 0 (turn left, away), exactly as EcpsDecoder turns away from DNp03_R; test_sign_matches_decoder checks both.

cd ecps295 && PYTHONPATH=../src:. python scripts/classic_ctrl_test.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

E = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(E))

from classic_ctrl import CLASSIC_DEFAULT, ClassicController  # noqa: E402

from flydrones.senses.retina import EyeFeatures, VisualFrame  # noqa: E402

DT = 0.05
ROWS, COLS = 6, 8


def vf(of=(0.0, 0.0), loom=(0.0, 0.0), blank=(0.0, 0.0), near=(0.0, 0.0), ventral=0.0, expansion=0.0, btf=(0.0, 0.0)):
    eyes = {}
    for i, e in enumerate("LR"):
        g = {
            "ftb": np.full((ROWS, COLS), of[i], np.float32),
            "btf": np.full((ROWS, COLS), btf[i], np.float32),
            "loom": np.full((ROWS, COLS), loom[i], np.float32),
            "blank": np.full((ROWS, COLS), blank[i], np.float32),
            "near": np.full((ROWS, COLS), near[i], np.float32),
            "ventral": np.full((ROWS, COLS), ventral, np.float32),
        }
        eyes[e] = EyeFeatures(g)
    return VisualFrame(eyes, expansion=expansion)


def ctrl(**over) -> ClassicController:
    cfg = {"decoder": {"cruise": 0.5, "settle_s": 0.5, "smoothing": 0.2, "deadzone": 0.04}, "classic": over}
    return ClassicController(cfg, cell_px=6.0, of_rows=(2, 6), of_outer=3)


def settle(c: ClassicController, v=None, yaw=0.0):
    cmd = None
    for _ in range(int(c.settle_s / DT) + 1):
        cmd = c.update(v if v is not None else vf(), yaw, DT)
    return cmd


def run(c, v, n, yaw=0.0):
    return [c.update(v, yaw, DT) for _ in range(n)]


def exp_for_ttc(ttc_s: float, cell_px: float = 6.0) -> float:
    """Retina expansion slope (px / frame per cell) that gives this time to contact."""
    return cell_px * DT / ttc_s


def test_symmetric_no_yaw():
    c = ctrl()
    settle(c)
    cmds = run(c, vf(of=(0.3, 0.3)), 40)
    assert all(x.yaw == 0.0 for x in cmds), [x.yaw for x in cmds]
    assert cmds[-1].forward > 0.2 and not cmds[-1].escape


def test_more_flow_right_turns_left():
    c = ctrl()
    settle(c)
    cmds = run(c, vf(of=(0.1, 0.4)), 30)
    assert cmds[-1].yaw < -0.1, cmds[-1].yaw  # nearer right wall -> turn left (counter-clockwise)
    c = ctrl()
    settle(c)
    assert run(c, vf(of=(0.4, 0.1)), 30)[-1].yaw > 0.1


def test_sign_matches_decoder():
    """EcpsDecoder (s7_w2map config) turns away from a right-side DNp03 threat with yaw < 0: same convention."""
    from ecps_decoder import EcpsDecoder

    from flydrones.config import load_config

    cfg = load_config(str(E / "minifly" / "s7_w2map.yaml"))
    d = EcpsDecoder(cfg)
    for _ in range(int(d.settle_s / DT) + 2):
        d.update({"DNp03_L": 0.0, "DNp03_R": 0.0}, DT)
    cmd = None
    for _ in range(5):
        cmd = d.update({"DNp03_L": 0.0, "DNp03_R": 80.0}, DT)
    assert cmd.escape and cmd.yaw < 0, cmd
    c = ctrl()
    settle(c)
    cmd = c.update(vf(loom=(0.0, 0.8), expansion=exp_for_ttc(0.3)), 0.0, DT)
    assert cmd.escape and cmd.yaw < 0, cmd


def test_derotation():
    """Yawing right adds front-to-back flow in the left eye and back-to-front in the right one; with the gyro that
    pattern is rotation, not a nearer left wall, so the centering yaw stays ~0 instead of reinforcing the turn."""
    from classic_ctrl import DEROT_PER_DPS

    c = ctrl()
    settle(c)
    g = 20.0
    r = DEROT_PER_DPS * g
    cmds = run(c, vf(of=(0.2 + r, 0.2 - r)), 30, yaw=g)
    assert abs(cmds[-1].yaw) < 0.05, cmds[-1].yaw
    c = ctrl()
    settle(c)
    assert run(c, vf(of=(0.2 + r, 0.2 - r)), 30, yaw=0.0)[-1].yaw > 0.05  # same flow without the gyro: a real asymmetry


def test_brake_then_saccade():
    p = CLASSIC_DEFAULT
    c = ctrl()
    settle(c)
    run(c, vf(of=(0.1, 0.1)), 20)
    ttc = 0.5 * (p["T_brake"] + p["T_sac"])
    v = vf(of=(0.1, 0.1), loom=(0.6, 0.1), expansion=exp_for_ttc(ttc))  # looming more on the left
    cmd = c.update(v, 0.0, DT)
    assert cmd.forward == 0.0 and not cmd.escape and "brake" in cmd.note, cmd
    quiet = vf(of=(0.0, 0.0))
    n_hold = int(round(p["hold_s"] / DT))
    held = run(c, quiet, n_hold - 1)
    assert all(x.forward == 0.0 and not x.escape for x in held), [x.note for x in held]
    cmd = c.update(quiet, 0.0, DT)
    if not cmd.escape:  # hold_s / DT ticks, +-1 for the float clock
        assert cmd.forward == 0.0, cmd
        cmd = c.update(quiet, 0.0, DT)
    assert cmd.escape and cmd.yaw > 0 and cmd.forward == 0.0, cmd  # left loomed -> turn right
    assert c.escapes[-1][1] == "brake"


def test_ttc_saccade_side():
    c = ctrl()
    settle(c)
    cmd = c.update(vf(loom=(0.1, 0.7), expansion=exp_for_ttc(0.3)), 0.0, DT)
    assert cmd.escape and cmd.yaw < 0 and c.escapes[-1][1] == "ttc", cmd  # right loomed -> turn left
    c = ctrl()
    settle(c)
    cmd = c.update(vf(near=(0.9, 0.0)), 0.0, DT)  # ToF proximity alone (k_near): 1 / (2 * 0.9) < T_sac
    assert cmd.escape and cmd.yaw > 0, cmd


def test_blank_saccade_toward_texture():
    c = ctrl()
    settle(c)
    cmd = c.update(vf(of=(0.1, 0.1), blank=(0.1, 0.8)), 0.0, DT)
    assert cmd.escape and cmd.yaw < 0 and c.escapes[-1][1] == "blank", cmd  # right blank -> turn left (textured side)
    c = ctrl()
    settle(c)
    cmd = c.update(vf(of=(0.1, 0.1), blank=(0.8, 0.1)), 0.0, DT)
    assert cmd.escape and cmd.yaw > 0, cmd
    c = ctrl()
    settle(c)
    assert not c.update(vf(of=(0.1, 0.1), blank=(0.3, 0.3)), 0.0, DT).escape  # below B_th


def test_saccade_ends_at_theta():
    p = CLASSIC_DEFAULT
    c = ctrl()
    settle(c)
    c.update(vf(loom=(0.7, 0.0), expansion=exp_for_ttc(0.3)), 0.0, DT)  # turn right
    rate = 60.0
    n = 0
    while c.update(vf(), rate, DT).escape:
        n += 1
        assert n < 200
    assert abs((n + 1) * DT * rate - p["theta_sac"]) <= rate * DT + 1e-6, n  # gyro-counted angle
    c = ctrl()
    settle(c)
    c.update(vf(loom=(0.7, 0.0), expansion=exp_for_ttc(0.3)), 0.0, DT)
    n = 0
    while c.update(vf(), 0.0, DT).escape:  # no rotation (yaw limit / stall): the time cap ends it
        n += 1
    from classic_ctrl import SAC_MAX_S

    assert abs(n * DT - SAC_MAX_S) < 2 * DT, n


def test_ventral_retreat_then_saccade():
    p = CLASSIC_DEFAULT
    c = ctrl()
    settle(c)
    run(c, vf(of=(0.1, 0.1)), 10)
    over = vf(of=(0.1, 0.1), ventral=0.8)
    cmds = run(c, over, 10)
    assert all(x.escape and x.forward < 0 and x.yaw == 0.0 for x in cmds), cmds[0]
    assert c.escapes[0][1] == "ventral"
    cmd = c.update(vf(of=(0.1, 0.1)), 0.0, DT)  # cue gone -> saccade
    assert cmd.escape and cmd.yaw != 0.0 and cmd.forward == 0.0 and c.escapes[-1][1] == "retreat", cmd
    # capped: retreat_s at most, then saccade, and no new retreat until the cue went quiet
    c = ctrl()
    settle(c)
    cmds = run(c, over, int(p["retreat_s"] / DT) + 2)
    backing = [x for x in cmds if x.forward < 0]
    assert len(backing) <= int(round(p["retreat_s"] / DT)) + 1, len(backing)
    assert cmds[-1].yaw != 0.0 and cmds[-1].forward == 0.0
    rest = run(c, over, 80, yaw=60.0)
    assert all(x.forward >= 0 for x in rest), "retreated again without the cue going quiet"


def test_refractory():
    p = CLASSIC_DEFAULT
    c = ctrl()
    settle(c)
    c.update(vf(loom=(0.7, 0.0), expansion=exp_for_ttc(0.3)), 0.0, DT)
    while c.update(vf(), 60.0, DT).escape:
        pass
    threat = vf(loom=(0.7, 0.0), expansion=exp_for_ttc(0.3))
    n_ref = int(p["refractory_s"] / DT)
    cmds = run(c, threat, n_ref - 2)
    assert not any(x.escape for x in cmds) and all("brake" not in x.note for x in cmds), [x.note for x in cmds]
    cmds = run(c, threat, 4)
    assert any(x.escape for x in cmds), [x.note for x in cmds]


def test_speed_regulation():
    c = ctrl()
    settle(c)
    slow = run(c, vf(of=(0.4, 0.4)), 60)[-1].forward  # 0.35 / 0.85 of cruise
    c = ctrl()
    settle(c)
    fast = run(c, vf(of=(0.05, 0.05)), 60)[-1].forward
    assert 0.5 * CLASSIC_DEFAULT["of_lo"] <= slow < fast <= 0.5 + 1e-9, (slow, fast)


def test_bounded_and_finite():
    rng = np.random.default_rng(0)
    c = ctrl()
    for k in range(3000):
        r = rng.random(12)
        v = vf(of=tuple(r[:2]), loom=tuple(r[2:4]), blank=tuple(r[4:6] * (k % 7 == 0)), near=tuple(r[6:8] * (k % 5 == 0)),
               ventral=float(r[8] * (k % 11 == 0)), expansion=float(r[9] * 0.3), btf=tuple(r[10:12] * 0.2))
        cmd = c.update(v, float(rng.normal(0, 40)), DT)
        for a in ("throttle", "yaw", "forward", "lateral"):
            x = getattr(cmd, a)
            assert math.isfinite(x) and -1.0 <= x <= 1.0, (a, x)


def test_zero_and_missing_features():
    c = ctrl()
    for v in (None, vf(), VisualFrame({e: EyeFeatures({}) for e in "LR"})):
        for _ in range(60):
            cmd = c.update(v, 0.0, DT)
            assert all(math.isfinite(getattr(cmd, a)) for a in ("throttle", "yaw", "forward", "lateral")), cmd
            assert not cmd.escape and cmd.yaw == 0.0
    nan = vf(of=(float("nan"), 0.1), expansion=float("nan"))
    cmd = c.update(nan, float("nan"), DT)
    assert all(math.isfinite(getattr(cmd, a)) for a in ("throttle", "yaw", "forward", "lateral")), cmd


def test_arm_in_twin():
    """The arm: LIF never runs, the decoder's command is the controller's, the pilot layers still run."""
    from rl import shield_screen as ss
    from rl.episode import run_episode
    from rl.worlds import empty_world

    r = run_episode(ss.V4, empty_world(1), seed=1, seconds=8.0, overrides=ss.CONDS["s7_w2map"][2], arm="classic")
    assert r["ticks"] == 160 and r["path_m"] > 0.5 and r["dnp03_mean"] == 0.0 and r["dng02_mean"] == 0.0, r
    import rl.arms as arms
    from ecps_decoder import EcpsDecoder
    from ecps_pilot import EcpsPilot
    from ecps_retina import EcpsRetina
    from rl.episode import build_cfg
    from rl.twin import TwinDrone

    from flydrones.brain import Brain, load_connectome

    cfg = build_cfg(ss.V4, 0, overrides=ss.CONDS["s7_w2map"][2])
    brain = Brain(load_connectome(cfg["brain"]["source"]), cfg)
    drone = TwinDrone(empty_world(1), start=(0.0, 0.0, 0.05), seed=0)
    pilot = EcpsPilot(brain, drone, cfg, fence_turn=True, **(cfg.get("ecps_pilot", {}) or {}))
    pilot.retina = EcpsRetina.from_config(cfg)
    pilot.decoder = EcpsDecoder(cfg)
    arms.install("classic", brain, pilot, drone, cfg, 0)
    drone.connect()
    pilot.warmup(pilot.decoder.settle_s + 0.1, DT)
    drone.hover_at(0.8)
    for k in range(40):
        info = pilot.tick(k * DT, DT)
    assert brain.net.t_ms == 0.0, brain.net.t_ms  # the LIF network never stepped
    assert pilot.decoder.escapes is pilot.classic.escapes and info.raw.note.startswith("classic"), info.raw


TESTS = [v for k, v in sorted(globals().items()) if k.startswith("test_")]

if __name__ == "__main__":
    ok = 0
    for t in TESTS:
        try:
            t()
            ok += 1
            print(f"PASS  {t.__name__}")
        except Exception as ex:  # report every test, then the count
            print(f"FAIL  {t.__name__}: {ex!r}")
    print(f"{ok}/{len(TESTS)} pass")
    sys.exit(0 if ok == len(TESTS) else 1)
