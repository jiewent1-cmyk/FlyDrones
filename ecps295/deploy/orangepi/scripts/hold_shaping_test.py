#!/usr/bin/env python3
"""Offline test of the hover hold (ECPS_HOLD=pos) in mavlink_twin.py with a fake FC link (no SITL, no hardware).

Added 2026-12-01 (hover research, the two defects in the hold target):
  stale_anchor   hover, no send() for 2 s (control handed back, the pilot moves the drone), hover again: the new anchor
                 is where the drone is now, height included (before: the drone flew back to the old anchor)
  keep_anchor    hovering at 20 Hz while the drone is pushed 0.2 m: the anchor stays (the stale check does not fire)
  latch_release  RealDrone.in_control() leaving GUIDED clears the anchor at once
  slew           pos_offset steps 1.0 m (landmark first fix / reset): the target moves at <= 0.15 m/s, not at once
  deadband       an offset change of 2 cm does not move the target
  anchor_snap    an offset already there when the hover starts does not move the target away from the drone
  clamp          the target is never more than 0.4 m from the drone; it still points at the anchor
  no_slew        ECPS_HOLD_SLEW_MPS=0 / ECPS_HOLD_CLAMP_M=0: the offset applies at once (old behaviour)
Added 2026-12-02 (hysteresis, ECPS_HOLD_EPS_OUT_MPS 0.06 / ECPS_HOLD_DWELL_S 0.5 as on the Pi):
  dwell          a hover starts 0.5 s after the command fell below eps, not at once
  hysteresis     a 0.04 m/s command keeps the hover and its anchor; 0.07 m/s ends it
  no_hysteresis_default  without the variables 0.04 m/s ends the hover as before

    python hold_shaping_test.py        exit code 0 = all pass
"""
import math
import os
import sys
import types
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]  # ecps295/
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT.parent / "src"))
sys.path.insert(0, str(ROOT / "deploy" / "orangepi" / "companion"))

# pymavlink is not needed: the drone only builds messages through m.mav, which the fake link records
if "pymavlink" not in sys.modules:
    try:
        import pymavlink  # noqa: F401  (real one if installed)
    except ImportError:
        fake = types.ModuleType("pymavlink")
        fake.mavutil = SimpleNamespace(mavlink=SimpleNamespace(MAV_FRAME_LOCAL_NED=1))
        sys.modules["pymavlink"] = fake

import mavlink_twin  # noqa: E402
from mavlink_twin import Ecps295MavlinkDrone  # noqa: E402

CLK = [100.0]
mavlink_twin.time = SimpleNamespace(monotonic=lambda: CLK[0], time=lambda: CLK[0], sleep=lambda s: None)


class FakeLink:
    def __init__(self):
        self.target_system, self.target_component = 1, 1
        self.lp = SimpleNamespace(x=0.0, y=0.0, z=-1.0, vx=0.0, vy=0.0, time_boot_ms=0)
        self.messages = {"LOCAL_POSITION_NED": self.lp}
        self.sent: list[tuple] = []
        self.mav = SimpleNamespace(set_position_target_local_ned_send=lambda *a: self.sent.append(a))

    @property
    def target(self):  # (n, e, z) of the last position target
        a = self.sent[-1]
        return a[5], a[6], a[7]


def make(**env):
    """A drone in position-hold mode on a fake link; env = ECPS_HOLD_* overrides for this drone only."""
    saved = {k: os.environ.get(k) for k in env}
    os.environ.update({k: str(v) for k, v in env.items()})
    try:
        d = Ecps295MavlinkDrone("udpin:127.0.0.1:1")
    finally:
        for k, v in saved.items():
            os.environ.pop(k, None) if v is None else os.environ.__setitem__(k, v)
    d.hold = "pos"
    d.m = FakeLink()
    return d


HOVER = SimpleNamespace(forward=0.0, lateral=0.0, throttle=0.0, yaw=0.0)


def tick(d, dt=0.05, cmd=HOVER):
    CLK[0] += dt
    return d._send_hold(cmd)


def near(a, b, tol=1e-6):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def t_stale_anchor():
    d = make()
    for _ in range(10):
        tick(d)
    assert near(d.m.target, (0.0, 0.0, -1.0)), d.m.target
    CLK[0] += 2.0  # hand-back: send() not called; the pilot flies the drone elsewhere in LOITER
    d.m.lp.x, d.m.lp.y, d.m.lp.z = 2.0, 1.0, -1.5
    tick(d)
    assert near(d.m.target, (2.0, 1.0, -1.5)), f"old anchor kept: {d.m.target}"


def t_keep_anchor():
    d = make()
    tick(d)
    for i in range(40):  # 2 s at 20 Hz, a gust pushes the drone 0.2 m
        d.m.lp.x = 0.2 * min(1.0, i / 10)
        tick(d)
    assert near(d.m.target, (0.0, 0.0, -1.0)), d.m.target


def t_latch_release():
    from real_drone import RealDrone
    d = make()
    tick(d)
    assert d.hold_anchor is not None
    r = object.__new__(RealDrone)
    r.__dict__.update(d.__dict__)
    r.allow_cmd, r.mute, r._latched = True, False, True
    r._latch_t, r._hold, r._bad_since = 1.0, False, None
    r.fc_hb_age_s = lambda: 0.1
    r.fc_mode = lambda: "LOITER"
    r.armed = lambda: True
    assert r.in_control() is False
    assert r.hold_anchor is None and r._brake_t0 is None


def t_slew():
    d = make()
    tick(d)
    d.pos_offset = (1.0, 0.0)  # landmark first fix: EKF is 1 m north of the world position
    xs = []
    for _ in range(40):  # 2 s
        tick(d)
        xs.append(d.m.target[0])
    steps = [b - a for a, b in zip([0.0] + xs, xs)]
    assert max(steps) <= 0.15 * 0.05 + 1e-9, max(steps)
    assert abs(xs[-1] - 0.3) < 1e-6, xs[-1]
    for _ in range(200):  # 10 s more, the drone following its target: settles within the deadband of the offset
        d.m.lp.x, d.m.lp.y = d.m.target[0], d.m.target[1]
        tick(d)
    assert 1.0 - 0.03 - 1e-9 <= d.m.target[0] <= 1.0, d.m.target


def t_deadband():
    d = make()
    tick(d)
    d.pos_offset = (0.02, -0.01)
    for _ in range(20):
        tick(d)
    assert near(d.m.target, (0.0, 0.0, -1.0)), d.m.target


def t_anchor_snap():
    d = make()
    d.pos_offset = (0.5, -0.3)
    d.m.lp.x, d.m.lp.y = 1.0, 1.0
    for _ in range(5):
        tick(d)
    assert near(d.m.target, (1.0, 1.0, -1.0)), d.m.target


def t_clamp():
    d = make()
    tick(d)
    d.m.lp.x, d.m.lp.y = 0.6, 0.8  # 1.0 m from the anchor
    tick(d)
    n, e, _ = d.m.target
    assert abs(math.hypot(n - 0.6, e - 0.8) - 0.4) < 1e-6, (n, e)
    assert abs(math.atan2(-0.8, -0.6) - math.atan2(e - 0.8, n - 0.6)) < 1e-9  # towards the anchor
    assert d.hold_clamp_ticks == 1


def t_no_slew():
    d = make(ECPS_HOLD_SLEW_MPS=0, ECPS_HOLD_CLAMP_M=0)
    tick(d)
    d.pos_offset = (1.0, 0.0)
    tick(d)
    assert near(d.m.target, (1.0, 0.0, -1.0)), d.m.target


def t_dwell():
    d = make(ECPS_HOLD_EPS_OUT_MPS=0.06, ECPS_HOLD_DWELL_S=0.5)
    held = [tick(d) for _ in range(12)]  # 0.05 s ticks
    assert held[:9] == [False] * 9 and held[-1], held  # 0.5 s = tick 10 or 11 (float clock)
    assert d.hold_target is not None


def t_hysteresis():
    d = make(ECPS_HOLD_EPS_OUT_MPS=0.06, ECPS_HOLD_DWELL_S=0.5)
    for _ in range(15):
        tick(d)
    a0 = list(d.hold_anchor)
    jitter = SimpleNamespace(forward=0.04, lateral=0.0, throttle=0.0, yaw=0.0)  # 0.04 m/s: between eps and eps_out
    assert all(tick(d, cmd=jitter) for _ in range(10)) and d.hold_anchor == a0
    move = SimpleNamespace(forward=0.07, lateral=0.0, throttle=0.0, yaw=0.0)
    assert tick(d, cmd=move) is False and d.hold_anchor is None and d.hold_target is None
    assert tick(d, cmd=jitter) is False  # below eps_out but above eps: no new hover


def t_no_hysteresis_default():
    d = make()
    tick(d)
    jitter = SimpleNamespace(forward=0.04, lateral=0.0, throttle=0.0, yaw=0.0)
    assert tick(d, cmd=jitter) is False and d.hold_anchor is None  # old behaviour: >= 0.03 m/s leaves the hover


TESTS = [t_stale_anchor, t_keep_anchor, t_latch_release, t_slew, t_deadband, t_anchor_snap, t_clamp, t_no_slew,
         t_dwell, t_hysteresis, t_no_hysteresis_default]

if __name__ == "__main__":
    bad = 0
    for t in TESTS:
        try:
            t()
            print(f"PASS {t.__name__[2:]}")
        except Exception as e:  # noqa: BLE001
            bad += 1
            print(f"FAIL {t.__name__[2:]}: {type(e).__name__}: {e}")
    print(f"{len(TESTS) - bad}/{len(TESTS)} pass")
    sys.exit(1 if bad else 0)
