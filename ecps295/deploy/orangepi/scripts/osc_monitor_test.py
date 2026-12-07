#!/usr/bin/env python3
"""Offline test of companion/osc_monitor.py (2026-12-02) with the thresholds of config/companion.yaml guard.osc_monitor.

Synthetic roll / pitch at 20 Hz (ATTITUDE), 3 deg trim + 0.4 deg noise:
  growing        0.6 Hz, 1.5 deg growing at 1.06 /s (11-25): alarm within 3 s
  sustained      0.8 Hz, steady 8 deg: alarm
  calm           trim + noise only, 120 s: no alarm
  small_wobble   0.7 Hz, steady 2.5 deg, 60 s: no alarm
  slow_sway      0.1 Hz, 10 deg (below the band): no alarm
  pilot_lean     one 8 deg lean for 1 s, then back: no alarm
  fast           3 Hz, 8 deg (above the band): no alarm
  repeats        a repeated time_boot_ms is ignored; an FC reboot (time back by > 5 s) restarts
  realdrone_wiring  RealDrone._osc_tick feeds the monitor in LOITER (alarm + STATUSTEXT), not in ALT_HOLD
Real data (skipped when the CSV is not there):
  replay_1125    flight_20261125_164657.csv, fed only while armed in LOITER / GUIDED ... as RealDrone does: alarm in the
                 LOITER oscillation (t 232.3-237.0) before the crash at ~237.0; flight_20261125_163000.csv: no alarm

    python osc_monitor_test.py        exit code 0 = all pass
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "companion"))
from osc_monitor import OscMonitor  # noqa: E402

CFG = yaml.safe_load((HERE.parent / "config/companion.yaml").read_text())["guard"]["osc_monitor"]
CSV_DIR = Path.home() / "Documents/UCI/课程文件/ECPS295/course_files_export/项目文档/09_台架测试/实测_20261125"
AUTO = ("LOITER", "GUIDED", "POSHOLD", "AUTO", "RTL", "LAND", "BRAKE", "SMART_RTL")


def run(sig, secs, seed=1):
    """sig(t) -> (roll_deg, pitch_deg) added to trim + noise; returns [(t, alarm)]."""
    rng = np.random.default_rng(seed)
    m = OscMonitor(CFG)
    out = []
    for i in range(int(secs * 20)):
        t = 10.0 + i * 0.05
        r, p = sig(t - 10.0)
        a = m.update(t, math.radians(3.0 + r + rng.normal(0, 0.4)), math.radians(-2.0 + p + rng.normal(0, 0.4)))
        if a:
            out.append((round(t - 10.0, 2), a))
    return out


def t_growing():
    al = run(lambda t: (0.3 * math.sin(2 * math.pi * 0.6 * t), 1.5 * math.exp(1.06 * t) * math.sin(2 * math.pi * 0.6 * t)), 4.0)
    assert al and al[0][0] <= 3.0 and "pitch" in al[0][1], al


def t_sustained():
    al = run(lambda t: (8.0 * math.sin(2 * math.pi * 0.8 * t), 0.0), 10.0)
    assert al and al[0][0] <= 5.0, al


def t_calm():
    assert run(lambda t: (0.0, 0.0), 120.0) == []


def t_small_wobble():
    al = run(lambda t: (0.0, 2.5 * math.sin(2 * math.pi * 0.7 * t)), 60.0)
    assert al == [], al


def t_slow_sway():
    al = run(lambda t: (10.0 * math.sin(2 * math.pi * 0.1 * t), 0.0), 60.0)
    assert al == [], al


def t_pilot_lean():
    al = run(lambda t: (0.0, 8.0 if 5.0 <= t < 6.0 else 0.0), 20.0)
    assert al == [], al


def t_fast():
    al = run(lambda t: (8.0 * math.sin(2 * math.pi * 3.0 * t), 0.0), 20.0)
    assert al == [], al


def t_repeats():
    m = OscMonitor(CFG)
    m.update(100.0, 0.0, 0.0)
    m.update(100.05, 0.01, 0.0)
    ema = m._ch[0].ema
    assert m.update(100.05, 0.5, 0.0) == "" and m._ch[0].ema == ema  # same time_boot_ms: ignored
    m.update(2.0, 0.0, 0.0)  # reboot
    assert m._last_t is None and m._ch[0].ema is None


def _replay(name):
    rows = list(csv.DictReader(open(CSV_DIR / name)))
    m, on, out = OscMonitor(CFG), False, []

    def fl(x):
        try:
            return float(x)
        except (TypeError, ValueError):
            return float("nan")

    for r in rows:
        now_on = r["armed"] == "1" and r["mode"] in AUTO
        if now_on != on:
            m.reset()
            on = now_on
        if on:
            a = m.update(fl(r["t"]), math.radians(fl(r["roll"])), math.radians(fl(r["pitch"])))
            if a:
                out.append((fl(r["t"]), r["mode"], a))
    return out


def t_replay_1125():
    if not (CSV_DIR / "flight_20261125_164657.csv").exists():
        print("  (skipped: 11-25 CSV not found)")
        return
    a2 = _replay("flight_20261125_164657.csv")
    assert a2 and 232.3 <= a2[0][0] < 237.0 and a2[0][1] == "LOITER", a2
    print(f"  11-25 second flight: first alarm t={a2[0][0]} ({a2[0][2]}), {237.0 - a2[0][0]:.1f} s before the crash")
    a1 = _replay("flight_20261125_163000.csv")
    assert a1 == [], a1


def t_realdrone_wiring():
    """RealDrone._osc_tick (telemetry() calls it every tick): fed in LOITER while armed, not in ALT_HOLD; STATUSTEXT."""
    import types
    from types import SimpleNamespace
    sys.path.insert(0, str(HERE.parents[2]))  # ecps295/
    sys.path.insert(0, str(HERE.parents[3] / "src"))
    if "pymavlink" not in sys.modules:
        try:
            import pymavlink  # noqa: F401  (real one if installed)
        except ImportError:
            fake = types.ModuleType("pymavlink")
            fake.mavutil = SimpleNamespace(mavlink=SimpleNamespace())
            sys.modules["pymavlink"] = fake
    from real_drone import RealDrone
    texts = []
    for mode, expect in (("LOITER", True), ("ALT_HOLD", False)):
        d = object.__new__(RealDrone)
        d.osc, d._osc_on, d.guard_events, d._last_text, d.mute = OscMonitor(CFG), False, [], 0.0, False
        d._gevent_key, d._gevent_t, d._text_t = "", {}, {}  # guard event + text dedup (RealDrone.__init__, 2026-12-02)
        d.fc_mode, d.armed = (lambda m=mode: m), (lambda: True)
        att = SimpleNamespace(time_boot_ms=0, roll=0.0, pitch=0.0)
        d.m = SimpleNamespace(messages={"ATTITUDE": att}, mav=SimpleNamespace(statustext_send=lambda sev, b: texts.append(b)))
        for i in range(80):  # 4 s of the 11-25-like growing 0.6 Hz pitch
            t = i * 0.05
            att.time_boot_ms = int(10000 + t * 1000)
            att.pitch = math.radians(1.5 * math.exp(1.06 * t) * math.sin(2 * math.pi * 0.6 * t))
            d._osc_tick()
        got = any("OSCILLATION" in w for _, w in d.guard_events)
        assert got == expect, (mode, d.guard_events)
    assert texts and texts[0].startswith(b"ECPS: pitch osc"), texts


TESTS = [t_growing, t_sustained, t_calm, t_small_wobble, t_slow_sway, t_pilot_lean, t_fast, t_repeats, t_replay_1125, t_realdrone_wiring]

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
