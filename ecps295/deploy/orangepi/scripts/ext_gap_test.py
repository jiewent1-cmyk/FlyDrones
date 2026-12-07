#!/usr/bin/env python3
"""Offline test of the route-B height gap seen by the pilot's height watchdog (2026-12-07): RealDrone.send_ext_height /
ext_age_s.

SITL T12 sweep: while the main loop hangs only the heartbeat thread calls send_ext_height(), and it sends nothing once
the last RANGEFINDER is RealDrone.STALE_S old, so the FC gets no height. When the loop came back, the pilot saw the gap
only if the heartbeat thread had not sent a height first: a 10 s hang LANDed ("companion height stale 9.6 s"), a 5 s
hang (4.6 s without a height) carried on with no hover. ext_age_s() now reports the gap whoever ended it. No flight
controller: the methods run on a stand-in object, time.monotonic is a fake clock.

    python3 ecps295/deploy/orangepi/scripts/ext_gap_test.py
"""
from __future__ import annotations

import sys
import time
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "ecps295"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "companion"))
from real_drone import RealDrone  # noqa: E402

fails = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global fails
    fails += not ok
    print(("PASS " if ok else "FAIL ") + name + ("" if ok else "  " + str(detail)))


class Clock:
    t = 1000.0

    def __call__(self) -> float:
        return self.t


clock = Clock()
_mono = time.monotonic
time.monotonic = clock  # shared time module (real_drone and mavlink_twin): restored at the end


def stand_in():
    sent: list[float] = []
    d = SimpleNamespace(ext_height=True, mute=False, ext_paused=False, _ext_last=0.0, _ext_sent=0.0, ext_src="",
                        ext_h_m=None, _ext_gap_s=0.0, _ext_seen=(0.0, 0.0), fresh=True, sent=sent)
    d.m = SimpleNamespace(messages={}, mav=SimpleNamespace(vision_position_estimate_send=lambda *a: sent.append(clock.t)))
    d.floor_height = lambda: (0.9, "tof") if d.fresh else (None, "")  # no fresh RANGEFINDER: no height
    d.send = lambda: RealDrone.send_ext_height(d)
    d.age = lambda: RealDrone.ext_age_s(d)
    return d


def fly(d, seconds: float, hb_first: bool, main_loop: bool = True) -> float:
    """20 Hz: the heartbeat thread and (unless hung) the main loop's tick (telemetry() send, then the watchdog's
    ext_age_s()); returns the largest age the watchdog saw."""
    worst = 0.0
    for _ in range(int(round(seconds / 0.05))):
        clock.t += 0.05
        if hb_first:
            d.send()
        if main_loop:
            d.send()
            worst = max(worst, d.age())
        if not hb_first:
            clock.t += 0.001
            d.send()
    return worst


for hb_first in (True, False):
    who = "heartbeat thread" if hb_first else "main loop"
    d = stand_in()
    clock.t = 1000.0
    w = fly(d, 5.0, hb_first)
    check(f"{who} first: normal flight, age <= 0.1 s", w <= 0.1, w)
    d.fresh = False  # hang: the messages go stale STALE_S after the last pump
    fly(d, 4.5, hb_first, main_loop=False)
    d.fresh = True
    w = fly(d, 0.05, hb_first)
    check(f"{who} ends the 4.5 s gap: watchdog sees it on the first tick back", w >= 4.5, w)
    w = fly(d, 0.5, hb_first)
    check(f"{who}: next ticks back to normal", w <= 0.1, w)
    d.fresh = False
    fly(d, 0.2, hb_first, main_loop=False)
    d.fresh = True
    w = fly(d, 0.05, hb_first)
    check(f"{who}: a 0.2 s gap stays below stale_s 0.5", 0.15 <= w < 0.5, w)

d = stand_in()
check("before the first height: inf", d.age() == float("inf"))

time.monotonic = _mono
print("ext_gap_test:", "OK" if not fails else f"{fails} FAILED")
sys.exit(1 if fails else 0)
