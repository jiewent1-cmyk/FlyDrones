#!/usr/bin/env python3
"""Offline test of the hand-over gate feedback (2026-12-02): RealDrone.in_control / _wait / _gevent / _text.

12-02 field day: in GUIDED + armed below handover_alt_m the companion waited silently (36 s, the pilot did not know
why); the refusal reason "ToF rear invalid (0 zones)" / "(1 zones)" alternated and filled the console log. No flight
controller: the methods run on a stand-in object, time.monotonic is a fake clock.

    python3 ecps295/deploy/orangepi/scripts/handover_wait_test.py
"""
from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "ecps295"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "companion"))
import real_drone  # noqa: E402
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
real_drone.time.monotonic = clock  # the module's time.monotonic (time is the shared module: restore at the end)


def stand_in(alt=0.5, allow_cmd=True, guided=True, sensors=""):
    texts: list[str] = []
    d = SimpleNamespace(
        allow_cmd=allow_cmd, mute=False, handover_alt_m=0.6, _latched=False, _latch_t=None, _hold=False,
        _bad_since=None, _alt_ok_since=None, handover_wait="", _gevent_key="", _gevent_t={}, guard_events=[],
        _text_t={}, guard_ticks={"handover_refused": 0}, GUIDED="GUIDED", _tel=SimpleNamespace(alt_m=alt),
        GEVENT_REPEAT_S=RealDrone.GEVENT_REPEAT_S, HANDOVER_DEBOUNCE_S=RealDrone.HANDOVER_DEBOUNCE_S, texts=texts)
    d.m = SimpleNamespace(mav=SimpleNamespace(statustext_send=lambda sev, b: texts.append(b.decode())))
    d.fc_hb_age_s = lambda: 0.1
    d.fc_mode = lambda: "GUIDED" if d._guided else "LOITER"
    d.armed = lambda: True
    d._guided = guided
    d.sensors_ready = lambda: d._sensors
    d._sensors = sensors
    d._gevent = lambda what: RealDrone._gevent(d, what)
    d._text = lambda msg, every_s=5.0, key=None: RealDrone._text(d, msg, every_s, key)
    d._wait = lambda why, text: RealDrone._wait(d, why, text)
    d.reset_hold = lambda: None  # hover hold anchor reset on release (mavlink_twin, 2026-12-01)
    return d


def run(d, seconds: float, dt: float = 0.05, calls_per_tick: int = 3) -> bool:
    got = False
    for _ in range(int(round(seconds / dt))):
        for _ in range(calls_per_tick):  # in_control() is called several times per tick (send, land, main loop)
            got = RealDrone.in_control(d)
        clock.t += dt
    return got


orig = real_drone.time.monotonic
try:
    # 1 below the threshold: never in control, one event, STATUSTEXT at most every 5 s
    d = stand_in(alt=0.5)
    got = run(d, 10.0)
    ev = [e[1] for e in d.guard_events]
    check("below 0.6 m: not in control", not got)
    check("below 0.6 m: handover_wait says why", d.handover_wait.startswith("below the hand-over height 0.60"), d.handover_wait)
    check("below 0.6 m: exactly one event", ev == ["hand-over waiting: below the hand-over height 0.60 m"], ev)
    check("below 0.6 m: STATUSTEXT throttled (<= 3 in 10 s)", 1 <= len(d.texts) <= 3, d.texts)

    # 2 climbs above: 0.3 s debounce, then in control and the reason clears
    d._tel.alt_m = 0.7
    got_early = run(d, 0.2)
    got_late = run(d, 0.3)
    check("above 0.6 m: not before the 0.3 s debounce", not got_early)
    check("above 0.6 m: in control after the debounce", got_late)
    check("in control: handover_wait empty", d.handover_wait == "", d.handover_wait)

    # 3 height flickering around the threshold every tick: never hands over
    d = stand_in(alt=0.59)
    got_any = False
    for i in range(100):
        d._tel.alt_m = 0.61 if i % 2 else 0.59
        got_any |= RealDrone.in_control(d)
        clock.t += 0.05
    check("0.59 / 0.61 flicker: no hand-over", not got_any)

    # 4 no FC height
    d = stand_in(alt=None)
    run(d, 1.0)
    check("no FC height: reason", d.handover_wait == "no FC height", d.handover_wait)

    # 5 shadow mode: the pilot asked (GUIDED + armed) but the companion only watches
    d = stand_in(alt=1.0, allow_cmd=False)
    got = run(d, 1.0)
    check("shadow: not in control, reason shadow mode", not got and d.handover_wait == "shadow mode", d.handover_wait)

    # 6 refusal reasons whose numbers change: one event (12-02: 26 lines in 11.5 s)
    d = stand_in(alt=1.0, sensors="ToF rear invalid (0 zones)")
    for i in range(230):
        d._sensors = f"ToF rear invalid ({i % 2} zones)"
        RealDrone.in_control(d)
        clock.t += 0.05
    ev = [e[1] for e in d.guard_events]
    check("refused, numbers alternate: one event", len(ev) == 1 and ev[0].startswith("hand-over waiting: refused: ToF rear invalid"), ev)
    check("refused: counted", d.guard_ticks["handover_refused"] > 0)

    # 7 per-key STATUSTEXT throttle: a hint does not delay a LAND message
    d = stand_in(alt=0.5)
    run(d, 0.1)
    n0 = len(d.texts)
    clock.t += 0.1
    RealDrone._text(d, "ECPS: ToF rear stale LAND", 1.0)
    check("STATUSTEXT: LAND not delayed by the hint", len(d.texts) == n0 + 1, d.texts)

    # 8 the pilot switches away from GUIDED: reason clears, latch drops
    d = stand_in(alt=1.0)
    run(d, 0.5)
    d._guided = False
    got = run(d, 0.1)
    check("left GUIDED: released and no reason", not got and not d._latched and d.handover_wait == "", d.handover_wait)

    # 9 the same kind of event again after GEVENT_REPEAT_S is logged again; another kind at once
    d = stand_in(alt=0.5)
    d._gevent("ToF rear stale (0.31 s) -> hover")
    d._gevent("ToF rear stale (0.42 s) -> hover")
    d._gevent("camera stale -> hover")
    clock.t += RealDrone.GEVENT_REPEAT_S + 0.1
    d._gevent("ToF rear stale (0.31 s) -> hover")
    check("events: other kinds at once, the same kind after 5 s", len(d.guard_events) == 3, [e[1] for e in d.guard_events])
finally:
    real_drone.time.monotonic = orig

print("handover_wait_test:", "OK" if not fails else f"{fails} FAILED")
sys.exit(1 if fails else 0)
