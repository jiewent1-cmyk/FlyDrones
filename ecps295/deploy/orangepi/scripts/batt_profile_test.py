#!/usr/bin/env python3
"""Offline test of the FC battery profiles (2026-12-02): companion/battery_profile.py, scripts/fc_profile.py rewrite,
RealDrone.battery_volts / batt_status. No flight controller: a fake FC answers PARAM_REQUEST_READ / PARAM_SET like
ArduPilot (unknown names get no answer), time is a fake clock.

    python3 ecps295/deploy/orangepi/scripts/batt_profile_test.py
"""
from __future__ import annotations

import importlib.util
import shutil
import sys
import tempfile
import time as _time
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "ecps295"))
sys.path.insert(0, str(HERE.parent / "companion"))
import battery_profile as bp  # noqa: E402

PROFILES = HERE.parent / "config" / "fc_profiles"
fails = 0


def check(name: str, ok: bool, detail="") -> None:
    global fails
    fails += not ok
    print(("PASS " if ok else "FAIL ") + name + ("" if ok else f"  {detail}"))


class Clock:
    t = 1000.0

    def __call__(self) -> float:
        return self.t


clock = Clock()
_real_monotonic = _time.monotonic
bp.time.monotonic = clock  # shared time module: restored at the end


class FakeFC:
    """ArduPilot-like parameter server. params: name -> value; unknown names are not answered."""

    def __init__(self, params: dict, volts: float | None = 8.1, armed=False, drop_set=(), deaf=False):
        self.p = dict(params)
        self.volts, self.armed, self.drop_set, self.deaf = volts, armed, set(drop_set), deaf
        self.q: list = []
        self.writes: list[tuple[str, float]] = []
        self.target_system, self.target_component = 1, 1
        self.mav = SimpleNamespace(param_request_read_send=self._read, param_set_send=self._set)

    def _pv(self, name):
        self.q.append(SimpleNamespace(param_id=name.encode(), param_value=float(self.p[name])))

    def _read(self, ts, tc, name, idx):
        n = name.decode()
        if n in self.p and not self.deaf:
            self._pv(n)

    def _set(self, ts, tc, name, value, ptype):
        n = name.decode()
        if n in self.p and n not in self.drop_set and not self.deaf:
            self.p[n] = int(value) if n == bp.MARKER else value
            self.writes.append((n, value))
            self._pv(n)

    def recv_match(self, type=None, blocking=True, timeout=0.25):
        if self.q:
            return self.q.pop(0)
        clock.t += timeout
        return None


def fc_params(profile: bp.Profile, marker=-1, **over) -> dict:
    p = {bp.MARKER: marker, **profile.check, **profile.init}
    p.update(over)
    return p


def run_ensure(fc: FakeFC, profiles_dir=PROFILES, cfg=None, volts_seq=None):
    mgr = bp.BatteryProfileManager(profiles_dir, cfg or {}, log=lambda s: None)
    seq = list(volts_seq or [])

    def volts():
        if seq:
            fc.volts = seq.pop(0)
        return fc.volts

    def pump():
        clock.t += 0.1

    st = mgr.ensure(bp.ParamIO(fc, timeout_s=0.5, tries=2), volts, lambda: fc.armed, pump=pump, clock=clock)
    return mgr, st


profiles = bp.load_profiles(PROFILES)
P2, P3 = profiles[2], profiles[3]

# ---------------------------------------------------------------- profile files
check("profiles: 2S + 3S found", sorted(profiles) == [2, 3], sorted(profiles))
check("2S tuned, 3S untuned", P2.tuned and not P3.tuned)
check("same checked keys in both", set(P2.check) == set(P3.check), set(P2.check) ^ set(P3.check))
check("hover throttle is @init only", "MOT_THST_HOVER" in P2.init and "MOT_THST_HOVER" not in P2.check)
check("2S failsafe 6.6 / 6.4 (as on the FC 11-25)", P2.check["BATT_LOW_VOLT"] == 6.6 and P2.check["BATT_CRT_VOLT"] == 6.4)
check("3S thresholds per cell = 2S per cell",
      all(abs(P3.check[k] / 3 - P2.check[k] / 2) < 0.06 for k in ("BATT_LOW_VOLT", "BATT_CRT_VOLT", "BATT_ARM_VOLT")))
check("3S rate gains below 2S", all(P3.check[k] < P2.check[k] for k in P2.check if k.startswith("ATC_RAT_")))
fc_flight = (HERE.parent / "config" / "fc_flight.parm").read_text()
check("fc_flight.parm no longer pins pack values",
      not any(line.split()[:1] in (["BATT_LOW_VOLT"], ["BATT_CRT_VOLT"], ["BATT_CAPACITY"]) for line in fc_flight.splitlines()))
tmp = Path(tempfile.mkdtemp())
try:
    for body, what in (("@cells 4\nX 1\n", "4S rejected"), ("@cells 2\nBATT_SERIAL_NUM 2\n", "marker in profile rejected"),
                       ("@cells 2\n@status maybe\n", "bad status rejected"), ("@cells 2\nA 1\n@init A 2\n", "key both checked and init")):
        (tmp / "2s.parm").write_text(body)
        try:
            bp.load_profile(tmp / "2s.parm")
            check(what, False, "no error")
        except ValueError:
            check(what, True)
finally:
    shutil.rmtree(tmp)

# ---------------------------------------------------------------- cell detection
for v, want in ((0.0, 0), (4.6, 0), (6.0, 2), (7.4, 2), (8.4, 2), (8.75, 2), (8.8, None), (9.0, 3), (11.1, 3),
                (12.6, 3), (13.05, 3), (13.2, None), (None, None), (float("nan"), None)):
    check(f"cells_for({v}) = {want}", bp.cells_for(v) == want, bp.cells_for(v))

# ---------------------------------------------------------------- decision table
fc2 = dict(P2.check)
fc3 = dict(P3.check)
D = bp.decide
check("decide: no pack -> skip", D(0, 4.8, 2, {}, profiles).action == "skip")
check("decide: gap voltage -> block", D(None, 8.9, 2, {}, profiles).action == "block")
check("decide: managed 2S, matches -> ok", D(2, 8.1, 2, fc2, profiles).action == "ok")
dd = D(2, 8.1, 2, {**fc2, "ATC_RAT_RLL_P": 0.08}, profiles)
check("decide: managed 2S, PID changed -> block naming it", dd.action == "block" and "ATC_RAT_RLL_P" in dd.reason, dd)
check("decide: 3S pack, FC 2S, 3S untuned -> block", D(3, 12.3, 2, fc3, profiles).action == "block")
tuned = {2: P2, 3: bp.Profile(3, "tuned", P3.check, P3.init)}
check("decide: 3S pack, FC 2S, 3S tuned -> apply", D(3, 12.3, 2, fc3, tuned).action == "apply")
check("decide: auto_switch off -> block", D(3, 12.3, 2, fc3, tuned, auto_switch=False).action == "block")
check("decide: 2S pack, FC 3S (tuned 2S) -> apply", D(2, 8.0, 3, fc2, profiles).action == "apply")
check("decide: unmanaged, matches 2S -> ok + warn", (lambda d: d.action == "ok" and d.warn)(D(2, 8.1, -1, fc2, profiles)))
check("decide: unmanaged, 3S pack, FC has 2S values -> block", D(3, 12.4, -1, {k: fc2[k] for k in P3.check}, profiles).action == "block")
check("decide: marker 3 + untuned 3S values + 3S pack -> ok, warn untuned",
      (lambda d: d.action == "ok" and "untuned" in d.warn)(D(3, 12.4, 3, fc3, profiles)))
check("decide: missing key -> block", D(2, 8.1, 2, {k: v for k, v in fc2.items() if k != "MOT_SPIN_MAX"}, profiles).action == "block")

# ---------------------------------------------------------------- ParamIO + apply
fc = FakeFC(fc_params(P2, marker=2))
probs = bp.apply_profile(bp.ParamIO(fc, timeout_s=0.5, tries=2), bp.Profile(3, "tuned", P3.check, P3.init))
names = [n for n, _ in fc.writes]
check("apply: no problems", probs == [], probs)
check("apply: blocks first, marker last", fc.writes[0] == ("BATT_ARM_VOLT", bp.BLOCK_ARM_V) and names[-1] == bp.MARKER, fc.writes[:2])
check("apply: real arming voltage written after the block", fc.p["BATT_ARM_VOLT"] == P3.check["BATT_ARM_VOLT"])
check("apply: FC now holds 3S", bp.diff(P3, fc.p) == [] and fc.p[bp.MARKER] == 3 and fc.p["MOT_THST_HOVER"] == P3.init["MOT_THST_HOVER"])
fc = FakeFC(fc_params(P2, marker=2), drop_set={"ATC_RAT_PIT_P"})
probs = bp.apply_profile(bp.ParamIO(fc, timeout_s=0.5, tries=2), P3)
check("apply: a write that never confirms -> problem, FC stays blocked, marker unchanged",
      probs and fc.p["BATT_ARM_VOLT"] == bp.BLOCK_ARM_V and fc.p[bp.MARKER] == 2, (probs, fc.p["BATT_ARM_VOLT"]))

# ---------------------------------------------------------------- ensure()
fc = FakeFC(fc_params(P2, marker=-1), volts=8.1)
_, st = run_ensure(fc)
check("ensure: today's FC (unmanaged, 2S values) on 2S -> ok, nothing written", st.state == "ok" and fc.writes == [], (st, fc.writes))
fc = FakeFC(fc_params(P2, marker=-1), volts=12.4)
_, st = run_ensure(fc)
check("ensure: today's FC on a 3S pack -> blocked (BATT_ARM_VOLT 20)", st.state == "blocked" and fc.p["BATT_ARM_VOLT"] == bp.BLOCK_ARM_V, st)
fc = FakeFC(fc_params(P2, marker=2), volts=12.4)
_, st = run_ensure(fc)
check("ensure: FC 2S, 3S pack, 3S untuned -> blocked, no profile written",
      st.state == "blocked" and fc.p["ATC_RAT_RLL_P"] == P2.check["ATC_RAT_RLL_P"], st)
tmp = Path(tempfile.mkdtemp())
try:
    shutil.copy(PROFILES / "2s.parm", tmp)
    (tmp / "3s.parm").write_text((PROFILES / "3s.parm").read_text().replace("@status untuned", "@status tuned"))
    fc = FakeFC(fc_params(P2, marker=2), volts=12.4)
    _, st = run_ensure(fc, tmp)
    check("ensure: FC 2S, 3S pack, 3S tuned -> applied", st.state == "applied" and st.profile == "3S" and bp.diff(P3, fc.p) == [], st)
    _, st = run_ensure(fc, tmp)
    check("ensure: next start on the same 3S pack -> ok, nothing new written", st.state == "ok", st)
    fc.volts = 8.0
    n0 = len(fc.writes)
    _, st = run_ensure(fc, tmp)
    check("ensure: back to 2S -> applied 2S", st.state == "applied" and bp.diff(P2, fc.p) == [] and fc.p[bp.MARKER] == 2, st)
    check("ensure: 2S hover throttle restored", fc.p["MOT_THST_HOVER"] == P2.init["MOT_THST_HOVER"] and len(fc.writes) > n0)
    fc.volts = 12.4
    _, st = run_ensure(fc, tmp, cfg={"auto_switch": False})
    check("ensure: auto_switch off -> blocked", st.state == "blocked", st)
finally:
    shutil.rmtree(tmp)
fc = FakeFC(fc_params(P2, marker=2), volts=12.4, armed=True)
_, st = run_ensure(fc)
check("ensure: FC armed -> skip, nothing written", st.state == "skip" and fc.writes == [], (st, fc.writes))
fc = FakeFC(fc_params(P2, marker=2), volts=4.7)
_, st = run_ensure(fc)
check("ensure: USB only -> skip", st.state == "skip" and fc.writes == [], st)
fc = FakeFC(fc_params(P2, marker=2), volts=8.9)
_, st = run_ensure(fc)
check("ensure: 8.9 V (no band) -> blocked", st.state == "blocked" and fc.p["BATT_ARM_VOLT"] == bp.BLOCK_ARM_V, st)
fc = FakeFC(fc_params(P2, marker=2), volts=8.1)
_, st = run_ensure(fc, volts_seq=[8.1, 8.8] * 200)
check("ensure: voltage flapping across bands -> blocked", st.state == "blocked", st)
fc = FakeFC(fc_params(P2, marker=2), volts=None)
_, st = run_ensure(fc)
check("ensure: no SYS_STATUS -> blocked", st.state == "blocked", st)
fc = FakeFC(fc_params(P2, marker=2), volts=8.1, deaf=True)
_, st = run_ensure(fc)
check("ensure: FC never answers -> blocked, says unconfirmed", st.state == "blocked" and "NOT confirmed" in st.reason, st)
fc = FakeFC(fc_params(P2, marker=2, ATC_RAT_RLL_P=0.09), volts=8.1)
_, st = run_ensure(fc)
check("ensure: managed 2S, PID changed in MP -> blocked", st.state == "blocked" and "ATC_RAT_RLL_P" in st.reason, st)
mgr, st = run_ensure(FakeFC({}, volts=8.1), cfg={"enabled": False})
check("ensure: disabled -> off", st.state == "off")
fc = FakeFC(fc_params(P2, marker=-1), volts=8.1)
t0 = clock.t
_, st = run_ensure(fc)
check("ensure: settles only after window_s of one band", st.state == "ok" and clock.t - t0 >= 3.0, clock.t - t0)

# ---------------------------------------------------------------- tick() (passive, in the loop)
fc = FakeFC(fc_params(P2, marker=2), volts=8.1)
mgr, st = run_ensure(fc)
sent = []
t = clock.t
msgs = [mgr.tick(8.0, False, t + i * 0.1, lambda n, v: sent.append((n, v))) for i in range(50)]
check("tick: same pack -> silent", not any(msgs) and not sent)
msgs = [mgr.tick(12.4, True, t + 10 + i * 0.1, lambda n, v: sent.append((n, v))) for i in range(50)]
check("tick: armed -> never acts", not any(msgs) and not sent)
msgs = [mgr.tick(4.5, False, t + 20 + i * 0.1, lambda n, v: sent.append((n, v))) for i in range(50)]
check("tick: pack removed (USB) -> silent", not any(msgs) and not sent)
msgs = [mgr.tick(12.4, False, t + 30 + i * 0.1, lambda n, v: sent.append((n, v))) for i in range(50)]
check("tick: 3S pack after start -> one message + block once",
      sum(bool(m) for m in msgs) == 1 and sent == [("BATT_ARM_VOLT", bp.BLOCK_ARM_V)] and mgr.st.state == "changed", (msgs, sent))
msgs = [mgr.tick(12.4, False, t + 40 + i * 0.1, lambda n, v: sent.append((n, v))) for i in range(5)]
check("tick: after the block -> silent", not any(msgs) and len(sent) == 1)
fc = FakeFC(fc_params(P2, marker=2), volts=4.6)
mgr, st = run_ensure(fc)
msgs = [mgr.tick(8.2, False, clock.t + i * 0.1, lambda n, v: sent.append((n, v))) for i in range(50)]
check("tick: first pack after a USB-only start -> blocked (restart to check)", any(msgs) and mgr.st.state == "changed")
fc = FakeFC(fc_params(P2, marker=2), volts=8.1)
mgr, st = run_ensure(fc)
msgs = [mgr.tick(12.4, False, clock.t + 100 + i * 0.1, None) for i in range(25)]
check("tick: new band shorter than window_s -> silent", not any(msgs) and mgr.st.state == "ok", mgr.st.state)

# ---------------------------------------------------------------- fc_profile.py capture rewrite
spec = importlib.util.spec_from_file_location("fc_profile", HERE / "fc_profile.py")
fcp = importlib.util.module_from_spec(spec)
sys.argv = ["fc_profile.py", "status"]
spec.loader.exec_module(fcp)
tmp = Path(tempfile.mkdtemp())
try:
    out = tmp / "2s.parm"
    changed = fcp.rewrite(str(PROFILES / "2s.parm"), {**P2.check, "ATC_RAT_RLL_P": 0.0812, "MOT_THST_HOVER": 0.27}, str(out))
    again = bp.load_profile(out)
    check("capture rewrite: values replaced", again.check["ATC_RAT_RLL_P"] == 0.0812 and again.init["MOT_THST_HOVER"] == 0.27, again)
    check("capture rewrite: only the changed ones reported", len(changed) == 2, changed)
    src, dst = (PROFILES / "2s.parm").read_text().splitlines(), out.read_text().splitlines()
    check("capture rewrite: comments and layout kept", len(src) == len(dst) and all(a == b for a, b in zip(src, dst) if a.startswith("#")))
    check("capture rewrite: status kept", again.status == P2.status and again.cells == 2)
finally:
    shutil.rmtree(tmp)

# ---------------------------------------------------------------- RealDrone glue
import real_drone  # noqa: E402
from real_drone import RealDrone  # noqa: E402

now = _time.time()
for vb, want in ((8123, 8.123), (0xFFFF, None), (12600, 12.6)):
    d = SimpleNamespace(m=SimpleNamespace(messages={"SYS_STATUS": SimpleNamespace(voltage_battery=vb, _timestamp=now)}))
    check(f"battery_volts({vb}) = {want}", RealDrone.battery_volts(d) == want, RealDrone.battery_volts(d))
d = SimpleNamespace(m=SimpleNamespace(messages={"SYS_STATUS": SimpleNamespace(voltage_battery=8000, _timestamp=now - 5)}))
check("battery_volts: stale SYS_STATUS -> None", RealDrone.battery_volts(d) is None)
d = SimpleNamespace(batt=None)
check("batt_status: no check -> None", RealDrone.batt_status(d) is None)
mgr = bp.BatteryProfileManager(PROFILES, {}, log=lambda s: None)
mgr.st = bp.State(state="blocked", cells=3, profile="2S", reason="x", volts=12.345)
check("batt_status: list for the console", RealDrone.batt_status(SimpleNamespace(batt=mgr)) == ["blocked", "2S", 3, 12.35, "x"])

# _batt_tick: an unconfirmed block is re-sent every BATT_RESEND_S until the FC echoes it (UART drops)
sets, gev = [], []
pv = {"m": None}
mgr = bp.BatteryProfileManager(PROFILES, {}, log=lambda s: None)
mgr.st = bp.State(state="ok", cells=2, profile="2S")
fake_m = SimpleNamespace(messages={}, target_system=1, target_component=1,
                         mav=SimpleNamespace(param_set_send=lambda ts, tc, n, v, t: sets.append((n.decode(), v))))
d = SimpleNamespace(batt=mgr, m=fake_m, mute=False, BATT_RESEND_S=RealDrone.BATT_RESEND_S, armed=lambda: False,
                    battery_volts=lambda: 12.4, _gevent=gev.append, _text=lambda *a, **k: None)
real_drone.time.monotonic = clock
for i in range(60):  # 6 s at 10 Hz: 3 s to settle the 3S band, then the block, then ~2 re-sends
    clock.t += 0.1
    RealDrone._batt_tick(d)
n_sent = len(sets)
check("_batt_tick: block re-sent while unconfirmed", mgr.st.state == "changed" and n_sent >= 3 and not mgr.st.block_confirmed, (n_sent, mgr.st))
fake_m.messages["PARAM_VALUE"] = SimpleNamespace(param_id="BATT_ARM_VOLT", param_value=20.0)
clock.t += 0.1
RealDrone._batt_tick(d)
for i in range(30):
    clock.t += 0.1
    RealDrone._batt_tick(d)
check("_batt_tick: echo seen -> confirmed, no more re-sends", mgr.st.block_confirmed and len(sets) == n_sent, (len(sets), n_sent))
check("_batt_tick: confirmation logged", any("confirmed" in g for g in gev), gev)
real_drone.time.monotonic = _real_monotonic

bp.time.monotonic = _real_monotonic
print(f"\n{'ALL PASS' if not fails else f'{fails} FAIL'}")
sys.exit(1 if fails else 0)
