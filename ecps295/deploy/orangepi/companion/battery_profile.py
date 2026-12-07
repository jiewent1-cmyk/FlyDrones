"""FC battery profiles: one airframe, 2S or 3S packs (2026-12-02).

The voltage-dependent FC parameters (battery failsafe and arming voltage, motor voltage compensation, rate PIDs, hover
throttle) differ per pack: with the 2S set on a 3S pack the battery failsafe never fires (6.6 V = 2.2 V per cell) and
the rate loop runs at about twice its gain. Each profile is a file config/fc_profiles/<N>s.parm (format in 2s.parm).
The FC itself records which profile it carries in BATT_SERIAL_NUM (2 / 3; -1 = never managed).

At companion start, disarmed, BatteryProfileManager.ensure():
  pack           cell count from SYS_STATUS.voltage_battery, the same band for window_s
  no pack        < NO_PACK_V (FC on USB only): nothing to do, nothing can spin
  FC marker == pack, FC == profile          ok
  FC marker == pack, FC differs             block (someone changed it: capture or re-apply with fc_profile.py)
  FC marker = other profile                 auto_switch and the profile is tuned -> apply; otherwise block
  FC unmanaged (marker -1), FC == profile   ok (nothing written: the FC is already right for this pack)
  FC unmanaged, FC differs                  block (adopt it once with fc_profile.py capture / apply)
  voltage in no band                        block
Block = BATT_ARM_VOLT BLOCK_ARM_V: the FC refuses to arm ("Battery 1 below minimum arming voltage"); applying a
profile clears it. Nothing is ever written while the FC is armed. Applying writes BATT_ARM_VOLT BLOCK_ARM_V first and
the marker last, so a switch that stops half way leaves the FC blocked, never half-configured and armable.

In the main loop, tick() watches the pack passively (no parameter traffic, the loop owns the link): a pack whose cell
count differs from the one ensure() settled (or a first pack after "no pack") blocks arming and asks for a restart.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from pathlib import Path

MARKER = "BATT_SERIAL_NUM"
BLOCK_ARM_V = 20.0  # above any 2S / 3S pack: arming refused
NO_PACK_V = 5.0  # below: the FC runs from USB (or the 5 V rail) only
# resting voltage bands per cell count; the gap 8.75-9.0 V (a full 2S cannot read it, a 3S there is flat) is "unknown"
CELL_BANDS = {2: (6.0, 8.75), 3: (9.0, 13.1)}  # 3S top: HV LiPo 4.35 V per cell


@dataclass
class Profile:
    cells: int
    status: str  # "tuned" | "untuned"
    check: dict[str, float]  # written on a switch and verified at every start
    init: dict[str, float]  # written on a switch only (learned by the FC afterwards)
    path: str = ""

    @property
    def tuned(self) -> bool:
        return self.status == "tuned"

    @property
    def name(self) -> str:
        return f"{self.cells}S"


def load_profile(path: str | Path) -> Profile:
    cells, status, check, init = None, "untuned", {}, {}
    for n, line in enumerate(Path(path).read_text(encoding="utf-8").splitlines(), 1):
        row = line.partition("#")[0].split()
        if not row:
            continue
        try:
            if row[0] == "@cells":
                cells = int(row[1])
            elif row[0] == "@status":
                if row[1] not in ("tuned", "untuned"):
                    raise ValueError(f"status {row[1]!r}")
                status = row[1]
            elif row[0] == "@init":
                init[row[1]] = float(row[2])
            elif len(row) == 2 and not row[0].startswith("@"):
                check[row[0]] = float(row[1])
            else:
                raise ValueError("expected NAME VALUE, @cells N, @status S or @init NAME VALUE")
        except (IndexError, ValueError) as e:
            raise ValueError(f"{path}:{n}: {e}: {line.strip()}") from None
    if cells not in CELL_BANDS:
        raise ValueError(f"{path}: @cells missing or not one of {sorted(CELL_BANDS)}")
    if MARKER in check or MARKER in init:
        raise ValueError(f"{path}: {MARKER} is the profile marker, written by the companion, not part of a profile")
    if set(check) & set(init):
        raise ValueError(f"{path}: {sorted(set(check) & set(init))} both checked and @init")
    return Profile(cells, status, check, init, str(path))


def load_profiles(folder: str | Path) -> dict[int, Profile]:
    out: dict[int, Profile] = {}
    for p in sorted(Path(folder).glob("*s.parm")):
        prof = load_profile(p)
        if prof.cells in out:
            raise ValueError(f"two profiles for {prof.cells}S: {out[prof.cells].path}, {p}")
        out[prof.cells] = prof
    if not out:
        raise FileNotFoundError(f"no battery profiles (<N>s.parm) in {folder}")
    return out


def cells_for(volts: float | None) -> int | None:
    """Cell count for a resting pack voltage; 0 = no pack (USB power); None = no band."""
    if volts is None or not math.isfinite(volts):
        return None
    if volts < NO_PACK_V:
        return 0
    for n, (lo, hi) in CELL_BANDS.items():
        if lo <= volts <= hi:
            return n
    return None


def same(a: float, b: float) -> bool:
    return math.isclose(a, b, rel_tol=1e-4, abs_tol=1e-4)  # FC values are float32


def diff(profile: Profile, fc: dict[str, float]) -> list[str]:
    """Checked keys where the FC differs from the profile ('NAME fc=… want=…'), missing ones included."""
    out = []
    for k, want in profile.check.items():
        got = fc.get(k)
        if got is None:
            out.append(f"{k} missing")
        elif not same(got, want):
            out.append(f"{k} fc={got:g} want={want:g}")
    return out


@dataclass
class Decision:
    action: str  # "ok" | "apply" | "block" | "skip"
    reason: str
    profile: Profile | None = None
    warn: str = ""


def decide(cells: int | None, volts: float | None, marker: float | None, fc: dict[str, float],
           profiles: dict[int, Profile], auto_switch: bool = True) -> Decision:
    """Pure decision table (module docstring). fc = the FC's values of the detected profile's checked keys."""
    if cells == 0:
        return Decision("skip", f"no pack ({volts:.1f} V)")
    if cells is None:
        v = "no voltage" if volts is None else f"{volts:.2f} V"
        return Decision("block", f"pack {v} matches no profile")
    p = profiles.get(cells)
    if p is None:
        return Decision("block", f"no FC profile for {cells}S")
    m = None if marker is None or not math.isfinite(marker) else int(round(marker))
    if m == cells:
        d = diff(p, fc)
        if d:
            return Decision("block", f"FC differs from the {p.name} profile: {', '.join(d[:3])}"
                            + (f" (+{len(d) - 3})" if len(d) > 3 else ""), p)
        return Decision("ok", f"{p.name} profile", p, "" if p.tuned else f"{p.name} profile untuned")
    if m in profiles:
        if not auto_switch:
            return Decision("block", f"FC holds the {m}S profile, pack is {cells}S (auto_switch off)", p)
        if not p.tuned:
            return Decision("block", f"FC holds the {m}S profile, pack is {cells}S: {p.name} profile untuned", p)
        return Decision("apply", f"pack {cells}S, FC holds {m}S", p)
    d = diff(p, fc)  # unmanaged FC (marker -1 or unknown)
    if d:
        return Decision("block", f"FC unmanaged and differs from the {p.name} profile: {', '.join(d[:3])}"
                        + (f" (+{len(d) - 3})" if len(d) > 3 else ""), p)
    return Decision("ok", f"FC unmanaged, matches the {p.name} profile", p, "FC unmanaged (marker not set)")


class ParamIO:
    """FC parameters by name over a pymavlink connection. Call only from the thread that owns the link's receive side."""

    def __init__(self, m, timeout_s: float = 1.5, tries: int = 3):
        self.m, self.timeout_s, self.tries = m, timeout_s, tries

    @staticmethod
    def _name(msg) -> str:
        pid = msg.param_id
        return (pid.decode(errors="ignore") if isinstance(pid, bytes) else str(pid)).rstrip("\0")

    def _wait(self, names: set[str], out: dict[str, float], end: float) -> None:
        while names - out.keys() and time.monotonic() < end:
            msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.25)
            if msg is not None and self._name(msg) in names:
                out[self._name(msg)] = float(msg.param_value)

    def read(self, names) -> dict[str, float]:
        want, out = set(names), {}
        for _ in range(self.tries):
            for n in sorted(want - out.keys()):
                self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component, n.encode(), -1)
            self._wait(want, out, time.monotonic() + self.timeout_s)
            if not want - out.keys():
                break
        return out

    def send_set(self, name: str, value: float) -> None:
        # MAV_PARAM_TYPE_REAL32 (9): ArduPilot converts to the parameter's own type
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component, name.encode(), float(value), 9)

    def write(self, name: str, value: float) -> bool:
        """PARAM_SET until the FC echoes the value (PARAM_VALUE)."""
        for _ in range(self.tries):
            self.send_set(name, value)
            got: dict[str, float] = {}
            self._wait({name}, got, time.monotonic() + self.timeout_s)
            if name in got and same(got[name], value):
                return True
        return False


def apply_profile(io: ParamIO, p: Profile) -> list[str]:
    """Block, write the profile, verify, marker last. Returns the problems ([] = applied)."""
    if not io.write("BATT_ARM_VOLT", BLOCK_ARM_V):
        return ["could not block arming (BATT_ARM_VOLT)"]
    bad = [k for k, v in {**p.init, **{k: v for k, v in p.check.items() if k != "BATT_ARM_VOLT"}}.items()
           if not io.write(k, v)]
    if bad:
        return [f"write failed: {', '.join(bad)}"]
    if not io.write("BATT_ARM_VOLT", p.check.get("BATT_ARM_VOLT", BLOCK_ARM_V)):
        return ["write failed: BATT_ARM_VOLT"]
    d = diff(p, io.read(p.check))
    if d:
        io.write("BATT_ARM_VOLT", BLOCK_ARM_V)
        return [f"read-back differs: {', '.join(d)}"]
    if not io.write(MARKER, p.cells):
        io.write("BATT_ARM_VOLT", BLOCK_ARM_V)
        return [f"write failed: {MARKER}"]
    return []


@dataclass
class State:
    state: str = "off"  # off | skip | ok | applied | blocked | changed
    cells: int | None = None  # pack settled by ensure()
    profile: str = ""  # profile the FC carries after ensure ("2S" / "3S" / "")
    reason: str = ""
    warn: str = ""
    volts: float | None = None
    block_confirmed: bool = True  # False: a block (BATT_ARM_VOLT 20) was sent but the FC has not echoed it yet
    history: list[str] = field(default_factory=list)


class BatteryProfileManager:
    """ensure() once at start (blocking parameter I/O), tick() every loop (passive)."""

    def __init__(self, folder: str | Path, cfg: dict | None = None, log=print):
        cfg = cfg or {}
        self.enabled = bool(cfg.get("enabled", True))
        self.auto_switch = bool(cfg.get("auto_switch", True))
        self.window_s = float(cfg.get("window_s", 3.0))
        self.wait_s = float(cfg.get("wait_s", 15.0))
        self.profiles = load_profiles(folder) if self.enabled else {}
        self.log = log
        self.st = State()
        self._band: int | None = -1
        self._band_since = 0.0
        self._blocked_in_loop = False

    def _stable(self, volts: float | None, now: float) -> tuple[bool, int | None]:
        """Feed one voltage sample; (stable for window_s, cells)."""
        c = cells_for(volts)
        if c != self._band:
            self._band, self._band_since = c, now
        return now - self._band_since >= self.window_s, c

    def _set(self, state: str, reason: str, warn: str = "") -> State:
        self.st.state, self.st.reason, self.st.warn = state, reason, warn
        self.st.history.append(f"{state}: {reason}" + (f" [{warn}]" if warn else ""))
        self.log(f"[battery profile] {state}: {reason}" + (f" ({warn})" if warn else ""))
        return self.st

    def ensure(self, io: ParamIO, volts_fn, armed_fn, pump=lambda: None, clock=time.monotonic) -> State:
        """volts_fn() -> latest SYS_STATUS volts or None; pump() keeps the link's receive side moving while waiting."""
        if not self.enabled:
            return self._set("off", "disabled in the config")
        end = clock() + self.wait_s
        stable, cells = False, None
        while clock() < end:
            pump()
            self.st.volts = volts_fn()
            stable, cells = self._stable(self.st.volts, clock())
            if stable:
                break
        if not stable:
            cells = None  # never settled: treat as unknown
        if armed_fn():
            return self._set("skip", "FC armed: profile left alone")
        self.st.cells = cells
        p = self.profiles.get(cells or -1)
        names = [MARKER] + (list(p.check) if p else [])
        fc = io.read(names) if cells != 0 else {}
        marker = fc.pop(MARKER, None)
        if cells != 0 and marker is None:
            return self._block(io, "FC did not answer the parameter read")
        self.st.profile = f"{int(marker)}S" if marker is not None and int(round(marker)) in self.profiles else ""
        if cells is None and self.st.volts is not None and self.st.volts >= NO_PACK_V:
            dec = decide(None, self.st.volts, marker, fc, self.profiles, self.auto_switch)
        elif cells is None:
            dec = Decision("block", "no stable pack voltage")
        else:
            dec = decide(cells, self.st.volts, marker, fc, self.profiles, self.auto_switch)
        if dec.action == "skip":
            return self._set("skip", dec.reason)
        if dec.action == "ok":
            return self._set("ok", dec.reason, dec.warn)
        if dec.action == "block":
            return self._block(io, dec.reason)
        if armed_fn():
            return self._set("skip", "FC armed before the switch: profile left alone")
        problems = apply_profile(io, dec.profile)
        if problems:
            self.st.block_confirmed = not any("could not block" in x for x in problems)
            return self._set("blocked", f"switch to {dec.profile.name} failed: {'; '.join(problems)}")
        self.st.profile = dec.profile.name
        return self._set("applied", f"{dec.reason}: switched to {dec.profile.name}")

    def _block(self, io: ParamIO, reason: str) -> State:
        ok = io.write("BATT_ARM_VOLT", BLOCK_ARM_V)
        self.st.block_confirmed = ok  # unconfirmed: the loop keeps re-sending (RealDrone._batt_tick)
        return self._set("blocked", reason + ("" if ok else "; BATT_ARM_VOLT block NOT confirmed by the FC"))

    def tick(self, volts: float | None, armed: bool, now: float, send_set=None) -> str:
        """Passive check per loop tick. Returns a message when the pack no longer matches (once), else ''."""
        if not self.enabled or self.st.state in ("off",) or self._blocked_in_loop:
            return ""
        self.st.volts = volts
        stable, cells = self._stable(volts, now)
        if armed or not stable or cells is None or cells == self.st.cells:
            return ""
        if cells == 0:  # pack removed: the FC runs from USB, nothing can spin
            return ""
        self._blocked_in_loop = True
        self.st.block_confirmed = False  # confirmed by the caller when the FC echoes the value (UART may drop it)
        if send_set is not None:
            send_set("BATT_ARM_VOLT", BLOCK_ARM_V)
        was = "no pack" if self.st.cells in (0, None) else f"{self.st.cells}S"
        self._set("changed", f"pack changed {was} -> {cells}S after start: arming blocked, restart the companion")
        return self.st.reason
