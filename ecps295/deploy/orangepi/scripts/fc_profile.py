#!/usr/bin/env python3
"""FC battery profiles by hand (2026-12-02): show, apply or capture config/fc_profiles/<N>s.parm on the flight controller.

The companion checks the profile at every start (companion/battery_profile.py) and switches only between profiles the
FC already carries a marker for (BATT_SERIAL_NUM) and only to tuned ones. This tool does the rest, disarmed only:

  fc_profile.py status                      pack voltage / cells, FC marker, FC vs each profile, the companion's decision
  fc_profile.py apply 3s [--allow-untuned]  write a profile (block arming, write, verify, marker last)
  fc_profile.py capture 2s                  the FC's current values become the profile file (after tuning in Mission
                                            Planner), and the FC is marked as carrying it; copy the file back to the repo

Run on the Pi against a mavlink-router endpoint the companion does not use (default udpin:127.0.0.1:14570, the bench
tap; --url to change). The pack must match the profile (cells from the voltage) unless --force.
"""
from __future__ import annotations

import argparse
import os
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "companion"))
import battery_profile as bp  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("cmd", choices=["status", "apply", "capture"])
ap.add_argument("profile", nargs="?", help="2s | 3s (apply / capture)")
ap.add_argument("--url", default=os.environ.get("ECPS_FC_URL", "udpin:127.0.0.1:14570"))
ap.add_argument("--fc-sysid", type=int, default=1)
ap.add_argument("--dir", default=str(HERE.parent / "config" / "fc_profiles"), help="profile folder")
ap.add_argument("--allow-untuned", action="store_true", help="apply: allow a profile marked @status untuned")
ap.add_argument("--force", action="store_true", help="apply / capture: even when the pack's cell count differs")
ap.add_argument("--out", default="", help="capture: write here instead of over the profile file")


def connect(url: str, sysid: int):
    from pymavlink import mavutil
    m = mavutil.mavlink_connection(url, source_system=253)  # not 254 (companion) / 255 (Mission Planner)
    end = time.monotonic() + 15
    while time.monotonic() < end:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
        if hb and hb.get_srcSystem() == sysid and hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            m.target_system, m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
            m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 2, 1)
            return m
    sys.exit(f"no heartbeat from FC sysid {sysid} on {url}")


def pack(m, window_s: float = 3.0, wait_s: float = 10.0) -> tuple[float | None, int | None]:
    """(last volts, cells once stable for window_s, else None)."""
    band, since, volts = -1, time.monotonic(), None
    end = time.monotonic() + wait_s
    while time.monotonic() < end:
        msg = m.recv_match(type="SYS_STATUS", blocking=True, timeout=0.5)
        if msg is None or msg.voltage_battery == 0xFFFF:
            continue
        volts = msg.voltage_battery / 1000.0
        c = bp.cells_for(volts)
        if c != band:
            band, since = c, time.monotonic()
        if time.monotonic() - since >= window_s:
            return volts, c
    return volts, None


def armed(m) -> bool:
    hb = m.messages.get("HEARTBEAT")
    return bool(hb and hb.base_mode & 128)  # MAV_MODE_FLAG_SAFETY_ARMED


def rewrite(path: str, values: dict[str, float], out: str) -> list[str]:
    """Replace the values of NAME / @init NAME lines in place (comments and layout kept)."""
    changed, lines = [], Path(path).read_text(encoding="utf-8").splitlines(keepends=True)
    for i, line in enumerate(lines):
        mt = re.match(r"^(\s*(?:@init\s+)?)([A-Z0-9_]+)(\s+)([-+0-9.eE]+)(.*)$", line.rstrip("\n"))
        if mt and mt.group(2) in values:
            new = f"{values[mt.group(2)]:.7g}"
            if not bp.same(float(mt.group(4)), values[mt.group(2)]):
                changed.append(f"{mt.group(2)} {mt.group(4)} -> {new}")
            lines[i] = mt.group(1) + mt.group(2) + mt.group(3) + new + mt.group(5) + ("\n" if line.endswith("\n") else "")
    Path(out).write_text("".join(lines), encoding="utf-8")
    return changed


def main() -> int:
    a = ap.parse_args()
    profiles = bp.load_profiles(a.dir)
    want = None
    if a.cmd != "status":
        if not a.profile or not re.fullmatch(r"[0-9]+[sS]", a.profile) or int(a.profile[:-1]) not in profiles:
            ap.error(f"profile must be one of {[f'{c}s' for c in profiles]}")
        want = profiles[int(a.profile[:-1])]
    m = connect(a.url, a.fc_sysid)
    io = bp.ParamIO(m)
    volts, cells = pack(m)
    keys = {bp.MARKER, "BATT_ARM_VOLT"} | {k for p in profiles.values() for k in (*p.check, *p.init)}
    fc = io.read(sorted(keys))
    marker = fc.get(bp.MARKER)
    print(f"pack: {'?' if volts is None else f'{volts:.2f} V'} -> "
          f"{'no stable band' if cells is None else 'no pack (USB)' if cells == 0 else f'{cells}S'}")
    print(f"FC marker {bp.MARKER} = {marker if marker is None else int(marker)}   BATT_ARM_VOLT = {fc.get('BATT_ARM_VOLT')}"
          + ("   (arming BLOCKED by the companion)" if fc.get("BATT_ARM_VOLT", 0) >= bp.BLOCK_ARM_V else ""))
    for c, p in sorted(profiles.items()):
        d = bp.diff(p, fc)
        print(f"  {p.name} ({p.status}): " + ("FC matches" if not d else f"{len(d)} differ: " + ", ".join(d)))
    if a.cmd == "status":
        dec = bp.decide(cells, volts, marker, {k: v for k, v in fc.items() if k != bp.MARKER}, profiles)
        print(f"companion would: {dec.action} ({dec.reason}{'; ' + dec.warn if dec.warn else ''})")
        return 0
    if armed(m):
        print("FC armed: refusing")
        return 2
    if cells != want.cells and not a.force:
        print(f"pack is {cells}S, profile {want.name}: refusing (--force to override)")
        return 2
    if a.cmd == "apply":
        if not want.tuned and not a.allow_untuned:
            print(f"{want.name} profile is untuned: refusing (--allow-untuned for props-off / tuning sessions)")
            return 2
        problems = bp.apply_profile(io, want)
        print("applied" if not problems else "FAILED: " + "; ".join(problems) + " (arming blocked)")
        return 0 if not problems else 1
    # capture
    if fc.get("BATT_ARM_VOLT", 0) >= bp.BLOCK_ARM_V:
        print("BATT_ARM_VOLT is the companion's block value: set the real arming voltage first (or use apply)")
        return 2
    vals = {k: fc[k] for k in (*want.check, *want.init) if k in fc}
    missing = [k for k in (*want.check, *want.init) if k not in fc]
    if missing:
        print(f"FC did not report {missing}: refusing")
        return 1
    out = a.out or want.path
    changed = rewrite(want.path, vals, out)
    print(f"wrote {out}: " + (", ".join(changed) if changed else "no value changed"))
    if not io.write(bp.MARKER, want.cells):
        print(f"FAILED to set {bp.MARKER} = {want.cells}")
        return 1
    print(f"FC marked as carrying {want.name}. Copy {out} back to the repo (ecps295/deploy/orangepi/config/fc_profiles/).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
