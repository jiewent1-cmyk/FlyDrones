#!/usr/bin/env python3
"""SITL end-to-end test of the FC battery profiles (2S / 3S) on the simulation PC (ROG, Ubuntu), 2026-12-02.

The companion code of this tree (ecps_companion.py --mode shadow|guided --sitl, battery_profile.sitl: true) and the
hand tool scripts/fc_profile.py against ArduCopter 4.7.0 SITL. Each case runs its own SITL (own work folder, blank
EEPROM unless the case reuses the previous one), instance -I7..-I9 only. Process layout as sitl_hil_rog.py: the test is
the GCS (sysid 255) on SERIAL0 (TCP 5760 + 10 x instance), the companion on SERIAL2 (udpclient 127.0.0.1:14560 +
instance), fc_profile.py (C7) on SERIAL3 (udpclient 127.0.0.1:14570 + instance). Pack voltage = SIM_BATT_VOLTAGE with
SIM_BATT_CAP_AH 0 (constant voltage, no state-of-charge model).

  C1  FC unmanaged (BATT_SERIAL_NUM -1), 2s.parm values, 2S pack   -> ok, nothing written, GCS arms (then disarms)
  C2  as C1, 3S pack                                               -> blocked, BATT_ARM_VOLT 20, arming refused
                                                                      (STATUSTEXT "arming voltage")
  C3  FC managed 2S (marker 2 + 2s values), profile folder = temp copy with 3s.parm "@status tuned", 3S pack
                                                                   -> applied, 3s checked values + MOT_THST_HOVER on
                                                                      the FC, BATT_SERIAL_NUM 3, GCS arms
  C4  C3's EEPROM, SITL + companion restarted, 3S                  -> ok, nothing written
  C5  as C2 with --mode guided                                     -> companion exits != 0, "refusing guided: battery profile"
  C6  FC managed 2S, 3S pack, repo profiles (3s untuned)           -> blocked, 2s values untouched, arming refused
  C7  fc_profile.py on a 3S pack (FC unmanaged, 2s values)         -> status sane; apply 3s refused without
                                                                      --allow-untuned, applied with it; capture 3s --out
                                                                      <tmp> loads with battery_profile.load_profile
  C8  C1's start (2S, ok), then SIM_BATT_VOLTAGE 12.6 while the companion runs
                                                                   -> tick() sees 3S, BATT_ARM_VOLT 20, arming refused

"Nothing written" = no unsolicited PARAM_VALUE of a profile key / BATT_ARM_VOLT / marker on the GCS channel (ArduPilot broadcasts the echo of every PARAM_SET to
all channels, a PARAM_REQUEST_READ answer only to the asking one) + the read-back values.

    ~/miniconda3/envs/flydrones/bin/python ecps295/deploy/orangepi/scripts/sitl_batt_profile_rog.py \
        --out-dir ~/sim/batt_sitl --instance 8 [--only C1,C3,C4]

Output: <out-dir>/report.json, report.md, one folder per case (sitl.log, companion.log, companion logs, gcs.json).
SITL dataflash logs and EEPROM images are deleted after each case (disk).
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml
from pymavlink import mavutil

TREE = Path(__file__).resolve().parents[4]  # worktree root (ecps295/deploy/orangepi/scripts/<this>)
OPI = TREE / "ecps295/deploy/orangepi"
HOME = Path.home()
sys.path.insert(0, str(OPI / "companion"))
import battery_profile as bp  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--sitl-bin", default=str(HOME / "sim/fw_ecps295_flowgate/arducopter_sitl_gate"))
ap.add_argument("--copter-parm", default=str(HOME / "sim/ardupilot/Tools/autotest/default_params/copter.parm"))
ap.add_argument("--python", default=str(HOME / "miniconda3/envs/flydrones/bin/python"), help="companion / fc_profile.py")
ap.add_argument("--brain", default=str(HOME / "sim/FlyDrones/ecps295/minifly/minifly_v4.npz"),
                help="connectome (not in git; read only, passed as --set brain.source)")
ap.add_argument("--out-dir", default=str(HOME / "sim/batt_sitl"))
ap.add_argument("--instance", type=int, default=8, choices=[7, 8, 9])
ap.add_argument("--only", default="", help="comma list of cases (default: all; C4 needs C3 in the same run)")
a = ap.parse_args()
OUT = Path(a.out_dir)
OUT.mkdir(parents=True, exist_ok=True)

HW0 = yaml.safe_load((OPI / "config/companion.yaml").read_text())  # committed config: read only, copies are edited
PROF_DIR = OPI / "config/fc_profiles"
P = bp.load_profiles(PROF_DIR)
P2, P3 = P[2], P[3]
SERIAL0 = 5760 + 10 * a.instance
COMP_PORT = 14560 + a.instance
TOOL_PORT = 14570 + a.instance
V2S, V3S = 8.4, 12.6
ARM, DISARM = 1, 0
ALL_KEYS = sorted({bp.MARKER, "BATT_ARM_VOLT"} | {k for p in P.values() for k in (*p.check, *p.init)})


def profile_lines(p: bp.Profile) -> list[str]:
    return [f"{k} {v:.7g}" for k, v in {**p.check, **p.init}.items()]


def matches(p: bp.Profile, fc: dict, keys=None) -> list[str]:
    """Keys of p (checked + @init, or keys) whose FC value differs ('NAME fc=… want=…')."""
    want = {**p.check, **p.init}
    out = []
    for k in keys or want:
        got = fc.get(k)
        if got is None or not bp.same(got, want[k]):
            out.append(f"{k} fc={got} want={want[k]:g}")
    return out


# ====================================================================== one SITL (+ companion) session
class Session:
    def __init__(self, name: str, *, volts: float, marker: int, extra: list[str] | None = None,
                 eeprom_from: Path | None = None, serial3: bool = False):
        self.name = name
        self.W = OUT / name
        if self.W.exists():
            shutil.rmtree(self.W)
        self.W.mkdir(parents=True)
        if eeprom_from is not None:
            shutil.copy(eeprom_from, self.W / "eeprom.bin")
        self.procs: list[subprocess.Popen] = []
        self.comp: subprocess.Popen | None = None
        self.serial3 = serial3
        self.parm = ["SERIAL2_PROTOCOL 2", f"SIM_BATT_VOLTAGE {volts}", "SIM_BATT_CAP_AH 0", f"{bp.MARKER} {marker}",
                     *profile_lines(P2), *(["SERIAL3_PROTOCOL 2"] if serial3 else []), *(extra or [])]
        self.obs = {"modes": [], "fc_text": [], "text254": [], "ack": [], "pv": [], "volts": []}
        self.reading: set[str] = set()
        self.setting: set[str] = set()
        self.rc = {"last": 0.0, "hb": 0.0, "req": 0.0}
        self.t0 = time.monotonic()

    def t(self) -> float:
        return round(time.monotonic() - self.t0, 2)

    # ------------------------------------------------------------------ processes (only PIDs started here are signalled)
    def _start(self, cmd, log, env=None) -> subprocess.Popen:
        p = subprocess.Popen(cmd, stdout=open(self.W / log, "w"), stderr=subprocess.STDOUT, cwd=self.W,
                             start_new_session=True, env=env)
        self.procs.append(p)
        STARTED.append(p.pid)
        with (self.W / "pids.txt").open("a") as fo:
            fo.write(f"{p.pid} {log} {' '.join(map(str, cmd))[:300]}\n")
        return p

    def start_sitl(self) -> None:
        (self.W / "sitl.parm").write_text("\n".join(self.parm) + "\n")
        cmd = [a.sitl_bin, "--model", "+", "--speedup", "1", f"-I{a.instance}",
               "--defaults", f"{a.copter_parm},{self.W / 'sitl.parm'}", "--serial2", f"udpclient:127.0.0.1:{COMP_PORT}"]
        if self.serial3:
            cmd += ["--serial3", f"udpclient:127.0.0.1:{TOOL_PORT}"]
        self.sitl = self._start(cmd, "sitl.log")
        self.g = None
        t0 = time.monotonic()
        while self.g is None and time.monotonic() - t0 < 30:
            time.sleep(0.5)
            try:
                self.g = mavutil.mavlink_connection(f"tcp:127.0.0.1:{SERIAL0}", source_system=255, retries=1)
            except Exception:
                self.g = None
        assert self.g is not None, "no TCP connection to SITL SERIAL0"
        assert self.g.wait_heartbeat(timeout=60) is not None, "no SITL heartbeat"
        self.g.target_system, self.g.target_component = 1, 1
        self.t0 = time.monotonic()

    def start_companion(self, mode: str = "shadow", prof_dir: Path = PROF_DIR, seconds: float = 150.0) -> None:
        hw = json.loads(json.dumps(HW0))
        hw.setdefault("console", {})["port"] = 0
        hw["battery_profile"] = {**(hw.get("battery_profile") or {}), "sitl": True, "dir": str(prof_dir)}
        hw_yaml = self.W / "companion_hw.yaml"
        hw_yaml.write_text(yaml.safe_dump(hw))
        env = dict(os.environ, ECPS_ROOT=str(TREE))
        self.t_comp = time.monotonic()
        self.comp = self._start([a.python, "-u", str(OPI / "companion/ecps_companion.py"), "--mode", mode, "--sitl",
                                 "--url", f"udpin:127.0.0.1:{COMP_PORT}", "--tag", f"batt_{self.name}",
                                 "--hw", str(hw_yaml), "--log-dir", str(self.W / "clog"), "--camera", "sim", "--tof", "sim",
                                 "--seconds", str(seconds), "--set", f"brain.source={a.brain}"], "companion.log", env=env)

    def stop(self, keep_eeprom: bool = False) -> None:
        for p in self.procs[::-1]:
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        for p in self.procs[::-1]:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                p.wait(timeout=5)
        try:
            self.g.close()
        except Exception:
            pass
        (self.W / "gcs.json").write_text(json.dumps(self.obs, default=str))
        shutil.rmtree(self.W / "logs", ignore_errors=True)  # SITL dataflash logs (disk)
        if not keep_eeprom and (self.W / "eeprom.bin").exists():
            (self.W / "eeprom.bin").unlink()

    # ------------------------------------------------------------------ the GCS
    def pump(self, sec: float) -> None:
        g, rc, obs = self.g, self.rc, self.obs
        t_end = time.monotonic() + sec
        while time.monotonic() < t_end:
            now = time.monotonic()
            if now - rc["last"] > 0.1:  # sticks centred, throttle low
                g.mav.rc_channels_override_send(1, 1, 1500, 1500, 1000, 1500, 0, 0, 0, 0)
                rc["last"] = now
            if now - rc["hb"] > 1.0:
                g.mav.heartbeat_send(6, 8, 0, 0, 0)
                rc["hb"] = now
            if now - rc["req"] > 5.0:  # SYS_STATUS, EKF_STATUS_REPORT
                for mid, hz in ((1, 2), (193, 2)):
                    g.mav.command_long_send(1, 1, 511, 0, mid, 1e6 / hz, 0, 0, 0, 0, 0)
                rc["req"] = now
            m = g.recv_match(blocking=True, timeout=0.05)
            if m is None:
                continue
            k, src = m.get_type(), m.get_srcSystem()
            if src == 254 and k == "STATUSTEXT":
                obs["text254"].append((self.t(), m.text))
            elif src == 1:
                if k == "HEARTBEAT":
                    mode, armed = mavutil.mode_string_v10(m), bool(m.base_mode & 128)
                    if not obs["modes"] or obs["modes"][-1][1:] != [mode, armed]:
                        obs["modes"].append([self.t(), mode, armed])
                elif k == "STATUSTEXT":
                    obs["fc_text"].append((self.t(), m.text))
                elif k == "COMMAND_ACK":
                    obs["ack"].append((self.t(), m.command, m.result))
                elif k == "SYS_STATUS" and m.voltage_battery != 0xFFFF:
                    v = round(m.voltage_battery / 1000.0, 3)
                    if not obs["volts"] or obs["volts"][-1][1] != v:
                        obs["volts"].append((self.t(), v))
                elif k == "PARAM_VALUE":
                    n = m.param_id.rstrip("\0") if isinstance(m.param_id, str) else m.param_id.decode().rstrip("\0")
                    who = "gcs_read" if n in self.reading else "gcs_set" if n in self.setting else "unsolicited"
                    obs["pv"].append((self.t(), n, float(m.param_value), who))

    def armed_now(self) -> bool:
        return self.obs["modes"][-1][2] if self.obs["modes"] else False

    def volts_now(self):
        return self.obs["volts"][-1][1] if self.obs["volts"] else None

    def writes(self, after: float = 0.0) -> list:
        """Unsolicited PARAM_VALUE of a profile key = some other channel's PARAM_SET (the companion's / the tool's). The
        FC broadcasts its own saves too (BARO*_GND_PRESS, INS_* calibration at boot): other names are ignored."""
        return [(t, n, v) for t, n, v, w in self.obs["pv"] if w == "unsolicited" and t >= after and n in ALL_KEYS]

    def read_params(self, names, timeout: float = 6.0) -> dict:
        names = set(names)
        self.reading = names
        t_start = self.t()
        out: dict[str, float] = {}
        end = time.monotonic() + timeout
        last_req = 0.0
        while names - out.keys() and time.monotonic() < end:
            if time.monotonic() - last_req > 1.5:
                for n in sorted(names - out.keys()):
                    self.g.mav.param_request_read_send(1, 1, n.encode(), -1)
                last_req = time.monotonic()
            self.pump(0.2)
            for t, n, v, w in self.obs["pv"]:
                if t >= t_start and w == "gcs_read" and n in names:
                    out[n] = v
        self.pump(0.3)  # late answers still count as reads
        self.reading = set()
        return out

    def set_param(self, name: str, value: float) -> bool:
        self.setting.add(name)
        t_start = self.t()
        for _ in range(3):
            self.g.mav.param_set_send(1, 1, name.encode(), value, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            self.pump(1.0)
            if any(t >= t_start and n == name and bp.same(v, value) for t, n, v, _ in self.obs["pv"]):
                break
        self.setting.discard(name)
        return any(t >= t_start and n == name and bp.same(v, value) for t, n, v, _ in self.obs["pv"])

    def wait_ekf(self, timeout: float = 120.0) -> float:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.pump(1.0)
            e = self.g.messages.get("EKF_STATUS_REPORT")
            if e is not None and (e.flags & 0x1F) == 0x1F and time.monotonic() - t0 > 20:
                break
        return round(time.monotonic() - t0, 1)

    def comp_lines(self, sub: str) -> list[str]:
        p = self.W / "companion.log"
        return [ln.strip() for ln in p.read_text(errors="replace").splitlines() if sub in ln] if p.exists() else []

    def wait_comp(self, sub: str, timeout: float = 120.0, n: int = 1) -> list[str]:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            got = self.comp_lines(sub)
            if len(got) >= n:
                return got
            if self.comp is not None and self.comp.poll() is not None:
                break
            self.pump(0.5)
        return self.comp_lines(sub)

    def try_arm(self, tries: int = 1) -> dict:
        """STABILIZE, throttle low, MAV_CMD_COMPONENT_ARM_DISARM; disarm at once when it armed."""
        res = {"attempts": []}
        self.g.set_mode("STABILIZE")
        self.pump(1.5)
        for i in range(tries):
            t_start = self.t()
            self.g.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, ARM, 0, 0, 0, 0, 0, 0)
            end = time.monotonic() + 4.0
            while time.monotonic() < end and not self.armed_now():
                self.pump(0.2)
            self.pump(0.5)
            ack = [r for t, c, r in self.obs["ack"] if t >= t_start and c == 400]
            txt = [x for t, x in self.obs["fc_text"] if t >= t_start - 0.2]
            res["attempts"].append({"t": t_start, "ack": ack[0] if ack else None, "armed": self.armed_now(), "fc_text": txt})
            if self.armed_now():
                break
            self.pump(2.0)
        res["armed"] = self.armed_now()
        res["mode"] = self.obs["modes"][-1][1] if self.obs["modes"] else None
        if res["armed"]:
            self.g.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, DISARM, 0, 0, 0, 0, 0, 0)
            end = time.monotonic() + 5.0
            while time.monotonic() < end and self.armed_now():
                self.pump(0.2)
            res["disarmed_after"] = not self.armed_now()
        return res


# ====================================================================== helpers
STARTED: list[int] = []


def bp_lines(s: Session) -> list[str]:
    return s.comp_lines("[battery profile]")


def bp_state(lines: list[str]) -> str | None:
    m = re.search(r"\[battery profile\] (\w+):", lines[0]) if lines else None
    return m.group(1) if m else None


def arm_text_has(arm: dict, sub: str) -> bool:
    return any(sub.lower() in x.lower() for at in arm["attempts"] for x in at["fc_text"])


class Case:
    def __init__(self, name: str):
        self.res = {"case": name, "checks": [], "evidence": {}}

    def check(self, what: str, ok: bool, detail=None) -> None:
        self.res["checks"].append({"check": what, "pass": bool(ok), "detail": detail})

    def ev(self, **kw) -> None:
        self.res["evidence"].update(kw)


def common_start(s: Session, c: Case, mode="shadow", prof_dir=PROF_DIR, seconds=150.0, ekf=True) -> list[str]:
    s.start_sitl()
    s.start_companion(mode, prof_dir, seconds)
    if ekf:
        c.ev(ekf_ready_s=s.wait_ekf())
    lines = s.wait_comp("[battery profile]", timeout=120)
    c.ev(battery_profile_lines=lines, pack_volts_gcs=s.volts_now())
    s.pump(2.0)
    return lines


# ====================================================================== cases
def case_c1() -> dict:
    c = Case("C1")
    s = Session("C1", volts=V2S, marker=-1)
    try:
        lines = common_start(s, c)
        c.check("companion state ok", bp_state(lines) == "ok", lines)
        fc = s.read_params(ALL_KEYS)
        c.ev(fc_params=fc, companion_writes=s.writes())
        c.check("no parameter written (no unsolicited PARAM_VALUE)", not s.writes(), s.writes())
        c.check("FC still = 2s profile, marker -1", not matches(P2, fc) and fc.get(bp.MARKER) == -1,
                matches(P2, fc) + [f"marker {fc.get(bp.MARKER)}"])
        arm = s.try_arm(tries=3)
        c.ev(arm=arm)
        c.check("GCS arms (STABILIZE), then disarms", arm["armed"] and arm.get("disarmed_after"), arm)
    finally:
        s.stop()
    return c.res


def case_c2(mode: str = "shadow") -> dict:
    c = Case("C2")
    s = Session("C2", volts=V3S, marker=-1)
    try:
        lines = common_start(s, c)
        c.check("companion state blocked", bp_state(lines) == "blocked", lines)
        fc = s.read_params(ALL_KEYS)
        c.ev(fc_params=fc, companion_writes=s.writes())
        c.check("BATT_ARM_VOLT reads 20", bp.same(fc.get("BATT_ARM_VOLT", 0), bp.BLOCK_ARM_V), fc.get("BATT_ARM_VOLT"))
        others = [k for k in matches(P2, fc) if not k.startswith("BATT_ARM_VOLT")]
        c.check("only BATT_ARM_VOLT written (others = 2s, marker -1)",
                not others and fc.get(bp.MARKER) == -1 and {n for _, n, _ in s.writes()} <= {"BATT_ARM_VOLT"},
                {"differ": others, "writes": s.writes()})
        arm = s.try_arm(tries=1)
        c.ev(arm=arm)
        c.check("arming refused", not arm["armed"] and arm["attempts"][0]["ack"] not in (0, None), arm)
        c.check("STATUSTEXT mentions arming voltage", arm_text_has(arm, "arming voltage"), arm)
    finally:
        s.stop()
    return c.res


def case_c3(tuned_dir: Path) -> dict:
    c = Case("C3")
    s = Session("C3", volts=V3S, marker=2)
    try:
        lines = common_start(s, c, prof_dir=tuned_dir)
        c.check("companion state applied", bp_state(lines) == "applied", lines)
        fc = s.read_params(ALL_KEYS)
        c.ev(fc_params=fc, companion_writes=s.writes())
        c.check("3s checked values + MOT_THST_HOVER on the FC", not matches(P3, fc), matches(P3, fc))
        c.check("BATT_SERIAL_NUM 3", fc.get(bp.MARKER) == 3, fc.get(bp.MARKER))
        wn = [n for _, n, _ in s.writes()]
        c.check("write order: BATT_ARM_VOLT 20 first, marker last",
                bool(wn) and wn[0] == "BATT_ARM_VOLT" and bp.same(s.writes()[0][2], bp.BLOCK_ARM_V) and wn[-1] == bp.MARKER, wn)
        arm = s.try_arm(tries=3)
        c.ev(arm=arm)
        c.check("GCS arms (STABILIZE), then disarms", arm["armed"] and arm.get("disarmed_after"), arm)
        s.pump(3.0)  # EEPROM flush before the stop
    finally:
        s.stop(keep_eeprom=True)
    return c.res


def case_c4(tuned_dir: Path) -> dict:
    c = Case("C4")
    ee = OUT / "C3" / "eeprom.bin"
    if not ee.exists():
        c.check("C3 EEPROM available", False, str(ee))
        return c.res
    s = Session("C4", volts=V3S, marker=2, eeprom_from=ee)  # same defaults as C3: the EEPROM must win
    try:
        lines = common_start(s, c, prof_dir=tuned_dir)
        c.check("companion state ok", bp_state(lines) == "ok", lines)
        fc = s.read_params(ALL_KEYS)
        c.ev(fc_params=fc, companion_writes=s.writes())
        c.check("no parameter written", not s.writes(), s.writes())
        c.check("FC kept 3s values + marker 3 over the restart", not matches(P3, fc, list(P3.check)) and fc.get(bp.MARKER) == 3,
                matches(P3, fc, list(P3.check)) + [f"marker {fc.get(bp.MARKER)}"])
        arm = s.try_arm(tries=3)
        c.ev(arm=arm)
        c.check("GCS arms (STABILIZE), then disarms", arm["armed"] and arm.get("disarmed_after"), arm)
    finally:
        s.stop()
        (OUT / "C3" / "eeprom.bin").unlink(missing_ok=True)
    return c.res


def case_c5() -> dict:
    c = Case("C5")
    s = Session("C5", volts=V3S, marker=-1)
    try:
        s.start_sitl()
        s.start_companion("guided", PROF_DIR, 150.0)
        end = time.monotonic() + 120
        while time.monotonic() < end and s.comp.poll() is None:
            s.pump(0.5)
        rc = s.comp.poll()
        lines = bp_lines(s)
        ref = s.comp_lines("refusing guided: battery profile")
        tail = (s.W / "companion.log").read_text(errors="replace").splitlines()[-8:]
        fc = s.read_params(["BATT_ARM_VOLT", bp.MARKER])
        c.ev(battery_profile_lines=lines, exit_code=rc, refusing_lines=ref, companion_log_tail=tail, fc_params=fc,
             companion_writes=s.writes())
        c.check("companion state blocked", bp_state(lines) == "blocked", lines)
        c.check("companion exited, code != 0", rc is not None and rc != 0, rc)
        c.check("log has 'refusing guided: battery profile'", bool(ref), ref)
        c.check("BATT_ARM_VOLT reads 20", bp.same(fc.get("BATT_ARM_VOLT", 0), bp.BLOCK_ARM_V), fc)
    finally:
        s.stop()
    return c.res


def case_c6() -> dict:
    c = Case("C6")
    s = Session("C6", volts=V3S, marker=2)
    try:
        lines = common_start(s, c)
        c.check("companion state blocked (3s untuned)", bp_state(lines) == "blocked" and "untuned" in lines[0], lines)
        fc = s.read_params(ALL_KEYS)
        c.ev(fc_params=fc, companion_writes=s.writes())
        others = [k for k in matches(P2, fc) if not k.startswith("BATT_ARM_VOLT")]
        c.check("2s values untouched, marker 2", not others and fc.get(bp.MARKER) == 2, others + [f"marker {fc.get(bp.MARKER)}"])
        c.check("only BATT_ARM_VOLT written, = 20",
                {n for _, n, _ in s.writes()} == {"BATT_ARM_VOLT"} and bp.same(fc.get("BATT_ARM_VOLT", 0), bp.BLOCK_ARM_V),
                s.writes())
        arm = s.try_arm(tries=1)
        c.ev(arm=arm)
        c.check("arming refused, STATUSTEXT arming voltage", not arm["armed"] and arm_text_has(arm, "arming voltage"), arm)
    finally:
        s.stop()
    return c.res


def run_tool(s: Session, args: list[str], timeout: float = 90.0) -> dict:
    """fc_profile.py on SERIAL3 while the GCS keeps pumping."""
    log = s.W / f"tool_{len(list(s.W.glob('tool_*.log')))}_{args[0]}.log"
    cmd = [a.python, str(OPI / "scripts/fc_profile.py"), *args, "--url", f"udpin:127.0.0.1:{TOOL_PORT}"]
    t_start = s.t()
    p = s._start(cmd, log.name)
    end = time.monotonic() + timeout
    while p.poll() is None and time.monotonic() < end:
        s.pump(0.3)
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGKILL)
        p.wait()
    return {"cmd": " ".join(["fc_profile.py", *args]), "rc": p.returncode, "out": log.read_text(errors="replace").strip(),
            "writes": [(n, v) for t, n, v in s.writes(t_start)]}


def case_c7() -> dict:
    c = Case("C7")
    s = Session("C7", volts=V3S, marker=-1, serial3=True)
    tmp = s.W / "captured_3s.parm"
    try:
        s.start_sitl()
        s.pump(3.0)
        st = run_tool(s, ["status"])
        c.check("status: pack 3S, marker -1, 2S matches, would block",
                st["rc"] == 0 and "-> 3S" in st["out"] and "= -1" in st["out"] and "2S (tuned): FC matches" in st["out"]
                and "companion would: block" in st["out"] and not st["writes"], st)
        r1 = run_tool(s, ["apply", "3s"])
        c.check("apply 3s without --allow-untuned refused (rc 2, nothing written)",
                r1["rc"] == 2 and "untuned" in r1["out"] and not r1["writes"], r1)
        r2 = run_tool(s, ["apply", "3s", "--allow-untuned"])
        fc = s.read_params(ALL_KEYS)
        c.check("apply 3s --allow-untuned: rc 0, 3s + MOT_THST_HOVER on the FC, marker 3",
                r2["rc"] == 0 and "applied" in r2["out"] and not matches(P3, fc) and fc.get(bp.MARKER) == 3,
                {"tool": r2, "differ": matches(P3, fc), "marker": fc.get(bp.MARKER)})
        st2 = run_tool(s, ["status"])
        c.check("status after apply: marker 3, 3S matches, would ok",
                st2["rc"] == 0 and "= 3" in st2["out"] and "3S (untuned): FC matches" in st2["out"]
                and "companion would: ok" in st2["out"], st2)
        r3 = run_tool(s, ["capture", "3s", "--out", str(tmp)])
        loaded = None
        try:
            prof = bp.load_profile(tmp)
            loaded = {"cells": prof.cells, "status": prof.status, "differ_vs_3s": bp.diff(P3, prof.check),
                      "init": prof.init}
        except Exception as e:
            loaded = {"error": f"{type(e).__name__}: {e}"}
        c.check("capture 3s --out <tmp>: rc 0, file loads, = 3s values",
                r3["rc"] == 0 and tmp.exists() and "error" not in loaded and loaded["cells"] == 3
                and not loaded["differ_vs_3s"] and bp.same(loaded["init"].get("MOT_THST_HOVER", -1), P3.init["MOT_THST_HOVER"]),
                {"tool": r3, "loaded": loaded})
        c.check("repo 3s.parm not touched by capture --out", bp.load_profile(PROF_DIR / "3s.parm").check == P3.check, None)
        c.ev(tool_runs=[st, r1, r2, st2, r3], fc_params_after_apply=fc, captured_profile=loaded)
    finally:
        s.stop()
    return c.res


def case_c8() -> dict:
    c = Case("C8")
    s = Session("C8", volts=V2S, marker=-1)
    try:
        lines = common_start(s, c, seconds=240.0)
        c.check("start: companion state ok on 2S", bp_state(lines) == "ok", lines)
        fc0 = s.read_params(["BATT_ARM_VOLT", "SIM_BATT_VOLTAGE"])
        t_sw = s.t()
        okset = s.set_param("SIM_BATT_VOLTAGE", V3S)
        s.pump(1.0)
        c.ev(fc_before=fc0, sim_batt_voltage_set_echo=okset)
        changed = s.wait_comp("[battery profile] changed", timeout=30)
        t_chg = s.t()
        s.pump(1.0)
        vtrace = [x for x in s.obs["volts"] if x[0] >= t_sw - 2]
        fc = s.read_params(["BATT_ARM_VOLT", bp.MARKER])
        c.ev(volts_after_switch=vtrace[:10], changed_lines=changed, detect_s=round(t_chg - t_sw, 1) if changed else None,
             fc_after=fc, companion_writes=s.writes(), text254=[x for t, x in s.obs["text254"] if "batt" in x.lower()][:5])
        c.check("SITL pack voltage followed SIM_BATT_VOLTAGE at runtime", any(abs(v - V3S) < 0.3 for _, v in vtrace), vtrace[:10])
        c.check("main loop tick: changed 2S -> 3S", bool(changed) and "2S -> 3S" in changed[0], changed)
        c.check("BATT_ARM_VOLT reads 20", bp.same(fc.get("BATT_ARM_VOLT", 0), bp.BLOCK_ARM_V), fc)
        arm = s.try_arm(tries=1)
        c.ev(arm=arm)
        c.check("arming refused, STATUSTEXT arming voltage", not arm["armed"] and arm_text_has(arm, "arming voltage"), arm)
        c.check("companion still running (shadow)", s.comp.poll() is None, s.comp.poll())
    finally:
        s.stop()
    return c.res


# ====================================================================== main
def main() -> int:
    for path in (a.sitl_bin, a.copter_parm, a.python, a.brain):
        if not Path(path).exists():
            sys.exit(f"missing {path}")
    tuned = OUT / "profiles_3s_tuned"
    shutil.rmtree(tuned, ignore_errors=True)
    shutil.copytree(PROF_DIR, tuned)
    t3 = tuned / "3s.parm"
    t3.write_text(re.sub(r"(?m)^@status untuned", "@status tuned", t3.read_text()))
    assert bp.load_profile(t3).tuned
    cases = {"C1": case_c1, "C2": case_c2, "C3": lambda: case_c3(tuned), "C4": lambda: case_c4(tuned), "C5": case_c5,
             "C6": case_c6, "C7": case_c7, "C8": case_c8}
    only = [x for x in a.only.split(",") if x] or list(cases)
    report_path = OUT / "report.json"
    allres = {"setup": {"tree": str(TREE), "sitl_bin": a.sitl_bin, "instance": a.instance, "serial0_tcp": SERIAL0,
                        "companion_udp": COMP_PORT, "tool_udp": TOOL_PORT, "copter_parm": a.copter_parm,
                        "python": a.python, "command": " ".join([sys.executable, *sys.argv])},
              "cases": {}}
    for name in only:
        print(f"=== {name}", flush=True)
        t0 = time.monotonic()
        try:
            res = cases[name]()
        except Exception as e:  # a crashed case is a failed case; the others go on
            import traceback

            res = {"case": name, "checks": [{"check": "case ran", "pass": False, "detail": f"{type(e).__name__}: {e}"}],
                   "trace": traceback.format_exc()[-2000:]}
        res["wall_s"] = round(time.monotonic() - t0, 1)
        res["pass"] = bool(res["checks"]) and all(x["pass"] for x in res["checks"])
        allres["cases"][name] = res
        for x in res["checks"]:
            print(f"  {'PASS' if x['pass'] else 'FAIL'} {x['check']}" + ("" if x["pass"] else f"  {str(x['detail'])[:400]}"),
                  flush=True)
        print(f"  -> {name} {'PASS' if res['pass'] else 'FAIL'} ({res['wall_s']} s)", flush=True)
        json.dump(allres, open(report_path, "w"), indent=1, default=str)
    shutil.rmtree(tuned, ignore_errors=True)
    alive = [p for p in STARTED if Path(f"/proc/{p}").exists() and "zombie" not in
             Path(f"/proc/{p}/status").read_text(errors="replace").lower()]
    allres["leftover_pids"] = alive
    json.dump(allres, open(report_path, "w"), indent=1, default=str)
    write_md(allres)
    print("->", report_path, OUT / "report.md", "leftover pids:", alive)
    return 0 if all(r["pass"] for r in allres["cases"].values()) else 1


def write_md(allres: dict) -> None:
    md = ["# ECPS295 FC battery profile SITL test (sitl_batt_profile_rog.py)", "",
          f"Generated {time.strftime('%Y-%m-%d %H:%M')}; tree {TREE}; SITL {a.sitl_bin} -I{a.instance}.", "",
          f"Command: `{allres['setup']['command']}`", "",
          "| case | result | wall s | key evidence |", "|---|---|---|---|"]
    for name, r in allres["cases"].items():
        ev = r.get("evidence", {})
        key = []
        if ev.get("battery_profile_lines"):
            key.append(ev["battery_profile_lines"][0][:200])
        if "exit_code" in ev:
            key.append(f"exit code {ev['exit_code']}")
        fc = ev.get("fc_params") or ev.get("fc_after") or ev.get("fc_params_after_apply") or {}
        if fc:
            key.append(f"BATT_ARM_VOLT {fc.get('BATT_ARM_VOLT')}, {bp.MARKER} {fc.get(bp.MARKER)}")
        if "companion_writes" in ev:
            key.append(f"writes {[n for _, n, _ in ev['companion_writes']]}")
        if ev.get("arm"):
            at = ev["arm"]["attempts"][-1]
            key.append(f"arm: armed {ev['arm']['armed']}, ACK {at['ack']}, text {[x for x in at['fc_text'] if 'rm' in x][:2]}")
        if ev.get("detect_s") is not None:
            key.append(f"changed detected {ev['detect_s']} s after SIM_BATT_VOLTAGE 12.6")
        md.append(f"| {name} | {'PASS' if r['pass'] else 'FAIL'} | {r.get('wall_s')} | "
                  + "<br>".join(key).replace("|", "/") + " |")
    md += ["", "## Checks", ""]
    for name, r in allres["cases"].items():
        md.append(f"### {name}: {'PASS' if r['pass'] else 'FAIL'}")
        for x in r["checks"]:
            md.append(f"- {'PASS' if x['pass'] else 'FAIL'} {x['check']}"
                      + ("" if x["pass"] else f": `{json.dumps(x['detail'], default=str)[:600]}`"))
        if r.get("trace"):
            md += ["```", r["trace"], "```"]
        md.append("")
    md += [f"Leftover processes started by the test: {allres.get('leftover_pids')}", "",
           "Setup: " + json.dumps(allres["setup"]), ""]
    (OUT / "report.md").write_text("\n".join(md))


if __name__ == "__main__":
    sys.exit(main())
