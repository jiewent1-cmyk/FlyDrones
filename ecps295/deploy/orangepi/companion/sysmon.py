"""Companion system monitor for the ground console (2026-12-01): load and temperatures of the Orange Pi.

One SysMon per process; sample() is called with each console STATUS (2 Hz) and returns a small dict that goes out as
STATUS "sys". CPU use is the /proc/stat difference since the previous sample, so the first sample has no "cpu". Every
reader is optional: on a machine without /proc or /sys (macOS tests) the dict simply has fewer keys.

Keys (all optional):
    T_<zone>   temperature °C per thermal zone (the names the console has shown since 10-17: cpub, cpul, ddr, gpu, ...)
    load1      1-minute load average (kept for the readers of older recordings)
    load       [1, 5, 15]-minute load averages
    ncpu       number of CPUs
    cpu        [total %, core0 %, core1 %, ...] busy share since the previous sample
    freq       [[first cpu, last cpu, current MHz, allowed max MHz, hardware max MHz], ...] per cpufreq policy;
               allowed max below the hardware max = the kernel is capping the clock (thermal throttling)
    mem        [used MB, total MB] (used = total - available)
    proc       [CPU % of one core, RSS MB, threads] of this process (the companion)
    aff        CPUs this process may run on
    up         uptime s
    trip       {zone: [[°C, "p" passive | "c" critical | "h" hot | "a" active], ...]} the kernel's trip points; static,
               so only in the first sample and every 20th after (10 s at 2 Hz)
"""

from __future__ import annotations

import os
import time
from pathlib import Path

_THERMAL = Path("/sys/class/thermal")
_CPUFREQ = Path("/sys/devices/system/cpu/cpufreq")


def _zone_name(z: Path) -> str:
    return (z / "type").read_text().strip().replace("_thermal_zone", "").replace("_zone", "")


def _cpu_list(text: str) -> list[int]:
    """'0 1 2' or '0-5' or '0-1,6' -> [0, 1, 2]."""
    out = []
    for part in text.replace(",", " ").split():
        if "-" in part:
            a, b = part.split("-", 1)
            out.extend(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


class SysMon:
    def __init__(self, min_interval_s: float = 0.4):
        self.min_interval = min_interval_s
        self.zones = sorted(_THERMAL.glob("thermal_zone*")) if _THERMAL.is_dir() else []
        self.policies = []
        for p in sorted(_CPUFREQ.glob("policy*")) if _CPUFREQ.is_dir() else []:
            try:
                cpus = _cpu_list((p / "related_cpus").read_text())
                hw = int((p / "cpuinfo_max_freq").read_text()) // 1000
                self.policies.append((p, min(cpus), max(cpus), hw))
            except (OSError, ValueError):
                pass
        self.trips = {}
        for z in self.zones:
            try:
                pts = []
                for tp in sorted(z.glob("trip_point_*_temp"), key=lambda q: int(q.name.split("_")[2])):
                    kind = (z / tp.name.replace("_temp", "_type")).read_text().strip()
                    pts.append([round(int(tp.read_text()) / 1000, 1), kind[:1]])
                if pts:
                    self.trips[_zone_name(z)] = pts
            except (OSError, ValueError, IndexError):
                pass
        self.n = 0
        self.hz = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100
        self._stat = None      # previous /proc/stat rows: [(busy, total), ...], total row first
        self._proc = None      # previous (process ticks, monotonic s)
        self._last_t = 0.0
        self._last = {}

    def _temps(self, d: dict) -> None:
        for z in self.zones:
            try:
                d[f"T_{_zone_name(z)}"] = round(int((z / "temp").read_text()) / 1000, 1)
            except (OSError, ValueError):
                pass

    def _cpu(self, d: dict) -> None:
        try:
            rows = []
            with open("/proc/stat") as f:
                for line in f:
                    if not line.startswith("cpu"):
                        break
                    v = [int(x) for x in line.split()[1:]]
                    idle = v[3] + (v[4] if len(v) > 4 else 0)  # idle + iowait
                    total = sum(v[:8])                          # guest time is already in user / nice
                    rows.append((total - idle, total))
        except (OSError, ValueError):
            return
        prev, self._stat = self._stat, rows
        if prev is None or len(prev) != len(rows):
            return
        cpu = []
        for (b1, t1), (b0, t0) in zip(rows, prev):
            dt = t1 - t0
            cpu.append(round(100.0 * (b1 - b0) / dt, 1) if dt > 0 else 0.0)
        d["cpu"] = cpu

    def _freq(self, d: dict) -> None:
        out = []
        for p, lo, hi, hw in self.policies:
            try:
                cur = int((p / "scaling_cur_freq").read_text()) // 1000
                cap = int((p / "scaling_max_freq").read_text()) // 1000
                out.append([lo, hi, cur, cap, hw])
            except (OSError, ValueError):
                pass
        if out:
            d["freq"] = out

    def _mem(self, d: dict) -> None:
        try:
            m = {}
            with open("/proc/meminfo") as f:
                for line in f:
                    k, v = line.split(":", 1)
                    if k in ("MemTotal", "MemAvailable"):
                        m[k] = int(v.split()[0])
            d["mem"] = [round((m["MemTotal"] - m["MemAvailable"]) / 1024), round(m["MemTotal"] / 1024)]
        except (OSError, ValueError, KeyError):
            pass

    def _proc_stat(self, d: dict, now: float) -> None:
        try:
            s = Path("/proc/self/stat").read_text()
            f = s[s.rindex(")") + 2:].split()  # fields after the command name; f[0] = state (field 3)
            ticks = int(f[11]) + int(f[12])     # utime + stime (fields 14, 15)
            threads = int(f[17])                # num_threads (field 20)
            rss = int(f[21]) * os.sysconf("SC_PAGE_SIZE") / 2**20  # rss pages (field 24)
        except (OSError, ValueError, IndexError):
            return
        prev, self._proc = self._proc, (ticks, now)
        pct = None
        if prev is not None and now > prev[1]:
            pct = round(100.0 * (ticks - prev[0]) / self.hz / (now - prev[1]), 1)
        d["proc"] = [pct, round(rss, 1), threads]

    def sample(self) -> dict:
        now = time.monotonic()
        if now - self._last_t < self.min_interval:  # two STATUS paths close together: one reading for both
            return self._last
        d: dict = {}
        self._temps(d)
        try:
            la = os.getloadavg()
            d["load1"] = round(la[0], 2)
            d["load"] = [round(x, 2) for x in la]
        except (OSError, AttributeError):
            pass
        d["ncpu"] = os.cpu_count()
        self._cpu(d)
        self._freq(d)
        self._mem(d)
        self._proc_stat(d, now)
        try:
            d["aff"] = sorted(os.sched_getaffinity(0))
        except (AttributeError, OSError):
            pass
        try:
            d["up"] = round(float(Path("/proc/uptime").read_text().split()[0]))
        except (OSError, ValueError):
            pass
        if self.trips and self.n % 20 == 0:
            d["trip"] = self.trips
        self.n += 1
        self._last_t, self._last = now, d
        return d


if __name__ == "__main__":  # quick look on the Pi: python3 sysmon.py
    import json

    m = SysMon(0)
    m.sample()
    time.sleep(1.0)
    print(json.dumps(m.sample()))
