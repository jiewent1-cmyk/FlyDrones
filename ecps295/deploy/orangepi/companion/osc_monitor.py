"""Low-frequency position-loop oscillation monitor (2026-12-02, hover research).

2026-11-25 the drone oscillated in LOITER at ~0.6 Hz: pitch +-1-2 deg grew to +-12 deg within ~2 s and it crashed
(flight_20261125_164657.csv, t 232.3-237.0). That is the FC's own position loop (flow, rangefinder 0.3-0.7 m), which
the companion cannot damp. This watches roll and pitch (ATTITUDE) while the FC holds position itself (the caller
feeds it only in LOITER / GUIDED / POSHOLD ...; in STABILIZE / ALT_HOLD the swings are the pilot's) and tells the
pilot (STATUSTEXT) early so that they take over. It never commands anything.

Per angle: a high-pass (signal minus its EMA, tau_s) removes the trim, then the signal is cut into half-cycles at its
zero crossings (dead band deadband_deg). A half-cycle whose length fits the band (0.5 / f_max .. 0.5 / f_min) extends
the chain, any other resets it. Alarm when
  growing    the chain holds >= n_half half-cycles, the latest peak >= amp_deg and >= growth x the peak n_half - 1
             half-cycles before it, or
  sustained  the chain holds >= sustain_n half-cycles whose peaks are all >= sustain_deg.
"""
from __future__ import annotations

import math


class _Chan:
    def __init__(self):
        self.ema: float | None = None
        self.sign = 0
        self.t_cross: float | None = None
        self.peak = 0.0
        self.chain: list[tuple[float, float]] = []  # (half-cycle length s, peak |angle| deg)


class OscMonitor:
    NAMES = ("roll", "pitch")

    def __init__(self, cfg: dict | None = None):
        c = cfg or {}
        self.enabled = bool(c.get("enabled", True))
        self.f_min, self.f_max = (float(v) for v in c.get("band_hz", (0.3, 1.5)))
        self.tau = float(c.get("tau_s", 1.5))
        self.deadband = float(c.get("deadband_deg", 1.0))
        self.n_half = int(c.get("n_half", 3))
        self.amp = float(c.get("amp_deg", 5.0))
        self.growth = float(c.get("growth", 2.0))
        self.sustain_n = int(c.get("sustain_n", 4))
        self.sustain = float(c.get("sustain_deg", 6.0))
        self.alarms = 0
        self.reset()

    def reset(self) -> None:
        self._ch = tuple(_Chan() for _ in self.NAMES)
        self._last_t: float | None = None
        self.alarm = ""  # reason of the alarm raised by the last sample ("" = none)
        self.freq_hz: float | None = None  # of the longest current chain
        self.amp_deg = 0.0  # latest peak of that chain

    def update(self, t: float, roll_rad: float, pitch_rad: float) -> str:
        """One ATTITUDE sample (t = time_boot_ms / 1000; a repeated or older t is ignored). Returns the alarm or ""."""
        self.alarm = ""
        if not self.enabled or not all(v is not None and math.isfinite(v) for v in (roll_rad, pitch_rad)):
            return ""
        if self._last_t is not None and t <= self._last_t:
            if self._last_t - t > 5.0:  # FC reboot
                self.reset()
            return ""
        dt = 0.0 if self._last_t is None else min(0.5, t - self._last_t)
        self._last_t = t
        best = None
        for name, ch, v in zip(self.NAMES, self._ch, (math.degrees(roll_rad), math.degrees(pitch_rad))):
            ch.ema = v if ch.ema is None else ch.ema + (v - ch.ema) * min(1.0, dt / self.tau)
            hp = v - ch.ema
            s = 1 if hp > self.deadband else (-1 if hp < -self.deadband else 0)
            ch.peak = max(ch.peak, abs(hp))
            if s != 0 and s != ch.sign:
                if ch.sign != 0 and ch.t_cross is not None:
                    half = t - ch.t_cross
                    if 0.5 / self.f_max <= half <= 0.5 / self.f_min:
                        ch.chain = (ch.chain + [(half, ch.peak)])[-max(self.n_half, self.sustain_n):]
                    else:
                        ch.chain = []
                    why = self._check(ch.chain)
                    if why and not self.alarm:
                        self.alarm = f"{name} {why}"
                ch.sign, ch.t_cross, ch.peak = s, t, abs(hp)
            elif ch.t_cross is not None and t - ch.t_cross > 0.5 / self.f_min:  # slower than the band
                ch.chain = []
            if ch.chain and (best is None or len(ch.chain) > len(best)):
                best = ch.chain
        self.freq_hz = 0.5 / (sum(h for h, _ in best) / len(best)) if best else None
        self.amp_deg = best[-1][1] if best else 0.0
        if self.alarm:
            self.alarms += 1
        return self.alarm

    def _check(self, chain) -> str:
        if not chain:
            return ""
        f = 0.5 / (sum(h for h, _ in chain) / len(chain))
        if len(chain) >= self.n_half:
            p0, p1 = chain[-self.n_half][1], chain[-1][1]
            if p1 >= self.amp and p1 >= self.growth * p0:
                return f"osc {f:.1f}Hz {p0:.0f}->{p1:.0f}deg"
        if len(chain) >= self.sustain_n and min(p for _, p in chain[-self.sustain_n:]) >= self.sustain:
            return f"osc {f:.1f}Hz {chain[-1][1]:.0f}deg"
        return ""
