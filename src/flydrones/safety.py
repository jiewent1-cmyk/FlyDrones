"""Safety governor: the last word before any command reaches a motor.

The brain is a research model. It can be silent, saturate or do something
unexpected, so every command passes through hard limits that do not depend on
the brain at all.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

from .motor.command import AXES, FlightCommand


@dataclass
class Telemetry:
    t: float = field(default_factory=time.monotonic)
    alt_m: float | None = None
    vz_mps: float | None = None
    yaw_deg: float | None = None
    yaw_rate_dps: float = 0.0
    x_m: float | None = None
    y_m: float | None = None
    battery_pct: float | None = None
    flying: bool = False


class SafetyGovernor:
    def __init__(self, cfg: dict):
        s = cfg.get("safety", {})
        self.max = {"throttle": s.get("max_throttle", 0.6), "yaw": s.get("max_yaw", 0.6),
                    "forward": s.get("max_forward", 0.4), "lateral": s.get("max_lateral", 0.4)}
        self.slew = float(s.get("slew_per_s", 2.5))
        self.min_alt = float(s.get("min_alt_m", 0.3))
        self.max_alt = float(s.get("max_alt_m", 2.0))
        self.fence = float(s.get("geofence_radius_m", 3.0))
        self.brain_timeout = float(s.get("brain_timeout_s", 0.5))
        self.min_batt = float(s.get("min_battery_pct", 20))
        self.max_flight = float(s.get("max_flight_s", 180))
        self._prev = FlightCommand()
        self._start = None
        self.land_requested = False
        self.kill = False
        self.events: list[str] = []
        self.invalid_commands = 0
        self.invalid_limit = max(1, int(s.get("invalid_command_land_count", 5)))
        # Beyond the geofence forward is zeroed. With fence_inward (set by a caller, off by default) only while the
        # heading points outward: a drone that drifted out and faces back in may fly home (x5 drift study, 2026-11-27).
        self.fence_inward = False

    def hover(self, reason: str) -> FlightCommand:
        """An immediate stop also resets slew history for a controlled recovery."""
        self._prev = FlightCommand.hover(reason)
        return self._prev

    def _event(self, msg: str) -> None:
        if not self.events or self.events[-1] != msg:
            self.events.append(msg)

    def filter(self, cmd: FlightCommand, tel: Telemetry, dt: float, brain_age_s: float = 0.0, *, person_dirs=()) -> FlightCommand:
        now = tel.t
        if self._start is None:
            self._start = now
        notes = []
        if self.kill:
            return self.hover("KILL")
        if not all(math.isfinite(getattr(cmd, a)) for a in AXES) or not math.isfinite(dt) or dt <= 0:
            self.invalid_commands += 1
            self._event("non-finite command or invalid dt -> hover")
            if self.invalid_commands >= self.invalid_limit:
                self.land_requested = True
                self._event("repeated invalid commands -> land")
            return self.hover("invalid command -> hover")
        self.invalid_commands = 0
        if brain_age_s > self.brain_timeout:
            self._event("brain timeout")
            return self.hover("brain timeout -> hover")
        out = {a: max(-self.max[a], min(self.max[a], getattr(cmd, a))) for a in AXES}

        if tel.alt_m is not None:
            soft = self.max_alt - 0.3
            if soft < tel.alt_m < self.max_alt and out["throttle"] > 0:
                out["throttle"] *= (self.max_alt - tel.alt_m) / 0.3  # fade climbing out near the ceiling
            if tel.alt_m >= self.max_alt and out["throttle"] > 0:
                out["throttle"] = min(0.0, out["throttle"]) - 0.2
                notes.append("ceiling")
            if tel.flying and tel.alt_m <= self.min_alt and out["throttle"] < 0:
                out["throttle"] = 0.0
                notes.append("floor")
        if tel.x_m is not None and tel.y_m is not None:
            r = math.hypot(tel.x_m, tel.y_m)
            inward = (self.fence_inward and tel.yaw_deg is not None
                      and math.cos(math.radians(tel.yaw_deg) - math.atan2(tel.y_m, tel.x_m)) < 0.0)
            if r > self.fence and out["forward"] > 0 and not inward:
                out["forward"] = 0.0
                notes.append("geofence")
        if tel.battery_pct is not None and tel.battery_pct < self.min_batt:
            self.land_requested = True
            notes.append("battery low -> land")
        if now - self._start > self.max_flight:
            self.land_requested = True
            notes.append("max flight time -> land")

        # slew-rate limit, but always allow moving toward zero instantly
        max_step = self.slew * min(dt, 0.1)
        for a in AXES:
            prev = getattr(self._prev, a)
            v = out[a]
            if abs(v) > abs(prev) or v * prev < 0:  # copysign(1, 0.0) == +1 made negative -> 0 a "sign change" (slow)
                v = max(prev - max_step, min(prev + max_step, v))
            out[a] = max(-self.max[a], min(self.max[a], v)) if math.isfinite(v) else 0.0
        # Independent axis limits can turn a safe diagonal into motion toward a person.
        if any(out["forward"] * ux + out["lateral"] * uy > 1e-12 for ux, uy in person_dirs):
            out["forward"] = out["lateral"] = 0.0
            notes.append("person: horizontal stop")
        safe = FlightCommand(**out, escape=cmd.escape, note="; ".join([cmd.note] + notes).strip("; "))
        for n in notes:
            self._event(n)
        self._prev = safe
        return safe
