"""x5 drift study (2026-11-27): unit checks of the RangeShield / SafetyGovernor switches fence_inward and nearest_last.

cd ecps295 && PYTHONPATH=../src:. python scripts/shield_drift_test.py
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ecps_struct import RangeShield  # noqa: E402
from flydrones.motor.command import FlightCommand  # noqa: E402
from flydrones.safety import SafetyGovernor, Telemetry  # noqa: E402


class Drone:
    v_max = 0.5

    def __init__(self, d):
        self.d = list(d)

    def ranges(self, beams, fov, rate, noise, **kw):
        return self.d


def shield(beams, d, fwd=0.0, lat=0.0, **cfg):
    sh = RangeShield({"beams": list(beams), **cfg})
    return sh.filter(FlightCommand(forward=fwd, lateral=lat), Drone(d), 0.0)


def reference(beams, d, fwd, lat, d_safe=0.25, alpha=1.0):
    """The projection as it was before the x5 switches (3 cyclic passes, per-axis clamp, 0.04 dead band)."""
    vx, vy = fwd * 0.5, lat * 0.5
    for _ in range(3):
        for b, di in zip(beams, d):
            ux, uy = math.cos(math.radians(b)), math.sin(math.radians(b))
            lim, s = alpha * (di - d_safe), vx * ux + vy * uy
            if s > lim + 1e-9:
                vx, vy = vx - (s - lim) * ux, vy - (s - lim) * uy
    f, l = max(-1.0, min(1.0, vx / 0.5)), max(-1.0, min(1.0, vy / 0.5))
    return (f, l) if abs(f - fwd) > 0.04 or abs(l - lat) > 0.04 else (fwd, lat)


def main() -> None:
    res = []

    def check(name, ok):
        res.append(ok)
        print(("PASS " if ok else "FAIL ") + name)

    # contradictory: rear 0.05 m (limit -0.20), front 0.15 m (limit -0.10), rear listed first -> the cyclic passes end on
    # the front constraint and push toward the nearer rear obstacle; nearest_last must push forward (away from it)
    old = shield((180.0, 0.0), (0.05, 0.15))
    new = shield((180.0, 0.0), (0.05, 0.15), nearest_last=True)
    check(f"contradictory, keys absent: old order-dependent result backs toward the nearer rear ({old.forward:+.2f})", old.forward < 0)
    check(f"contradictory, nearest_last: pushes away from the nearer rear obstacle ({new.forward:+.2f})", new.forward > 0)
    new2 = shield((0.0, 180.0), (0.15, 0.05), nearest_last=True)
    check(f"contradictory, nearest_last, other order: same direction ({new2.forward:+.2f})", new2.forward > 0)
    new3 = shield((180.0, 0.0), (0.15, 0.05), nearest_last=True)
    check(f"contradictory, nearer front: pushes backward ({new3.forward:+.2f})", new3.forward < 0)
    # rear obstacle closer than d_safe, zero request -> forward push alpha (d_safe - d) / v_max
    for cfg in ({}, {"nearest_last": True, "fence_inward": True}):
        c = shield((0.0, 90.0, 180.0, -90.0), (2.0, 2.0, 0.10, 2.0), **cfg)
        check(f"rear 0.10 m, zero request {cfg or 'keys absent'}: forward push {c.forward:+.2f}", abs(c.forward - 0.30) < 1e-9)
    # keys absent (and explicitly off) = the old projection, random cases
    rng = random.Random(7)
    same = True
    for _ in range(300):
        n = rng.randint(1, 8)
        beams = [rng.uniform(-180, 180) for _ in range(n)]
        d = [rng.uniform(0.0, 1.0) for _ in range(n)]
        fwd, lat = rng.uniform(-1, 1), rng.uniform(-1, 1)
        a, b = shield(beams, d, fwd, lat), shield(beams, d, fwd, lat, nearest_last=False, fence_inward=False)
        same &= (a.forward, a.lateral) == reference(beams, d, fwd, lat) == (b.forward, b.lateral)
    check("keys absent / off = old projection on 300 random cases (bit-identical)", same)

    # SafetyGovernor geofence: 2.5 m north of the origin (fence 2.0), heading south (inward) or north (outward)
    def gov(yaw, inward_on):
        g = SafetyGovernor({"safety": {"geofence_radius_m": 2.0, "max_forward": 0.5, "slew_per_s": 100.0}})
        g.fence_inward = inward_on
        return g.filter(FlightCommand(forward=0.5), Telemetry(t=0.0, alt_m=0.8, yaw_deg=yaw, x_m=2.5, y_m=0.0), 0.05).forward

    check(f"governor, fence_inward off, facing inward: forward zeroed ({gov(180.0, False):+.2f})", gov(180.0, False) == 0.0)
    check(f"governor, fence_inward on, facing inward: forward passes ({gov(180.0, True):+.2f})", gov(180.0, True) == 0.5)
    check(f"governor, fence_inward on, facing outward: forward zeroed ({gov(0.0, True):+.2f})", gov(0.0, True) == 0.0)
    check(f"governor, fence_inward on, facing along the fence (90 deg): zeroed ({gov(90.0, True):+.2f})", gov(90.0, True) == 0.0)
    print(f"{sum(res)}/{len(res)} pass")
    sys.exit(0 if all(res) else 1)


if __name__ == "__main__":
    main()
