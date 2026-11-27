"""x5 drift study (2026-11-27): per-tick trace of the s7_w2map shield and the SafetyGovernor around the first contact of one
fast-twin episode (set-up of scripts/x5_drift_eval.py). Wraps RangeShield.filter / _map_update and SafetyGovernor.filter
from outside, so the flight code is unchanged.

cd ecps295 && PYTHONPATH=../src:. nice -n 19 python scripts/x5_drift_trace.py --k 0 --drift 0.06 [--before 4 --after 0.5]
  --shield '{...}'   deep-merged into ecps_pilot.struct.shield (trace a fixed configuration)
Columns: t, raw = decoder (fwd, lat), in = into the shield, sh = shield output, gov = final command (after the governor),
r/fence = estimated radius vs geofence, clr / brg = true clearance and true bearing of the nearest obstacle (body frame,
0 = ahead, 180 = behind), then every constraint the shield input violates: bearing:d_i:limit (limit = alpha (d_i - d_safe)).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

E = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(E))
os.environ.setdefault("TWIN_V3", "half")

import ecps_struct  # noqa: E402
from flydrones import safety as fsafety  # noqa: E402
from rl import episode as ep  # noqa: E402
from rl.batch import world_path  # noqa: E402
from rl.twin import World  # noqa: E402

sys.path.insert(0, str(E / "scripts"))
from x5_drift_eval import jobs  # noqa: E402

LOG: list = []
REC: dict = {}


def install() -> None:
    om, of, og = ecps_struct.RangeShield._map_update, ecps_struct.RangeShield.filter, fsafety.SafetyGovernor.filter

    def map_update(self, drone, tel, t):
        mc = om(self, drone, tel, t)
        REC["cons"] = mc
        return mc

    def filt(self, cmd, drone, t, tel=None):
        REC.update(t=t, inp=(cmd.forward, cmd.lateral), cons=[], tel=(tel.x_m, tel.y_m, tel.yaw_deg) if tel else None,
                   vm=float(getattr(drone, "v_max", 0.5)), ds=self.d_safe, al=self.alpha)
        out = of(self, cmd, drone, t, tel)
        REC["sh"] = (out.forward, out.lateral)
        return out

    def gov(self, cmd, tel, dt, brain_age_s=0.0):
        out = og(self, cmd, tel, dt, brain_age_s=brain_age_s)
        if "sh" in REC:
            REC.update(gov=(out.forward, out.lateral), fence=self.fence, note=out.note)
            LOG.append(dict(REC))
        REC.clear()
        return out

    ecps_struct.RangeShield._map_update, ecps_struct.RangeShield.filter, fsafety.SafetyGovernor.filter = map_update, filt, gov


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--k", type=int, nargs="+", default=[0])
    ap.add_argument("--drift", type=float, default=0.06)
    ap.add_argument("--shield", default="")
    ap.add_argument("--seconds", type=float, default=90.0)
    ap.add_argument("--before", type=float, default=4.0)
    ap.add_argument("--after", type=float, default=0.5)
    ap.add_argument("--contact", type=int, default=1, help="trace around the n-th contact")
    a = ap.parse_args()
    install()
    raw_log: list = []
    o_tick = ep.SimClockPilot.tick

    def tick(self, t, dt):
        info = o_tick(self, t, dt)
        raw_log.append((info.raw.forward, info.raw.lateral))
        return info

    ep.SimClockPilot.tick = tick
    for k in a.k:
        LOG.clear()
        raw_log.clear()
        one(a, k, raw_log)


def one(a, k: int, raw_log: list) -> None:
    j = jobs("trace", a.drift, 0.03, json.loads(a.shield) if a.shield else {}, k, 1, a.seconds)[0]
    world = World.from_layout(world_path(j["world"]))
    r = ep.run_episode(j["variant"], world, seed=j["seed"], seconds=j["seconds"], overrides=j["overrides"], dyn_over=j["dyn_over"],
                       arm="intact", keep_rows=True)
    rows = r.pop("rows")
    print(k, json.dumps({q: r[q] for q in ("contact_episodes", "near_miss_episodes", "min_clearance_m", "coverage", "path_m",
                                         "shield_clamp_ticks", "contact_where")}))
    assert len(LOG) == len(rows) == len(raw_log), (len(LOG), len(rows), len(raw_log))
    cl = [q[3] for q in rows]
    hits = [i for i in range(1, len(cl)) if cl[i - 1] >= 0 > cl[i]]

    def neg(L, front):  # a constraint with a negative limit (d_i < d_safe) ahead (|b| < 60) or behind (|b| > 120)
        return any(di < L["ds"] and (abs(math.degrees(math.atan2(uy, ux))) < 60 if front else abs(math.degrees(math.atan2(uy, ux))) > 120)
                   for (ux, uy), di in L["cons"])

    both = sum(neg(L, True) and neg(L, False) for L in LOG)
    print(f"ticks {len(LOG)}  front+rear both below d_safe: {both}  geofence zeroed a positive shield forward: "
          f"{sum(L['sh'][0] > 0.04 and L['gov'][0] == 0.0 and 'geofence' in L['note'] for L in LOG)}")
    for i0 in hits:  # per contact: the 2 s before it
        W = LOG[max(0, i0 - 40) : i0 + 1]
        x, y, _ = LOG[i0]["tel"]
        print(f"contact t {LOG[i0]['t']:6.2f} r_est {math.hypot(x, y):.2f} true r {math.hypot(rows[i0][0], rows[i0][1]):.2f} "
              f"geofence-zeroed push {sum(L['sh'][0] > 0.04 and L['gov'][0] == 0.0 for L in W)}/{len(W)} "
              f"shield fwd mean {sum(L['sh'][0] for L in W) / len(W):+.2f} final fwd mean {sum(L['gov'][0] for L in W) / len(W):+.2f} "
              f"front+rear<d_safe {sum(neg(L, True) and neg(L, False) for L in W)}")
    if a.contact == 0:
        return
    if len(hits) < a.contact:
        print("no contact", len(hits))
        return
    i0 = hits[a.contact - 1]
    lo, hi = max(0, i0 - int(a.before * 20)), min(len(rows), i0 + int(a.after * 20))
    for i in range(lo, hi):
        L, (n, e, alt, c, _, _) = LOG[i], rows[i]
        d, brg = ep._nearest_bearing(world, n, e, alt)
        x, y, yaw = L["tel"]
        rel = (math.degrees(brg) - yaw + 180) % 360 - 180
        vx, vy = L["inp"][0] * L["vm"], L["inp"][1] * L["vm"]
        bind = []
        for (ux, uy), di in sorted(L["cons"], key=lambda q: q[1]):
            lim = L["al"] * (di - L["ds"])
            if vx * ux + vy * uy > lim + 1e-9:
                bind.append(f"{math.degrees(math.atan2(uy, ux)):4.0f}:{di:.2f}:{lim:+.2f}")
        print(f"{L['t']:6.2f} raw {raw_log[i][0]:+.2f},{raw_log[i][1]:+.2f} in {L['inp'][0]:+.2f},{L['inp'][1]:+.2f} "
              f"sh {L['sh'][0]:+.2f},{L['sh'][1]:+.2f} gov {L['gov'][0]:+.2f},{L['gov'][1]:+.2f} r/f {math.hypot(x, y):.2f}/{L['fence']:.1f} "
              f"clr {c:+.3f} brg {rel:4.0f} n{len(bind):2d} " + " ".join(bind[:6]) + (f"  [{L['note']}]" if L["note"] else ""))


if __name__ == "__main__":
    main()
