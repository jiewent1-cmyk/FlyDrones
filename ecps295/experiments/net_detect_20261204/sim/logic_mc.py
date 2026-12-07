#!/usr/bin/env python
"""Monte Carlo of the net layer's logic: geometry in place of the camera, thousands of random situations.

The Gazebo flights test a handful of geometries with the real images. This asks the other question: is there a
take-off point, heading, saccade or position drift in which stopping and turning back goes wrong? No images and no
brain: the drone is a point with the speed and yaw lags of the twin, a stand-in for the brain cruises, wanders and
makes saccades, and the "detector" reports a net when a net wall is nearer than detect_m within the camera's view,
with a miss rate per frame. The layers are the real ones: the fence turn (EcpsPilot._fence_turn), the net layer
(ecps_net.NetGuard behind a real NetWatch) and the SafetyGovernor.

    PYTHONPATH=src:ecps295 python ecps295/experiments/net_detect_20261204/sim/logic_mc.py [episodes per arm, default 600]

One episode: a 6.1 m cage, take-off point anywhere at least 0.6 m from the nets, random heading, 90 s or until the prop
tips touch a net. The EKF position drifts away from the truth at up to 1 cm/s (the fence works on the EKF).
"""
import math
import random
import sys
import types
from multiprocessing import Pool

from ecps_net import NetGuard, NetObs, NetWatch
from ecps_pilot import EcpsPilot
from envs import ECPS295_DYN, ECPS295_SAFETY_20FT

from flydrones.motor.command import FlightCommand
from flydrones.safety import SafetyGovernor, Telemetry

HALF, PROP, CAM = 3.05, 0.13, 0.09  # cage half side, prop tip radius, camera ahead of the body centre (m)
DT, HZ_NET = 0.05, 10.0
V_MAX, YAW_MAX = ECPS295_DYN["v_max"], math.radians(60.0)  # s7_w2map: yaw 60 deg/s
RAYS = [math.radians(a) for a in range(-45, 46, 5)]  # where in the frame a lattice can be counted


def walls(tn: float, te: float):
    """net walls in the pilot's frame (origin = take-off point): (axis, coordinate)"""
    return (("n", HALF - tn), ("n", -HALF - tn), ("e", HALF - te), ("e", -HALF - te))


def gap(n: float, e: float, w) -> float:
    return min(abs((n if ax == "n" else e) - c) for ax, c in w)


def ray(n: float, e: float, ang: float, w) -> tuple[float, float]:
    """(range to the nearest net wall along the bearing, cosine of the incidence angle)"""
    dn, de = math.cos(ang), math.sin(ang)
    best, cosi = math.inf, 0.0
    for ax, c in w:
        d, p = (dn, n) if ax == "n" else (de, e)
        if abs(d) > 1e-6 and (c - p) / d > 0 and (c - p) / d < best:
            best, cosi = (c - p) / d, abs(d)
    return best, cosi


def episode(args) -> dict:
    seed, act, detect_m, p_hit, seconds, wcfg = args
    rng = random.Random(seed)
    tn, te = rng.uniform(-HALF + 0.6, HALF - 0.6), rng.uniform(-HALF + 0.6, HALF - 0.6)
    w = walls(tn, te)
    n = e = 0.0
    yaw = rng.uniform(-math.pi, math.pi)
    v = yr = 0.0
    drift_v, drift_a = rng.uniform(0.0, 0.01), rng.uniform(-math.pi, math.pi)
    p = EcpsPilot.__new__(EcpsPilot)  # only what the fence turn uses
    p.safety = types.SimpleNamespace(fence=ECPS295_SAFETY_20FT["geofence_radius_m"])
    p.fence_margin, p._turning_back, p.fence_turn_ticks, p.watchdog_events = 0.35, False, 0, []
    gov = SafetyGovernor({"safety": {**ECPS295_SAFETY_20FT, "max_flight_s": 1e9, "max_forward": 0.5, "max_yaw": 1.0}})
    guard = NetGuard({"enabled": True, "act": act})
    watch = NetWatch(wcfg)
    state = {"near": False, "obs": None, "now": 0.0}
    guard.source = types.SimpleNamespace(latest=lambda: (state["near"], state["obs"], state["now"]), watch=watch)
    events: list = []
    wander, sacc_until, sacc_dir, next_sacc = 0.0, -1.0, 1.0, rng.expovariate(1 / 12.0)
    t, k, near_s, turn_s, min_gap = 0.0, 0, 0.0, 0.0, gap(0.0, 0.0, w)
    start_gap = min_gap
    while t < seconds:
        if k % round(1 / (DT * HZ_NET)) == 0:  # detector frame: a net wall within detect_m somewhere in the view
            cn, ce = n + CAM * math.cos(yaw), e + CAM * math.sin(yaw)
            seen = [(r, a) for a in RAYS for r, ci in [ray(cn, ce, yaw + a, w)] if r <= detect_m and ci >= 0.5]
            hit = bool(seen) and rng.random() < p_hit
            r_min, a_min = min(seen) if seen else (None, 0.0)
            o = NetObs(stamp=t, cells=10.0 if hit else 0.0, dist_m=r_min if hit else None, side=math.copysign(0.5, a_min) if a_min else 0.0, hit=hit)
            state.update(near=watch.update(o), obs=o)
        state["now"] = t
        # brain stand-in: cruise, wander, now and then a saccade (1.5 s, backing off for the first 0.6 s)
        wander = 0.97 * wander + 0.03 * rng.gauss(0.0, 0.8)
        if t >= next_sacc:
            sacc_until, sacc_dir = t + 1.5, (1.0 if rng.random() < 0.8 else -1.0)
            next_sacc = t + 1.5 + rng.expovariate(1 / 12.0)
        if t < sacc_until:
            cmd = FlightCommand(yaw=sacc_dir, forward=-0.3 if t > sacc_until - 0.9 - 0.6 and t < sacc_until - 0.9 else 0.0, escape=True, note="saccade")
        else:
            cmd = FlightCommand(yaw=max(-0.3, min(0.3, wander)), forward=0.5)
        dn_, de_ = drift_v * t * math.cos(drift_a), drift_v * t * math.sin(drift_a)
        tel = Telemetry(t=t, alt_m=0.9, x_m=n + dn_, y_m=e + de_, yaw_deg=math.degrees(yaw) % 360, battery_pct=90.0, flying=True)
        cmd = p._fence_turn(cmd, tel, t)
        cmd = guard.filter(cmd, tel, t, lambda tt, what: events.append(what), now=t)
        turn_s += DT * (cmd.note == "net turn-back")
        cmd = gov.filter(cmd, tel, DT)
        v += (cmd.forward * V_MAX - v) * (1 - math.exp(-DT / ECPS295_DYN["tau_xy"]))
        yr += (cmd.yaw * YAW_MAX - yr) * (1 - math.exp(-DT / ECPS295_DYN["tau_yaw"]))
        yaw += yr * DT
        n, e = n + v * math.cos(yaw) * DT, e + v * math.sin(yaw) * DT
        g = gap(n, e, w)
        min_gap = min(min_gap, g)
        near_s += DT * (g < 0.8)
        t += DT
        k += 1
        if g < PROP:
            break
    return {"contact": g < PROP, "t": t, "start_gap": start_gap, "min_gap": min_gap, "near_s": near_s, "turn_s": turn_s,
            "reports": guard.reports, "fence_s": p.fence_turn_ticks * DT, "path": 0.0}


def run(name: str, n_ep: int, act: bool, detect_m: float, p_hit: float, seconds: float = 90.0, pool=None, wcfg: dict | None = None) -> None:
    res = (pool.map if pool else map)(episode, [(1000 + i, act, detect_m, p_hit, seconds, wcfg) for i in range(n_ep)])
    res = list(res)
    hours = sum(r["t"] for r in res) / 3600.0
    row = [name, f"{len(res)}", f"{hours:.1f}"]
    for lo, hi in ((0.0, 1.5), (1.5, 2.2), (2.2, 9.0)):  # take-off point to the nearest net: inside the fence turn, at its edge, outside
        sub = [r for r in res if lo <= r["start_gap"] < hi]
        row.append(f"{sum(r['contact'] for r in sub)} of {len(sub)}" if sub else "-")
    row += [f"{sum(r['contact'] for r in res) / hours:.1f}", f"{sum(r['near_s'] for r in res) / sum(r['t'] for r in res) * 100:.1f} %",
            f"{sum(r['turn_s'] for r in res) / sum(r['t'] for r in res) * 100:.1f} %", f"{min(r['min_gap'] for r in res):.2f}"]
    print("| " + " | ".join(row) + " |", flush=True)


if __name__ == "__main__":
    args = [x for x in sys.argv[1:] if x != "rules"]
    N = int(args[0]) if args else 600
    if "rules" in sys.argv[1:]:  # how many hits to ask for, and how long to hold the report: the hard cases
        print("| arm | episodes | flight hours | contacts: take-off under 1.5 m from a net | 1.5 to 2.2 m | over 2.2 m | contacts per flight hour "
              "| time within 0.8 m of a net | time in the net turn | least distance to a net, m |\n|---|---|---|---|---|---|---|---|---|---|")
        rules = (("2 hits in 3 frames (0.2 s), held 0.6 s (the first rule)", {"confirm_s": 0.2, "clear_s": 0.6}),
                 ("2 in 3 frames, held 1.0 s", {"confirm_s": 0.2, "clear_s": 1.0}), ("2 in 6 frames (0.5 s), held 0.6 s", {"confirm_s": 0.5, "clear_s": 0.6}),
                 ("2 in 6 frames, held 1.0 s (the default)", {"confirm_s": 0.5, "clear_s": 1.0}), ("2 in 6 frames, held 1.5 s", {"confirm_s": 0.5, "clear_s": 1.5}))
        with Pool() as pool:
            for name, wc in rules:
                run("seen from 0.75 m in 40 % of the frames: " + name, N, True, 0.75, 0.4, pool=pool, wcfg=wc)
            for name, wc in (rules[0], rules[3]):
                run("from 0.35 m, 70 %: " + name, N, True, 0.35, 0.7, pool=pool, wcfg=wc)
                run("from 0.45 m, 70 %: " + name, N, True, 0.45, 0.7, pool=pool, wcfg=wc)
                run("from 0.75 m, 70 %: " + name, N, True, 0.75, 0.7, pool=pool, wcfg=wc)
        sys.exit()
    print("| arm | episodes | flight hours | contacts: take-off under 1.5 m from a net | 1.5 to 2.2 m | over 2.2 m | contacts per flight hour "
          "| time within 0.8 m of a net | time in the net turn | least distance to a net, m |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    with Pool() as pool:
        run("net layer off", N, False, 0.75, 0.7, pool=pool)
        run("on, net seen from 0.75 m, 70 % of the frames", N, True, 0.75, 0.7, pool=pool)
        run("on, from 0.75 m, 40 % of the frames", N, True, 0.75, 0.4, pool=pool)
        run("on, from 0.60 m, 70 %", N, True, 0.60, 0.7, pool=pool)
        run("on, from 0.45 m, 70 %", N, True, 0.45, 0.7, pool=pool)
        run("on, from 0.35 m, 70 %", N, True, 0.35, 0.7, pool=pool)
