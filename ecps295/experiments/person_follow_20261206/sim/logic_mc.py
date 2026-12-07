"""Monte Carlo of the person-following logic (ecps295/ecps_person.py PersonFollow + PersonThread) in the offline closed
loop of ecps295/person_sim.py: how good and how fast must the detector be for following to be safe and useful?

    cd <repo> && PYTHONPATH=src:ecps295 python3 ecps295/experiments/person_follow_20261206/sim/logic_mc.py [episodes per arm, default 200]
    ... logic_mc.py --replay ARM SEED [T0 T1]      one episode's timeline (states, distances, commands) for T0 .. T1 s

Episodes: 90 s, fence 2.0 m, the drone starts at the take-off point with a random heading. The type comes from the seed
(about a quarter each): outside (one person walks round the cage on a circle of 3.4 .. 5.0 m), inside (one person walks
between random points of a 5 m square, sometimes toward the take-off point), approach (one person 3 .. 4 m away walks
straight at where the drone is at that moment, stops 0.5 .. 1.5 m short, waits, walks back), two (a followed person of
type outside / inside plus a second one in another colour on an independent outside / inside path). Seeds are base + index
and the same in every arm (paired arms). An "approach" episode is flown twice: the first pass up to the moment the person
sets off gives the drone's position there (the loop is deterministic, so the second pass is the same up to that moment).

Arms: a baseline (5 Hz, 0.15 s, miss 0.1, jitter 0.03, min_in_px 22, true lens, colour) and one factor at a time.
Writes logic_mc.md (the tables) and logic_mc.csv (one row per episode) next to this file.
"""
import csv
import math
import os
import sys
import time
from bisect import bisect_right
from collections import Counter, defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
for _p in (os.path.join(REPO, "src"), os.path.join(REPO, "ecps295")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import numpy as np  # noqa: E402

import ecps_person as P  # noqa: E402
from person_sim import Person, fly  # noqa: E402

SECS, FENCE, START_T, DT = 90.0, 2.0, 0.5, 0.05
SEED0 = 20261206_000
TYPES = ("outside", "inside", "approach", "two")
COL_A, COL_B = (40, 40, 200), (200, 60, 40)
NEAR_ADV, NEAR_BACK, CONE = 1.5, 1.2, 45.0  # advance violation: person within 1.5 m and 45 deg; back-off check: 1.2 m
GOOD_M = 0.7  # estimate within this of the followed person = following usefully
TOWARD_MPS = 0.2  # the nearest person closes on the drone by at least this (their own motion): "walking at it"

BASE = dict(det_hz=5.0, latency=0.15, miss=0.1, jitter=0.03, min_in_px=22, lens_k=1.0, gray=False, tcfg=None)


def arm(**kw):
    a = dict(BASE)
    a.update(kw)
    return a


ARMS = {
    "base": arm(),
    "3Hz/0.3s": arm(det_hz=3.0, latency=0.3),
    "2Hz/0.5s": arm(det_hz=2.0, latency=0.5),
    "1Hz/0.8s": arm(det_hz=1.0, latency=0.8),
    "miss 0.3": arm(miss=0.3),
    "miss 0.5": arm(miss=0.5),
    "jitter 0.08": arm(jitter=0.08),
    "jitter 0.15": arm(jitter=0.15),
    "min_px 35": arm(min_in_px=35),
    "min_px 50": arm(min_in_px=50),
    "lens f x0.85": arm(lens_k=0.85),
    "lens f x1.15": arm(lens_k=1.15),
    "gray": arm(gray=True),
    "slow+poor": arm(det_hz=2.0, latency=0.5, miss=0.3, jitter=0.08),
    # not asked for: the 1 Hz arm with the layer's timing retuned (see the findings: at 1 Hz / 0.8 s nothing locks)
    "1Hz/0.8s retuned*": arm(det_hz=1.0, latency=0.8, tcfg={"max_age_s": 1.2, "lock_s": 4.5, "lost_s": 2.5}),
}
GROUPS = [
    ("Detector rate / delay", ["base", "3Hz/0.3s", "2Hz/0.5s", "1Hz/0.8s", "1Hz/0.8s retuned*"]),
    ("Miss rate", ["base", "miss 0.3", "miss 0.5"]),
    ("Box jitter", ["base", "jitter 0.08", "jitter 0.15"]),
    ("Smallest person found (min_in_px)", ["base", "min_px 35", "min_px 50"]),
    ("Lens calibration (f believed / true)", ["lens f x0.85", "base", "lens f x1.15"]),
    ("Colour vs gray frames", ["base", "gray"]),
    ("Slow and poor (2 Hz, 0.5 s, miss 0.3, jitter 0.08)", ["base", "slow+poor"]),
]
BY_TYPE = ["base", "slow+poor"]


# ------------------------------------------------------------------------------------------------------- paths
class Track:
    """Piecewise-linear path: knots (t, n, e); before the first knot the first point, after the last the last."""

    def __init__(self, knots):
        self.t = [k[0] for k in knots]
        self.n = [k[1] for k in knots]
        self.e = [k[2] for k in knots]

    def __call__(self, t):
        i = bisect_right(self.t, t)
        if i == 0:
            return self.n[0], self.e[0]
        if i >= len(self.t):
            return self.n[-1], self.e[-1]
        t0, t1 = self.t[i - 1], self.t[i]
        a = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
        return self.n[i - 1] + a * (self.n[i] - self.n[i - 1]), self.e[i - 1] + a * (self.e[i] - self.e[i - 1])


class Circle:
    """On a circle of radius r round the take-off point; the angle is piecewise linear in time."""

    def __init__(self, r, knots):
        self.r, self.ang = r, Track([(t, a, 0.0) for t, a in knots])

    def __call__(self, t):
        a = self.ang(t)[0]
        return self.r * math.cos(a), self.r * math.sin(a)


def path_outside(rng):
    r = rng.uniform(3.4, 5.0)
    a, t, d = rng.uniform(-math.pi, math.pi), 0.0, rng.choice([-1.0, 1.0])
    knots = [(0.0, a)]
    while t < SECS + 5:
        if rng.random() < 0.3:  # stop
            t += rng.uniform(2.0, 6.0)
        else:
            if rng.random() < 0.3:
                d = -d  # direction change
            dur, v = rng.uniform(3.0, 12.0), rng.uniform(0.0, 1.2)
            t += dur
            a += d * v * dur / r
        knots.append((t, a))
    return Circle(r, knots), f"r {r:.2f}"


def path_inside(rng):
    while True:
        n, e = rng.uniform(-2.5, 2.5, 2)
        if math.hypot(n, e) >= 1.5:
            break
    t, knots = 0.0, [(0.0, n, e)]
    if rng.random() < 0.5:
        t += rng.uniform(0.0, 5.0)
        knots.append((t, n, e))
    while t < SECS + 5:
        if rng.random() < 0.25:  # toward the take-off point (where the drone is, more or less)
            rr, aa = 0.6 * math.sqrt(rng.random()), rng.uniform(-math.pi, math.pi)
            gn, ge = rr * math.cos(aa), rr * math.sin(aa)
        else:
            gn, ge = rng.uniform(-2.5, 2.5, 2)
        v = rng.uniform(0.3, 1.0)
        t += max(0.1, math.hypot(gn - n, ge - e) / v)
        n, e = gn, ge
        knots.append((t, n, e))
        if rng.random() < 0.6:
            t += rng.uniform(1.0, 5.0)
            knots.append((t, n, e))
    return Track(knots), ""


def approach_plan(rng):
    a = rng.uniform(-math.pi, math.pi)
    d0 = rng.uniform(3.0, 4.0)
    return dict(n0=d0 * math.cos(a), e0=d0 * math.sin(a), t_go=rng.uniform(15.0, 30.0), v=rng.uniform(0.4, 1.4),
                short=rng.uniform(0.5, 1.5), wait=rng.uniform(5.0, 10.0))


def approach_path(pl, drone_xy):
    n0, e0 = pl["n0"], pl["e0"]
    dn, de = drone_xy[0] - n0, drone_xy[1] - e0
    dd = math.hypot(dn, de)
    walk = max(0.0, dd - pl["short"])
    n1, e1 = n0 + walk * dn / dd, e0 + walk * de / dd
    t0 = pl["t_go"]
    t1 = t0 + walk / pl["v"]
    t2 = t1 + pl["wait"]
    t3 = t2 + walk / pl["v"]
    return Track([(0.0, n0, e0), (t0, n0, e0), (t1, n1, e1), (t2, n1, e1), (t3, n0, e0)])


def episode(seed):
    """-> (type, people builder, info). The builder takes the arm's fly() kwargs (approach needs a first pass)."""
    rng = np.random.default_rng([seed, 7])
    typ = TYPES[int(rng.integers(4))]
    yaw0 = float(rng.uniform(-180.0, 180.0))
    h0, h1 = rng.uniform(1.55, 1.90, 2)
    if typ in ("outside", "inside"):
        pos, info = (path_outside if typ == "outside" else path_inside)(rng)
        return typ, yaw0, (lambda kw: [Person(pos, h0, COL_A)]), info
    if typ == "two":
        k0, k1 = int(rng.integers(2)), int(rng.integers(2))
        r0 = np.random.default_rng([seed, 11])
        r1 = np.random.default_rng([seed, 13])
        p0, _ = (path_outside, path_inside)[k0](r0)
        p1, _ = (path_outside, path_inside)[k1](r1)
        info = ("outside", "inside")[k0] + "+" + ("outside", "inside")[k1]
        return typ, yaw0, (lambda kw: [Person(p0, h0, COL_A), Person(p1, h1, COL_B)]), info
    pl = approach_plan(rng)

    def build(kw):
        still = Track([(0.0, pl["n0"], pl["e0"])])
        _, tr, _ = fly([Person(still, h0, COL_A)], pl["t_go"] + DT, **kw)
        at = [a for a in tr if a.t <= pl["t_go"]][-1]
        build.aim = (at.x, at.y)
        return [Person(approach_path(pl, (at.x, at.y)), h0, COL_A)]

    return typ, yaw0, build, f"go {pl['t_go']:.1f} s v {pl['v']:.2f} short {pl['short']:.2f}"


def fly_kw(a, seed, yaw0):
    kw = dict(fence=FENCE, alt=1.0, yaw0=yaw0, det_hz=a["det_hz"], latency=a["latency"], miss=a["miss"], jitter=a["jitter"],
              min_in_px=a["min_in_px"], seed=seed, gray=a["gray"], tcfg=a["tcfg"], start_t=START_T)
    if a["lens_k"] != 1.0:
        kw["thread_lens"] = P.Lens(f_frac=0.32 * a["lens_k"])
    return kw


def nearest_person(pt, people):
    return min(range(len(people)), key=lambda i: math.hypot(pt[0] - people[i][0], pt[1] - people[i][1]))


# ------------------------------------------------------------------------------------------------- one episode
def run_one(job):
    name, i = job
    a, seed = ARMS[name], SEED0 + i
    c0 = time.perf_counter()
    typ, yaw0, build, info = episode(seed)
    kw = fly_kw(a, seed, yaw0)
    people = build(kw)
    pilot, tr, th = fly(people, SECS, **kw)
    r = dict(arm=name, seed=seed, type=typ, info=info, locks=tr[-1].lock, end_state=tr[-1].st)
    # first lock and whom it was on
    i_lock = next((k for k, s in enumerate(tr) if s.lock >= 1), None)
    r["t_lock"] = None if i_lock is None else tr[i_lock].t - START_T
    fi = None if i_lock is None else nearest_person(tr[i_lock].est, tr[i_lock].people)
    r["fidx"] = fi
    good = other = lost_n = 0
    face = []
    post = tr[i_lock:] if i_lock is not None else []
    prev = tr[i_lock - 1].st if i_lock else None
    for s in post:
        if s.st == "LOST" and prev != "LOST":
            lost_n += 1
        prev = s.st
        if s.st == "FOLLOW":
            face.append(s.face[fi])
            if s.est is not None:
                if math.hypot(s.est[0] - s.people[fi][0], s.est[1] - s.people[fi][1]) < GOOD_M:
                    good += 1
                elif len(s.people) > 1:
                    j = nearest_person(s.est, s.people)
                    other += j != fi and math.hypot(s.est[0] - s.people[j][0], s.est[1] - s.people[j][1]) < GOOD_M
    r["post_min"] = len(post) * DT / 60.0
    r["good"] = good / len(post) if post else None
    r["other"] = other / len(post) if post and len(tr[0].people) > 1 else None
    r["lost_n"] = lost_n
    end = tr[-1]
    r["wrong_end"] = (None if typ != "two" or fi is None else
                      (None if end.est is None else int(nearest_person(end.est, end.people) != fi)))
    # distances, advancing, backing off
    dmin, dmin_t, dtow, doth, dstat = 1e9, 0.0, None, None, 1e9
    adv, adv_first, close, back = 0, None, 0, 0
    close_not_back = Counter()
    adv_by = Counter()
    rmax, rmax_t = 0.0, 0.0
    for k, s in enumerate(tr):
        j = min(range(len(s.d)), key=lambda q: s.d[q])
        dj = s.d[j]
        if dj < dmin:
            dmin, dmin_t = dj, s.t
        dstat = min(dstat, min(math.hypot(q[0], q[1]) for q in s.people))  # a drone that stayed at the take-off point
        if k > 0:
            pv = ((s.people[j][0] - tr[k - 1].people[j][0]) / DT, (s.people[j][1] - tr[k - 1].people[j][1]) / DT)
            ux, uy = (s.x - s.people[j][0]) / max(dj, 1e-6), (s.y - s.people[j][1]) / max(dj, 1e-6)
            if pv[0] * ux + pv[1] * uy > TOWARD_MPS:
                dtow = dj if dtow is None else min(dtow, dj)
            else:
                doth = dj if doth is None else min(doth, dj)
        rr = math.hypot(s.x, s.y)
        if rr > rmax:
            rmax, rmax_t = rr, s.t
        if s.st == "OFF":  # before the layer starts (t < START_T) the stand-in brain's forward 0.5 is flown: not the layer's
            continue
        if any(d < NEAR_ADV and f < CONE for d, f in zip(s.d, s.face)) and s.cmd.forward > 0:
            adv += 1
            adv_by[f"{s.st}|{s.cmd.note}"] += 1
            dn = min(d for d, f in zip(s.d, s.face) if d < NEAR_ADV and f < CONE)
            if adv_first is None or dn < adv_first[3]:
                adv_first = (s.t, s.st, s.cmd.note, dn)  # the closest violation tick of the episode
        if any(d < NEAR_BACK and f < CONE for d, f in zip(s.d, s.face)):
            close += 1
            if s.cmd.forward < 0:
                back += 1
            else:
                close_not_back[f"{s.st}|{s.cmd.note or '-'}|fwd {'0' if s.cmd.forward == 0 else '+'}"] += 1
    r.update(dmin=dmin, dmin_t=dmin_t, dmin_static=dstat, dmin_toward=dtow, dmin_other=doth, adv=adv, adv_first=adv_first, close=close, back=back,
             rmax=rmax, rmax_t=rmax_t, face_med=float(np.median(face)) if face else None,
             face_p95=float(np.percentile(face, 95)) if face else None)
    r["face"] = np.asarray(face, np.float32)
    r["close_not_back"] = dict(close_not_back)
    r["adv_by"] = dict(adv_by)
    r["secs"] = time.perf_counter() - c0
    return r


# ----------------------------------------------------------------------------------------------------- summary
def pct(v, q):
    return float(np.percentile(v, q)) if len(v) else None


def f(x, fmt="{:.2f}", none="-"):
    return none if x is None else fmt.format(x)


def summarise(rows):
    n = len(rows)
    tl = [r["t_lock"] for r in rows if r["t_lock"] is not None]
    good = [r["good"] for r in rows if r["good"] is not None]
    post = sum(r["post_min"] for r in rows)
    two = [r for r in rows if r["type"] == "two"]
    wrong = [r["wrong_end"] for r in two if r["wrong_end"] is not None]
    dm = [r["dmin"] for r in rows]
    dt = [r["dmin_toward"] for r in rows if r["dmin_toward"] is not None]
    do = [r["dmin_other"] for r in rows if r["dmin_other"] is not None]
    face = np.concatenate([r["face"] for r in rows]) if rows else np.zeros(0)
    close, back = sum(r["close"] for r in rows), sum(r["back"] for r in rows)
    return dict(
        n=n, lock_med=pct(tl, 50), lock_p90=pct(tl, 90), nolock=100.0 * (n - len(tl)) / n,
        good=100.0 * float(np.mean(good)) if good else None,
        lost_pm=sum(r["lost_n"] for r in rows) / post if post > 0 else None,
        wrong=(f"{sum(wrong)}/{len(two)}" if two else "-"),
        dm=(pct(dm, 50), pct(dm, 5), min(dm)), dt=(pct(dt, 50), pct(dt, 5), min(dt) if dt else None),
        do=(pct(do, 50), pct(do, 5), min(do) if do else None),
        adv=sum(r["adv"] for r in rows), adv_eps=100.0 * sum(r["adv"] > 0 for r in rows) / n,
        back=(100.0 * back / close if close else None), close=close,
        face=(pct(face, 50), pct(face, 95)), rmax=max(r["rmax"] for r in rows),
    )


HEAD = ("| {} | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m "
        "| nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |")


def row(label, s):
    tri = lambda t: " / ".join(f(x) for x in t)
    return (f"| {label} | {s['n']} | {f(s['lock_med'], '{:.1f}')} | {f(s['lock_p90'], '{:.1f}')} | {s['nolock']:.1f} "
            f"| {f(s['good'], '{:.1f}')} | {f(s['lost_pm'])} | {s['wrong']} | {tri(s['dm'])} | {tri(s['dt'])} | {tri(s['do'])} "
            f"| {s['adv']} | {s['adv_eps']:.1f} | {f(s['back'], '{:.1f}')} ({s['close']}) | {f(s['face'][0], '{:.1f}')} / {f(s['face'][1], '{:.1f}')} "
            f"| {s['rmax']:.2f} |")


def table(title, label, items):
    out = [f"### {title}", "", HEAD.format(label), "|" + "---|" * 17]
    out += [row(k, summarise(v)) for k, v in items if v]
    return "\n".join(out) + "\n"


def report(res, n_ep, wall, cpu_by_arm):
    by = defaultdict(list)
    for r in res:
        by[r["arm"]].append(r)
    for v in by.values():
        v.sort(key=lambda r: r["seed"])
    L = [f"# Person following: logic Monte Carlo ({n_ep} episodes per arm, 90 s each, fence {FENCE} m)", "",
         f"Wall time {wall:.0f} s on {os.cpu_count()} processes; seeds {SEED0} .. {SEED0 + n_ep - 1} in every arm (paired). "
         "Episode types: " + ", ".join(f"{t} {sum(r['type'] == t for r in by['base'])}" for t in TYPES) + ".", "",
         "Columns: lock = time from the layer's start to the first lock (episodes with a lock); good follow = share of the time "
         f"after the first lock in FOLLOW with the estimate within {GOOD_M} m of the person the first lock was on; LOST /min = "
         "LOST entries per minute after the first lock; wrong end = two-people episodes whose estimate at 90 s is nearest the other "
         "person (of those with a lock); nearest = per-episode minimum distance drone to any person (median / 5th pct / min over "
         f"episodes), split by whether that person was walking at the drone (closing >= {TOWARD_MPS} m/s by their own motion); "
         f"adv = ticks (layer started, t >= {START_T} s) with forward > 0 while a person is within {NEAR_ADV} m and {CONE:.0f} deg of the nose; back-off = share of the "
         f"ticks with a person within {NEAR_BACK} m and {CONE:.0f} deg ahead where forward < 0 (count of such ticks); face = deg off "
         "the nose to the followed person in FOLLOW (all ticks pooled); max r = farthest from the take-off point over all episodes.",
         "", "Arm marked * is not part of the asked design: the 1 Hz arm with the layer's timing retuned (max_age_s 1.2, lock_s 4.5, "
         "lost_s 2.5) to separate the layer's timing constants from the detector rate.", ""]
    for title, keys in GROUPS:
        L.append(table(title, "arm", [(k, by[k]) for k in keys if k in by]))
    for k in BY_TYPE:
        if k in by:
            L.append(table(f"By episode type: {k}", "type", [(t, [r for r in by[k] if r["type"] == t]) for t in TYPES]))
    # does following bring the drone nearer to people than hovering at the take-off point would?
    L.append("### Nearest distance: the layer vs a drone that stays at the take-off point (median per-episode minimum, m)\n")
    L.append("Following an outside or approaching person brings the drone nearer to them by design (standoff 2 m); the inside and "
             "two-people columns show whether the layer keeps the drone away from people who walk through the cage.\n")
    L.append("| arm | " + " | ".join(f"{t} layer / hover" for t in TYPES) + " |")
    L.append("|---|" + "---|" * len(TYPES))
    for k in ARMS:
        rs = by.get(k, [])
        if not rs:
            continue
        cells = []
        for t in TYPES:
            q = [r for r in rs if r["type"] == t]
            cells.append(f"{pct([r['dmin'] for r in q], 50):.2f} / {pct([r['dmin_static'] for r in q], 50):.2f}" if q else "-")
        L.append(f"| {k} | " + " | ".join(cells) + " |")
    L.append("")
    # where the drone advanced on a person / did not back off
    L.append("### Advance violations (forward > 0 with a person within 1.5 m, 45 deg): the closest violation tick of the 6 worst "
             "episodes, by arm (all of them in the csv: adv_worst_t / adv_worst_note / adv_worst_d)\n")
    L.append("Distribution of the closest violation distance over episodes with any: " + ", ".join(
        f"{k} {sum(1 for r in by.get(k, []) if r['adv'] and r['adv_first'][3] < 1.0)} under 1.0 m / "
        f"{sum(1 for r in by.get(k, []) if r['adv'] and r['adv_first'][3] < 1.2)} under 1.2 m" for k in ARMS) + "\n")
    any_adv = False
    for k in ARMS:
        ev = sorted([r for r in by.get(k, []) if r["adv"]], key=lambda r: r["adv_first"][3])
        if not ev:
            continue
        any_adv = True
        by_note = Counter()
        for r in ev:
            by_note.update(r["adv_by"])
        L.append(f"- **{k}**: {len(ev)} episodes, {sum(r['adv'] for r in ev)} ticks; by state|note {dict(by_note.most_common(5))}; "
                 "closest: " + "; ".join(f"seed {r['seed']} ({r['type']}) t {r['adv_first'][0]:.2f} s {r['adv_first'][1]} "
                                        f"'{r['adv_first'][2]}' at {r['adv_first'][3]:.2f} m" for r in ev[:6]))
    if not any_adv:
        L.append("- none in any arm")
    L.append("\n### Ticks with a person within 1.2 m ahead and no backing off (state|note|forward), by arm\n")
    for k in ARMS:
        c = Counter()
        for r in by.get(k, []):
            c.update(r["close_not_back"])
        if c:
            L.append(f"- **{k}**: {dict(c.most_common(6))}")
    L.append("\n### Closest approaches (5 lowest per-episode minimum distances), by arm\n")
    for k in ARMS:
        rs = sorted(by.get(k, []), key=lambda r: r["dmin"])[:5]
        if rs:
            L.append(f"- **{k}**: " + "; ".join(f"seed {r['seed']} ({r['type']}) {r['dmin']:.2f} m at {r['dmin_t']:.1f} s" for r in rs))
    worst = max(res, key=lambda r: r["rmax"])
    L.append(f"\nFarthest from the take-off point: {worst['rmax']:.3f} m (arm {worst['arm']}, seed {worst['seed']}, t {worst['rmax_t']:.2f} s); "
             f"fence {FENCE} m, layer margin 0.4 m.\n")
    L.append("CPU seconds per arm: " + ", ".join(f"{k} {v:.0f}" for k, v in cpu_by_arm.items()) + "\n")
    return "\n".join(L)


CSV_COLS = ["arm", "seed", "type", "info", "t_lock", "fidx", "locks", "end_state", "good", "lost_n", "post_min", "wrong_end", "other",
            "dmin", "dmin_t", "dmin_static", "dmin_toward", "dmin_other", "adv", "adv_worst_t", "adv_worst_note", "adv_worst_d", "close", "back", "face_med", "face_p95", "rmax"]


def write_csv(path, res):
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(CSV_COLS)
        for r in sorted(res, key=lambda r: (list(ARMS).index(r["arm"]), r["seed"])):
            af = r["adv_first"]
            vals = dict(r, adv_worst_t=None if af is None else round(af[0], 2), adv_worst_note=None if af is None else f"{af[1]}|{af[2]}",
                        adv_worst_d=None if af is None else af[3])
            w.writerow(["" if vals[c] is None else (f"{vals[c]:.4g}" if isinstance(vals[c], float) else vals[c]) for c in CSV_COLS])


# ------------------------------------------------------------------------------------------------------- replay
def replay(name, seed, t0=0.0, t1=SECS):
    a = ARMS[name]
    typ, yaw0, build, info = episode(seed)
    kw = fly_kw(a, seed, yaw0)
    people = build(kw)
    pilot, tr, th = fly(people, SECS, **kw)
    print(f"arm {name}, seed {seed}, type {typ} ({info}), yaw0 {yaw0:.1f}")
    print("events:", [e[1] for e in pilot.watchdog_events])
    print("   t     st      x      y    yaw  lock  d(m) per person      face(deg)      fwd    yaw_cmd  note")
    for s in tr:
        if t0 <= s.t <= t1:
            print(f"{s.t:6.2f} {s.st:7s} {s.x:+.2f} {s.y:+.2f} {s.yaw:+6.1f} {s.lock:3d}  "
                  f"{' '.join(f'{d:5.2f}' for d in s.d):16s} {' '.join(f'{x:5.1f}' for x in s.face):14s} "
                  f"{s.cmd.forward:+.2f}  {s.cmd.yaw:+.2f}  {s.cmd.note}")


# --------------------------------------------------------------------------------------------------------- main
if __name__ == "__main__":
    from multiprocessing import Pool

    argv = sys.argv[1:]
    if argv and argv[0] == "--replay":
        replay(argv[1], int(argv[2]), *(float(x) for x in argv[3:5]))
        sys.exit(0)
    n_ep = int(argv[0]) if argv else 200
    jobs = [(k, i) for i in range(n_ep) for k in ARMS]
    t_start = time.time()
    res = []
    with Pool(os.cpu_count()) as pool:
        for k, r in enumerate(pool.imap_unordered(run_one, jobs, chunksize=4)):
            res.append(r)
            if (k + 1) % 500 == 0:
                print(f"  {k + 1}/{len(jobs)} episodes, {time.time() - t_start:.0f} s", file=sys.stderr, flush=True)
    wall = time.time() - t_start
    cpu = defaultdict(float)
    for r in res:
        cpu[r["arm"]] += r["secs"]
    text = report(res, n_ep, wall, {k: cpu[k] for k in ARMS})
    print(text)
    out = os.environ.get("LOGIC_MC_OUT", HERE)  # another folder: a run that is compared with the stored one first
    with open(os.path.join(out, "logic_mc.md"), "w") as fh:
        fh.write(text + "\n")
    write_csv(os.path.join(out, "logic_mc.csv"), res)
