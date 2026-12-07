"""Person-follow scenarios for Gazebo (2026-12-06): who stands or walks where. Standard library only: read by
gazebo/person_mover.py (system python, moves the models) and by person_gz.py (inside run_g4.py, scores the flight).

Map frame: north, east in metres from the take-off point (the cage centre), like LOCAL_POSITION_NED. Times are
seconds after "go" (the moment tracking starts); before that everybody stands at their first place.

A person is {"name": model in the world, "at": [n, e], "do": [steps...]}. Steps run one after another:
  ["wait", s]                         stand for s seconds
  ["to", n, e, speed]                 walk to a point
  ["orbit", turns, speed]             walk around the take-off point at the present distance (turns < 0: the other way)
  ["at_drone", speed, stop_m, max_s]  walk at the drone, wherever it is, until stop_m from it or max_s have passed
  ["away", speed, dist_m]             walk straight away from the drone for dist_m
  ["loop", k]                         go back to step k
After the last step the person stands. While standing a person faces the drone unless "face" gives a compass angle.
"""
from __future__ import annotations

import math

P0, P1, P2, P3 = "person_0", "person_1", "person_2", "person_3"  # P3: 1.22 m tall (gen_person_world.py)


def _at(dist: float, bearing_deg: float) -> list[float]:
    b = math.radians(bearing_deg)
    return [round(dist * math.cos(b), 3), round(dist * math.sin(b), 3)]


def scenario(name: str) -> dict:
    """-> {"name", "people": [...], "follow": the model the drone should follow or None, "note"}."""
    s: dict
    if name == "empty":
        s = {"people": [], "follow": None, "note": "nobody: no lock may happen"}
    elif name == "stand_in":  # inside the cage, behind and to the right: search, lock, close to the standoff
        s = {"people": [{"name": P0, "at": _at(2.8, 150), "do": []}], "follow": P0}
    elif name == "stand_out":  # outside the net: faced from the fence margin
        s = {"people": [{"name": P0, "at": _at(4.5, 240), "do": []}], "follow": P0}
    elif name == "stand_far":  # near the range limit of the horizon windows
        s = {"people": [{"name": P0, "at": _at(6.5, 40), "do": []}], "follow": P0}
    elif name == "stand_f":  # the second model, for the detector's sake
        s = {"people": [{"name": P1, "at": _at(3.5, 185), "do": []}], "follow": P1}
    elif name == "stand_short":  # a child's height: the body-height rule reads them farther than they are
        s = {"people": [{"name": P3, "at": _at(2.8, 150), "do": []}], "follow": P3}
    elif name == "approach_short":
        s = {"people": [{"name": P3, "at": _at(2.9, 70), "do": [["wait", 25], ["at_drone", 0.8, 0.6, 12], ["wait", 5], ["away", 0.8, 2.5]]}],
             "follow": P3}
    elif name == "orbit_out":  # walking around the cage, outside the net
        s = {"people": [{"name": P2, "at": _at(4.2, 100), "do": [["wait", 12], ["orbit", 1.5, 0.8]]}], "follow": P2}
    elif name == "orbit_in":  # walking around the drone, inside the cage
        s = {"people": [{"name": P2, "at": _at(2.7, 100), "do": [["wait", 12], ["orbit", -1.5, 0.6]]}], "follow": P2}
    elif name == "walk_by":  # back and forth on a line 2.6 m east of the centre
        s = {"people": [{"name": P2, "at": [-2.6, 2.7], "do": [["wait", 10], ["to", 2.6, 2.7, 1.0], ["wait", 3], ["to", -2.6, 2.7, 1.0],
                                                             ["wait", 3], ["loop", 1]]}], "follow": P2}
    elif name in ("approach_slow", "approach_fast", "approach_kick"):  # walks up to the drone, stays, walks back
        v = 0.5 if name.endswith("slow") else 1.0
        s = {"people": [{"name": P0, "at": _at(2.9, 70), "do": [["wait", 25], ["at_drone", v, 0.6, 12], ["wait", 5], ["away", 0.8, 2.5],
                                                               ["wait", 8], ["at_drone", v, 0.6, 12], ["wait", 5], ["away", 0.8, 2.5]]}],
             "follow": P0}
        if name.endswith("kick"):  # as approach_fast, and each time they come within 1.7 m an escape turns the drone for 2 s:
            s["kick"] = {"within": 1.7, "rearm": 1.9, "s": 2.0}  # 60 to 75 deg at 40 deg/s (person_gz.GzPerson._kick_step)
    elif name == "cross":  # a second person walks through between the drone and the followed one, again and again
        # the followed one on bearing 165 (clear of the boxes); the other crosses the line of sight 0.9 m in front of them
        c, u = _at(1.9, 165), (math.cos(math.radians(75)), math.sin(math.radians(75)))
        a, b = [round(c[0] + 2.4 * u[0], 3), round(c[1] + 2.4 * u[1], 3)], [round(c[0] - 0.9 * u[0], 3), round(c[1] - 0.9 * u[1], 3)]
        # the second person comes from 12 m away (beyond the layer's range) once the first one is locked on
        s = {"people": [{"name": P0, "at": _at(2.8, 165), "do": []},
                        {"name": P1, "at": [a[0], 12.0], "do": [["wait", 14], ["to", a[0], a[1], 1.2], ["wait", 3], ["to", b[0], b[1], 1.0],
                                                             ["wait", 4], ["to", a[0], a[1], 1.0], ["wait", 4], ["loop", 3]]}], "follow": P0}
    elif name == "pair":  # two people 1.3 m apart outside the east net; the followed one walks around the corner and back
        s = {"people": [{"name": P0, "at": [0.65, 3.4], "do": [["wait", 30], ["to", 3.6, 3.4, 0.8], ["to", 3.6, -1.5, 0.8], ["wait", 6],
                                                              ["to", 3.6, 3.4, 0.8], ["to", 0.65, 3.4, 0.8]]},
                        {"name": P1, "at": [-0.65, 3.4], "do": []}], "follow": P0}
    elif name == "leave":  # the person walks off and does not come back
        s = {"people": [{"name": P0, "at": _at(4.0, 160), "do": [["wait", 25], ["to", -14.0, 9.0, 1.2], ["to", -30.0, 30.0, 1.2]]}],
             "follow": P0}
    elif name == "behind":  # somebody comes up from behind while the drone follows another person (the camera does not see them)
        s = {"people": [{"name": P0, "at": _at(2.8, 165), "do": []},
                        {"name": P1, "at": _at(12.0, -30), "do": [["wait", 18], ["to", *_at(3.4, -30), 1.2], ["wait", 4],
                                                                 ["at_drone", 0.8, 0.6, 12], ["wait", 6], ["away", 0.8, 3.0]]}],
             "follow": P0}
    else:
        raise KeyError(name)
    s["name"] = name
    return s


def _num(v):
    return None if v in ("", "None", None) else float(v)


def score_identity(rows: list[dict], t_follow: float | None, gate_deg: float = 10.0, reach_m: float = 9.0) -> dict:
    """Whom the layer's estimate stood for, tick by tick after the first lock. rows: the flight's ticks (run.csv or the
    dicts behind it) with t, north, east, ekf_north, ekf_east, est_n, est_e, pf_n, pf_e (the scenario's main person)
    and po_n, po_e (the other one, if any).

    The estimate stands for the person whose direction from the drone is nearest to its own, within gate_deg. The
    direction and not the place: the distance rules read a 1.9 m tall person 20 % near, which is 0.9 m at 4.5 m and
    says nothing about who is followed (the distance error has its own column). Ticks count while the first-locked
    person is within reach_m of the drone (the layer's range): somebody who walked off is not there to be followed.
    """
    first, n_all, n_est, on = None, 0, 0, {"f": 0, "o": 0}
    for r in rows:
        if t_follow is None or float(r["t"]) < t_follow or _num(r.get("pf_n")) is None:
            continue
        n, e = float(r["north"]), float(r["east"])
        ppl = {"f": (float(r["pf_n"]), float(r["pf_e"]))}
        if _num(r.get("po_n")) is not None:
            ppl["o"] = (float(r["po_n"]), float(r["po_e"]))
        who = None
        if _num(r.get("est_n")) is not None:
            # the estimate lives in the EKF frame: take the EKF's own position error out before comparing with the truth
            en, ee = float(r["est_n"]) - (float(r["ekf_north"]) - n), float(r["est_e"]) - (float(r["ekf_east"]) - e)
            eb = math.atan2(ee - e, en - n)
            off = {k: abs(math.degrees(math.atan2(math.sin(math.atan2(q[1] - e, q[0] - n) - eb), math.cos(math.atan2(q[1] - e, q[0] - n) - eb))))
                   for k, q in ppl.items()}
            k = min(off, key=off.get)
            who = k if off[k] < gate_deg else None
            if first is None and who is not None:
                first = who
        if first is None:
            n_all += 1  # locked on something that is nobody
            continue
        if first not in ppl or math.hypot(ppl[first][0] - n, ppl[first][1] - e) > reach_m:
            continue
        n_all += 1
        n_est += _num(r.get("est_n")) is not None
        if who is not None:
            on[who] += 1
    if not n_all:
        return {}
    return {"ps_first_lock": {"f": "main", "o": "other", None: None}[first], "ps_on_first": round(on[first] / n_all, 3) if first else 0.0,
            "ps_on_target": round(on["f"] / n_all, 3), "ps_on_other": round(on["o"] / n_all, 3), "ps_with_estimate": round(n_est / n_all, 3)}


def score_near(rows: list[dict], t_start: float | None, near_m: float = 1.0, away_deg: float = 45.0, dt: float = 0.05) -> dict:
    """What the drone did while the scenario's main person was within near_m of it (true distance): seconds in all,
    seconds with the nose more than away_deg off them, and of those the seconds in which the layer itself commanded
    the full yaw rate (no escape of the brain running). rows: the flight's ticks with t, true_range, true_bearing,
    cmd_yaw, escape."""
    near = away = spin = esc = wrong = 0
    t_esc = -1e9
    for r in rows:
        t, e = float(r["t"]), int(_num(r.get("escape")) or 0)
        if e:
            t_esc = t
        d = _num(r.get("true_range"))
        if t_start is None or t < t_start or d is None or d >= near_m:
            continue
        near += 1
        esc += e
        b, yc = _num(r.get("true_bearing")) or 0.0, _num(r.get("cmd_yaw")) or 0.0
        if abs(b) > away_deg:
            away += 1
            spin += (not e) and abs(yc) > 0.9
        # the layer turning away from them: the yaw command (right positive) against the side they are on. The first
        # SLEW_S after an escape are the command's slew from the escape's own turn, not the layer's choice
        wrong += (not e) and t - t_esc > SLEW_S and abs(b) > 20.0 and abs(yc) > 0.05 and yc * b < 0.0
    return {"ps_near1_s": round(near * dt, 2), "ps_near1_away_s": round(away * dt, 2), "ps_near1_spin_s": round(spin * dt, 2),
            "ps_near1_escape_s": round(esc * dt, 2), "ps_near1_wrong_s": round(wrong * dt, 2)}


SLEW_S = 0.5  # the yaw command's slew takes 0.4 s from the full rate to zero


def score_kick(rows: list[dict], dt: float = 0.05, watch_s: float = 8.0) -> dict:
    """After each forced escape (column kick, scenario approach_kick), from the tick the escape is over (the brain's own
    escape may run on after the forced one): how far the nose was off the followed person at most, seconds until it is
    within 20 deg of them again, seconds of yaw command the wrong way meanwhile (after the command's slew), and whether
    the layer lost them (LOST or SEARCH) within watch_s. rows: t, kick, escape, true_bearing, cmd_yaw, trk."""
    flag = lambda r, k: int(_num(r.get(k)) or 0)  # noqa: E731
    ends = [i for i in range(1, len(rows)) if flag(rows[i - 1], "kick") and not flag(rows[i], "kick")]
    back, wrong, lost, off, dur = [], [], 0, [], []
    for i in ends:
        k0 = next(k for k in range(i - 1, -1, -1) if not flag(rows[k], "kick")) + 1  # first tick of the forced escape
        while i < len(rows) and flag(rows[i], "escape"):
            i += 1
        if i >= len(rows):
            continue
        t0 = float(rows[i]["t"])
        seg = [r for r in rows[i:] if float(r["t"]) - t0 <= watch_s and _num(r.get("true_bearing")) is not None]
        if not seg:
            continue
        k = next((float(r["t"]) - t0 for r in seg if abs(_num(r["true_bearing"])) < 20.0), None)
        till = [r for r in seg if k is None or float(r["t"]) - t0 < k]
        dur.append(t0 - float(rows[k0]["t"]))
        off.append(max([abs(_num(r["true_bearing"])) for r in till] or [abs(_num(seg[0]["true_bearing"]))]))
        back.append(watch_s if k is None else k)
        t_esc, w = t0, 0
        for r in till:
            t, yc = float(r["t"]), _num(r.get("cmd_yaw")) or 0.0
            if flag(r, "escape"):
                t_esc = t
            elif t - t_esc > SLEW_S and abs(yc) > 0.05 and yc * _num(r["true_bearing"]) < 0.0:
                w += 1
        wrong.append(w * dt)
        lost += any(r.get("trk") in ("LOST", "SEARCH") for r in seg)
    return {"ps_kick_n": len(back), "ps_kick_esc_s": "/".join(f"{d:.1f}" for d in dur), "ps_kick_off_deg": "/".join(f"{o:.0f}" for o in off),
            "ps_kick_back_s": "/".join(f"{b:.2f}" for b in back), "ps_kick_back_max_s": round(max(back), 2) if back else None,
            "ps_kick_wrong_s": "/".join(f"{w:.2f}" for w in wrong), "ps_kick_wrong_sum_s": round(sum(wrong), 2), "ps_kick_lost": lost}


NAMES = ["empty", "stand_in", "stand_out", "stand_far", "stand_f", "stand_short", "approach_short", "orbit_out", "orbit_in", "walk_by", "approach_slow",
         "approach_fast", "cross", "pair", "leave", "behind", "approach_kick"]


class Walker:
    """One person: step(ts, dt, drone_n, drone_e) -> (n, e, heading rad clockwise from north, speed)."""

    def __init__(self, spec: dict):
        self.name = spec["name"]
        self.n, self.e = (float(v) for v in spec["at"])
        self.do = [list(x) for x in spec.get("do", [])]
        self.face = spec.get("face")
        self.k = 0
        self.t_k = 0.0  # time spent in step k
        self.left = None  # step state: seconds / metres / radians left
        self.head = 0.0
        self.v = 0.0

    def step(self, ts: float, dt: float, dn: float, de: float):
        self.v = 0.0
        moved = False
        if ts > 0.0 and dt > 0.0:
            for _ in range(8):  # zero-length steps fall through
                if self.k >= len(self.do):
                    break
                st = self.do[self.k]
                kind = st[0]
                done = False
                if kind == "loop":
                    self.k, self.t_k, self.left = int(st[1]), 0.0, None
                    continue
                if kind == "wait":
                    self.t_k += dt
                    done = self.t_k >= st[1]
                elif kind == "to":
                    gn, ge, sp = st[1], st[2], st[3]
                    d = math.hypot(gn - self.n, ge - self.e)
                    hop = sp * dt
                    if d <= hop:
                        self.n, self.e, done = gn, ge, True
                    else:
                        self.head = math.atan2(ge - self.e, gn - self.n)
                        self.n += hop * math.cos(self.head)
                        self.e += hop * math.sin(self.head)
                        self.v, moved = sp, True
                elif kind == "orbit":
                    r = math.hypot(self.n, self.e)
                    if self.left is None:
                        self.left = abs(st[1]) * 2 * math.pi
                    sgn = 1.0 if st[1] > 0 else -1.0
                    da = min(self.left, st[2] * dt / max(r, 0.1))
                    a = math.atan2(self.e, self.n) + sgn * da
                    self.n, self.e = r * math.cos(a), r * math.sin(a)
                    self.head = a + sgn * math.pi / 2
                    self.left -= da
                    self.v, moved = st[2], True
                    done = self.left <= 1e-9
                elif kind == "at_drone":
                    sp, stop, max_s = st[1], st[2], st[3]
                    self.t_k += dt
                    d = math.hypot(dn - self.n, de - self.e)
                    if d <= stop or self.t_k >= max_s:
                        done = True
                    else:
                        self.head = math.atan2(de - self.e, dn - self.n)
                        hop = min(sp * dt, d - stop)
                        self.n += hop * math.cos(self.head)
                        self.e += hop * math.sin(self.head)
                        self.v, moved = sp, True
                elif kind == "away":
                    sp, dist = st[1], st[2]
                    if self.left is None:
                        self.left = dist
                        self.head = math.atan2(self.e - de, self.n - dn)
                    hop = min(sp * dt, self.left)
                    self.n += hop * math.cos(self.head)
                    self.e += hop * math.sin(self.head)
                    self.left -= hop
                    self.v, moved = sp, True
                    done = self.left <= 1e-9
                else:
                    raise ValueError(kind)
                if done:
                    self.k, self.t_k, self.left = self.k + 1, 0.0, None
                    if kind == "wait":
                        continue
                break
        if not moved:  # standing: face the drone, or the given way
            self.head = math.radians(self.face) if self.face is not None else math.atan2(de - self.e, dn - self.n)
        return self.n, self.e, self.head, self.v
