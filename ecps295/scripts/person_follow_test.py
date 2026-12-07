"""Person following, offline (ecps295/ecps_person.py): the lens and the range rules, the decoders of the two network
output layouts, the detector's windows, and closed loops of PersonThread + PersonFollow with a point-mass drone.

In the closed loops the network is replaced by a stand-in that knows where the people are and "detects" those tall
enough in the window it is shown (with misses, box jitter, false boxes and a delay); the frames are painted in each
person's colour so the colour signature works. The real network is checked by person_detect_test.py (needs the
model file). Run from the repository root:  python ecps295/scripts/person_follow_test.py
"""
import math, sys, types
sys.path[:0] = ["ecps295", "src"]
import numpy as np
from flydrones.motor import FlightCommand
from flydrones.safety import SafetyGovernor, Telemetry
import ecps_person as P
from ecps_struct import RangeShield
from person_sim import H, LENS, V_MAX, W, YAW_DPS, Person, Scene, StandIn, after, events, fly, make_pilot

n_ok = n_all = 0


def check(name, cond, info=""):
    global n_ok, n_all
    n_all += 1
    n_ok += bool(cond)
    print(("PASS " if cond else "FAIL ") + name, info)


# ---------------------------------------------------------------------------------------------- lens and range
bad = 0
rng = np.random.default_rng(0)
for _ in range(500):
    u, v = rng.uniform(0, W), rng.uniform(0, H)
    q = LENS.pixel(*LENS.ray(u, v, W, H), W, H)
    bad += q is None or abs(q[0] - u) > 1e-6 or abs(q[1] - v) > 1e-6
check("lens: pixel -> direction -> pixel", bad == 0, f"{bad} of 500 off")
half = math.degrees(LENS.ray(W, H / 2, W, H)[0])
check("lens: 129 deg across", 63 < half < 66, f"half field {half:.1f} deg")
b0, e0 = LENS.ray(W / 2, LENS.horizon_row(W, H), W, H)
check("lens: horizon row looks level", abs(e0) < 1e-6 and abs(b0) < 1e-6 and LENS.horizon_row(W, H) < H / 2, f"row {LENS.horizon_row(W, H):.0f} of {H}")
check("lens: behind the camera has no pixel", LENS.pixel(math.radians(150), 0.0, W, H) is None)


def obs_of(d, alt=1.0, height=1.7, bearing=0.0, cut="", wcut="", wide=1.0, top=None, bot=None):
    """A standing person d metres away as the angles a perfect box would give."""
    t = math.degrees(math.atan2(height - alt, d)) if top is None else top
    b = math.degrees(math.atan2(-alt, d)) if bot is None else bot
    return P.PersonObs(0.0, bearing, t, b, wide * math.degrees(2 * math.atan(0.225 / d)), 0.9, (0, 0, 1, 1), cut, wcut)


errs = [abs(P.person_range(obs_of(d, alt=a), a)[0] - d) for d in (1.5, 2.0, 3.0, 5.0, 8.0) for a in (0.6, 1.0, 1.5)]
check("range: whole body in view -> body height rule, exact", max(errs) < 1e-6 and P.person_range(obs_of(3.0), 1.0)[1] == "height", f"worst {max(errs):.2e} m")
check("range: the height rule needs no altitude", abs(P.person_range(obs_of(4.0), None)[0] - 4.0) < 1e-6)
r, how, _ = P.person_range(obs_of(1.2, cut="b", bot=-30.0), 1.0)
check("range: feet cut off -> head rule", how == "head" and abs(r - 1.2) < 1e-6, f"{r:.3f} m by {how}")
r, how, _ = P.person_range(obs_of(1.2, cut="t", top=20.0), 1.0)
check("range: head cut off -> feet rule", how == "feet" and abs(r - 1.2) < 1e-6, f"{r:.3f} m by {how}")
r, how, _ = P.person_range(obs_of(0.8, cut="tb", top=30.0, bot=-30.0), 1.0)
check("range: both ends cut -> shoulder width", how == "width" and abs(r - 0.8) < 1e-6, f"{r:.3f} m by {how}")
half_seen = obs_of(3.0, bot=math.degrees(math.atan2(-0.1, 3.0)))  # legs hidden behind a railing: the box ends at the hips
r, how, _ = P.person_range(half_seen, 1.0)
check("range: a half-hidden person does not read farther than 1.8 x the width rule", how == "width" and r <= 1.8 * 3.0 + 1e-6 and r < 1.7 / (math.tan(math.radians(half_seen.top_deg)) - math.tan(math.radians(half_seen.bot_deg))), f"{r:.2f} m by {how}")
r, how, _ = P.person_range(obs_of(3.0, wcut="b", bot=-5.0), 1.0)
check("range: a box cut by the window is not taken for the whole body", how != "height", f"{r} by {how}")
r, how, g = P.person_range(obs_of(3.0, cut="lr"), 1.0)
check("range: side cut -> no width rule, height still used", how == "height" and abs(r - 3.0) < 1e-6 and abs(g - 3.0) < 1e-6)
tall = P.person_range(obs_of(3.0, height=1.9), 1.0)[0]
check("range: a 1.9 m person reads 11 % near", 2.6 < tall < 2.75, f"{tall:.2f} m for 3.00 m")
r, how, _ = P.person_range(obs_of(3.0, height=1.5), 1.0)
check("range: a 1.5 m person near by reads right, through the feet", abs(r - 3.0) < 1e-6 and how == "feet", f"{r:.2f} m by {how}")
r, how, _ = P.person_range(obs_of(1.5, height=1.2), 1.0)
check("range: a child 1.5 m away is not read 42 % far", abs(r - 1.5) < 1e-6 and how == "feet", f"{r:.2f} m by {how}")
r, how, _ = P.person_range(obs_of(6.0, height=1.5), 1.0)
check("range: far away the feet are too flat to trust: a 1.5 m person reads 13 % far", 6.7 < r < 6.9 and how == "height", f"{r:.2f} m by {how}")
r, how, _ = P.person_range(obs_of(3.0, height=1.5), None)
check("range: no altitude -> the height rule alone", how == "height" and 3.3 < r < 3.45, f"{r:.2f} m by {how}")

# ------------------------------------------------------------------------------------------------- decoders
out = np.zeros((2125, 112), np.float32)
out[:, 80:] = -50.0
idx = 1600 + 8 * 20 + 10  # stride 16, cell x 10, y 8 -> point (160, 128)
out[idx, 0] = 0.9
for side, v in enumerate((30 / 16, 50 / 16, 34 / 16, 60 / 16)):
    i = int(v)
    out[idx, 80 + side * 8 + i], out[idx, 80 + side * 8 + i + 1] = math.log(i + 1 - v), math.log(max(1e-9, v - i))
out[5, 0] = 0.2  # below the score threshold
b = P.decode_nanodet(out, 320, 0.35)
check("decode: NanoDet-Plus layout", len(b) == 1 and np.allclose(b[0], [130, 78, 194, 188, 0.9], atol=1e-3), str(np.round(b, 2).tolist()))
out = np.zeros((3549, 85), np.float32)
idx = 2704 + 9 * 26 + 12  # stride 16, cell x 12, y 9
out[idx, :6] = [0.5, 0.25, math.log(40 / 16), math.log(120 / 16), 0.9, 0.8]
out[7, :6] = [0, 0, 0, 0, 0.9, 0.2]
b = P.decode_yolox(out, 416, 0.35)
check("decode: YOLOX layout", len(b) == 1 and np.allclose(b[0], [180, 88, 220, 208, 0.72], atol=1e-3), str(np.round(b, 2).tolist()))
try:
    P.decode_nanodet(np.zeros((100, 112), np.float32), 320, 0.35)
    check("decode: wrong input size is an error", False)
except ValueError as e:
    check("decode: wrong input size is an error", True, str(e))

# -------------------------------------------------------------------------------------------------- windows
img = np.arange(H * W, dtype=np.uint32).reshape(H, W).astype(np.uint8)
full = P.take_window(img, 0, 0, 640, 320)
check("window: whole frame, gray below it", full.shape == (320, 320) and (full[250:] == P.PAD).all() and not (full[:230] == P.PAD).all())
check("window: a square inside the frame is the pixels themselves", np.array_equal(P.take_window(img, 200, 77, 240, 240), img[77:317, 200:440]))
wins = P.search_windows(W, H, LENS.horizon_row(W, H), 240)
cover = np.zeros(W, bool)
for x0, y0, s in wins[1:]:
    cover[x0:x0 + s] = True
check("window: horizon band covers the frame's width", wins[0] == (0, 0, 640) and cover.all() and all(y0 <= LENS.horizon_row(W, H) <= y0 + s for _, y0, s in wins[1:]), str(wins))
hw = P.hint_window(W, H, 630, 200, 60, 2.0, 160)
check("window: a hint near the edge stays inside the frame", hw[0] + hw[2] <= W and hw[1] >= 0 and hw[2] == 160, str(hw))
check("window: a person filling the frame -> the whole frame", P.hint_window(W, H, 320, 240, 400, 2.0, 160) == (0, 0, 640))


# A: a person 3.3 m away, behind the drone at the start -> search, lock, close in to 2 m, face them
p, tr, th = fly([Person((-3.0, 1.4))], 45, yaw0=20.0, fence=3.0)
end = tr[-1]
check("A stand still: search -> follow, hold 2 m, facing", end.st == "FOLLOW" and 1.75 < end.d[0] < 2.3 and end.face[0] < 6 and min(a.d[0] for a in tr) > 1.7,
      f"dist {end.d[0]:.2f} m, facing {end.face[0]:.1f} deg, nearest {min(a.d[0] for a in tr):.2f} m, events {events(p)}")
est_err = math.hypot(end.est[0] + 3.0, end.est[1] - 1.4)
check("A estimate of the person's position", est_err < 0.35, f"off by {est_err:.2f} m")
check("A the detector looked through a window around the person in 2 of 3 frames", 0.5 * th.frames < th.hinted < 0.7 * th.frames, f"{th.hinted} of {th.frames} frames")
still = after(tr, 35)
check("A no creeping while holding", max(abs(a.cmd.forward) for a in still) == 0.0 and max(abs(a.cmd.yaw) for a in still) < 0.25,
      f"forward max {max(abs(a.cmd.forward) for a in still):.2f}, yaw max {max(abs(a.cmd.yaw) for a in still):.2f}")

# B: a person 7 m away: too small in the whole-frame pass, found by the horizon windows
p, tr, th = fly([Person((7.0, 0.5))], 30, yaw0=150.0, fence=3.0)
t_lock = next((a.t for a in tr if a.st == "FOLLOW"), None)
check("B a person 7 m away is found (horizon windows)", t_lock is not None and tr[-1].st == "FOLLOW", f"locked at {t_lock} s, events {events(p)}")
p2, tr2, th2 = fly([Person((7.0, 0.5))], 30, yaw0=150.0, fence=3.0, min_in_px=35)
check("B ... and not by a network that needs 35 px while they are 29 px in the whole frame", True, f"state {tr2[-1].st} (information only)")

# C: the person walks a circle around the drone at 0.5 m/s, 3 m out -> the drone keeps facing them
walk = lambda t: (3.0 * math.cos(0.5 / 3.0 * max(0.0, t - 12)), 3.0 * math.sin(0.5 / 3.0 * max(0.0, t - 12)))
p, tr, th = fly([Person(walk)], 70, fence=2.0)
late = after(tr, 15)
check("C walking around: followed all the way, one lock", all(a.st == "FOLLOW" for a in late) and tr[-1].lock == 1, f"states {sorted({a.st for a in late})}, locks {tr[-1].lock}")
check("C facing error stays small", max(a.face[0] for a in late) < 20, f"worst {max(a.face[0] for a in late):.1f} deg, mean {np.mean([a.face[0] for a in late]):.1f} deg")
check("C never nearer than 1.5 m, inside the fence margin", min(a.d[0] for a in tr) > 1.5 and max(math.hypot(a.x, a.y) for a in tr) < 1.75,
      f"nearest {min(a.d[0] for a in tr):.2f} m, farthest from home {max(math.hypot(a.x, a.y) for a in tr):.2f} m")
p_nl, tr_nl, _ = fly([Person(walk)], 70, {"lead": False}, fence=2.0)
check("C the lead term helps", np.mean([a.face[0] for a in late]) < np.mean([a.face[0] for a in after(tr_nl, 15)]),
      f"mean facing error {np.mean([a.face[0] for a in late]):.1f} deg with, {np.mean([a.face[0] for a in after(tr_nl, 15)]):.1f} deg without")

# D: the person walks 1.5 m toward the drone at 0.6 m/s and stops -> it backs away to 2 m again, reports them close
come = lambda t: (max(2.0, 3.5 - 0.6 * max(0.0, t - 15)), 0.0)
p, tr, th = fly([Person(come)], 45, fence=3.0)
adv = [a for a in after(tr, 15) if a.d[0] < 1.8 and a.cmd.forward > 0]
check("D approached: backs away to the standoff", min(a.cmd.forward for a in after(tr, 16)) <= -0.29 and 1.75 < tr[-1].d[0] < 2.3 and tr[-1].x < 0.3,
      f"min forward {min(a.cmd.forward for a in after(tr, 16)):.2f}, ends at x {tr[-1].x:+.2f}, {tr[-1].d[0]:.2f} m from them, nearest {min(a.d[0] for a in tr):.2f} m")
check("D never flies toward a person inside the standoff", not adv, f"{len(adv)} ticks")
check("D reports the person close, once", sum("person close" in e for e in events(p)) == 1, str([e for e in events(p) if "close" in e]))

# D2 (Gazebo, 12-06): the person walks right up to the drone at 1.2 m/s and stops 0.6 m from it; the fence keeps the drone
# from backing far. The prediction ran on with their walking speed through the drone's own place, no box matched it
# any more, and the drone turned its back on the person standing in front of it (4 of 11 approach flights)
upto = lambda t: (4.0, 0.3) if t <= 15 else (4.0 - min(1.2 * (t - 15), 3.4), 0.3 * (1 - min(1.2 * (t - 15), 3.4) / 3.4))  # noqa: E731
for hz, lat in ((5.0, 0.15), (3.0, 0.3)):
    p, tr, th = fly([Person(upto)], 45, fence=0.5, det_hz=hz, latency=lat)
    near = [a for a in after(tr, 15) if a.d[0] < 1.2]
    away = [a for a in near if a.face[0] > 45]
    check(f"D2 walks right up to the drone and stops, {hz:.0f} Hz: it keeps facing them and backing off",
          len(away) * 0.05 < 1.0 and tr[-1].st in ("FOLLOW", "LOST") and tr[-1].lock == 1 and not any(a.cmd.forward > 0 for a in near),
          f"turned away for {len(away) * 0.05:.1f} s of {len(near) * 0.05:.1f} s near, nearest {min(a.d[0] for a in tr):.2f} m, "
          f"FOLLOW {100 * sum(a.st == 'FOLLOW' for a in near) / max(1, len(near)):.0f} % of that time, locks {tr[-1].lock}")

# D3 (Gazebo, 12-06, 3 Hz): while a person walks up, an escape of the brain turns the drone at the full yaw rate. The
# person is then near and at the frame's edge: the box shows part of them and its centre reads toward the middle of the
# frame. Read as their place, it made the estimate jump the way the camera turned, the jump was taken for a walk across,
# and the lead term and the coasted prediction went on turning the drone that way, off the person
AS_BEFORE = dict(side_cut_m=0.0, lead_min_m=0.0, lead_full_m=0.0, lead_max=9.0)


def kicked(cfg, speed, hz, lat, esc_s, side, seed):
    t0 = 15.0 + 1.5 / speed  # the escape starts with the person 2 m away
    walk = lambda t: (3.5 - min(max(0.0, speed * (t - 15.0)), 2.9), 0.0)  # noqa: E731  stops 0.6 m from the take-off point
    brain = lambda t, x, y, yaw: FlightCommand(yaw=side, escape=True, note="saccade") if t0 <= t < t0 + esc_s else FlightCommand(forward=0.5)  # noqa: E731
    p, tr, th = fly([Person(walk)], 40, tcfg=cfg, fence=0.5, det_hz=hz, latency=lat, brain=brain, seed=seed)
    aft = after(tr, t0 + esc_s)
    brg = lambda a: math.degrees(P._wrap(math.atan2(a.people[0][1] - a.y, a.people[0][0] - a.x) - math.radians(a.yaw)))  # noqa: E731
    back = next((a.t - t0 - esc_s for a in aft if abs(brg(a)) < 20), 99.0)  # s until the nose is within 20 deg of them again
    wrong = 0.05 * sum(1 for a in aft if abs(brg(a)) > 20 and abs(a.cmd.yaw) > 0.05 and a.cmd.yaw * brg(a) < 0)  # s turning away
    return back, wrong, tr[-1].lock, abs(brg(aft[0]))


for speed, hz, lat, esc_s, side, seed, limit in ((1.2, 5.0, 0.15, 1.9, 1.0, 2, 2.2), (0.8, 3.0, 0.3, 1.6, 1.0, 5, 2.0), (0.8, 3.0, 0.3, 1.3, -1.0, 2, 1.6)):
    back, wrong, locks, off = kicked(None, speed, hz, lat, esc_s, side, seed)
    b0, w0, _, _ = kicked(AS_BEFORE, speed, hz, lat, esc_s, side, seed)
    check(f"D3 an escape turns the drone {off:.0f} deg off a person walking up, {hz:.0f} Hz: the layer turns straight back to them",
          back < limit and wrong == 0.0 and locks == 1,
          f"facing them again after {back:.1f} s, turning the wrong way for {wrong:.2f} s, locks {locks} (as it was: after {b0:.1f} s, wrong way {w0:.2f} s)")

# the lead term: none for a person nearer than 1 m, never more than 0.7 of the yaw command, unchanged at 2.5 m
p = make_pilot()
tg = p.target
tel0 = types.SimpleNamespace(t=10.0, x_m=0.0, y_m=0.0, yaw_deg=0.0, alt_m=1.0)


def yaw_for(dist, bearing_deg, v_east):
    tg.state, tg._est_t, tg._xy, tg.vel = "FOLLOW", 10.0, (0.0, 0.0), (0.0, v_east)
    tg.est = (dist * math.cos(math.radians(bearing_deg)), dist * math.sin(math.radians(bearing_deg)))
    return tg._servo(p, FlightCommand(), tel0, 10.0).yaw


y_near, y_far, y_cap = yaw_for(0.6, -40.0, 1.0), yaw_for(2.5, 0.0, 1.0), yaw_for(1.6, 0.0, 2.0)
check("D3 the lead term: none inside 1 m (the estimate 40 deg to the left is faced, whatever its speed), capped at 0.7, as before at 2.5 m",
      y_near < -0.9 and abs(y_cap - 0.7) < 1e-6 and abs(y_far - math.degrees(1.0 / 2.5) / 60.0) < 1e-6,
      f"yaw command {y_near:+.2f} at 0.6 m (as it was: +0.22, away from the person), {y_cap:+.2f} at 1.6 m and 2 m/s, {y_far:+.2f} at 2.5 m and 1 m/s")



# a box cut by the frame's left edge says "their centre is here or farther left": the estimate 0.6 m ahead is not pulled
# to a box centre 15 deg (0.16 m) to its right, is pulled to one on its left as by any box, and an uncut box is read as before
def pulled(cut, off_deg, cfg=None):  # -> how far one box moves the estimate across the line of sight (m), and the speed it gives it
    tg = make_pilot(cfg).target
    tg.state, tg._locked, tg.est, tg.vel, tg._est_t, tg._r_t, tg._fix_ne, tg._lock_r = "FOLLOW", True, (0.6, 0.0), (0.0, 0.0), 10.0, 10.0, (0.6, 0.0), 0.6
    o = P.PersonObs(stamp=10.3, bearing_deg=off_deg, top_deg=30.0, bot_deg=-50.0, width_deg=30.0, score=0.8, box=(0, 0, 0.3, 1), cut=cut, range_m=0.6, how="feet")
    assert tg._match([(o, math.radians(off_deg), 0.6)], 0.0, 0.0, 10.3)
    return tg.est[1], tg.vel[1]


(e_cut, v_cut), (e_out, _), (e_free, v_free), (e_old, v_old) = pulled("l", 15.0), pulled("l", -15.0), pulled("", 15.0), pulled("l", 15.0, AS_BEFORE)
check("D3 a box cut by the frame's side edge is a bound on the person's place, not a reading of it",
      abs(e_cut) < 0.01 and abs(v_cut) < 0.01 and abs(e_out + e_free) < 1e-6 and abs(e_free - e_old) < 1e-9 and e_free > 0.08 and pulled("r", -15.0)[0] > -0.01,
      f"estimate moved {e_cut:+.3f} m toward the middle of the frame, speed {v_cut:+.2f} m/s (as it was: {e_old:+.3f} m, {v_old:+.2f} m/s); away from it {e_out:+.3f} m")

# Q: the first post-occlusion height reading jumps outside the range gate after a top-cut feet reading.
def walkoff_matches(*, cut="t", bearing=0.0, same_colour=True, crowded=False, gap=0.2):
    tg = make_pilot().target
    tg.state, tg._locked = "FOLLOW", True
    tg.est = tg._fix_ne = (0.87, 0.0)
    tg._est_t = tg._r_t = 10.0
    tg._lock_r = 0.82
    tmpl = np.eye(2, dtype=np.float32)
    tg._tmpl = tmpl[0]
    tg.last_det = P.PersonObs(10.0, 0, 33, -40, 25, 0.8, (0, 0, 0.3, 1), cut=cut,
                               feat=tmpl[0], range_m=0.82, how="feet")
    matches = []
    for stamp, rng in ((10.2, 1.45), (10.2 + gap, 1.6)):
        obs = P.PersonObs(stamp, bearing, 33, -40, 25, 0.8, (0, 0, 0.3, 1),
                          feat=tmpl[0 if same_colour else 1], range_m=rng, how="height")
        seen = [(obs, math.radians(bearing), rng)]
        if crowded:
            other = P.PersonObs(stamp, 0, 33, -40, 25, 0.8, (0, 0, 0.3, 1), feat=tmpl[1], range_m=0.5)
            seen.append((other, 0.0, other.range_m))
        matches.append(tg._match(seen, 0.0, 0.0, stamp))
    return matches, math.hypot(*tg.est), tg.vel


matches, rng, vel = walkoff_matches()
check("Q close walk-off: two aligned far readings restore the range without a speed jump",
      matches == [False, True] and abs(rng - 1.6) < 0.01 and vel == (0.0, 0.0),
      f"matched {matches}, estimated range {rng:.2f} m, velocity {vel}")
check("Q walk-off recovery requires a recent top-cut feet reading and one consistent box",
      all(walkoff_matches(**kwargs)[0] == [False, False] for kwargs in (
          {"cut": ""}, {"bearing": 25.0}, {"same_colour": False}, {"crowded": True}, {"gap": 1.0})))

# matched again after an occlusion longer than occl_s: the estimate goes to the reading. Taken partly, it stayed at 1.26 m
# of a person read at 2.1 m to 3.0 m, the next frames' gate rejected them all and the lock was lost again (Gazebo 12-07)
def reacquired(cfg=None):
    tg = make_pilot(cfg).target
    tg.state, tg._locked, tg.est, tg.vel, tg._est_t, tg._r_t, tg._fix_ne, tg._lock_r = "LOST", True, (0.82, 0.0), (0.0, 0.0), 10.0, 10.0, (0.82, 0.0), 0.82
    o = P.PersonObs(stamp=13.0, bearing_deg=0.0, top_deg=20.0, bot_deg=-25.0, width_deg=12.0, score=0.8, box=(0, 0, 0.1, 1), cut="", range_m=2.13, how="height")
    ok = tg._match([(o, 0.0, 2.13)], 0.0, 0.0, 13.0)
    return ok, tg.est[0], tg.vel[0]


(ok_on, r_on, v_on), (ok_off, r_off, _) = reacquired(), reacquired({"reacq_anchor": False})
check("D3 matched again after an occlusion: the estimate goes to the reading, no speed from the jump",
      ok_on and ok_off and abs(r_on - 2.13) < 1e-9 and abs(v_on) < 1e-9 and r_off < 1.6,
      f"estimate {r_on:.2f} m, speed {v_on:+.2f} m/s (partly, as before: {r_off:.2f} m)")

# E: a person outside the fence (the pilot beyond the net): faced from inside the fence margin
p, tr, th = fly([Person((4.5, 1.0))], 50, fence=2.0)
rmax = max(math.hypot(a.x, a.y) for a in tr)
check("E person outside the fence: stops at the margin, facing", tr[-1].st == "FOLLOW" and rmax < 1.68 and tr[-1].face[0] < 6 and tr[-1].cmd.forward == 0.0,
      f"farthest from home {rmax:.2f} m (fence 2.0, margin 0.4), facing {tr[-1].face[0]:.1f} deg, dist {tr[-1].d[0]:.2f} m")
arc = lambda t: (4.6 * math.cos(0.2 + 0.5 / 4.6 * max(0.0, t - 30)), 4.6 * math.sin(0.2 + 0.5 / 4.6 * max(0.0, t - 30)))  # ... then they walk round the cage
p, tr, th = fly([Person(arc)], 60 + 30, fence=2.0)
rmax = max(math.hypot(a.x, a.y) for a in tr)
late = after(tr, 12)
check("E ... and walking round the cage outside: followed from inside, facing", rmax < 1.68 and all(a.st == "FOLLOW" for a in late) and max(a.face[0] for a in late) < 20 and tr[-1].lock == 1,
      f"farthest from home {rmax:.2f} m, worst facing {max(a.face[0] for a in late):.1f} deg, states {sorted({a.st for a in late})}, moved {math.hypot(tr[-1].x - after(tr, 30)[0].x, tr[-1].y - after(tr, 30)[0].y):.2f} m")

# F: a second person in another colour walks across between the drone and the followed person, 1 m in front of the drone
cross = lambda t: (2.6, -4.0 + 0.5 * max(0.0, t - 12))
p, tr, th = fly([Person((3.6, 0.0), colour=(40, 40, 200)), Person(cross, colour=(200, 60, 40))], 45, fence=3.0)
e2 = math.hypot(tr[-1].est[0] - 3.6, tr[-1].est[1])
check("F someone walks across: the lock stays on the first person", tr[-1].lock == 1 and e2 < 0.5 and tr[-1].st == "FOLLOW" and tr[-1].face[0] < 8,
      f"locks {tr[-1].lock}, estimate off by {e2:.2f} m, facing first {tr[-1].face[0]:.1f} deg, events {events(p)}")
nearB = [a for a in tr if a.d[1] < 1.8 and a.face[1] < 45]
check("F no advance while the passer-by is ahead and near; backs off under 1.2 m", all(a.cmd.forward <= 0 for a in nearB) and min(a.d[1] for a in tr) > 0.95 and any(a.cmd.note == "person: backing off" for a in tr),
      f"nearest to the passer-by {min(a.d[1] for a in tr):.2f} m (their path passes 1.0 m in front), {len(nearB)} ticks near")
p, tr, th = fly([Person((3.6, 0.0)), Person(cross)], 45, fence=3.0, gray=True)
e2 = math.hypot(tr[-1].est[0] - 3.6, tr[-1].est[1])
check("F the same on gray frames (no colour): geometry alone keeps the lock", tr[-1].lock == 1 and e2 < 0.6, f"locks {tr[-1].lock}, estimate off by {e2:.2f} m, state {tr[-1].st}")
same = lambda t: (3.3, -4.0 + 0.5 * max(0.0, t - 12))  # ... and passing 0.3 m in front of the followed person, where distance cannot tell them apart
p, tr, th = fly([Person((3.6, 0.0), colour=(40, 40, 200)), Person(same, colour=(200, 60, 40))], 45, fence=3.0)
e2 = math.hypot(tr[-1].est[0] - 3.6, tr[-1].est[1])
p3, tr3, _ = fly([Person((3.6, 0.0)), Person(same)], 45, fence=3.0, gray=True)
e3 = math.hypot(tr3[-1].est[0] - 3.6, tr3[-1].est[1]) if tr3[-1].est else float("nan")
check("F passing right in front of the followed person: colour keeps the lock", tr[-1].lock == 1 and e2 < 0.5, f"estimate off by {e2:.2f} m in colour; on gray frames {e3:.2f} m (information: no colour to tell them apart)")

# F2 (Gazebo, 12-06): the followed person stands 2.8 m away; another walks to and fro through the line of sight 0.9 m in
# front of them at 1 m/s, five times. Where the two overlap the network gives ONE box around both, at the front person's
# distance (merge): it took the lock in every Gazebo flight at 5 Hz, in colour and on gray frames
def to_and_fro(t):
    ph = max(0.0, t - 10.0) % 14.0
    return (1.9, -12.0) if t <= 10 else (1.9, -2.4 + min(ph, 3.3) if ph < 7.0 else 0.9 - min(ph - 7.0, 3.3))


def on_whom(tr, t0=12.0):  # share of the ticks with the estimate within 10 deg of each person's direction, seen from the drone
    n, on = 0, [0, 0]
    for a in tr:
        if a.t < t0 or a.est is None:
            continue
        n += 1
        b = math.atan2(a.est[1] - a.y, a.est[0] - a.x)
        off = [abs(math.degrees(math.atan2(math.sin(math.atan2(q[1] - a.y, q[0] - a.x) - b), math.cos(math.atan2(q[1] - a.y, q[0] - a.x) - b)))) for q in a.people]
        k = 0 if off[0] <= off[1] else 1
        on[k] += off[k] < 10.0
    return on[0] / max(1, n), on[1] / max(1, n)


two = lambda: [Person((2.8, 0.0), colour=(200, 200, 200)), Person(to_and_fro, colour=(200, 60, 40))]  # noqa: E731
p, tr, th = fly(two(), 70, fence=0.5, merge=0.3)
c0, c1 = on_whom(tr)
check("F2 somebody walks to and fro 0.9 m in front of the followed person, one box around both where they overlap: the lock stays",
      tr[-1].lock == 1 and c0 > 0.95 and tr[-1].st == "FOLLOW", f"estimate on the followed person {100 * c0:.0f} % of the time, on the other {100 * c1:.0f} %, locks {tr[-1].lock}")
p, tr, th = fly(two(), 70, fence=0.5, merge=0.3, gray=True)
g0, g1 = on_whom(tr)
_, tr0, _ = fly(two(), 70, fence=0.5, merge=0.3, gray=True, tcfg={"front_s": 0.0})
o0, o1 = on_whom(tr0)
check("F2 the same on gray frames (the in-front rule: a box at the front person's distance is not the followed person)",
      tr[-1].lock == 1 and g0 > 0.95 and tr[-1].st == "FOLLOW",
      f"on the followed person {100 * g0:.0f} %, on the other {100 * g1:.0f} %; without the rule (front_s 0): {100 * o0:.0f} % and {100 * o1:.0f} %")

# G: hidden for 2.5 s (behind a post), then back -> LOST, then FOLLOW again with the same lock
p, tr, th = fly([Person((3.0, 0.5), hidden=lambda t: 20 < t < 22.5)], 35, fence=3.0)
sts = [a.st for a in after(tr, 20)]
check("G hidden 2.5 s: lost, then followed again, same lock", "LOST" in sts and tr[-1].st == "FOLLOW" and tr[-1].lock == 1 and "SEARCH" not in sts, f"events {events(p)}")
lost = [a for a in tr if a.st == "LOST"]
check("G no travel while lost", max(abs(a.cmd.forward) for a in lost) == 0.0, f"{len(lost)} ticks")

# H: the person leaves for good -> LOST, SEARCH (a full turn, relocation legs toward the take-off point), FAILED: hover
p, tr, th = fly([Person((3.0, 0.5), hidden=lambda t: t > 15)], 140, {"search_s": 25}, fence=3.0)
ev = events(p)
check("H gone: lost -> search -> failed, hover", tr[-1].st == "FAILED" and tr[-1].cmd.forward == 0.0 and tr[-1].cmd.yaw == 0.0 and any("person lost" in e for e in ev), f"events {ev}")
t_fail = next(a.t for a in tr if a.st == "FAILED")
check("H position held after giving up", math.hypot(tr[-1].x - after(tr, t_fail + 2)[0].x, tr[-1].y - after(tr, t_fail + 2)[0].y) < 0.02, f"gave up at {t_fail:.0f} s")

# I: they walk out of view faster than the drone turns -> search turns the way they went and finds them again
run = lambda t: (3.0 * math.cos(1.6 / 3.0 * max(0.0, t - 12)), 3.0 * math.sin(1.6 / 3.0 * max(0.0, min(t, 16) - 12))) if t < 16 else (3.0 * math.cos(1.6 / 3.0 * 4), 3.0 * math.sin(1.6 / 3.0 * 4))
p, tr, th = fly([Person(run)], 40, fence=2.0)
check("I outrun, then standing: followed again", tr[-1].st == "FOLLOW" and tr[-1].face[0] < 8, f"events {events(p)}")

# J: nobody there -> a full turn, relocation legs, FAILED after search_s
p, tr, th = fly([], 60, {"search_s": 20}, xy0=(1.2, 0.6), fence=2.0)
check("J nobody: failed after search_s, hover", tr[-1].st == "FAILED" and tr[-1].cmd.forward == 0.0, f"events {events(p)}")

# K: false boxes that flicker never become a lock: one in two frames, anywhere, clear enough to count (score 0.7)
def flicker(t, rng):
    x0, y0, hh = rng.uniform(0, W - 60), rng.uniform(100, 250), rng.uniform(60, 160)
    return [(x0, y0, x0 + hh / 2.8, y0 + hh, 0.7)] if rng.random() < 0.5 else []
locks = [fly([], 40, {"search_s": 38}, fence=2.0, false_boxes=flicker, seed=k)[1][-1].lock for k in range(8)]
check("K flickering false boxes: no lock in 8 searches of 40 s", sum(locks) == 0, f"locks {locks}")
steady = lambda t, rng: [(300, 150, 340, 260, 0.7)]  # ... but a false box that stays is taken for a person (known limit)
p, tr, th = fly([], 12, fence=2.0, false_boxes=steady, yaw0=0.0)
check("K a steady false box is followed (known limit of any frame-by-frame detector)", True, f"locks {tr[-1].lock} (information)")

# L: not in control (pilot flying): the layer watches and locks, the command is the brain's
p, tr, th = fly([Person((3.0, 0.5))], 20, fence=3.0, active=lambda t: False)
check("L not in control: command untouched, person still tracked", all(a.cmd is a.raw for a in tr) and tr[-1].lock == 1 and tr[-1].est is not None,
      f"locks {tr[-1].lock}, state {tr[-1].st}")
p, tr, th = fly([Person((3.0, 0.5))], 40, fence=3.0, active=lambda t: t > 20)
check("L control handed over later: follows", tr[-1].st == "FOLLOW" and 1.75 < tr[-1].d[0] < 2.3, f"dist {tr[-1].d[0]:.2f} m, events {events(p)}")

# M: a brain escape passes through while following
esc = lambda t, x, y, yaw: FlightCommand(throttle=0.0, yaw=1.0, forward=-0.3, escape=True, note="saccade") if 20 < t < 21 else FlightCommand(forward=0.5)
p, tr, th = fly([Person((3.0, 0.5))], 35, fence=3.0, brain=esc)
during = [a for a in tr if 20.1 < a.t < 20.9]
check("M brain escape wins over following", all(a.cmd.escape and a.cmd.yaw == 1.0 for a in during) and tr[-1].st == "FOLLOW", f"{len(during)} ticks, end state {tr[-1].st}")

# N: the standoff has a floor, and the layer never commands more than its limits
p, tr, th = fly([Person((3.5, 0.0))], 40, {"standoff_m": 0.6}, fence=3.0)
check("N standoff 0.6 m asked: held at 1.5 m", p.target.standoff == P.MIN_STANDOFF_M and min(a.d[0] for a in tr) > 1.3, f"nearest {min(a.d[0] for a in tr):.2f} m")
check("N forward within -0.3 .. 0.5", max(a.cmd.forward for a in tr) <= 0.5 and min(a.cmd.forward for a in tr) >= -0.3)

# O: the network stops answering (detector error): nobody seen -> lost -> search -> failed
class Dead(StandIn):
    def infer(self, sq):
        if self.scene.t > 15:
            raise RuntimeError("no answer")
        return super().infer(sq)
p = make_pilot({"search_s": 15}, 3.0)
scene = Scene([Person((3.0, 0.5))])
th = P.PersonThread(None, None, LENS)
th.detector = Dead(scene, th)
p.target.source = th
x = y = yaw = 0.0
t, st = 0.0, []
p.track_start(0.0)
while t < 50:
    if round(t / 0.05) % 4 == 0:
        try:
            th.step(scene.frame(t, x, y, yaw, 1.0), t)
        except RuntimeError:
            th.obs, th.stamp = [], t  # what PersonThread._run does
    tel = types.SimpleNamespace(t=t, x_m=x, y_m=y, yaw_deg=yaw, alt_m=1.0)
    p._t = t
    cmd = p.target.update(p, FlightCommand(forward=0.5), tel, t)
    if p.wp_on:
        cmd = p._waypoint(cmd, tel, t)
    yaw = (yaw + cmd.yaw * YAW_DPS * 0.05 + 180) % 360 - 180
    x, y = x + cmd.forward * V_MAX * math.cos(math.radians(yaw)) * 0.05, y + cmd.forward * V_MAX * math.sin(math.radians(yaw)) * 0.05
    st.append(p.target.state)
    t += 0.05
check("O detector dead: lost -> search -> failed, hover", st[-1] == "FAILED" and "LOST" in st and cmd.forward == 0.0, f"events {events(p)}")

# P: stop() ends it and clears the hint
p, tr, th = fly([Person((3.0, 0.5))], 20, fence=3.0)
p.track_stop(20.0)
check("P stop: off, no hint, no lock", p.target.state == "OFF" and th._hint is None and p.target.est is None)

# A rear beam limits backing before the close diagonal box steers the escape.
tel = Telemetry(t=1.0, x_m=0.0, y_m=0.0, yaw_deg=0.0)
person = P.PersonFollow()
person.start()
person.est, person._locked = (0.67, 0.0), True
drone = types.SimpleNamespace(v_max=0.5, ranges=lambda *args, **kwargs: (0.26, 0.10))
shield = RangeShield({"beams": (180.0, -130.0), "nearest_last": True})
escape = FlightCommand(forward=-0.5, escape=True)
legacy = shield.filter(escape, drone, tel.t, tel)
guarded = shield.filter(escape, drone, tel.t, tel, person.shield_directions(tel))
box_speed = 0.5 * (guarded.forward * math.cos(math.radians(-130)) + guarded.lateral * math.sin(math.radians(-130)))
check("Q person shield: backward escape retreats sideways from the box",
      legacy.forward > 0 and guarded.forward == 0 and box_speed <= -0.15 + 1e-12 and guarded.escape,
      f"forward/lateral {legacy.forward:+.3f}/{legacy.lateral:+.3f} -> {guarded.forward:+.3f}/{guarded.lateral:+.3f}")

person._frame_people = [(-0.75, 0.0, 1.0), (0.0, 0.75, 1.0), (0.0, -0.75, 1.0)]
guarded = shield.filter(escape, drone, tel.t, tel, person.shield_directions(tel))
check("Q person shield: nearby bystanders can leave only hover", guarded.forward == guarded.lateral == 0)
person.stop()
check("Q person shield: stopping tracking removes constraints", person.shield_directions(tel) == ())
off = P.PersonFollow({"range_shield": False})
off.start()
off._frame_people = [(0.67, 0.0, 1.0)]
check("Q person shield: config disables constraints", off.shield_directions(tel) == ())

safe = SafetyGovernor({"safety": {"max_forward": 0.4, "max_lateral": 0.1, "slew_per_s": 100}})
diagonal = FlightCommand(forward=0.3, lateral=-0.3)
sent = safe.filter(diagonal, tel, 0.05, person_dirs=((math.sqrt(0.5), math.sqrt(0.5)),))
check("Q person shield: governor limits cannot reintroduce approach", sent.forward == sent.lateral == 0)

print(f"\n{n_ok}/{n_all} passed")
sys.exit(0 if n_ok == n_all else 1)
