# Person detection and following from the forward camera (2026-12-06)

Status: written, tested offline (closed loop with a stand-in detector, Monte Carlo of 3000 flights, the real network
on the 12-03 recordings, the companion on the Mac with replayed frames) and in Gazebo with the real network in the
loop (169 flights and 360 still frames with rendered people, 12-06 and 12-07). The Gazebo flights found five
defects of the follow layer and one of the range shield with people, all fixed and flown again there; what is open is under "What is left". The layer is
meant for one person in the camera's view (decision of 12-07). The Pi's time per frame was measured on 12-07
beside the running companion: 110 ms at 320 (see "On the Pi"). **Not flown, and switched off on the Pi.** Branch
`feat/person-follow`.

## What it does

The console's TRACK mode can follow a person in place of an ArUco marker (hw config `person.enabled`). The drone
searches by turning, locks onto a person, turns to face them and keeps `standoff_m` (2.0 m, never under 1.5 m) away.
It stays inside the geofence: a person outside the cage is faced from the fence margin. It never takes off or lands,
and the brain's escapes, the fence turn, the range shield and the governor still apply.

| Part | File |
|---|---|
| Lens model, detector, windows, distance rules, the follow layer | `ecps295/ecps_person.py` |
| Offline scene, stand-in detector, closed loop | `ecps295/person_sim.py` |
| Tests | `ecps295/scripts/person_follow_test.py` (68 checks, no model file), `person_detect_test.py` (19 checks, needs the model file) |
| Companion, console link, console page | `ecps_companion.py`, `console_link.py`, `web/js/app.js`, `web/js/eyes.js` |
| Full-resolution frame log | `deploy/orangepi/companion/frame_log.py` (hw config `frame_log`) |

## The lens

Distance comes from angles (body height over the angle it spans), so the lens must be known. Nobody had measured
it: the marker config says 70 deg, the Gazebo camera is 120 deg. `lens_from_turns.py` measures it from the drone's own
yaw turns: a far scene shifts by dr/dtheta pixels per radian of yaw, and for r = f tan(k theta) / k that is
f + (k^2 / f) r^2.

![Image shift per degree of yaw against the distance from the image centre, with the fitted lens](figures/fig1_lens.png)

*Image shift per degree of yaw in 11 vertical strips of the 192 px frame: one small dot per turn, large dots the
medians. Black: the fitted lens. Orange: what the 70 deg of the marker config and the 120 deg Gazebo camera would give.*

43 turns of the 12-03 flights (1892 deg of yaw): **f = 0.32 x image width, k = 0.79, 129 deg across, 109 deg up-down.**
The image shift at the centre is 1.00 px per deg in the 192 px frame, and 1.9 px per deg at 72 px from the centre.

Consequences:

- With the 70 deg in `marker.hfov_deg` a distance reads 2.2 times too far. Marker TRACK was never flown on the real
  drone; `companion.yaml` now says so at that line. The fix there is K / dist from a checkerboard.
- The cage-net detector's `scale_m` 0.0357 with f = 0.32 puts the mesh at 11 cm.
- The camera's pitch (12 deg in the config) is not measured. The body-height rule hardly depends on it.

## The detector

NanoDet-Plus-m (Apache-2.0 code and weights, 4.8 MB ONNX, runs in `cv2.dnn`, which the Pi already has). Ultralytics
YOLO is AGPL-3.0 and was not used. OpenCV 5 moved HOG out of the main package, and the A733's NPU has no Python
driver on the mainline kernel. The model file is not in the repository: see `deploy/orangepi/README.md`.

A person 6 m away is 58 px tall in the 640x480 frame; shrinking the whole frame to the 320 input would leave 29. The
detector therefore looks through windows: the whole frame and three 240 px windows along the horizon in turn while
searching; a window twice the expected person's height while following, with the whole frame every third frame
(every second while somebody else is near).

The network runs in a child process on the A55 cores (`person.process`), so it never holds the control loop's
interpreter lock. The child says "ready" after loading; a dead child is restarted.

Time per window on the Mac: 21 ms (320), 33 ms (416). **On the Pi: not measured.** The published figure for a
Cortex-A55 board is about 310 ms for a 416 input, which scales to about 190 ms (5 Hz) at 320. Whether the Pi reaches
that next to the brain and the other threads is the open question.

## The real network on the 12-03 recordings

`eval_recordings.py`: the console recordings (192x144, gray, 10 Hz) scaled up to 640x480, every second frame, with
the follow layer running on the recorded poses. This is a harder picture than the camera's own: the pilot stands
3 to 5 m away outside the net and is about 28 px tall before scaling, and there is no colour.

| | 320 input | 416 input |
|---|---|---|
| Frames with a box, 154024 / 154358 (the pilot is in view part of the time) | 19 % / 17 % | 11 % / 15 % |
| Locks of 10 or more matched frames | 5 | 2 |
| Longest lock | 12 s | 8 s |
| Spread of the person's map position inside a lock (median over locks) | 0.23 m | 0.30 m |
| Where the locked person stood, from the take-off point | 4.2 to 5.1 m | 4.3 to 4.7 m |

Every locked box was on the pilot (contact sheet checked by eye; the sheet is not in the repository). The cage is
6.1 m square, so 4.2 to 5.1 m from the take-off point is outside the net, where the pilot stood. A map position that
stays within 0.23 m while the drone turns and moves checks detection, lens, distance rule and pose timing together.

On these upscaled frames the 320 model is not worse than the 416 one. The comparison that counts needs the
camera's own frames: `frame_log` records them on the next flight.

False alarms were not measured: the recordings have no labels (153427 has a box in 2 of 516 frames, not looked
at). The lock rule (4 sightings in 2 s at one place) kept every lock on the pilot. A proper rate needs flight frames
at full resolution.

## The follow layer in the closed loop

`person_follow_test.py`, 68 of 68. Selected results (5 Hz detector, 0.15 s delay, 10 % misses):

| Case | Result |
|---|---|
| Person standing 3.3 m away | found, held at 2.11 m, facing within 1 deg |
| Person 7 m away | found through the horizon windows |
| Walking around the drone | followed all the way; facing error 0.9 deg mean with the lead term, 6.7 deg without |
| Walking up to the drone | drone backs off; nearest 0.72 m (it backs off at about 0.15 m/s, a person walks faster) |
| Person outside the fence | faced from the margin, 1.47 m from the take-off point (fence 2.0 m, margin 0.4 m) |
| Somebody walks across in front | lock stays; no advance while they are ahead |
| Somebody walks to and fro 0.9 m in front of the followed person, one box around both where they overlap | lock stays, 99 % of the time on the followed person (gray frames without the rule for a person in front: 19 %) |
| Walking right up to the drone at 1.2 m/s, stopping 0.5 m from it | the drone keeps facing them, at 5 Hz and at 3 Hz (before the Gazebo fix it turned its back) |
| Hidden for 2.5 s | lost, then the same lock again |
| Gone | lost, search, failed, hover |
| Flickering false boxes | no lock in 8 searches of 40 s |
| A steady false box | followed (limit of any frame-by-frame detector) |

## Monte Carlo: how good must the detector be

`sim/logic_mc.py`: 15 arms of 200 flights of 90 s (people walking outside the cage, inside it, straight at the
drone, and two people at once), stand-in detector. Written and first run by a worker (Claude Opus 5.5); it found
five defects in the first version of the layer, which were then fixed (`sim/logic_mc_before.md` against
`sim/logic_mc.md`; the numbers below are a rerun with the changes that the Gazebo section led to: the feet rule, the
rule for a person in front, the prediction that stops short of the drone. The table before them is
`sim/logic_mc_height_rule.md`):

1. A whole frame in which a near person was missed erased the memory of them.
2. A box cut by the frame or window edges had no distance and did not count as "somebody ahead".
3. The window around the followed person was sized for a stale distance, cut their box, and the estimate froze.
4. The remembered distance of a bystander was not corrected for the drone's own advance.
5. Search legs and the search turn ignored people nearby.

Fixes: everybody seen near is kept at their place on the map for 2 s, as a circle that grows with the sighting's
age; a cut box counts at the farthest distance its visible part allows; a window that cuts a box is followed by a
whole frame; the rule applies in every state and stops search legs.

![Advances on a near person and time on the right person against the detector's rate, first and final version](figures/fig2_detector_rate.png)

*Logic Monte Carlo, 200 flights of 90 s per bar, stand-in detector with 10 % misses. Left: flights in which the drone
flew forward with a person within 1.5 m and 45 deg of the nose. Right: share of the time after the first lock with the
estimate within 0.7 m of the person first locked on.*

| Detector | Flights with an advance on a person within 1.5 m ahead, first version | final | Time on the right person, final |
|---|---|---|---|
| 5 Hz, 0.15 s delay | 11.5 % | 2.0 % | 95.9 % |
| 3 Hz, 0.3 s | 20.5 % | 5.0 % | 88.9 % |
| 2 Hz, 0.5 s | 28.0 % | 0.5 % | 72.5 % |
| 1 Hz, 0.8 s | never locked | 0 % | 47.1 % |
| 5 Hz, 30 % misses | 17.5 % | 4.5 % | 90.5 % |
| 5 Hz, box jitter 8 % | 18.0 % | 4.5 % | 90.6 % |
| 5 Hz, lens f 15 % too long | 20.0 % | 6.0 % | 93.1 % |

"Final" is the code of 12-07 (after the Gazebo flights). Against the code of 12-06 the same 3000 flights differ by at
most 1.3 points on the right person; flights with an advance, summed over the 15 arms: 104 before, 94 now.

**Most of these advances need a second person.** Of the 200 flights of an arm, 151 have one person and 49 have two.
Flights with an advance, one person / two people: 5 Hz 1 / 3, 3 Hz 0 / 10, 30 % misses 2 / 7, jitter 8 % 2 / 7, lens
15 % long 5 / 7. With one person in the scene the 3 Hz detector advanced on nobody in 151 flights.

- **The detector needs 3 Hz or more.** Below 2.5 Hz (`slow_s` 0.4 s per frame) the final layer only turns to people
  and backs off; it does not fly toward anyone. That is why 2 Hz and 1 Hz show almost no advance.
- The 4 remaining baseline flights: one with one person (4 ticks, 0.2 s, with the person at 1.29 m), and three of
  the 49 flights with two people. In two of those the second person walked into the drone from behind, out of the
  camera's view (the scene lets people walk through the drone's place), and came out 0.1 m to 0.2 m in front of the
  nose; in the third they stepped inside 1.5 m between two frames (0.25 s). Which of the two-people flights show
  it changes from version to version: it hangs on the frame in which the second person is first seen. With one
  person there is 1 flight in 151, in every version.
- A lens focal length 15 % too long makes the body-height rule read people 15 % far: 13.5 % of the flights with
  that rule alone. With the feet rule of the Gazebo section it is 6.0 %: the camera is pitched 12 deg down, the
  feet of a near person are close to the image centre, and a scale error moves them little. The measured focal
  length has a residual of a few per cent; the pitch is still open.
- The drone never left the fence in 3000 flights: farthest 1.71 m from the take-off point (fence 2.0 m).
- With two people, the lock ended on the wrong one in 4 of 49 flights in colour and 9 of 49 on gray frames
  (15 of 49 on gray frames before the rule for a person in front).
- A person who walks into the drone is not avoided: backing off at 0.15 m/s cannot outrun a walker. The standoff
  holds only for people who stand or walk slowly.

The stand-in's errors are independent draws. A real detector's misses come in runs (pose, light), so these
percentages are a floor, not a forecast.

## Gazebo: the real network in the closed loop

Run on the simulation PC on 12-06, after the first commit of this study. Files: `gazebo/` in this folder (job
lists, tables, figures), `ecps295/person_gz.py`, `ecps295/person_scn.py`, `ecps295/gazebo/gen_person_world.py`,
`person_mover.py`, `person_static.py`, `person_static_eval.py`, `ecps295/scripts/person/`.

**Results in short** (169 flights, 166 with people):

- Locked in 166 of 166 flights, always first on the person of the scenario. A standing person is faced within 0.3 deg
  and kept at the standoff by the layer's own reading; a person walking past at 1 m/s is followed 85 % to 92 % of the
  time at 5 Hz, 62 % at 3 Hz.
- **No forward command from the person layer with a person within 1.5 m ahead, in any flight.** In 3 of the 12
  forced-escape flights before the change of 12-07 b the range shield, which acts after the layer, moved the drone
  toward the person for 0.05 s, 0.1 s and 0.95 s at up to 0.08 m/s, backing off a box behind the drone. People are
  constraints of the shield now: in the 23 forced-escape and approach flights since, no velocity toward a person
  (one tick with forward +0.04 had lateral +0.13 away from them). No lock in three flights with nobody there. No
  contact with the nets or the boxes.
- Distance: a 1.9 m person reads 11 % to 21 % near, a 1.2 m person 31 % to 42 % far by body height. The feet rule,
  added for this, brings the short person to 1 % to 4 % near on still frames and 11 % to 15 % near in flight.
- **Defect 1, fixed:** somebody who walked across 0.9 m in front of the followed person took the lock, in 6 of 6
  flights at 5 Hz. After the fix: 10 flights, 110 crossings, the lock stayed.
- **Defect 2, fixed:** a person who walked up to the drone and stopped: the drone turned its back on them in 7 of 13
  flights. After the fix: not in 5 of 6 flights; in the sixth the brain's escapes turned it away.
- **Defect 3, fixed on 12-07:** after an escape of the brain had turned the camera off a person 0.6 m away, the
  layer read the box cut by the frame's edge as the person's place, 10 deg at the median and up to 27 deg toward the
  middle, and turned the wrong way or stopped short of them. After the fix: 12 forced escapes, the drone faced the
  person again within 1.7 s after every one (before: 8.0 s at worst, over 1.7 s after 7 of 12).
- **Defects 4 and 5, fixed on 12-07:** a person walking off fast from 0.6 m was lost in 12 of 27 walk-offs (the
  distance reading steps past the gate), and a person matched again after an escape kept a stale distance and was
  lost again. After the fixes: 35 of 35 walk-offs kept (arms m and q).
- **Open:** the brain's escapes turn the drone away from a person standing close (pilot stack, left as it is for
  now); a person coming from behind is not seen. With two people in view, after a
  search the layer follows whoever it finds first (4 of 10 `pair` flights ended on the other person): outside the
  intended use.

![Per scenario: time on the person first locked on, and the nearest the drone came to anybody](figures/fig4_gz_flights.png)

*One point per flight. Filled: the first batch (the code as committed). Hollow: after the fixes (the final code of
12-06 and the code of 12-07; the forced-escape flights are not in the figure). `cross` at 5 Hz moves
from 26 % to over 99 %; the hollow point at 42 % in `pair` is a lock on the other person after a search. The nearest
distances of the approach scenarios (0.6 m) are set by the script: the person walks up to there.*

### Setup

- **World**: `cage20` (the 6.1 m cage, nets at 3.05 m from the centre, four groups of boxes) with four people added.
  They are static models that `person_mover.py` puts in place about 40 times a second through Gazebo's `set_pose`
  service, on the path of the scenario (`person_scn.py`). They slide: the meshes have no walking motion.
- **People**: three models from Gazebo Fuel (OpenRobotics, CC0: Standing person, Walking person, Casual female),
  79.5 MB, on the simulation PC only (`~/sim/person/models`), not in the repository. Rendered body heights, from
  the detector's own readings at 5 to 8 m: 1.93 m, 1.91 m and 1.69 m. A fourth person is the 1.69 m model at scale
  0.72: 1.22 m, a child's height.
- **Camera**: the drone model's 640x480 wide-angle camera, 120 deg equidistant, pitched 12 deg down. The layer is
  given this lens (`f_frac` 0.4775, `k` near 0). The flights therefore test the lens model and the distance rules,
  not the real camera's calibration.
- **Detector**: the same NanoDet-Plus-m 320 file on the camera frames, through the companion's own `PersonThread`
  (windows, hints) and `PersonFollow` in the pilot's target slot. This PC needs 12 to 15 ms per window, the Pi
  an estimated 200 to 500 ms, so the frame rate and the delay from a frame to its answer are set per arm: 5 Hz with
  0.15 s, 3 Hz with 0.30 s, 2 Hz with 0.45 s.
- **Clock**: two flights side by side ran at 0.93 of real time, three at 0.69. The detector's pace, its delay, the
  frame stamps and the layer's clock are counted in simulated time (`SimClock` in `person_gz.py`), like the brain
  (`ECPS_SIMCLOCK=1`). The first batch, paced by the wall clock, was stopped and is not used.
- **Flight**: MiniFly brain `s7_w2map`, patrol at 0.5 m/s with the fence turn and position hold, the settings of the
  net study. TRACK starts 6 s into the patrol; a flight lasts 90 to 110 s.
- **Truth**: where the mover put each person, and Gazebo's pose of the drone. Distances are from the drone's centre;
  the camera is 0.09 m ahead of it.
- **Not in the simulation**: the front ToF does not see the people (it is computed from the layout's boxes), so the
  range shield plays no part in keeping off them. Motion blur, rolling shutter, the real lens and the real light are
  not modelled either.

| Scenario | Who | What happens |
|---|---|---|
| `stand_in` | 1.93 m | stands 2.8 m from the centre, inside the cage, behind the drone |
| `stand_f` | 1.69 m | stands 3.5 m away, outside the net |
| `stand_short` | 1.22 m | stands 2.8 m away, inside |
| `stand_out` | 1.93 m | stands 4.5 m away, outside the net |
| `stand_far` | 1.93 m | stands 6.5 m away |
| `orbit_in` | 1.91 m | walks around the drone at 2.7 m, 0.6 m/s, one and a half turns |
| `orbit_out` | 1.91 m | walks around the cage at 4.2 m, 0.8 m/s |
| `walk_by` | 1.91 m | walks back and forth along the east side at 1.0 m/s |
| `leave` | 1.93 m | stands 4 m away, then walks off for good |
| `approach_slow`, `approach_fast` | 1.93 m | walks up to 0.6 m from the drone at 0.5 or 1.0 m/s, stays 5 s, walks back; twice |
| `approach_short` | 1.22 m | the same at 0.8 m/s, once |
| `cross` | 1.93 m + 1.69 m | the second person comes from 12 m away and walks through between the drone and the first, again and again |
| `pair` | 1.93 m + 1.69 m | two people 1.3 m apart outside the net; the first walks around the corner and back |
| `behind` | 1.93 m + 1.69 m | while the drone faces the first, the second walks up to it from behind |

**First batch, the code as committed**: 5 Hz / 0.15 s (every scenario, two flights each), 3 Hz / 0.30 s (every
scenario, one flight), 2 Hz / 0.45 s (six scenarios), and at 5 Hz: gray frames (`cross`, `pair`), the body-height
rule alone (the two scenarios with the 1.22 m person), the detector in the child process (`stand_in`, `walk_by`).
Three more flights of 120 s have nobody in the world (`cage20`, a world with low boxes, a flat world). 60 flights.

**After it**: 7 flights to find out why the lock went to a person who crossed in front (every box recorded; the
colour weight doubled), 16 flights with the rule for a person in front alone (arms `f5`, `fg`, `f3`), and 19 flights
with the final code (`k5`, `kg`, `k3`): the two-people and the approach scenarios again, and one flight each of six
one-person scenarios against regressions.

**12-07**: 28 flights (list `v4`), then 23 (list `v5`, arm `m`: people in the range shield and the walk-off
re-anchor) and 16 (list `v6`, arm `q`: and the re-anchor after an occlusion); see "12-07 b and c". 12 with a forced escape (scenario `approach_kick`: `approach_fast`, and each
time the person comes within 1.7 m the harness replaces the pilot's command by an escape at the full yaw rate for
2.0 s, to the right the first time and to the left the second), 3 Hz and 5 Hz, three flights each with the code of
12-06 (`o3`, `o5`) and with the code of 12-07 (`n3`, `n5`). And 16 flights with the code of 12-07 against
regressions: the approach scenarios, `cross`, `walk_by`, `orbit_in`, `stand_in`, `stand_short`, `pair`, `leave`,
`behind`.

169 flights, two or three at a time; all 169 gave a result. Tables per arm: `python3 gazebo/tables.py`; one row per flight:
`gazebo/flights.csv`; the job lists: `gazebo/lists/`. The sections "One person" and "People who come close" are the
first batch; what the later flights changed is in the two sections after them.

### Validity

- Real-time factor in flight: median 0.92, from 0.67 to 0.98 (six flights of the last batch ran at 0.68 to 0.75;
  the pacing is in simulated time, see "Clock").
- Frame interval in simulated time: 0.200 s, 0.333 s and 0.500 s (medians), and a frame was 0.19 s, 0.33 s and
  0.49 s old when the layer used it.
- A step that looks through two windows (a window that cut a box is followed by the whole frame) takes two delays,
  as it will on the Pi. In the 3 Hz arm the 95th percentile of the frame interval is 0.67 s.
- The mover sent 403539 poses, none failed. The detector raised no error.
- No contact with the nets or the boxes in 169 flights. EKF position error at most 0.27 m. The drone hovers with
  0.2 m between its prop tips and the nearest box in most scenarios; the smallest gap was 0.07 m in the first 102
  flights and 3 mm in one forced-escape flight with the code of 12-06 (the brain's own escapes, backward, after the
  forced one).
- Farthest from the take-off point: 2.03 m in the first batch and 2.18 m in the last (geofence 2.0 m, nets at
  3.05 m), both in an escape of the brain, backward at 0.5 m/s. The person layer passes the brain's escapes through
  unchanged.

### Still frames: detection and distance

No flight: the drone model hangs 1.0 m up in the same world, nose north, and each of the four people is put at 10
distances, 3 bearings (-25, 0, 25 deg) and 3 poses (facing the drone, side view, back view): 360 frames
(`scripts/person/still.sh`, table `gazebo/static_c20.csv`). In 75 frames the pose service's answer came late; their
bearing error is the same as in the others (0.5 deg against 0.6 deg median), so all 360 are used.

| | Whole frame | Horizon window | Window around the hint |
|---|---|---|---|
| Person found, 1 m to 6 m | 252 of 252 | 250 of 252 (both misses at 1 m) | 252 of 252 |
| Person found, 7 m and 8 m | 68 of 72 | 72 of 72 | 72 of 72 |
| Boxes in the frame with nobody in it | 0 | 0 | 0 |
| Bearing error (median), 1 m / 3 m / 8 m | 1.7 / 0.7 / 0.2 deg | 3.6 / 0.8 / 0.3 deg | 1.7 / 0.7 / 0.3 deg |

![Distance read against the true distance for four body heights](figures/fig3_gz_static_range.png)

*Distance read by the layer (window around the hint) against the true distance from the camera, median of 9 frames
per point. The layer assumes a body height of 1.7 m.*

- **The body-height rule reads by the ratio of the heights.** The 1.69 m person is read within 3 % from 1.5 m to
  8 m (5 % near at 1 m). The 1.91 m and 1.93 m people are read 11 % to 21 % near (1.7 / 1.92 is 11 % near; the rest
  is the box, which is taller than the body). Near is the safe side.
- **The 1.22 m person is read 31 % to 42 % far by body height**: at a true 1.5 m the drone would believe 2.0 m.
  This was the reason for the feet rule.
- **The feet rule** (new, `feet_deg` 12): where the box's lower edge is in the picture and below the horizon, the
  distance is also the camera's height over the ground divided by the tangent of the angle down to the feet. The
  layer takes it when it reads more than 7 % nearer than the body height does, never when it reads farther. With it
  the 1.22 m person is read 1 % to 4 % near up to 4 m. From 5 m on the feet are less than 12 deg under the horizon,
  the rule is off, and the reading is 40 % far again: far from the standoff, and it corrects itself on the way in.
- The feet rule was the reading in 97 of the 360 frames, body height in 261, box width in 2 (a box cut at the top
  and the bottom).
- Pose matters little: the 1.69 m person facing the camera reads 5 % near, in side and back view 1 % far.

### One person

5 Hz / 0.15 s, two flights per scenario. The layer locked in all 57 flights with people (99 of 99 over all batches),
always on the person of the scenario first. "On the person": the estimate's direction from the drone is within 10 deg of the person's
(`person_scn.score_identity`), as a share of the ticks after the first lock.

| Scenario | Lock after | On the person | True distance kept (median) | Facing error (median) | Distance read |
|---|---|---|---|---|---|
| `stand_in` (1.93 m) | 3.6 s / 4.2 s | 100 % / 100 % | 2.76 m / 2.77 m | 0.1 deg | 22 % near |
| `stand_f` (1.69 m) | 6.2 s / 5.4 s | 100 % / 100 % | 2.29 m / 2.29 m | 0.3 deg | 10 % near |
| `stand_short` (1.22 m) | 4.3 s / 2.8 s | 100 % / 100 % | 2.15 m / 2.21 m | 0.1 deg | 12 % near |
| `stand_out` (1.93 m, 4.5 m) | 7.3 s / 6.3 s | 100 % / 100 % | 3.22 m / 3.15 m | 0.2 deg | 21 % near |
| `stand_far` (1.93 m, 6.5 m) | 0.5 s / 4.2 s | 100 % / 100 % | 5.04 m / 4.98 m | 0.1 deg / 0.2 deg | 18 % near |
| `orbit_in` (0.6 m/s) | 1.0 s / 2.0 s | 97 % / 97 % | 2.49 m / 2.44 m | 0.8 deg | 14 % near |
| `orbit_out` (0.8 m/s) | 1.2 s / 1.0 s | 100 % / 100 % | 3.68 m / 3.92 m | 0.7 deg / 1.3 deg | 17 % near |
| `walk_by` (1.0 m/s) | 2.6 s / 2.8 s | 85 % / 92 % | 2.70 m / 2.73 m | 3.1 deg / 3.6 deg | 17 % near |

- **Found.** With the person within 55 deg of the nose and 9 m, the detector had a box on them in 13119 of 13252
  frames at 5 Hz (99.0 %), 3904 of 4005 at 3 Hz and 1076 of 1126 at 2 Hz. The person 6.5 m away was locked through
  the horizon windows.
- **Faced.** A standing person is faced within 0.3 deg, a person walking around the drone within 1.3 deg, a person
  walking past at 1.0 m/s within 3.6 deg (median).
- **Distance.** The layer holds its own reading at the 2.0 m standoff plus the 0.2 m dead band. The 1.93 m model
  reads 22 % near (the layer assumes 1.7 m), so the true distance kept is 2.76 m. The 1.69 m model is kept at 2.29 m.
  Too far, never too near: the safe side.
- **Outside the net.** A person 4.5 m from the centre is faced from at most 1.56 m out (fence 2.0 m, margin 0.4 m),
  3.2 m from them. With a person walking around the cage at 4.2 m the drone stays within 1.71 m of the take-off
  point.
- **`leave`.** The person walks off at 1.2 m/s. The lock holds until they are 11 m away, then LOST, then SEARCH with
  legs back to the centre: the same in three flights.
- **The brain's escapes.** After TRACK starts the brain escaped 36 times in the 60 flights: never with a person
  standing within 4.5 m or walking around the drone inside the cage, 1 to 5 times per flight in `walk_by`,
  `orbit_out` and the approach scenarios. An escape lasts 1.6 s (median, the longest 8.5 s), turns the drone away or
  backs it up, and the layer passes it through; afterwards the layer turns the drone back. In the two `walk_by`
  flights at 5 Hz, 39 % and 18 % of the ticks off the person fall within 3 s of an escape.

Detector rate, one flight per scenario at 3 Hz and six scenarios at 2 Hz:

| | 5 Hz / 0.15 s | 3 Hz / 0.30 s | 2 Hz / 0.45 s |
|---|---|---|---|
| Lock after (median over the flights) | 3.4 s | 4.0 s | 5.5 s |
| `stand_in`: true distance kept | 2.76 m | 2.77 m | 3.94 m (no advance) |
| `orbit_in`: on the person / facing error | 97 % / 0.8 deg | 95 % / 1.0 deg | 72 % / 1.3 deg |
| `walk_by`: on the person / facing error | 85 %, 92 % / 3.1 deg, 3.6 deg | 62 % / 7.0 deg | 44 % / 10.6 deg |

- **2 Hz: the slow-detector rule works as written.** The frame interval is over `slow_s` (0.4 s) all the time: the
  drone turns to the person and backs off from people, and never flies toward anyone. In `stand_in` it stays where
  the lock found it, 3.94 m away, facing within 0.5 deg.
- **3 Hz is the edge.** A two-window step makes one interval 0.67 s, the smoothed interval passes 0.4 s, and the rule
  holds the drone for about two frames: 9 % to 21 % of the time after the lock in the fifteen 3 Hz flights. The
  following still works (standing people are kept at the same distance as at 5 Hz), with more lag on a walker.

### People who come close

The person walks at the drone until 0.6 m from its centre, stays 5 s and walks back (the script decides the 0.6 m,
not the drone). What counts is what the drone commands meanwhile.

| | Flights | Forward command with a person within 1.5 m and 45 deg of the nose | Backing off, per flight | Nearest |
|---|---|---|---|---|
| `approach_slow`, `approach_fast`, `approach_short`, 5 Hz | 6 | 0 s | 1.8 s to 9.1 s | 0.60 m |
| the same, 3 Hz | 3 | 0 s | 2.0 s to 7.5 s | 0.43 m, 0.50 m, 0.60 m |
| `approach_fast`, 2 Hz | 1 | 0 s | 3.7 s | 0.54 m |
| `behind` (from behind, not in view), all rates | 4 | 0 s | 0 s | 0.57 m to 0.60 m |

- **No forward command toward a near person in any of the 57 flights, nor in the 42 after them** (Monte Carlo with
  the stand-in detector: 1 %
  of the flights at 5 Hz, 6.5 % at 3 Hz).
- The drone backs off as soon as the person is read inside 1.2 m. It does so at 0.15 m/s; the person arrives at
  0.5 to 1.0 m/s and gets to 0.6 m every time. As in the Monte Carlo: the drone does not get out of a walker's way.
- **0.43 m, the one flight of the first 102 under the 0.45 m that count as a touch** (3 Hz, `approach_fast`, second
  approach): an escape of the brain had turned the drone 90 deg away while the person walked up; the camera no longer
  saw them, and the drone drifted 0.17 m toward them while turning back at full yaw rate. No forward command was
  involved.
- **Not seen in these numbers: in 7 of 13 approach flights the drone turned away from the person standing in front
  of it.** See "A person who walks up to the drone and stops" below.
- **From behind nothing happens**: the person reaches 0.6 m and stays 6 s there, the drone keeps facing the other
  person. One forward camera cannot do more; the rear ToF is not in this simulation.

### Two people: the lock went to the person who walked in front

`cross`: the followed person stands 2.8 m from the drone; a second person walks through the line of sight 0.9 m in
front of them at 1 m/s, eleven times in a flight. First batch (the code as committed):

| `cross`, first batch | Flights | Estimate on the followed person | On the person who crossed |
|---|---|---|---|
| 5 Hz, colour | 3 | 26 %, 26 %, 32 % | 72 %, 72 %, 67 % |
| 5 Hz, gray frames | 1 | 31 % | 64 % |
| 5 Hz, colour weight in the match doubled | 2 | 26 %, 54 % | 70 %, 44 % |
| 3 Hz | 1 | 99.6 % | 0.4 % |
| 2 Hz | 1 | 99.6 % | 0.4 % |

At 5 Hz the lock went over to the crossing person in 6 of 6 flights, within the first five crossings, and stayed.
The Monte Carlo and the offline tests had not shown this (4 of 49 wrong at the end): their stand-in detector gives
one box per person.

**Why.** Recorded with every box of every frame (`obs` in the frame log): where the two people overlap in the
picture the network gives **one box around both**. Its distance is the front person's (the box is as tall as the
nearer body), its direction is between the two, and its colour is a mix: 0.47 to 0.52 of the followed person's
signature, where the other person alone has 0.16 and the limit is 0.25. Two such frames in a row at 5 Hz passed the
distance gate, which opens toward the drone for a box with the right colour, and the estimate moved 0.9 m forward,
onto the crosser. When the box split, the nearer of the two matched better. At 3 Hz and 2 Hz the crosser is in
front for one frame or none, and the gate held. Doubling the colour weight did not help: the merged box has enough
of the colour.

**The rule for a person in front** (`front_s` 1.5 s, `front_deg` 30, `front_gate` 0.12, `front_sim` 0.75): somebody
else seen within 30 deg of the followed person's direction and clearly nearer than them is "in front" for 1.5 s.
Meanwhile a box whose distance is closer to that person's last reading than to the followed person's last reading
is not taken for the followed person, unless its colour is clearly theirs (0.75 or more). The test is between two
readings. A first form, a one-sided gate against the estimate, let the far readings in and kept the near ones out,
and the estimate walked away from the person by itself; the offline scene showed that before any flight. The offline
scene now makes merged boxes (`Scene(merge=...)`), and the case is a check of `person_follow_test.py`.

| `cross`, with the rule | Flights | Estimate on the followed person | On the person who crossed |
|---|---|---|---|
| 5 Hz, colour | 6 | 99.4 % to 99.7 % | 0.3 % to 0.6 % |
| 5 Hz, gray frames | 2 | 99.3 %, 99.6 % | 0.5 %, 0.4 % |
| 3 Hz | 2 | 99.8 %, 99.8 % | 0.2 %, 0.2 % |

Ten flights, 110 crossings, one lock per flight from start to end. Five of the flights had the rule alone (arms
`f5`, `fg`, `f3`), five the final code (`k5`, `kg`, `k3`). The followed person was kept at 2.65 m to 2.81 m as in
`stand_in`; no forward command while the crosser was within 1.5 m.

`pair`: two people stand 1.3 m apart outside the net; the followed one walks around the cage corner and back, and is
hidden on the way for several seconds.

| `pair` | Flights | Lock kept all the way | Searched, then locked on the followed person again | Searched, then locked on the other person |
|---|---|---|---|---|
| First batch (5 Hz, 3 Hz, gray, colour weight doubled) | 6 | 1 | 2 | 3 |
| With the rule for a person in front alone | 2 | 1 | 1 | 0 |
| Final code | 2 | 0 | 1 | 1 |

- No flight went over to the other person while following: the 1.3 m between the two is enough for the gates.
- In 8 of 10 flights the followed person was not matched for more than 5.2 s (`lost_s` + `reacquire_s`), and the
  layer searched. **A search starts from nothing**: it locks on the first person it confirms, and the other person
  stood about 3.4 m from the drone the whole time. 4 of the 8 searches ended on them.
- This is how the layer is written, not a gate that failed, and the fixes of this section do not change it. The
  colour signature would tell the two apart (0.16 against 0.8 to 1.0 here). A rule such as "for some time after a
  loss, do not lock on somebody whose colour is clearly another's" is possible; what the drone should do when the
  followed person has left for good is a decision to take first. Not changed.

### A person who walks up to the drone and stops: the drone turned away

Found while reading the approach flights tick by tick, not by a pass / fail number: in `approach_short` at 5 Hz the
person stopped 0.6 m in front of the drone, and one second later the drone turned at the full yaw rate until its back
was to them, lost them, and searched.

| Approach flights | Flights | Nose more than 45 deg off the person while they were within 1 m | of them: the layer itself at full yaw rate | More than one lock in the flight |
|---|---|---|---|---|
| Before (first batch, and the two flights with the in-front rule alone) | 13 | 7 flights, 1.2 s to 6.0 s | 5 flights | 10 flights |
| Final code, 5 Hz | 4 | 0 | 0 | 0 |
| Final code, 3 Hz | 2 | 1 flight, 5.3 s | 1 flight, 0.45 s | 1 flight |

**Why.** The estimate carries the person's walking speed, 0.8 to 1.0 m/s toward the drone. They stop. At under 1 m
the distance rules take turns (feet 0.58 m, box width 0.81 m, true 0.67 m), the readings fall outside the gate
around a prediction that keeps walking, and nothing matches any more. The prediction walks on **through the drone's
own place** and comes out behind it; the layer turns the drone to face it. The offline scene shows the same once a
person walks up at 0.8 to 1.2 m/s and stops 0.5 m away: turned away for 13 s to 25 s in 24 of 32 flights.

**The fix**, three parts in `ecps_person.py`:

1. The prediction stops `min_range` (0.4 m) short of the drone on its way (`_coast`).
2. When it stops there, the estimate is put there and its speed is set to zero (`update`): the lead term and the
   detector's window no longer run after a person who is not walking.
3. The distance gate reaches back to the place of the last match (`_match`): a person may have stopped anywhere
   between there and the prediction.

Offline: 0 s turned away in 32 of 32 flights, and two checks in `person_follow_test.py` (5 Hz and 3 Hz). Gazebo, final
code: in 5 of 6 approach flights the nose stayed on the person the whole time they were near, with one lock from
start to end, and the drone backed off for 5.0 s to 9.1 s per flight (before: 1.8 s to 9.1 s).

**What is left** (3 Hz, `approach_fast`, the sixth flight; status of 12-07 at the end of each item):

- **The brain's escapes turn the drone away from a person standing close.** Left as it is for now (decision of
  12-07). In this flight two escapes fell on the
  second approach: 3.55 s of the 8.85 s with the person within 1 m, one of them backward at 0.5 m/s, which took the
  drone to 2.18 m from the take-off point (geofence 2.0 m, nets at 3.05 m). The person layer passes escapes through
  unchanged, by design: they are the brain's protection against walls. Whether an escape may turn the camera off a
  person 0.6 m away is a question for the pilot stack, not for this layer. Seen in 4 of the 19 approach flights.
- **Between the two escapes the layer itself turned the wrong way**, for 0.9 s. Changed on 12-07: see the next
  section.
- **A fast walk-off from very near drops the lock**, at 3 Hz and, as the flights of 12-07 showed, at 5 Hz too. The
  reading steps from the feet rule (30 % to 40 % near at under 1.3 m, the box cut at the top) to the body-height
  rule: 0.49 m to 0.62 m in one frame against a gate of 0.43 m. LOST, then SEARCH, and the same person is locked
  again about 5 s later, standing in front of the drone. No safety effect. Counts in the next section; fixed on
  12-07 (section "12-07 b and c").

### After an escape of the brain: the layer turned the wrong way

Changed on 12-07. The user's decisions on the open items of 12-06: the brain's escapes near a person stay as they are
for now; the layer is used with one person in the camera's view, so whom it locks on after a search is not at issue;
the lead term was to be changed.

**What the ticks showed.** In the sixth flight an escape left the person standing 0.6 m away and 57 deg to
69 deg off the nose, at the edge of the frame (the simulated lens ends at 60 deg). The layer began to turn back to
them, then turned the other way at the full rate until they were 83 deg off, and the brain escaped again.

| Frame taken at | The person, true | The box the network gave |
|---|---|---|
| 46.7 s | 0.60 m, 68 deg left | centre 50 deg left, no distance |
| 47.0 s | 0.61 m, 66 deg left | 50 deg left |
| 47.7 s | 0.58 m, 62 deg left | 44 deg left |
| 48.0 s | 0.60 m, 74 deg left | 50 deg left |

**Why.** The box of a person who does not fit the frame is around the part that is in it. Its centre is nearer the
middle of the frame than the person's: by 17 deg to 24 deg here. The layer read the centre as the person's place.
The estimate moved 25 deg toward the middle in three frames (0.43 m in 0.9 s), the filter took that for a walk
across (about 1 m/s: the yaw command was +0.40 with the estimate 42 deg to the left), and two things acted on that
speed:

- the lead term, which is the speed over the distance: 1 m/s at 0.6 m is 96 deg/s, 1.6 times the full yaw command,
  against a facing term of at most 1.0 the other way;
- the coasted prediction, which moves on with the speed for 1.5 s after the last match (the offline case below).

"A small speed error is a large turn rate at 0.6 m", as written on 12-06, was half of it: the speed was wrong for a
reason, and whenever the camera turns off a near person the error points the way the camera turned.

**The change**, two parts in `ecps_person.py`:

1. A box cut by one side edge of the frame, or of the detector's window, is a bound and not a reading: the person's
   centre is on that side of the box's centre, by half a shoulder width at most (`side_cut_m` 0.225 m). A prediction
   inside that band stands; one outside it is moved to the band's edge (`_match`). The distance of a box cut at the
   top and the bottom is treated the same way already (`max_m`).
2. The lead term: none for a person nearer than 1.0 m, all of it from 1.5 m (`lead_min_m`, `lead_full_m`), and never
   more than 0.7 of the yaw command (`lead_max`).

**Offline.** A person walks up at 0.8 m/s or 1.2 m/s and stops 0.6 m away; as they come, an escape turns the drone at
the full yaw rate for 1.0 s to 1.9 s, 55 deg to 110 deg off them. 120 flights per row (3 Hz and 5 Hz, both sides):

| Code | Flights with the layer turning the wrong way | Facing them again after: median, worst | Longest with the nose more than 45 deg off them |
|---|---|---|---|
| As on 12-06 | 14, up to 0.45 s | 1.35 s, 9.0 s | 7.6 s |
| Lead limits alone | 1, 5.65 s | 1.35 s, 18.8 s | 16.1 s |
| Side-cut rule alone | 0 | 1.25 s, 1.7 s | 1.2 s |
| Both (12-07) | 0 | 1.25 s, 1.7 s | 1.2 s |

The limits on the lead term alone do not cure it. In the one flight left, the coasted prediction carried the nose
on, the drone faced an empty place until the search began, and the search turned the long way round. The side-cut
rule takes the wrong speed away at its source. Both are kept: the lead term at short distance outweighs the facing
term whatever the speed's error comes from (a check in the tests: an estimate 40 deg to the left at 0.6 m with 1 m/s
across gave a yaw command of +0.22, away from it; now -1.00).

Tests: 68 of 68 (five new). Monte Carlo of 3000 flights: as before (table in the section on the logic).

**In Gazebo: forced escapes.** `approach_kick`, 12 flights, two escapes per flight (2.0 s at the full yaw rate when
the person is 1.7 m away and walking up; the brain's own escape often runs on after it). Counted from the end of
the whole escape:

| Code | Escapes | Nose off the person at most | Facing them again (within 20 deg) after: median, worst | Over 1.7 s | Estimate nearer the middle of the frame than the person: median, 90th percentile, most |
|---|---|---|---|---|---|
| 12-06 | 12 | 11 deg to 127 deg | 1.85 s, 8.0 s | 7 | 9.6 deg, 23.9 deg, 27.2 deg |
| 12-07 | 12 | 14 deg to 92 deg | 1.50 s, 1.70 s | 0 | -2.9 deg, 7.1 deg, 14.0 deg |

The last column is over the ticks with the person within 1 m and 45 deg to 80 deg off the nose, the layer in FOLLOW.
With the code of 12-06 the estimate sat where the cut box was, not where the person was. The turn the wrong way of
the earlier flight did not come again in these 12 escapes; what came was its milder form. In the flight with 8.0 s
the layer turned back, stopped with the person 23 deg off the nose (it was facing the box, cut at the left edge and
at the top and the bottom), and the brain's next escape began there. With the code of 12-07 the drone was facing
the person within 1.7 s after every escape. The layer lost them (LOST) after 7 escapes before and after 6 now: an
escape of 2 s to 4 s turns the camera off them for longer than the 1.2 s the layer waits.

**In Gazebo: regressions.** 16 flights with the code of 12-07. `cross`, 3 flights: the lock stayed, 99.5 % or more
of the time on the followed person. `walk_by`: 90 % at 5 Hz and 62 % at 3 Hz (before: 85 % to 92 %, 62 %). `pair`
93 %, one lock. The approach scenarios, 5 flights: the nose was never more than 45 deg off a person within 1 m, and
the layer never turned away from them (table "A person within 1 m of the drone" of `tables.py`: 7 of 13 flights with
the code as committed, 1 of 6 with the final code of 12-06, 0 of 5 now). The standing, orbiting, leaving and
from-behind scenarios: as before.

**Two things these 28 flights showed that are not from this change:**

- **The range shield moved the drone toward the person**, in 3 of the 12 forced-escape flights: 0.05 s and 0.1 s
  (code of 12-06), 0.95 s (code of 12-07), at up to 0.08 m/s, with the person 0.41 m to 0.68 m ahead. In all three
  the nearest reading of the shield was a box 0.09 m to 0.23 m behind and to the left of the drone, under the
  0.25 m the shield keeps, and the way off the box had a forward part. The drone hovers 0.2 m from that box in this
  world, and 2 s of turning at the full rate shifted it nearer. By its rules the person layer asks for no
  forward speed with a person nearer than 1.8 m (its own output is not in the flight record), and in 20 of the 22
  ticks the command it passed on was an escape, backward or without forward speed.
  The shield acts after the person layer and does not know about people. Until 12-07 no flight had a forward
  command with a person within 1.5 m ahead; with a box behind the drone and a person in front that no longer holds.
- **The walk-off from close**, the third item of "What is left", happens with either code and at either rate; the
  counts are too small to tell the two codes apart. Walk-offs at 1 m/s from 0.6 m with the layer following and facing the person: lost in 4 of 12 with the code of
  12-06 (3 Hz: 2 of 4, 5 Hz: 2 of 8) and in 8 of 15 with the code of 12-07 (3 Hz: 6 of 8, 5 Hz: 2 of 7). 11 of the
  12 losses went through a search, 4.7 s to 5.7 s without the lock; one was matched again after 1.6 s. The change of
  12-07 does not touch the distance gate that rejects the reading. Of the forced-escape flights, 5 of 6 with the
  code of 12-07 have a second lock (4 for this reason, 1 after an escape), against 2 of 6 with the code of 12-06, where 4 of the walk-offs began
  with the person lost already or off the nose.


### 12-07 b and c: people in the range shield, and two more ways the lock was lost

Three changes after the forced-escape flights, each found in Gazebo, made, checked offline and flown again.

1. **People are constraints of the range shield** (`ecps_struct.RangeShield`, `person.layer.range_shield`, true).
   Every person the layer knows of within `person_m` (1.5 m: the followed person's prediction, anybody seen in the
   last `shield_s`) gives the shield "no velocity toward them", in escapes too. People are kept first, then the
   obstacle bounds nearest first; zero when nothing else is feasible. The safety governor stops the horizontal
   motion if its axis limits would turn the result toward a person. Without people the shield's output is
   unchanged (3797 recorded ticks replayed). Unit check of the Gazebo case (box 0.1 m at -130 deg, person 0.67 m
   ahead, escape backward): before forward +0.18 lateral +0.24, now forward 0.00 lateral +0.39.
2. **Walk-off from close** (`_match`): after a top-cut feet reading, a single box in the frame beyond the gate on
   the far side, within 6 deg in bearing and colour similarity 0.5 or more, on two frames in a row, re-anchors the
   distance and gives no speed. Replays of the 12 losses of the earlier flights: all kept.
3. **Matched again after an occlusion** (`_match`, `reacq_anchor`): flown with change 2, a person who walked off
   while an escape had turned the camera away was seen again at 2.1 m; the match moved the estimate only half way
   (0.82 m to 1.26 m), the next frames' readings of 2.3 m to 3.0 m were beyond the gate, LOST again and a search of
   21 s. A match after `occl_s` (2 s) without one now sets the distance to the reading. Replays of all flights:
   losses 73 to 70 (one person, 109 flights) and 62 to 57 (two people, 44), time on the other person unchanged.

Changes 1 and 2 were written by Codex workers (gpt-6.2-sol) and reviewed; change 3 in the main session.

| Code | Walk-offs from 0.6 m at 1 m/s, layer following and facing: kept | Forced escapes: facing the person again, median / worst | Lost after an escape | Velocity toward a person within 1.5 m |
|---|---|---|---|---|
| 12-07 (n) | 7 of 15 | 1.50 s / 1.70 s | 6 of 12 | 0.95 s in 1 of 6 flights (shield) |
| 12-07 b (m: 1 + 2) | 17 of 17 | 1.55 s / 1.95 s | 4 of 12 | none |
| 12-07 c (q: 1 + 2 + 3) | 18 of 18 | 1.50 s / 1.60 s | 3 of 12 | none |

Regressions, arms m and q (39 flights): `cross` 5 flights 99.6 % to 99.8 % on the followed person; `pair` 86 % and
96 %; `walk_by` 95 % / 96 % at 5 Hz, 63 % / 64 % at 3 Hz (as before); `behind`, `stand_in`, `leave`, `orbit_in`,
`approach_short`, `approach_slow` as before. With the brain's escapes left as they are, the nose is still more than
45 deg off a person within 1 m for 2 s to 4 s in the forced-escape flights (two escapes of 2 s each) and in two
`approach_fast` flights with several escapes of the brain.

Tests: `person_follow_test.py` 76 of 76. Monte Carlo of 3000 flights with all three changes (`sim/logic_mc.md`):
good follow within 1 point on every arm (jitter 0.15: 54.2 % to 56.7 %), flights with an advance 2.0 % to 1.5 %
in the base arm. Two-person episodes ending on the other person: unchanged at 5 Hz (4 of 49) and 3 Hz (6 of 49),
more at 2 Hz (10 to 15 of 49) and 1 Hz (10 to 12): with change 3 a slow detector re-anchors on whoever it sees
after an occlusion. Outside the intended use (one person in view).

### The short person and the feet rule

| 1.22 m person, 5 Hz | Feet rule on (`feet_deg` 12) | Body-height rule alone |
|---|---|---|
| `stand_short`: true distance kept | 2.15 m / 2.21 m (3 Hz: 2.25 m) | 1.75 m |
| `stand_short`: distance read (median) | 11 % near | 19 % far |
| `approach_short`: distance read (median) | 13 % to 15 % near | 27 % far |

- With body height alone the drone settles 0.45 m inside the standoff's dead band: it believes 2.1 m at a true
  1.75 m. Every reading of a short person is far by the ratio of the heights, and the keep-off distances (1.2 m,
  1.5 m, 1.8 m) shrink by the same ratio.
- With the feet rule the short person is kept 2.15 m to 2.25 m away, like a 1.7 m person.
- In flight the feet rule reads the short person 11 % to 15 % near, more than on the still frames (1 % to 4 %): the
  box's lower edge is about 2 deg under the feet in the flight frames. Near is the safe side; on the real camera the
  bias has to be measured (a tape measure and a person at 1.5 m, 2 m and 3 m).

### Nobody there, and boxes on other things

- Three flights of 120 s in worlds without people (the cage world, a world with low boxes, a flat world): **no
  lock**. The detector gave a box in 7 of 553, 17 of 531 and 0 of 543 frames; none came back at the same place 4
  times in 2 s, which is what a lock needs. Each flight ended FAILED after the search time, hovering.
- `stand_far`: a tree of the world's backdrop, 31 deg to the right of the person, got a box in 140 of 163 whole
  frames (score 0.36 to 0.53, read 7.9 m by its width). It never took the lock: the lock goes to the nearest
  candidate, and the person was nearer. With nobody else in view such a steady box would be locked on and faced
  from inside the fence (see "A steady false box" above).

## On the Pi: time per frame (12-07)

Measured on the drone's Orange Pi Zero 3W (A733: 2 x A76 for the companion's main loop, 6 x A55) beside the
companion as deployed (FC disarmed, not in control, brain ticking at 20 Hz; net detector off). The companion was not
changed or restarted: a separate process ran the detector as the companion would (`DetectorChild`, cpus 0-5, the
deployed `ecps_person.py`), one window per step as `PersonThread` does, on 640x480 frames. The companion's own tick
times for the same minutes come from its `ticks.csv` (same monotonic clock). Scripts: `pi/bench.py`,
`pi/ticks_by_phase.py`.

| Model, OpenCV threads, rate | Network per frame: median, 95th pct | Most frames per second | Companion compute per tick: median, 99th pct, max | Ticks over 50 ms |
|---|---|---|---|---|
| none (before) | - | - | 23.1 ms, 28.5 ms, 34.1 ms | 0 of 1200 |
| 320, 4 threads, as fast as it goes | 109 ms, 117 ms | 8.8 | 26.9 ms, 32.7 ms, 35.9 ms | 0 |
| 320, 4 threads, 5 Hz (the config) | 110 ms, 120 ms | 4.9 asked 5 | 24.8 ms, 31.7 ms, 34.4 ms | 0 |
| 320, 6 threads, as fast as it goes | 87 ms, 94 ms | 11.0 | 29.3 ms, 36.3 ms, 41.6 ms | 0 |
| 320, 2 threads, as fast as it goes | 193 ms, 202 ms | 5.2 | 25.0 ms, 29.0 ms, 33.5 ms | 0 |
| 416, 4 threads, as fast as it goes | 187 ms, 200 ms | 5.1 | 28.0 ms, 35.5 ms, 37.4 ms | 0 |
| 416, 4 threads, 3 Hz | 184 ms, 199 ms | 3.0 | 24.8 ms, 34.0 ms, 37.9 ms | 0 |

- **320 at 5 Hz fits**, with 0.09 s to spare in each 0.2 s; the frame is about 0.11 s old when the layer gets it
  (the Gazebo arms assumed 0.15 s). 416 reaches 5 Hz only with no time to spare; at 3 Hz it fits.
- The companion's main loop slows by 1.7 ms at the median and 3 ms at the 99th percentile at 5 Hz; no tick came
  near the 50 ms period. The slowest frame of each phase took 0.9 s to 1.4 s (not traced; the 95th percentile stays
  at 0.12 s for 320).
- Not measured: the GIL share of `PersonThread` inside the companion (crop and pipe I/O release the lock; the box
  decoding and the layer do not), and the person and the net detector together
  (the net detector runs on the same A55 cores; it was off).
- Settings kept: 320, 4 threads, 5 Hz.

## The companion and the console

- `person:` in `companion.yaml`, off by default. `follow: true` puts the layer in the TRACK slot; `follow: false`
  only shows people on the console. A missing model file is reported at start and TRACK stays as it was.
- `ticks.csv` gets `ps_n, ps_age, ps_near, ps_how, ps_bearing, ps_score, ps_win`; the run summary gets `person`.
- Console: TRACK texts for a person, state FOLLOW, the new events and notes in Chinese, boxes on the camera view
  (the followed person highlighted with the distance). JavaScript by a worker (MiniMax-M3), reviewed.
- Mac bench run with replayed frames and the child process: search, lock after about 1 s, FOLLOW, 79 fixes in 22 s.
- `frame_log:` writes 640x480 JPEG frames at 2 Hz while armed (off by default). The frames show people: they stay
  on the Pi or the ground station.

## Not done

- On the Pi: the person detector inside the companion (GIL share) and together with the net detector.
- The real camera: the Gazebo flights have the simulated lens, rendered people who slide without moving their
  limbs, no motion blur and no real light. They test the layer's logic with the real network in the loop, not the
  detection rate in the cage.
- Left as they are by the decision of 12-07: the brain's escapes with a person close (pilot stack), and whom the
  layer locks on after a search (no memory of who was followed): the layer is used with one person in the camera's
  view.
- The range shield's person constraints, the walk-off and the occlusion re-anchor: Gazebo and offline only.
- Camera pitch, and a check of the distance against a tape measure (the feet rule's bias with it).
- Flight frames in colour at full resolution: detection and false-alarm rates.
- Merge with `feat/net-detect`: `ecps_companion.py` and `companion.yaml` conflict (adjacent sections), the rest
  merges cleanly. CPU share of the net detector, the person detector and the marker thread on the A55 cores.

## Reproduce

```
python3 ecps295/scripts/person_follow_test.py
python3 ecps295/scripts/person_detect_test.py                      # needs ~/models/ecps295/nanodet-plus-m_320.onnx
python3 ecps295/experiments/person_follow_20261206/sim/logic_mc.py # 3000 flights, about 2 min on 8 cores
python3 ecps295/experiments/person_follow_20261206/lens_from_turns.py
python3 ecps295/experiments/person_follow_20261206/make_figures.py

# Gazebo, on the simulation PC (conda env flydrones; the three Fuel models in ~/sim/person/models, not in the repository)
python3 ecps295/gazebo/gen_person_world.py <worlds dir> <models dir> <out dir> cage20 --still   # cage world with four people, and the still-frame world
bash ecps295/scripts/person/still.sh ecps295_cage20_pp_still c20b "-25,0,25"     # 360 still frames and their table (paths of the simulation PC inside)
source ecps295/experiments/person_follow_20261206/gazebo/env.sh                  # the flight configuration of every batch (gazebo/run.sh wraps the next line)
bash ecps295/scripts/person/run_matrix_par_person.sh <list> <log> 2              # one flight per line of gazebo/lists/*.txt, two at a time (v4.txt, v5.txt, v6.txt: the flights of 12-07)
python3 ecps295/experiments/person_follow_20261206/gazebo/collect.py <runs dir> flights.csv gazebo/lists/*.txt
python3 ecps295/experiments/person_follow_20261206/gazebo/tables.py              # tables per arm
python3 ecps295/experiments/person_follow_20261206/gazebo/make_figures.py        # fig3, fig4
```
