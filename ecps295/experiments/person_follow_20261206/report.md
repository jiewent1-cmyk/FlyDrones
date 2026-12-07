# Person detection and following from the forward camera (2026-12-06)

Status: written, tested offline (closed loop with a stand-in detector, Monte Carlo of 3000 flights, the real network
on the 12-03 recordings, the companion on the Mac with replayed frames). **Not flown, not on the Pi, not run in
Gazebo, and the Pi's time per frame is not measured.** Branch `feat/person-follow`.

## What it does

The console's TRACK mode can follow a person in place of an ArUco marker (hw config `person.enabled`). The drone
searches by turning, locks onto a person, turns to face them and keeps `standoff_m` (2.0 m, never under 1.5 m) away.
It stays inside the geofence: a person outside the cage is faced from the fence margin. It never takes off or lands,
and the brain's escapes, the fence turn, the range shield and the governor still apply.

| Part | File |
|---|---|
| Lens model, detector, windows, distance rules, the follow layer | `ecps295/ecps_person.py` |
| Offline scene, stand-in detector, closed loop | `ecps295/person_sim.py` |
| Tests | `ecps295/scripts/person_follow_test.py` (55 checks, no model file), `person_detect_test.py` (19 checks, needs the model file) |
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

`person_follow_test.py`, 55 of 55. Selected results (5 Hz detector, 0.15 s delay, 10 % misses):

| Case | Result |
|---|---|
| Person standing 3.3 m away | found, held at 2.11 m, facing within 1 deg |
| Person 7 m away | found through the horizon windows |
| Walking around the drone | followed all the way; facing error 0.9 deg mean with the lead term, 6.7 deg without |
| Walking up to the drone | drone backs off; nearest 0.72 m (it backs off at about 0.15 m/s, a person walks faster) |
| Person outside the fence | faced from the margin, 1.47 m from the take-off point (fence 2.0 m, margin 0.4 m) |
| Somebody walks across in front | lock stays; no advance while they are ahead |
| Hidden for 2.5 s | lost, then the same lock again |
| Gone | lost, search, failed, hover |
| Flickering false boxes | no lock in 8 searches of 40 s |
| A steady false box | followed (limit of any frame-by-frame detector) |

## Monte Carlo: how good must the detector be

`sim/logic_mc.py`: 15 arms of 200 flights of 90 s (people walking outside the cage, inside it, straight at the
drone, and two people at once), stand-in detector. Written and first run by a worker (Claude Opus 5.5); it found
five defects in the first version of the layer, which were then fixed (`sim/logic_mc_before.md` against
`sim/logic_mc.md`):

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
| 5 Hz, 0.15 s delay | 11.5 % | 1.0 % | 96 % |
| 3 Hz, 0.3 s | 20.5 % | 5.5 % | 88 % |
| 2 Hz, 0.5 s | 28.0 % | 0.5 % | 68 % |
| 1 Hz, 0.8 s | never locked | 0 % | 44 % |
| 5 Hz, 30 % misses | 17.5 % | 5.0 % | 90 % |
| 5 Hz, box jitter 8 % | 18.0 % | 7.0 % | 86 % |
| 5 Hz, lens f 15 % too long | 20.0 % | 13.5 % | 84 % |

- **The detector needs 3 Hz or more.** Below 2.5 Hz (`slow_s` 0.4 s per frame) the final layer only turns to people
  and backs off; it does not fly toward anyone. That is why 2 Hz and 1 Hz show almost no advance.
- The 2 remaining baseline flights: a person who walks up from behind the drone (the camera does not see them),
  and the 0.2 to 0.4 s between a person stepping inside 1.5 m and the next frame.
- A lens focal length 15 % too long makes people read 15 % far: the largest remaining risk in the table. The
  measured value has a residual of a few per cent; the pitch is still open.
- The drone never left the fence in 3000 flights: farthest 1.72 m from the take-off point (fence 2.0 m).
- With two people, the lock ended on the wrong one in 2 of 49 flights in colour and 14 of 49 on gray frames.
- A person who walks into the drone is not avoided: backing off at 0.15 m/s cannot outrun a walker. The standoff
  holds only for people who stand or walk slowly.

The stand-in's errors are independent draws. A real detector's misses come in runs (pose, light), so these
percentages are a floor, not a forecast.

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

- Pi timing, and with it the choice between 320 and 416 and whether following is allowed at all (3 Hz).
- Gazebo closed loop (the simulation PC was unreachable on 12-06; it also needs a human model).
- Camera pitch, and a check of the distance against a tape measure.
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
```
