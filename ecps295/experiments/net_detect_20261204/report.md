# Cage-net detection from the forward camera (2026-12-04)

Status: measured on recordings, tested offline and in simulation (Gazebo with ArduPilot SITL, 113 flights; logic
Monte Carlo). **Not flown, not on the Pi.** Branch `feat/net-detect`.

## Why

On 2026-12-03 the drone flew into the cage net at 0.25 m/s under AI control. The take-off point was 1.6 m from the net,
inside the 2.0 m geofence (the fence turn starts at 1.65 m). The front VL53L7CX had no valid zone in any frame of the
approach, not even 5 cm from the net: the strands fill a few percent of a ToF zone. The brain's looming cells fired
only in the last 0.1 to 0.2 m.

The forward camera does see the net. This study checks how early, and how often something else is taken for a net.

## What the detector looks for

`ecps295/ecps_net.py` (numpy only). A net is a lattice of thin dark strands, equally spaced in both directions.

0. Exposure: a dark frame is scaled up until its 95th percentile is 230 (never down), because the thresholds below
   are gray levels.
1. Thin dark lines: a pixel darker than both pixels two to its left and right (and the same up / down).
2. That contrast is averaged over 13 pixels along the line (seven slopes, up to 24 degrees), so texture falls away.
3. A strand is where this is at least 8 gray levels, at least 1.6 times the median of its 16 px block, and a local
   maximum across the line.
4. Every pixel looks left / right and up / down for the next strand: its cell, w x h pixels.
5. A lattice cell is roughly square (w / h up to 1.6) and has equal neighbours: three in a row on one axis, two on the
   other. Beams, cables and window frames make "cells" too, but not three equal ones side by side.
6. The pixels of one cell weigh 1 together, so the sum is a cell count. Cell size gives the camera distance:
   period / image width = 0.0357 m / distance. The 0.0357 m (mesh size x focal length / image width) is fitted on the
   approach below; the mesh and the lens themselves were not measured.

A frame is a hit with 8 or more cells of at least 8 px (a mesh nearer than 0.86 m in the 192 px frame). Two hits in
0.5 s (10 Hz) report the net; the report ends 1.0 s after the last hit.

## Data

The ground console's recordings of 2026-12-03, 14:56 to 16:01: nine recordings, camera frames as sent to the console
(192 x 144 JPEG, 20 fps) with the companion's ticks (pose, armed, in control). Frames while armed and above 0.3 m,
every second one: 7442 frames, 12.4 minutes. The aircraft's own frame is the same size without the JPEG step.

Every report, and the 40 frames with the highest counts outside the reports, were looked at. Five moments near a net
were found that way (`CHECKED` in `eval_recordings.py`).

## Results

| Time | Who was flying | What happened | Reported | Distance by cell size |
|---|---|---|---|---|
| 15:25:46.6 | AI | flew into the net | 0.51 m (2.4 s) before the contact | 0.53 m |
| 15:30:29.5 | pilot | about 0.8 m from a net, sky behind it | yes, 6 frames | 0.77 m |
| 15:35:37.7 | pilot | close to a net | yes, 25 frames | 0.55 m |
| 15:44:33.7 | AI, then pilot | AI flying toward a net; fence turn at 15:44:34.0 (1.65 m), the pilot took over at 15:44:34.3 | 0.3 s before the fence turn | 0.70 m |
| 15:45:37.0 | AI, then pilot | AI flying toward a net; fence turn at 15:45:38.6 (1.65 m), the pilot took over at 15:45:38.9 | 1.6 s before the fence turn | 0.60 m |

- 5 of 5 moments near a net reported. No report at any other time.
- Away from the nets (7137 frames): median 1.3 cells, 99.9 % below 5.6, largest 6.3. A hit needs 8. No single-frame
  hit.
- The last two rows are new information about that day. Twice more the AI-flown drone headed for a net; the fence
  turn began at 1.65 m from the take-off point and the pilot took over 0.3 s later. The detector reported the net
  0.3 s and 1.6 s before the fence turn began.

![Lattice cells per frame along the approach that ended in the net](figures/fig1_approach.png)

*Approach of 2026-12-03 15:25, one point per analysed frame (10 Hz). Below about 0.55 m from the contact point the mesh
is resolved and the count passes 8; the net is reported at 0.51 m, 2.4 s before the contact. Close to the contact the
cells become few and large.*

![Four camera frames of the approach with the lattice cells marked](figures/fig2_frames.png)

*Camera frames of the same approach. Orange: pixels inside lattice cells. The cells are found where the net stands in
front of the bright building, not in front of the dark lawn.*

![Cell counts of all in-flight frames, away from the nets and while a net is reported](figures/fig3_all_frames.png)

*All 7442 frames. Blue: frames outside the five checked moments. Orange: frames while a net is reported (a report holds
through gaps, so low counts appear there too).*

### Why these thresholds

First report in the 15:25 approach, and the largest count away from the nets, for other settings (cells of 8 px or
more, two hits in three frames as the rule was then, no false report in any row):

| contrast_min | snr_min | cells_min | First report before the contact | Largest count away from the nets |
|---|---|---|---|---|
| 8 | 2.0 | 6 | 0.32 m | 5.8 |
| **8** | **1.6** | **8** | **0.51 m** | **6.3** |
| 8 | 1.3 | 8 | 0.51 m | 8.0 |
| 8 | 1.0 | 8 | 0.51 m | 7.6 |
| 6.5 | 1.6 | 8 | 0.51 m | 6.9 |
| 5 | 1.6 | 8 | 0.51 m | 7.8 |
| 10 | 1.6 | 6 | 0.51 m | 5.9 |

A stricter texture test (2.0) throws away strands of a dense mesh and reports 0.2 m later. Looser settings do not
report earlier and only raise the background. The values were chosen on these recordings, so the 0.51 m is not an
independent test.

### The same frames, changed

What a camera or a link can do to the image, applied to all 7442 frames (`eval_recordings.py --robust`, `robust.csv`).
A hit needs 8 cells. The table was computed with the first report rule (2 hits in 3 frames); with the present one a
report can only come at the same frame or earlier, and with no hit away from the nets in any row there is still no
false report.

| Frames changed to | Near-net moments reported | False reports | The 15:25 approach reported before the contact | Largest count away from the nets |
|---|---|---|---|---|
| as recorded | 5 of 5 | 0 | 0.51 m | 6.3 |
| 0.4 x brightness | 5 of 5 | 0 | 0.51 m | 6.3 |
| 0.6 x brightness | 5 of 5 | 0 | 0.51 m | 6.2 |
| 0.8 x brightness | 5 of 5 | 0 | 0.51 m | 6.2 |
| 1.25 x brightness (clipped at white) | 4 of 5 | 0 | 0.51 m | 7.0 |
| 1.5 x brightness (clipped at white) | 4 of 5 | 0 | 0.51 m | 6.7 |
| gamma 0.7 | 5 of 5 | 0 | 0.51 m | 7.0 |
| gamma 1.4 | 5 of 5 | 0 | 0.43 m | 6.7 |
| blur 0.5 px | 5 of 5 | 0 | 0.41 m | 6.4 |
| blur 0.8 px | 3 of 5 | 0 | 0.22 m | 6.4 |
| blur 1.2 px | 0 of 5 | 0 | not reported | 3.2 |
| noise 3 gray levels | 5 of 5 | 0 | 0.51 m | 6.6 |
| noise 6 | 5 of 5 | 0 | 0.51 m | 7.1 |
| noise 10 | 5 of 5 | 0 | 0.54 m | 7.7 |
| JPEG quality 50 | 5 of 5 | 0 | 0.51 m | 7.0 |
| JPEG quality 25 | 3 of 5 | 0 | 0.21 m | 7.7 |
| half resolution | 1 of 5 | 0 | not reported | 5.4 |

- No false report under any change; the largest count away from the nets stays below 8.
- Exposure does not matter any more. Before the exposure step, frames 20 % darker were reported 0.24 m before the
  contact instead of 0.51 m, and at 0.6 x the brightness only 3 of the 5 moments were reported.
- Sharpness matters most. A blur of 0.8 px, JPEG quality 25 or half the resolution lose most of the range: the strands
  are about one pixel wide in the 192 px frame. A camera out of focus, a dirty lens or motion blur will do the same.
- A frame brighter than recorded loses the moment where the net stood against the sky (the sky clips to white).

## Simulation (2026-12-04)

Three things the recordings cannot show: whether the layer stops the drone in time, how late a report may come, and
whether the stop-and-turn logic has a hole. Scripts, matrices and the full tables are in `sim/`.

### Gazebo with ArduPilot SITL

Setup (`gazebo/gen_net_worlds.py`, `run_g4.py --net`, `sim/gen_matrix.py`):

- The cage worlds already draw the net as real strands. For these tests the net was redrawn at the real pixel scale:
  a 7.5 cm mesh under the camera model (120 degree equidistant lens) gives the mesh period that the detector was
  calibrated on. Strands of 1.75 mm give the strand contrast measured in the real frames (16 gray levels at a period
  of 11 px; 3 mm strands gave 27). The renderer has no lens blur, so the net is still cleaner than the real one, and
  it shows across the whole frame, not on 3 to 9 % of it. Strand thickness was therefore varied as well.
- The cage was shifted so that one net stands 1.55 m from the take-off point, inside the 2.0 m geofence, as on
  2026-12-03 (1.6 m). The emulated ToF was made blind to the net walls (`--tof-no-net`), as measured on the aircraft.
- Two brains. In Gazebo the brain's looming cells see the rendered net and turn the drone away 0.3 to 0.5 m in front
  of it, at every strand thickness tried. On the real drone they fired in the last 0.1 to 0.2 m and the drone flew
  into the net. So every case was also flown with the looming reactions switched off ("looming-blind"): that arm
  repeats the real strike and tests the net layer on its own.
- 113 flights (97 + 8 + 8), 30 to 120 s each, cruise 0.25 m/s, flow navigation, three instances at a real-time factor
  of 0.3 to 1.2 under the simulated clock. All valid. Distances are from the body centre to the net; the prop tips
  reach 0.13 m.

Net 1.55 m from the take-off point, met head-on:

| Strand | Brain | Net layer | Flights | Hit the net | Least distance to the net, m | Net first reported at, m |
|---|---|---|---|---|---|---|
| 1.75 mm | sees the net | off | 4 | 0 | 0.32 to 0.38 | 0.74 |
| 1.75 mm | sees the net | on | 4 | 0 | 0.58 to 0.65 | 0.74 |
| 1.75 mm | looming-blind | off | 4 | 4 | 0.04 to 0.06 | 0.74 |
| 1.75 mm | looming-blind | on | 4 | 0 | 0.58 to 0.65 | 0.73 |
| 1.0 mm | sees the net | off | 4 | 0 | 0.25 to 0.68 | 0.53 |
| 1.0 mm | sees the net | on | 4 | 0 | 0.33 to 0.37 | 0.50 |
| 1.0 mm | looming-blind | off | 4 | 4 | 0.04 | 0.51 |
| 1.0 mm | looming-blind | on | 4 | 0 | 0.34 to 0.37 | 0.51 |

![Least distance to the net per flight, by brain and net layer, for two strand thicknesses](figures/fig4_sim_headon.png)

*Gazebo, one dot per flight. With the looming-blind brain and the layer off the drone flies into the net every time,
as on 2026-12-03. With the layer on it stops 0.3 to 0.65 m from the net.*

Other geometries, looming-blind brain (strand 1.75 mm):

| Case | Layer off: hit the net | Layer on: hit the net | Layer on: least distance, m |
|---|---|---|---|
| 30 degrees off the normal | 2 of 2 | 0 of 4 | 0.46 to 0.53 |
| 55 degrees off the normal | 2 of 2 | 0 of 4 | 0.58 to 0.59 |
| into a corner, both nets 1.55 m away | 1 of 2 | 0 of 4 | 0.53 to 0.66 |
| 3.05 m cage, every net inside the fence | 2 of 2 | 0 of 4 | 0.58 to 0.64 |

In the 3.05 m cage even the brain that sees the net hit it in 1 of 2 flights with the layer off, and in 0 of 2 with
it on.

Over all these cases: with the looming-blind brain the drone hit the net in 15 of 16 flights without the layer and in
0 of 24 with it. The eight head-on flights repeated with the final detector (exposure step, new report rule) gave the
same: 4 of 4 without, 0 of 4 with.

How late may the report come (looming-blind, layer on, head-on; the report distance was set lower on purpose):

| Report distance set to, m | Net first reported at, m | Travel after the report, m | Least distance in that approach, m | Prop tips to the net then, m |
|---|---|---|---|---|
| 0.86 (default) | 0.72 to 0.75 | 0.10 to 0.15 | 0.58 to 0.65 | 0.45 to 0.52 |
| 0.6 | 0.53 to 0.55 | 0.16 to 0.17 | 0.37 to 0.38 | 0.24 to 0.25 |
| 0.45 | 0.38 to 0.44 | 0.12 to 0.17 | 0.21 to 0.32 | 0.08 to 0.18 |
| 0.35 | 0.28 to 0.32 | 0.11 to 0.14 | 0.14 to 0.20 | 0.01 to 0.07 |

![Distance to the net at the first report against the least distance in the next 4 s](figures/fig5_sim_stop.png)

*The drone travels 0.10 to 0.17 m after the first report at 0.25 m/s. A report 0.4 m from the net (body centre) still
leaves the prop tips 0.1 m clear; below 0.3 m there is nothing left.*

Visibility (looming-blind, layer on, 2 flights each):

| Net | Reported | Hit the net | Least distance, m | First hit in the 192 px frame at, m |
|---|---|---|---|---|
| strand 3.0 mm | 2 of 2 | 0 | 0.76 to 0.78 | 0.90 |
| strand 1.75 mm (the table above) | 4 of 4 | 0 | 0.58 to 0.65 | 0.76 |
| strand 1.3 mm | 2 of 2 | 0 | 0.45 to 0.58 | 0.69 |
| strand 1.0 mm (the table above) | 4 of 4 | 0 | 0.34 to 0.37 | 0.54 |
| strand 0.7 mm | 0 of 2 | 2 | 0.04 | 0.35, too few frames |
| strand 0.5 mm | 0 of 2 | 2 | 0.03 to 0.04 | never |
| mesh 5 cm (strand 1.2 mm) | 2 of 2 | 0 | 0.35 to 0.38 | 0.55 |
| mesh 10 cm (strand 2.3 mm) | 2 of 2 | 0 | 0.86 to 0.92 | 1.01 |
| wall behind the net: gray 0.85 | 2 of 2 | 0 | 0.78 | 0.93 |
| wall behind the net: gray 0.40 | 2 of 2 | 0 | 0.46 | 0.62 |
| wall behind the net: gray 0.20 (net 0.16) | 2 of 2 | 0 | 0.33 to 0.40 | 0.57 |

From how far each analysis width first sees the mesh (a straight 3 m approach, looming-blind, layer off, 2 flights
each; `width` 192 is the brain's frame, the others are the full camera frame resized):

| Strand | 192 px | 320 px | 640 px |
|---|---|---|---|
| 1.75 mm | 0.75 to 0.77 m | 1.38 to 1.42 m | 2.28 m |
| 1.0 mm | 0.52 to 0.59 m | 1.07 to 1.09 m | 2.26 to 2.28 m |
| 0.7 mm | not seen | 0.68 to 0.74 m | 1.83 to 1.97 m |
| 0.5 mm | not seen | 0.47 to 0.50 m | 1.15 to 1.24 m |

![Distance to the net at the first hit, by analysis width and strand thickness](figures/fig6_sim_width.png)

*Gazebo. At 320 px the mesh is resolved from almost twice as far as in the brain's 192 px frame, and nets too faint for
192 px are seen. The rendered frame is perfectly sharp; whether the real camera gains as much is not known.*

The usual cage20 patrol (boxes, take-off in the middle, nets 3.05 m away, 120 s, 5 flights with the layer off and 5
with it on): no net report in any of the 10 flights, no net turn, the same path length (22.8 m), no contact.

Detector time on the simulation PC, inside the control loop's process with three instances running: 7 ms per frame
(95 %: 8 ms).

What Gazebo does not settle:

- The rendered net is sharper and more even than the real one, and the brain sees it. The detector's range on a real
  net is what the recordings show, not these numbers. What carries over is the closed loop: a report at a given
  distance, the stop 0.10 to 0.17 m later, the turn.
- One contact with the layer on, outside the tables: in a flight with the report distance set to 0.35 m the brain's
  retreat reflex backed the drone into a net behind it that had never been reported. The layer only looks ahead.
- A net too faint for the 192 px frame (0.7 mm strands) is not reported and the drone flies into it.

### Logic Monte Carlo

`sim/logic_mc.py`: geometry in place of the camera, the real fence turn, net layer and safety governor. One episode
is a 6.1 m cage with the take-off point anywhere at least 0.6 m from the nets, a random heading, a stand-in brain that
cruises, wanders and makes saccades, a position estimate drifting at up to 1 cm/s, and 90 s of flight or until the
prop tips touch a net. 3000 episodes per row.

| Net layer | Net seen | Hit the net: take-off under 1.5 m from a net | 1.5 to 2.2 m | over 2.2 m | Contacts per flight hour | Least distance, m |
|---|---|---|---|---|---|---|
| off | - | 1695 of 1775 | 349 of 850 | 6 of 375 | 53 | 0.12 |
| on | from 0.75 m in 70 % of the frames | 0 | 0 | 0 | 0 | 0.43 |
| on | from 0.75 m in 40 % of the frames | 3 | 0 | 0 | 0.04 | 0.13 |
| on | from 0.60 m in 70 % | 0 | 0 | 0 | 0 | 0.25 |
| on | from 0.45 m in 70 % | 0 | 0 | 0 | 0 | 0.17 |
| on | from 0.35 m in 70 % | 13 | 1 | 0 | 0.2 | 0.13 |

- No hole in the logic was found: with a net seen from 0.45 m or more in 70 % of the frames there was no contact in
  9000 episodes (225 flight hours), from any take-off point or heading, with saccades and drift.
- The first report rule (2 hits in 3 frames, held for 0.6 s) let the drone reach the net 29 times in 3000 episodes when
  the net was seen in only 40 % of the frames. With 2 hits in 0.5 s and a hold of 1.0 s it is 3 times. That is now the
  default; on the recordings it changes nothing (no single-frame hit away from the nets).
- With the layer on the drone spends 20 to 30 % of the time within 0.8 m of a net and 6 to 9 % in the net turn (over
  all take-off points; six in ten are less than 1.5 m from a net). The layer keeps it off the net; it does not make a
  badly placed take-off point a good one.

## The pilot layer

`NetGuard` in `ecps_net.py`, called by `EcpsPilot.tick` right after the fence turn (`net_guard:` in the companion's
hardware config).

- While a net is reported: no forward motion.
- If something drives the drone forward (patrol, go-to, return home) it turns toward the take-off point until it faces
  inward, as the fence turn does. Already facing inward, or within 0.3 m of the take-off point: it turns away from the
  side the net is on until the report ends.
- A saccade keeps its yaw. Backing away is not touched. Console HOLD: nothing changes. Console manual sticks: only
  the forward motion is stopped.
- `act: false`: reports are logged (`ticks.csv` columns `net*`, watchdog events, console note), nothing is changed.
  The same while the human pilot is flying.
- A report older than 0.5 s is ignored (detector stalled).

## Tests

- `ecps295/net_guard_test.py`, 67 checks: drawn images (meshes of 10 to 30 px, tilted, seen at an angle; texture, posts
  and cables, bars without cross lines, a window, a mesh too fine, a net on a dark background), the frames in
  `frames_20261203_*.npy` (the approach from 0.87 m, and 9 frames away from the nets with the highest counts; chosen
  without people in view), the report logic, the layer, and the whole `EcpsPilot.tick` with the python sim drone: the
  drone stops within 0.15 m of where the net is reported and turns back.
- The companion itself on the Mac in bench mode, replaying the approach frames as its camera: reports logged; with the
  bench drone made to claim control and `act: true`, every reported tick had forward 0 and the note `net turn-back`;
  with `act: false`, or not in control, no command changed.
- Detector time: 4.3 ms per frame alone, 9 ms inside the companion process (Mac). The control loop's compute time was
  the same with and without the detector thread (95 % at 12 to 14 ms in both).

## Not known yet

- **Flight.** Nothing here has flown. First flight with `act: false`: approach a net slowly in LOITER and watch for the
  console note at about 0.5 m; fly a normal patrol and check that there is no report. Then `act: true`.
- **Time on the Pi.** Not measured (4 ms per frame on the Mac, 7 ms on the simulation PC). The thread is pinned to the
  A55 cores like the marker detector.
- **Sharpness of the aircraft's own frame.** The recordings are the console's JPEG stream; the frame on the aircraft
  has no JPEG step and should be sharper, but that frame was never recorded. A blur of 0.8 px costs most of the range.
- **Other backgrounds and light.** One site, one afternoon, even light without hard shadows. A net in front of trees,
  shade or a dark wall has too little contrast (the lawn in figure 2). Strands brighter than the background (low sun
  on the net) are not looked for. A diamond mesh (strands at 45 degrees) is not found.
- **Only ahead.** The top net and nets beside or behind the drone are not covered. In Gazebo the retreat reflex
  backed the drone into a net behind it once.
- **Things that look like a net.** A tiled floor or a window grid with cells of that size would be reported. None
  occurred in the recordings or in Gazebo.
- **A larger analysis frame.** `width: 320` analyses the full camera frame at a higher resolution. In Gazebo it sees
  the mesh from much farther away (table above). No real frame of that size has been recorded near a net, and the
  result depends on how sharp the camera really is, so it stays off until such frames exist.

The geofence stays the first line: put the take-off point near the middle of the cage.

## Rerun

```sh
python eval_recordings.py        # the console recordings on the Mac -> results.csv, frames.csv, approach.csv
python eval_recordings.py --robust   # -> robust.csv
python make_figures.py           # -> figures/fig1..3
PYTHONPATH=src:ecps295 python ecps295/net_guard_test.py   # from the repo root
# simulation: sim/gen_matrix.py -> matrix for scripts/trk/run_matrix_par_trk.sh on the simulation PC (worlds from
# gazebo/gen_net_worlds.py); sim/collect.py -> sim/runs.csv; sim/analyze.py -> sim/results.md, figures/fig4..6
PYTHONPATH=src:ecps295 python ecps295/experiments/net_detect_20261204/sim/logic_mc.py 3000   # -> sim/logic_mc.md
```
