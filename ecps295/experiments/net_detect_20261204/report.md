# Cage-net detection from the forward camera (2026-12-04)

Status: measured on recordings and tested offline. **Not flown, not on the Pi.** Branch `feat/net-detect`.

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
   period / image width = 0.0357 m / distance (5 cm mesh, 70 degree field of view; fits the approach below).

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
A hit needs 8 cells.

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

- `ecps295/net_guard_test.py`, 64 checks: drawn images (meshes of 10 to 30 px, tilted, seen at an angle; texture, posts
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
- **Time on the Pi.** Not measured. The thread is pinned to the A55 cores like the marker detector.
- **Other backgrounds and light.** One site, one afternoon, even light without hard shadows in the frames. A net in front of trees, shade or a dark wall has
  too little contrast (the lawn in figure 2). Strands brighter than the background (low sun on the net) are not looked
  for. A diamond mesh (strands at 45 degrees) is not found. Fast yaw in dim light blurs the vertical strands.
- **Only ahead.** The top net and nets beside or behind the drone are not covered.
- **Things that look like a net.** A tiled floor or a window grid with cells of that size would be reported. None
  occurred in these recordings.
- **A larger analysis frame.** `width: 320` analyses the full camera frame at a higher resolution; the mesh would be
  resolved from farther away. No frame of that size has been recorded near a net, so it is untested.
- SITL and Gazebo have no net in the camera image; the layer was not run there.

The geofence stays the first line: put the take-off point near the middle of the cage.

## Rerun

```sh
python eval_recordings.py        # the console recordings on the Mac -> results.csv, frames.csv, approach.csv
python make_figures.py           # -> figures/
PYTHONPATH=src:ecps295 python ecps295/net_guard_test.py   # from the repo root
```
