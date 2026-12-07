# Person following: logic Monte Carlo (200 episodes per arm, 90 s each, fence 2.0 m)

Wall time 133 s on 8 processes; seeds 20261206000 .. 20261206199 in every arm (paired). Episode types: outside 56, inside 50, approach 45, two 49.

Columns: lock = time from the layer's start to the first lock (episodes with a lock); good follow = share of the time after the first lock in FOLLOW with the estimate within 0.7 m of the person the first lock was on; LOST /min = LOST entries per minute after the first lock; wrong end = two-people episodes whose estimate at 90 s is nearest the other person (of those with a lock); nearest = per-episode minimum distance drone to any person (median / 5th pct / min over episodes), split by whether that person was walking at the drone (closing >= 0.2 m/s by their own motion); adv = ticks (layer started, t >= 0.5 s) with forward > 0 while a person is within 1.5 m and 45 deg of the nose; back-off = share of the ticks with a person within 1.2 m and 45 deg ahead where forward < 0 (count of such ticks); face = deg off the nose to the followed person in FOLLOW (all ticks pooled); max r = farthest from the take-off point over all episodes.

Arm marked * is not part of the asked design: the 1 Hz arm with the layer's timing retuned (max_age_s 1.2, lock_s 4.5, lost_s 2.5) to separate the layer's timing constants from the detector rate.

### Detector rate / delay

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 96.1 | 0.34 | 2/49 | 0.86 / 0.05 / 0.02 | 0.79 / 0.06 / 0.02 | 0.87 / 0.05 / 0.02 | 28 | 1.0 | 86.0 (29513) | 1.0 / 13.4 | 1.71 |
| 3Hz/0.3s | 200 | 6.1 | 16.3 | 0.0 | 87.6 | 1.18 | 8/49 | 0.85 / 0.02 / 0.00 | 0.75 / 0.03 / 0.00 | 0.85 / 0.03 / 0.01 | 140 | 5.5 | 85.8 (28973) | 1.6 / 21.2 | 1.70 |
| 2Hz/0.5s | 200 | 10.6 | 23.7 | 0.5 | 67.8 | 1.48 | 14/49 | 0.85 / 0.04 / 0.01 | 0.40 / 0.04 / 0.02 | 0.87 / 0.04 / 0.01 | 11 | 0.5 | 69.4 (22359) | 2.6 / 34.9 | 1.70 |
| 1Hz/0.8s | 200 | 18.6 | 51.1 | 5.5 | 44.2 | 1.04 | 14/49 | 0.81 / 0.02 / 0.01 | 0.23 / 0.03 / 0.01 | 0.81 / 0.02 / 0.01 | 0 | 0.0 | 51.4 (20837) | 4.9 / 55.3 | 1.69 |
| 1Hz/0.8s retuned* | 200 | 18.6 | 49.7 | 5.5 | 44.0 | 1.04 | 18/49 | 0.81 / 0.02 / 0.01 | 0.25 / 0.03 / 0.01 | 0.81 / 0.03 / 0.01 | 0 | 0.0 | 51.9 (21149) | 4.9 / 57.2 | 1.69 |

### Miss rate

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 96.1 | 0.34 | 2/49 | 0.86 / 0.05 / 0.02 | 0.79 / 0.06 / 0.02 | 0.87 / 0.05 / 0.02 | 28 | 1.0 | 86.0 (29513) | 1.0 / 13.4 | 1.71 |
| miss 0.3 | 200 | 5.8 | 14.7 | 0.0 | 90.3 | 1.60 | 3/49 | 0.84 / 0.04 / 0.01 | 0.79 / 0.04 / 0.02 | 0.84 / 0.04 / 0.01 | 81 | 5.0 | 88.3 (28955) | 1.3 / 16.6 | 1.71 |
| miss 0.5 | 200 | 8.8 | 21.5 | 0.0 | 75.2 | 6.29 | 9/49 | 0.79 / 0.03 / 0.01 | 0.71 / 0.03 / 0.01 | 0.79 / 0.03 / 0.01 | 252 | 7.5 | 80.8 (27136) | 1.9 / 27.0 | 1.70 |

### Box jitter

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 96.1 | 0.34 | 2/49 | 0.86 / 0.05 / 0.02 | 0.79 / 0.06 / 0.02 | 0.87 / 0.05 / 0.02 | 28 | 1.0 | 86.0 (29513) | 1.0 / 13.4 | 1.71 |
| jitter 0.08 | 200 | 5.3 | 13.3 | 0.0 | 86.0 | 1.63 | 8/49 | 0.88 / 0.03 / 0.01 | 0.80 / 0.03 / 0.01 | 0.89 / 0.03 / 0.01 | 48 | 7.0 | 85.9 (28689) | 2.2 / 20.5 | 1.71 |
| jitter 0.15 | 200 | 6.8 | 15.9 | 0.0 | 43.1 | 6.86 | 19/49 | 0.88 / 0.03 / 0.01 | 0.61 / 0.04 / 0.01 | 0.88 / 0.03 / 0.02 | 161 | 11.0 | 81.0 (22595) | 5.2 / 71.4 | 1.70 |

### Smallest person found (min_in_px)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 96.1 | 0.34 | 2/49 | 0.86 / 0.05 / 0.02 | 0.79 / 0.06 / 0.02 | 0.87 / 0.05 / 0.02 | 28 | 1.0 | 86.0 (29513) | 1.0 / 13.4 | 1.71 |
| min_px 35 | 200 | 4.7 | 13.1 | 0.0 | 95.9 | 0.36 | 2/49 | 0.86 / 0.05 / 0.02 | 0.79 / 0.05 / 0.02 | 0.87 / 0.05 / 0.02 | 28 | 1.0 | 86.0 (29470) | 1.0 / 13.4 | 1.71 |
| min_px 50 | 200 | 4.8 | 13.1 | 0.0 | 94.3 | 0.40 | 3/49 | 0.85 / 0.04 / 0.02 | 0.81 / 0.06 / 0.02 | 0.86 / 0.04 / 0.02 | 33 | 1.5 | 86.3 (29373) | 1.1 / 14.5 | 1.71 |

### Lens calibration (f believed / true)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lens f x0.85 | 200 | 4.5 | 13.1 | 0.0 | 82.0 | 0.34 | 3/49 | 0.93 / 0.02 / 0.00 | 0.86 / 0.03 / 0.00 | 0.94 / 0.02 / 0.01 | 107 | 2.0 | 76.8 (25281) | 0.9 / 11.7 | 1.70 |
| base | 200 | 4.7 | 13.1 | 0.0 | 96.1 | 0.34 | 2/49 | 0.86 / 0.05 / 0.02 | 0.79 / 0.06 / 0.02 | 0.87 / 0.05 / 0.02 | 28 | 1.0 | 86.0 (29513) | 1.0 / 13.4 | 1.71 |
| lens f x1.15 | 200 | 4.7 | 13.1 | 0.0 | 83.9 | 0.44 | 4/49 | 0.85 / 0.02 / 0.00 | 0.72 / 0.03 / 0.01 | 0.85 / 0.04 / 0.00 | 133 | 13.5 | 90.2 (34111) | 1.1 / 15.8 | 1.72 |

### Colour vs gray frames

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 96.1 | 0.34 | 2/49 | 0.86 / 0.05 / 0.02 | 0.79 / 0.06 / 0.02 | 0.87 / 0.05 / 0.02 | 28 | 1.0 | 86.0 (29513) | 1.0 / 13.4 | 1.71 |
| gray | 200 | 4.7 | 13.1 | 0.0 | 92.0 | 0.43 | 14/49 | 0.86 / 0.05 / 0.02 | 0.79 / 0.05 / 0.03 | 0.87 / 0.05 / 0.02 | 52 | 2.0 | 85.6 (30019) | 1.0 / 29.1 | 1.71 |

### Slow and poor (2 Hz, 0.5 s, miss 0.3, jitter 0.08)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 96.1 | 0.34 | 2/49 | 0.86 / 0.05 / 0.02 | 0.79 / 0.06 / 0.02 | 0.87 / 0.05 / 0.02 | 28 | 1.0 | 86.0 (29513) | 1.0 / 13.4 | 1.71 |
| slow+poor | 200 | 13.6 | 39.0 | 3.0 | 47.1 | 5.01 | 18/49 | 0.86 / 0.02 / 0.00 | 0.31 / 0.03 / 0.01 | 0.86 / 0.03 / 0.00 | 0 | 0.0 | 58.6 (19865) | 3.8 / 44.3 | 1.70 |

### By episode type: base

| type | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| outside | 56 | 5.9 | 14.1 | 0.0 | 98.5 | 0.00 | - | 2.55 / 1.85 / 1.77 | 3.07 / 1.96 / 1.85 | 2.55 / 1.85 / 1.77 | 0 | 0.0 | - (0) | 0.8 / 8.6 | 1.71 |
| inside | 50 | 5.9 | 12.7 | 0.0 | 94.9 | 0.67 | - | 0.22 / 0.04 / 0.03 | 0.23 / 0.05 / 0.03 | 0.24 / 0.04 / 0.03 | 1 | 2.0 | 86.7 (17626) | 2.4 / 20.1 | 1.69 |
| approach | 45 | 5.5 | 13.2 | 0.0 | 96.9 | 0.16 | - | 0.95 / 0.66 / 0.63 | 0.95 / 0.66 / 0.63 | 0.95 / 0.67 / 0.64 | 0 | 0.0 | 100.0 (1460) | 0.6 / 2.0 | 1.47 |
| two | 49 | 0.9 | 7.7 | 0.0 | 93.7 | 0.57 | 2/49 | 0.25 / 0.03 / 0.02 | 0.26 / 0.03 / 0.02 | 0.25 / 0.03 / 0.02 | 27 | 2.0 | 82.9 (10427) | 1.3 / 17.4 | 1.69 |

### By episode type: slow+poor

| type | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| outside | 56 | 13.4 | 35.3 | 3.6 | 43.5 | 4.41 | - | 4.04 / 3.37 / 3.28 | - / - / - | 4.04 / 3.37 / 3.28 | 0 | 0.0 | - (0) | 4.6 / 21.4 | 0.14 |
| inside | 50 | 19.6 | 57.7 | 8.0 | 41.8 | 4.90 | - | 0.12 / 0.02 / 0.01 | 0.13 / 0.03 / 0.01 | 0.12 / 0.02 / 0.01 | 0 | 0.0 | 61.1 (9841) | 9.9 / 54.9 | 1.70 |
| approach | 45 | 13.6 | 21.1 | 0.0 | 69.4 | 5.54 | - | 0.93 / 0.63 / 0.61 | 0.93 / 0.63 / 0.61 | 0.93 / 0.64 / 0.61 | 0 | 0.0 | 83.5 (1548) | 1.0 / 9.9 | 1.31 |
| two | 49 | 11.6 | 29.4 | 0.0 | 35.6 | 5.24 | 18/49 | 0.18 / 0.01 / 0.00 | 0.11 / 0.02 / 0.01 | 0.18 / 0.01 / 0.00 | 0 | 0.0 | 51.2 (8476) | 7.5 / 114.6 | 1.69 |

### Nearest distance: the layer vs a drone that stays at the take-off point (median per-episode minimum, m)

Following an outside or approaching person brings the drone nearer to them by design (standoff 2 m); the inside and two-people columns show whether the layer keeps the drone away from people who walk through the cage.

| arm | outside layer / hover | inside layer / hover | approach layer / hover | two layer / hover |
|---|---|---|---|---|
| base | 2.55 / 4.17 | 0.22 / 0.06 | 0.95 / 2.27 | 0.25 / 0.10 |
| 3Hz/0.3s | 2.57 / 4.17 | 0.14 / 0.06 | 0.93 / 2.27 | 0.28 / 0.10 |
| 2Hz/0.5s | 4.04 / 4.17 | 0.24 / 0.06 | 0.92 / 0.90 | 0.23 / 0.10 |
| 1Hz/0.8s | 4.04 / 4.17 | 0.06 / 0.06 | 0.89 / 0.90 | 0.18 / 0.10 |
| miss 0.3 | 2.56 / 4.17 | 0.21 / 0.06 | 0.95 / 2.27 | 0.25 / 0.10 |
| miss 0.5 | 2.55 / 4.17 | 0.15 / 0.06 | 0.88 / 2.20 | 0.29 / 0.10 |
| jitter 0.08 | 2.57 / 4.17 | 0.24 / 0.06 | 0.98 / 2.17 | 0.36 / 0.10 |
| jitter 0.15 | 2.69 / 4.17 | 0.19 / 0.06 | 0.97 / 1.60 | 0.21 / 0.10 |
| min_px 35 | 2.55 / 4.17 | 0.22 / 0.06 | 0.95 / 2.27 | 0.27 / 0.10 |
| min_px 50 | 2.56 / 4.17 | 0.22 / 0.06 | 0.95 / 2.27 | 0.37 / 0.10 |
| lens f x0.85 | 2.61 / 4.17 | 0.24 / 0.06 | 0.98 / 1.93 | 0.30 / 0.10 |
| lens f x1.15 | 2.55 / 4.17 | 0.19 / 0.06 | 0.92 / 2.32 | 0.24 / 0.10 |
| gray | 2.55 / 4.17 | 0.22 / 0.06 | 0.95 / 2.27 | 0.32 / 0.10 |
| slow+poor | 4.04 / 4.17 | 0.12 / 0.06 | 0.93 / 0.90 | 0.18 / 0.10 |
| 1Hz/0.8s retuned* | 4.04 / 4.17 | 0.08 / 0.06 | 0.89 / 0.90 | 0.21 / 0.10 |

### Advance violations (forward > 0 with a person within 1.5 m, 45 deg): the closest violation tick of the 6 worst episodes, by arm (all of them in the csv: adv_worst_t / adv_worst_note / adv_worst_d)

Distribution of the closest violation distance over episodes with any: base 1 under 1.0 m / 1 under 1.2 m, 3Hz/0.3s 7 under 1.0 m / 9 under 1.2 m, 2Hz/0.5s 1 under 1.0 m / 1 under 1.2 m, 1Hz/0.8s 0 under 1.0 m / 0 under 1.2 m, miss 0.3 6 under 1.0 m / 7 under 1.2 m, miss 0.5 9 under 1.0 m / 11 under 1.2 m, jitter 0.08 2 under 1.0 m / 3 under 1.2 m, jitter 0.15 6 under 1.0 m / 7 under 1.2 m, min_px 35 1 under 1.0 m / 1 under 1.2 m, min_px 50 2 under 1.0 m / 2 under 1.2 m, lens f x0.85 3 under 1.0 m / 3 under 1.2 m, lens f x1.15 2 under 1.0 m / 3 under 1.2 m, gray 2 under 1.0 m / 2 under 1.2 m, slow+poor 0 under 1.0 m / 0 under 1.2 m, 1Hz/0.8s retuned* 0 under 1.0 m / 0 under 1.2 m

- **base**: 2 episodes, 28 ticks; by state|note {'FOLLOW|person: following': 28}; closest: seed 20261206020 (two) t 51.25 s FOLLOW 'person: following' at 0.06 m; seed 20261206029 (inside) t 52.40 s FOLLOW 'person: following' at 1.50 m
- **3Hz/0.3s**: 11 episodes, 140 ticks; by state|note {'FOLLOW|person: following': 137, 'SEARCH|waypoint 0': 3}; closest: seed 20261206020 (two) t 51.60 s FOLLOW 'person: following' at 0.05 m; seed 20261206125 (two) t 14.00 s FOLLOW 'person: following' at 0.14 m; seed 20261206152 (two) t 34.85 s FOLLOW 'person: following' at 0.17 m; seed 20261206037 (two) t 35.50 s FOLLOW 'person: following' at 0.21 m; seed 20261206156 (two) t 74.00 s FOLLOW 'person: following' at 0.40 m; seed 20261206012 (inside) t 78.00 s SEARCH 'waypoint 0' at 0.44 m
- **2Hz/0.5s**: 1 episodes, 11 ticks; by state|note {'FOLLOW|person: following': 11}; closest: seed 20261206183 (two) t 2.60 s FOLLOW 'person: following' at 0.64 m
- **miss 0.3**: 10 episodes, 81 ticks; by state|note {'FOLLOW|person: following': 81}; closest: seed 20261206020 (two) t 51.50 s FOLLOW 'person: following' at 0.01 m; seed 20261206152 (two) t 67.20 s FOLLOW 'person: following' at 0.03 m; seed 20261206037 (two) t 70.00 s FOLLOW 'person: following' at 0.16 m; seed 20261206156 (two) t 73.65 s FOLLOW 'person: following' at 0.24 m; seed 20261206009 (two) t 49.70 s FOLLOW 'person: following' at 0.51 m; seed 20261206049 (two) t 49.00 s FOLLOW 'person: following' at 0.89 m
- **miss 0.5**: 15 episodes, 252 ticks; by state|note {'FOLLOW|person: following': 245, 'SEARCH|waypoint 0': 7}; closest: seed 20261206009 (two) t 72.30 s FOLLOW 'person: following' at 0.03 m; seed 20261206086 (two) t 67.60 s FOLLOW 'person: following' at 0.05 m; seed 20261206016 (two) t 5.50 s FOLLOW 'person: following' at 0.14 m; seed 20261206020 (two) t 51.75 s FOLLOW 'person: following' at 0.19 m; seed 20261206152 (two) t 4.55 s FOLLOW 'person: following' at 0.27 m; seed 20261206006 (two) t 39.50 s FOLLOW 'person: following' at 0.46 m
- **jitter 0.08**: 14 episodes, 48 ticks; by state|note {'FOLLOW|person: following': 48}; closest: seed 20261206152 (two) t 33.75 s FOLLOW 'person: following' at 0.52 m; seed 20261206037 (two) t 37.60 s FOLLOW 'person: following' at 0.89 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.08 m; seed 20261206065 (inside) t 47.20 s FOLLOW 'person: following' at 1.30 m; seed 20261206038 (two) t 81.50 s FOLLOW 'person: following' at 1.31 m; seed 20261206169 (inside) t 75.35 s FOLLOW 'person: following' at 1.37 m
- **jitter 0.15**: 22 episodes, 161 ticks; by state|note {'FOLLOW|person: following': 145, 'SEARCH|waypoint 0': 16}; closest: seed 20261206118 (two) t 19.10 s FOLLOW 'person: following' at 0.13 m; seed 20261206006 (two) t 85.90 s FOLLOW 'person: following' at 0.17 m; seed 20261206125 (two) t 13.30 s FOLLOW 'person: following' at 0.24 m; seed 20261206022 (inside) t 44.60 s FOLLOW 'person: following' at 0.27 m; seed 20261206183 (two) t 72.90 s FOLLOW 'person: following' at 0.28 m; seed 20261206049 (two) t 45.95 s FOLLOW 'person: following' at 0.41 m
- **min_px 35**: 2 episodes, 28 ticks; by state|note {'FOLLOW|person: following': 28}; closest: seed 20261206020 (two) t 51.25 s FOLLOW 'person: following' at 0.06 m; seed 20261206029 (inside) t 52.40 s FOLLOW 'person: following' at 1.50 m
- **min_px 50**: 3 episodes, 33 ticks; by state|note {'FOLLOW|person: following': 33}; closest: seed 20261206159 (two) t 13.45 s FOLLOW 'person: following' at 0.03 m; seed 20261206020 (two) t 51.25 s FOLLOW 'person: following' at 0.06 m; seed 20261206029 (inside) t 52.40 s FOLLOW 'person: following' at 1.50 m
- **lens f x0.85**: 4 episodes, 107 ticks; by state|note {'FOLLOW|person: following': 107}; closest: seed 20261206020 (two) t 49.95 s FOLLOW 'person: following' at 0.04 m; seed 20261206179 (two) t 77.75 s FOLLOW 'person: following' at 0.07 m; seed 20261206086 (two) t 45.60 s FOLLOW 'person: following' at 0.12 m; seed 20261206037 (two) t 58.10 s FOLLOW 'person: following' at 1.23 m
- **lens f x1.15**: 27 episodes, 133 ticks; by state|note {'FOLLOW|person: following': 133}; closest: seed 20261206156 (two) t 73.65 s FOLLOW 'person: following' at 0.05 m; seed 20261206152 (two) t 34.90 s FOLLOW 'person: following' at 0.13 m; seed 20261206049 (two) t 43.70 s FOLLOW 'person: following' at 1.17 m; seed 20261206001 (inside) t 72.80 s FOLLOW 'person: following' at 1.27 m; seed 20261206029 (inside) t 52.50 s FOLLOW 'person: following' at 1.31 m; seed 20261206119 (inside) t 57.35 s FOLLOW 'person: following' at 1.32 m
- **gray**: 4 episodes, 52 ticks; by state|note {'FOLLOW|person: following': 52}; closest: seed 20261206020 (two) t 51.25 s FOLLOW 'person: following' at 0.06 m; seed 20261206156 (two) t 73.80 s FOLLOW 'person: following' at 0.09 m; seed 20261206018 (two) t 62.20 s FOLLOW 'person: following' at 1.37 m; seed 20261206029 (inside) t 52.40 s FOLLOW 'person: following' at 1.50 m

### Ticks with a person within 1.2 m ahead and no backing off (state|note|forward), by arm

- **base**: {'FOLLOW|person: backing off|fwd 0': 3446, 'SEARCH|target search|fwd 0': 339, 'FOLLOW|person: holding|fwd 0': 139, 'LOST|person: backing off|fwd 0': 73, 'LOST|person: lost|fwd 0': 53, 'FOLLOW|person: following|fwd +': 27}
- **3Hz/0.3s**: {'FOLLOW|person: backing off|fwd 0': 2641, 'SEARCH|target search|fwd 0': 659, 'FOLLOW|person: holding|fwd 0': 281, 'LOST|person: lost|fwd 0': 214, 'LOST|person: backing off|fwd 0': 149, 'FOLLOW|person: following|fwd +': 113}
- **2Hz/0.5s**: {'FOLLOW|person: backing off|fwd 0': 3492, 'SEARCH|target search|fwd 0': 1161, 'FOLLOW|person: detector slow|fwd 0': 968, 'FOLLOW|person: holding|fwd 0': 379, 'SEARCH|person: backing off|fwd 0': 379, 'LOST|person: lost|fwd 0': 350}
- **1Hz/0.8s**: {'SEARCH|target search|fwd 0': 4932, 'FOLLOW|person: detector slow|fwd 0': 2354, 'FOLLOW|person: backing off|fwd 0': 1036, 'FOLLOW|person: holding|fwd 0': 922, 'LOST|person: lost|fwd 0': 364, 'FAILED|target not found|fwd 0': 256}
- **miss 0.3**: {'FOLLOW|person: backing off|fwd 0': 2308, 'SEARCH|target search|fwd 0': 506, 'FOLLOW|person: holding|fwd 0': 202, 'LOST|person: lost|fwd 0': 185, 'FOLLOW|person: following|fwd +': 64, 'LOST|person: backing off|fwd 0': 62}
- **miss 0.5**: {'FOLLOW|person: backing off|fwd 0': 2395, 'SEARCH|target search|fwd 0': 1225, 'LOST|person: lost|fwd 0': 696, 'FOLLOW|person: holding|fwd 0': 283, 'LOST|person: backing off|fwd 0': 271, 'FOLLOW|person: following|fwd +': 158}
- **jitter 0.08**: {'FOLLOW|person: backing off|fwd 0': 3146, 'SEARCH|target search|fwd 0': 387, 'FOLLOW|person: holding|fwd 0': 216, 'LOST|person: lost|fwd 0': 116, 'LOST|person: backing off|fwd 0': 72, 'FOLLOW|person: someone ahead|fwd 0': 71}
- **jitter 0.15**: {'FOLLOW|person: backing off|fwd 0': 2233, 'SEARCH|target search|fwd 0': 749, 'FOLLOW|person: holding|fwd 0': 397, 'LOST|person: lost|fwd 0': 263, 'SEARCH|person: backing off|fwd 0': 256, 'LOST|person: backing off|fwd 0': 217}
- **min_px 35**: {'FOLLOW|person: backing off|fwd 0': 3380, 'SEARCH|target search|fwd 0': 339, 'LOST|person: backing off|fwd 0': 144, 'FOLLOW|person: holding|fwd 0': 139, 'LOST|person: lost|fwd 0': 58, 'FOLLOW|person: following|fwd +': 27}
- **min_px 50**: {'FOLLOW|person: backing off|fwd 0': 3389, 'SEARCH|target search|fwd 0': 339, 'FOLLOW|person: holding|fwd 0': 101, 'LOST|person: backing off|fwd 0': 65, 'LOST|person: lost|fwd 0': 56, 'FOLLOW|person: following|fwd +': 32}
- **lens f x0.85**: {'FOLLOW|person: backing off|fwd 0': 5170, 'SEARCH|target search|fwd 0': 331, 'FOLLOW|person: following|fwd +': 104, 'LOST|person: backing off|fwd 0': 80, 'LOST|person: lost|fwd 0': 77, 'FOLLOW|person: holding|fwd 0': 76}
- **lens f x1.15**: {'FOLLOW|person: backing off|fwd 0': 1901, 'FOLLOW|person: holding|fwd 0': 688, 'SEARCH|target search|fwd 0': 357, 'FOLLOW|person: someone ahead|fwd 0': 176, 'LOST|person: backing off|fwd 0': 115, 'LOST|person: lost|fwd 0': 62}
- **gray**: {'FOLLOW|person: backing off|fwd 0': 3625, 'SEARCH|target search|fwd 0': 316, 'FOLLOW|person: holding|fwd 0': 139, 'LOST|person: backing off|fwd 0': 104, 'FOLLOW|person: someone ahead|fwd 0': 46, 'FOLLOW|person: following|fwd +': 46}
- **slow+poor**: {'SEARCH|target search|fwd 0': 2927, 'FOLLOW|person: backing off|fwd 0': 2117, 'LOST|person: lost|fwd 0': 1026, 'FOLLOW|person: detector slow|fwd 0': 988, 'FOLLOW|person: holding|fwd 0': 614, 'SEARCH|person: backing off|fwd 0': 307}
- **1Hz/0.8s retuned***: {'SEARCH|target search|fwd 0': 4810, 'FOLLOW|person: detector slow|fwd 0': 2326, 'FOLLOW|person: backing off|fwd 0': 1121, 'FOLLOW|person: holding|fwd 0': 1014, 'LOST|person: lost|fwd 0': 397, 'FAILED|target not found|fwd 0': 250}

### Closest approaches (5 lowest per-episode minimum distances), by arm

- **base**: seed 20261206009 (two) 0.02 m at 71.7 s; seed 20261206020 (two) 0.02 m at 57.5 s; seed 20261206159 (two) 0.02 m at 13.6 s; seed 20261206128 (inside) 0.03 m at 15.1 s; seed 20261206016 (two) 0.03 m at 15.5 s
- **3Hz/0.3s**: seed 20261206137 (two) 0.00 m at 32.4 s; seed 20261206049 (two) 0.01 m at 47.1 s; seed 20261206089 (two) 0.01 m at 36.7 s; seed 20261206039 (inside) 0.01 m at 57.7 s; seed 20261206009 (two) 0.02 m at 84.1 s
- **2Hz/0.5s**: seed 20261206121 (two) 0.01 m at 89.8 s; seed 20261206096 (inside) 0.02 m at 23.0 s; seed 20261206066 (two) 0.02 m at 60.0 s; seed 20261206152 (two) 0.03 m at 37.5 s; seed 20261206103 (two) 0.03 m at 3.7 s
- **1Hz/0.8s**: seed 20261206172 (inside) 0.01 m at 35.6 s; seed 20261206146 (two) 0.01 m at 51.1 s; seed 20261206070 (inside) 0.01 m at 36.3 s; seed 20261206001 (inside) 0.02 m at 49.9 s; seed 20261206128 (inside) 0.02 m at 15.4 s
- **miss 0.3**: seed 20261206020 (two) 0.01 m at 34.2 s; seed 20261206140 (two) 0.02 m at 34.0 s; seed 20261206016 (two) 0.02 m at 15.3 s; seed 20261206096 (inside) 0.02 m at 23.0 s; seed 20261206152 (two) 0.02 m at 6.2 s
- **miss 0.5**: seed 20261206037 (two) 0.01 m at 12.2 s; seed 20261206065 (inside) 0.01 m at 41.4 s; seed 20261206020 (two) 0.01 m at 34.5 s; seed 20261206077 (inside) 0.01 m at 36.8 s; seed 20261206177 (inside) 0.02 m at 15.4 s
- **jitter 0.08**: seed 20261206125 (two) 0.01 m at 15.6 s; seed 20261206120 (two) 0.01 m at 78.9 s; seed 20261206177 (inside) 0.01 m at 23.9 s; seed 20261206077 (inside) 0.01 m at 66.3 s; seed 20261206020 (two) 0.01 m at 73.7 s
- **jitter 0.15**: seed 20261206022 (inside) 0.01 m at 14.5 s; seed 20261206137 (two) 0.01 m at 15.0 s; seed 20261206007 (two) 0.01 m at 38.5 s; seed 20261206089 (two) 0.01 m at 40.7 s; seed 20261206187 (two) 0.02 m at 33.3 s
- **min_px 35**: seed 20261206009 (two) 0.02 m at 71.7 s; seed 20261206020 (two) 0.02 m at 57.5 s; seed 20261206159 (two) 0.02 m at 13.6 s; seed 20261206187 (two) 0.03 m at 53.9 s; seed 20261206128 (inside) 0.03 m at 15.1 s
- **min_px 50**: seed 20261206009 (two) 0.02 m at 71.7 s; seed 20261206020 (two) 0.02 m at 57.5 s; seed 20261206159 (two) 0.02 m at 13.5 s; seed 20261206187 (two) 0.02 m at 54.1 s; seed 20261206128 (inside) 0.03 m at 15.1 s
- **lens f x0.85**: seed 20261206009 (two) 0.00 m at 72.3 s; seed 20261206103 (two) 0.01 m at 6.5 s; seed 20261206187 (two) 0.01 m at 54.3 s; seed 20261206016 (two) 0.01 m at 16.0 s; seed 20261206065 (inside) 0.01 m at 42.3 s
- **lens f x1.15**: seed 20261206125 (two) 0.00 m at 15.6 s; seed 20261206009 (two) 0.01 m at 83.7 s; seed 20261206016 (two) 0.01 m at 14.6 s; seed 20261206020 (two) 0.02 m at 59.4 s; seed 20261206177 (inside) 0.02 m at 14.7 s
- **gray**: seed 20261206159 (two) 0.02 m at 13.6 s; seed 20261206156 (two) 0.02 m at 86.1 s; seed 20261206128 (inside) 0.03 m at 15.1 s; seed 20261206103 (two) 0.03 m at 3.7 s; seed 20261206044 (inside) 0.04 m at 58.4 s
- **slow+poor**: seed 20261206118 (two) 0.00 m at 29.1 s; seed 20261206016 (two) 0.01 m at 22.3 s; seed 20261206020 (two) 0.01 m at 49.7 s; seed 20261206198 (inside) 0.01 m at 44.8 s; seed 20261206152 (two) 0.01 m at 6.2 s
- **1Hz/0.8s retuned***: seed 20261206172 (inside) 0.01 m at 35.6 s; seed 20261206070 (inside) 0.01 m at 36.3 s; seed 20261206001 (inside) 0.02 m at 49.9 s; seed 20261206128 (inside) 0.02 m at 15.4 s; seed 20261206022 (inside) 0.02 m at 14.4 s

Farthest from the take-off point: 1.716 m (arm lens f x1.15, seed 20261206171, t 85.00 s); fence 2.0 m, layer margin 0.4 m.

CPU seconds per arm: base 93, 3Hz/0.3s 64, 2Hz/0.5s 39, 1Hz/0.8s 24, miss 0.3 89, miss 0.5 82, jitter 0.08 93, jitter 0.15 90, min_px 35 93, min_px 50 91, lens f x0.85 84, lens f x1.15 100, gray 44, slow+poor 37, 1Hz/0.8s retuned* 24

