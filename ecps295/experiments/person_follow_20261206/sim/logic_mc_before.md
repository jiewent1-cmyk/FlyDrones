# Person following: logic Monte Carlo (200 episodes per arm, 90 s each, fence 2.0 m)

Wall time 121 s on 8 processes; seeds 20261206000 .. 20261206199 in every arm (paired). Episode types: outside 56, inside 50, approach 45, two 49.

Columns: lock = time from the layer's start to the first lock (episodes with a lock); good follow = share of the time after the first lock in FOLLOW with the estimate within 0.7 m of the person the first lock was on; LOST /min = LOST entries per minute after the first lock; wrong end = two-people episodes whose estimate at 90 s is nearest the other person (of those with a lock); nearest = per-episode minimum distance drone to any person (median / 5th pct / min over episodes), split by whether that person was walking at the drone (closing >= 0.2 m/s by their own motion); adv = ticks (layer started, t >= 0.5 s) with forward > 0 while a person is within 1.5 m and 45 deg of the nose; back-off = share of the ticks with a person within 1.2 m and 45 deg ahead where forward < 0 (count of such ticks); face = deg off the nose to the followed person in FOLLOW (all ticks pooled); max r = farthest from the take-off point over all episodes.

Arm marked * is not part of the asked design: the 1 Hz arm with the layer's timing retuned (max_age_s 1.2, lock_s 4.5, lost_s 2.5) to separate the layer's timing constants from the detector rate.

### Detector rate / delay

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.8 | 13.3 | 0.0 | 94.3 | 0.42 | 6/49 | 0.86 / 0.03 / 0.00 | 0.80 / 0.03 / 0.01 | 0.86 / 0.03 / 0.00 | 298 | 11.5 | 82.8 (30064) | 1.0 / 16.6 | 1.71 |
| 3Hz/0.3s | 200 | 6.1 | 17.0 | 0.0 | 85.2 | 1.34 | 10/49 | 0.84 / 0.02 / 0.00 | 0.75 / 0.03 / 0.01 | 0.84 / 0.02 / 0.00 | 604 | 20.5 | 79.2 (29919) | 1.6 / 26.6 | 1.70 |
| 2Hz/0.5s | 200 | 13.1 | 33.1 | 1.0 | 65.9 | 2.10 | 8/49 | 0.80 / 0.02 / 0.00 | 0.63 / 0.03 / 0.00 | 0.80 / 0.03 / 0.00 | 1146 | 28.0 | 59.6 (26820) | 2.8 / 32.5 | 1.71 |
| 1Hz/0.8s | 200 | - | - | 100.0 | - | - | 0/49 | 0.81 / 0.01 / 0.00 | 0.11 / 0.02 / 0.01 | 0.81 / 0.02 / 0.00 | 0 | 0.0 | 0.0 (17331) | - / - | 0.14 |
| 1Hz/0.8s retuned* | 200 | 17.6 | 47.3 | 10.0 | 45.8 | 1.28 | 15/49 | 0.71 / 0.02 / 0.00 | 0.47 / 0.02 / 0.01 | 0.71 / 0.02 / 0.00 | 2056 | 33.5 | 27.3 (22557) | 4.2 / 59.2 | 1.69 |

### Miss rate

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.8 | 13.3 | 0.0 | 94.3 | 0.42 | 6/49 | 0.86 / 0.03 / 0.00 | 0.80 / 0.03 / 0.01 | 0.86 / 0.03 / 0.00 | 298 | 11.5 | 82.8 (30064) | 1.0 / 16.6 | 1.71 |
| miss 0.3 | 200 | 5.9 | 14.7 | 0.0 | 87.2 | 1.91 | 7/49 | 0.85 / 0.03 / 0.00 | 0.80 / 0.03 / 0.01 | 0.85 / 0.03 / 0.00 | 686 | 17.5 | 79.5 (28948) | 1.3 / 22.0 | 1.71 |
| miss 0.5 | 200 | 9.2 | 21.5 | 0.0 | 69.7 | 6.29 | 12/49 | 0.80 / 0.02 / 0.00 | 0.74 / 0.03 / 0.01 | 0.80 / 0.03 / 0.00 | 1074 | 24.5 | 65.2 (25027) | 1.8 / 33.2 | 1.70 |

### Box jitter

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.8 | 13.3 | 0.0 | 94.3 | 0.42 | 6/49 | 0.86 / 0.03 / 0.00 | 0.80 / 0.03 / 0.01 | 0.86 / 0.03 / 0.00 | 298 | 11.5 | 82.8 (30064) | 1.0 / 16.6 | 1.71 |
| jitter 0.08 | 200 | 5.5 | 13.3 | 0.0 | 81.0 | 2.12 | 8/49 | 0.87 / 0.02 / 0.00 | 0.80 / 0.03 / 0.00 | 0.88 / 0.02 / 0.01 | 430 | 18.0 | 79.0 (27761) | 2.2 / 24.3 | 1.71 |
| jitter 0.15 | 200 | 6.8 | 15.9 | 0.0 | 37.6 | 8.09 | 19/49 | 0.84 / 0.03 / 0.00 | 0.61 / 0.03 / 0.01 | 0.84 / 0.03 / 0.00 | 1375 | 32.0 | 64.7 (23656) | 5.4 / 54.4 | 1.71 |

### Smallest person found (min_in_px)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.8 | 13.3 | 0.0 | 94.3 | 0.42 | 6/49 | 0.86 / 0.03 / 0.00 | 0.80 / 0.03 / 0.01 | 0.86 / 0.03 / 0.00 | 298 | 11.5 | 82.8 (30064) | 1.0 / 16.6 | 1.71 |
| min_px 35 | 200 | 4.8 | 13.3 | 0.0 | 94.2 | 0.42 | 6/49 | 0.87 / 0.03 / 0.00 | 0.80 / 0.03 / 0.01 | 0.87 / 0.03 / 0.00 | 298 | 11.5 | 82.8 (30117) | 1.0 / 16.6 | 1.71 |
| min_px 50 | 200 | 4.8 | 13.3 | 0.0 | 92.8 | 0.50 | 5/49 | 0.87 / 0.03 / 0.00 | 0.81 / 0.03 / 0.01 | 0.87 / 0.03 / 0.00 | 316 | 10.5 | 83.5 (30516) | 1.1 / 17.0 | 1.71 |

### Lens calibration (f believed / true)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lens f x0.85 | 200 | 4.7 | 13.3 | 0.0 | 80.6 | 0.44 | 8/49 | 0.91 / 0.03 / 0.01 | 0.84 / 0.04 / 0.01 | 0.94 / 0.03 / 0.01 | 230 | 6.5 | 78.2 (25488) | 0.9 / 13.8 | 1.71 |
| base | 200 | 4.8 | 13.3 | 0.0 | 94.3 | 0.42 | 6/49 | 0.86 / 0.03 / 0.00 | 0.80 / 0.03 / 0.01 | 0.86 / 0.03 / 0.00 | 298 | 11.5 | 82.8 (30064) | 1.0 / 16.6 | 1.71 |
| lens f x1.15 | 200 | 4.8 | 13.3 | 0.0 | 82.2 | 0.54 | 6/49 | 0.85 / 0.02 / 0.01 | 0.76 / 0.03 / 0.01 | 0.85 / 0.04 / 0.01 | 480 | 20.0 | 86.2 (35719) | 1.1 / 20.7 | 1.72 |

### Colour vs gray frames

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.8 | 13.3 | 0.0 | 94.3 | 0.42 | 6/49 | 0.86 / 0.03 / 0.00 | 0.80 / 0.03 / 0.01 | 0.86 / 0.03 / 0.00 | 298 | 11.5 | 82.8 (30064) | 1.0 / 16.6 | 1.71 |
| gray | 200 | 4.8 | 13.3 | 0.0 | 91.4 | 0.46 | 15/49 | 0.86 / 0.04 / 0.01 | 0.80 / 0.04 / 0.01 | 0.86 / 0.04 / 0.01 | 332 | 12.0 | 82.1 (29859) | 1.0 / 34.7 | 1.71 |

### Slow and poor (2 Hz, 0.5 s, miss 0.3, jitter 0.08)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.8 | 13.3 | 0.0 | 94.3 | 0.42 | 6/49 | 0.86 / 0.03 / 0.00 | 0.80 / 0.03 / 0.01 | 0.86 / 0.03 / 0.00 | 298 | 11.5 | 82.8 (30064) | 1.0 / 16.6 | 1.71 |
| slow+poor | 200 | 18.1 | 55.1 | 26.5 | 41.9 | 7.24 | 9/49 | 0.78 / 0.01 / 0.00 | 0.32 / 0.02 / 0.01 | 0.78 / 0.01 / 0.00 | 937 | 20.5 | 22.1 (23002) | 3.7 / 37.6 | 1.69 |

### By episode type: base

| type | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| outside | 56 | 5.9 | 14.1 | 0.0 | 98.5 | 0.00 | - | 2.55 / 1.85 / 1.77 | 3.07 / 1.95 / 1.85 | 2.55 / 1.85 / 1.77 | 0 | 0.0 | - (0) | 0.8 / 8.6 | 1.71 |
| inside | 50 | 6.0 | 14.6 | 0.0 | 92.7 | 0.92 | - | 0.21 / 0.01 / 0.01 | 0.21 / 0.02 / 0.01 | 0.21 / 0.02 / 0.01 | 40 | 10.0 | 82.8 (18036) | 2.4 / 20.8 | 1.69 |
| approach | 45 | 5.5 | 13.2 | 0.0 | 96.9 | 0.16 | - | 0.95 / 0.66 / 0.63 | 0.95 / 0.66 / 0.63 | 0.95 / 0.67 / 0.64 | 0 | 0.0 | 99.1 (1460) | 0.5 / 2.0 | 1.47 |
| two | 49 | 0.9 | 7.7 | 0.0 | 88.5 | 0.62 | 6/49 | 0.33 / 0.01 / 0.00 | 0.33 / 0.02 / 0.02 | 0.33 / 0.01 / 0.00 | 258 | 36.7 | 80.5 (10568) | 1.4 / 68.2 | 1.71 |

### By episode type: slow+poor

| type | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| outside | 56 | 17.1 | 56.2 | 32.1 | 44.0 | 7.48 | - | 3.11 / 1.89 / 1.80 | 2.96 / 1.93 / 1.88 | 3.11 / 1.89 / 1.80 | 0 | 0.0 | - (0) | 5.1 / 25.1 | 1.68 |
| inside | 50 | 40.1 | 72.6 | 44.0 | 28.7 | 5.97 | - | 0.05 / 0.01 / 0.00 | 0.06 / 0.02 / 0.01 | 0.05 / 0.01 / 0.00 | 204 | 26.0 | 18.2 (11724) | 9.1 / 54.4 | 1.65 |
| approach | 45 | 16.4 | 32.7 | 20.0 | 70.0 | 8.35 | - | 0.88 / 0.08 / 0.00 | 0.89 / 0.19 / 0.01 | 0.88 / 0.08 / 0.00 | 79 | 13.3 | 40.1 (3302) | 1.7 / 6.3 | 1.50 |
| two | 49 | 18.1 | 47.7 | 8.2 | 25.9 | 6.69 | 9/49 | 0.14 / 0.01 / 0.01 | 0.14 / 0.02 / 0.01 | 0.14 / 0.02 / 0.01 | 654 | 44.9 | 20.2 (7976) | 8.5 / 109.9 | 1.69 |

### Nearest distance: the layer vs a drone that stays at the take-off point (median per-episode minimum, m)

Following an outside or approaching person brings the drone nearer to them by design (standoff 2 m); the inside and two-people columns show whether the layer keeps the drone away from people who walk through the cage.

| arm | outside layer / hover | inside layer / hover | approach layer / hover | two layer / hover |
|---|---|---|---|---|
| base | 2.55 / 4.17 | 0.21 / 0.06 | 0.95 / 2.27 | 0.33 / 0.10 |
| 3Hz/0.3s | 2.57 / 4.17 | 0.17 / 0.06 | 0.93 / 2.27 | 0.19 / 0.10 |
| 2Hz/0.5s | 2.55 / 4.17 | 0.09 / 0.06 | 0.87 / 2.14 | 0.18 / 0.10 |
| 1Hz/0.8s | 4.04 / 4.17 | 0.04 / 0.06 | 0.89 / 0.90 | 0.09 / 0.10 |
| miss 0.3 | 2.56 / 4.17 | 0.19 / 0.06 | 0.95 / 2.27 | 0.22 / 0.10 |
| miss 0.5 | 2.55 / 4.17 | 0.11 / 0.06 | 0.87 / 2.20 | 0.19 / 0.10 |
| jitter 0.08 | 2.57 / 4.17 | 0.16 / 0.06 | 0.98 / 2.17 | 0.41 / 0.10 |
| jitter 0.15 | 2.56 / 4.17 | 0.16 / 0.06 | 0.95 / 1.86 | 0.28 / 0.10 |
| min_px 35 | 2.55 / 4.17 | 0.21 / 0.06 | 0.95 / 2.27 | 0.33 / 0.10 |
| min_px 50 | 2.56 / 4.17 | 0.24 / 0.06 | 0.95 / 2.27 | 0.34 / 0.10 |
| lens f x0.85 | 2.61 / 4.17 | 0.24 / 0.06 | 0.98 / 1.93 | 0.33 / 0.10 |
| lens f x1.15 | 2.55 / 4.17 | 0.18 / 0.06 | 0.92 / 2.32 | 0.24 / 0.10 |
| gray | 2.55 / 4.17 | 0.21 / 0.06 | 0.95 / 2.27 | 0.33 / 0.10 |
| slow+poor | 3.11 / 4.17 | 0.05 / 0.06 | 0.88 / 1.54 | 0.14 / 0.10 |
| 1Hz/0.8s retuned* | 2.80 / 4.17 | 0.07 / 0.06 | 0.84 / 2.08 | 0.12 / 0.10 |

### Advance violations (forward > 0 with a person within 1.5 m, 45 deg): the closest violation tick of the 6 worst episodes, by arm (all of them in the csv: adv_worst_t / adv_worst_note / adv_worst_d)

Distribution of the closest violation distance over episodes with any: base 13 under 1.0 m / 15 under 1.2 m, 3Hz/0.3s 24 under 1.0 m / 27 under 1.2 m, 2Hz/0.5s 26 under 1.0 m / 39 under 1.2 m, 1Hz/0.8s 0 under 1.0 m / 0 under 1.2 m, miss 0.3 26 under 1.0 m / 27 under 1.2 m, miss 0.5 31 under 1.0 m / 34 under 1.2 m, jitter 0.08 18 under 1.0 m / 25 under 1.2 m, jitter 0.15 35 under 1.0 m / 44 under 1.2 m, min_px 35 13 under 1.0 m / 15 under 1.2 m, min_px 50 13 under 1.0 m / 17 under 1.2 m, lens f x0.85 9 under 1.0 m / 10 under 1.2 m, lens f x1.15 12 under 1.0 m / 19 under 1.2 m, gray 16 under 1.0 m / 18 under 1.2 m, slow+poor 24 under 1.0 m / 31 under 1.2 m, 1Hz/0.8s retuned* 45 under 1.0 m / 55 under 1.2 m

- **base**: 23 episodes, 298 ticks; by state|note {'FOLLOW|person: following': 298}; closest: seed 20261206016 (two) t 14.80 s FOLLOW 'person: following' at 0.08 m; seed 20261206156 (two) t 73.70 s FOLLOW 'person: following' at 0.11 m; seed 20261206152 (two) t 31.95 s FOLLOW 'person: following' at 0.17 m; seed 20261206065 (inside) t 47.90 s FOLLOW 'person: following' at 0.28 m; seed 20261206118 (two) t 8.40 s FOLLOW 'person: following' at 0.53 m; seed 20261206146 (two) t 2.95 s FOLLOW 'person: following' at 0.59 m
- **3Hz/0.3s**: 41 episodes, 604 ticks; by state|note {'FOLLOW|person: following': 568, 'SEARCH|waypoint 0': 36}; closest: seed 20261206020 (two) t 51.75 s FOLLOW 'person: following' at 0.03 m; seed 20261206037 (two) t 62.80 s FOLLOW 'person: following' at 0.08 m; seed 20261206156 (two) t 73.90 s FOLLOW 'person: following' at 0.17 m; seed 20261206009 (two) t 15.10 s FOLLOW 'person: following' at 0.19 m; seed 20261206140 (two) t 19.20 s FOLLOW 'person: following' at 0.20 m; seed 20261206152 (two) t 32.20 s FOLLOW 'person: following' at 0.55 m
- **2Hz/0.5s**: 56 episodes, 1146 ticks; by state|note {'FOLLOW|person: following': 1085, 'SEARCH|waypoint 0': 61}; closest: seed 20261206121 (two) t 82.45 s FOLLOW 'person: following' at 0.02 m; seed 20261206073 (two) t 29.55 s FOLLOW 'person: following' at 0.06 m; seed 20261206152 (two) t 4.45 s FOLLOW 'person: following' at 0.06 m; seed 20261206146 (two) t 45.50 s FOLLOW 'person: following' at 0.18 m; seed 20261206125 (two) t 50.70 s FOLLOW 'person: following' at 0.20 m; seed 20261206140 (two) t 15.30 s FOLLOW 'person: following' at 0.21 m
- **miss 0.3**: 35 episodes, 686 ticks; by state|note {'FOLLOW|person: following': 606, 'SEARCH|waypoint 0': 80}; closest: seed 20261206083 (two) t 68.50 s FOLLOW 'person: following' at 0.03 m; seed 20261206156 (two) t 73.65 s FOLLOW 'person: following' at 0.09 m; seed 20261206152 (two) t 33.55 s FOLLOW 'person: following' at 0.23 m; seed 20261206103 (two) t 21.90 s FOLLOW 'person: following' at 0.28 m; seed 20261206020 (two) t 71.95 s FOLLOW 'person: following' at 0.35 m; seed 20261206070 (inside) t 84.45 s FOLLOW 'person: following' at 0.37 m
- **miss 0.5**: 49 episodes, 1074 ticks; by state|note {'FOLLOW|person: following': 1045, 'SEARCH|waypoint 0': 29}; closest: seed 20261206140 (two) t 14.95 s FOLLOW 'person: following' at 0.03 m; seed 20261206037 (two) t 12.30 s FOLLOW 'person: following' at 0.03 m; seed 20261206187 (two) t 45.70 s FOLLOW 'person: following' at 0.09 m; seed 20261206009 (two) t 15.35 s FOLLOW 'person: following' at 0.10 m; seed 20261206152 (two) t 6.05 s FOLLOW 'person: following' at 0.10 m; seed 20261206146 (two) t 24.15 s FOLLOW 'person: following' at 0.12 m
- **jitter 0.08**: 36 episodes, 430 ticks; by state|note {'FOLLOW|person: following': 404, 'SEARCH|waypoint 0': 26}; closest: seed 20261206016 (two) t 14.65 s FOLLOW 'person: following' at 0.09 m; seed 20261206140 (two) t 15.30 s FOLLOW 'person: following' at 0.10 m; seed 20261206146 (two) t 8.70 s FOLLOW 'person: following' at 0.11 m; seed 20261206020 (two) t 52.05 s FOLLOW 'person: following' at 0.16 m; seed 20261206190 (inside) t 24.25 s FOLLOW 'person: following' at 0.18 m; seed 20261206152 (two) t 32.00 s FOLLOW 'person: following' at 0.23 m
- **jitter 0.15**: 64 episodes, 1375 ticks; by state|note {'FOLLOW|person: following': 1301, 'SEARCH|waypoint 0': 74}; closest: seed 20261206052 (two) t 69.85 s FOLLOW 'person: following' at 0.08 m; seed 20261206037 (two) t 63.85 s FOLLOW 'person: following' at 0.12 m; seed 20261206152 (two) t 29.75 s FOLLOW 'person: following' at 0.12 m; seed 20261206146 (two) t 63.80 s FOLLOW 'person: following' at 0.14 m; seed 20261206040 (approach) t 26.75 s FOLLOW 'person: following' at 0.18 m; seed 20261206073 (two) t 71.20 s FOLLOW 'person: following' at 0.24 m
- **min_px 35**: 23 episodes, 298 ticks; by state|note {'FOLLOW|person: following': 298}; closest: seed 20261206016 (two) t 14.80 s FOLLOW 'person: following' at 0.08 m; seed 20261206156 (two) t 73.70 s FOLLOW 'person: following' at 0.11 m; seed 20261206152 (two) t 31.95 s FOLLOW 'person: following' at 0.17 m; seed 20261206065 (inside) t 47.90 s FOLLOW 'person: following' at 0.28 m; seed 20261206118 (two) t 8.40 s FOLLOW 'person: following' at 0.53 m; seed 20261206146 (two) t 2.95 s FOLLOW 'person: following' at 0.59 m
- **min_px 50**: 21 episodes, 316 ticks; by state|note {'FOLLOW|person: following': 316}; closest: seed 20261206152 (two) t 31.80 s FOLLOW 'person: following' at 0.03 m; seed 20261206016 (two) t 14.50 s FOLLOW 'person: following' at 0.04 m; seed 20261206156 (two) t 73.70 s FOLLOW 'person: following' at 0.11 m; seed 20261206065 (inside) t 47.90 s FOLLOW 'person: following' at 0.28 m; seed 20261206007 (two) t 71.50 s FOLLOW 'person: following' at 0.46 m; seed 20261206140 (two) t 68.45 s FOLLOW 'person: following' at 0.47 m
- **lens f x0.85**: 13 episodes, 230 ticks; by state|note {'FOLLOW|person: following': 230}; closest: seed 20261206020 (two) t 51.10 s FOLLOW 'person: following' at 0.03 m; seed 20261206187 (two) t 48.95 s FOLLOW 'person: following' at 0.08 m; seed 20261206037 (two) t 14.05 s FOLLOW 'person: following' at 0.14 m; seed 20261206152 (two) t 36.25 s FOLLOW 'person: following' at 0.23 m; seed 20261206156 (two) t 74.20 s FOLLOW 'person: following' at 0.53 m; seed 20261206183 (two) t 3.05 s FOLLOW 'person: following' at 0.58 m
- **lens f x1.15**: 40 episodes, 480 ticks; by state|note {'FOLLOW|person: following': 480}; closest: seed 20261206016 (two) t 14.65 s FOLLOW 'person: following' at 0.08 m; seed 20261206137 (two) t 39.15 s FOLLOW 'person: following' at 0.13 m; seed 20261206156 (two) t 74.00 s FOLLOW 'person: following' at 0.31 m; seed 20261206077 (inside) t 27.35 s FOLLOW 'person: following' at 0.48 m; seed 20261206113 (two) t 22.55 s FOLLOW 'person: following' at 0.52 m; seed 20261206183 (two) t 3.15 s FOLLOW 'person: following' at 0.60 m
- **gray**: 24 episodes, 332 ticks; by state|note {'FOLLOW|person: following': 332}; closest: seed 20261206009 (two) t 23.25 s FOLLOW 'person: following' at 0.10 m; seed 20261206103 (two) t 45.00 s FOLLOW 'person: following' at 0.13 m; seed 20261206146 (two) t 61.45 s FOLLOW 'person: following' at 0.17 m; seed 20261206152 (two) t 31.95 s FOLLOW 'person: following' at 0.17 m; seed 20261206020 (two) t 59.55 s FOLLOW 'person: following' at 0.20 m; seed 20261206179 (two) t 35.95 s FOLLOW 'person: following' at 0.23 m
- **slow+poor**: 41 episodes, 937 ticks; by state|note {'FOLLOW|person: following': 865, 'SEARCH|waypoint 0': 72}; closest: seed 20261206187 (two) t 37.55 s FOLLOW 'person: following' at 0.03 m; seed 20261206083 (two) t 14.00 s FOLLOW 'person: following' at 0.07 m; seed 20261206183 (two) t 47.75 s FOLLOW 'person: following' at 0.12 m; seed 20261206027 (approach) t 25.75 s FOLLOW 'person: following' at 0.14 m; seed 20261206009 (two) t 27.95 s FOLLOW 'person: following' at 0.15 m; seed 20261206154 (two) t 89.25 s FOLLOW 'person: following' at 0.15 m
- **1Hz/0.8s retuned***: 67 episodes, 2056 ticks; by state|note {'FOLLOW|person: following': 1820, 'SEARCH|waypoint 0': 236}; closest: seed 20261206063 (inside) t 52.80 s SEARCH 'waypoint 0' at 0.01 m; seed 20261206083 (two) t 69.55 s FOLLOW 'person: following' at 0.08 m; seed 20261206169 (inside) t 76.70 s FOLLOW 'person: following' at 0.09 m; seed 20261206101 (inside) t 88.65 s FOLLOW 'person: following' at 0.14 m; seed 20261206121 (two) t 89.80 s FOLLOW 'person: following' at 0.15 m; seed 20261206187 (two) t 55.15 s FOLLOW 'person: following' at 0.17 m

### Ticks with a person within 1.2 m ahead and no backing off (state|note|forward), by arm

- **base**: {'FOLLOW|person: backing off|fwd 0': 1995, 'FOLLOW|person: holding|fwd 0': 1491, 'SEARCH|target search|fwd 0': 820, 'FOLLOW|person: someone ahead|fwd 0': 361, 'LOST|person: lost|fwd 0': 301, 'FOLLOW|person: following|fwd +': 170}
- **3Hz/0.3s**: {'SEARCH|target search|fwd 0': 2266, 'FOLLOW|person: holding|fwd 0': 1489, 'FOLLOW|person: backing off|fwd 0': 857, 'LOST|person: lost|fwd 0': 839, 'FOLLOW|person: someone ahead|fwd 0': 406, 'FOLLOW|person: following|fwd +': 340}
- **2Hz/0.5s**: {'SEARCH|target search|fwd 0': 6044, 'FOLLOW|person: holding|fwd 0': 2017, 'LOST|person: lost|fwd 0': 980, 'FOLLOW|person: following|fwd +': 693, 'FOLLOW|person: backing off|fwd 0': 493, 'FAILED|target not found|fwd 0': 278}
- **1Hz/0.8s**: {'SEARCH|target search|fwd 0': 9519, 'FAILED|target not found|fwd 0': 7812}
- **miss 0.3**: {'FOLLOW|person: holding|fwd 0': 1951, 'SEARCH|target search|fwd 0': 1641, 'LOST|person: lost|fwd 0': 881, 'FOLLOW|person: backing off|fwd 0': 675, 'FOLLOW|person: following|fwd +': 418, 'FOLLOW|person: someone ahead|fwd 0': 276}
- **miss 0.5**: {'SEARCH|target search|fwd 0': 3813, 'LOST|person: lost|fwd 0': 2293, 'FOLLOW|person: holding|fwd 0': 1488, 'FOLLOW|person: following|fwd +': 604, 'FAILED|target not found|fwd 0': 184, 'FOLLOW|person: someone ahead|fwd 0': 156}
- **jitter 0.08**: {'FOLLOW|person: backing off|fwd 0': 1516, 'FOLLOW|person: holding|fwd 0': 1416, 'SEARCH|target search|fwd 0': 1379, 'LOST|person: lost|fwd 0': 614, 'FOLLOW|person: someone ahead|fwd 0': 603, 'FOLLOW|person: following|fwd +': 225}
- **jitter 0.15**: {'SEARCH|target search|fwd 0': 3203, 'LOST|person: lost|fwd 0': 1735, 'FOLLOW|person: holding|fwd 0': 1479, 'FOLLOW|person: following|fwd +': 695, 'FOLLOW|person: someone ahead|fwd 0': 571, 'FOLLOW|person: backing off|fwd 0': 549}
- **min_px 35**: {'FOLLOW|person: backing off|fwd 0': 1972, 'FOLLOW|person: holding|fwd 0': 1523, 'SEARCH|target search|fwd 0': 820, 'FOLLOW|person: someone ahead|fwd 0': 360, 'LOST|person: lost|fwd 0': 306, 'FOLLOW|person: following|fwd +': 170}
- **min_px 50**: {'FOLLOW|person: backing off|fwd 0': 1933, 'FOLLOW|person: holding|fwd 0': 1462, 'SEARCH|target search|fwd 0': 835, 'LOST|person: lost|fwd 0': 311, 'FOLLOW|person: someone ahead|fwd 0': 288, 'FOLLOW|person: following|fwd +': 174}
- **lens f x0.85**: {'FOLLOW|person: backing off|fwd 0': 2823, 'FOLLOW|person: holding|fwd 0': 1297, 'SEARCH|target search|fwd 0': 905, 'LOST|person: lost|fwd 0': 215, 'FOLLOW|person: following|fwd +': 157, 'FOLLOW|person: someone ahead|fwd 0': 125}
- **lens f x1.15**: {'FOLLOW|person: holding|fwd 0': 2123, 'SEARCH|target search|fwd 0': 872, 'FOLLOW|person: backing off|fwd 0': 621, 'FOLLOW|person: someone ahead|fwd 0': 586, 'LOST|person: lost|fwd 0': 525, 'FOLLOW|person: following|fwd +': 187}
- **gray**: {'FOLLOW|person: backing off|fwd 0': 1980, 'FOLLOW|person: holding|fwd 0': 1520, 'SEARCH|target search|fwd 0': 784, 'FOLLOW|person: someone ahead|fwd 0': 418, 'LOST|person: lost|fwd 0': 351, 'FOLLOW|person: following|fwd +': 237}
- **slow+poor**: {'SEARCH|target search|fwd 0': 10797, 'FAILED|target not found|fwd 0': 3534, 'LOST|person: lost|fwd 0': 2028, 'FOLLOW|person: holding|fwd 0': 775, 'FOLLOW|person: following|fwd +': 497, 'FOLLOW|person: someone ahead|fwd 0': 150}
- **1Hz/0.8s retuned***: {'SEARCH|target search|fwd 0': 8455, 'FOLLOW|person: holding|fwd 0': 3049, 'FAILED|target not found|fwd 0': 2514, 'FOLLOW|person: following|fwd +': 1188, 'LOST|person: lost|fwd 0': 720, 'FOLLOW|person: someone ahead|fwd 0': 245}

### Closest approaches (5 lowest per-episode minimum distances), by arm

- **base**: seed 20261206140 (two) 0.00 m at 18.9 s; seed 20261206037 (two) 0.01 m at 12.4 s; seed 20261206020 (two) 0.01 m at 55.1 s; seed 20261206001 (inside) 0.01 m at 27.8 s; seed 20261206163 (inside) 0.01 m at 62.3 s
- **3Hz/0.3s**: seed 20261206044 (inside) 0.00 m at 66.3 s; seed 20261206128 (inside) 0.01 m at 15.4 s; seed 20261206125 (two) 0.01 m at 51.1 s; seed 20261206191 (inside) 0.01 m at 9.7 s; seed 20261206179 (two) 0.01 m at 79.1 s
- **2Hz/0.5s**: seed 20261206167 (inside) 0.00 m at 59.3 s; seed 20261206163 (inside) 0.00 m at 71.9 s; seed 20261206128 (inside) 0.01 m at 15.4 s; seed 20261206191 (inside) 0.01 m at 9.7 s; seed 20261206174 (inside) 0.01 m at 14.3 s
- **1Hz/0.8s**: seed 20261206168 (inside) 0.00 m at 86.3 s; seed 20261206160 (inside) 0.00 m at 56.8 s; seed 20261206128 (inside) 0.01 m at 15.4 s; seed 20261206000 (inside) 0.01 m at 35.0 s; seed 20261206174 (inside) 0.01 m at 71.7 s
- **miss 0.3**: seed 20261206020 (two) 0.00 m at 54.0 s; seed 20261206128 (inside) 0.01 m at 15.4 s; seed 20261206190 (inside) 0.01 m at 26.4 s; seed 20261206037 (two) 0.01 m at 12.3 s; seed 20261206001 (inside) 0.02 m at 27.7 s
- **miss 0.5**: seed 20261206001 (inside) 0.00 m at 27.7 s; seed 20261206128 (inside) 0.01 m at 15.4 s; seed 20261206191 (inside) 0.01 m at 9.7 s; seed 20261206140 (two) 0.01 m at 9.9 s; seed 20261206037 (two) 0.01 m at 12.4 s
- **jitter 0.08**: seed 20261206172 (inside) 0.00 m at 36.7 s; seed 20261206140 (two) 0.01 m at 19.1 s; seed 20261206128 (inside) 0.01 m at 15.4 s; seed 20261206183 (two) 0.01 m at 32.4 s; seed 20261206001 (inside) 0.01 m at 27.8 s
- **jitter 0.15**: seed 20261206039 (inside) 0.00 m at 58.3 s; seed 20261206159 (two) 0.01 m at 12.7 s; seed 20261206174 (inside) 0.01 m at 14.3 s; seed 20261206152 (two) 0.01 m at 6.1 s; seed 20261206154 (two) 0.01 m at 49.4 s
- **min_px 35**: seed 20261206140 (two) 0.00 m at 18.9 s; seed 20261206037 (two) 0.01 m at 12.4 s; seed 20261206020 (two) 0.01 m at 55.1 s; seed 20261206001 (inside) 0.01 m at 27.8 s; seed 20261206163 (inside) 0.01 m at 62.3 s
- **min_px 50**: seed 20261206140 (two) 0.00 m at 18.9 s; seed 20261206037 (two) 0.01 m at 12.4 s; seed 20261206020 (two) 0.01 m at 55.1 s; seed 20261206001 (inside) 0.01 m at 27.8 s; seed 20261206163 (inside) 0.01 m at 62.3 s
- **lens f x0.85**: seed 20261206103 (two) 0.01 m at 6.5 s; seed 20261206006 (two) 0.01 m at 51.8 s; seed 20261206128 (inside) 0.01 m at 15.4 s; seed 20261206012 (inside) 0.01 m at 25.3 s; seed 20261206096 (inside) 0.02 m at 41.1 s
- **lens f x1.15**: seed 20261206009 (two) 0.01 m at 10.1 s; seed 20261206083 (two) 0.01 m at 30.3 s; seed 20261206096 (inside) 0.01 m at 35.8 s; seed 20261206177 (inside) 0.02 m at 14.7 s; seed 20261206065 (inside) 0.02 m at 40.8 s
- **gray**: seed 20261206037 (two) 0.01 m at 12.4 s; seed 20261206001 (inside) 0.01 m at 27.8 s; seed 20261206163 (inside) 0.01 m at 62.3 s; seed 20261206039 (inside) 0.01 m at 78.6 s; seed 20261206128 (inside) 0.01 m at 15.4 s
- **slow+poor**: seed 20261206160 (inside) 0.00 m at 56.8 s; seed 20261206032 (approach) 0.00 m at 24.7 s; seed 20261206128 (inside) 0.01 m at 15.4 s; seed 20261206174 (inside) 0.01 m at 71.7 s; seed 20261206191 (inside) 0.01 m at 9.7 s
- **1Hz/0.8s retuned***: seed 20261206168 (inside) 0.00 m at 86.3 s; seed 20261206128 (inside) 0.01 m at 15.4 s; seed 20261206177 (inside) 0.01 m at 48.6 s; seed 20261206191 (inside) 0.01 m at 9.7 s; seed 20261206063 (inside) 0.01 m at 52.8 s

Farthest from the take-off point: 1.716 m (arm lens f x1.15, seed 20261206171, t 85.00 s); fence 2.0 m, layer margin 0.4 m.

CPU seconds per arm: base 85, 3Hz/0.3s 59, 2Hz/0.5s 41, 1Hz/0.8s 17, miss 0.3 82, miss 0.5 76, jitter 0.08 84, jitter 0.15 79, min_px 35 85, min_px 50 85, lens f x0.85 77, lens f x1.15 92, gray 39, slow+poor 35, 1Hz/0.8s retuned* 22

