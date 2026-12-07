# Person following: logic Monte Carlo (200 episodes per arm, 90 s each, fence 2.0 m)

Wall time 190 s on 8 processes; seeds 20261206000 .. 20261206199 in every arm (paired). Episode types: outside 56, inside 50, approach 45, two 49.

Columns: lock = time from the layer's start to the first lock (episodes with a lock); good follow = share of the time after the first lock in FOLLOW with the estimate within 0.7 m of the person the first lock was on; LOST /min = LOST entries per minute after the first lock; wrong end = two-people episodes whose estimate at 90 s is nearest the other person (of those with a lock); nearest = per-episode minimum distance drone to any person (median / 5th pct / min over episodes), split by whether that person was walking at the drone (closing >= 0.2 m/s by their own motion); adv = ticks (layer started, t >= 0.5 s) with forward > 0 while a person is within 1.5 m and 45 deg of the nose; back-off = share of the ticks with a person within 1.2 m and 45 deg ahead where forward < 0 (count of such ticks); face = deg off the nose to the followed person in FOLLOW (all ticks pooled); max r = farthest from the take-off point over all episodes.

Arm marked * is not part of the asked design: the 1 Hz arm with the layer's timing retuned (max_age_s 1.2, lock_s 4.5, lost_s 2.5) to separate the layer's timing constants from the detector rate.

### Detector rate / delay

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.9 | 0.34 | 4/49 | 0.87 / 0.02 / 0.00 | 0.82 / 0.03 / 0.00 | 0.87 / 0.03 / 0.00 | 52 | 2.0 | 82.3 (28154) | 1.0 / 15.8 | 1.71 |
| 3Hz/0.3s | 200 | 6.1 | 16.3 | 0.0 | 88.9 | 1.02 | 6/49 | 0.85 / 0.03 / 0.01 | 0.75 / 0.04 / 0.01 | 0.85 / 0.03 / 0.01 | 160 | 5.0 | 82.3 (26975) | 1.6 / 22.7 | 1.70 |
| 2Hz/0.5s | 200 | 10.6 | 22.3 | 0.5 | 72.5 | 1.09 | 10/49 | 0.86 / 0.03 / 0.01 | 0.38 / 0.03 / 0.01 | 0.87 / 0.03 / 0.01 | 11 | 0.5 | 64.4 (21974) | 2.3 / 29.0 | 1.71 |
| 1Hz/0.8s | 200 | 18.6 | 54.7 | 5.5 | 47.1 | 0.89 | 10/49 | 0.81 / 0.02 / 0.00 | 0.24 / 0.03 / 0.01 | 0.81 / 0.03 / 0.00 | 0 | 0.0 | 52.4 (21187) | 4.1 / 51.8 | 1.70 |
| 1Hz/0.8s retuned* | 200 | 18.6 | 53.9 | 5.5 | 46.9 | 0.92 | 14/49 | 0.81 / 0.03 / 0.00 | 0.24 / 0.03 / 0.01 | 0.81 / 0.03 / 0.00 | 0 | 0.0 | 53.3 (21271) | 4.0 / 55.8 | 1.70 |

### Miss rate

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.9 | 0.34 | 4/49 | 0.87 / 0.02 / 0.00 | 0.82 / 0.03 / 0.00 | 0.87 / 0.03 / 0.00 | 52 | 2.0 | 82.3 (28154) | 1.0 / 15.8 | 1.71 |
| miss 0.3 | 200 | 5.8 | 14.7 | 0.0 | 90.5 | 1.54 | 7/49 | 0.84 / 0.03 / 0.01 | 0.78 / 0.03 / 0.01 | 0.85 / 0.03 / 0.01 | 84 | 4.5 | 83.0 (28010) | 1.3 / 20.7 | 1.71 |
| miss 0.5 | 200 | 8.8 | 21.5 | 0.0 | 76.6 | 6.33 | 8/49 | 0.81 / 0.02 / 0.01 | 0.69 / 0.03 / 0.01 | 0.81 / 0.02 / 0.01 | 325 | 10.0 | 80.4 (26054) | 1.8 / 27.5 | 1.70 |

### Box jitter

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.9 | 0.34 | 4/49 | 0.87 / 0.02 / 0.00 | 0.82 / 0.03 / 0.00 | 0.87 / 0.03 / 0.00 | 52 | 2.0 | 82.3 (28154) | 1.0 / 15.8 | 1.71 |
| jitter 0.08 | 200 | 5.2 | 13.3 | 0.0 | 90.6 | 0.68 | 5/49 | 0.89 / 0.04 / 0.00 | 0.80 / 0.04 / 0.00 | 0.90 / 0.04 / 0.01 | 108 | 4.5 | 80.4 (27277) | 2.0 / 16.4 | 1.71 |
| jitter 0.15 | 200 | 6.0 | 15.9 | 0.0 | 54.2 | 5.05 | 13/49 | 0.86 / 0.03 / 0.00 | 0.72 / 0.03 / 0.01 | 0.87 / 0.03 / 0.00 | 91 | 7.5 | 73.6 (23966) | 4.2 / 28.4 | 1.69 |

### Smallest person found (min_in_px)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.9 | 0.34 | 4/49 | 0.87 / 0.02 / 0.00 | 0.82 / 0.03 / 0.00 | 0.87 / 0.03 / 0.00 | 52 | 2.0 | 82.3 (28154) | 1.0 / 15.8 | 1.71 |
| min_px 35 | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.36 | 4/49 | 0.87 / 0.03 / 0.00 | 0.82 / 0.03 / 0.00 | 0.87 / 0.03 / 0.00 | 52 | 2.0 | 82.1 (28169) | 1.0 / 15.8 | 1.71 |
| min_px 50 | 200 | 4.8 | 13.1 | 0.0 | 94.3 | 0.40 | 6/49 | 0.86 / 0.03 / 0.01 | 0.82 / 0.04 / 0.02 | 0.86 / 0.03 / 0.01 | 48 | 3.0 | 82.5 (27804) | 1.1 / 16.7 | 1.71 |

### Lens calibration (f believed / true)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lens f x0.85 | 200 | 4.5 | 13.1 | 0.0 | 82.0 | 0.31 | 4/49 | 0.93 / 0.02 / 0.01 | 0.86 / 0.04 / 0.01 | 0.93 / 0.03 / 0.01 | 91 | 1.0 | 73.1 (25372) | 0.9 / 14.0 | 1.70 |
| base | 200 | 4.7 | 13.1 | 0.0 | 95.9 | 0.34 | 4/49 | 0.87 / 0.02 / 0.00 | 0.82 / 0.03 / 0.00 | 0.87 / 0.03 / 0.00 | 52 | 2.0 | 82.3 (28154) | 1.0 / 15.8 | 1.71 |
| lens f x1.15 | 200 | 4.7 | 13.1 | 0.0 | 93.1 | 0.35 | 6/49 | 0.85 / 0.02 / 0.01 | 0.74 / 0.03 / 0.01 | 0.86 / 0.03 / 0.01 | 89 | 6.0 | 87.7 (30982) | 1.1 / 19.5 | 1.71 |

### Colour vs gray frames

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.9 | 0.34 | 4/49 | 0.87 / 0.02 / 0.00 | 0.82 / 0.03 / 0.00 | 0.87 / 0.03 / 0.00 | 52 | 2.0 | 82.3 (28154) | 1.0 / 15.8 | 1.71 |
| gray | 200 | 4.7 | 13.1 | 0.0 | 93.2 | 0.45 | 9/49 | 0.87 / 0.03 / 0.00 | 0.81 / 0.03 / 0.00 | 0.87 / 0.03 / 0.01 | 19 | 1.0 | 81.8 (28086) | 1.0 / 24.6 | 1.71 |

### Slow and poor (2 Hz, 0.5 s, miss 0.3, jitter 0.08)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.9 | 0.34 | 4/49 | 0.87 / 0.02 / 0.00 | 0.82 / 0.03 / 0.00 | 0.87 / 0.03 / 0.00 | 52 | 2.0 | 82.3 (28154) | 1.0 / 15.8 | 1.71 |
| slow+poor | 200 | 13.6 | 38.0 | 3.0 | 49.9 | 4.69 | 15/49 | 0.86 / 0.02 / 0.01 | 0.31 / 0.03 / 0.01 | 0.86 / 0.02 / 0.01 | 0 | 0.0 | 57.1 (20446) | 3.6 / 38.0 | 1.69 |

### By episode type: base

| type | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| outside | 56 | 5.9 | 14.1 | 0.0 | 98.6 | 0.00 | - | 2.55 / 1.85 / 1.78 | 3.09 / 1.96 / 1.86 | 2.55 / 1.85 / 1.78 | 0 | 0.0 | - (0) | 0.8 / 8.6 | 1.71 |
| inside | 50 | 5.9 | 12.7 | 0.0 | 92.2 | 0.67 | - | 0.20 / 0.01 / 0.00 | 0.22 / 0.02 / 0.00 | 0.21 / 0.02 / 0.01 | 4 | 2.0 | 82.6 (17129) | 2.9 / 24.7 | 1.69 |
| approach | 45 | 5.5 | 13.2 | 0.0 | 99.7 | 0.05 | - | 0.95 / 0.67 / 0.64 | 0.95 / 0.67 / 0.64 | 0.95 / 0.67 / 0.64 | 0 | 0.0 | 100.0 (1715) | 0.5 / 1.8 | 1.47 |
| two | 49 | 0.9 | 7.7 | 0.0 | 93.1 | 0.65 | 4/49 | 0.32 / 0.02 / 0.00 | 0.33 / 0.03 / 0.02 | 0.32 / 0.02 / 0.00 | 48 | 6.1 | 78.6 (9310) | 1.4 / 26.0 | 1.69 |

### By episode type: slow+poor

| type | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| outside | 56 | 13.1 | 30.7 | 3.6 | 44.5 | 4.17 | - | 4.04 / 3.37 / 3.28 | - / - / - | 4.04 / 3.37 / 3.28 | 0 | 0.0 | - (0) | 4.7 / 22.4 | 0.14 |
| inside | 50 | 19.9 | 52.5 | 8.0 | 47.3 | 4.31 | - | 0.13 / 0.01 / 0.01 | 0.14 / 0.02 / 0.01 | 0.13 / 0.01 / 0.01 | 0 | 0.0 | 59.9 (10191) | 9.9 / 46.6 | 1.69 |
| approach | 45 | 13.6 | 21.1 | 0.0 | 74.3 | 5.15 | - | 0.93 / 0.64 / 0.61 | 0.93 / 0.64 / 0.61 | 0.93 / 0.64 / 0.61 | 0 | 0.0 | 87.8 (2102) | 1.0 / 4.6 | 1.44 |
| two | 49 | 11.1 | 29.4 | 0.0 | 35.9 | 5.11 | 15/49 | 0.21 / 0.01 / 0.01 | 0.10 / 0.03 / 0.01 | 0.25 / 0.01 / 0.01 | 0 | 0.0 | 45.7 (8153) | 7.1 / 98.7 | 1.69 |

### Nearest distance: the layer vs a drone that stays at the take-off point (median per-episode minimum, m)

Following an outside or approaching person brings the drone nearer to them by design (standoff 2 m); the inside and two-people columns show whether the layer keeps the drone away from people who walk through the cage.

| arm | outside layer / hover | inside layer / hover | approach layer / hover | two layer / hover |
|---|---|---|---|---|
| base | 2.55 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.32 / 0.10 |
| 3Hz/0.3s | 2.57 / 4.17 | 0.14 / 0.06 | 0.93 / 2.27 | 0.32 / 0.10 |
| 2Hz/0.5s | 4.04 / 4.17 | 0.22 / 0.06 | 0.92 / 0.90 | 0.23 / 0.10 |
| 1Hz/0.8s | 4.04 / 4.17 | 0.08 / 0.06 | 0.89 / 0.90 | 0.14 / 0.10 |
| miss 0.3 | 2.56 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.29 / 0.10 |
| miss 0.5 | 2.55 / 4.17 | 0.13 / 0.06 | 0.89 / 2.19 | 0.20 / 0.10 |
| jitter 0.08 | 2.56 / 4.17 | 0.23 / 0.06 | 0.98 / 2.20 | 0.31 / 0.10 |
| jitter 0.15 | 2.67 / 4.17 | 0.25 / 0.06 | 0.96 / 1.70 | 0.26 / 0.10 |
| min_px 35 | 2.55 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.33 / 0.10 |
| min_px 50 | 2.56 / 4.17 | 0.19 / 0.06 | 0.95 / 2.27 | 0.39 / 0.10 |
| lens f x0.85 | 2.61 / 4.17 | 0.24 / 0.06 | 0.98 / 1.93 | 0.33 / 0.10 |
| lens f x1.15 | 2.54 / 4.17 | 0.17 / 0.06 | 0.92 / 2.32 | 0.30 / 0.10 |
| gray | 2.55 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.33 / 0.10 |
| slow+poor | 4.04 / 4.17 | 0.13 / 0.06 | 0.93 / 0.90 | 0.21 / 0.10 |
| 1Hz/0.8s retuned* | 4.04 / 4.17 | 0.08 / 0.06 | 0.89 / 0.90 | 0.20 / 0.10 |

### Advance violations (forward > 0 with a person within 1.5 m, 45 deg): the closest violation tick of the 6 worst episodes, by arm (all of them in the csv: adv_worst_t / adv_worst_note / adv_worst_d)

Distribution of the closest violation distance over episodes with any: base 2 under 1.0 m / 2 under 1.2 m, 3Hz/0.3s 7 under 1.0 m / 8 under 1.2 m, 2Hz/0.5s 1 under 1.0 m / 1 under 1.2 m, 1Hz/0.8s 0 under 1.0 m / 0 under 1.2 m, miss 0.3 4 under 1.0 m / 6 under 1.2 m, miss 0.5 12 under 1.0 m / 14 under 1.2 m, jitter 0.08 4 under 1.0 m / 4 under 1.2 m, jitter 0.15 4 under 1.0 m / 5 under 1.2 m, min_px 35 2 under 1.0 m / 2 under 1.2 m, min_px 50 4 under 1.0 m / 4 under 1.2 m, lens f x0.85 2 under 1.0 m / 2 under 1.2 m, lens f x1.15 2 under 1.0 m / 2 under 1.2 m, gray 1 under 1.0 m / 1 under 1.2 m, slow+poor 0 under 1.0 m / 0 under 1.2 m, 1Hz/0.8s retuned* 0 under 1.0 m / 0 under 1.2 m

- **base**: 4 episodes, 52 ticks; by state|note {'FOLLOW|person: following': 52}; closest: seed 20261206020 (two) t 50.80 s FOLLOW 'person: following' at 0.12 m; seed 20261206179 (two) t 78.00 s FOLLOW 'person: following' at 0.21 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m; seed 20261206156 (two) t 61.95 s FOLLOW 'person: following' at 1.43 m
- **3Hz/0.3s**: 10 episodes, 160 ticks; by state|note {'FOLLOW|person: following': 138, 'SEARCH|waypoint 0': 22}; closest: seed 20261206083 (two) t 66.45 s SEARCH 'waypoint 0' at 0.10 m; seed 20261206125 (two) t 14.00 s FOLLOW 'person: following' at 0.14 m; seed 20261206152 (two) t 34.85 s FOLLOW 'person: following' at 0.17 m; seed 20261206037 (two) t 35.50 s FOLLOW 'person: following' at 0.21 m; seed 20261206020 (two) t 49.55 s FOLLOW 'person: following' at 0.25 m; seed 20261206156 (two) t 80.85 s FOLLOW 'person: following' at 0.37 m
- **2Hz/0.5s**: 1 episodes, 11 ticks; by state|note {'FOLLOW|person: following': 11}; closest: seed 20261206183 (two) t 2.60 s FOLLOW 'person: following' at 0.64 m
- **miss 0.3**: 9 episodes, 84 ticks; by state|note {'FOLLOW|person: following': 84}; closest: seed 20261206152 (two) t 67.20 s FOLLOW 'person: following' at 0.03 m; seed 20261206020 (two) t 50.10 s FOLLOW 'person: following' at 0.12 m; seed 20261206037 (two) t 28.75 s FOLLOW 'person: following' at 0.67 m; seed 20261206049 (two) t 49.00 s FOLLOW 'person: following' at 0.89 m; seed 20261206146 (two) t 25.45 s FOLLOW 'person: following' at 1.18 m; seed 20261206083 (two) t 49.50 s FOLLOW 'person: following' at 1.20 m
- **miss 0.5**: 20 episodes, 325 ticks; by state|note {'FOLLOW|person: following': 318, 'SEARCH|waypoint 0': 7}; closest: seed 20261206037 (two) t 11.45 s FOLLOW 'person: following' at 0.04 m; seed 20261206086 (two) t 67.60 s FOLLOW 'person: following' at 0.05 m; seed 20261206020 (two) t 51.25 s FOLLOW 'person: following' at 0.10 m; seed 20261206016 (two) t 5.50 s FOLLOW 'person: following' at 0.14 m; seed 20261206187 (two) t 44.00 s FOLLOW 'person: following' at 0.18 m; seed 20261206018 (two) t 78.45 s FOLLOW 'person: following' at 0.20 m
- **jitter 0.08**: 9 episodes, 108 ticks; by state|note {'FOLLOW|person: following': 108}; closest: seed 20261206037 (two) t 82.10 s FOLLOW 'person: following' at 0.04 m; seed 20261206020 (two) t 49.40 s FOLLOW 'person: following' at 0.15 m; seed 20261206183 (two) t 14.60 s FOLLOW 'person: following' at 0.23 m; seed 20261206152 (two) t 33.95 s FOLLOW 'person: following' at 0.52 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.22 m; seed 20261206156 (two) t 30.15 s FOLLOW 'person: following' at 1.32 m
- **jitter 0.15**: 15 episodes, 91 ticks; by state|note {'FOLLOW|person: following': 91}; closest: seed 20261206125 (two) t 13.30 s FOLLOW 'person: following' at 0.24 m; seed 20261206037 (two) t 35.25 s FOLLOW 'person: following' at 0.35 m; seed 20261206103 (two) t 18.90 s FOLLOW 'person: following' at 0.49 m; seed 20261206172 (inside) t 58.95 s FOLLOW 'person: following' at 0.85 m; seed 20261206134 (approach) t 27.30 s FOLLOW 'person: following' at 1.17 m; seed 20261206140 (two) t 69.20 s FOLLOW 'person: following' at 1.27 m
- **min_px 35**: 4 episodes, 52 ticks; by state|note {'FOLLOW|person: following': 52}; closest: seed 20261206020 (two) t 50.80 s FOLLOW 'person: following' at 0.12 m; seed 20261206179 (two) t 78.00 s FOLLOW 'person: following' at 0.21 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m; seed 20261206156 (two) t 61.95 s FOLLOW 'person: following' at 1.43 m
- **min_px 50**: 6 episodes, 48 ticks; by state|note {'FOLLOW|person: following': 48}; closest: seed 20261206179 (two) t 77.70 s FOLLOW 'person: following' at 0.02 m; seed 20261206159 (two) t 13.45 s FOLLOW 'person: following' at 0.03 m; seed 20261206020 (two) t 50.80 s FOLLOW 'person: following' at 0.12 m; seed 20261206066 (two) t 83.45 s FOLLOW 'person: following' at 0.52 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m; seed 20261206156 (two) t 61.95 s FOLLOW 'person: following' at 1.43 m
- **lens f x0.85**: 2 episodes, 91 ticks; by state|note {'FOLLOW|person: following': 91}; closest: seed 20261206020 (two) t 49.00 s FOLLOW 'person: following' at 0.05 m; seed 20261206086 (two) t 45.60 s FOLLOW 'person: following' at 0.12 m
- **lens f x1.15**: 12 episodes, 89 ticks; by state|note {'FOLLOW|person: following': 89}; closest: seed 20261206020 (two) t 50.70 s FOLLOW 'person: following' at 0.04 m; seed 20261206156 (two) t 73.55 s FOLLOW 'person: following' at 0.05 m; seed 20261206007 (two) t 33.65 s FOLLOW 'person: following' at 1.22 m; seed 20261206089 (two) t 87.10 s FOLLOW 'person: following' at 1.36 m; seed 20261206146 (two) t 2.15 s FOLLOW 'person: following' at 1.36 m; seed 20261206035 (approach) t 16.35 s FOLLOW 'person: following' at 1.41 m
- **gray**: 2 episodes, 19 ticks; by state|note {'FOLLOW|person: following': 19}; closest: seed 20261206156 (two) t 73.00 s FOLLOW 'person: following' at 0.28 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m

### Ticks with a person within 1.2 m ahead and no backing off (state|note|forward), by arm

- **base**: {'FOLLOW|person: backing off|fwd 0': 4132, 'SEARCH|target search|fwd 0': 382, 'LOST|person: lost|fwd 0': 143, 'FOLLOW|person: holding|fwd 0': 138, 'SEARCH|person: backing off|fwd 0': 74, 'FOLLOW|person: following|fwd +': 46}
- **3Hz/0.3s**: {'FOLLOW|person: backing off|fwd 0': 3344, 'SEARCH|target search|fwd 0': 655, 'LOST|person: lost|fwd 0': 248, 'FOLLOW|person: holding|fwd 0': 234, 'LOST|person: backing off|fwd 0': 130, 'FOLLOW|person: following|fwd +': 121}
- **2Hz/0.5s**: {'FOLLOW|person: backing off|fwd 0': 4689, 'SEARCH|target search|fwd 0': 1014, 'FOLLOW|person: detector slow|fwd 0': 865, 'FOLLOW|person: holding|fwd 0': 470, 'LOST|person: lost|fwd 0': 384, 'SEARCH|person: backing off|fwd 0': 230}
- **1Hz/0.8s**: {'SEARCH|target search|fwd 0': 4992, 'FOLLOW|person: detector slow|fwd 0': 2055, 'FOLLOW|person: holding|fwd 0': 1121, 'FOLLOW|person: backing off|fwd 0': 989, 'LOST|person: lost|fwd 0': 397, 'FAILED|target not found|fwd 0': 253}
- **miss 0.3**: {'FOLLOW|person: backing off|fwd 0': 3603, 'SEARCH|target search|fwd 0': 503, 'LOST|person: lost|fwd 0': 164, 'FOLLOW|person: holding|fwd 0': 162, 'SEARCH|person: backing off|fwd 0': 112, 'LOST|person: backing off|fwd 0': 106}
- **miss 0.5**: {'FOLLOW|person: backing off|fwd 0': 2613, 'SEARCH|target search|fwd 0': 972, 'LOST|person: lost|fwd 0': 666, 'LOST|person: backing off|fwd 0': 203, 'FOLLOW|person: following|fwd +': 201, 'FOLLOW|person: holding|fwd 0': 186}
- **jitter 0.08**: {'FOLLOW|person: backing off|fwd 0': 4161, 'SEARCH|target search|fwd 0': 424, 'FOLLOW|person: holding|fwd 0': 239, 'LOST|person: backing off|fwd 0': 169, 'LOST|person: lost|fwd 0': 157, 'FOLLOW|person: following|fwd +': 91}
- **jitter 0.15**: {'FOLLOW|person: backing off|fwd 0': 4814, 'SEARCH|target search|fwd 0': 529, 'FOLLOW|person: holding|fwd 0': 386, 'LOST|person: backing off|fwd 0': 296, 'LOST|person: lost|fwd 0': 123, 'SEARCH|person: backing off|fwd 0': 103}
- **min_px 35**: {'FOLLOW|person: backing off|fwd 0': 4129, 'SEARCH|target search|fwd 0': 382, 'LOST|person: lost|fwd 0': 140, 'FOLLOW|person: holding|fwd 0': 134, 'LOST|person: backing off|fwd 0': 98, 'SEARCH|person: backing off|fwd 0': 74}
- **min_px 50**: {'FOLLOW|person: backing off|fwd 0': 4031, 'SEARCH|target search|fwd 0': 386, 'LOST|person: lost|fwd 0': 144, 'FOLLOW|person: holding|fwd 0': 113, 'SEARCH|person: backing off|fwd 0': 74, 'LOST|person: backing off|fwd 0': 49}
- **lens f x0.85**: {'FOLLOW|person: backing off|fwd 0': 6036, 'SEARCH|target search|fwd 0': 368, 'LOST|person: backing off|fwd 0': 132, 'FOLLOW|person: holding|fwd 0': 95, 'FOLLOW|person: following|fwd +': 91, 'LOST|person: lost|fwd 0': 50}
- **lens f x1.15**: {'FOLLOW|person: backing off|fwd 0': 2533, 'SEARCH|target search|fwd 0': 471, 'FOLLOW|person: holding|fwd 0': 350, 'LOST|person: lost|fwd 0': 126, 'FOLLOW|person: someone ahead|fwd 0': 110, 'LOST|person: backing off|fwd 0': 106}
- **gray**: {'FOLLOW|person: backing off|fwd 0': 4250, 'SEARCH|target search|fwd 0': 383, 'LOST|person: lost|fwd 0': 150, 'FOLLOW|person: holding|fwd 0': 143, 'LOST|person: backing off|fwd 0': 111, 'FOLLOW|person: someone ahead|fwd 0': 35}
- **slow+poor**: {'SEARCH|target search|fwd 0': 2843, 'FOLLOW|person: backing off|fwd 0': 2553, 'LOST|person: lost|fwd 0': 1224, 'FOLLOW|person: detector slow|fwd 0': 1057, 'FOLLOW|person: holding|fwd 0': 511, 'SEARCH|person: backing off|fwd 0': 303}
- **1Hz/0.8s retuned***: {'SEARCH|target search|fwd 0': 4786, 'FOLLOW|person: detector slow|fwd 0': 1988, 'FOLLOW|person: holding|fwd 0': 1141, 'FOLLOW|person: backing off|fwd 0': 1079, 'LOST|person: lost|fwd 0': 440, 'FAILED|target not found|fwd 0': 247}

### Closest approaches (5 lowest per-episode minimum distances), by arm

- **base**: seed 20261206016 (two) 0.00 m at 15.4 s; seed 20261206131 (inside) 0.00 m at 71.3 s; seed 20261206077 (inside) 0.01 m at 35.4 s; seed 20261206037 (two) 0.01 m at 70.2 s; seed 20261206012 (inside) 0.01 m at 46.9 s
- **3Hz/0.3s**: seed 20261206089 (two) 0.01 m at 36.7 s; seed 20261206177 (inside) 0.01 m at 22.9 s; seed 20261206187 (two) 0.01 m at 54.0 s; seed 20261206120 (two) 0.02 m at 81.2 s; seed 20261206118 (two) 0.02 m at 9.2 s
- **2Hz/0.5s**: seed 20261206131 (inside) 0.01 m at 31.7 s; seed 20261206121 (two) 0.01 m at 89.8 s; seed 20261206009 (two) 0.01 m at 61.2 s; seed 20261206198 (inside) 0.01 m at 44.8 s; seed 20261206096 (inside) 0.02 m at 23.0 s
- **1Hz/0.8s**: seed 20261206065 (inside) 0.00 m at 70.8 s; seed 20261206172 (inside) 0.01 m at 35.6 s; seed 20261206146 (two) 0.01 m at 51.1 s; seed 20261206070 (inside) 0.01 m at 36.3 s; seed 20261206128 (inside) 0.02 m at 15.4 s
- **miss 0.3**: seed 20261206077 (inside) 0.01 m at 53.1 s; seed 20261206065 (inside) 0.01 m at 41.2 s; seed 20261206177 (inside) 0.01 m at 22.8 s; seed 20261206069 (two) 0.01 m at 28.1 s; seed 20261206070 (inside) 0.01 m at 88.0 s
- **miss 0.5**: seed 20261206065 (inside) 0.01 m at 75.5 s; seed 20261206037 (two) 0.01 m at 12.2 s; seed 20261206174 (inside) 0.01 m at 89.6 s; seed 20261206000 (inside) 0.01 m at 70.8 s; seed 20261206120 (two) 0.01 m at 79.1 s
- **jitter 0.08**: seed 20261206120 (two) 0.00 m at 81.1 s; seed 20261206177 (inside) 0.01 m at 22.4 s; seed 20261206147 (inside) 0.01 m at 47.9 s; seed 20261206190 (inside) 0.01 m at 63.6 s; seed 20261206146 (two) 0.01 m at 44.6 s
- **jitter 0.15**: seed 20261206086 (two) 0.00 m at 37.0 s; seed 20261206158 (inside) 0.01 m at 70.4 s; seed 20261206022 (inside) 0.01 m at 14.5 s; seed 20261206020 (two) 0.01 m at 49.6 s; seed 20261206128 (inside) 0.01 m at 54.4 s
- **min_px 35**: seed 20261206016 (two) 0.00 m at 15.4 s; seed 20261206131 (inside) 0.00 m at 71.3 s; seed 20261206077 (inside) 0.01 m at 35.4 s; seed 20261206037 (two) 0.01 m at 70.2 s; seed 20261206012 (inside) 0.01 m at 46.9 s
- **min_px 50**: seed 20261206077 (inside) 0.01 m at 35.4 s; seed 20261206179 (two) 0.01 m at 77.6 s; seed 20261206020 (two) 0.01 m at 54.5 s; seed 20261206012 (inside) 0.01 m at 46.9 s; seed 20261206069 (two) 0.01 m at 7.3 s
- **lens f x0.85**: seed 20261206103 (two) 0.01 m at 6.5 s; seed 20261206016 (two) 0.01 m at 16.0 s; seed 20261206085 (inside) 0.01 m at 74.7 s; seed 20261206089 (two) 0.01 m at 40.7 s; seed 20261206146 (two) 0.01 m at 47.8 s
- **lens f x1.15**: seed 20261206016 (two) 0.01 m at 15.0 s; seed 20261206146 (two) 0.01 m at 44.7 s; seed 20261206163 (inside) 0.01 m at 37.0 s; seed 20261206055 (inside) 0.01 m at 54.8 s; seed 20261206172 (inside) 0.01 m at 36.5 s
- **gray**: seed 20261206131 (inside) 0.00 m at 71.3 s; seed 20261206077 (inside) 0.01 m at 35.4 s; seed 20261206146 (two) 0.01 m at 44.4 s; seed 20261206012 (inside) 0.01 m at 46.9 s; seed 20261206069 (two) 0.01 m at 7.3 s
- **slow+poor**: seed 20261206037 (two) 0.01 m at 53.3 s; seed 20261206016 (two) 0.01 m at 22.3 s; seed 20261206152 (two) 0.01 m at 6.2 s; seed 20261206179 (two) 0.01 m at 28.5 s; seed 20261206167 (inside) 0.01 m at 40.5 s
- **1Hz/0.8s retuned***: seed 20261206065 (inside) 0.00 m at 70.8 s; seed 20261206172 (inside) 0.01 m at 35.6 s; seed 20261206190 (inside) 0.01 m at 88.1 s; seed 20261206070 (inside) 0.01 m at 36.3 s; seed 20261206128 (inside) 0.02 m at 15.4 s

Farthest from the take-off point: 1.711 m (arm lens f x1.15, seed 20261206171, t 85.00 s); fence 2.0 m, layer margin 0.4 m.

CPU seconds per arm: base 133, 3Hz/0.3s 94, 2Hz/0.5s 56, 1Hz/0.8s 34, miss 0.3 128, miss 0.5 111, jitter 0.08 131, jitter 0.15 130, min_px 35 135, min_px 50 130, lens f x0.85 120, lens f x1.15 143, gray 65, slow+poor 54, 1Hz/0.8s retuned* 34

