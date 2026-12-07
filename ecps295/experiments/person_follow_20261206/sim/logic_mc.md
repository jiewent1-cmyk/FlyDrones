# Person following: logic Monte Carlo (200 episodes per arm, 90 s each, fence 2.0 m)

Wall time 112 s on 8 processes; seeds 20261206000 .. 20261206199 in every arm (paired). Episode types: outside 56, inside 50, approach 45, two 49.

Columns: lock = time from the layer's start to the first lock (episodes with a lock); good follow = share of the time after the first lock in FOLLOW with the estimate within 0.7 m of the person the first lock was on; LOST /min = LOST entries per minute after the first lock; wrong end = two-people episodes whose estimate at 90 s is nearest the other person (of those with a lock); nearest = per-episode minimum distance drone to any person (median / 5th pct / min over episodes), split by whether that person was walking at the drone (closing >= 0.2 m/s by their own motion); adv = ticks (layer started, t >= 0.5 s) with forward > 0 while a person is within 1.5 m and 45 deg of the nose; back-off = share of the ticks with a person within 1.2 m and 45 deg ahead where forward < 0 (count of such ticks); face = deg off the nose to the followed person in FOLLOW (all ticks pooled); max r = farthest from the take-off point over all episodes.

Arm marked * is not part of the asked design: the 1 Hz arm with the layer's timing retuned (max_age_s 1.2, lock_s 4.5, lost_s 2.5) to separate the layer's timing constants from the detector rate.

### Detector rate / delay

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.34 | 4/49 | 0.87 / 0.03 / 0.00 | 0.82 / 0.04 / 0.00 | 0.87 / 0.03 / 0.00 | 50 | 1.5 | 82.3 (27869) | 1.0 / 15.6 | 1.71 |
| 3Hz/0.3s | 200 | 6.1 | 16.3 | 0.0 | 89.1 | 1.00 | 6/49 | 0.85 / 0.02 / 0.01 | 0.75 / 0.04 / 0.01 | 0.85 / 0.03 / 0.01 | 160 | 5.0 | 81.9 (26774) | 1.6 / 22.6 | 1.70 |
| 2Hz/0.5s | 200 | 10.6 | 22.3 | 0.5 | 72.7 | 0.99 | 15/49 | 0.86 / 0.04 / 0.01 | 0.40 / 0.03 / 0.01 | 0.87 / 0.04 / 0.01 | 11 | 0.5 | 64.1 (22151) | 2.3 / 29.8 | 1.70 |
| 1Hz/0.8s | 200 | 18.6 | 54.7 | 5.5 | 48.0 | 0.84 | 12/49 | 0.81 / 0.03 / 0.00 | 0.24 / 0.03 / 0.01 | 0.81 / 0.03 / 0.00 | 0 | 0.0 | 53.2 (21154) | 4.0 / 51.4 | 1.69 |
| 1Hz/0.8s retuned* | 200 | 18.6 | 53.9 | 5.5 | 47.7 | 0.85 | 17/49 | 0.83 / 0.03 / 0.00 | 0.25 / 0.03 / 0.01 | 0.83 / 0.03 / 0.00 | 0 | 0.0 | 53.7 (21011) | 3.9 / 53.5 | 1.69 |

### Miss rate

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.34 | 4/49 | 0.87 / 0.03 / 0.00 | 0.82 / 0.04 / 0.00 | 0.87 / 0.03 / 0.00 | 50 | 1.5 | 82.3 (27869) | 1.0 / 15.6 | 1.71 |
| miss 0.3 | 200 | 5.8 | 14.7 | 0.0 | 90.4 | 1.51 | 7/49 | 0.84 / 0.03 / 0.01 | 0.78 / 0.03 / 0.01 | 0.85 / 0.03 / 0.01 | 92 | 5.5 | 83.1 (27847) | 1.3 / 21.1 | 1.71 |
| miss 0.5 | 200 | 8.8 | 21.5 | 0.0 | 76.3 | 6.31 | 11/49 | 0.81 / 0.02 / 0.01 | 0.69 / 0.03 / 0.01 | 0.81 / 0.02 / 0.01 | 297 | 9.0 | 81.9 (25631) | 1.9 / 30.3 | 1.71 |

### Box jitter

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.34 | 4/49 | 0.87 / 0.03 / 0.00 | 0.82 / 0.04 / 0.00 | 0.87 / 0.03 / 0.00 | 50 | 1.5 | 82.3 (27869) | 1.0 / 15.6 | 1.71 |
| jitter 0.08 | 200 | 5.2 | 13.3 | 0.0 | 91.2 | 0.59 | 5/49 | 0.91 / 0.06 / 0.00 | 0.80 / 0.06 / 0.01 | 0.91 / 0.06 / 0.00 | 95 | 4.0 | 81.2 (27563) | 2.0 / 16.1 | 1.71 |
| jitter 0.15 | 200 | 6.0 | 15.9 | 0.0 | 56.7 | 4.42 | 12/49 | 0.88 / 0.05 / 0.01 | 0.73 / 0.06 / 0.01 | 0.88 / 0.05 / 0.01 | 102 | 7.5 | 72.6 (24599) | 4.1 / 29.3 | 1.69 |

### Smallest person found (min_in_px)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.34 | 4/49 | 0.87 / 0.03 / 0.00 | 0.82 / 0.04 / 0.00 | 0.87 / 0.03 / 0.00 | 50 | 1.5 | 82.3 (27869) | 1.0 / 15.6 | 1.71 |
| min_px 35 | 200 | 4.7 | 13.1 | 0.0 | 95.7 | 0.35 | 4/49 | 0.87 / 0.03 / 0.00 | 0.82 / 0.03 / 0.00 | 0.87 / 0.03 / 0.00 | 50 | 1.5 | 82.1 (27899) | 1.0 / 15.6 | 1.71 |
| min_px 50 | 200 | 4.8 | 13.1 | 0.0 | 94.2 | 0.38 | 7/49 | 0.86 / 0.03 / 0.01 | 0.82 / 0.04 / 0.02 | 0.86 / 0.03 / 0.01 | 46 | 2.5 | 82.3 (27780) | 1.1 / 16.9 | 1.71 |

### Lens calibration (f believed / true)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lens f x0.85 | 200 | 4.5 | 13.1 | 0.0 | 82.1 | 0.29 | 4/49 | 0.93 / 0.03 / 0.01 | 0.86 / 0.04 / 0.01 | 0.93 / 0.03 / 0.01 | 91 | 1.0 | 73.3 (25365) | 0.9 / 13.9 | 1.70 |
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.34 | 4/49 | 0.87 / 0.03 / 0.00 | 0.82 / 0.04 / 0.00 | 0.87 / 0.03 / 0.00 | 50 | 1.5 | 82.3 (27869) | 1.0 / 15.6 | 1.71 |
| lens f x1.15 | 200 | 4.7 | 13.1 | 0.0 | 93.1 | 0.35 | 5/49 | 0.85 / 0.02 / 0.01 | 0.74 / 0.03 / 0.01 | 0.86 / 0.03 / 0.01 | 91 | 7.0 | 87.8 (31195) | 1.1 / 19.5 | 1.71 |

### Colour vs gray frames

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.34 | 4/49 | 0.87 / 0.03 / 0.00 | 0.82 / 0.04 / 0.00 | 0.87 / 0.03 / 0.00 | 50 | 1.5 | 82.3 (27869) | 1.0 / 15.6 | 1.71 |
| gray | 200 | 4.7 | 13.1 | 0.0 | 92.1 | 0.41 | 15/49 | 0.87 / 0.03 / 0.00 | 0.81 / 0.04 / 0.00 | 0.87 / 0.03 / 0.01 | 4 | 0.5 | 83.1 (29205) | 1.1 / 31.7 | 1.71 |

### Slow and poor (2 Hz, 0.5 s, miss 0.3, jitter 0.08)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.34 | 4/49 | 0.87 / 0.03 / 0.00 | 0.82 / 0.04 / 0.00 | 0.87 / 0.03 / 0.00 | 50 | 1.5 | 82.3 (27869) | 1.0 / 15.6 | 1.71 |
| slow+poor | 200 | 13.6 | 38.0 | 3.0 | 50.9 | 4.63 | 17/49 | 0.85 / 0.02 / 0.00 | 0.34 / 0.03 / 0.01 | 0.85 / 0.02 / 0.00 | 0 | 0.0 | 57.4 (20594) | 3.5 / 37.5 | 1.69 |

### By episode type: base

| type | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| outside | 56 | 5.9 | 14.1 | 0.0 | 98.6 | 0.00 | - | 2.55 / 1.85 / 1.78 | 3.09 / 1.96 / 1.86 | 2.55 / 1.85 / 1.78 | 0 | 0.0 | - (0) | 0.8 / 8.6 | 1.71 |
| inside | 50 | 5.9 | 12.7 | 0.0 | 92.2 | 0.66 | - | 0.20 / 0.01 / 0.00 | 0.22 / 0.02 / 0.00 | 0.21 / 0.02 / 0.01 | 4 | 2.0 | 82.6 (17054) | 2.9 / 24.6 | 1.69 |
| approach | 45 | 5.5 | 13.2 | 0.0 | 99.8 | 0.05 | - | 0.95 / 0.67 / 0.64 | 0.95 / 0.67 / 0.64 | 0.95 / 0.67 / 0.64 | 0 | 0.0 | 100.0 (1715) | 0.5 / 1.8 | 1.47 |
| two | 49 | 0.9 | 7.7 | 0.0 | 92.7 | 0.65 | 4/49 | 0.32 / 0.02 / 0.00 | 0.33 / 0.03 / 0.02 | 0.32 / 0.02 / 0.00 | 46 | 4.1 | 78.4 (9100) | 1.4 / 26.0 | 1.69 |

### By episode type: slow+poor

| type | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| outside | 56 | 13.1 | 30.7 | 3.6 | 43.8 | 4.17 | - | 4.04 / 3.37 / 3.28 | - / - / - | 4.04 / 3.37 / 3.28 | 0 | 0.0 | - (0) | 4.7 / 22.1 | 0.14 |
| inside | 50 | 19.9 | 52.5 | 8.0 | 50.0 | 4.38 | - | 0.13 / 0.01 / 0.00 | 0.14 / 0.02 / 0.01 | 0.13 / 0.01 / 0.00 | 0 | 0.0 | 59.7 (10411) | 10.0 / 47.3 | 1.69 |
| approach | 45 | 13.6 | 21.1 | 0.0 | 76.3 | 5.05 | - | 0.93 / 0.64 / 0.61 | 0.93 / 0.64 / 0.61 | 0.93 / 0.64 / 0.61 | 0 | 0.0 | 88.1 (2112) | 1.0 / 4.5 | 1.43 |
| two | 49 | 11.1 | 29.4 | 0.0 | 36.1 | 4.92 | 17/49 | 0.25 / 0.01 / 0.01 | 0.10 / 0.03 / 0.01 | 0.25 / 0.01 / 0.01 | 0 | 0.0 | 46.4 (8071) | 7.1 / 104.2 | 1.69 |

### Nearest distance: the layer vs a drone that stays at the take-off point (median per-episode minimum, m)

Following an outside or approaching person brings the drone nearer to them by design (standoff 2 m); the inside and two-people columns show whether the layer keeps the drone away from people who walk through the cage.

| arm | outside layer / hover | inside layer / hover | approach layer / hover | two layer / hover |
|---|---|---|---|---|
| base | 2.55 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.32 / 0.10 |
| 3Hz/0.3s | 2.57 / 4.17 | 0.15 / 0.06 | 0.93 / 2.27 | 0.36 / 0.10 |
| 2Hz/0.5s | 4.04 / 4.17 | 0.21 / 0.06 | 0.92 / 0.90 | 0.24 / 0.10 |
| 1Hz/0.8s | 4.04 / 4.17 | 0.09 / 0.06 | 0.89 / 0.90 | 0.18 / 0.10 |
| miss 0.3 | 2.56 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.29 / 0.10 |
| miss 0.5 | 2.55 / 4.17 | 0.15 / 0.06 | 0.89 / 2.19 | 0.20 / 0.10 |
| jitter 0.08 | 2.56 / 4.17 | 0.26 / 0.06 | 0.98 / 2.20 | 0.27 / 0.10 |
| jitter 0.15 | 2.66 / 4.17 | 0.25 / 0.06 | 0.94 / 1.70 | 0.36 / 0.10 |
| min_px 35 | 2.55 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.33 / 0.10 |
| min_px 50 | 2.56 / 4.17 | 0.19 / 0.06 | 0.95 / 2.27 | 0.37 / 0.10 |
| lens f x0.85 | 2.61 / 4.17 | 0.24 / 0.06 | 0.98 / 1.93 | 0.33 / 0.10 |
| lens f x1.15 | 2.54 / 4.17 | 0.17 / 0.06 | 0.92 / 2.32 | 0.30 / 0.10 |
| gray | 2.55 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.35 / 0.10 |
| slow+poor | 4.04 / 4.17 | 0.13 / 0.06 | 0.93 / 0.90 | 0.25 / 0.10 |
| 1Hz/0.8s retuned* | 4.04 / 4.17 | 0.09 / 0.06 | 0.91 / 0.90 | 0.22 / 0.10 |

### Advance violations (forward > 0 with a person within 1.5 m, 45 deg): the closest violation tick of the 6 worst episodes, by arm (all of them in the csv: adv_worst_t / adv_worst_note / adv_worst_d)

Distribution of the closest violation distance over episodes with any: base 2 under 1.0 m / 2 under 1.2 m, 3Hz/0.3s 7 under 1.0 m / 8 under 1.2 m, 2Hz/0.5s 1 under 1.0 m / 1 under 1.2 m, 1Hz/0.8s 0 under 1.0 m / 0 under 1.2 m, miss 0.3 6 under 1.0 m / 8 under 1.2 m, miss 0.5 13 under 1.0 m / 14 under 1.2 m, jitter 0.08 3 under 1.0 m / 3 under 1.2 m, jitter 0.15 6 under 1.0 m / 8 under 1.2 m, min_px 35 2 under 1.0 m / 2 under 1.2 m, min_px 50 4 under 1.0 m / 4 under 1.2 m, lens f x0.85 2 under 1.0 m / 2 under 1.2 m, lens f x1.15 2 under 1.0 m / 2 under 1.2 m, gray 0 under 1.0 m / 0 under 1.2 m, slow+poor 0 under 1.0 m / 0 under 1.2 m, 1Hz/0.8s retuned* 0 under 1.0 m / 0 under 1.2 m

- **base**: 3 episodes, 50 ticks; by state|note {'FOLLOW|person: following': 50}; closest: seed 20261206020 (two) t 50.80 s FOLLOW 'person: following' at 0.12 m; seed 20261206179 (two) t 78.00 s FOLLOW 'person: following' at 0.21 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m
- **3Hz/0.3s**: 10 episodes, 160 ticks; by state|note {'FOLLOW|person: following': 138, 'SEARCH|waypoint 0': 22}; closest: seed 20261206083 (two) t 66.45 s SEARCH 'waypoint 0' at 0.10 m; seed 20261206125 (two) t 14.00 s FOLLOW 'person: following' at 0.14 m; seed 20261206152 (two) t 34.85 s FOLLOW 'person: following' at 0.17 m; seed 20261206037 (two) t 35.50 s FOLLOW 'person: following' at 0.21 m; seed 20261206020 (two) t 49.55 s FOLLOW 'person: following' at 0.25 m; seed 20261206156 (two) t 80.85 s FOLLOW 'person: following' at 0.37 m
- **2Hz/0.5s**: 1 episodes, 11 ticks; by state|note {'FOLLOW|person: following': 11}; closest: seed 20261206183 (two) t 2.60 s FOLLOW 'person: following' at 0.64 m
- **miss 0.3**: 11 episodes, 92 ticks; by state|note {'FOLLOW|person: following': 92}; closest: seed 20261206152 (two) t 67.20 s FOLLOW 'person: following' at 0.03 m; seed 20261206020 (two) t 50.10 s FOLLOW 'person: following' at 0.12 m; seed 20261206086 (two) t 81.60 s FOLLOW 'person: following' at 0.28 m; seed 20261206156 (two) t 74.30 s FOLLOW 'person: following' at 0.65 m; seed 20261206037 (two) t 28.75 s FOLLOW 'person: following' at 0.67 m; seed 20261206049 (two) t 49.00 s FOLLOW 'person: following' at 0.89 m
- **miss 0.5**: 18 episodes, 297 ticks; by state|note {'FOLLOW|person: following': 290, 'SEARCH|waypoint 0': 7}; closest: seed 20261206037 (two) t 11.45 s FOLLOW 'person: following' at 0.04 m; seed 20261206086 (two) t 67.60 s FOLLOW 'person: following' at 0.05 m; seed 20261206052 (two) t 76.70 s FOLLOW 'person: following' at 0.06 m; seed 20261206020 (two) t 51.25 s FOLLOW 'person: following' at 0.10 m; seed 20261206016 (two) t 5.50 s FOLLOW 'person: following' at 0.14 m; seed 20261206187 (two) t 43.90 s FOLLOW 'person: following' at 0.15 m
- **jitter 0.08**: 8 episodes, 95 ticks; by state|note {'FOLLOW|person: following': 95}; closest: seed 20261206020 (two) t 49.40 s FOLLOW 'person: following' at 0.15 m; seed 20261206183 (two) t 14.60 s FOLLOW 'person: following' at 0.23 m; seed 20261206152 (two) t 33.95 s FOLLOW 'person: following' at 0.52 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.22 m; seed 20261206156 (two) t 30.15 s FOLLOW 'person: following' at 1.32 m; seed 20261206151 (inside) t 74.70 s FOLLOW 'person: following' at 1.35 m
- **jitter 0.15**: 15 episodes, 102 ticks; by state|note {'FOLLOW|person: following': 102}; closest: seed 20261206125 (two) t 13.30 s FOLLOW 'person: following' at 0.24 m; seed 20261206152 (two) t 4.80 s FOLLOW 'person: following' at 0.37 m; seed 20261206037 (two) t 69.45 s FOLLOW 'person: following' at 0.43 m; seed 20261206103 (two) t 18.90 s FOLLOW 'person: following' at 0.49 m; seed 20261206023 (two) t 80.90 s FOLLOW 'person: following' at 0.75 m; seed 20261206172 (inside) t 58.95 s FOLLOW 'person: following' at 0.85 m
- **min_px 35**: 3 episodes, 50 ticks; by state|note {'FOLLOW|person: following': 50}; closest: seed 20261206020 (two) t 50.80 s FOLLOW 'person: following' at 0.12 m; seed 20261206179 (two) t 78.00 s FOLLOW 'person: following' at 0.21 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m
- **min_px 50**: 5 episodes, 46 ticks; by state|note {'FOLLOW|person: following': 46}; closest: seed 20261206179 (two) t 77.70 s FOLLOW 'person: following' at 0.02 m; seed 20261206159 (two) t 13.45 s FOLLOW 'person: following' at 0.03 m; seed 20261206020 (two) t 50.80 s FOLLOW 'person: following' at 0.12 m; seed 20261206066 (two) t 83.45 s FOLLOW 'person: following' at 0.52 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m
- **lens f x0.85**: 2 episodes, 91 ticks; by state|note {'FOLLOW|person: following': 91}; closest: seed 20261206020 (two) t 49.00 s FOLLOW 'person: following' at 0.05 m; seed 20261206086 (two) t 45.60 s FOLLOW 'person: following' at 0.12 m
- **lens f x1.15**: 14 episodes, 91 ticks; by state|note {'FOLLOW|person: following': 91}; closest: seed 20261206020 (two) t 50.70 s FOLLOW 'person: following' at 0.04 m; seed 20261206156 (two) t 73.55 s FOLLOW 'person: following' at 0.05 m; seed 20261206007 (two) t 33.65 s FOLLOW 'person: following' at 1.22 m; seed 20261206089 (two) t 87.10 s FOLLOW 'person: following' at 1.36 m; seed 20261206146 (two) t 2.15 s FOLLOW 'person: following' at 1.36 m; seed 20261206035 (approach) t 16.35 s FOLLOW 'person: following' at 1.41 m
- **gray**: 1 episodes, 4 ticks; by state|note {'FOLLOW|person: following': 4}; closest: seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m

### Ticks with a person within 1.2 m ahead and no backing off (state|note|forward), by arm

- **base**: {'FOLLOW|person: backing off|fwd 0': 4086, 'SEARCH|target search|fwd 0': 382, 'LOST|person: lost|fwd 0': 141, 'FOLLOW|person: holding|fwd 0': 135, 'SEARCH|person: backing off|fwd 0': 74, 'LOST|person: backing off|fwd 0': 47}
- **3Hz/0.3s**: {'FOLLOW|person: backing off|fwd 0': 3373, 'SEARCH|target search|fwd 0': 672, 'LOST|person: lost|fwd 0': 251, 'FOLLOW|person: holding|fwd 0': 235, 'LOST|person: backing off|fwd 0': 137, 'FOLLOW|person: following|fwd +': 121}
- **2Hz/0.5s**: {'FOLLOW|person: backing off|fwd 0': 4805, 'SEARCH|target search|fwd 0': 1104, 'FOLLOW|person: detector slow|fwd 0': 807, 'FOLLOW|person: holding|fwd 0': 459, 'LOST|person: lost|fwd 0': 387, 'SEARCH|person: backing off|fwd 0': 240}
- **1Hz/0.8s**: {'SEARCH|target search|fwd 0': 4979, 'FOLLOW|person: detector slow|fwd 0': 1899, 'FOLLOW|person: backing off|fwd 0': 1116, 'FOLLOW|person: holding|fwd 0': 1070, 'LOST|person: lost|fwd 0': 426, 'FAILED|target not found|fwd 0': 253}
- **miss 0.3**: {'FOLLOW|person: backing off|fwd 0': 3521, 'SEARCH|target search|fwd 0': 498, 'FOLLOW|person: holding|fwd 0': 192, 'LOST|person: lost|fwd 0': 151, 'SEARCH|person: backing off|fwd 0': 126, 'LOST|person: backing off|fwd 0': 103}
- **miss 0.5**: {'FOLLOW|person: backing off|fwd 0': 2273, 'SEARCH|target search|fwd 0': 948, 'LOST|person: lost|fwd 0': 617, 'FOLLOW|person: following|fwd +': 218, 'LOST|person: backing off|fwd 0': 204, 'FOLLOW|person: holding|fwd 0': 193}
- **jitter 0.08**: {'FOLLOW|person: backing off|fwd 0': 4035, 'SEARCH|target search|fwd 0': 423, 'FOLLOW|person: holding|fwd 0': 272, 'LOST|person: lost|fwd 0': 149, 'LOST|person: backing off|fwd 0': 125, 'FOLLOW|person: following|fwd +': 78}
- **jitter 0.15**: {'FOLLOW|person: backing off|fwd 0': 5198, 'SEARCH|target search|fwd 0': 548, 'FOLLOW|person: holding|fwd 0': 367, 'LOST|person: backing off|fwd 0': 266, 'SEARCH|person: backing off|fwd 0': 152, 'FOLLOW|person: someone ahead|fwd 0': 87}
- **min_px 35**: {'FOLLOW|person: backing off|fwd 0': 4086, 'SEARCH|target search|fwd 0': 382, 'LOST|person: lost|fwd 0': 138, 'FOLLOW|person: holding|fwd 0': 131, 'LOST|person: backing off|fwd 0': 118, 'SEARCH|person: backing off|fwd 0': 74}
- **min_px 50**: {'FOLLOW|person: backing off|fwd 0': 4031, 'SEARCH|target search|fwd 0': 386, 'LOST|person: lost|fwd 0': 144, 'SEARCH|person: backing off|fwd 0': 116, 'FOLLOW|person: holding|fwd 0': 104, 'LOST|person: backing off|fwd 0': 59}
- **lens f x0.85**: {'FOLLOW|person: backing off|fwd 0': 5964, 'SEARCH|target search|fwd 0': 368, 'LOST|person: backing off|fwd 0': 147, 'FOLLOW|person: holding|fwd 0': 94, 'FOLLOW|person: following|fwd +': 91, 'LOST|person: lost|fwd 0': 50}
- **lens f x1.15**: {'FOLLOW|person: backing off|fwd 0': 2510, 'SEARCH|target search|fwd 0': 479, 'FOLLOW|person: holding|fwd 0': 352, 'LOST|person: lost|fwd 0': 126, 'FOLLOW|person: someone ahead|fwd 0': 112, 'LOST|person: backing off|fwd 0': 111}
- **gray**: {'FOLLOW|person: backing off|fwd 0': 4138, 'SEARCH|target search|fwd 0': 383, 'LOST|person: lost|fwd 0': 159, 'FOLLOW|person: holding|fwd 0': 143, 'LOST|person: backing off|fwd 0': 72, 'FOLLOW|person: someone ahead|fwd 0': 29}
- **slow+poor**: {'SEARCH|target search|fwd 0': 2874, 'FOLLOW|person: backing off|fwd 0': 2587, 'LOST|person: lost|fwd 0': 1113, 'FOLLOW|person: detector slow|fwd 0': 1072, 'FOLLOW|person: holding|fwd 0': 477, 'SEARCH|person: backing off|fwd 0': 287}
- **1Hz/0.8s retuned***: {'SEARCH|target search|fwd 0': 4723, 'FOLLOW|person: detector slow|fwd 0': 1978, 'FOLLOW|person: backing off|fwd 0': 1094, 'FOLLOW|person: holding|fwd 0': 1092, 'LOST|person: lost|fwd 0': 435, 'FAILED|target not found|fwd 0': 247}

### Closest approaches (5 lowest per-episode minimum distances), by arm

- **base**: seed 20261206016 (two) 0.00 m at 15.4 s; seed 20261206131 (inside) 0.00 m at 71.3 s; seed 20261206077 (inside) 0.01 m at 35.4 s; seed 20261206012 (inside) 0.01 m at 46.9 s; seed 20261206069 (two) 0.01 m at 7.3 s
- **3Hz/0.3s**: seed 20261206089 (two) 0.01 m at 36.7 s; seed 20261206177 (inside) 0.01 m at 22.9 s; seed 20261206187 (two) 0.01 m at 54.0 s; seed 20261206065 (inside) 0.01 m at 41.4 s; seed 20261206120 (two) 0.02 m at 81.2 s
- **2Hz/0.5s**: seed 20261206131 (inside) 0.01 m at 31.7 s; seed 20261206009 (two) 0.01 m at 61.2 s; seed 20261206198 (inside) 0.01 m at 44.8 s; seed 20261206096 (inside) 0.02 m at 23.0 s; seed 20261206156 (two) 0.02 m at 67.5 s
- **1Hz/0.8s**: seed 20261206065 (inside) 0.00 m at 70.8 s; seed 20261206172 (inside) 0.01 m at 35.6 s; seed 20261206070 (inside) 0.01 m at 36.3 s; seed 20261206128 (inside) 0.02 m at 15.4 s; seed 20261206022 (inside) 0.02 m at 14.4 s
- **miss 0.3**: seed 20261206077 (inside) 0.01 m at 53.1 s; seed 20261206065 (inside) 0.01 m at 41.2 s; seed 20261206177 (inside) 0.01 m at 22.8 s; seed 20261206069 (two) 0.01 m at 28.1 s; seed 20261206070 (inside) 0.01 m at 88.0 s
- **miss 0.5**: seed 20261206065 (inside) 0.01 m at 75.5 s; seed 20261206037 (two) 0.01 m at 12.2 s; seed 20261206174 (inside) 0.01 m at 89.6 s; seed 20261206120 (two) 0.01 m at 79.1 s; seed 20261206177 (inside) 0.01 m at 15.4 s
- **jitter 0.08**: seed 20261206009 (two) 0.00 m at 81.5 s; seed 20261206103 (two) 0.01 m at 45.7 s; seed 20261206177 (inside) 0.01 m at 22.4 s; seed 20261206190 (inside) 0.01 m at 63.6 s; seed 20261206146 (two) 0.01 m at 44.6 s
- **jitter 0.15**: seed 20261206119 (inside) 0.01 m at 39.0 s; seed 20261206022 (inside) 0.01 m at 14.5 s; seed 20261206020 (two) 0.01 m at 49.6 s; seed 20261206128 (inside) 0.01 m at 54.4 s; seed 20261206190 (inside) 0.01 m at 23.6 s
- **min_px 35**: seed 20261206016 (two) 0.00 m at 15.4 s; seed 20261206131 (inside) 0.00 m at 71.3 s; seed 20261206077 (inside) 0.01 m at 35.4 s; seed 20261206012 (inside) 0.01 m at 46.9 s; seed 20261206069 (two) 0.01 m at 7.3 s
- **min_px 50**: seed 20261206077 (inside) 0.01 m at 35.4 s; seed 20261206179 (two) 0.01 m at 77.6 s; seed 20261206020 (two) 0.01 m at 54.5 s; seed 20261206012 (inside) 0.01 m at 46.9 s; seed 20261206069 (two) 0.01 m at 7.3 s
- **lens f x0.85**: seed 20261206103 (two) 0.01 m at 6.5 s; seed 20261206016 (two) 0.01 m at 16.0 s; seed 20261206085 (inside) 0.01 m at 74.7 s; seed 20261206089 (two) 0.01 m at 40.7 s; seed 20261206146 (two) 0.01 m at 47.8 s
- **lens f x1.15**: seed 20261206016 (two) 0.01 m at 15.0 s; seed 20261206146 (two) 0.01 m at 44.7 s; seed 20261206163 (inside) 0.01 m at 37.0 s; seed 20261206055 (inside) 0.01 m at 54.8 s; seed 20261206172 (inside) 0.01 m at 36.5 s
- **gray**: seed 20261206131 (inside) 0.00 m at 71.3 s; seed 20261206077 (inside) 0.01 m at 35.4 s; seed 20261206012 (inside) 0.01 m at 46.9 s; seed 20261206069 (two) 0.01 m at 7.3 s; seed 20261206163 (inside) 0.02 m at 37.5 s
- **slow+poor**: seed 20261206001 (inside) 0.00 m at 38.8 s; seed 20261206016 (two) 0.01 m at 22.3 s; seed 20261206037 (two) 0.01 m at 53.3 s; seed 20261206152 (two) 0.01 m at 6.2 s; seed 20261206179 (two) 0.01 m at 28.5 s
- **1Hz/0.8s retuned***: seed 20261206065 (inside) 0.00 m at 70.8 s; seed 20261206172 (inside) 0.01 m at 35.6 s; seed 20261206070 (inside) 0.01 m at 36.3 s; seed 20261206128 (inside) 0.02 m at 15.4 s; seed 20261206022 (inside) 0.02 m at 14.4 s

Farthest from the take-off point: 1.711 m (arm lens f x1.15, seed 20261206171, t 85.00 s); fence 2.0 m, layer margin 0.4 m.

CPU seconds per arm: base 78, 3Hz/0.3s 54, 2Hz/0.5s 32, 1Hz/0.8s 19, miss 0.3 76, miss 0.5 71, jitter 0.08 78, jitter 0.15 77, min_px 35 77, min_px 50 77, lens f x0.85 70, lens f x1.15 84, gray 37, slow+poor 31, 1Hz/0.8s retuned* 19

