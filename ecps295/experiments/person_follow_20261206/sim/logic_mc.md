# Person following: logic Monte Carlo (200 episodes per arm, 90 s each, fence 2.0 m)

Wall time 119 s on 8 processes; seeds 20261206000 .. 20261206199 in every arm (paired). Episode types: outside 56, inside 50, approach 45, two 49.

Columns: lock = time from the layer's start to the first lock (episodes with a lock); good follow = share of the time after the first lock in FOLLOW with the estimate within 0.7 m of the person the first lock was on; LOST /min = LOST entries per minute after the first lock; wrong end = two-people episodes whose estimate at 90 s is nearest the other person (of those with a lock); nearest = per-episode minimum distance drone to any person (median / 5th pct / min over episodes), split by whether that person was walking at the drone (closing >= 0.2 m/s by their own motion); adv = ticks (layer started, t >= 0.5 s) with forward > 0 while a person is within 1.5 m and 45 deg of the nose; back-off = share of the ticks with a person within 1.2 m and 45 deg ahead where forward < 0 (count of such ticks); face = deg off the nose to the followed person in FOLLOW (all ticks pooled); max r = farthest from the take-off point over all episodes.

Arm marked * is not part of the asked design: the 1 Hz arm with the layer's timing retuned (max_age_s 1.2, lock_s 4.5, lost_s 2.5) to separate the layer's timing constants from the detector rate.

### Detector rate / delay

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.31 | 4/49 | 0.87 / 0.03 / 0.00 | 0.81 / 0.03 / 0.01 | 0.87 / 0.03 / 0.00 | 19 | 1.0 | 84.0 (28450) | 1.0 / 14.0 | 1.71 |
| 3Hz/0.3s | 200 | 6.1 | 16.3 | 0.0 | 89.9 | 1.04 | 6/49 | 0.85 / 0.02 / 0.01 | 0.75 / 0.03 / 0.01 | 0.85 / 0.03 / 0.01 | 151 | 6.0 | 81.2 (27309) | 1.5 / 21.7 | 1.70 |
| 2Hz/0.5s | 200 | 10.6 | 22.3 | 0.5 | 72.9 | 1.07 | 9/49 | 0.86 / 0.04 / 0.00 | 0.42 / 0.03 / 0.00 | 0.87 / 0.04 / 0.01 | 11 | 0.5 | 65.6 (21926) | 2.3 / 28.2 | 1.70 |
| 1Hz/0.8s | 200 | 18.6 | 54.7 | 5.5 | 47.0 | 0.85 | 11/49 | 0.81 / 0.02 / 0.01 | 0.24 / 0.03 / 0.01 | 0.81 / 0.02 / 0.01 | 0 | 0.0 | 52.0 (21037) | 4.1 / 51.9 | 1.69 |
| 1Hz/0.8s retuned* | 200 | 18.6 | 53.9 | 5.5 | 46.7 | 0.87 | 16/49 | 0.81 / 0.02 / 0.01 | 0.25 / 0.03 / 0.01 | 0.81 / 0.03 / 0.01 | 0 | 0.0 | 52.9 (21240) | 4.0 / 54.6 | 1.69 |

### Miss rate

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.31 | 4/49 | 0.87 / 0.03 / 0.00 | 0.81 / 0.03 / 0.01 | 0.87 / 0.03 / 0.00 | 19 | 1.0 | 84.0 (28450) | 1.0 / 14.0 | 1.71 |
| miss 0.3 | 200 | 5.8 | 14.7 | 0.0 | 90.7 | 1.56 | 7/49 | 0.84 / 0.03 / 0.01 | 0.79 / 0.04 / 0.01 | 0.85 / 0.03 / 0.02 | 70 | 4.0 | 82.9 (28053) | 1.3 / 18.0 | 1.71 |
| miss 0.5 | 200 | 8.8 | 21.5 | 0.0 | 77.9 | 6.40 | 7/49 | 0.81 / 0.02 / 0.01 | 0.69 / 0.03 / 0.01 | 0.81 / 0.03 / 0.01 | 289 | 9.0 | 79.7 (26838) | 1.9 / 25.4 | 1.70 |

### Box jitter

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.31 | 4/49 | 0.87 / 0.03 / 0.00 | 0.81 / 0.03 / 0.01 | 0.87 / 0.03 / 0.00 | 19 | 1.0 | 84.0 (28450) | 1.0 / 14.0 | 1.71 |
| jitter 0.08 | 200 | 5.2 | 13.3 | 0.0 | 91.1 | 0.61 | 3/49 | 0.89 / 0.04 / 0.01 | 0.80 / 0.05 / 0.01 | 0.90 / 0.04 / 0.01 | 116 | 6.5 | 81.7 (28513) | 2.0 / 15.6 | 1.71 |
| jitter 0.15 | 200 | 6.0 | 15.9 | 0.0 | 54.3 | 5.00 | 10/49 | 0.86 / 0.03 / 0.01 | 0.74 / 0.03 / 0.01 | 0.87 / 0.04 / 0.01 | 140 | 10.0 | 77.0 (23095) | 4.2 / 31.0 | 1.69 |

### Smallest person found (min_in_px)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.31 | 4/49 | 0.87 / 0.03 / 0.00 | 0.81 / 0.03 / 0.01 | 0.87 / 0.03 / 0.00 | 19 | 1.0 | 84.0 (28450) | 1.0 / 14.0 | 1.71 |
| min_px 35 | 200 | 4.7 | 13.1 | 0.0 | 95.7 | 0.31 | 4/49 | 0.87 / 0.03 / 0.00 | 0.81 / 0.03 / 0.01 | 0.87 / 0.03 / 0.00 | 19 | 1.0 | 83.9 (28463) | 1.0 / 14.0 | 1.71 |
| min_px 50 | 200 | 4.8 | 13.1 | 0.0 | 94.4 | 0.34 | 5/49 | 0.86 / 0.03 / 0.01 | 0.82 / 0.04 / 0.01 | 0.86 / 0.03 / 0.02 | 37 | 2.0 | 84.7 (28437) | 1.1 / 14.9 | 1.71 |

### Lens calibration (f believed / true)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| lens f x0.85 | 200 | 4.5 | 13.1 | 0.0 | 81.0 | 0.33 | 6/49 | 0.93 / 0.02 / 0.01 | 0.86 / 0.03 / 0.01 | 0.94 / 0.03 / 0.01 | 99 | 3.0 | 76.1 (24105) | 0.9 / 15.0 | 1.70 |
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.31 | 4/49 | 0.87 / 0.03 / 0.00 | 0.81 / 0.03 / 0.01 | 0.87 / 0.03 / 0.00 | 19 | 1.0 | 84.0 (28450) | 1.0 / 14.0 | 1.71 |
| lens f x1.15 | 200 | 4.7 | 13.1 | 0.0 | 92.5 | 0.36 | 6/49 | 0.85 / 0.02 / 0.00 | 0.74 / 0.03 / 0.01 | 0.86 / 0.02 / 0.00 | 49 | 7.0 | 88.0 (30820) | 1.1 / 18.9 | 1.71 |

### Colour vs gray frames

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.31 | 4/49 | 0.87 / 0.03 / 0.00 | 0.81 / 0.03 / 0.01 | 0.87 / 0.03 / 0.00 | 19 | 1.0 | 84.0 (28450) | 1.0 / 14.0 | 1.71 |
| gray | 200 | 4.7 | 13.1 | 0.0 | 93.7 | 0.45 | 10/49 | 0.87 / 0.03 / 0.01 | 0.80 / 0.03 / 0.01 | 0.87 / 0.03 / 0.01 | 40 | 2.0 | 83.2 (28875) | 1.0 / 20.4 | 1.71 |

### Slow and poor (2 Hz, 0.5 s, miss 0.3, jitter 0.08)

| arm | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| base | 200 | 4.7 | 13.1 | 0.0 | 95.8 | 0.31 | 4/49 | 0.87 / 0.03 / 0.00 | 0.81 / 0.03 / 0.01 | 0.87 / 0.03 / 0.00 | 19 | 1.0 | 84.0 (28450) | 1.0 / 14.0 | 1.71 |
| slow+poor | 200 | 13.6 | 38.0 | 3.0 | 49.9 | 4.72 | 15/49 | 0.86 / 0.02 / 0.01 | 0.36 / 0.03 / 0.01 | 0.86 / 0.02 / 0.01 | 0 | 0.0 | 58.4 (20449) | 3.6 / 39.5 | 1.69 |

### By episode type: base

| type | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| outside | 56 | 5.9 | 14.1 | 0.0 | 98.6 | 0.00 | - | 2.55 / 1.85 / 1.78 | 3.09 / 1.96 / 1.86 | 2.55 / 1.85 / 1.78 | 0 | 0.0 | - (0) | 0.8 / 8.6 | 1.71 |
| inside | 50 | 5.9 | 12.7 | 0.0 | 92.6 | 0.54 | - | 0.20 / 0.02 / 0.01 | 0.22 / 0.03 / 0.01 | 0.20 / 0.02 / 0.02 | 4 | 2.0 | 85.6 (17041) | 2.4 / 19.7 | 1.69 |
| approach | 45 | 5.5 | 13.2 | 0.0 | 99.7 | 0.05 | - | 0.95 / 0.67 / 0.64 | 0.95 / 0.67 / 0.64 | 0.95 / 0.67 / 0.64 | 0 | 0.0 | 100.0 (1716) | 0.5 / 1.9 | 1.47 |
| two | 49 | 0.9 | 7.7 | 0.0 | 92.3 | 0.64 | 4/49 | 0.27 / 0.02 / 0.00 | 0.28 / 0.02 / 0.02 | 0.27 / 0.02 / 0.00 | 15 | 2.0 | 78.4 (9693) | 1.3 / 27.4 | 1.69 |

### By episode type: slow+poor

| type | n | lock med s | lock p90 s | no lock % | good follow % | LOST /min | wrong end (2p) | nearest med / p5 / min m | nearest, walking at it | nearest, otherwise | adv ticks | adv eps % | back-off % (ticks) | face med / p95 deg | max r m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| outside | 56 | 13.1 | 30.7 | 3.6 | 44.5 | 4.16 | - | 4.04 / 3.37 / 3.28 | - / - / - | 4.04 / 3.37 / 3.28 | 0 | 0.0 | - (0) | 4.7 / 22.4 | 0.14 |
| inside | 50 | 19.9 | 52.5 | 8.0 | 47.2 | 4.56 | - | 0.13 / 0.01 / 0.01 | 0.14 / 0.02 / 0.01 | 0.13 / 0.01 / 0.01 | 0 | 0.0 | 62.1 (10362) | 9.8 / 48.0 | 1.69 |
| approach | 45 | 13.6 | 21.1 | 0.0 | 74.2 | 5.22 | - | 0.93 / 0.64 / 0.61 | 0.93 / 0.64 / 0.61 | 0.93 / 0.64 / 0.61 | 0 | 0.0 | 87.9 (2113) | 1.0 / 5.2 | 1.44 |
| two | 49 | 11.1 | 29.4 | 0.0 | 35.9 | 4.97 | 15/49 | 0.25 / 0.02 / 0.01 | 0.15 / 0.03 / 0.01 | 0.25 / 0.02 / 0.01 | 0 | 0.0 | 45.7 (7974) | 7.5 / 101.4 | 1.69 |

### Nearest distance: the layer vs a drone that stays at the take-off point (median per-episode minimum, m)

Following an outside or approaching person brings the drone nearer to them by design (standoff 2 m); the inside and two-people columns show whether the layer keeps the drone away from people who walk through the cage.

| arm | outside layer / hover | inside layer / hover | approach layer / hover | two layer / hover |
|---|---|---|---|---|
| base | 2.55 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.27 / 0.10 |
| 3Hz/0.3s | 2.57 / 4.17 | 0.15 / 0.06 | 0.93 / 2.27 | 0.28 / 0.10 |
| 2Hz/0.5s | 4.04 / 4.17 | 0.24 / 0.06 | 0.92 / 0.90 | 0.23 / 0.10 |
| 1Hz/0.8s | 4.04 / 4.17 | 0.06 / 0.06 | 0.89 / 0.90 | 0.18 / 0.10 |
| miss 0.3 | 2.56 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.28 / 0.10 |
| miss 0.5 | 2.55 / 4.17 | 0.19 / 0.06 | 0.89 / 2.19 | 0.26 / 0.10 |
| jitter 0.08 | 2.56 / 4.17 | 0.24 / 0.06 | 0.98 / 2.20 | 0.31 / 0.10 |
| jitter 0.15 | 2.67 / 4.17 | 0.25 / 0.06 | 0.96 / 1.73 | 0.20 / 0.10 |
| min_px 35 | 2.55 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.27 / 0.10 |
| min_px 50 | 2.56 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.37 / 0.10 |
| lens f x0.85 | 2.61 / 4.17 | 0.25 / 0.06 | 0.98 / 1.93 | 0.34 / 0.10 |
| lens f x1.15 | 2.54 / 4.17 | 0.16 / 0.06 | 0.92 / 2.32 | 0.29 / 0.10 |
| gray | 2.55 / 4.17 | 0.20 / 0.06 | 0.95 / 2.27 | 0.29 / 0.10 |
| slow+poor | 4.04 / 4.17 | 0.13 / 0.06 | 0.93 / 0.90 | 0.25 / 0.10 |
| 1Hz/0.8s retuned* | 4.04 / 4.17 | 0.08 / 0.06 | 0.89 / 0.90 | 0.22 / 0.10 |

### Advance violations (forward > 0 with a person within 1.5 m, 45 deg): the closest violation tick of the 6 worst episodes, by arm (all of them in the csv: adv_worst_t / adv_worst_note / adv_worst_d)

Distribution of the closest violation distance over episodes with any: base 1 under 1.0 m / 1 under 1.2 m, 3Hz/0.3s 8 under 1.0 m / 10 under 1.2 m, 2Hz/0.5s 1 under 1.0 m / 1 under 1.2 m, 1Hz/0.8s 0 under 1.0 m / 0 under 1.2 m, miss 0.3 4 under 1.0 m / 6 under 1.2 m, miss 0.5 12 under 1.0 m / 14 under 1.2 m, jitter 0.08 6 under 1.0 m / 6 under 1.2 m, jitter 0.15 5 under 1.0 m / 9 under 1.2 m, min_px 35 1 under 1.0 m / 1 under 1.2 m, min_px 50 3 under 1.0 m / 3 under 1.2 m, lens f x0.85 5 under 1.0 m / 5 under 1.2 m, lens f x1.15 2 under 1.0 m / 2 under 1.2 m, gray 3 under 1.0 m / 3 under 1.2 m, slow+poor 0 under 1.0 m / 0 under 1.2 m, 1Hz/0.8s retuned* 0 under 1.0 m / 0 under 1.2 m

- **base**: 2 episodes, 19 ticks; by state|note {'FOLLOW|person: following': 19}; closest: seed 20261206020 (two) t 51.25 s FOLLOW 'person: following' at 0.11 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m
- **3Hz/0.3s**: 12 episodes, 151 ticks; by state|note {'FOLLOW|person: following': 151}; closest: seed 20261206140 (two) t 36.15 s FOLLOW 'person: following' at 0.06 m; seed 20261206125 (two) t 14.00 s FOLLOW 'person: following' at 0.14 m; seed 20261206152 (two) t 34.85 s FOLLOW 'person: following' at 0.17 m; seed 20261206037 (two) t 35.50 s FOLLOW 'person: following' at 0.21 m; seed 20261206020 (two) t 49.75 s FOLLOW 'person: following' at 0.25 m; seed 20261206156 (two) t 73.80 s FOLLOW 'person: following' at 0.41 m
- **2Hz/0.5s**: 1 episodes, 11 ticks; by state|note {'FOLLOW|person: following': 11}; closest: seed 20261206183 (two) t 2.60 s FOLLOW 'person: following' at 0.64 m
- **miss 0.3**: 8 episodes, 70 ticks; by state|note {'FOLLOW|person: following': 61, 'SEARCH|waypoint 0': 9}; closest: seed 20261206152 (two) t 67.20 s FOLLOW 'person: following' at 0.03 m; seed 20261206020 (two) t 51.65 s FOLLOW 'person: following' at 0.04 m; seed 20261206066 (two) t 84.20 s FOLLOW 'person: following' at 0.07 m; seed 20261206049 (two) t 49.00 s FOLLOW 'person: following' at 0.89 m; seed 20261206146 (two) t 25.45 s FOLLOW 'person: following' at 1.18 m; seed 20261206083 (two) t 49.50 s FOLLOW 'person: following' at 1.20 m
- **miss 0.5**: 18 episodes, 289 ticks; by state|note {'FOLLOW|person: following': 282, 'SEARCH|waypoint 0': 7}; closest: seed 20261206037 (two) t 11.45 s FOLLOW 'person: following' at 0.04 m; seed 20261206086 (two) t 67.60 s FOLLOW 'person: following' at 0.05 m; seed 20261206016 (two) t 5.50 s FOLLOW 'person: following' at 0.14 m; seed 20261206187 (two) t 44.00 s FOLLOW 'person: following' at 0.18 m; seed 20261206152 (two) t 4.55 s FOLLOW 'person: following' at 0.27 m; seed 20261206006 (two) t 39.50 s FOLLOW 'person: following' at 0.46 m
- **jitter 0.08**: 13 episodes, 116 ticks; by state|note {'FOLLOW|person: following': 116}; closest: seed 20261206183 (two) t 14.60 s FOLLOW 'person: following' at 0.23 m; seed 20261206020 (two) t 49.75 s FOLLOW 'person: following' at 0.24 m; seed 20261206037 (two) t 21.25 s FOLLOW 'person: following' at 0.26 m; seed 20261206179 (two) t 78.00 s FOLLOW 'person: following' at 0.32 m; seed 20261206018 (two) t 77.70 s FOLLOW 'person: following' at 0.45 m; seed 20261206152 (two) t 33.95 s FOLLOW 'person: following' at 0.52 m
- **jitter 0.15**: 20 episodes, 140 ticks; by state|note {'FOLLOW|person: following': 140}; closest: seed 20261206146 (two) t 80.45 s FOLLOW 'person: following' at 0.01 m; seed 20261206121 (two) t 76.65 s FOLLOW 'person: following' at 0.13 m; seed 20261206125 (two) t 13.30 s FOLLOW 'person: following' at 0.24 m; seed 20261206172 (inside) t 59.20 s FOLLOW 'person: following' at 0.64 m; seed 20261206029 (inside) t 53.45 s FOLLOW 'person: following' at 0.96 m; seed 20261206103 (two) t 20.80 s FOLLOW 'person: following' at 1.10 m
- **min_px 35**: 2 episodes, 19 ticks; by state|note {'FOLLOW|person: following': 19}; closest: seed 20261206020 (two) t 51.25 s FOLLOW 'person: following' at 0.11 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m
- **min_px 50**: 4 episodes, 37 ticks; by state|note {'FOLLOW|person: following': 37}; closest: seed 20261206159 (two) t 13.45 s FOLLOW 'person: following' at 0.03 m; seed 20261206020 (two) t 51.25 s FOLLOW 'person: following' at 0.11 m; seed 20261206125 (two) t 51.25 s FOLLOW 'person: following' at 0.16 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m
- **lens f x0.85**: 6 episodes, 99 ticks; by state|note {'FOLLOW|person: following': 99}; closest: seed 20261206118 (two) t 50.50 s FOLLOW 'person: following' at 0.03 m; seed 20261206179 (two) t 77.60 s FOLLOW 'person: following' at 0.03 m; seed 20261206020 (two) t 49.85 s FOLLOW 'person: following' at 0.04 m; seed 20261206086 (two) t 45.60 s FOLLOW 'person: following' at 0.12 m; seed 20261206140 (two) t 27.95 s FOLLOW 'person: following' at 0.86 m; seed 20261206037 (two) t 58.10 s FOLLOW 'person: following' at 1.23 m
- **lens f x1.15**: 14 episodes, 49 ticks; by state|note {'FOLLOW|person: following': 49}; closest: seed 20261206156 (two) t 73.80 s FOLLOW 'person: following' at 0.16 m; seed 20261206020 (two) t 51.60 s FOLLOW 'person: following' at 0.23 m; seed 20261206007 (two) t 33.65 s FOLLOW 'person: following' at 1.22 m; seed 20261206089 (two) t 87.10 s FOLLOW 'person: following' at 1.36 m; seed 20261206146 (two) t 2.15 s FOLLOW 'person: following' at 1.36 m; seed 20261206035 (approach) t 16.35 s FOLLOW 'person: following' at 1.41 m
- **gray**: 4 episodes, 40 ticks; by state|note {'FOLLOW|person: following': 40}; closest: seed 20261206020 (two) t 51.40 s FOLLOW 'person: following' at 0.08 m; seed 20261206103 (two) t 89.50 s FOLLOW 'person: following' at 0.22 m; seed 20261206156 (two) t 73.30 s FOLLOW 'person: following' at 0.36 m; seed 20261206029 (inside) t 52.70 s FOLLOW 'person: following' at 1.29 m

### Ticks with a person within 1.2 m ahead and no backing off (state|note|forward), by arm

- **base**: {'FOLLOW|person: backing off|fwd 0': 3773, 'SEARCH|target search|fwd 0': 402, 'FOLLOW|person: holding|fwd 0': 133, 'LOST|person: lost|fwd 0': 107, 'LOST|person: backing off|fwd 0': 49, 'SEARCH|person: backing off|fwd 0': 46}
- **3Hz/0.3s**: {'FOLLOW|person: backing off|fwd 0': 3602, 'SEARCH|target search|fwd 0': 694, 'FOLLOW|person: holding|fwd 0': 264, 'LOST|person: lost|fwd 0': 186, 'FOLLOW|person: following|fwd +': 136, 'LOST|person: backing off|fwd 0': 124}
- **2Hz/0.5s**: {'FOLLOW|person: backing off|fwd 0': 4299, 'SEARCH|target search|fwd 0': 1198, 'FOLLOW|person: detector slow|fwd 0': 900, 'LOST|person: lost|fwd 0': 373, 'FOLLOW|person: holding|fwd 0': 357, 'SEARCH|person: backing off|fwd 0': 262}
- **1Hz/0.8s**: {'SEARCH|target search|fwd 0': 4909, 'FOLLOW|person: detector slow|fwd 0': 2073, 'FOLLOW|person: backing off|fwd 0': 1175, 'FOLLOW|person: holding|fwd 0': 1083, 'LOST|person: lost|fwd 0': 390, 'FAILED|target not found|fwd 0': 253}
- **miss 0.3**: {'FOLLOW|person: backing off|fwd 0': 3506, 'SEARCH|target search|fwd 0': 577, 'LOST|person: lost|fwd 0': 240, 'FOLLOW|person: holding|fwd 0': 178, 'LOST|person: backing off|fwd 0': 116, 'SEARCH|person: backing off|fwd 0': 91}
- **miss 0.5**: {'FOLLOW|person: backing off|fwd 0': 2586, 'SEARCH|target search|fwd 0': 1159, 'LOST|person: lost|fwd 0': 721, 'LOST|person: backing off|fwd 0': 293, 'FOLLOW|person: holding|fwd 0': 263, 'FOLLOW|person: following|fwd +': 192}
- **jitter 0.08**: {'FOLLOW|person: backing off|fwd 0': 4179, 'SEARCH|target search|fwd 0': 381, 'FOLLOW|person: holding|fwd 0': 239, 'LOST|person: lost|fwd 0': 134, 'FOLLOW|person: following|fwd +': 100, 'FOLLOW|person: someone ahead|fwd 0': 77}
- **jitter 0.15**: {'FOLLOW|person: backing off|fwd 0': 3844, 'SEARCH|target search|fwd 0': 460, 'FOLLOW|person: holding|fwd 0': 350, 'LOST|person: backing off|fwd 0': 250, 'SEARCH|person: backing off|fwd 0': 148, 'LOST|person: lost|fwd 0': 100}
- **min_px 35**: {'FOLLOW|person: backing off|fwd 0': 3735, 'SEARCH|target search|fwd 0': 402, 'FOLLOW|person: holding|fwd 0': 136, 'LOST|person: backing off|fwd 0': 120, 'LOST|person: lost|fwd 0': 105, 'SEARCH|person: backing off|fwd 0': 46}
- **min_px 50**: {'FOLLOW|person: backing off|fwd 0': 3623, 'SEARCH|target search|fwd 0': 393, 'LOST|person: lost|fwd 0': 96, 'FOLLOW|person: holding|fwd 0': 81, 'LOST|person: backing off|fwd 0': 56, 'SEARCH|person: backing off|fwd 0': 46}
- **lens f x0.85**: {'FOLLOW|person: backing off|fwd 0': 5023, 'SEARCH|target search|fwd 0': 365, 'LOST|person: backing off|fwd 0': 113, 'FOLLOW|person: following|fwd +': 96, 'FOLLOW|person: holding|fwd 0': 68, 'LOST|person: lost|fwd 0': 66}
- **lens f x1.15**: {'FOLLOW|person: backing off|fwd 0': 2548, 'SEARCH|target search|fwd 0': 518, 'FOLLOW|person: holding|fwd 0': 347, 'FOLLOW|person: someone ahead|fwd 0': 116, 'LOST|person: backing off|fwd 0': 83, 'LOST|person: lost|fwd 0': 37}
- **gray**: {'FOLLOW|person: backing off|fwd 0': 4018, 'SEARCH|target search|fwd 0': 383, 'FOLLOW|person: holding|fwd 0': 133, 'LOST|person: backing off|fwd 0': 117, 'LOST|person: lost|fwd 0': 105, 'FOLLOW|person: someone ahead|fwd 0': 37}
- **slow+poor**: {'SEARCH|target search|fwd 0': 3090, 'FOLLOW|person: backing off|fwd 0': 2348, 'FOLLOW|person: detector slow|fwd 0': 1125, 'LOST|person: lost|fwd 0': 1048, 'FOLLOW|person: holding|fwd 0': 400, 'SEARCH|person: backing off|fwd 0': 258}
- **1Hz/0.8s retuned***: {'SEARCH|target search|fwd 0': 4875, 'FOLLOW|person: detector slow|fwd 0': 1973, 'FOLLOW|person: holding|fwd 0': 1147, 'FOLLOW|person: backing off|fwd 0': 1124, 'LOST|person: lost|fwd 0': 433, 'FAILED|target not found|fwd 0': 247}

### Closest approaches (5 lowest per-episode minimum distances), by arm

- **base**: seed 20261206016 (two) 0.00 m at 15.4 s; seed 20261206119 (inside) 0.01 m at 88.5 s; seed 20261206020 (two) 0.02 m at 34.3 s; seed 20261206131 (inside) 0.02 m at 71.3 s; seed 20261206009 (two) 0.02 m at 72.1 s
- **3Hz/0.3s**: seed 20261206120 (two) 0.01 m at 79.0 s; seed 20261206118 (two) 0.01 m at 9.2 s; seed 20261206089 (two) 0.01 m at 36.7 s; seed 20261206070 (inside) 0.01 m at 88.2 s; seed 20261206172 (inside) 0.01 m at 64.8 s
- **2Hz/0.5s**: seed 20261206190 (inside) 0.00 m at 19.2 s; seed 20261206131 (inside) 0.01 m at 31.7 s; seed 20261206121 (two) 0.01 m at 89.8 s; seed 20261206096 (inside) 0.02 m at 23.0 s; seed 20261206066 (two) 0.02 m at 60.0 s
- **1Hz/0.8s**: seed 20261206172 (inside) 0.01 m at 35.6 s; seed 20261206001 (inside) 0.01 m at 49.9 s; seed 20261206146 (two) 0.01 m at 51.1 s; seed 20261206068 (inside) 0.01 m at 80.2 s; seed 20261206070 (inside) 0.01 m at 36.3 s
- **miss 0.3**: seed 20261206020 (two) 0.01 m at 51.5 s; seed 20261206103 (two) 0.02 m at 6.6 s; seed 20261206016 (two) 0.02 m at 15.3 s; seed 20261206177 (inside) 0.02 m at 22.8 s; seed 20261206096 (inside) 0.02 m at 23.0 s
- **miss 0.5**: seed 20261206185 (inside) 0.01 m at 84.1 s; seed 20261206037 (two) 0.01 m at 12.2 s; seed 20261206187 (two) 0.01 m at 83.5 s; seed 20261206156 (two) 0.02 m at 67.5 s; seed 20261206177 (inside) 0.02 m at 15.4 s
- **jitter 0.08**: seed 20261206044 (inside) 0.01 m at 64.9 s; seed 20261206146 (two) 0.01 m at 44.6 s; seed 20261206020 (two) 0.02 m at 68.1 s; seed 20261206014 (two) 0.02 m at 15.4 s; seed 20261206089 (two) 0.02 m at 40.5 s
- **jitter 0.15**: seed 20261206022 (inside) 0.01 m at 14.5 s; seed 20261206052 (two) 0.01 m at 69.8 s; seed 20261206179 (two) 0.01 m at 89.4 s; seed 20261206121 (two) 0.01 m at 74.8 s; seed 20261206146 (two) 0.01 m at 80.4 s
- **min_px 35**: seed 20261206016 (two) 0.00 m at 15.4 s; seed 20261206119 (inside) 0.01 m at 88.5 s; seed 20261206020 (two) 0.02 m at 34.3 s; seed 20261206131 (inside) 0.02 m at 71.3 s; seed 20261206009 (two) 0.02 m at 72.1 s
- **min_px 50**: seed 20261206119 (inside) 0.01 m at 88.5 s; seed 20261206020 (two) 0.02 m at 34.3 s; seed 20261206009 (two) 0.02 m at 72.1 s; seed 20261206159 (two) 0.02 m at 13.5 s; seed 20261206077 (inside) 0.02 m at 35.5 s
- **lens f x0.85**: seed 20261206103 (two) 0.01 m at 6.5 s; seed 20261206016 (two) 0.01 m at 16.0 s; seed 20261206198 (inside) 0.01 m at 44.5 s; seed 20261206163 (inside) 0.01 m at 19.0 s; seed 20261206089 (two) 0.01 m at 40.7 s
- **lens f x1.15**: seed 20261206131 (inside) 0.00 m at 65.4 s; seed 20261206193 (inside) 0.01 m at 34.8 s; seed 20261206066 (two) 0.01 m at 36.5 s; seed 20261206016 (two) 0.01 m at 15.0 s; seed 20261206146 (two) 0.01 m at 44.7 s
- **gray**: seed 20261206119 (inside) 0.01 m at 88.5 s; seed 20261206018 (two) 0.01 m at 84.3 s; seed 20261206146 (two) 0.01 m at 44.4 s; seed 20261206140 (two) 0.01 m at 22.8 s; seed 20261206131 (inside) 0.02 m at 71.3 s
- **slow+poor**: seed 20261206016 (two) 0.01 m at 22.3 s; seed 20261206152 (two) 0.01 m at 6.2 s; seed 20261206022 (inside) 0.01 m at 43.8 s; seed 20261206179 (two) 0.01 m at 28.5 s; seed 20261206167 (inside) 0.01 m at 40.5 s
- **1Hz/0.8s retuned***: seed 20261206172 (inside) 0.01 m at 35.6 s; seed 20261206001 (inside) 0.01 m at 49.9 s; seed 20261206068 (inside) 0.01 m at 80.2 s; seed 20261206070 (inside) 0.01 m at 36.3 s; seed 20261206083 (two) 0.02 m at 59.4 s

Farthest from the take-off point: 1.711 m (arm lens f x1.15, seed 20261206171, t 85.00 s); fence 2.0 m, layer margin 0.4 m.

CPU seconds per arm: base 83, 3Hz/0.3s 58, 2Hz/0.5s 35, 1Hz/0.8s 21, miss 0.3 80, miss 0.5 75, jitter 0.08 82, jitter 0.15 83, min_px 35 82, min_px 50 81, lens f x0.85 74, lens f x1.15 89, gray 38, slow+poor 34, 1Hz/0.8s retuned* 20

