> English translation of [report.zh.md](report.zh.md) (the Chinese version is the original). · [中文版](report.zh.md)

# ECPS295 x5 Simulation Experiment Report (2026-11-24 to 11-28)

> On the afternoon of 11-24 the user granted five days of 24-hour access to the ROG machine and asked to "run as many simulation experiments and related verification experiments as possible". This report summarizes all results of that campaign (campaign code x5).
> All times are ROG local time (the system shows MST, 1 hour ahead of Pacific time). All results come from simulation; there is no real-hardware data.

## 0. One-Page Conclusion

| Question | Conclusion | Evidence strength |
|---|---|---|
| **N5 pre-registered acceptance**: is the final hardware (front and rear 8×8 ToF + local 3D map + safety shield, `s7_w2map`) safe in worlds it has never seen | **Pass**. lowbox 0/100, cage20 0/32, median coverage 0.462, median path 21.6 m, all three criteria met. The fixed version (see Section 7) passes on re-test as well | Strong (132 new worlds, criteria written down before the first run) |
| Do rangefinding and the safety shield help | Yes. v4 without rangefinder vs w2: 10/132 vs 0/132 runs with contact (McNemar p = 0.002), near-misses 58 vs 0 | Strong |
| **C3: does the brain (connectome) contribute** | **The result splits in two.** The real wiring matters: after shuffling the wiring the safety shield intervenes more, in all 10 Gazebo seeds, and in the null distribution over 30 fast-sim seeds the real wiring ranks first (by median; by mean it only ranks 12th, see 2.2). But **bypass (no LIF, a linear map with the same anatomical relations) is better than the full brain on every metric in Gazebo**, at every speed. The stress test run later on 11-30 (q9, see 2.4) is the same: under new worlds, optical flow noise and drift, bypass is no worse; at drift 0.04 it has 0/40 contacts, the full brain has 8/40 | The wiring matters: strong; the LIF dynamics matter: **not supported** (also not supported under stress conditions) |
| Can the classical optical flow baseline (Control C) replace the brain | No. Under the same safety shield the classical controller has the lowest coverage at every speed in Gazebo (0.29 at cruise 0.5, versus 0.49 for the full brain). After CMA tuning it only approaches the brain by leaning on more safety shield interventions or a higher speed | Medium (two CMA seeds) |
| N4 stress test | ToF noise, range, refresh rate and cruise speed all hold up (0 contacts). **Two cliffs**: uncommanded drift ≥ 0.04 m/s (19/40 with contacts at 0.06), optical flow noise 0.5 (4/40) | Strong |
| Cause of the cliffs | **A geofence defect, not the safety shield.** After drift pushes the aircraft outside the 2.0 m geofence, the safety governor zeroes every forward command, including the safety shield's "push forward" command, so the aircraft is pushed backwards into the net. The same happens on real hardware | Strong (reproduced in fast sim; all 19 Gazebo contacts occurred 3–4 m outside the geofence) |
| Fix | Outside the geofence, zero the forward command only when the nose points outward (`fence_inward`, off by default). Drift 0.06: 19/40 → **0/40**; 0.04 and 0.05: 8, 10 → 0, 0; optical flow noise 0.5: 4 → 0; no regression without drift. Single front board rig: 22/40 → 5/40 | Strong (paired in Gazebo) |

**The most important point for the paper**: the question reviewers are most likely to ask is "with hand-written features and a hand-written decoder, what is the spiking network in between for?". Given the current data, **what helps is the wiring structure of the connectome, not the LIF dynamics**. Either rewrite the C3 claim or find a setting where the LIF does genuinely help. Suggested follow-up experiments are in Section 10.

---

## 1. Experiment Scale and Setup

### 1.1 Scale

| Platform | Content | Count |
|---|---|---|
| Gazebo (ROG, 3 instances in parallel) | 15 batch queues q1–q8 | **3188 flights of 120 s / 300 s, 0 final failures** |
| Gazebo (re-run 11-29 to 11-30) | q9: 4 batches of the bypass stress test | 252 flights of 120 s, 0 failures (see 2.4) |
| Fast sim (ROG, 2 processes) | Speed sweep, shuffled-wiring null distribution | 1632 episodes |
| Fast sim (CMA-ES) | Classical baseline tuning, 2 seeds × 20 generations × 14 individuals × 16 worlds | about 9000 episodes |
| Fast sim (worker diagnostics) | Drift cliff reproduction and fix verification | about 250 episodes |

Throughput about 35–43 runs/hour, RTF 0.46–0.69.

### 1.2 Flight Configuration (identical for all Gazebo runs)

ArduPilot SITL 4.7 + Gazebo Harmonic, `run_g4.py` cruise mode for 120 s (300 s for q4), cruise at 0.5 m/s (except in the speed experiments), simulation-clock pacing (`ECPS_SIMCLOCK=1`), ToF cone ray model (`ECPS_TOF_CONE3D=1`), optical flow navigation, route B exterior altitude, tf10 terrain parameters, position hold (`ECPS_HOLD=pos`), `--fence-turn`.

- Code: ROG worktree `~/sim/wt/x5` (branch `exp/x5`, based on `origin/ecps295-sim` 01a1596)
- Worlds: lowbox_s0..49 (worlds used for training / tuning), lowbox_s50..149 (newly generated for N5, never used before), cage20 (netted cage)
- Paired design: all arms run on the same worlds with the same brain seed, so paired tests can be used

### 1.3 Validity Rules (found on day 1)

When the ROG load is too high and the RTF drops below about 0.3, the wall-clock guard in `run_g4` truncates the flight early (`sim_s` is 0 or too small), and the wall-clock watchdogs (camera stale, height source stale, brain stalled) also fire spuriously. `runq.sh` marks such runs as FAILED and re-runs them. After day 1 the limit was set to at most 3 Gazebo instances and only one CMA seed at a time, and no invalid run occurred afterwards.

### 1.4 Statistical Method

Runs with contact are tested with the exact McNemar test and one-sided 95% Clopper-Pearson upper bounds; continuous metrics use the paired Wilcoxon test and bootstrap 95% confidence intervals, with Holm correction for multiple comparisons. The script is `~/sim/x5/x5_stats.py`, which ships with its own tests; it crashed once on missing metrics and was fixed on 11-26.

---

## 2. Control Arms with the Safety Shield On (q1 + qcl + qcl2 + q5, Gazebo)

66 worlds (lowbox_s0..49 + cage20 seeds 0..15), 66 runs per arm.

### 2.1 Summary per Arm (paired against w2)

| Arm | Description | With contact | Near-misses | Median min clearance | Median coverage | Safety shield interventions (median ticks) |
|---|---|---|---|---|---|---|
| **w2** | Full brain, front and rear boards | 0/66 | 1 | 0.212 m | 0.500 | **35** |
| w1 | Full brain, front board only (the current rig) | 0/66 | 1 | 0.204 m | 0.481 | 132 |
| boff | Brain off | 0/66 | 1 | 0.181 m | 0.519 | 191 |
| nolm | Looming input removed | 0/66 | 2 | 0.176 m | 0.538 | 222 |
| black | Camera fully black | 0/66 | 5 | 0.167 m | 0.558 | 186 |
| frozen | Camera frozen at the first frame | 0/66 | 2 | 0.170 m | 0.568 | 152 |
| **byp** | No LIF, linear map (see 2.3) | 0/66 | 0 | **0.258 m** | **0.587** | **0** |
| cls0 | Classical baseline, default parameters | 0/66 | 0 | 0.438 m | 0.250 | 0 |
| cls1 | Classical baseline, CMA seed 1, cruise 0.575 | 0/66 | 0 | 0.196 m | 0.577 | 158 |
| cls2 | Classical baseline, CMA seed 2, cruise 0.715 | 0/66 | 0 | 0.346 m | 0.346 | Paired difference −21.5 |

Paired differences (arm − w2, p values after Holm correction):

- Safety shield interventions: boff +128.5 (6.6e-9), nolm +164.5 (2.9e-9), black +103 (4.7e-9), frozen +83.5 (4.7e-9), w1 +80 (4.7e-9), cls1 +120.5 (3.0e-9), byp −29 (1.9e-8)
- bypass: coverage +0.077 (7.0e-6), min clearance +0.055 m (5.2e-5)
- cls2: coverage −0.115 (1.9e-6), path +8.9 m, min clearance +0.116 m

**Conclusion**
1. With the safety shield on, every arm has 0 contacts, McNemar p = 1. Whether there is a brain does not affect whether the aircraft crashes.
2. The effect of the brain shows up in **whether the safety shield has to act**: the full brain needs a median of 35 ticks, while brain-off, looming-removed, black screen and frozen all land in 150–220 ticks. In other words, with a brain the aircraft avoids the obstacles by itself.
3. Brain-off and bad-camera runs actually have higher coverage, because the aircraft uses the safety shield to "graze past" the obstacles instead of actively slowing down and avoiding them.
4. bypass is better than the full brain on every metric, see 2.3.

### 2.2 Shuffled Wiring (Maslov-Sneppen degree-preserving rewiring)

**Gazebo, 10 seeds × 66 worlds**: 0 contacts throughout. The paired median difference in safety shield interventions is positive for every seed:

| Seed | shf1 | shf2 | shf3 | shf4 | shf5 | shf6 | shf7 | shf8 | shf9 | shf10 |
|---|---|---|---|---|---|---|---|---|---|---|
| Intervention difference (ticks) | +23 | +62 | +43 | +21.5 | +14 | +18.5 | +19 | +2.5 | +27 | +5.5 |
| Holm p | 4e-4 | 2e-5 | 3e-6 | 4e-4 | 0.055 | 5e-4 | 9e-5 | 0.002 | 1e-5 | 0.024 |

The direction is consistent in 10/10 cases, one-sided sign test p ≈ 0.001. Coverage varies by seed, from −0.06 to +0.12.

**Fast-sim null distribution (30 seeds × 32 worlds)**:

| Metric | Full brain | 30 shuffled seeds (min / median / max) | Rank of the full brain out of 31 |
|---|---|---|---|
| Safety shield interventions (median ticks) | **3** | 7.5 / 31.5 / 80.5 | Fewest, 1st (permutation p = 1/31 ≈ 0.03) |
| Median min clearance | **0.317 m** | 0.18 / 0.21 / 0.32 | 30th (second largest) |
| Mean coverage | 0.341 | 0.37 / 0.415 / 0.47 | Lowest, 1st |
| Near-miss episodes | 0/32 | 29/960 in total | — |

Brain-off 135.5 ticks, bypass 0 ticks.

Note (checked while plotting on 11-29): the intervention ticks have a long-tailed distribution, with a few episodes clamped for a long time. The table above ranks 1st by **median**; by **mean** per arm the full brain is 68.7 ticks and only ranks 12th out of 31. The paper therefore has to state that the median is used, or switch to a metric that is more robust to the long tail (e.g. "fraction of episodes with an intervention") and redo the permutation test. The 10 Gazebo seeds use the paired median difference and are not affected by this issue.

**Conclusion**: the real wiring makes flight more conservative, gives the largest safety margin, and needs the safety shield least, at the cost of the lowest coverage. Both platforms agree. This can serve as evidence for C3 "the wiring matters".

### 2.3 Why bypass is better

bypass (`rl/arms.py`): it does not run the LIF network and instead maps the encoder input rates directly and linearly onto pseudo DN firing rates following MiniFly's anatomical relations: optical flow + halteres → DNg02 (turning), ipsilateral looming + textureless + near-range ToF → DNp03 (obstacle-avoidance scanning), looming − threshold → DNp01 (escape). There are 8 gains in total; all of them use default values here and **were not tuned**. The downstream decoder and the safety shield are exactly the same.

Gazebo, 50 lowbox worlds, medians over the cruise phase:

| | Forward command | Time in avoidance state | Safety shield intervention time | DNg02 left-right difference | DNp03 |
|---|---|---|---|---|---|
| w2 full | 0.18 | 18% | 1.4% | 8.9 Hz | 1.0 Hz |
| byp | 0.25 | 9% | 0% | 1.7 Hz | 3.8 Hz |

Interpretation (a hypothesis, not tested separately): the LIF output has a large left-right difference and is noisy firing. The result is twice as many avoidance episodes and slower motion, hence lower coverage. The bypass obstacle-avoidance channel responds more strongly and more stably, rounds off the obstacles early, and the safety shield never has to act.

**Speed sweep (Gazebo, 40 worlds, median coverage; the brackets hold the median safety shield intervention ticks)**:

| Cruise | 0.35 | 0.5 | 0.65 | 0.8 |
|---|---|---|---|---|
| Full brain | 0.44 (51) | 0.49 (45) | 0.53 (42) | 0.52 (57) |
| bypass | 0.53 (0) | 0.56 (0) | 0.55 (0) | 0.53 (0) |
| Classical cls2 | 0.15 (0) | 0.29 (4.5) | 0.37 (5, **1 contact**) | 0.42 (0.5) |

Min clearance: bypass is larger than the full brain by 0.04–0.08 m at every speed. At 0.8 the coverage is essentially tied (median 0.53 vs 0.52, mean 0.50 in both cases); at 0.8 the advantage of bypass shows up mainly in the safety shield interventions and the clearance.

**Fast sim does not reproduce this difference**: at 0.5 both have a coverage of 0.34, and above 0.6 the brain is even slightly better. The difference has to do with Gazebo's camera rendering and optical flow, which fast sim cannot model. The paper should use the Gazebo results and state this limitation of fast sim.

Also, both the brain and bypass limit their own speed: in fast sim, raising the cruise setting from 0.3 to 0.8 only raises the actual forward speed from 0.15 to 0.19 m/s; the classical controller goes from 0.19 to 0.35 m/s.

### 2.4 bypass Stress Test (q9, re-run 11-29 to 11-30, Gazebo)

Purpose: test whether "the LIF is more stable under noise or interference". If that holds, the LIF part of the C3 claim can still be kept. Method: re-run with bypass the 4 conditions the full brain has already run, with identical worlds, seeds and parameters, paired with the full brain per world. The configuration is the original `s7_w2map` with the geofence fix **not** enabled. 252 runs in total, 0 failures. In the early morning of 11-30 the ROG laptop slept twice while running on battery; all runs after a sleep were invalid and were removed per the validity rules and re-run.

| Condition (full brain queue it is compared against) | With contact: brain → bypass | Near-misses: brain → bypass | Min clearance difference | Coverage difference | Safety shield intervention difference (ticks) |
|---|---|---|---|---|---|
| N5 new worlds, 132 of them (q2 w2) | 0 → 0 | 0 → 1 | +0.041 m (p = 1e-5) | +0.058 (p = 6e-10) | −42.5 (p = 4e-16) |
| Optical flow noise 0.25 (q3f5) | 0 → 0 | 7 → 2 (p = 0.18) | +0.096 m (p = 0.004) | +0.058 (p = 0.04) | −44.5 (p = 2e-6) |
| Optical flow noise 0.5 (q3f10) | 4 → 1 (p = 0.38) | 15 → 7 (p = 0.08) | +0.096 m (p = 0.005) | +0.058 (p = 0.02) | −33.5 (p = 2e-4) |
| Drift 0.04 (q6d4) | **8 → 0** (p = 0.008) | 18 → 7 (p = 0.02) | +0.107 m (p = 7e-5) | +0.125 (p = 4e-5) | −148 (p = 7e-6) |

All differences are paired median differences of bypass minus brain; p is from the exact McNemar or Wilcoxon test. Each table compares only one arm, so Holm correction does not change p. Under optical flow noise there is no significant difference in the maximum EKF error between the two: the noise hurts navigation, not the controller.

**Conclusion**: the hypothesis is not supported. Under all stress conditions bypass is no worse than the full brain and mostly better. At drift 0.04 the original geofence defect made the full brain have 8/40 contacts, while bypass had 0/40. bypass rarely relies on the safety shield (median interventions 0), so the problem of the shield being zeroed by the geofence affects it little. At optical flow noise 0.5 bypass also has 1 contact, which shows that when the navigation error is too large both can go wrong.

**One point to note**: bypass spends clearly more time flying over the low boxes (`over_box_s` median: 18.9 s vs 7.6 s on the N5 new worlds, 16–20 s vs 7–8 s in each stress group). In other words, bypass more often flies over the low boxes instead of going around them. Its larger clearance and fewer interventions may partly come from this. How `min_clearance_m` computes the clearance for an overflight has not been checked; that has to be pinned down before these clearance numbers are cited in the paper.

Statistics tables: in the experiment directory, `results/q9n_stats.md`, `q9_bypf5_stats.md`, `q9_bypf10_stats.md`, `q9_bypd4_stats.md`.

---

## 3. Classical Optical Flow Baseline (Control C)

### 3.1 Implementation

`ecps295/classic_ctrl.py` (branch `exp/x5-classic`, implemented by an Opus 5.5 worker; I reviewed it and re-ran the 14/14 unit tests). It reads the same retinal features as the brain and outputs the same `FlightCommand`, replacing only the "encoder → brain → decoder" layer. The rules include: centering the optical flow (with gyro-based derotation), computing the time to collision (TTC) from the expansion rate and then braking and scanning, textureless scanning, optical-flow speed control, ventral retreat, and near-range ToF weighting. There are 13 rule parameters in total; the CMA search space is 18-dimensional (plus the cruise speed and the ToF input parameters).

### 3.2 CMA-ES Tuning (fast sim v3 half, fitness v6, safety proxy as a hard constraint)

| Seed | Best on the training set | Held-out result |
|---|---|---|
| 1 | F = +0.373, coverage 0.49 (same batch reference v3_2: +0.272, 0.37) | All 4 evaluations are infeasible; the best one (generation 14) has F = −1.532 and violates the "safety shield intervention fraction" constraint (0.068 vs the reference 0.050) |
| 2 | — | Generation 14 is **feasible**: F = 0.2965 vs the reference 0.2946, essentially a tie; coverage 0.417 vs 0.381; cruise 0.715 |

### 3.3 Gazebo Validation

See cls0 / cls1 / cls2 in the table in 2.1, and the speed sweep in 2.3.

**Conclusion**: the classical controller is either very conservative (coverage 0.25 with the default parameters), or it buys coverage by relying on more safety shield interventions (cls1 intervenes 120 ticks more), or it flies farther by going faster but repeats the route a lot (cls2 path +8.9 m, coverage actually −0.115). **At the same speed, its coverage never exceeds the full brain's**. This control supports "better than simple hand-written rules", but the bypass result shows that what does the work is the anatomical structure, not necessarily the spiking network.

---

## 4. N5 Pre-Registered Acceptance (q2, Gazebo)

The criteria were written into `~/sim/x5/PREREG_q2.md` before the first run (11-24 16:40 PST): worlds lowbox_s50..149 (brain seed k + 200) plus cage20 (seeds 16..47), none of which had been used by any earlier design, tuning or test.

| Criterion | w2 both boards | w1 front board | v4 no rangefinder | Fixed version dc (q8n) |
|---|---|---|---|---|
| lowbox runs with contact ≤ 4/100 | **0/100** ✓ (upper bound 3.0%) | 0/100 | 6/100 | **0/100** ✓ |
| cage20 runs with contact ≤ 1/32 | **0/32** ✓ | 0/32 | 4/32 | **0/32** ✓ |
| lowbox median coverage ≥ 0.35 | **0.462** ✓ | 0.442 | 0.432 | **0.462** ✓ |
| lowbox median path ≥ 20 m | **21.6 m** ✓ | 20.4 m | 21.3 m | **21.5 m** ✓ |
| Near-miss runs (secondary metric) | 0/132 | 3/132 | 58/132 | 4/132 |

- **w2 passes**. The fixed version passes as well and shows no significant difference from w2 on any metric: near-misses 4 vs 0, p = 0.125; coverage difference −0.019, p = 0.63.
- v4 vs w2: contacts 10 vs 0 (p = 0.002), min clearance −0.104 m (p = 4e-9), no difference in coverage. The rangefinding safety is not bought by flying less.
- w1 vs w2: contacts are 0 in both, safety shield interventions +80.5 ticks (p = 2e-16), path −0.55 m (Holm p = 0.037). The current single-front-board rig also meets the numeric N5 criteria.

---

## 5. N4 Stress Test (q3 series + q6, Gazebo)

40 worlds (lowbox_s0..29 + 10 brain seeds of cage20), all paired against ref. The min clearance difference is the paired median difference; those marked "≈" are the difference of the two medians.

| Condition | With contact | Near-misses | Min clearance difference | Median coverage | Max EKF error difference |
|---|---|---|---|---|---|
| ref | 0/40 | 0 | — | 0.49 | — |
| ToF noise 3% / 6% | 0 / 0 | 2 / 0 | ≈0 | 0.44 / 0.49 | ≈0 |
| ToF range 1.2 / 2.0 m | 0 / 0 | 0 / 1 | ≈0 | 0.45 / 0.45 | ≈0 |
| ToF refresh 5 Hz | 0 | 0 | ≈0 | 0.48 | ≈0 |
| Cruise 0.35 / 0.65 / 0.80 | 0 / 0 / 0 | 1 / 1 / 0 | ≈0 | 0.44 / 0.53 / 0.52 | ≈0 |
| Optical flow noise 0.25 | 0 | 7 (p = 0.016) | −0.046 m (p = 0.001) | 0.52 | +0.32 m (p = 3e-10) |
| **Optical flow noise 0.5** | **4/40** | 15 | −0.091 m | 0.45 | **+0.70 m** (p = 2e-11) |
| Drift 0.03 m/s | 1/40 | 4 | ≈0 | 0.50 | ≈0 |
| **Drift 0.04** | **8/40** (p = 0.008) | 18 | ≈ −0.10 m | 0.44 | — |
| **Drift 0.05** | **10/40** (p = 0.002) | 25 | ≈ −0.17 m | 0.41 | — |
| **Drift 0.06** | **19/40** (p = 4e-6) | 31 | −0.20 m | 0.38 | +0.06 m |
| Drift 0.03 + keep the hover hold | 0/40 | 3 | ≈0 | 0.47 | — |
| Drift 0.06 + keep the hover hold | 10/40 | 18 | ≈ −0.11 m | 0.47 | — |

How the drift is injected (`mavlink_twin.py`, `ECPS_DRIFT_MPS`): after the safety shield, a constant world-frame velocity is added to every velocity command; its direction is determined by the brain seed and the safety shield cannot see it. The original implementation skipped the position hold when drift was enabled, which is a confounding factor. So I added `ECPS_DRIFT_HOLD=1`: it keeps the position hold and slides the hover target at the drift speed (timed from the flight controller start time). With the hover hold added the contacts are halved (19 → 10), but the problem is not solved.

**Conclusion**: ToF degradation and speed are both handled. The cliffs lie between drift 0.03 and 0.04 m/s, and at optical flow noise 0.5. The cause is in Section 6.

---

## 6. Geofence Defect and Fix

### 6.1 Root Cause

The diagnostics were done by an Opus 5.5 worker in a separate worktree `~/sim/wt/x5d` (branch `exp/x5-drift`); I checked its conclusions:

1. Drift pushes the aircraft outside the 2.0 m geofence (`envs.py` `geofence_radius_m`).
2. Outside the geofence, `SafetyGovernor.filter` (`src/flydrones/safety.py`) zeroes every positive forward command and **does not look at the heading of the aircraft**.
3. The "push forward, get away from the obstacle behind" commands from the safety shield (+0.49 to +0.60) are zeroed as well. The aircraft's nose points inward but it cannot advance, and the drift pushes it backwards into the net behind the tail.

Evidence:
- In fast sim, 14 of the 15 contacts over 4 seeds are of this kind: in the 2 s before contact, all 41 ticks were zeroed by the geofence.
- I checked in Gazebo: all 19 contacts of dr6 happened 3.0–4.0 m from the centre (both the EKF and the ground truth), all outside the geofence.
- Ruled out causes: contradictory front/back constraints (they never occurred in these windows) and the 0.04 dead band.
- At optical flow noise 0.5 the EKF error is about 0.7 m, which also lets the aircraft cross the geofence.

**This defect exists on real hardware as well**: as soon as the aircraft is pushed outside the geofence by an external force or an EKF error, it can never fly forward again.

### 6.2 Fix (off by default)

| Config key (under `struct.shield`) | Effect |
|---|---|
| `fence_inward` | Outside the geofence, zero the forward command only when the nose points outward; when it points inward the aircraft is allowed to fly back |
| `nearest_last` | When the constraints contradict each other, the nearest obstacle wins. In measurements it gives no extra benefit, but it fixed a problem related to the order of the constraints |

- Commits: worker `dba3846` (`exp/x5-drift`), merged into `exp/x5` as `dd597ae`; neither has been pushed.
- New configs: `minifly/x5_w2map_dc.yaml` (s7_w2map + the two switches), `minifly/x5_w1map_dc.yaml` (single front board + the two switches).
- New tests: `scripts/shield_drift_test.py`, 11/11 pass. The worker ran `rl.gates all` and the result is the same before and after (the 4 stale-anchor checks were already failing); re-running the old episodes with the new code and the switches off gives identical results field by field.

### 6.3 Validation

**Fast sim (32 worlds)**

| Drift | Contacts before the fix | Contacts after the fix | Min clearance after the fix | Coverage (before → after) |
|---|---|---|---|---|
| 0 | 0 | 0 | 0.29 m | 0.341 → 0.347 |
| 0.03 | 1 | 0 | 0.27 m | 0.326 → 0.344 |
| 0.06 | 15 | 1 | 0.19 m | 0.282 → 0.323 |

There is 1 contact left, and it is a different problem: the map does not contain that low box, and the baseline configuration also crashes in the same world.

**Gazebo (40 worlds, paired with the same worlds as Section 5)**

| Condition | Before the fix | After the fix | Near-misses after the fix | Min clearance after the fix | Coverage after the fix |
|---|---|---|---|---|---|
| No drift | 0/40 | 0/40 | 0 | 0.221 m (vs ref +0.005, p = 0.29) | 0.49 (difference 0) |
| Drift 0.04 | 8/40 | **0/40** | 5 | 0.216 m | 0.50 |
| Drift 0.05 | 10/40 | **0/40** | 4 | 0.214 m | 0.49 |
| Drift 0.06 | 19/40 | **0/40** (paired p ≈ 4e-6) | 5 | 0.205 m | 0.49 |
| Optical flow noise 0.5 | 4/40 | **0/40** | 10 | 0.186 m | 0.50 |
| Single front board, drift 0.06 | 22/40 | **5/40** | 11 | 0.207 m | 0.46 |
| N5 new worlds (132) | 0/132 | 0/132 | 4 | 0.215 m | 0.49 |

**Conclusion**: the fix removes the cliffs and introduces no regression. The single-front-board rig still has 5/40 left; the cause has not been analysed yet and is suspected to be related to the missing sensor at the tail.

---

## 7. Long Duration (q4, 300 s, Gazebo)

30 worlds (20 lowbox + 10 cage20):

| | With contact | Near-misses | Median coverage | Median path | Median safety shield interventions |
|---|---|---|---|---|---|
| w2 | 0/30 | 1 | 0.645 | 53.7 m | 112 |
| w1 | 0/30 | 4 | 0.663 | 54.0 m | 386 (+261, p = 1e-7) |

There are no cumulative problems within 300 s. The single front board needs markedly more help from the safety shield.

---

## 8. Impact on the Paper's Claims

| Claim | Previous state | After x5 |
|---|---|---|
| C3: behaviour comes from the structure of the connectome | ❌ Three controls missing | All three controls (brain off, shuffled wiring, classical baseline) are done. **The wiring structure matters** (shuffled wiring 10/10, ranked first in the null distribution; brain-off interventions +128 ticks). **The LIF dynamics do not matter** (bypass is better on every metric; the same holds in the q9 stress test, so the fallback claim "the LIF is more stable under interference" is not supported either). Recommend rewording to "the anatomical wiring of the connectome provides the obstacle-avoidance structure", or adding an experiment that finds a setting where the LIF helps |
| C6: rangefinder + map + safety shield push the contacts close to 0 without reducing coverage | Simulation ✅, real hardware ❌ | Strengthened in simulation: the N5 pre-registration passes (0/132, upper bound 2.2%); the v4 control gives p = 0.002; the 300 s long-duration run gives 0/30. Real hardware is still missing |
| N4: stress test | 🔄 | Done. The geofence defect was found and fixed |
| N5: large-sample pre-registered acceptance | ❌ | **Pass** (both the original configuration and the fixed version pass) |

---

## 9. Limitations

1. Everything is simulation. Gazebo's camera, optical flow and ToF are all models; the drift injection is a simplified external-force model.
2. Fast sim and Gazebo give opposite conclusions on the bypass comparison. Fast sim cannot be used to judge this question.
3. The mechanism behind the bypass advantage (LIF output noise) is only a hypothesis derived from the DN statistics; it has not been tested separately.
4. Only two CMA seeds were tuned for the classical baseline; the cruise speed of cls2, 0.715, is faster than the brain's, so speed is a confounding factor and the speed sweep only partly separates it.
5. cage20 has only one layout (what varies is the brain seed, not the layout).
6. The single front board after the fix still has 5/40 contacts; the cause has not been analysed.
7. The geofence fix has been merged into `ecps295-sim` (pushed as 0a0ca4a on 11-29), but it is not on the Pi and has not been verified on the bench or on real hardware.
8. bypass spends 2–3 times as long flying over the low boxes as the full brain (2.4); its clearance advantage may partly come from overflying rather than going around, and this has not been checked.

## 10. What Was Not Done and Suggested Follow-Up

| Suggestion | Purpose | Estimate |
|---|---|---|
| ~~bypass behaviour on new worlds and under stress conditions~~ | Done on 11-30 (q9, 2.4): not supported | — |
| Check how `min_clearance_m` computes the clearance when flying over a low box; compare bypass and the brain split by "overflight / detour" | Whether the bypass clearance advantage comes from overflying | about 1 h offline |
| Tune the 8 bypass gains (CMA) | Fair comparison: the brain's parameters were tuned, bypass uses the defaults | about 4 h in fast sim |
| Analyse the 5 contacts that remain on the single front board after the fix | The current rig is the single front board | about 1 h offline |
| Merge the geofence fix into the main branch → deploy to the Pi → bench check | The defect exists on real hardware too | needs the user's consent |
| Check whether the companion program on the Pi has fence turn enabled | The fix depends on the nose pointing inward | offline |

## 11. File Locations

| Content | Location |
|---|---|
| Queues, scripts, pre-registration, statistics tables | ROG `~/sim/x5/` (`chain.log`, `queue.list`, `q*.txt`, `*.env`, `runq.sh`, `chain.sh`, `x5_stats.py`, `twin_sweep.py`, `PREREG_q2.md`, `results/*.md|csv|jsonl`) |
| Data for each run | ROG `~/sim/runs/x5{a,n,s,l}_*` (`run.json`, `run.csv`, logs; the large files have been trimmed, the flight controller logs are gzipped) |
| Experiment code | ROG `~/sim/wt/x5` (branch `exp/x5`: classical baseline merge + geofence fix `dd597ae`; `ECPS_DRIFT_HOLD` in `mavlink_twin.py`, the run script patches and `minifly/x5_*.yaml` are not committed yet) |
| Classical baseline development | ROG `~/sim/wt/x5c` (branch `exp/x5-classic`, d0ae652 + feead70); CMA output `ecps295/rl/out/x5c_s1`, `x5c_s2` |
| Geofence fix development | ROG `~/sim/wt/x5d` (branch `exp/x5-drift`, dba3846; the worker's raw results are in `scratch/`) |
| New worlds lowbox_s50..149 | ROG `~/sim/wt/x5/ecps295/gazebo/worlds/` (about 28 MB, not put in the public repository, can be regenerated with `make_quad.py`) |

**Division of work**: the classical baseline controller, and the geofence diagnostics and fix were done by Claude Opus 5.5 workers (all run remotely on the ROG); the statistics script `x5_stats.py` was done by a Codex worker. The experiment design, the queues, the checking of the results and this report were done by the main session.
