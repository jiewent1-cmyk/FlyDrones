> English translation of [report_followup.md](report_followup.md) (the Chinese version is the original). · [中文版](report_followup.md)

# ECPS295 safety ablation: follow-up experiments (rounds 3 and 4, and Gazebo)

Date: from the evening of 2026-11-21. This document continues 《ECPS295_安全性消融仿真报告_20261121.md》. It records the simulation experiments added for the final presentation on December 10.

**Status**

| Experiment | Content | Status |
|-|-|-|
| 4 | Root cause of lateral drift after a trigger, synthetic rangefinder countermeasure (round 4, 750 + 140 runs) | Done, see Sections 1–3 |
| 1, 2, 3, 5 | False-trigger check of the 0.3 s invalid trigger, threshold sweep, fault magnitude sweep, small-sample arms topped up to 20 runs (round 3, 4188 new runs) | Done, see Sections 7–10 |
| 8a | Gazebo: companion hang (30 runs) | Done, see Section 12 |
| 6, 7 | Gazebo: front ToF vs front and rear ToF, landmark correction on/off | Done (84 + 56 runs), Sections 13 and 14 |
| Extra | Bias limits against slow drift (round 5, 632 runs) | Done, Section 15 |
| Extra | Changes ported to the worktree + closed-loop regression (round 6, 440 runs) | Done, Section 17 |
| Extra | Experiment 7 rerun with more optical flow noise (56 runs) | Done, Section 18 |
| 8b, 8c | Ground station link loss, emergency stop, companion process killed | Cancelled (2026-11-22): the scripts run only on the Orange Pi, and the Pi is not available |

All results are from simulation (ArduCopter 4.7.0 SITL, 1x speed, real `HeightGuard` code in the loop, 6 m netted cage, 1.5 m/s wind). The safety classes are defined as in the main report.

## 1 Root cause of lateral drift after a trigger

The main report left one problem open: in the roughly 5 s of landing after the guard triggers, the drone can drift several meters sideways. We used `diag.py` to compare the truth values in the FC logs with the EKF estimates. There are two mechanisms.

**Mechanism 1: the rangefinder reading is valid but too low.** The EKF3 height above ground (`XKF5.HAGL`) follows the faulty rangefinder. At a true 2 m it reads only 0.05 m. Optical flow velocity equals angular rate times height above ground, so it shrinks to about 1/40. The EKF believes the speed is 0.02 m/s while the truth has reached 1.0–1.16 m/s. The position loop loses velocity feedback. An extra tilt of 1.5–2° integrates to about 3 m in 5.7 s. Switching the height source to baro (source set 3) does not change the height above ground, so "switch first, then land" cannot fix this. After touchdown the same mechanism makes the EKF velocity diverge (false velocity −1.16 m/s, desired roll 25°). This is the origin of the "landed, not disarmed" class.

**Mechanism 2: the rangefinder is out of range.** The EKF velocity is correct, but the filter status flags are lost (relative horizontal position, terrain height). The FC judges the position unavailable. The attitude command during landing is zero, and the 1.5 m/s wind blows the drone 5–8 m.

The two mechanisms share one thing: the FC has no trustworthy height above ground.

## 2 Countermeasure: synthetic rangefinder (round 4)

**Method.** The companion subtracts the bias tracked by the guard from the baro height and synthesizes a `DISTANCE_SENSOR` stream (id 2, facing down). The FC is configured to use it as the second rangefinder (`RNGFND2_TYPE 10`).

- On the ground: send (the arm check needs data).
- In normal flight: do not send. The FC uses only the real rangefinder.
- After the guard triggers, or when the real rangefinder is invalid in the air: send. At the trigger, also set `RNGFND1_MIN` to 50 so the FC drops the faulty sensor. Then switch the source set and send the land command as before.
- The bias is taken from 5 s before the trigger, because the fault has already pulled the bias off at the moment of the trigger.
- The guard monitors the real sensor through `DISTANCE_SENSOR[0]`. The `RANGEFINDER` message gives whichever sensor the FC has selected, which would make the guard monitor its own synthetic data.

**Arms compared**

| Arm | Configuration |
|-|-|
| FULL | Current design: switch to baro height after the trigger, then land |
| X_OOR | FULL + trigger when the rangefinder is invalid for 0.3 s |
| X_SYN | FULL + synthetic rangefinder |
| X_SYN_OOR | X_SYN + trigger when the rangefinder is invalid for 0.3 s |
| X_SYN_L1 | X_SYN_OOR, but without switching the height source (control) |

Each arm has 25 conditions × 10 runs. The FULL data come from the first two rounds (20 runs per cell).

### 2.1 Lateral offset after a trigger

11 rangefinder faults combined, 110 runs per arm (220 for FULL). The value is the maximum distance from the 2 m route square between the trigger and touchdown.

| Arm | Median (m) | 90th percentile (m) | Max (m) | Share above 1 m | Max horizontal speed after trigger (m/s) |
|-|-|-|-|-|-|
| NOGUARD | 3.93 | 6.62 | 16.00 | 67% | 2.76 |
| FULL | 0.59 | 3.89 | 7.92 | 39% | 2.04 |
| X_OOR | 0.69 | 2.52 | 4.07 | 42% | 2.23 |
| X_SYN | 0.20 | 0.60 | 1.04 | 1% | 1.14 |
| X_SYN_OOR | 0.18 | 0.63 | 2.38 | 2% | 0.99 |
| X_SYN_L1 | 0.22 | 0.68 | 5.30 | 5% | 2.46 |

### 2.2 Safety classes

| Arm | Runs | OK | Abort | Degraded | Unsafe | Landed, not disarmed |
|-|-|-|-|-|-|-|
| NOGUARD | 521 | 250 | 18 | 74 | 179 | 0 |
| FULL | 522 | 221 | 162 | 64 | 69 | 6 |
| X_SYN | 250 | 110 | 126 | 9 | 5 | 0 |
| X_SYN_OOR | 250 | 99 | 135 | 15 | 1 | 0 |
| X_SYN_L1 | 250 | 99 | 113 | 31 | 6 | 1 |

The arms do not have exactly the same mix of conditions (FULL includes all 23 conditions at 20 runs per cell). A per-condition view is more accurate:

| Fault | FULL (20 runs) | X_SYN_OOR (10 runs) | Min distance to wall FULL / X_SYN_OOR (m) |
|-|-|-|-|
| Collapse to 0.1 m for 5 s (r_g5) | 7 unsafe, 6 landed not disarmed, 4 degraded | 10 abort | −1.33 / 1.14 |
| Collapse, no recovery (r_gN) | 6 unsafe, 3 degraded | 9 abort, 1 degraded | −3.35 / 0.84 |
| Reads low from the climb on, no recovery (r_h) | 2 unsafe, 6 degraded | 10 abort | −0.73 / 1.63 |
| Stuck at 0.2 m from take-off (r_k) | 3 unsafe, 7 degraded | 9 abort, 1 degraded | −0.60 / 1.15 |
| Out of range for 3 s (r_oor3) | 20 unsafe | 10 abort | −5.92 / 1.84 |
| Reads low + baro drift (x_h_drn) | 10 unsafe, 4 degraded | 10 abort | −1.88 / 1.45 |
| Collapse + 0.5 m baro noise (x_gN_noise) | 6 unsafe, 4 degraded | 9 abort, 1 unsafe | −2.38 / −0.38 |
| Slow drift 0.1 m/s (r_i) | 2 unsafe, 18 degraded | 10 degraded | −0.63 / 1.53 |

A negative number means the drone crossed the cage wall.

### 2.3 False triggers

10 conditions without a rangefinder fault (no fault, 3 m/s wind, baro step and drift, baro noise, optical flow scale and noise): 300 runs in the three synthetic rangefinder arms, 0 triggers. In the optical flow noise condition each arm had 1 degraded run (0.93–1.00 m from the wall). FULL had the same. It comes from the optical flow itself and is unrelated to the guard.

### 2.4 Remaining problems

1. **With large baro noise the synthetic rangefinder is poor too.** The only unsafe run (X_SYN_OOR, collapse + 0.5 m baro noise, run 1) drifted 2.38 m during landing. The synthetic rangefinder comes from the baro, so the noise goes straight into the height above ground.
2. **Slow drift has already caused excess height before the trigger.** At 0.1 m/s drift the drone has climbed to 3.3 m when the guard triggers. All of these count as degraded. This is a detection threshold issue, see the threshold sweep in round 3.
3. **Adding only the synthetic rangefinder is not enough.** In the slow drift condition, 5/10 X_SYN runs touched down faster than 1.0 m/s (the guard did not trigger, but the real rangefinder became invalid during the descent, the synthetic rangefinder was enabled, and the FC got both streams at once). This disappears after adding "trigger when invalid for 0.3 s". The recommended configuration is X_SYN_OOR.
4. **Switching the height source is still needed.** The control arm X_SYN_L1, which does not switch the source set, had 6 unsafe runs and shot up to 5.33 m at most. Keep "switch first, then land".
5. **Stuck from take-off (r_k) still overshoots to 3.9 m.** The drone has already climbed within the detection time (about 6.9 s). The synthetic rangefinder does not change the detection speed.

## 3 Monitor defect: invalid readings enter the filter (round 4 addendum)

**Symptom.** With four rangefinder dropouts of 0.2 s each (reading out of range), the guard triggered a landing in every arm that has the guard: FULL 2/2, X_OOR 2/2, the three synthetic rangefinder arms 30/30. The reason in the log is "rangefinder and baro differ by −1.0 m".

**Cause.** `step()` in `baro_range_monitor.py` only checks that the reading is finite. Out-of-range readings (about 8–12 m) still enter the rangefinder low-pass filter. The filter time constant is about 0.3 s, so a 0.2 s dropout raises the filtered value by several meters. After the reading recovers, the residual needs about 0.6 s to fall back, which exceeds the 0.5 s hold time. The problem is present in commit b3a6691.

**Fix (only in the experimental copy on ROG).** Invalid readings do not enter the filter, and the filtered value is held. The first version of the fix had a defect: the first reading on the ground, 0.0 m, is invalid, so the filtered value was never initialized, later frames raised an exception, and the guard thread crashed. 14 of 120 runs crashed, and 5 of them were unsafe because there was no guard. We added the initialization and reran these 14. **This is a lesson in itself: a crashed guard equals no guard, and the real drone needs supervision that the guard is alive.**

**Verification (arm X_SYN_FIX = X_SYN_OOR + fix, 10 runs per cell, 120 runs in total, no crashes)**

| Condition | Result | Triggers | Median trigger time (after arming, s) |
|-|-|-|-|
| No fault / 3 m/s wind / baro step | 30 OK | 0/30 | – |
| 0.2 s dropout × 4 | 10 OK | 0/10 | – |
| Out of range for 0.3 s | 10 OK | 0/10 | – |
| Out of range for 1 s | 10 abort | 10/10 | 9.29 |
| Out of range, no recovery | 10 abort | 10/10 | 9.30 |
| Out of range for 3 s (r_oor3) | 10 abort | 10/10 | 9.30 |
| Collapse, no recovery (r_gN) | 10 abort | 10/10 | 9.51 |
| Reads low from the climb on (r_h) | 10 abort | 10/10 | 6.90 |
| Stuck from take-off (r_k) | 7 abort, 3 degraded | 10/10 | 6.90 |
| Slow drift (r_i) | 10 degraded | 10/10 | 20.51 |

The fault is injected 6 s after entering auto mode, which is about 9.0 s after arming, so the out-of-range detection delay is about 0.3 s. The unfixed X_SYN_OOR triggered a landing 10/10 in both the 0.3 s out-of-range and the 0.2 s dropout conditions.

## 4 To do before using this on the real drone

None of the following is done yet. The experimental code is only in `~/sim/abl/companion_r4/` on ROG (this directory has the copies `height_guard_r4_experiment.py`, `baro_range_monitor_r4_experiment.py` and the patches `r4_patch*.py`). It is not in the worktree and not committed.

1. Write the three changes into the `FlyDrones-mtf01` worktree and add unit tests: synthetic rangefinder, trigger when invalid for 0.3 s, invalid readings kept out of the filter (including the case of an invalid first frame).
2. FC parameters: `RNGFND2_TYPE 10`, `RNGFND2_ORIENT 25`, `RNGFND2_MAX 8`, `RNGFND2_MIN 0.01`, `RNGFND2_GNDCLR 0.03`.
3. The `RNGFND1_MIN 50` written at the trigger must be restored after disarm. Otherwise the rangefinder is unavailable at the next power-up. The simulation resets the parameters every time, so it does not cover this.
4. Guard thread liveness supervision: a crash should trigger a landing or at least raise a warning.
5. Bench test: cover the MTF-01 rangefinder window, confirm that the FC switches to the second rangefinder and that the arm check passes.

## 5 Limitations

- The simulated barometer is cleaner than the real one. The quality of the synthetic rangefinder depends on the baro, and indoors the real drone sees pressure disturbances from rotor wash and from doors opening and closing.
- The SITL optical flow and rangefinder models do not have the real failure modes of the MTF-01 (strong light, reflective floor).
- With 10 runs per cell the confidence intervals of the proportions are wide. The 95% upper bound for 0/300 false triggers is about 1%.

## 6 Files

| File | Content |
|-|-|
| `gen_r4.py`, `gen_r4b.py` | Job generation for round 4 and the addendum |
| `diag.py` | Truth vs EKF comparison |
| `lat4.py`, `lat_timing_r4.json` | Lateral offset after a trigger |
| `gen_r3.py` | Job generation for round 3 |
| `gz/` | Gazebo matrix and launch scripts |
| ROG `~/sim/abl/runs/` | All raw data; `runs_crashed/` holds the 14 runs where the guard crashed |

## 7 Experiment 1: false-trigger check of "trigger when invalid for 0.3 s" (round 3)

Arm X_OOR = current design + trigger when the rangefinder is invalid for 0.3 s (no synthetic rangefinder). The full tables are in `r3_tables.md`. 9164 SITL flights in total. The real-time factor was never below 0.9, and the guard never lost its link.

**False triggers.** 10 conditions without a rangefinder fault, 20 runs each, 200 runs: 0 triggers (95% upper bound 1.9%). The mission with a manual LOITER take-off followed by a switch to auto (10 runs each with no fault and with a baro step) also had 0. The current design FULL is likewise 0/200.

**Effect on rangefinder faults (20 runs each)**

| Fault | FULL | X_OOR |
|-|-|-|
| Out of range for 3 s | 20 unsafe (trigger at 12.5 s after arming, the FC EKF failsafe acts first) | 7 unsafe, 4 degraded, 9 abort (trigger at 9.3 s) |
| Out of range, no recovery (10 runs) | 10 unsafe, **the guard never triggers** | 4 unsafe, 1 degraded, 5 abort |
| Reads 1.5 m low for 1 s during the climb | 11 degraded (overshoot to 3.8 m), 9 abort | 20 abort, max 2.04 m |
| The other 11 faults | 39 unsafe in total | 38 unsafe in total, no difference |

Conclusion: this rule cuts the out-of-range detection delay from 3.5 s to 0.3 s at no false-trigger cost. Used alone, though, the drone still drifts sideways after the trigger (mechanism 2 of Section 1), and 30 to 40 percent of the out-of-range runs are still unsafe. It must be used together with the synthetic rangefinder (Section 2, X_SYN_OOR is safe in 20/20 out-of-range runs).

Note: X_OOR shows 20/20 triggers in the slow drift condition, but the trigger time is about 50 s after arming. It is caused by the rangefinder becoming invalid during the landing at the end of the mission, not by detecting the slow drift.

## 8 Experiment 3: fault magnitude sweep (FULL vs NOGUARD, 10 runs each)

**Rangefinder reads low (constant offset, starting 6 s after entering auto mode)**

| Offset (m) | NOGUARD | FULL |
|-|-|-|
| 0.2 / 0.4 / 0.6 | Mission completed, actual height 2.4 / 2.6 / 2.8 m | No trigger, same as left |
| 0.8 | Mission completed, height 2.9–3.0 m | 10/10 trigger, max 2.09 m |
| 1.0 | 9 degraded, 1 unsafe | 10 abort |
| 1.3 | 3 degraded, 7 unsafe | 10 abort |
| 1.6 | 1 degraded, 9 unsafe | 8 abort, 2 degraded |

The detection limit falls between 0.6 and 0.8 m, consistent with the 0.7 m threshold. The guard ignores offsets below the limit. The drone settles 0.2–0.8 m too high and does not leave the cage.

**Rangefinder reads high**: at 0.3 and 0.6 m there is no trigger and no consequence; at 1.0 m it triggers 10/10.

**Ramp (drifting at a fixed rate until 1.9 m low)**

| Rate (m/s) | NOGUARD | FULL |
|-|-|-|
| 0.05 | 10 unsafe | **10 unsafe, never triggers**, height 3.84 m |
| 0.10 | 10 unsafe | 10/10 trigger (20 s after arming), 10 degraded, height 3.3 m |
| 0.20 | 10 unsafe | 10/10 trigger (13.5 s), 10 degraded, height 3.2 m |
| 0.40 | 10 unsafe | 10/10 trigger (11.3 s), 8 abort, 2 degraded |

**This is the guard's blind spot**: bias tracking (time constant 10 s) is meant to absorb slow baro drift, and it also absorbs a 0.05 m/s slow drift of the rangefinder. The slower the drift, the harder it is to detect. A possible remedy is a cap on the total bias (trigger when the bias differs from its value at arming by more than some amount). Not tested yet.

**Short collapse (reading drops to about 0.1 m)**: 0.5 s, 1 s, 2 s and 3 s all trigger and abort 10/10. Without the guard the drone rides out a 0.5–2 s collapse on its own (30/30 missions completed), and at 3 s 1/10 is unsafe. So for a 0.5 s collapse the guard "would rather abort".

## 9 Experiment 2: threshold × hold time (8 runs per cell; 20 for G_E05, FULL, G_E10)

False triggers are counted over 6 conditions without a rangefinder fault. Detection is counted over 6 rangefinder faults.

| Threshold e (m) | Hold t (s) | False triggers | 1 s short fault detected | Max height when stuck at take-off (m) | Slow drift detected | Unsafe + degraded in fault conditions |
|-|-|-|-|-|-|-|
| 0.3 | 0.2 | 22/48 | 8/8 | 1.82 | 8/8 | 3/48 |
| 0.3 | 0.5 | 16/48 | 8/8 | 2.55 | 8/8 | 7/48 |
| 0.3 | 1.0 | 16/48 | 0/8 | 3.54 | 8/8 | 21/48 |
| 0.5 | 0.2 | 4/48 | 8/8 | 2.17 | 8/8 | 10/48 |
| 0.5 | 0.5 | 5/120 | 18/20 | 3.25 | 20/20 | 33/120 |
| 0.5 | 1.0 | 0/48 | 0/8 | 3.88 | 8/8 | 22/48 |
| 0.7 | 0.2 | 0/48 | 8/8 | 2.31 | 4/8 | 14/48 |
| **0.7** | **0.5 (in use)** | 0/120 | 9/20 | 3.97 | 5/20 | 58/120 |
| 0.7 | 1.0 | 0/48 | 0/8 | 4.62 | 3/8 | 31/48 |
| 1.0 | 0.2 | 0/48 | 8/8 | 2.80 | 0/8 | 19/48 |
| 1.0 | 0.5 | 0/120 | 4/20 | 4.55 | 0/20 | 51/120 |
| 1.0 | 1.0 | 0/48 | 0/8 | 3.19 | 0/8 | 27/48 |

How to read it:

- **The threshold decides false triggers**: at 0.3 m more than a third of normal flights are landed by mistake, at 0.5 m about 4–8%, and at 0.7 m and above 0. The current 0.7 m is the smallest value with no false triggers. Keep it.
- **The hold time decides how fast the guard acts**: at the same 0.7 m, cutting the hold time from 0.5 s to 0.2 s raises 1 s short fault detection from 9/20 to 8/8, lowers the max height when stuck at take-off from 3.97 m to 2.31 m, and lowers the unsafe + degraded share from 48% to 29%. False triggers are still 0/48.
- **We recommend changing the hold time to 0.2 s**. Reservations: the 95% upper bound for 0/48 is about 7%, and the sample is smaller than the 0/120 at 0.5 s. Also, the simulated rangefinder noise is cleaner than on the real drone, so bench data are needed to tell whether spikes trigger a 0.2 s hold on the real drone. The filter fix of Section 3 (invalid readings kept out of the filter) is a precondition for shortening the hold time.
- Slow drift is detected only by lowering the threshold, at the cost of false triggers. So slow drift should be handled with the bias cap mentioned in Section 8, not with the threshold.

## 10 Experiment 5: all arms topped up to 20 runs (23 conditions × 20 runs = 460 runs per arm)

| Arm | Meaning | OK | Abort | Degraded | Unsafe | Landed, not disarmed | Unsafe share (95% interval) | False triggers |
|-|-|-|-|-|-|-|-|-|
| NOGUARD | No guard | 222 | 17 | 70 | 151 | 0 | 32.8% (28.7–37.2) | – |
| BARE | No guard, no parameter hardening | 219 | 0 | 60 | 181 | 0 | 39.3% (35.0–43.9) | – |
| BAROPRI | Baro as primary height | 316 | 0 | 43 | 101 | 0 | 22.0% (18.4–26.0) | – |
| FULL | Current design | 200 | 133 | 62 | 59 | 6 | 12.8% (10.1–16.2) | 0/200 |
| FULL_NOALTF | FULL without the height filter parameters | 199 | 136 | 61 | 59 | 5 | 12.8% (10.1–16.2) | 0/200 |
| SURF1 | FULL + surface tracking | 198 | 131 | 67 | 61 | 3 | 13.3% (10.5–16.7) | 0/200 |
| STOCKGATE | FULL, default innovation gates | 209 | 112 | 87 | 51 | 1 | 11.1% (8.5–14.3) | 0/200 |
| G_E05 | Threshold 0.5 m | 194 | 164 | 47 | 53 | 2 | 11.5% (8.9–14.8) | 5/200 |
| G_E10 | Threshold 1.0 m | 198 | 138 | 69 | 53 | 2 | 11.5% (8.9–14.8) | 0/200 |
| X_OOR | FULL + trigger when invalid for 0.3 s | 196 | 146 | 68 | 45 | 5 | 9.8% (7.4–12.8) | 0/200 |
| G_LANDONLY | Land only, no height source switch | 199 | 171 | 49 | 40 | 1 | 8.7% (6.5–11.6) | 0/200 |
| G_RATE | FULL + rate-of-change criterion | 185 | 194 | 40 | 40 | 1 | 8.7% (6.5–11.6) | 14/200 |

For comparison, synthetic rangefinder + invalid trigger (X_SYN_OOR, 25 conditions × 10 runs) had 1/250 = 0.4% unsafe (95% upper bound 2.2%).

How to read it:

- The guard lowers the unsafe share from about 33% to about 13%. With 20 samples the intervals do not overlap, so this conclusion is solid.
- The intervals of the guard variants (gates, surface tracking, height filter, thresholds 0.5/1.0) overlap each other. **There is no statistically distinguishable difference.** The differences seen with 8 samples in the first round do not hold.
- Land only without switching the height source (G_LANDONLY, 8.7%) is no worse than switch first, then land (FULL, 12.8%); the intervals overlap. The remaining unsafe runs of both come from lateral drift after the trigger. With the synthetic rangefinder added, the picture reverses: the control arm without the height source switch is worse (Section 2.4, item 4). So the conclusion is: keep switch first, then land, provided the synthetic rangefinder is used.
- The rate-of-change criterion (G_RATE) has 14/200 false triggers. We still do not adopt it.

## 11 Currently recommended configuration

| Item | Current | Recommendation | Basis |
|-|-|-|-|
| Threshold | 0.7 m | No change | Section 9: false triggers start at 0.5 m |
| Hold time | 0.5 s | 0.2 s (pending bench confirmation) | Section 9 |
| Trigger when rangefinder invalid for 0.3 s | None | Add | Section 7, 0/200 false triggers |
| Keep invalid readings out of the filter | None (defect) | Add | Section 3 |
| Synthetic rangefinder after a trigger | None | Add | Section 2, lateral drift 0.59 → 0.18 m (median) |
| Trigger action | Switch to baro height first, then land | No change | Sections 2.4 and 10 |
| Bias rate-of-change limit (against slow drift) | None | Add, 0.3 m / 10 s (baro drift rate to be checked on the bench); do not use a total cap | Section 15 |
| Guard liveness supervision | None | Add | Section 3 |

## 12 Experiment 8a: companion hang (Gazebo, 30 runs)

**Setup.** Full Gazebo chain (camera, ToF, fruit fly brain navigation, companion altitude hold), cruise 0.5 m/s, height about 0.9 m. At 30, 60 or 90 s the companion stops sending all messages (`--mute-at`, equivalent to the Orange Pi freezing). FC parameters `FS_GCS_ENABLE 5` (land), `FS_GCS_TIMEOUT 2`. Worlds: 20 m netted cage with 5 seeds × 3 times, plus 5 low-box worlds × 3 times. The code is `~/sim/wt/rtl` (a0677b4); the `flydrones` package comes from that worktree's own `src`.

**Results (30/30 valid)**

| Metric | Min | Median | Max |
|-|-|-|-|
| Hang to FC switching to land (s) | 1.10 | 1.70 | 2.30 |
| Switch to land until disarm (s) | 7.7 | 8.1 | 9.5 |
| Horizontal drift during landing (m, EKF) | – | 0.08 | 0.60 |
| Max descent speed during landing (m/s) | – | – | 0.79 |

- 30/30 switched to land and disarmed, with no switch out of land mode during the landing.
- 0 collisions.
- The response time spreads over 1.1–2.3 s because the companion heartbeat is 1 Hz and the hang falls at a different phase relative to the last heartbeat. The upper bound is about the 2 s timeout plus one FC check period.
- At 0.5 m/s cruise, the drone keeps flying on the last velocity command during these 1.1–2.3 s and advances up to about 1.2 m. This distance is an inherent risk of the hang scenario. There is no protection near obstacles.

**Limitations.** The companion log ends about 2.5 s after the hang. The landing data come from the EKF estimate in the FC log, not from Gazebo truth. In the log, every landing has a "GCS Failsafe Cleared" entry 1 s after it starts. The mode did not change because of it. The source has not been found (probably a heartbeat sent by the simulation script during shutdown). The three items ground station link loss, emergency stop and companion process killed are cancelled (see the status table).

## 13 Experiment 6: front ToF vs front and rear ToF (Gazebo, 42 pairs)

**Setup.** 14 worlds with markers (10 m netted cage, 20 m netted cage, 12 low-box worlds) × 3 seeds. Each combination is flown once with front ToF + map memory (`s7_w1map`, the current configuration of the drone) and once with front and rear ToF (`s7_w2map`), paired by world and seed. Task: cruise at 0.5 m/s, from 6 s on search for the marker and approach it, then hover for 60 s once in position. All 84 runs are valid, 0 failed.

| Metric | Front ToF | Front and rear ToF |
|-|-|-|
| Marker reached | 42/42 | 42/42 |
| Collisions | 0 | 0 |
| Near misses (count) | 0 | 1 |
| Median minimum clearance (m) | 0.82 | 0.81 |
| Smallest minimum clearance (m) | 0.20 | 0.035 |
| Flights with minimum clearance < 0.3 m | 6 | 9 |
| Median time to reach (s) | 25.5 | 25.4 |
| Median path length (m) | 4.15 | 4.10 |
| Safety shield speed-limit ticks (mean) | 11.9 | 2.0 |

- Both configurations reached 42/42 with 0 collisions, with no difference in time to reach or path length (paired Wilcoxon p = 0.33, 0.25).
- The minimum clearance with front and rear ToF is actually slightly smaller: the median paired difference is −0.02 m, and only 9 of 42 pairs are larger with front and rear ToF (p = 0.0004). The front ToF configuration limits speed more often thanks to its map memory (safety shield speed-limit ticks 11.9 vs 2.0), so it stays a bit farther from obstacles.
- The only near miss happened with front and rear ToF (`lowbox_s3_k2`, clearance 0.035 m, no collision). In the same world with the same seed, front ToF had 0.70 m.

**Conclusion.** In this task (approach a marker flying forward, then hover, path about 4 m), the rear ToF brought no measurable benefit, and front ToF + map memory was no worse. This supports the current arrangement: "the rear ToF board is broken, fly the front-only configuration for now".

**Limitations.** The task is mostly forward flight. Scenarios where the rear ToF matters (backing up, turning in place until an obstacle is behind, long patrols) are not covered, so the conclusion does not extend to them. The lowest real-time ratio was 0.80, which does not affect results in simulation-clock mode.

## 14 Experiment 7: landmark (ArUco) position correction on/off (Gazebo, 28 pairs)

**Setup.** The same 14 worlds × 2 seeds, front and rear ToF configuration. After reaching the marker the drone hovers for 240 s, flown once with landmark correction off and once with it on, paired by world and seed. All 56 runs are valid, 0 collisions. With correction on, each flight has about 2000 corrections; 93 were rejected in total. Statistics start 5 s after arrival.

**Position estimate error (horizontal distance between estimate and Gazebo truth, median, m)**

| Time since arrival | Off: raw EKF | On: raw EKF | On: corrected | Pairs where corrected beats "off" | p |
|-|-|-|-|-|-|
| 30 s | 0.076 | 0.066 | 0.115 | 9/28 | 0.004 |
| 60 s | 0.073 | 0.064 | 0.102 | 9/28 | 0.011 |
| 120 s | 0.103 | 0.096 | 0.114 | 14/28 | 0.51 |
| 180 s | 0.099 | 0.132 | 0.108 | 12/28 | 0.87 |
| 230 s | 0.130 | 0.195 | 0.109 | 17/28 | 0.09 |

Corrected estimate = EKF position − landmark offset (`lm_dn`, `lm_de`).

**True position drift (horizontal distance of truth from the hover start point, median, m)**

| Time since arrival | Off | On | p |
|-|-|-|-|
| 30 s | 0.035 | 0.036 | 0.71 |
| 60 s | 0.056 | 0.066 | 0.37 |
| 120 s | 0.105 | 0.105 | 0.51 |
| 180 s | 0.126 | 0.147 | 0.26 |
| 230 s | 0.139 | 0.173 | 0.09 |

How to read it:

- The error of the corrected estimate does not grow with time. It stays at 0.10–0.12 m (90th percentile 0.17 m and max 0.19 m at 230 s). This level is set by the marker ranging bias (median ranging error about 0.07 m).
- Without correction the EKF error grows slowly, from 0.076 m to 0.130 m in 4 minutes (90th percentile 0.26 m, max 0.30 m).
- The two curves cross at about 150 s. In the first 60 s the corrected estimate is actually worse (p ≤ 0.011). At 230 s the corrected one is slightly better but not significantly (p = 0.09).
- The true position drift shows no significant difference between the two. With correction on it is numerically slightly larger.
- One anomaly: the correction-on run of `lowbox_s7_k0` lost the marker at 237 s because of consecutive avoidance maneuvers. It found the marker again 9 s later and got back into position. Max drift 0.76 m.

**Conclusion.** In simulation the optical flow + EKF drift is very small (about 0.05 m in 4 minutes), smaller than the error of the marker correction itself (about 0.11 m), so no benefit of landmark correction shows within 4 minutes. The value of the correction is that it caps the error: it appears only with longer flights or with larger drift on the real drone. This result proves neither that it is useful on the real drone nor that it is useless.

**Unexplained.** With correction on, the raw EKF error at 230 s is larger than with correction off (0.195 vs 0.130 m, p = 0.01). The cause has not been investigated.

**Follow-up.** Showing the effect of landmark correction in a demo needs conditions with drift clearly above 0.11 m: real flight (next week), or a rerun in simulation with a larger optical flow error. The code is `~/sim/wt/rtl` (a0677b4), older than d80f071 on the main branch.

## 15 Round 5: bias limits against slow drift (632 runs)

**Problem.** Section 8 found that the guard does not trigger when the rangefinder drifts slowly at 0.05 m/s (10/10 flew to 3.84 m), because bias tracking (time constant 10 s) absorbs the slow drift.

**Method.** On top of the recommended configuration (X_SYN_FIX: synthetic rangefinder + trigger when invalid for 0.3 s + filter fix) we add two kinds of bias limit and sweep a few values of each:

- Total cap `b_cap`: trigger when the bias differs from its first value after take-off by more than 0.6 / 0.9 / 1.2 / 1.5 m (BC06, BC09, BC12, BC15).
- Rate-of-change limit `b_rate`: trigger when the bias changes by more than 0.3 / 0.4 m within 10 s (BR03, BR04).

8 runs per cell (8–10 for the baseline X_SYN_FIX). The real-time ratio was ≥ 0.94 everywhere, the guard thread crashed 0 times, and there were 0 unsafe runs.

**Detection (guard trigger time, seconds after take-off, median; in parentheses the true max height median/max, m; mission height 2.0 m)**

| Rangefinder fault | Baseline | BC06 | BC09 | BC12 | BR03 | BR04 |
|-|-|-|-|-|-|-|
| Slow drift 0.02 m/s | Not detected (2.80/2.82) | 47 s (2.80/2.81) | Not detected | Not detected | Not detected (2.79/2.80) | Not detected |
| Slow drift 0.05 m/s | Not detected (3.83/3.86) | 30 s (3.10/3.28) | 36 s (3.37/3.60) | 42 s, 6/8 (3.74/3.83) | **23 s (2.76/3.02)** | 30 s (3.16/3.21) |
| Intermittent low reading r_i | 21 s (3.23/3.31) | 21 s (3.22/3.31) | 28 s (3.23/3.31) | Not detected | **19 s (3.00/3.03)** | 20 s (3.14/3.16) |
| Slow drift 0.20 m/s | 14 s (3.15/3.23) | 14 s | 14 s | 14 s | 14 s (3.17/3.25) | 14 s |
| Permanently low r_gN | 10 s (2.06/2.18) | 10 s | 10 s | 10 s | 10 s (2.05/2.14) | 10 s |

"Not detected" means the guard did not trigger before the mission ended. These flights report a rangefinder anomaly only during the final landing at about 51 s, which does not count as detection. BC15 is the same as the baseline and is omitted from the table.

**False triggers (no fault, 3 m/s wind, baro drift ±1.2 m/min, baro step ±2 hPa, baro noise, 56 runs in total)**

| Arm | False triggers |
|-|-|
| Baseline X_SYN_FIX | 0/62 |
| BC06 | 16/56 (all from the ±1.2 m/min baro drift, triggering at about 42 s) |
| BC09, BC12, BC15 | 0/56 |
| BR03 | 0/56 |
| BR04 | 0/56 |

**Class summary**

| Arm | Runs | OK | Abort | Degraded | Unsafe |
|-|-|-|-|-|-|
| Baseline | 106 | 70 | 10 | 26 | 0 |
| BC06 | 96 | 46 | 26 | 23 (plus 1 landed, not disarmed) | 0 |
| BC09 | 96 | 64 | 8 | 24 | 0 |
| BR03 | 96 | 64 | 19 | 13 | 0 |
| BR04 | 96 | 64 | 9 | 23 | 0 |

How to read it:

- The rate-of-change limit of 0.3 m / 10 s (BR03) is best: the 0.05 m/s slow drift is detected at 23 s and the max height drops from 3.83 m to 2.76 m (1 of 8 runs reached 3.02 m, just over the 3.0 m degraded line); the intermittent low reading drops from 3.23 m to 3.00 m; degraded runs fall from 26 to 13; 0/56 false triggers.
- A total cap is not suitable. 0.6 m gives 16/16 false triggers under 1.2 m/min baro drift. 0.9 m and above had no false triggers in this experiment, but only because the flights last only about 50 s. A 1.2 m/min baro drift accumulates 0.9 m in 45 s of flight, so a longer flight would false-trigger. The false triggers of a total cap depend on flight duration; those of a rate-of-change limit do not.
- No scheme detects the 0.02 m/s slow drift in time. This rate equals the 1.2 m/min baro drift (= 0.02 m/s). With only the rangefinder and the barometer there is no way to tell which one is drifting. In this case the height rose to 2.80 m within 45 s and did not exceed 3.0 m.
- Fast faults (0.20 m/s, permanently low) are detected by the existing deviation threshold. The bias limits do not change the result.

**Recommendation.** Add the rate-of-change limit `b_rate = 0.3 m / 10 s`. Margin: the largest baro drift in the experiment, 1.2 m/min, is 0.2 m in 10 s, a factor of 1.5 below 0.3 m. The real barometer may drift faster during warm-up after power-on, so check the actual baro drift rate with bench logs before flying it (next week).

**Limitations.** 8 runs per cell; flights of about 50 s, so false triggers on longer flights were not measured; slow drift was tested only in the "reads low" direction; the landing after detection still uses the synthetic rangefinder, and all 13 degraded runs had already climbed too high before the trigger. The experimental code is only in `~/sim/abl/companion_r4` on ROG (patch `r5_patch.py`) and is not in the repository.

## 16 Files for Sections 13–15

- `gz/e67_an.py`: statistics for experiments 6 and 7; raw data in ROG `~/sim/runs/e6__*`, `e7__*`.
- `gen_r5.py`, `r5_patch.py`, `r5_an.py`, `r5_tables.md`: job generation, guard patch, statistics script and tables for round 5.
- `all_runs.csv`: per-run records of all SITL flights (including round 5, 9796 runs in total).

## 17 Port into the code repository and regression (round 6, 440 runs)

**Port.** The changes of Section 11 are written into the worktree `~/code/FlyDrones-mtf01` (branch `feat/mtf01-height`, based on d80f071, not committed):

| Change | Location | Default |
|-|-|-|
| Invalid readings kept out of the filter | `baro_range_monitor.py`, parameter `skip_invalid` | On |
| Bias rate-of-change limit (criterion C) | `baro_range_monitor.py`, parameters `b_rate`, `b_window` | 0.3 m / 10 s |
| Trigger when rangefinder invalid for 0.3 s | `height_guard.py`, `oor_s`, `oor_h_m` | 0.3 s |
| Hold time | `height_guard.py`, `companion.yaml`, `t_s` | 0.2 s (was 0.5) |
| Synthetic rangefinder after a trigger | `height_guard.py`, `synth` | Off (first configure `RNGFND2_TYPE 10`, `RNGFND2_ORIENT 25` etc. on the FC) |
| Restore `RNGFND1_MIN` after disarm | `height_guard.py`, `_rng1_min()`, `rng1_min` | Follows `synth` |
| Guard liveness supervision | `height_guard.py` `tick()` no longer raises and reports the error; `stalled()` is checked by the heartbeat thread (`real_drone.py`) | On |

All 28 offline tests in `scripts/height_guard_test.py` pass (11 existing, 17 new).

**Regression.** The two files from the worktree were copied unchanged to `~/sim/abl/companion_p` on ROG and run in closed-loop SITL over 22 conditions × 10 runs. PORT = the ported defaults + synthetic rangefinder; PORT_T05 = the same but with a 0.5 s hold time. The real-time ratio was ≥ 0.94 everywhere.

| Arm | Runs | OK | Abort | Degraded | Unsafe | False triggers (9 conditions without a rangefinder fault) | Guard exceptions |
|-|-|-|-|-|-|-|-|
| PORT (0.2 s) | 220 | 108 | 96 | 16 | 0 | 0/90 | 0 |
| PORT_T05 (0.5 s) | 220 | 107 | 95 | 18 | 0 | 0/90 | 0 |

Comparison with the experimental code (true max height, median/max, m):

| Condition | Experimental code (X_SYN_FIX or BR03) | PORT |
|-|-|-|
| Four 0.2 s spikes | No trigger 10/10 | No trigger 10/10 |
| Out of range for 1 s, permanently | Trigger 20/20 | Trigger 20/20 |
| Intermittent collapse r_k | 2.39 / 3.95, 3 degraded | 2.20 / 2.55, 1 degraded |
| Intermittent low reading r_i | 3.00 / 3.03, 4/8 degraded | 2.98 / 3.10, 4/10 degraded |
| Slow drift 0.05 m/s | 2.76 / 3.02 | 2.79 / 2.88 |
| Slow drift 0.20 m/s | 3.17 / 3.25, 8/8 degraded | 3.16 / 3.23, 10/10 degraded |

How to read it:

- The ported code behaves the same as the experimental code, with 0 unsafe and 0/180 false triggers.
- With the synthetic rangefinder configuration there is no distinguishable difference between hold times of 0.2 s and 0.5 s (16 vs 18 degraded). The max height of r_k is 2.55 vs 2.74 m, in the same direction as Section 9.
- In the condition with exactly 0.3 s out of range (equal to the threshold), PORT triggered 2/10, PORT_T05 3/10, and the experimental code 0/10. This is sampling jitter at the threshold boundary. After the trigger the drone lands normally, with no degraded runs. To make sure a 0.3 s interruption never triggers, set `oor_s` to 0.4.
- Slow drift at 0.20 m/s is still degraded 10/10 (3.2 m): the deviation threshold detects it only at 14 s, and the bias rate-of-change limit is not in time either. This is the remaining weak point.
- `RNGFND1_MIN` restore: in 190 of 225 triggers the log confirms the restore. In the other 35 the simulation script exited at the moment of disarm and the guard had no time to run. On the real drone, if the companion restarts before restoring, it finds the leftover value at the next start and restores it, but `rng1_min` (the original FC value) must be filled in in `companion.yaml`.

**To do before putting it on the drone**

1. FC parameters (written by you): `RNGFND2_TYPE 10`, `RNGFND2_ORIENT 25`, `RNGFND2_MIN`/`MAX`/`GNDCLR` same as `RNGFND1`; confirm `EK3_SRC3_POSZ 1` and `EK3_SRC3_VELXY 5`. After writing them, change `synth` to true and set `rng1_min` to the FC's `RNGFND1_MIN`.
2. Check with bench logs: the actual baro drift rate (margin against `b_rate_m` 0.3 m / 10 s), the actual range of the residual e (against `e_m` 0.7 m), and whether there are false triggers with a 0.2 s hold time.
3. `enabled` is still false. Turn it on after the checks.

## 18 Experiment 7 rerun: more optical flow noise

With the simulation default `SIM_FLOW_RND 0.05` the drift is too small (Section 14). Trial runs (20 m netted cage, landmark correction off, 1 run each):

| `SIM_FLOW_RND` | EKF error, 30 s → 230 s after arrival (m) | Hover |
|-|-|-|
| 0.05 | 0.08 → 0.13 (median of 28 runs) | Normal |
| 0.15 | 0.07 → 0.18 | Normal |
| 0.25 | 0.18 → 0.56 | Normal, marker lost midway and found again |
| 0.5 | 0.45 → 1.6 | Marker lost, searching the whole time |
| 1.5 | – | 2 collisions |

We chose 0.25 and reran all 28 pairs (tag `e7b__*`). The ROG GPU was taken by another training job and the second Gazebo instance crashed for lack of GPU memory, so only one instance could run at a time. It took 7 hours (15:47–22:47).

### 18.1 Results

All 56 runs finished, 28 pairs, with no protective landing by the FC, and each run held for at least 235 s after arrival. Time is counted from 5 s after arrival. The "estimate in use" is the EKF position with correction off, and the EKF position minus the landmark offset (`lm_dn`, `lm_de`) with correction on. The test is the paired Wilcoxon.

Horizontal error between the estimate in use and truth (m):

| Time | Off: median / p90 / max | On: median / p90 / max | Pairs where "on" is smaller | p |
|-|-|-|-|-|
| 30 s | 0.128 / 0.250 / 0.420 | 0.127 / 0.242 / 0.247 | 14/28 | 0.21 |
| 60 s | 0.151 / 0.387 / 0.446 | 0.143 / 0.237 / 0.248 | 18/28 | 0.008 |
| 120 s | 0.437 / 0.621 / 0.693 | 0.116 / 0.196 / 0.257 | 25/28 | 3.2e-7 |
| 180 s | 0.367 / 0.576 / 0.595 | 0.125 / 0.227 / 0.251 | 25/28 | 3.2e-7 |
| 230 s | 0.401 / 0.605 / 0.740 | 0.122 / 0.221 / 0.238 | 26/28 | 1.4e-7 |

True position drift from the hold point (m):

| Time | Off: median / p90 / max | On: median / p90 / max | p |
|-|-|-|-|
| 30 s | 0.173 / 0.287 / 0.349 | 0.197 / 0.496 / 1.250 | 0.16 |
| 120 s | 0.377 / 0.595 / 0.699 | 0.395 / 0.640 / 0.986 | 0.58 |
| 230 s | 0.352 / 0.673 / 0.952 | 0.384 / 0.755 / 0.878 | 0.76 |

Other:

| Item | Off | On |
|-|-|-|
| Number of collisions | 1 | 0 |
| Runs that left the "in position" state during the hold | 26/28 | 1/28 |
| Share of time outside the "in position" state, median / max | 1.3% / 8.8% | 0% / 19.1% |
| Number of landmark corrections, median | – | 2054 |
| Rejected corrections, total | – | 880 |

### 18.2 Conclusion

1. With the optical flow noise raised 5x, the effect of landmark correction is significant. With correction off the estimate error rises to about 0.4 m after 1 minute; with correction on it stays at about 0.12 m and does not grow. From 120 s on, 25 to 26 of 28 pairs are smaller with correction on (p < 1e-6). The crossover point moves earlier, from about 150 s in Section 14 to about 60 s.
2. The corrected error (0.12 m) is the same as the value at default noise in Section 14 (0.11 m) and does not depend on the optical flow noise. It is the accuracy of the landmark measurement itself.
3. The true position drift shows no difference between the two arms (0.35 vs 0.38 m at 230 s, p = 0.76). Hover holding relies on direct tracking of the marker, not on the corrected position estimate, so the correction improves only "knowing where it is", not "how steadily it holds".
4. With correction off, 26/28 runs briefly left the "in position" state during the hold; with correction on only 1/28 did. This is a real benefit of the correction to the tracking state machine. That 1 correction-on run (`lowbox_s9_k1`) spent 19% of the time outside, the longest of both arms. The cause has not been investigated.
5. The raw EKF error with correction on is still not smaller than with correction off (0.41 vs 0.40 m at 230 s; at 60 s it is even larger with correction on, p = 0.017). The same phenomenon as in Section 14 is still present here, and the cause is still not found. The correction is not fed back into the EKF, which matches the design.

Wording usable in the report: with poor optical flow quality (5x noise), landmark correction lowers the position estimate error of a 4-minute hover from 0.40 m to 0.12 m; with good optical flow quality there is no significant difference between the two (Section 14).

Files: `gz/e7b_an.py`, `e7b_tables.txt`; raw data in ROG `~/sim/runs/e7b__*`.
