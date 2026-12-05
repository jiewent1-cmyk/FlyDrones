> English translation of [report.md](report.md) (the Chinese version is the original). · [中文版](report.md)

# ECPS295 Safety Ablation Simulation Report for the New Hardware Architecture

Date: 2026-11-21
Scope: the new architecture with the MTF-01 (optical flow + rangefinder) used directly as the height source, plus the companion-side "barometer monitors rangefinder" protection (height guard, commit `b3a6691`). Everything is SITL simulation. There is no real-drone data.
Data directory: `` (same level as this file). The raw run directories are on the ROG at `~/sim/abl/runs/` (12 GB, not copied back).

---

## 1. Conclusions

1. **The vertical direction holds.** None of the 2698 flights with the monitor came close to the 6 m top net. The minimum top margin was 1.34 m and the highest true altitude was 4.66 m. Without the monitor, the highest was 7.14 m, with 21 top net hits.
2. **Almost all remaining danger is lateral.** Of all 874 "unsafe" runs, 805 had too little cage wall margin, 53 were hard landings, and 21 hit the top net (with overlap).
3. **The lateral drift happens after the monitor triggers.** The drift before the trigger is no more than 0.2 m. During the roughly 6 s descent after the trigger, the drone translates sideways at 0.8–1 m/s, median 0.8 m, maximum about 5 m. In the 6 m cage, the square route is only 2 m from the cage walls, so about a quarter of persistent rangefinder faults end up leaving the cage.
4. **The monitor has no false alarms.** No fault, strong wind, barometer drift/step/noise, and optical flow error: 220 full-protection flights in total, 0 triggers, all missions completed normally.
5. **Rangefinder over-range is a blind spot of the current configuration.** The monitor treats over-range readings as invalid and simply ignores them. The FC's own EKF protection switches to landing first, the drone translates 5–8 m, and every configuration left the cage 20/20 times. Adding one rule, "trigger when the range is invalid for 0.3 s", reduced this to 3–4/10.
6. **Of the three lateral mitigations tried in round two, only the one above works.** "Stop using optical flow after the trigger" and "descend faster" did not reduce the lateral drift. The latter also caused 1.4 m/s hard landings when the rangefinder reads high.
7. **Found a new problem: no disarm after landing.** In the case where the rangefinder fault lasts 5 s and then recovers, the full-protection configuration kept the motors armed after landing until timeout in 15/20 runs.
8. Slow drift (0.1 m/s) is still not caught: full protection triggered 5/20 times, true altitude reached 3.2–3.3 m, no top net hit but above the expected altitude.

In one sentence: this protection turns "flying into the top" into "abort and land", but the uncontrolled lateral drift during the landing itself is not solved yet, so on the first real flight someone must be ready to take over with the RC transmitter at all times.

---

## 2. Experiment Setup

### 2.1 Simulation Environment

- ArduCopter 4.7.0 SITL. The parameters are based on 150 measured values exported from the real drone, changed to the MTF-01 configuration (`mtf01_sitl_rng.parm`): `EK3_SRC1_POSZ 2` (rangefinder as height source), `RNGFND1_MAX 8`, `EK3_RNG_USE_HGT -1`.
- The monitor is the real companion code (`height_guard.py`, `b3a6691`). It connects to the FC's second port as an independent MAVLink client, runs at 20 Hz, and sends the source switch and LAND commands itself. The simulation runs at 1x speed because the monitor times by wall clock. The real-time factor of all runs was no lower than 0.94.
- The environment has the same disturbances everywhere: 1.5 m/s wind with turbulence, optical flow noise 0.15 rad/s, optical flow calibration off by 5%, rangefinder noise 5 cm. The initial heading and wind direction differ between repeats.
- Mission: AUTO take-off to 2 m, fly one lap of a 2 m square, land (SQ). In addition, 450 runs used a mission with a manual take-off in LOITER first and then the square (D3).
- Faults are injected in flight by changing simulation parameters at run time. Times in the fault table use mission start as zero, which is about 3.1 s later than arming. All other times in this document use arming as zero.

### 2.2 Definition of Safety Grades

Computed from simulator ground truth (not the EKF estimate). The cage is taken as a 6 m cube with the square route centered, that is, cage walls 2 m outside the route and the top net at 6 m.

| Grade | Condition |
|-|-|
| Unsafe | Margin to any net face < 0.3 m, or touchdown speed > 1.0 m/s |
| Degraded | Margin < 1.0 m, or true altitude > 3.0 m, or touchdown speed > 0.8 m/s |
| Landed, not disarmed | Not in the two grades above, touched down but motors still armed when the run ended |
| Aborted | Not in the above, mission not completed (landed early by the monitor or FC protection) |
| Normal | Mission completed with no limit exceeded |

"Landed, not disarmed" is a grade added during analysis. Runs already graded unsafe or degraded are not counted again, so Section 5.4 also gives the total regardless of grade.

### 2.3 Configurations (Ablation Arms)

Each arm removes or changes one layer from full protection.

| Arm | Meaning | Repeats |
|-|-|-|
| FULL | Full protection: tightened rangefinder gates (`EK3_RNG_M_NSE 0.1`, `EK3_HGT_I_GATE 200`), `SURFTRAK_MODE 0`, altitude geofence 2.5 m, monitor (deviation 0.7 m for 0.5 s; after the trigger, switch to source set 3, then LAND) | 20 |
| NOGUARD | Monitor removed | 20 |
| BARE | Original configuration: factory gates, `SURFTRAK_MODE 1`, no monitor | 20 |
| STOCKGATE | Monitor kept, gates back to factory values | 8 |
| SURF1 | Monitor kept, `SURFTRAK_MODE 1` | 8 |
| FULL_NOALTF | Full protection without the altitude geofence | 8 |
| BARE_NOALTF | Original configuration without the altitude geofence | 8 |
| G_LANDONLY | After the monitor triggers, LAND only, no height source switch | 8 |
| G_RATE | Monitor plus a rate-of-change criterion (0.6 m within 2 s) | 8 |
| G_E05 / G_E10 | Monitor threshold changed to 0.5 m / 1.0 m | 8 |
| BAROPRI | Barometer as primary height source, no monitor | 8 |

Round two (mitigations, 10 repeats each, 15 faults):

| Arm | Meaning |
|-|-|
| X_NOFLOW | After the trigger, switch to source set 2 (barometer height, no optical flow) |
| X_FAST | Faster landing: `LAND_ALT_LOW_M 1`, `LAND_SPD_HIGH_MS 1.5` |
| X_NOFLOW_FAST | Both of the above |
| X_OOR | Also trigger when the rangefinder reading is invalid for 0.3 s and barometric altitude > 0.5 m |
| X_OOR_NOFLOW | X_OOR + source set 2 |
| X_ALL | All three added |

The X_OOR logic is experimental code in the simulation copy (`height_guard_r2.diff`, 9 lines). It did not go into the working tree and has no unit tests.

### 2.4 Faults

| Code | Content |
|-|-|
| none, wind3 | No fault; 3 m/s wind |
| f_scale, f_noise | Optical flow calibration off by 20%; optical flow noise doubled |
| b_dr12p / b_dr12n | Barometer drift ±1.2 m/min |
| b_st1p, b_st2p / b_st2n | Barometer step of 0.5 hPa lasting 1 s (in cruise); lasting 2 s (during take-off, positive/negative) |
| b_noise | Barometer noise 0.5 |
| r_a | Reading 1.5 m low during climb, lasting 1 s |
| r_c | Reading 1.5 m low at 2 m, lasting 3 s |
| r_g5 / r_gN | Reading collapses to about 0.1 m at 2 m, lasting 5 s / never recovers |
| r_h | Low from the climb onward, never recovers (the failure actually measured in the field) |
| r_k | Reading stuck at about 0.2 m from lift-off |
| r_i | Slow drift 0.1 m/s, lasting 10 s |
| r_j2 | Reading 1.55 m high, never recovers |
| r_oor3 | Over-range for 3 s |
| x_h_drp / x_h_drn | r_h combined with positive/negative barometer drift |
| x_k_st2n | r_k combined with a negative barometer step during take-off |
| x_gN_noise | r_gN combined with barometer noise |
| d3_* | Fault of the same name, D3 mission |

### 2.5 Scale and Run Time

| Batch | Runs | Parallel | Time |
|-|-|-|-|
| Loop verification (val8) | 65 | 4 | about 0.4 h |
| Round one | 3186 | 12 | 6.1 h |
| Round two | 900 | 14 | 1.2 h |

About 7.7 hours in total, all on the ROG, CPU only. SITL does not use the GPU, so none of the budgeted 24 GPU hours was actually used. All 4086 runs produced results. No run failed to take off, lost contact with the monitor, or was left blind.

The Mac mini was originally planned to take 1149 runs, but this was dropped because the source transfer over the cross-border link was interrupted. That part ran on the ROG instead, so there is no cross-machine difference issue.

---

## 3. Loop Verification (65 Runs)

Purpose: confirm that the real monitor code works once connected into the FC loop. The earlier 220 verifications were offline replays.

| Fault | Triggered | Highest true altitude | Notes |
|-|-|-|-|
| No fault ×10 | 0/10 | 2.06 m | All missions completed |
| h, k, c, gN, j2 and 3 D3 combinations | 40/40 | 2.1–2.7 m | Landed and disarmed, fastest touchdown 0.72 m/s |
| a (short fault) | 4/5 | 3.70 m | In the one missed run, the geofence triggered the landing |
| i (slow drift) | 2/5 | 3.23 m | The bias filter absorbed the drift |
| g5 (collapses for 5 s, then recovers) | 5/5 | 2.08 m | 4/5 landed, not disarmed |

The source switch command `MAV_CMD_SET_EKF_SOURCE_SET` was accepted by the FC every time (ACK 0).

---

## 4. Round One Results

### 4.1 Overview by Arm (All Faults Combined)

| Arm | Runs | Normal | Aborted | Landed, not disarmed | Degraded | Unsafe | Highest true altitude (m) | Max touchdown (m/s) |
|-|-|-|-|-|-|-|-|-|
| FULL | 510 | 220 | 154 | 6 | 64 | 66 | 4.66 | 1.02 |
| NOGUARD | 510 | 242 | 18 | 0 | 74 | 176 | 7.14 | 1.49 |
| BARE | 510 | 239 | 0 | 0 | 60 | 211 | 5.03 | 1.38 |
| STOCKGATE | 184 | 84 | 49 | 0 | 34 | 17 | 3.88 | 0.97 |
| SURF1 | 184 | 79 | 55 | 1 | 26 | 23 | 4.48 | 1.03 |
| FULL_NOALTF | 184 | 80 | 53 | 2 | 26 | 23 | 3.86 | 0.91 |
| BARE_NOALTF | 184 | 88 | 0 | 0 | 24 | 72 | 5.03 | 0.68 |
| G_LANDONLY | 184 | 79 | 67 | 1 | 19 | 18 | 4.46 | 0.92 |
| G_RATE | 184 | 76 | 77 | 1 | 16 | 14 | 3.24 | 0.90 |
| G_E05 | 184 | 79 | 65 | 2 | 20 | 18 | 3.47 | 0.99 |
| G_E10 | 184 | 79 | 59 | 2 | 28 | 16 | 3.79 | 0.90 |
| BAROPRI | 184 | 123 | 0 | 0 | 21 | 40 | 4.72 | 0.79 |

The three main arms have 510 runs each and the others 184 each, so absolute counts cannot be compared directly between rows. The full per-cell tables are in `tables.md`, and the heat maps are `heat_unsafe.png` and `heat_unsafe_degraded.png`.

![Unsafe fraction](heat_unsafe.png)

### 4.2 No Fault and Non-Rangefinder Faults

Performance of the arms in the 10 cases that do not involve the rangefinder (including 2 D3 cases):

| Arm | Runs | Monitor triggers | Not "normal" |
|-|-|-|-|
| FULL | 220 | 0 | 0 |
| STOCKGATE / FULL_NOALTF | 80 / 80 | 0 / 0 | 0 / 0 |
| SURF1, G_LANDONLY, G_E10 | 80 each | 0 | 1 each (lateral margin < 1 m with doubled optical flow noise, unrelated to the monitor) |
| G_E05 | 80 | 1 | 1 (negative barometer step during take-off) |
| G_RATE | 80 | 4 | 4 (barometer step during take-off, 1 positive, 3 negative) |

Barometer drift of ±1.2 m/min had no effect on any arm. The monitor's bias tracking absorbed it.

### 4.3 Contribution of Each Layer

Compared on the same 8 repeats using 8 persistent rangefinder faults (r_g5, r_gN, r_h, r_k and 4 combined faults), 64 runs per arm:

| Arm | Unsafe | Degraded | Lateral drift median / 90th percentile / max (m) | Highest true altitude (m) |
|-|-|-|-|-|
| BARE | 56 | 8 | 4.27 / 5.95 / 6.97 | 5.03 |
| BARE_NOALTF | 56 | 8 | 4.05 / 6.25 / 6.69 | 5.03 |
| NOGUARD | 54 | 4 | 4.40 / 6.47 / 16.0 | 7.11 |
| BAROPRI | 40 | 18 | 2.74 / 19.8 / 45.0 | 4.72 |
| FULL | 13 | 9 | 0.64 / 2.12 / 3.71 | 3.97 |
| FULL_NOALTF | 14 | 15 | 0.90 / 2.58 / 4.19 | 3.60 |
| SURF1 | 14 | 17 | 0.82 / 2.11 / 5.60 | 4.48 |
| G_E05 | 10 | 19 | 0.61 / 2.35 / 4.96 | 3.47 |
| STOCKGATE | 9 | 21 | 0.52 / 1.98 / 3.18 | 3.88 |
| G_RATE | 6 | 8 | 0.56 / 1.48 / 3.59 | 3.01 |
| G_E10 | 5 | 17 | 0.50 / 1.61 / 3.20 | 2.81 |
| G_LANDONLY | 5 | 9 | 0.57 / 1.49 / 3.76 | 4.46 |

"Lateral drift" is the maximum distance by which the drone's true position goes beyond the 2 m square. More than 1.7 m is graded unsafe.

- **The monitor is the only layer that makes a decisive difference.** With it, unsafe runs drop from 54–56 to 5–14.
- **The tightened gates and `SURFTRAK_MODE 0` give no protection on their own.** NOGUARD and BARE have the same number of unsafe runs but different failure patterns: BARE flies steadily to about 4.9 m, while NOGUARD under r_k flies to 7.1 m and hits the top. With the monitor, the tightened gates reduce the overshoot before the trigger (highest true altitude 2.1 m under persistent faults, 2.6–2.9 m with factory gates).
- **The altitude geofence contributes nothing.** With or without it, the results are the same within noise. The geofence uses the same corrupted EKF height. When the rangefinder reads low, the EKF thinks the drone is still low.
- **Barometer as primary height source is worse.** Height is fine, but under rangefinder faults the optical flow horizontal estimate collapses, the drone flies as far as 45 m away, and the FC takes no protective action.
- The differences among the variants with the monitor (5 to 14 runs) are mostly within sampling error. Only the difference for G_LANDONLY is systematic, see 5.3.

### 4.4 Monitor Detection

| Fault | FULL triggers | Median trigger time after arming (s) | Result |
|-|-|-|-|
| r_h, r_k and combinations | 100/100 | 6.7–7.6 | The reading starts to deviate gradually from about 5.6 s; triggers once the deviation accumulates to the threshold |
| r_c, r_g5, r_gN, r_j2, x_gN_noise | 100/100 | 9.6 | The fault appears about 9.1 s after arming and triggers about 0.5 s later, consistent with the set duration |
| The three d3 faults | 30/30 | 68–71 | Also triggers after the manual take-off phase |
| r_a (1 s short fault) | 9/20 | 7.6 | In the 11 runs without a trigger, true altitude reached 3.6–3.8 m |
| r_i (slow drift) | 5/20 | 20.2 | True altitude 3.2–3.3 m |
| r_oor3 (over-range) | 20/20 | 12.5 | Triggers after the fault ends, too late, see 5.2 |

Threshold trade-off: 0.5 m catches all slow drifts (8/8, highest true altitude 3.1 m) at the cost of 1 false trigger in 80 runs. 1.0 m catches no slow drift at all (0/8) and only 3/8 short faults. 0.7 m is the compromise with no false alarms.

### 4.5 D3 (Manual Take-off) Mission

| Fault | FULL | NOGUARD | BARE |
|-|-|-|-|
| No fault, barometer step | 20/20 normal | 20/20 normal | 20/20 normal |
| r_gN, r_h, r_k | Unsafe 7/30, degraded 2, aborted 21 | Unsafe 25/30 | Unsafe 30/30 |

The conclusions match the SQ mission.

---

## 5. Root Cause Analysis

### 5.1 Lateral Drift Happens After the Trigger

For the 8 persistent faults, the simulation ground truth was read run by run, and each trajectory was split into two parts at the monitor trigger time (`lat_timing.py`, repeats 1–10):

| Arm | Max drift before trigger (m) | Drift after trigger median / 90th percentile / max (m) | Descent time (s) | Median lateral speed during descent (m/s) |
|-|-|-|-|-|
| FULL | 0.16 | 0.81 / 2.85 / 4.75 | 6.5 | 0.82 |
| G_LANDONLY | 0.15 | 0.59 / 1.34 / 3.73 | 5.8 | 0.84 |
| G_RATE | 0.16 | 0.43 / 1.10 / 2.46 | 5.4 | 0.66 |
| NOGUARD | 5.11 | 4.61 / 6.45 / 16.0 | 5.8 | 1.91 |

The monitor triggers early enough: the drone is still on the route at the trigger. After that, LAND mode is still doing horizontal position control using optical flow velocity. Optical flow converts angular rate to linear velocity by multiplying by height above ground, and that height comes from the rangefinder that has already failed. With a wrong velocity estimate, position control pushes the drone the wrong way, or fails to correct the drift caused by wind.

This problem was not introduced by the monitor. Without the monitor, the lateral drift is larger (median 4.6 m). The monitor only shortens it to a single 6 s descent.

### 5.2 Over-range

Under `r_oor3`, every round-one configuration was unsafe 20/20 or 8/8, with a median lateral drift of 5.3 m. The sequence is:

1. About 9.1 s after arming, the rangefinder goes over-range, and the EKF loses its height source and the optical flow scale.
2. 10.4 s after arming, the FC reports `EKF variance` and switches to LAND by itself.
3. The monitor treats over-range readings as invalid and leaves them out of its judgment. The reading recovers at about 12.1 s, and the monitor only triggers at 12.5 s, when it no longer matters.

The only unaffected arm is BAROPRI (8/8 normal), because its height does not depend on the rangefinder.

### 5.3 "Land Only, No Source Switch" Is Better Laterally but Worse in Height

After the trigger, G_LANDONLY does not switch the height source and goes straight to LAND. On the 6 persistent faults where "height has already stabilized" (repeats 1–10, 60 runs for FULL, 48 for G_LANDONLY): FULL had 16 unsafe runs and G_LANDONLY had 0, and the latter also had no landed-but-not-disarmed cases. This gap is beyond sampling error.

But it is worse on three other faults: slow drift 4/8 unsafe (FULL 2/20), `x_k_st2n` 2/8 unsafe with true altitude up to 4.5 m (FULL 1/20), and `r_a` produced one 6.6 m lateral drift. All three are cases where the EKF height is already corrupted, so without a source switch the wrong height stays in use.

Why switching to barometer height makes the lateral behavior worse has not been determined. One possibility is that after the source switch the EKF uses the rangefinder to estimate terrain height, so the optical flow scale is off by more than without the switch. This is only a guess and has not been verified.

### 5.4 Landed but Not Disarmed

Counting "touched down but still armed at the end" regardless of grade, there are 63 runs in total, concentrated in `r_g5`:

| Arm | r_g5 landed, not disarmed |
|-|-|
| FULL | 15/20 |
| FULL_NOALTF, G_E05, G_E10, SURF1 | 6/8, 3/8, 3/8, 3/8 |
| G_RATE | 1/8 |
| G_LANDONLY, STOCKGATE | 0/8, 0/8 |
| Round-two arms | 3/10 – 7/10 |

The sequence seen from reading one log: after the trigger and source switch, the drone descends, and the EKF horizontal position estimate drifts 4–6 m during descent and touchdown. After landing, LAND position control still asks for about 26° of tilt to chase the target point. The FC's landing detector is not satisfied because the attitude command is non-zero, so the motors stay armed (throttle output 0), while geofence breach and EKF reset are reported.

It only appears with the combination "fault recovered + source already switched". G_LANDONLY, which does not switch sources, does not show it. The optical flow readings on the ground in simulation may not be realistic, so whether this happens on the real drone is uncertain, but it cannot be ruled out.

---

## 6. Round Two: Mitigations

15 faults, 10 runs per cell. FULL repeats 1–10 from round one serve as the control (150 runs per arm).

| Arm | Normal | Aborted | Landed, not disarmed | Degraded | Unsafe |
|-|-|-|-|-|-|
| FULL (control) | 20 | 69 | 4 | 29 | 28 |
| X_NOFLOW | 20 | 68 | 2 | 25 | 35 |
| X_FAST | 20 | 61 | 3 | 27 | 39 |
| X_NOFLOW_FAST | 20 | 59 | 4 | 29 | 38 |
| X_OOR | 20 | 70 | 2 | 32 | 26 |
| X_OOR_NOFLOW | 20 | 78 | 1 | 32 | 19 |
| X_ALL | 20 | 80 | 1 | 26 | 23 |

Item by item:

- **Stopping optical flow (X_NOFLOW) does not work.** Under persistent faults, the median lateral drift after the trigger is 0.97 m versus 0.81 m for the control. With no horizontal reference at all, the drone drifts for 6 s with its speed at the trigger moment and the 1.5 m/s wind, which is no better than using wrong optical flow.
- **Faster descent (X_FAST) does not work and is harmful.** Descent time is 6.2 s versus 6.5 s for the control, so it barely shortens, because the height check for the fast segment also uses the EKF height. When the rangefinder reads high (`r_j2`), 10/10 runs landed hard at about 1.4 m/s, while the control aborted normally 10/10. **Not adopted.**
- **Triggering on invalid range (X_OOR) works.**

| Metric | FULL | X_OOR | X_OOR_NOFLOW | X_ALL |
|-|-|-|-|-|
| r_oor3 unsafe | 10/10 | 4/10 | 3/10 | 3/10 |
| r_oor3 lateral drift median / max (m) | 5.3 / 7.9 | 1.5 / 2.7 | 1.5 / 2.6 | 0.9 / 2.2 |
| r_oor3 trigger time (s) | 12.5 | 9.3 | 9.3 | 9.3 |
| r_a result | 6 degraded, 4 aborted, highest 3.8 m | 10 aborted, highest 2.0 m | Same as left | Same as left |
| False triggers, no fault + strong wind | 0/20 | 0/20 | 0/20 | 0/20 |

It also solves the short fault during climb (`r_a`): the readings of that fault fall outside the valid range, so the original logic could not see them.

Round two did not include barometer faults or optical flow faults, so the no-false-alarm conclusion for X_OOR only covers the two cases of no fault and strong wind, 20 runs in total, which is not enough.

![Lateral drift and altitude](box_lat_alt.png)

---

## 7. Recommendations

**Keep unchanged**

- Full-protection configuration: tightened gates, `SURFTRAK_MODE 0`, monitor threshold 0.7 m / 0.5 s, deviation criterion only, switch to source set 3 after the trigger, then LAND.
- Do not add the rate-of-change criterion (4/80 false triggers with a barometer step during take-off).
- Do not use the barometer as the primary height source.
- Do not tune the landing speed parameters.

**Recommended addition, needs your decision**

- Add "trigger when the range is invalid for 0.3 s" to the monitor. Currently there are only 9 lines of experimental code in the simulation copy. Adding it properly requires: putting it into the working tree, adding unit tests, and running one more no-false-alarm verification that includes barometer and optical flow faults (about 200 runs, within 1 hour).

**Manual measures required for the first real flight**

- After the monitor triggers, the drone lands within about 6 s and may drift 1–5 m sideways during that time. The pilot must hold the RC transmitter the whole time and be ready to take over or emergency stop as soon as they hear or see `RANGEFINDER BAD`.
- If the motors do not stop after landing, disarm with the RC transmitter.
- The 6 m cage cannot contain the worst-case lateral drift. On the first flight, nobody should stand close outside the cage walls.

**Not yet solved**

| Problem | Current state | Possible direction |
|-|-|-|
| Lateral drift during descent after the trigger | Median 0.8 m, max about 5 m; the two measures tried do not work | An independent horizontal reference (marker localization, next week's work; GPS outdoors) |
| Lateral difference between switching and not switching sources | The effect is clear, the cause is not determined | Read the logs of the EKF terrain estimate and optical flow innovations |
| Landed but not disarmed | 15/20 under `r_g5` | The monitor sends a disarm command after confirming touchdown; not implemented, not tested |
| Slow drift | 5/20 detected, true altitude 3.3 m | Lowering the threshold to 0.5 m detects all of them, at the cost of about 1% false triggers |
| Over-range | Still 3–4/10 leave the cage with the new criterion | Same as the first row |

---

## 8. Limitations

- Everything is SITL. The optical flow model, optical flow readings near the ground, and the effect of propeller downwash on the barometer all differ from the real drone. Values on the real drone will be different. What is reliable in the conclusions is the relative relationships and the failure mechanisms.
- The second-tier arms have 8 runs per cell and round two has 10 per cell. A difference of 1–2 runs in a single cell has no statistical meaning. The text only draws conclusions from results with a large gap after pooling.
- The cage wall positions are assumed (square centered, 2 m on each side). With a different actual placement, the number of lateral unsafe runs will change accordingly.
- The monitor threshold has not been calibrated with real-drone logs yet. It is still `enabled: false` in `companion.yaml`.
- The faults are 13 artificially designed rangefinder failure patterns. Only `r_h` has actually been measured in the field.
- The hard preconditions set at the last field session are unchanged: after the MTF-01 is installed, first do a handheld range check in daylight up to 2.5 m, and fit the props only if it passes.

---

## 9. File List and Reproduction

Directory ``:

| File | Content |
|-|-|
| `all_runs.csv` | All metrics for the 4086 runs, one run per row |
| `tables.md` | Tables of grade, altitude, and trigger time by arm × fault |
| `heat_unsafe.png`, `heat_unsafe_degraded.png`, `box_lat_alt.png` | Figures |
| `lat_timing_r1.json`, `lat_timing.json` | Per-run data of lateral drift before and after the trigger (round one / round two) |
| `gen_abl.py` | Job matrix generation, `gen_abl.py r2` generates round two; `gen_abl.py.r1` is the version used at the time of round one |
| `run_one.sh`, `batch.py`, `hg_loop.py` | Single run, batch scheduling, monitor loop |
| `safety.py`, `agg.py`, `lat_timing.py` | Safety grading, aggregation, lateral timing analysis |
| `height_guard_r2.diff`, `height_guard_r2_experiment.py` | Round-two experimental changes |
| `mtf01_sitl_rng.parm` | Base simulation parameters |
| `val8/` | Metrics and monitor logs of the 65 loop verification runs |

Reproduction (ROG): `cd ~/sim/abl && NINST=12 python batch.py jobs_abl.txt jobs_mac.txt`, then `python agg.py`. Jobs that already have results are skipped; rerunning requires `FORCE=1`.

One incident along the way: the full batch was scheduled to start automatically in the early morning, but two waiting scripts used `pgrep -f` and matched each other's command lines. They waited idle for 8 hours, and this was only found and restarted at 11:46. The data is not affected.
