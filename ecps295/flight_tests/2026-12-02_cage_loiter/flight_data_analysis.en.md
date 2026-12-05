> English translation of [flight_data_analysis.zh.md](flight_data_analysis.zh.md) (the Chinese version is the original). · [中文版](flight_data_analysis.zh.md)

# ECPS295 Task B: Flight Data Analysis and Tuning Recommendations

**Conclusion.** Log 13 supports the reversed MTF-01 optical flow direction as the main cause of the S3 flip. After the direction fix, LOITER in log 14 held for 54.91 s, the maximum horizontal EKF deviation was 0.207 m, and no recorded optical flow innovation exceeded the gate. The optical flow scale samples in log 14 are insufficient. For B3, keep both axis scalers and the controller gains, first verify manual LOITER at 1–1.5 m, then do a short GUIDED/HOLD hand-over. The velocity runaway on the ground is related to GPS being available, but the existing evidence is not enough to confirm that GPS velocity took part in the main EKF fusion.

The data directory is `data/`. Below, "13" and "14" refer to `fclogs/13_20261203_000411.bin` and `fclogs/14_20261203_053258.bin`. Flight controller (FC) seconds are `TimeUS / 1e6`. Pi seconds are the `t` of each CSV. Each has its own time origin. The current FC parameters come from the PARM records of log 14, and the historical comparison comes from logs 12 and 13. The Pi configuration comes from the work log and the repository code. "Work Log" is short for the work log, that is, `ECPS295_工作日志_20261201.md`.

## 1. Log 13: Root Cause of the Flip

The two airborne LOITER segments are split by the FC MODE records. The optical flow regression filters each axis with `|gyro| > 0.3 rad/s` and `RFND.Dist > 0.5 m`. OF is aligned to the nearest IMU0 and RFND0, with allowed time differences of 60 and 150 ms. The table gives slopes through the origin. Rotation, translation, occlusion, and different sampling phases are mixed in flight data, so this regression mainly verifies the sign.

| Log 13 window | Axis | n | body vs. gyro | flow vs. gyro | flow vs. body |
|---|---|---:|---:|---:|---:|
| First LOITER 152.666–153.433 s | X / Y | 0 / 0 | — | — | — |
| Second LOITER 155.743–160.424 s | X | 9 | +0.617 | −0.676 | −1.108 |
| Same segment | Y | 19 | +0.935 | −1.247 | −1.252 |

The reversed sign on the X axis is also visible before the instability. For example, at 158.644 s, `GyrX/bodyX/flowX = −0.434/−0.423/+0.392 rad/s`. At 159.954 s, however, `GyrX=+2.758`, `bodyX≈+0.006`, and `flowX=0`. This shows a sampling phase or measurement anomaly during fast motion, so the fitted magnitude on the X axis cannot be used as a scale calibration. Log 12 also reproduces negative slopes on both axes in STABILIZE, and `GPS1_TYPE` was already 0 in both logs 13 and 14. `FLOW_ORIENT_YAW` changed from 0 (13, 65.497 s) to 18000 (14, 143.421 s). In the hand-held recheck, filtered per axis, the X/Y slopes were +2.06/+1.42 (n=71/43, translation included), and both signs turned positive. The on-site mounting direction matches the vendor compatibility notes. [ArduPilot MTF-01 mounting orientation](https://ardupilot.org/copter/docs/common-mtf-01.html#mounting-orientation)

| Time (s) | ATT target / actual pitch (°) | XKF1 VN / VE (m/s) | XKF1 PN / PE (m) | XKF5 NI; FIX / FIY (rad/s) |
|---|---:|---:|---:|---:|
| 155.81 | −0.13 / −0.03 | +0.14 / −0.49 | +0.29 / −0.58 | 3; +0.119 / −0.151 |
| 157.51 | −4.08 / −3.46 | +0.09 / −0.30 | −0.15 / −0.30 | 219; −1.137 / −0.615 |
| 158.51 | +4.15 / +5.01 | −0.32 / +0.80 | −0.56 / +0.27 | 175; +1.018 / −0.683 |
| 159.01 | −7.32 / −7.80 | −0.23 / +0.52 | −0.78 / +0.30 | 82; −0.060 / −0.702 |
| 159.51 | −8.44 / −7.49 | −0.06 / +0.43 | −1.14 / +0.52 | 12; +0.274 / −0.270 |
| 160.01 | −14.64 / −15.61 | −0.07 / +0.30 | −1.52 / +0.64 | 255; −3.247 / +1.446 |
| 160.31 | −20.65 / −22.13 | −2.82 / +1.67 | −2.17 / +0.95 | 172; +0.236 / −1.006 |

All 8 NI samples in the first LOITER were below 100, with a maximum of 12. In the second, 22/47 had NI ≥100 and 7/47 saturated at 255. NI is the larger of the two axes' innovation consistency test ratios, multiplied by 100 and then truncated. 255 means the ratio is at least 2.55. The raw FIX/FIY records are in thousandths of rad/s. Beyond the gate, at least one axis fails the optical flow innovation test. The sample count cannot be taken directly as the rejection rate of fused frames. XKF4 SV/SP/SM are all zero in this segment and SH peaks at 0.36, so they cannot stand in for the optical flow NI. IVN/IVE and IPN/IPE in XKF3 are all 0. For optical flow innovations, look at XKF5. [ArduPilot EKF3 logging implementation](https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_NavEKF3/AP_NavEKF3_Logging.cpp) · [Optical flow fusion and gates](https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_NavEKF3/AP_NavEKF3_OptFlowFusion.cpp)

At 159–160 s the heading was about 346–360°. A sustained nose-down attitude should mainly produce northward acceleration, yet VN stayed negative or near zero, and the northward correction command kept growing. The phase and direction anomalies in the horizontal estimate are consistent with reversed optical flow. After the switch back to STABILIZE at 160.424 s, the actual pitch was already +30.5° at 160.609 s against a target of −15.5°. The first `stopped aiding` was at 165.273 s and `EKF variance` at 173.406 s, both after the flip and the disarm at 161.204 s. The EKF also interprets the attitude compensation residual of wrong optical flow as translation, so the EKF trajectory of this flight cannot be used to reconstruct the true displacement or to prove that the velocity was reversed on every tick.

**Other factors.** At the first switch to LOITER, C3 was 1635–1673 μs and the target climb rate +0.32–0.47 m/s, which explains the climb at that time. Before the second instability, the representative range at 157.51–159.51 s was 1.65–1.81 m. The drop to 0.48 m at 160.31 s happened after the attitude and the estimate were clearly unstable, and we infer that it made the estimation error in the final segment worse. The re-flight was still stable with a higher range reading. `PSC_NE_POS_P=1`, `PSC_NE_VEL_P=2`, and `PSC_D_POS_P=1` were the same both times. There is no evidence for listing the gains, the flight height, or the range jumps as the initial root cause. Keep `FLOW_ORIENT_YAW=18000`. Re-verify both axis directions after any sensor remounting.

## 2. Log 14: Optical Flow Scale, Hover Quality, and Power

### 2a. Optical Flow Scale

The same method is applied to 146.587–215.909 s, taking the X and Y aligned samples that meet the gyro threshold.

| Axis | n | Time (s) | body vs. gyro slope | flow vs. gyro slope | Pearson r (flow/gyro) | Current → recommended scaler |
|---|---:|---|---:|---:|---:|---|
| X | 0 | — | — | — | — | `FLOW_FXSCALER` 0 → 0 |
| Y | 5 | 154.687–154.887 | +1.024 | +1.570 | +0.013 | `FLOW_FYSCALER` 0 → 0 |

All five Y-axis points come from a single one-way pitch motion, and they reuse the nearest IMU sample. The independent-sample normal approximation interval of the through-origin model is 1.23–1.91, which gives no usable calibration confidence here. A through-origin slope mainly reflects matching signs and magnitude. The very low correlation shows that these five points constrain the size of the variation very weakly. With independent, two-way, pure-rotation samples and a stable slope of 1.570, the multiplicative relation `s_new = 1000 × [(1+s_old/1000)/slope − 1]` would give −363‰, within the ±800 range. Writing it in now would calibrate translation and sampling errors into the parameter. After B3, we recommend doing several forward and backward swings about a fixed rotation axis over textured ground, and checking the flow vs. body and vs. gyro results before deciding on a value. [ArduPilot optical flow setup and verification](https://ardupilot.org/copter/docs/common-optical-flow-sensor-setup.html)

### 2b. LOITER Position, Velocity, and Altitude

The window is MODE 156.347–211.256 s. The first and last LOITER samples in the Pi file `s3b_loiter_20261202.csv` are at 99.52–154.15 s, giving 54.63 s. This is a different measure from the 54.91 s between the FC MODE boundaries.

| Metric | Measured in log 14 |
|---|---|
| XKF1 PN / PE range | 0.690–0.882 / 0.180–0.381 m |
| Horizontal displacement from the first sample | p50 0.096, p95 0.177, max 0.207 m; last sample 0.028 m |
| PSCN/PSCE actual vs. Target horizontal error | p50 0.050, p95 0.099, max 0.129 m |
| EKF horizontal velocity | p50 0.050, p95 0.115, max 0.316 m/s; VN / VE sample standard deviation 0.042 / 0.053 m/s, includes real motion |
| CTUN.Alt / DAlt | 1.778–2.001 / 1.778–1.987 m; Alt−DAlt median +0.013 m, standard deviation 0.030 m, range −0.098…+0.077 m |
| CTUN.SAlt / DSAlt | 1.83–2.24 / 1.876–2.022 m; DSAlt median 2.022 m |
| RFND0.Dist / status | 1.82–2.27 m; all 937 samples Stat=4 |
| CTUN.BAlt | 1.894–2.371 m |
| Pi optical flow quality / max attitude | quality 106–127; FC max absolute roll 1.60°, pitch 2.68° |

1.83–2.24 m is the range of the Pi rangefinder and CTUN.SAlt. For raw RFND, the absolute difference between neighbors has a median of 0.06 m and a p95 of 0.19 m. The largest jump is 2.17→1.83 m at 159.810–159.860 s, 34 cm within 50 ms. This clearly does not match the −0.160…+0.477 m/s scale of CTUN vertical speed over the whole segment. With attitude below about 3°, the tilt geometry effect at 2 m distance is only a few millimeters. **We infer** that most of the high-frequency swing comes from rangefinder echoes / ground reflection or sensor jitter, with a small amount of real altitude change. The vehicle was still climbing at the switch into LOITER (156.410 s: CRt +0.477, DCRt +0.519 m/s), and after 158 s the Alt standard deviation fell to 0.016 m. RC3 was at 1486 μs most of the time, with RC3_MIN/MAX=988/2010 and THR_DZ=100. DSAlt was nearly fixed while DAlt still moved slowly, consistent with the enabled surface tracking adjusting the terrain offset from the range measurement. Barometric altitude also fluctuated over the same period, possibly affected by airflow and barometer drift. There is no independent altitude ground truth to quantify each factor. In B1 the Pi `ext_h` switched to baro above about 1.5 m, but the FC had `VISO_TYPE=0` and `EK3_SRC1_POSZ=2`, so the Pi's external height switching provided no observation to the FC altitude loop in this flight. [ArduPilot surface tracking implementation](https://raw.githubusercontent.com/ArduPilot/ardupilot/master/ArduCopter/surface_tracking.cpp) · Repository `companion.yaml:13–15`, Work Log lines 113–119.

| Parameter | Current (14 PARM) | Recommendation | Rationale and risk |
|---|---:|---|---|
| `PSC_D_POS_P` | 1.0 | Keep 1.0 for B3 | The FC uses this parameter name; it corresponds to `PSC_POSZ_P` in the user's question. Altitude tracking error is small. Retest at a fixed height first; lowering the gain would slow the return to target. |
| `EK3_RNG_M_NSE` | 0.50 m | Keep 0.50 m for B3 | The rangefinder has spikes; lowering the measurement noise now would make the EKF trust the jumps more. Raising it would weaken the constraint of the primary height source. First compare against a static known distance and flight ground truth. |
| `SURFTRAK_MODE / SURFTRAK_TC` | 1 / 1.0 s | Keep for B3; if a retest over fixed ground confirms that DAlt follows false ranges, then A/B test 1.5 s separately | TC only tunes the surface tracking response; the EKF range input still goes through its own path. A larger TC would delay following real changes in ground height. If the EKF input needs filtering, first verify offline the delay that spike removal adds to a real height step. |
| `EK3_SRC1_POSZ / RNGFND1_MAX` | 2 / 8.0 m | Keep | The data stayed valid over this height range; changing either would affect the primary rangefinder height and the usable range. |

### 2c. EKF Health

| Log 14, primary core 0 | LOITER statistics |
|---|---|
| XKF4 SV / SP / SM / SVT | All 0; in this configuration the related velocity/position, compass, and airspeed tests do not provide a general proof of health |
| XKF4 SH, errRP | SH p50 0.01, p95 0.04, max 0.07; errRP about 0.0085–0.0094 rad |
| XKF4 status | FS=0, PI=0, TS=50, SS=66927, constant across 549 samples; the bits set in TS are velocity, compass, and drag timeouts, to be interpreted together with the observation sources in use |
| XKF5 optical flow | NI p50 0, p95 7, max 23, equivalent to ratios 0/0.07/0.23; 0/549 reached 100; FIX −0.372…+0.294, FIY −0.341…+0.285 rad/s |
| XKF5 height related | HAGL 1.79–2.06 m, Herr=0.50 m, RI=0; RI is the auxiliary terrain range innovation; for the primary height observation, look at SH first |
| XKV1 state variances (110 samples) | V04/V05 horizontal velocity median 0.0089 (m/s)² each, V06 vertical velocity median 0.0043 (m/s)²; V07/V08 horizontal position grew from about 0.266/0.267 to 0.969/0.971 m², V09 height median 0.0126 m² |

SV/SP/SH/SM in XKF4 are measured as the square root of the innovation test quantity. XKV1 is the diagonal of the state covariance. The growth of horizontal position uncertainty matches the current configuration of relative positioning from optical flow alone. 0.207 m is the change of the EKF trajectory relative to its start and cannot be taken as an upper bound of the true error. Log 14 shows no `stopped aiding` or `EKF variance`, and the LOITER samples show no optical flow over the gate. Discrete snapshots may miss brief rejections or other rate, tilt, and validity limits. Keep `EK3_FLOW_I_GATE=300`, `EK3_FLOW_M_NSE=0.25`, and `EK3_FLOW_MAX=2.5` (PARM near 143.380 s). Relaxing them would reduce the ability to isolate abnormal optical flow. [ArduPilot DataFlash fields](https://ardupilot.org/copter/docs/logmessages.html#xkf4) · [EKF log encoding](https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_NavEKF3/AP_NavEKF3_Logging.cpp)

### 2d. Vibration, Outputs, and Battery

| Metric | Log 14, LOITER |
|---|---|
| VIBE IMU0 p95 / max X, Y, Z | 1.42/1.71, 4.45/5.66, 0.97/1.18 m/s²; Clip all 0. This is more complete than the 4.9 peak in the Pi 10 Hz record. |
| RCOU motor channels C5/C6/C7/C8 | Median 1608/1632/1639/1637, max 1662/1676/1693/1682; C1–4 do not output to motors. The MSG at 144.058 s states that 5–8 are DS600. |
| Motor output headroom | Outputs are on a PWM-equivalent scale. Estimating from PARM `MOT_PWM_MIN/MAX=1000/2000` and `MOT_SPIN_MAX=0.95`, the nominal upper end of throttle is about 1950, still about 257 counts from the highest observed 1693; no evidence of saturation in hover. This difference cannot be converted into measured remaining thrust. |
| Hover throttle | CTUN.ThO median 0.397, p95 0.405, max 0.409; CTUN.ThH learned from 0.2865 to 0.3993, and PARM saved it as 0.3993 at 215.929 s. |
| Battery and current | BAT0 before arming at 146.007 s: 7.988 V / 0.108 A; in LOITER 7.448–7.732 V, current p50 10.45 A, max 10.84 A; 7.453 V at 211.009 s, recovered to 7.723 V after unloading at 218.008 s. |
| Voltage drop | From before arming to the end of LOITER, a drop of about 0.535 V, including discharge; from the final segment to unloaded, a recovery of about 0.271 V, the same order as the 0.286 V of `VoltR−Volt` at 211.009 s. |

We recommend keeping `MOT_HOVER_LEARN=2`, the saved `MOT_THST_HOVER≈0.3993`, and the 2S `MOT_BAT_VOLT_MAX/MIN=8.4/6.6`. Treating the motor channel counts in telemetry as thrust, or overwriting the learned hover value with the pre-arm 0.2865, would both misjudge the headroom. Use a fully charged 2S for B3 and check the loaded voltage before and after the flight. `BATT_LOW_VOLT/ BATT_CRT_VOLT=6.6/6.4 V` in log 14 differ from the 7.0/6.8 V in §3 S7 of the old bench test plan. Check them against a readback from the real vehicle and the course battery rules, and do not take the old table as that day's configuration.

## 3. EKF Velocity Runaway on the Ground

`shadow_ticks_runaway_20261202.csv` has position, heading, and range, but no raw acceleration, GPS velocity, or EKF fusion flags. We fit `p(t)=p0+v0·Δt+0.5·a·Δt²` to each position to estimate the equivalent acceleration of the drift. The velocities below are derivatives of the position fits.

| Evidence | Recomputed result |
|---|---|
| 236.98 / 238.98 s | Range 0.53 → 0.03 m, position about (−0.003, −0.003) → (−1.905, −0.026) m, disarmed throughout |
| 244.98 / 279.98 s | Position (−7.48, −30.60) → (−216.64, −957.02) m; range 0.02 / 0.03 m |
| 245–310 s quadratic fit | aN/aE=−0.224/−0.974 m/s², magnitude 0.999 m/s²; the equivalent gravity projection corresponds to arctan(0.999/9.807)=5.82° |
| 240–312.65 and 250–305 s sensitivity | Magnitude about 1.00–1.02 m/s², equivalent tilt 5.80–5.97° |
| 310–312.5 s local linear slope | North −15.7, east −71.0 m/s, magnitude 72.7 m/s |
| 312.98 / 399.98 s | Position about (−651.73, −2872.92) / (−651.73, −2872.99) m, essentially stopped. The Work Log also records the velocity going to zero at 313.6 s. |

This is equivalent to a sustained horizontal acceleration error of about 0.10 g. Gravity projection from attitude, accelerometer bias, and estimator state error can all show up at this scale, and the fit cannot tell them apart. Work Log lines 63–74 record GPS at about 0.1 m/s, zero optical flow, and a GPS velocity heading alignment message received at 245 s. The headings in this CSV at 244.98 / 279.98 / 309.98 s are 78.20° / 77.36° / 153.78°, and not all state changes are attributed to the same alignment moment. A heading change about the gravity axis does not by itself create horizontal gravity leakage.

**Limits of the GPS evidence.** Log 12 also recorded `yaw aligned to GPS velocity` at 583.580 s. This shows that GPS velocity took part in the heading alignment path. This message alone cannot establish that the main filter rejected the GPS measurement, or that it was an emergency reset. PARM in log 12 (574.368–574.372 s) shows `EK3_SRC1/2/3_VELXY=5/0/0`, `POSXY` is 0 in all three sets, and `SRC_OPTIONS=1`. FuseAllVelocities in upstream EKF3 only makes eligible those velocity types that are already listed in one of the source sets. According to this snapshot, GPS horizontal velocity was not listed in any set. The runaway itself happened disarmed with `LOG_DISARMED=0`, so the configuration, source code branch, IMU state, and fusion flags at the tick of the event cannot be checked. The Work Log's proposal that "GPS velocity was rejected after primary fusion" is a hypothesis still to be verified. [ArduPilot EKF source selection](https://ardupilot.org/copter/docs/common-ekf-sources.html) · [Velocity source decision in the source code](https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_NavEKF/AP_NavEKF_Source.cpp)

**Why turning off GPS worked.** Rebooting after setting `GPS1_TYPE=0` removed the GPS measurements and the heading alignment input that depends on them, and the reboot also reset the EKF state. With GPS off, in `handle_test_20261202.csv` at 24.5–29 s the vehicle was lifted again, turned about 31°, and put back. Work Log lines 77–82 record about 140 s afterwards, and the script recomputes that across 676 points with t≥30 s the maximum velocity was 0.0091 m/s and the position stayed at (0.027, 0.017) m. In S1, without a GPS fix, it drifted only 0.001 m in 2 minutes (lines 39–46). **We infer** that alignment or state initialization while GPS was available, together with moving the vehicle and the lack of an optical flow constraint close to the ground, triggered the divergence of the inertial integration. The comparison retest supports keeping GPS disabled for B3. The mechanism cannot yet be attributed to one particular EKF branch.

| Parameter | Current (14 PARM, 143.35–143.39 s) | B3 | Future outdoor GPS configuration, to be verified separately | Rationale and risk |
|---|---|---|---|---|
| `GPS1_TYPE` | 0 | 0 | 1 (the original auto detection) | After enabling, reboot and re-verify the origin, GPS, heading, and ground stability. |
| `EK3_SRC_OPTIONS` | 1 | Keep the flown 1 | 0 | Allows only the velocity sources of the selected set. This avoids mixing across sets when a GPS source set is added later. |
| `EK3_SRC1_POSXY / VELXY` | 0 / 5 | 0 / 5 | First 0 / 5 for a ground comparison with GPS visible but optical flow navigation; 3 / 3 for a separate GPS navigation trial | GPS position and velocity switch in as a pair; the new configuration changes the positioning reference and cannot carry over the sub-meter hold baseline of optical flow. |
| `EK3_SRC1_POSZ / VELZ` | 2 / 0 | 2 / 0 | Keep 2 / 0 first for the low-altitude isolation comparison; if extending beyond the valid rangefinder range, verify 1 / 0 (barometric height) separately | The rangefinder follows the terrain over uneven ground; barometric height is affected by airflow and drift. |
| `EK3_SRC1_YAW / COMPASS_USE` | 0 / 1 | 0 / 1 | 1 / 1, provided that the external compass mounting, calibration, and magnetic field under motor load are verified independently | The ground velocity direction from a single antenna cannot give a stationary airframe a reliable absolute heading. The magnetic field at the S1 site was about 1121 mG, and about 402–408 mG after moving (Work Log lines 44–51); avoid steel frames and magnetic interference. |
| `EK3_GSF_RUN_MASK / USE_MASK` | 3 / 3 | 3 / 3 | 3 / 0 for the first compass heading comparison, takes effect after reboot | Allows GSF to be recorded while disabling the main EKF GSF recovery reset authorized by USE_MASK; this loses that emergency recovery path. If it is restored later, verify only for the cores actually running; on this vehicle `EK3_IMU_MASK=1`. |
| `LOG_DISARMED` | 0 (143.956 s) | May stay 0 | 1, for reproducing on the ground and checking log capacity | Save IMU, GPS, GSF, and XKF states and innovations, so that FC data from a runaway is not missing again. |

For the future GPS stage, first verify with props off: power on in place, and repeat lifting, rotating, and a 2-minute static test with GPS valid and disabled. Align the times and states of GPS, GSF, and the main EKF, and only then consider manual flight. The ground thresholds on line 26 of the original netted cage plan are horizontal velocity <0.1 m/s, drift <0.3 m, and no `stopped aiding`. Also confirm stable heading, no resets, and consistent positioning. If the compass cannot pass on-site verification, keep using the tested no-GPS setup. [ArduPilot parameter definitions](https://ardupilot.org/copter/docs/parameters.html#ek3-gsf-use-mask)

## 4. B3 Hand-over Hover Checklist (by Priority)

| Priority | Parameter / item | Current → recommended | Release criteria, rationale, and risk |
|---|---|---|---|
| P0 | FC flight baseline | `GPS1_TYPE 0`, `FLOW_ORIENT_YAW 18000`, `FLOW_FXSCALER/FYSCALER 0/0`, `EK3_SRC1_VELXY 5`, `EK3_SRC1_POSZ 2` → keep | Log 14 PARM 143.354–143.421 s. After a flip, check the props, frame, and sensor fastening; do not move the vehicle after powering on at the take-off point; throttle at minimum and RC normal. Check the rangefinder, optical flow sign, static EKF, and the STABILIZE/LOITER/GUIDED positions of SB. |
| P0 | Hand-over mode and thresholds | `shadow` at end of day → switch to `guided` for B3 only; keep `handover_alt_m 0.6` and `console.handover hold` | Work Log line 163 states clearly that the drop-in was deleted. With props off, use the actual deployment to rerun the parameter read-by-name, the no-hand-over-on-ground check, and the raised hand-over / hand-back. 0.6 m is the FC height threshold; after hand-over it latches until conditions such as leaving GUIDED. Actually fly to 1–1.5 m and settle before switching. Below the threshold there may be no prompt (`real_drone.py:405–425`). Line 14 of the repository unit uses `ECPS_HOLD=pos`; confirm the unit configuration actually in effect, and keep using the HOLD command method already verified in dry runs. |
| P0 | Front and rear ToF | Pi temporary `tof_min_valid_zones 0` (repository 8); recommend restoring 8 after retesting site echoes; after fixing the driver, judge valid echoes and health separately. Keep `tof_stale_s 0.3` and `tof_land_s 2.0` | 0 zones can mean normal open space, or new frames that are continuously produced but invalid. 0 keeps only checks such as frame age and cannot verify echo coverage. Sweep both sides across representative site surfaces, headings, and distances, and confirm the valid zones of both ToF sensors and the read-loss protection. If 8 cannot pass, first solve the coverage or the state distinction, then run B3 with dual ToF protection working (Work Log lines 132–136 and 166–172; `real_drone.py:285–311,359–374`). |
| P0 | Site and pilot take-back | In a netted cage with textured ground, in daylight, with clearance: the pilot holds the RC transmitter and another person watches the ground console. First take off in STABILIZE, settle at 1–1.5 m, manual LOITER about 10 s, then verify 30 s | Use the original S3 criterion of <0.5 m and no oscillation, judging by eye / fixed references together with the EKF. If LOITER already drifts or oscillates, switch to STABILIZE, land manually, and end the round. The FC has `FENCE_ENABLE=0` (14, 143.951 s); the site and the pilot provide the boundary protection. |
| P1 | First GUIDED/HOLD | Hand over for hover only 5–10 s, confirm `in_control=1`, HOLD, and no translation intent in the commands, then switch back to LOITER to check the hand-back; extend to 20–30 s only after passing | The B2 log `20261202_165129_guided/ticks.csv` has 791 control ticks in total, with a maximum monotonic clock interval of 51.4 ms. Refer to the dry-run standard of the original bench S8: about 20 Hz, maximum interval <60 ms. On sustained drift, oscillation, obvious altitude deviation, sensor guards, or an unclear hand-over state, the pilot takes back promptly. If the EKF/LOITER itself is abnormal, use STABILIZE. Disarm after landing. |
| P1 | Link and timeouts | `GUID_TIMEOUT 3 s`, `FS_GCS_ENABLE 5`, `FS_GCS_TIMEOUT 5 s` → keep and confirm the actions with props off | Log 14 PARM 143.214 and 143.895–143.898 s. Check restart, heartbeat loss, LAND, and RC hand-back; on weak Wi-Fi, rely on SB first. Even with a netted cage, verify ground console connectivity on site. Work Log line 172 records repeated UCI-WiFi disconnects. The B2 evidence for stopping props comes from a props-off bench test; for normal in-air take-back / landing use the flight modes. |
| P1 | Postpone horizontal tasks such as GOTO | Use only HOLD in B3; later isolate the planning computation, then verify 20 Hz and emergency stop response with a props-off load | In `20261202_211550_guided/ticks.csv`, the monotonic difference at 308.591→309.017 s is 425.7 ms; `dt_ms` for that tick shows only 100 ms, compute 135.46 ms, brain 108.78 ms; the next tick follows another 136 ms later. A control gap on the order of 426 ms cannot be solved by widening GUID_TIMEOUT. The B2 journal also records the switch to GOTO at 21:25:00.942. |
| P2 | Logging and tuning | Keep the scalers, PSC, and rangefinder parameters as in §2; save the .bin, Pi ticks/system, journal, and fixed-reference video | Work Log lines 110–119 for B1 have a baseline of 20 Hz timing and camera and ToF frame ages. Decide on changing scalers or range filtering only after aligning the RC mode switches, velocity, attitude, range, and hand-over flags of this run. |

## Recomputation Script

[B_analyze.py](scripts/B_analyze.py) is in `./` together with this report. Run the following command in that directory. It uses NumPy from the local Anaconda and pymavlink from the user-specified venv; both Pythons are 3.11.

```sh
PYTHONPATH="$PWD/../v/lib/python3.11/site-packages" python3 B_analyze.py
```

The script only reads the source logs. The default order of distribution values is minimum, median, p95, maximum, mean, and population standard deviation. The regression interval is an independent-sample normal approximation, used only to show the dispersion under the fitting conditions. The on-site procedures in this report are based on Work Log lines 5–175, lines 44–55 and 175–233 of the "MiniFly End-to-End Bench Test Plan", and lines 19–47 of the "Netted Cage Waypoint Mission Test Flight Plan". The interpretation of FC fields refers to the upstream source code. For specific parameter names and values, the custom firmware logs provided with the task are authoritative.
