> English translation of [report.zh.md](report.zh.md) (the Chinese version is the original). · [中文版](report.zh.md)

# GPS Anchor Design Assumptions vs. Static GPS Data from the Real Vehicle

Date: 2026-11-26
Subject: `ecps295/ecps_gps_anchor.py` (companion-side GPS anchor, disabled by default)
Data: 2026-11-25 static GPS recording from the real vehicle (HGLRC M100 Pro / u-blox M10, stationary outdoors for 10 min, 5 Hz)
Script: `analyze.py` in this directory (rerunnable; outputs `results.json`, `summary.txt`, `figures/*.png`)

---

## 0. Conclusion

1. **Slow drift in real-vehicle GPS is much larger than assumed in SITL**: Measured horizontal error was RMS **1.87 m**, with a maximum of **3.11 m** (relative to the 10 min mean position). SITL assumes slow drift σ = 0.3 m for "good GPS" (`experiments/gps_hover_20261123/report.md:31`, `gen.py:32`). The real-vehicle horizontal RMS is **6.2 times** that assumption, and 1.25 times larger than the worst "poor GPS" in SITL (σ 1.5 m).
2. **The receiver's reported accuracy is optimistic rather than conservative**: The measured median, p95, and maximum of 「actual error ÷ reported h_acc」 were **2.62**, **4.24**, and **4.44**; actual error exceeded the reported value in 91% of samples. In the SITL model, reported accuracy (0.6/1.2/2.0 m) is about 2 times **larger** than actual slow drift (conservative); on the real vehicle it is 2.6 times **smaller** (optimistic). This directly invalidates the SITL premise that "a deadband of 1× reported accuracy is enough" (`report.md:54,218`): because the deadband scales with h_acc, using h_acc to set it makes it too small on the real vehicle.
3. **`dead_k = 1.0` is not valid**: The deadband is only 0.71 m and covers just **8.8%** of the sway samples; actual error exceeds 2×h_acc in 63% of samples. Result (replaying the real-vehicle record through the repository's actual `ecps_gps_anchor.py`): the anchor follows GPS sway as if it were drift. The correction is correlated with GPS sway at **0.78**, introducing **1.15 m RMS / 1.55 m max** of false displacement on its own.
4. **`tau = 60 s` is not valid (too short)**: Measured error autocorrelation 1/e times were **116 s** east, **44 s** north, and **41 s** for horizontal magnitude. The 60 s time constant is on the same order as the eastward correlation time; the first-order filter gain on slow drift is about 0.3, which is not enough to suppress it.
5. **`gate_m = 1.5 m` is not valid (too small)**: GPS sway itself reaches 3.11 m, so `|want − c|` often exceeds 1.5 m in normal flight. Result: with factory parameters, the anchor is `gated` (holds the correction unchanged) **51%** of the time, which means "no correction for half the run."
6. **Averaging does not suppress GPS sway** (the most important point for the anchor): Averaging position over 1 s / 5 s / 30 s / 60 s / 120 s gives errors of 1.87 / 1.87 / 1.85 / 1.83 / **1.73** m, with almost no reduction. Only a 300 s average lowers it to 1.06 m. The anchor's time scale (≤120 s) lies in the range where averaging is ineffective.
7. **Assumptions that hold and can be retained**: jump detection (the largest observed `|d − d_lp|` in 10 min was 0.344 m, a **4.4×** margin to the 1.5 m threshold, so it will not trigger falsely); thresholds of fix type ≥ 3 and satellite count ≥ 7 (the cold-start file's fix=1, sats=0, and h_acc=4294967 were all correctly rejected); rate limit 0.1 m/s; magnitude limit 3 m; 5 s reference window; h_acc floor 0.5 m; stale timeout 2.0 s.
8. **Overall assessment: outdoors with this receiver, the GPS anchor cannot distinguish the signals well enough** — GPS sway (1.87 m RMS / 3.11 m max) is on the same order as the optical-flow drift it is meant to cap (3.0 m accumulated over 10 min). Its motion rate (0.041 m/s smoothed over 5 s) is an order of magnitude greater than the optical-flow drift rate (0.004 m/s). The anchor has no information that separates the two. Parameter sweep of 144 combinations: position-error RMS in the drift scenario ranges from 0.35–1.64 m, with maxima of 0.65–2.87 m. Good combinations differ from factory defaults by less than 0.5 m; poor ones differ by more than 1 m. This spread is on the same order as the repeatability of the SITL study itself (0.3 m median, 3–5 m tail). **Recommendation: keep `enabled: false` outdoors. If it must be enabled, change only the two parameters in Section 5 and treat it as a "coarse cap," not a positioning method.**

---

## 1. Data and Method

| File | Contents |
|-|-|
| `实测_20261125/e3_gps_static_20261125_145125.csv` | Primary data: stationary outdoors for 10 min, 2841 samples, 5 Hz (measured 4.76 Hz); columns include `lat lon fix sats hacc` and a column named `hdop` (actually `eph`, see §2.1) |
| `实测_20261125/e1_sun_20261125_143920.csv` | Cold start, 240 s: no 3D fix for the first 118.7 s (`fix=1`, one sample with `fix=-1`); used to check fix/hacc/sats thresholds |

Processing:

- Local ENU conversion uses the anchor's own formula (`ecps_gps_anchor.py:170-171`, `R_EARTH=6378137`, with `cos(lat)` correction).
- The "true position" is unknown, so the 10 min mean position is used instead (standard practice for a stationary receiver; it has its own bias of about σ/√N_eff, so the RMS below is a **lower bound**).
- Autocorrelation: normalized ACF and 1/e crossing, also reported after removing a linear trend.
- Allan deviation: overlapping Allan deviation, with first- and second-order polynomial detrending within each segment.
- Drift-window table: mean positions in overlapping sliding windows.
- Anchor simulation: **directly uses the repository's actual `ecps_gps_anchor.py`** (not copied or modified). The model matches `scripts/gps_anchor_test.py:22-39`: optical-flow position `ekf = truth + accumulated drift`, GPS mounted on the vehicle `gps = truth + error`, companion sends the target in the EKF frame, and the vehicle follows it with a 0.8 s first-order response. Optical-flow drift rate is `(0.004, −0.003) m/s` (same as `gps_anchor_test.py:53`), for **3.0 m** of free drift over 10 min. The GPS error sequence is the real-vehicle record relative to its 10 min mean position.

---

## 2. Complete List of the Anchor's GPS Assumptions

Source: `ecps295/ecps_gps_anchor.py` (line numbers in the table refer to that file).

| # | Assumption | Location | Factory value |
|-|-|-|-|
| A1 | GPS error is bounded and does not grow over time; it only "wanders" | `:4` (docstring) | — |
| A2 | Reported accuracy h_acc can measure GPS error (deadband = `dead_k` × h_acc) | `:38` (`dead_k=1.0`), `:91-92` | deadband ≈ 0.71 m |
| A3 | GPS is usable only when h_acc ≤ `hacc_max_m` | `:38`, `:66` | 2.5 m |
| A4 | GPS is usable only when satellite count ≥ `sats_min` | `:38`, `:66` | 7 |
| A5 | GPS is usable only when fix type ≥ 3 | `:66` | 3 |
| A6 | There are no jumps between adjacent fixes; a jump occurs when d deviates from its own `jump_tau` low-pass filter by more than `jump_m` | `:38-39`, `:80-90` | 1.5 m / 5 s |
| A7 | First-order filter time constant `tau` is long enough not to follow slow GPS drift | `:38`, `:96-97` | 60 s |
| A8 | Overshoot outside the deadband, `|want − c|`, does not exceed `gate_m` | `:38`, `:93-95` | 1.5 m |
| A9 | Correction rate of change ≤ `rate_max` | `:38`, `:98-100` | 0.10 m/s |
| A10 | Correction magnitude ≤ `max_m` | `:38`, `:102-104` | 3.0 m |
| A11 | GPS updates are frequent enough and continuous (`stale_s`) | `:119`, `:164`, `:181-182` | 5 Hz / 2.0 s |
| A12 | Do not establish a reference during take-off and landing (`min_alt_m`) | `:120`, `:158-159` | 0.5 m |
| A13 | Self-reported accuracy is not implausibly good (`hacc_floor_m` fallback) | `:121`, `:174` | 0.5 m |
| A14 | The average during `ref_s` seconds after take-off can serve as the reference | `:38`, `:69-78` | 5 s |
| A15 | d = optical-flow drift + GPS sway, and the two can be separated | `:5-9`, `:79` | — |
| A16 | (SITL) GPS error = Gauss-Markov slow drift (τ 300 s) + fast noise (τ 5 s), and reported accuracy ≥ actual slow drift | `experiments/gps_hover_20261123/report.md:31-32`, `gen.py:31-34`, `gh_sim.py:36,71-79` | good 0.3/0.6, medium 0.8/1.2, poor 1.5/2.0 |
| A17 | (Unit-test side) GPS = 300 s sinusoid + 0.1 m white noise | `scripts/gps_anchor_test.py:26` | wander 0.3 m, hacc 0.6 m |

Companion-side parameter keys (`:116-125`): `enabled` (false by default), `stale_s`, `min_alt_m`, `hacc_floor_m`, `tau_s`, `ref_s`, `gate_m`, `hacc_max_m`, `sats_min`, `rate_max_mps`, `max_m`, `dead_k`, `dead_m`, `jump_m`, `jump_tau_s`.

### 2.1 Source of Companion-Side hacc (the Key Link That Determines Whether A2 Holds)

| Stage | Location | Contents |
|-|-|-|
| Read | `ecps295/mavlink_twin.py:134` | Parses `GPS_RAW_INT` |
| Accuracy | `ecps295/mavlink_twin.py:137` | `hacc = getattr(g, "h_acc", 0) / 1000.0` (MAVLink `h_acc` is in mm) — **the same quantity as the `hacc` column in the bench-test CSV** (the bench script `项目文档/09_台架测试/05_现场工具/sensor_log.py:73-74` also uses `h_acc/1000`) |
| Fallback | `ecps295/mavlink_twin.py:138-139` | If `h_acc == 0`, use `eph/100 × 5` (the code comment says "HDOP×5 m," but it actually uses EKF `eph`×5, not satellite-geometry HDOP); if `eph == 65535`, use 99.0 m |
| Clamp | `ecps295/ecps_gps_anchor.py:121,174` | `max(hacc_floor, hacc)`, with a floor of 0.5 m |
| Fix type / satellites | `ecps295/mavlink_twin.py:140-141` | `fix_type`, `satellites_visible` (**visible satellites, not satellites used in the fix**; `GPS_STATUS` is not parsed anywhere in the repository) |
| Message rate | `ecps295/deploy/orangepi/config/companion.yaml:119`, `ecps295/mavlink_twin.py:126,129` | Requests `GPS_RAW_INT` at 5 Hz, and **only when `gps_anchor.enabled` is true** |
| Factory configuration | `ecps295/deploy/orangepi/config/companion.yaml:109-119` | `enabled: false`, `tau_s: 60`, `dead_k: 1.0`, `jump_m: 1.5`, `hacc_max_m: 2.5`, `sats_min: 7`, `rate_max_mps: 0.10`, `max_m: 3.0`, `min_alt_m: 0.5`, `stream_hz: 5`; `stale_s`/`ref_s`/`gate_m`/`dead_m`/`jump_tau_s`/`hacc_floor_m` are absent from yaml and use code defaults |
| Where the correction goes | `ecps295/ecps_pilot.py:343-350`, `ecps295/mavlink_twin.py:563-571` | offset = base + c, in meters, north/east axes, **added directly to the position-hold target**; no further filtering or limiting follows |

This yields two additional findings directly relevant to this review:

- **The fallback path is a risk**: if the flight controller does not populate `h_acc` (= 0), the companion estimates it with `eph × 5`. In this measurement, `eph` (the column named hdop in the CSV; see below) was 1.14–1.36 m, so ×5 = 5.7–6.8 m > `hacc_max_m` = 2.5 m. The anchor would **remain in `bad_gps` continuously**. Confirm that `GPS_RAW_INT.h_acc` has a value on the real vehicle (it did in this bench data: 0.701–0.756 m).
- **The column named `hdop` in the CSV is not HDOP**: `sensor_log.py:72` writes `x.eph/100`, the EKF's horizontal position uncertainty (meters). This report uses it as "another accuracy metric"; it does not affect any conclusion.

---

## 3. Static GPS Results from the Real Vehicle

### 3.1 Basic Status

| Item | Value |
|-|-|
| Samples / duration / rate | 2841 / 599.75 s / 4.76 Hz (median interval 0.211 s) |
| Mean position | (coordinates removed from the public version) |
| Fix type | 3 throughout |
| Satellite count (visible) | 17–19 |
| `eph` (column named hdop in CSV; actually EKF horizontal uncertainty) | 1.14–1.36 m |
| Reported accuracy h_acc (`GPS_RAW_INT.h_acc/1000`) | 0.701–0.756 m (mean 0.708) |

### 3.2 Position Error (Relative to the 10 min Mean Position)

| Item | Value |
|-|-|
| North standard deviation | 0.606 m |
| East standard deviation | 1.772 m (2.9 times north; error is clearly anisotropic) |
| Horizontal RMS | **1.872 m** |
| Horizontal maximum | **3.112 m** |
| Median / p95 / p99 | 1.848 / 2.972 / 3.089 m |

![Figure 1: Static GPS track from the real vehicle](figures/fig1_track.png)

*Figure 1. Static GPS track from the real vehicle (2026-11-25, HGLRC M100 Pro, 5 Hz). The black cross marks the 10 min mean position; the red circle shows receiver-reported accuracy h_acc = 0.71 m (solid line at 3×). The track spans about 5 m, while the reported-accuracy circle is only 0.7 m — the reported value does not describe the actual error at all. Script: `analyze.py`.*

### 3.3 Actual Error vs. Reported Accuracy

| Metric | Value |
|-|-|
| Median / mean of 「error ÷ h_acc」 | **2.62** / 2.41 |
| p95 / maximum | **4.24** / **4.44** |
| Share of samples with error > 1×h_acc | **91.2%** |
| Share of samples with error > 2×h_acc | 62.9% |
| Share of samples with error > 3×h_acc | 25.1% |

Over 10 min, h_acc varied only from 0.701–0.756 m (±4%), while actual error varied from 0.05–3.11 m — the receiver **has no idea how far off it is**.

![Figure 2: Actual error and reported accuracy](figures/fig2_error_time.png)

*Figure 2. Actual horizontal error and receiver-reported accuracy over time. Blue is measured error, red is reported h_acc, and the light-red region is 3×h_acc (the recommended deadband range). Except for the last roughly 100 s, error stays above twice the reported value throughout. Script: `analyze.py`.*

### 3.4 Autocorrelation and Time Structure

| Component | ACF 1/e (not detrended) | ACF 1/e (linear trend removed) | ACF(30 s) | ACF(60 s) | ACF(120 s) |
|-|-|-|-|-|-|
| North | 43.9 s | 27.1 s | 0.55 | 0.24 | 0.07 |
| East | **116.1 s** | 49.4 s | 0.90 | 0.73 | 0.35 |
| Horizontal magnitude | 40.7 s | 41.8 s | 0.56 | 0.04 | −0.48 |

![Figure 3: Error autocorrelation](figures/fig3_autocorr.png)

*Figure 3. Normalized autocorrelation of GPS position error (not detrended). The east component's correlation time is 2.6 times the north component's. Error turns negative after the 1/e crossing, indicating a slow-drift realization in this finite record, not a stationary infinite process. Script: `analyze.py`.*

Allan deviation (overlapping Allan, first-order detrending):

| τ | 1 s | 2 s | 5 s | 10 s | 30 s | 60 s | 120 s |
|-|-|-|-|-|-|-|-|
| North σ_A (m) | 0.0078 | 0.0078 | 0.0078 | 0.0078 | 0.0078 | 0.0078 | 0.0077 |
| East σ_A (m) | 0.0082 | 0.0084 | 0.0084 | 0.0083 | 0.0083 | 0.0083 | 0.0083 |

Results with first- and second-order detrending are nearly identical, showing that **the error across the entire record is a smooth, low-frequency component**: σ_A stays constant for τ = 1…120 s, a feature of flicker-noise (1/f) spectra. Error power is spread across many scales, with no clear high-frequency white-noise floor from 1 s to 120 s. True high-frequency jitter is small: second-order detrending within a 2.1 s window leaves residual standard deviations of only **0.43 cm (north) / 0.48 cm (east)** (`roughness_2s` in `results.json`), consistent with the mean adjacent-sample displacement of 0.011 m.

### 3.5 Drift-Window Relationship (Most Important for the Anchor)

| Window τ | RMS of window-mean position relative to full-record mean | RMS movement of window-mean position within τ | Equivalent rate |
|-|-|-|-|
| 1 s | 1.872 m | 0.049 m | 0.049 m/s |
| 5 s | 1.869 m | 0.197 m | 0.039 m/s |
| 30 s | 1.852 m | 0.768 m | 0.026 m/s |
| 60 s | 1.827 m | 1.158 m | 0.019 m/s |
| 120 s | 1.734 m | 1.743 m | 0.015 m/s |
| 300 s | 1.063 m | 3.274 m | 0.011 m/s |

![Figure 4: Drift-window relationship and Allan deviation](figures/fig4_drift_window.png)

*Figure 4. Left: RMS of window-mean position barely changes with window length (1.7–1.9 m from 1 s to 120 s), showing that averaging over the anchor's time scale does not suppress GPS sway. Right: overlapping Allan deviation (first-order detrending) stays at 0.008 m, leaving only high-frequency jitter. Script: `analyze.py`.*

Sway rate (derivative after smoothing position over 5 s / 30 s): 5 s smoothing RMS **0.041 m/s**, p95 0.076, max 0.150; 30 s smoothing RMS 0.028 m/s, p95 0.050, max 0.071.

### 3.6 Per-Sample Motion and Margin for Jump Detection

| Item | Value |
|-|-|
| Adjacent-sample displacement: mean / p99 / maximum | 0.0113 / 0.0387 / **0.0813** m |
| Peak equivalent rate | 0.37 m/s (including jitter; sway itself is only 0.04 m/s) |
| Jump metric `|d − d_lp|` (5 s low-pass): median / p95 / p99 / maximum | 0.091 / 0.262 / 0.311 / **0.344** m |
| Margin to `jump_m = 1.5 m` | **4.4×** |

The real-vehicle GPS had **no jumps at all** in 10 min (the largest difference between consecutive samples was only 8 cm).

### 3.7 Cold Start (e1)

| Item | Value |
|-|-|
| Samples / duration | 1136 / 239.8 s |
| `fix` distribution | −1: 1; 1: 562; 3: 573 |
| First 3D fix | **118.7 s** |
| h_acc during no-fix period | 4294967.295 (invalid value) |
| sats during no-fix period | −1 or 0 |
| Mean h_acc after fix / minimum sats | 172399 (includes invalid tail segment) / 0 |

All three anchor quality thresholds (`fix ≥ 3`, `hacc ≤ 2.5`, `sats ≥ 7`) correctly mark GPS as unavailable during cold start and hold the correction unchanged.

---

## 4. Assumption-by-Assumption Check

| # | Finding | Evidence | Consequence for the anchor |
|-|-|-|-|
| A1 Bounded, non-growing | **Holds** | Error stays within ±3.1 m over 10 min, with no divergence | Design premise holds |
| A2 h_acc measures error | **Does not hold** | Median error/h_acc 2.62, p95 4.24; h_acc changes only ±4% while error changes by 60× | Deadband (0.71 m) covers only 8.8% of sway samples; anchor follows sway (correlation 0.78, adding 1.15 m RMS false displacement) |
| A3 h_acc ≤ 2.5 m | **Threshold does not activate** (harmless by itself) | Real-vehicle h_acc 0.70–0.76 | It never activates outdoors; indoors or under multipath, h_acc is unreliable, so this threshold offers no protection. Its actual use is to reject the cold-start invalid value 4294967. Conversely, the fallback in `mavlink_twin.py:138-139` (`h_acc == 0` → `eph × 5` = 5.7–6.8 m) exceeds 2.5 m, so the anchor will **remain in `bad_gps` continuously** — confirm that `GPS_RAW_INT.h_acc` has a value before flight |
| A4 sats ≥ 7 | **Threshold does not activate** (harmless by itself) | Real vehicle: 17–19 | Same as above; cold-start sats=0/−1 are correctly rejected. Note that the constraint is on **visible** satellites (`mavlink_twin.py:141`), not satellites used in the fix (`GPS_STATUS` is not parsed anywhere in the repository) |
| A5 fix ≥ 3 | **Holds and is effective** | fix=1 for the first 118.7 s in e1 | Anchor stays inactive during cold start, as intended |
| A6 No jumps / jump detection | **Holds** (detection capability is unverified) | Maximum `|d−d_lp|` 0.344 m, a 4.4× margin; no jumps in 10 min | No false trigger under benign outdoor multipath; cage multipath is unknown. Real-vehicle data cannot verify that it "detects jumps" |
| A7 tau = 60 s is long enough | **Does not hold** | East correlation time 116 s, north 44 s | 60 s is on the same order as the correlation time and cannot suppress slow drift; this is the second reason it "follows sway" |
| A8 gate_m = 1.5 m is sufficient | **Does not hold** | Sway itself is 3.11 m; `|want−c|` often exceeds 1.5 m | Factory settings are blocked (`gated`) 51% of the time, equivalent to no correction for half the run |
| A9 rate_max 0.1 m/s | **Holds** | GPS's own maximum rate is 0.15 m/s (5 s smoothed); optical-flow drift is 0.004 m/s | Normal GPS motion will not trigger the rate limit |
| A10 max_m = 3.0 m | **Borderline** | Measured maximum sway 3.11 m ≈ max_m | If it fully follows sway, the correction reaches the limit; keep it unchanged as the last safety limit |
| A11 stale_s 2.0 s / 5 Hz | **Holds** | Sample interval 0.211 s; the companion requests `GPS_RAW_INT` at exactly 5 Hz (`companion.yaml:119`) | 2 s provides room for 9 samples |
| A12 min_alt 0.5 m | Unrelated to GPS | — | — |
| A13 hacc_floor 0.5 m | **Does not activate** | h_acc 0.70 > 0.5 | No effect |
| A14 ref_s 5 s reference | **Holds** | GPS moves ≤ 0.2 m within 5 s | Reference error ≤ 0.2 m, acceptable |
| A15 Drift and sway are separable | **Does not hold** | GPS motion rate 0.041 m/s (5 s smoothed) is 10 times the optical-flow drift rate to track, 0.004 m/s; time scales overlap | The anchor has no information to distinguish them; this is the root cause of its "limited effectiveness" |
| A16 SITL noise model | **Clearly does not hold** | See Section 6 | The SITL conclusion that "a deadband of 1× reported accuracy is enough" cannot be generalized |
| A17 Unit-test GPS model | **Clearly does not hold** | Same as above (300 s sinusoid with 0.3 m amplitude + 0.1 m white noise) | Unit tests verify algorithm logic, not numerical behavior |

### 4.1 Simulation: Factory Parameters on Real-Vehicle GPS

Replay the real-vehicle GPS record through the repository's actual `ecps_gps_anchor.py` (optical-flow drift 0.004 / −0.003 m/s, 3.0 m free drift over 10 min):

| Scenario | Parameters | Position error RMS / max | Blocked by threshold | Correction magnitude \|c\| RMS | Correlation of c with GPS sway |
|-|-|-|-|-|-|
| Real-vehicle GPS + drift | Factory default | 0.63 / **0.92** m | **51%** | 1.88 m | — |
| Real-vehicle GPS + drift | Recommended (Section 5) | 0.87 / 1.86 m | 52% | 0.97 m | — |
| Real-vehicle GPS, no drift | Factory default | 1.15 / **1.55** m | 46% | 1.15 m | **0.78** |
| Real-vehicle GPS, no drift | Recommended (Section 5) | 0.41 / **0.63** m | 46% | 0.41 m | 0.71 |
| SITL "good GPS" + drift | Factory default | 0.74 / 0.90 m | 0% | 1.09 m | — |
| SITL "good GPS" + drift | Recommended (Section 5) | 1.28 / 1.75 m | 0% | 0.52 m | — |
| SITL "good GPS," no drift | Factory default | 0.084 / 0.20 m | 0% | 0.084 m | — |
| SITL "good GPS," no drift | Recommended (Section 5) | 0.00005 / 0.00015 m | 0% | ≈ 0 | — |

![Figure 5: Anchor simulation](figures/fig5_anchor_sim.png)

*Figure 5. Anchor simulation with real-vehicle GPS and the SITL model. (a) Real-vehicle GPS + 4 mm/s optical-flow drift: without correction, drift reaches 2.9 m in 10 min; both parameter sets reduce it to within 1–2 m. (b) No optical-flow drift: all displacement comes from GPS sway — factory parameters transfer 1.55 m of sway to the hold target; recommended parameters reduce it to 0.63 m, while the SITL model gives only 0.20 m. (c) Correction. Script: `analyze.py`.*

How to read this:

- (b) is direct evidence that the "anchor follows GPS sway": with factory parameters, it moves the target by 1.55 m, correlated 0.78 with GPS sway. The same code moves it only 0.20 m with SITL's "good GPS" — **the difference comes entirely from the GPS noise model, not the algorithm**.
- (a) shows that with real-vehicle GPS, factory parameters happen to reduce position error to 0.92 m (better than 3.0 m of free drift), but this is partly luck: it is `gated` (no correction) half the time and follows sway the other half; the two effects cancel each other.
- Recommended parameters reduce target movement from 1.55 m to 0.63 m, at the cost of increasing the drift cap from 0.92 m to 1.86 m. **At the 10 min scale, the net difference between the two parameter sets is less than 1 m.**

---

## 5. Recommended Parameters

### 5.1 Recommendation First

**With this receiver outdoors, keep `enabled: false`.** Reason: GPS sway (1.87 m RMS / 3.11 m max) is comparable to the optical-flow drift it is meant to cap (3.0 m over 10 min), and reported accuracy is 2.6 times too optimistic. The anchor has no information to separate them. Across 144 parameter combinations, position-error RMS in the drift scenario ranges from 0.35–1.64 m (good combinations differ from factory defaults by less than 0.5 m; the worst differ by more than 1 m). This spread is on the same order as the SITL study's own repeatability (0.3 m median, 3–5 m tail, `experiments/gps_hover_20261123/report.md:130-143`).

### 5.2 If It Must Be Enabled (Change Only Two Values from Factory Defaults)

| Key (in the `gps_anchor:` section of `companion.yaml`) | Factory | **Recommended** | Rationale |
|-|-|-|-|
| `tau_s` | 60.0 | **120.0** | Measured error correlation times: 116 s east, 44 s north. 60 s cannot suppress slow drift; 120 s reduces the first-order filter gain on eastward slow drift from about 0.3 to about 0.15 |
| `dead_k` | 1.0 | **2.0** | Measured median 「error ÷ h_acc」 2.62, p95 4.24. Raises the deadband from 0.71 m to 1.42 m and increases the share of sway samples covered from 8.8% to 37%; in simulation, target movement falls from 1.15 m RMS to 0.41 m RMS |
| `gate_m` | 1.5 | 1.5 (unchanged) | This is the only mechanism that limits target displacement to ~1.5 m. Raising it to 3.0 m lets measured sway drive the correction to the `max_m` limit (3.0 m). The cost is that it is `gated` (holds the correction unchanged) 52% of the time, a normal outcome for a conservative setting |
| `dead_m` | 0.0 | 0.0 (unchanged) | An absolute floor weakens the anchor when GPS is actually good (in the SITL comparison, `dead_m=0.5` worsened the drift cap from 0.90 m to 1.53 m) |
| `max_m` | 3.0 | 3.0 (unchanged) | Last safety limit |
| `jump_m` / `jump_tau_s` | 1.5 / 5.0 | unchanged | Measured jump metric maximum 0.344 m, a 4.4× margin |
| `hacc_max_m` | 2.5 | 2.5 (unchanged) | Does not activate outdoors, but rejects the cold-start invalid value 4294967 |
| `sats_min` | 7 | 7 (unchanged) | Measured 17–19; cold-start 0/−1 are rejected |
| `rate_max_mps` | 0.10 | 0.10 (unchanged) | GPS's own maximum rate is 0.15 m/s |
| `ref_s` | 5.0 | 5.0 (unchanged) | GPS moves ≤ 0.2 m within 5 s |
| `hacc_floor_m` | 0.5 | 0.5 (unchanged) | Measured h_acc is 0.70, so it is not clamped |
| `stale_s` | 2.0 | 2.0 (unchanged) | 5 Hz, with room for 9 samples |
| `min_alt_m` | 0.5 | 0.5 (unchanged) | Unrelated to GPS |

(This review **did not modify any repository code**; the table is only a parameter recommendation. Before writing it to `companion.yaml`, rerun SITL with the new model in Section 6.)

`tau_s` and `dead_k` are in `companion.yaml:111-112`; `gate_m`, `ref_s`, `dead_m`, `jump_tau_s`, `stale_s`, and `hacc_floor_m` are not in yaml, so changing them requires editing the code defaults in `ecps_gps_anchor.py:119-125` (this review recommends leaving them unchanged).

### 5.3 Parameter Sweep (144 Combinations; Criterion = Drift-Scenario RMS + No-Drift-Scenario RMS)

In the table, the first 3 rows are the combinations with the lowest total criterion among all 144; row 4 is the factory default; the last 2 are examples among combinations with a "blocked by threshold" share ≤ 35% (this group has a higher criterion because the anchor is always active).

| tau | gate | dead_k | dead_m | Drift max / RMS | Sway max / RMS | gated | Total |
|-|-|-|-|-|-|-|-|
| 90 | 1.5 | 2.0 | 0.0 | 1.69 / 0.76 | 0.88 / 0.49 | 51% | **1.26** |
| **120** | **1.5** | **2.0** | **0.0** (recommended) | 1.86 / 0.87 | 0.63 / 0.41 | 52% | 1.28 |
| 180 | 1.5 | 2.5 | 0.0 | 2.31 / 1.20 | 0.41 / 0.19 | 52% | 1.40 |
| 60 | 1.5 | 1.0 | 0.0 (factory) | 0.92 / 0.63 | 1.55 / 1.15 | 51% | 1.78 |
| 180 | 3.0 | 4.0 | 0.5 | 1.42 / 0.90 | 1.19 / 0.54 | 0% | 1.44 |
| 120 | 3.0 | 3.0 | 0.0 | 1.02 / 0.65 | 2.53 / 1.24 | 0% | 1.89 |

Notes:

- The top three all use `gate_m = 1.5`. Widening `gate_m` keeps the anchor "active all the time," but also lets it follow sway to the `max_m` limit.
- A wider deadband further reduces sway-induced motion (`dead_k = 2.5` + `tau = 180 s`: sway-induced motion 0.41 m / 0.19 m RMS), but the drift cap worsens to 2.31 m / 1.20 m RMS.
- Adding an absolute floor to the deadband (`dead_m > 0`) makes the anchor nearly inactive when GPS is actually good (low reported accuracy): in the SITL comparison, `dead_m = 0.5` worsened the drift cap from 0.90 m to 1.53 m.
- Across all 144 combinations, position-error RMS in the drift scenario ranges from **0.35–1.64 m** (maximum 0.65–2.87 m); sway-induced motion ranges from 0.19–2.03 m RMS (maximum 0.41–3.00 m). The best combinations differ from factory defaults by less than 0.5 m, while the worst differ by more than 1 m. This spread is on the same order as the SITL study's own repeatability, and **is itself evidence that this approach cannot distinguish signals well enough with real-vehicle GPS**.
- The table comes from a single 10 min recording. Results for the same parameters can differ by more than 0.5 m across segments of the recording, so treat the ranking as a trend, not a conclusion.

### 5.4 Possible Future Improvements (Require Code Changes, Not Parameter Changes; Not Implemented in This Report)

- Do not scale the deadband by h_acc. Instead, use a **measured sway scale** (for example, apply a long-time-constant low-pass filter to d inside the anchor and use its standard deviation as the deadband scale). This handles optimistic reported accuracy and automatically narrows the deadband when GPS is good.
- Combine "jump detection" and the "deadband" into a robust statistic based on the median (a sliding median and MAD of d) to handle both slow drift and jumps.

---

## 6. How to Change the SITL Noise Model

### 6.1 Current Model (`experiments/gps_hover_20261123/gen.py:31-34`)

| Profile | Slow drift (Gauss-Markov) | Fast noise | Reported accuracy | Satellite count |
|-|-|-|-|-|
| Gg good | σ 0.3 m, τ 300 s | σ 0.08 m, τ 5 s | 0.6 m | 16 |
| Gm medium | σ 0.8 m, τ 300 s | σ 0.15 m, τ 5 s | 1.2 m | 12 |
| Gp poor | σ 1.5 m, τ 300 s | σ 0.30 m, τ 5 s | 2.0 m | 8 |

### 6.2 Difference from the Real Vehicle

| Item | SITL | Real vehicle (measured here) | Difference |
|-|-|-|-|
| Horizontal slow-drift magnitude | good 0.3 / medium 0.8 / poor 1.5 m (σ) | **1.87 m RMS, 3.11 m max** | 6.2× Gg, 2.3× Gm, 1.25× Gp |
| Correlation time | 300 s for all profiles | north 44 s / east 116 s | GPS drifts too slowly in SITL, making it look better than reality |
| Anisotropy | Same σ on both axes | East σ is 2.9 times north σ | Current model cannot represent it |
| **Reported accuracy vs. actual error** | Reported value is about 2× **larger** than actual (conservative) | Reported value is 2.6× **smaller** than actual (optimistic) | **Opposite direction** — this directly overturns the SITL conclusion that "deadband = 1× reported accuracy is enough" (`report.md:54,218`) |
| High-frequency jitter | Fast-noise component σ 0.08 m (τ 5 s) | Detrended residual in a 2.1 s window: 0.43–0.48 cm | SITL is about an order of magnitude higher |
| Motion rate | σ/τ ≈ 1.5/300 = 0.005 m/s | 0.041 m/s (5 s smoothed) | SITL is 8× slower, so it masks the "anchor follows sway" problem |

### 6.3 Suggested Changes (Values)

Add a "real-vehicle outdoor" profile (for example, code `Gr`) to replace the current optimistic Gg:

```
# North component σ 0.6 m, τ 44 s; east component σ 1.8 m, τ 116 s; high-frequency jitter σ 0.005 m, τ 5 s
--gps-walk 0.6:44:1.8:116:0.005:5
SIM_GPS1_ACC      = 0.7      # Preserve the property to reproduce: reported value is 2.6× smaller than actual error
SIM_GPS1_NUMSATS  = 18       # Measured 17–19
```

Two related changes:

1. `gh_sim.py:36,71-79` currently uses the same `(σ, τ)` pair for north and east. To reproduce anisotropy, it must accept one parameter pair per axis (change the walk list to `(s_n, tau_n, s_e, tau_e)`, or run twice with different σ values and add the results). This changes the SITL script, not companion code.
2. The unit-test GPS model in `scripts/gps_anchor_test.py:26` (300 s sinusoid with 0.3 m amplitude + 0.1 m white noise) is even more optimistic than SITL. Update it to a 300 s sinusoid with **1.9 m** amplitude + **0.005 m** white noise, or directly replay the real-vehicle error sequence (as this analysis does).

When rerunning `gps_hover_20261123`, focus on two things: first, sensitivity to `dead_k` (with current Gg, "deadband = 1× reported accuracy" completely covers sway; with the new model, dead_k 1/2/3 should produce different results); second, the gain from slow companion correction over pure optical flow during a 15 min hover. Based on these measurements, GPS sway at 1.87 m RMS is already comparable to optical-flow drift, so the expected gain should be smaller than `report.md:162` ("0.65–0.8× with good GPS"), and could even make the poor-GPS + good-optical-flow case worse.

---

## 7. What This Review Did Not Cover

- **Only one 10 min static outdoor recording**. The east component happened to make a large slow drift this time (−2.3 m → +3.1 m over about 350 s); one realization is not enough to fix parameter values. Treat the table in Section 5.3 as a trend only.
- **The "detection" side of jump detection was not verified**: there were no jumps in the 10 min real-vehicle record (maximum adjacent displacement 8 cm). Evidence that it "can absorb a 3 m jump" still comes only from injected SITL tests.
- **Multipath may be worse in flight**: the receiver was stationary on the ground; propellers, airframe, and ground reflections can affect multipath in flight. GPS accuracy reports indoors/in the cage were already judged unreliable in the SITL report (`report.md:223`).
- **The simulated vehicle-following model** reuses the first-order model (τ 0.8 s) and fixed drift rate from `gps_anchor_test.py`; it has no real wind disturbance or optical-flow noise. It is for comparing parameters, not predicting real-vehicle performance.
- **No repository code was changed**. Section 5 contains parameter recommendations only; rerun after updating the SITL model in Section 6 before writing values to `companion.yaml`.

---

## 8. Files

| File | Contents |
|-|-|
| `analyze.py` | Rerunnable analysis script (`python3 analyze.py`); reads `ecps_gps_anchor.py` from the repository without modifying it |
| `results.json` | All values (data source for the tables in this report) |
| `summary.txt` | Human-readable summary |
| `figures/fig1_track.png` | Track scatter + reported-accuracy circle |
| `figures/fig2_error_time.png` | Error time series + reported accuracy |
| `figures/fig3_autocorr.png` | Autocorrelation |
| `figures/fig4_drift_window.png` | Drift-window relationship + Allan deviation |
| `figures/fig5_anchor_sim.png` | Anchor simulation (real-vehicle GPS vs. SITL model, factory vs. recommended parameters) |
