> English translation of [report.md](report.md) (the Chinese version is the original). · [中文版](report.md)

# Improving Hover Drift with GPS and a Compass: Simulation Study Report

Date: 2026-11-23
Platform: ArduCopter 4.7.0 SITL (ROG, `~/sim/gps_hover`), 5× speed, 2250 flights total
Hardware context: Matek F405 + MTF-01 optical flow/rangefinder, with an added HGLRC M100 Pro GPS (M10) and QMC5883L compass

## 1. Conclusions

1. **Enable the compass**. Without a compass, heading drifts by about 100° in 15 minutes; with a compass, about 2°. When motor current interferes with the compass (median heading change 8–19°), position offset is not significantly different from that with a normal compass.
2. **Do not let the flight controller fuse GPS position** (`EK3_SRC1_POSXY` stays 0). It works best when GPS is good (maximum offset after 15 minutes: 0.9 m, versus 1.8–3.2 m with optical flow alone), but worst when GPS is poor (4 m, versus 0.7 m with optical flow alone). With a 3 m GPS jump, the aircraft moves 3.6 m; when GPS is lost, all 16 of 16 flights fail to complete the task, with an offset of about 6 m.
3. **Slow correction using GPS on the companion side is safe**: all 80 of 80 3 m jumps were absorbed, jump detection did not trigger falsely in 270 15-minute flights, and the correction remained unchanged when GPS was lost. It was no worse than optical flow alone under any fault.
4. **The benefit of slow correction on the companion is small and not statistically established**. When GPS is good, maximum offset is about 0.6–0.8 times that with optical flow alone; other conditions are broadly similar. It may be worse when optical flow is good and GPS is poor (about 1.0 m versus 0.7 m, p = 0.06).
5. **GPS cannot improve short-term hover accuracy**. In 5 minutes, optical flow itself drifts only 0.5–1.3 m, on the same order as GPS slow drift. GPS caps drift during long hovers. Landmark-based positioning (ArUco) is still needed for centimeter-level accuracy.
6. These values depend on the GPS error model assumed in simulation. The actual slow drift of the M10 on the real aircraft is the biggest uncertainty and needs to be calibrated with a period of stationary GPS logging on the real aircraft.

## 2. Method

### 2.1 Task

Take off in GUIDED to 2 m, then have the companion send position targets at 5 Hz to hold a hover (`SET_POSITION_TARGET_LOCAL_NED`), and land. Wind is 1.5 m/s plus turbulence. Metrics come from simulator ground truth (DataFlash log `SIM2`):

- Maximum offset: maximum horizontal distance from the starting true position during the hover.
- Root mean square offset and offset at the end.
- Heading change: maximum change during the hover in `ATT.Yaw − SIM.Yaw`.

### 2.2 Conditions

| Factor | Values |
|-|-|
| Optical flow noise `SIM_FLOW_RND` | 0.05 / 0.15 / 0.25 (labeled N05 / N15 / N25) |
| GPS quality | Good: slow drift σ 0.3 m, reported accuracy 0.6 m; medium: 0.8 m, 1.2 m; poor: 1.5 m, 2.0 m (labeled Gg / Gm / Gp) |
| GPS error model | Gauss-Markov slow drift (time constant 300 s) plus fast noise (5 s), injected via `SIM_GPS1_GLTCH_X/Y` |

For each repeat number, all configurations use the same heading, wind direction, and GPS error sequence. We use paired Wilcoxon tests between configurations, with “optical flow + compass” as the baseline.

### 2.3 Configurations

| ID | Description |
|-|-|
| F0 | Optical flow only, no compass (current netted-cage configuration) |
| F | Optical flow + compass (baseline) |
| FM2 / FM6 | F, with motor-current interference on the compass (`SIM_MAG_MOT_Y` 2 / 6) |
| G | Flight controller fuses GPS position and velocity |
| GF / FV | G plus optical flow velocity; optical flow plus GPS velocity |
| A05–A40 | Flight controller fuses optical flow velocity + GPS position, `EK3_POSNE_M_NSE` 0.5–4 |
| B020 / B060 / B120 | Flight controller uses optical flow only, with slow correction on the companion, time constants 20 / 60 / 120 s |
| Dkk_ttt | B with a deadband added: deadband = k × reported GPS accuracy, time constant ttt seconds |
| Jkk_ttt | D with GPS jump detection added (1.5 m) |

### 2.4 Slow correction on the companion

d = (EKF position − GPS position) − baseline over the first 5 seconds; this equals optical flow drift plus GPS's own jitter.

- Deadband: no correction when |d| is less than k × reported accuracy; only the excess is pulled back.
- Correction c follows with time constant τ, is rate-limited to 0.1 m/s, clamped to 3 m, and added to the position-hold target.
- When GPS is invalid (fix type < 3, accuracy > 2.5 m, satellites < 7), c is held unchanged.
- Jump detection: when d deviates by more than 1.5 m from its own 5-second low-pass value, classify it as a GPS jump, add the jump amount to the baseline, and hold c unchanged.

### 2.5 Rounds

| Round | Flights | Description |
|-|-|-|
| 1 | 480 | 5-minute hover, all configurations, 5 runs per cell |
| 2 | 660 | 15-minute hover, 10 configurations, 10 runs per cell |
| 3 | 552 | Fault tests (192 flights) + deadband width and time-constant tuning (360 flights) |
| 3b | 372 | Jump-detection version: faults (192 flights) + 15-minute hover (180 flights) |
| 3c | 186 | 1× deadband, τ = 60 s, jump detection: faults (96 flights) + 15-minute hover (90 flights) |

Of 2250 flights, 2234 completed the task; all 16 that did not were configuration G under GPS-loss faults.

## 3. Results

### 3.1 5-minute hover (Round 1, median maximum offset, m, 5 runs per cell)

| Optical flow noise | Optical flow only F | Good GPS | Medium GPS | Poor GPS |
|-|-|-|-|-|
| N05 | 0.47 | 0.52–0.63 | 1.15–1.32 | 2.1–2.5 |
| N15 | 0.77 | 0.64–0.71 | 1.26–1.43 | 2.2–2.5 |
| N25 | 1.29 | 0.64–0.92 | 1.27–1.76 | 2.3–2.5 |

The three GPS columns show the range across configurations that fuse GPS position in the flight controller (G, GF, A05–A40).

![Maximum-offset heatmap for the 5-minute hover in Round 1](figures/fig1_round1_heatmap.png)
*Figure 1. Heatmap of median maximum offset in each cell for the 5-minute hover in Round 1 (rows = configurations, columns = GPS quality, three panels = optical flow noise): offset is mainly determined by GPS quality (good 0.5–0.7 / medium 1.2–1.4 / poor 2.1–2.5 m); F and FV on the optical-flow-only side do not vary with GPS. Data source: results_all.csv; script: make_figures.py.*

- Changing `EK3_POSNE_M_NSE` from 0.5 to 4 made no difference: GPS slow drift has a period of several minutes, and filters shorter than that follow it.
- Fusing GPS velocity (FV) did not help.
- With only 5 runs per cell, the smallest possible p-value is 0.0625. This round is for observing trends only.

### 3.2 15-minute hover (Rounds 2 and 3, median maximum offset, m, 10 runs per cell)

`+` means significantly better than F; `x` means significantly worse than F (paired Wilcoxon, p < 0.05).

| Configuration | N05 good | N05 medium | N05 poor | N15 good | N15 medium | N15 poor | N25 good | N25 medium | N25 poor |
|-|-|-|-|-|-|-|-|-|-|
| F (baseline) | 0.67 | 0.67 | 0.67 | 1.83 | 1.83 | 1.83 | 3.15 | 3.15 | 3.15 |
| G | 0.93 | 2.21x | 3.98x | 0.93+ | 2.18 | 4.12x | 0.91+ | 2.12+ | 3.97 |
| A20 | 0.77 | 1.91x | 3.51x | 0.89+ | 1.93 | 3.53x | 1.01+ | 2.13+ | 3.58 |
| B120 | 0.60 | 1.23x | 1.74x | 1.17 | 1.72 | 2.36 | 2.73 | 2.22+ | 3.22 |
| D05_030 | 0.63 | 1.07x | 2.13x | 1.13+ | 1.51 | 2.21 | 1.24+ | 2.36+ | 2.95 |
| D10_030 | 0.44 | 0.85 | 1.41x | 1.11+ | 1.74 | 1.68 | 1.71+ | 2.23 | 2.49 |
| D10_060 | 0.58 | 0.77 | 0.88 | 1.20+ | 1.55 | 1.66 | 1.95 | 2.17+ | 2.74 |
| D10_120 | 0.48 | 0.77 | 1.02 | 1.23 | 1.61 | 2.06 | 2.07 | 2.52 | 2.23 |
| D15_030 | 0.61 | 0.76 | 1.36 | 1.26 | 1.38 | 1.71 | 1.70 | 2.48 | 2.35 |
| D15_060 | 0.65 | 0.81 | 0.75 | 1.22+ | 2.01 | 1.40 | 1.75+ | 2.33 | 2.38 |
| D20_030 | 0.69 | 1.24 | 0.92x | 1.63 | 1.60 | 1.23 | 2.12 | 2.45 | 2.27 |
| J10_030 | 0.49 | 0.93 | 1.14x | 1.07+ | 1.30 | 1.89 | 1.80 | 1.99 | 2.27 |
| J10_060 | 0.49 | 1.04 | 1.16x | 1.32+ | 1.77 | 1.99 | 1.79 | 2.80 | 2.67 |
| J10_120 | 0.57 | 0.62 | 0.96 | 1.45 | 1.37 | 2.51 | 1.77 | 2.05+ | 3.12 |

![Maximum-offset heatmap for the 15-minute hover](figures/fig2_h15_heatmap.png)
*Figure 2. Heatmap of median maximum offset for 14 configurations × 9 cells in the 15-minute hover (same data as the table above): offset for flight-controller GPS-fusion configurations (G/A20) varies only with GPS quality, while companion slow-correction configurations remain within the envelope set by F and GPS quality in every cell. Data source: results_h15_.csv; script: make_figures.py.*

F does not use GPS, so its data are the same across the three GPS quality levels. The full table (including root mean square offset, offset at the end, and interquartile range) is in `h15_tables.txt` and `pivot.txt`.

Interpretation:

- The offset for configuration G (flight-controller fusion) depends only on GPS quality, not optical flow noise: good 0.9 m, medium 2.2 m, poor 4.0 m.
- Slow correction without a deadband (B120) is significantly worse with medium and poor GPS. Adding a deadband largely eliminates this.
- Both configurations with a 30 s time constant (D10_030, J10_030) are significantly worse in the “good optical flow + poor GPS” cell; the time constant should be at least 60 s.

![Offset versus optical flow noise](figures/fig3_drift_vs_noise.png)
*Figure 3. Median maximum offset versus optical flow noise for five representative configurations (three panels = GPS quality): G is nearly flat (good 0.9 / medium 2.2 / poor 4.0 m, independent of optical flow), F rises linearly with noise, and slow-correction configurations lie between the two. Data source: results_h15_.csv; script: make_figures.py.*

![Per-run distributions for N15](figures/fig4_h15_n15_dists.png)
*Figure 4. Distribution of maximum offset per run for each configuration at optical flow noise N15 (dots n=10, horizontal lines = median): the spread within a configuration cell is about ±0.5 m, larger than the differences between most configurations, consistent with the repeatability finding in Section 3.3. Data source: results_h15_.csv; script: make_figures.py.*

### 3.3 Repeatability and pooled comparison

When no jump occurs, J configurations use exactly the same algorithm as the corresponding D configurations, with the same random sequence, so they can be treated as repeat experiments. Jump detection did not trigger once in 270 15-minute J flights, but the maximum offsets for D and J still differ:

| Time constant | Number of pairs | Median absolute difference | 90th percentile |
|-|-|-|-|
| 30 s | 90 | 0.33 m | 1.80 m |
| 60 s | 90 | 0.31 m | 2.42 m |
| 120 s | 90 | 0.40 m | 1.82 m |

(Note: The 90th percentile is the 82nd value after sorting |D10_τ − J10_τ| for `exc_max` in `results_h15_.csv`, paired by flow/gps/rep, i.e. ⌊0.9n⌋+1. This is `numpy.quantile(x, 0.9, method="higher")`; this calculation is not in the scripts in this directory. With pandas' default linear interpolation, `quantile(0.9)` gives 1.50 / 2.18 / 1.79 m.)

![Distribution of paired differences between D and J](figures/fig5_repeatability.png)
*Figure 5. Distribution of absolute paired differences between D and J under the same conditions for three time constants (90 pairs per cell, orange line = median 0.33/0.31/0.40 m): two runs with identical algorithms and random sequences still differ by about 0.3 m, with tails reaching 3–5 m. Data source: `results_h15_.csv` (D10_* and J10_* paired by repeat number); script: make_figures.py.*

That is, repeated runs under the same conditions differ by about 0.3 m even before comparing configurations (simulation timing is not fully deterministic at 5× speed). Therefore, differences among the D / J configurations in the Section 3.2 table cannot be resolved; we cannot conclude whether 60 s or 120 s is better.

Average the four configurations with a 1× deadband and 60 or 120 s time constants (D10_060, J10_060, D10_120, J10_120) by repeat number, then compare them with F in paired tests:

| Condition | F | Pooled slow correction | Number of wins | p |
|-|-|-|-|-|
| N05 good | 0.67 | 0.55 | 7/10 | 0.19 |
| N05 medium | 0.67 | 0.82 | 4/10 | 0.49 |
| N05 poor | 0.67 | 0.97 | 3/10 | 0.06 |
| N15 good | 1.83 | 1.34 | 6/10 | 0.08 |
| N15 medium | 1.83 | 1.59 | 6/10 | 0.70 |
| N15 poor | 1.83 | 1.93 | 4/10 | 0.38 |
| N25 good | 3.15 | 2.04 | 7/10 | 0.23 |
| N25 medium | 3.15 | 2.65 | 7/10 | 0.28 |
| N25 poor | 3.15 | 3.08 | 3/10 | 1.00 |

![Per-run paired comparison of pooled slow correction and F](figures/fig6_merged_vs_F.png)
*Figure 6. Per-run pairing of four pooled candidate configurations with F by repeat number (blue = F, orange = pooled slow correction, gray lines connect the same repeat; F does not use GPS, so the same F data are repeated in the three GPS columns): no cell consistently favors either side, matching the p > 0.05 values in the table above. Data source: results_h15_.csv; script: make_figures.py.*

No cell is significant. In terms of direction, offset falls to 0.65–0.8× when GPS is good, and rises when GPS is poor and optical flow is good.

### 3.4 Fault tests (N15, medium GPS, 400 s hover, injected at 120 s, median maximum offset, m, 8 runs per cell)

| Fault | F | G | D10_060 | J10_060 |
|-|-|-|-|-|
| None | 1.31 | 1.65 | 1.27 | 1.28 |
| 3 m GPS jump, sustained | 1.37 | 3.60x | 1.47 | 1.01+ |
| 3 m GPS jump, recovery after 60 s | 1.39 | 3.57x | 1.25 | 1.79 |
| GPS loss | 1.98 | 5.86x | 1.39 | 1.09 |
| GPS loss, recovery after 120 s | 1.33 | 6.27x | 1.14 | 1.03 |
| Compass interference (`SIM_MAG_MOT_Y` 6) | 1.43 | 2.10 | 1.14 | 1.32 |

![Per-run distributions in fault tests](figures/fig7_faults.png)
*Figure 7. Maximum offset per run for four configurations under six faults (n=8/cell): only G rises overall under the two GPS-loss faults (16/16 failed to complete); companion slow correction overlaps with F; compass interference has little effect on all four configurations. Data source: results_ft_.csv; script: make_figures.py.*

- All 16 runs of configuration G under GPS loss failed to complete the task, and estimated position jumped by about 1 m. This configuration does not automatically fall back to optical flow (there is no Lua on the F405; a source switch requires the RC transmitter), so this result represents the case where “nobody flips the switch.”
- Under all faults, companion slow correction was not significantly different from F, or was better.
- Jump detection: five J configurations detected all 40 sustained jumps and all 40 jumps followed by recovery (the latter were detected twice, on the jump and on recovery). Of 40 runs where GPS recovered after loss, 8 had one jump detected during recovery. This is conservative handling and did not increase offset.
- Without jump detection, the correction in D10_030 was pulled off course during jumps (up to 1.6 m in one flight): the part outside the deadband intermittently fell within the original 1.5 m threshold and was followed as drift. This is why jump detection was added.

### 3.5 Compass (15 minutes, N05 / N15 / N25, 10 runs per cell)

| Configuration | Median heading change | Maximum offset (m) |
|-|-|-|
| F0 no compass | 92–110° (30–180° per run) | 0.60 / 2.01 / 2.80 |
| F compass | 2.2° (1.8–3.0° per run) | 0.67 / 1.83 / 3.15 |
| FM2 compass interference | 8° (3.6–19° per run) | 0.53 / 1.54 / 3.22 |
| FM6 stronger compass interference | 19° (2.4–90° per run) | 0.68 / 1.73 / 2.41 |

![Heading change and position offset for compass configurations](figures/fig8_compass.png)
*Figure 8. Hover heading change (left, n=30/configuration) and maximum offset (right, grouped by optical flow noise) for four compass configurations: median heading change for F0 without a compass is about 103° (30–180° per run); position-offset distributions for the three configurations with a compass overlap with F0. Data source: results_h15_.csv (F0/F/FM2/FM6); script: make_figures.py.*

Without a compass, position offset is not significantly different from that with a compass (heading drift during hover does not directly become position drift), but 100° of heading drift makes all functions that depend on world coordinates, including waypoints, geofence, and RTL, fail.

## 4. Recommendations

### 4.1 Flight controller parameters (to be written by the user)

- Keep optical flow as the position source: `EK3_SRC1_POSXY 0`, `EK3_SRC1_VELXY 5`. Do not set GPS as the position source.
- Use the compass for heading: `COMPASS_ENABLE 1`, `COMPASS_USE 1`, `EK3_SRC1_YAW 1`. Calibrate the compass on the aircraft and add motor-current compensation (`COMPASS_MOTCT`), because the compass on the GPS module is close to the power wires.
- Set `GPS1_TYPE 1` so the flight controller outputs `GPS_RAW_INT` to the companion. Use GPS only for companion correction and logging.

### 4.2 Companion

The code has been ported to worktree `~/code/FlyDrones-mtf01` (not committed), disabled by default:

| File | Description |
|-|-|
| `ecps295/ecps_gps_anchor.py` | Slow correction + deadband + jump detection; uses landmarks as the reference when landmark positioning is available |
| `ecps295/ecps_pilot.py` | Sends correction through the same path as landmark correction (`pos_offset`) |
| `ecps295/mavlink_twin.py` | Reads `GPS_RAW_INT`; requests this data stream only when enabled |
| `ecps295/deploy/orangepi/companion/ecps_companion.py` | Reads configuration and records state (`ga_dn`, `ga_de`, `ga_state`) |
| `ecps295/deploy/orangepi/config/companion.yaml` | `gps_anchor:` section, `enabled: false` |
| `ecps295/scripts/gps_anchor_test.py` | 12 offline tests, all passed |

Default parameters: deadband 1× reported accuracy, time constant 60 s, jump threshold 1.5 m, rate limit 0.1 m/s, clamp 3 m.

Before enabling:

1. Log GPS while stationary on the real aircraft for 10 minutes (outdoors, at the site). Check the actual slow drift and whether it matches the reported accuracy. If reported accuracy is clearly smaller than actual slow drift, increase the deadband (`dead_k`).
2. Do not enable indoors or in the netted cage: GPS multipath is severe and reported accuracy is unreliable.

### 4.3 Known limitations

- When optical flow drift is faster than about 0.025 m/s (threshold 1.5 m ÷ time constant 60 s), correction stops and holds its value. The worst drift in simulation was about 0.003 m/s.
- Slow GPS offsets below the jump threshold (for example, a 0.1 m/s ramp) are not detected and are followed as drift, up to the 3 m clamp.
- The simulated GPS error is a stationary Gauss-Markov process with constant reported accuracy. Real receiver errors have multipath jumps, and reported accuracy also varies.
- At 5× speed, repeated results under the same conditions differ by about 0.3 m (median); differences smaller than this cannot support a conclusion.

## 5. Files

This directory on the Mac and its counterpart on ROG `~/sim/gps_hover/` have the same contents. ROG also has `runs/` (41 GB, flight logs compressed with gzip).

| File | Description |
|-|-|
| `gps_drift_fix.py` | Slow correction for simulation (same algorithm as the companion version) |
| `gh_sim.py` | Single-flight script |
| `gh_analyze.py` | Computes metrics from DataFlash logs |
| `gen.py`, `batch.py`, `run_one.sh` | Task generation and batch runs |
| `gh_stats.py`, `pivot.py` | Statistical tables |
| `results_all.csv` | Round 1 results (raw logs deleted) |
| `results_h15_.csv`, `h15_tables.txt`, `pivot.txt` | 15-minute results |
| `results_ft_.csv`, `ft_tables.txt` | Fault test results |

Note: The ROG disk filled up halfway through Round 2. The raw flight logs for the 480 Round 1 flights were then deleted (metrics retained). All 226 affected Round 2 flights were rerun.
