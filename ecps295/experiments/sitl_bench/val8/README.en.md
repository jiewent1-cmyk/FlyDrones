> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# V8 — SITL Validation of the Real HeightGuard

This directory uses ArduCopter SITL to validate the behavior of the **real HeightGuard on the companion computer** (`companion/height_guard.py`, commit b3a6691) when the downward-facing rangefinder reports incorrect readings: the monitor switches the height-source group or lands when it detects a mismatch between the rangefinder and barometric altitude.

**Results have been collected**: the summary of 65 runs (12 conditions) is in `results.csv` and `guard_status.csv`. The numbers and figures below are calculated from these two tables by `make_figures.py` (running `python make_figures.py` also prints all numbers cited in this document). The `runs/` directory and each run's `metrics.json` and `hg.log` are not in the repository; `collect.py` aggregates them into these two tables.

## Directory Contents

| File | Purpose (according to the script's own description) |
| --- | --- |
| `hg_loop.py` | Connects to SITL as an independent client through the flight controller's **second MAVLink port**. It requests only three streams: `RANGEFINDER`, `ATTITUDE`, and `SCALED_PRESSURE`. It drives the real `HeightGuard` at 20 Hz, allowing the guard to issue source-group switches and LAND commands. The monitor built into the running task script (`opt2_sim7.py`) is disabled at this time. |
| `opt2_sim7.py` | Flight-controller-side task script: tasks `D1/D2/D3/HOV/SQ` and parameters such as `--alt/--side/--laps/--hold/--settle/--seconds/--thr-auto`; `--fault T:NAME=VAL` changes parameter NAME to VAL T simulation seconds after entering AUTO (repeatable). This directory uses it to inject `SIM_SONAR_POS_Z` rangefinder faults. It prints a JSON summary at the end; the log analysis script provides the metrics. |
| `analyze7.py` | Analyzes one run and produces `metrics.json`: true altitude and maximum deviation from the route, whether the task completed, landing speed, take-off and landing error, ground/air rangefinder statistics and distance ranges, and true-altitude and rangefinder ranges during the fault window. |
| `baro_range_monitor.py` | "Barometer-monitors-rangefinder" consistency monitor (on the companion computer, standard library only): uses barometric altitude to validate the rangefinder. It marks the rangefinder as untrusted if the continuous deviation is too large or if the relative change within 2 s is too large. The caller reports an alert and switches to LAND or the barometric height-source group. |
| `batch.py` | Runs a job list in batches, with up to 4 SITL instances (30..33) in parallel. It skips jobs that already have `metrics.json` by default (`FORCE=1` forces reruns). |
| `run_one.sh` | Runs one job: starts SITL (instances 30..33, ports 6060..6090), writes `overlay.parm`, starts `hg_loop.py`, runs `opt2_sim7.py`, then uses `analyze7.py` to generate `metrics.json`. |
| `mtf01_sitl_rng.parm` | Base parameter file for this batch (used with ArduCopter's default `copter.parm` values as `--defaults`). |
| `jobs_v8.txt` | 65 jobs (12 conditions). |
| `jobs_smoke.txt` | 1 smoke-test job (fault staircase for condition `h`). |
| `collect.py` | Aggregates each run's `metrics.json` and `hg.log` into `results.csv` and `guard_status.csv`. |
| `results.csv` | One row per run (65 rows): scalar fields from `metrics.json` plus a guard summary (`guard_tripped`, `guard_first_trip_log_t`, `guard_reason`, `guard_e_abs_max`, `guard_disarm_log_t`, `guard_cfg`). |
| `guard_status.csv` | Every status line printed by the guard (about 1 Hz): `t`, `active`, `tripped`, `reason`, `e`, `mode`, `rng`. |
| `make_figures.py` | Reads `jobs_v8.txt`, `mtf01_sitl_rng.parm`, `results.csv`, and `guard_status.csv`; generates the figures below and prints the numbers (with no arguments, outputs to `figures/`). |

Each job-list line uses this format:

```
tag|parm|speedup|home_yaw|overlay(K=V,K=V,...)|opt2_sim7.py arguments
```

The `overlay` has fixed values for `EK3_RNG_M_NSE=0.1`, `EK3_HGT_I_GATE=200`, `SURFTRAK_MODE=0`, `FENCE_ALT_MAX=2.5`, `FENCE_RADIUS=4`, `FENCE_MARGIN=0.3`, `SIM_SONAR_RND`, `SIM_FLOW_RND=0.15`, `FLOW_FXSCALER=50`, `SIM_WIND_SPD=1.5`, and `SIM_WIND_TURB=1.0`, as well as a `SIM_WIND_DIR` specific to each job.

## Fault Conditions (All from the `--fault` Arguments in `jobs_v8.txt`)

| Condition | `SIM_SONAR_POS_Z` setpoints (`--fault`) | Notes |
| --- | --- | --- |
| `clean` | No injection | Control group |
| `a` | 3.5 s → 1.5 m, 4.5 s → −0.05 m | Two-step change |
| `c` | 6.0 s → 1.5 m, 9.0 s → −0.05 m | Two-step change |
| `g5` | 6.0 s → 1.9 m, 11.0 s → −0.05 m | Two-step change |
| `gN` | 6.0 s → 1.9 m, then hold | Persistent incorrect reading |
| `h` | 7 steps from 2.5…5.5 s, 0.53 m → 1.93 m | Reading raised step by step |
| `i` | 11 steps from 6…16 s, 0.05 m → 1.05 m | Reading raised step by step |
| `j2` | 6.0 s → −1.55 m, then hold | Reading below ground |
| `k` | 234 steps from 1.7…59.95 s, starting at −0.02 m and climbing to about 1.9 m, then fluctuating slightly | Long staircase |

`d3_gN` / `d3_h` / `d3_k` use exactly the same injections as `gN` / `h` / `k`, but use task `D3` instead of `SQ` (both are square waypoint routes, `--laps 1`). Each condition except `clean` has 5 runs (5 headings); `clean` has 10 runs (2 per heading).

Task altitude is `--alt 2.0` m; geofence `FENCE_ALT_MAX = 2.5` m (matches the job-list overlay and parameter file). Guard configuration (same for all 65 runs, `guard_cfg`): horizontal-error threshold `e_m = 0.7` m, `t_s = 0.5` s, `blind_s = 1.0` s. All 51 tripped runs had reason `level`.

## Results

The table below is calculated from `results.csv` (and `make_figures.py` prints the same rows). "Maximum altitude" is the maximum true altitude for the entire flight, `truth_max_all`; "landing speed" is `touchdown_mps` (the maximum `SIM Hit ground` value in the log); "task completed" is `mission_complete` (the aircraft reached the mission's Land item).

| Condition | Runs | Guard trips | Tasks completed | Median max altitude (m) | Worst max altitude (m) | Median landing speed (m/s) |
| --- | --- | --- | --- | --- | --- | --- |
| `clean` | 10 | 0 | 10 | 2.06 | 2.06 | 0.50 |
| `a` | 5 | 4 | 0 | 2.34 | 3.70 | 0.51 |
| `c` | 5 | 5 | 0 | 2.06 | 2.08 | 0.48 |
| `g5` | 5 | 5 | 0 | 2.06 | 2.08 | 0.46 |
| `gN` | 5 | 5 | 0 | 2.05 | 2.08 | 0.52 |
| `h` | 5 | 5 | 0 | 2.07 | 2.11 | 0.55 |
| `i` | 5 | 2 | 3 | 3.22 | 3.23 | 0.46 |
| `j2` | 5 | 5 | 0 | 2.06 | 2.08 | 0.37 |
| `k` | 5 | 5 | 0 | 2.37 | 2.48 | 0.58 |
| `d3_gN` | 5 | 5 | 0 | 2.14 | 2.16 | 0.54 |
| `d3_h` | 5 | 5 | 0 | 2.06 | 2.09 | 0.54 |
| `d3_k` | 5 | 5 | 0 | 2.22 | 2.66 | 0.57 |

Total: the guard tripped in 51 of 55 fault runs; none of the 10 `clean` runs tripped, and all completed the task (`guard_e_abs_max` was at most 0.139 m).

### Figures

![Timeline of `SIM_SONAR_POS_Z` setpoints for each condition: simulation seconds after entering AUTO on the x-axis, `SIM_SONAR_POS_Z` values written by `--fault` on the y-axis](figures/fig1_fault_schedule.png)

*Figure 1. `SIM_SONAR_POS_Z` setpoint timeline for each condition (x-axis: simulation time in seconds after entering AUTO; y-axis: parameter value in meters written by `--fault`; D3 conditions use the same staircase as SQ conditions, so the lines overlap as dashed lines). This is the planned job list, not measured data. Source: jobs_v8.txt; script: make_figures.py.*

![Horizontal bar chart of guard trips for each condition: clean 0/10, a 4/5, i 2/5, and all others 5/5](figures/fig2_guard_trips.png)

*Figure 2. Number of guard trips by condition (labels after each bar show "trips/runs"). Green: guard tripped in a fault run; green with hatching: guard did not trip in a `clean` run (expected result); orange: guard did not trip in a fault run (1 `a` run and 3 `i` runs). Source: results.csv; script: make_figures.py.*

![True maximum altitude for each run, grouped by condition, with task altitude 2 m and geofence altitude 2.5 m shown](figures/fig3_true_max_height.png)

*Figure 3. True maximum altitude `truth_max_all` for each run (dots: individual runs; black line: condition median; dashed line: task altitude 2.0 m; dotted line: geofence altitude 2.5 m). Green circles: `clean` runs that completed the task / fault runs where the guard tripped; orange diamonds: fault runs where the guard did not trip. SQ tasks are left of the vertical line, D3 tasks are right of it. Source: results.csv; script: make_figures.py.*

![Delay from the first rangefinder parameter change to the first tripped guard status line, grouped by condition](figures/fig4_guard_delay.png)

*Figure 4. Guard trip delay: time of the first status line with `tripped=1` minus the time of the first `SIM_SONAR_POS_Z` change. See the `make_figures.py` header for clock alignment: the offset comes from `guard_disarm_log_t − s1` for the same arm→disarm event (56 runs, range −0.115…0.170 s, median 0.022 s); the median offset is subtracted from all runs. Status lines are about 1 Hz, so this is an **upper bound with about 1 s granularity**. Delay starts at the **first step** in the staircase, not when the reading deviation exceeds the threshold. The 4 runs without a trip have no point. Source: results.csv; script: make_figures.py.*

![Landing speed for each run, grouped by condition](figures/fig5_touchdown_speed.png)

*Figure 5. Landing speed `touchdown_mps` for each run (dots: individual runs; black line: condition median). Colors have the same meaning as in Figure 3. Source: results.csv; script: make_figures.py.*

![Guard horizontal error e over time for one example run per condition, in 12 panels](figures/fig6_guard_e_traces.png)

*Figure 6. Guard horizontal error `e` over time (the first repeat is used as the example for each condition; x-axis: time in seconds since the first rangefinder parameter change, or since arming for `clean`; dotted line: first tripped status line for the example run; dashed lines: ±`e_m` = 0.7 m). In the `a` and `i` panels, orange lines show runs where the guard did not trip (none of the 3 `i` runs tripped; the example `i_r1` is itself one of them). Status lines are about 1 Hz, so brief pulse peaks may be missed. Source: guard_status.csv, results.csv; script: make_figures.py.*

### What the Data Shows

- **Trips**: The guard did not trip in any of the 10 `clean` runs; it tripped in 51 of 55 fault runs. Conditions `c`, `g5`, `gN`, `h`, `j2`, `k`, and all 3 D3 conditions tripped in 5/5 runs; `a` in 4/5; `i` in 2/5 (Figure 2).
- **Delay**: Trip delay for the 51 trips was 0.57…11.37 s, with a median of 1.49 s (upper bound, about 1 s granularity). The two trips in `i` were about 11 s; the median was about 2.6 s for `k` and `D3 k`; and 1.15…1.95 s for the other conditions (Figure 4).
- **Altitude**: True maximum altitude exceeded the 2.5 m geofence in 8 runs: 1 `a` run (the no-trip run `a_r5`), 5 `i` runs (3.16…3.23 m; 2 guard trips and 3 no-trips), and 2 `d3_k` runs (2.52 and 2.66 m; both tripped). Maximum altitude in the other conditions did not exceed 2.16 m for `c`, `g5`, `gN`, `j2`, `d3_gN`, or `d3_h`; it was 2.11 m for `h`, 2.48 m for `k`, and at most 2.42 m for the 4 `a` runs that tripped (Figure 3).
- **Landing speed**: Condition medians ranged from 0.37…0.58 m/s; the single-run maximum was 0.88 m/s (`a_r5` and `g5_r3`) (Figure 5).
- **Runs in `a` and `i` where the guard did not trip** (as shown by `results.csv` and `guard_status.csv`; no cause is inferred below):
  - `a_r5`: The fault pulse lasted about 1 s (`f_dur` = 1.0 s). In the status lines, `e` reached 0.871 m on only one line (1.0 s after the fault), then returned to about 0. After that, the rangefinder reading in the status lines rose from 1.77 m to 3.74 m, and true maximum altitude was 3.70 m (the other 4 `a` runs were 2.32…2.42 m). The mode changed to LAND about 6 s after the fault (`left_auto_at` = 12.7 s); the task was not completed. Landing speed was 0.88 m/s, the highest in `a`.
  - `i_r1`, `i_r2`, `i_r5`: `e` peaked about 10…11 s after the fault, with status-line peaks of 0.709, 0.658, and 0.695 m, respectively, then declined. True maximum altitude was 3.22…3.23 m in these 3 runs, and the task was completed (`mission_complete` = True). They entered LAND mode about 51.3…51.7 s after arming (`left_auto_at`). After entering LAND, `e` fell to −1.06…−0.99 m, but the guard still did not trip (`guard_e_abs_max` of 0.987…1.059 m comes from this period, not the fault period).
  - The `i_r3` and `i_r4` runs in the same condition tripped: before the trip, status-line `e` peaks were 0.730 m and 0.657 m, and they tripped about 11 s after the fault. The 1 Hz `e` peaks do not distinguish the tripped and no-trip `i` runs (0.657 m tripped; 0.709 m did not).
- **Clocks**: Alignment of `guard_first_trip_log_t` with simulation time relies only on the offset estimate above; there is no independent second time source.

### What the Data Does Not Show

- It does not explain why `a_r5` and the 3 `i` runs did not trip, or who triggered LAND in these runs: `results.csv` does not identify the source of LAND, and `msgs` is retained only as a count in the summary table.
- In 4 `g5` runs, `disarmed` = False (`flight_s` ≈ 123 s, final mode LAND, normal landing speed); the table does not explain why. In addition, `guard_disarm_log_t` and `s1` do not match or are missing for several `d3_*` and `k` runs; these runs were not used for clock alignment.
- Delay has only 1 s granularity and starts from the first step; delay after the reading became wrong enough to exceed the threshold is not provided.
- The closed-loop numbers are not compared with those in `../val7/report.md` (the metric definitions on both sides were not checked this time).
- Each condition other than `clean` has only 5 runs (5 headings). The no-trip rates for `a` and `i` (1/5 and 3/5) are counts from these 5 runs, not probability estimates.
