> English translation of [README.md](README.md) (the Chinese version is the original). · [中文版](README.md)

# ecps295/rl: optimizing the MiniFly decoder with CMA-ES, with the matching fast simulator, controlled experiments and multi-instance Gazebo evaluation

> Status: 2026-10-07. A0, A2, A3 and B1 are done; the Gazebo re-test of A1/B2 and A4/B fitness v2 (3 seeds) are in progress (see "To do" at the end).
> For the route and its rationale see `docs/`: `RL_plan_20261004_zh.md` (initial plan), `community_RL_survey_and_roadmap_20261006_zh.md` (survey of community projects and the tailored routes A–F).

This directory only adds files. It does not modify existing modules in `ecps295/`. In GPS mode, the fast simulator run with the current `ecps_pilot / ecps_decoder / ecps_retina` in this repository gives results bit-identical to the 10-04 snapshot used during development (verified).

## 1. Contents

| Path | Purpose |
|---|---|
| `twin.py` | Fast simulator: NED coordinates, fisheye camera aligned with Gazebo (hfov 120°, 12° down-tilt, gamma, tape, floor-mat tape strips, net-line texture, clouds, hanging lamps), sliding collision handled per axis |
| `episode.py` | A single patrol episode, scored the same way as `run_g4.py`; includes trigger metrics (`trigger_metrics.py`) |
| `worlds.py` | Procedural random cages (cage20 is not used in training), 45% with box stacks against the geofence edge; a fixed holdout set of 24 episodes |
| `params.py` | 17 decoder parameters (two sets of bounds, `default` / `wide`), plus 8 extra gains for the bypass arm |
| `cmaes_run.py` | CMA-ES main loop: common random numbers, comparison with v3_2 every generation, holdout evaluation every 5 generations, best chosen on the holdout set; arguments include `--arm`, `--w-cov`, `--x0-yaml` |
| `arms.py` | Control arms: `brainoff`, `shuffle<k>` (Maslov–Sneppen edge swaps, exactly preserving in/out degrees and weight signs), `randread<k>`, `bypass` (bypasses the LIF), `black`, `frozen`, `noloom` |
| `batch.py`, `validate.py`, `compare.py`, `export_arms.py` | Parallel batch runs, cage20 holdout evaluation and statistics, fast simulator vs. Gazebo comparison, export of the best config |
| `trigger_metrics.py` | Trigger metrics (pre-registered 2026-10-06): threat episodes, saccade recall and latency, false alarms per minute, chained trigger rate, slow fraction |
| `stats.py` | A2 paired statistics: exact McNemar (rescued/new), bootstrap 95% CI of the paired difference + Wilcoxon, Holm correction per metric, stratified bootstrap and rank over shuffle instances |
| `gates.py` + `anchors.json` | A3: open-loop sensory gates, closed-loop semantic smoke tests, SHA-256 anchors of fast-simulator results (bit-identical on this machine / Jetson). `python -m rl.gates all` exits with code 1 on failure |
| `b1_empty.py` | B1 empty-arena saccade rate (a world with only the netted cage; every saccade is a false alarm) |
| `server/` | Scripts for running multiple Gazebo instances in parallel on the cloud server: `gz_inst.sh` (ports +10·I, GZ_PARTITION, a separate model copy and shared-memory path per instance), `gz_batch.py`, `simclock.py`, `gz_table.py`, plus the NUMA core-pinning A/B and the queue scripts |
| `configs/` | Best configs of es2, es3, each A1 arm and each B2 point, plus `v4_oc5` (v4 with the central field of view put back to 5 columns). Network weights point to `../../minifly/*.npz`, generated with `python my_minifly.py v3/v4` |
| `results/twin/` | Records of each CMA-ES run: `gens.jsonl`, `val.jsonl`, `best_val.json`, `config.json`, `episodes.jsonl.gz`, `cmaes.log`; `cage20_holdout/` is the fast-simulator 64-seed comparison before and after the slew fix |
| `results/gazebo/gazebo_runs.csv` | One row per Gazebo run on the server: outcome, trigger metrics, median saccade turn angle, whole-run RTF |

The figure below shows one optimization from the starting point to Gazebo acceptance. The fast simulator only screens. Adoption is decided by the paired statistics on Gazebo.

```mermaid
flowchart TD
  X0["起点 x0<br/>v3_2，或 --base / --x0-yaml"]
  W["每代抽 K 个程序化世界<br/>worlds.py episode_set，cage20 不参与训练"]
  ASK["es.ask：popsize 个候选<br/>params.py 解码器参数，z 空间 0..1"]
  RUN["batch.py 并行跑 episode.py + twin.py<br/>候选和参考飞同一批回合，公共随机数"]
  FIT["适应度 F，v1–v6<br/>es.tell，写 gens.jsonl 和 es.pkl"]
  VAL{"每 5 代或最后一代？<br/>--val-every 5"}
  HO["分布均值在 24 回合留出集上评估<br/>更好则写 best_val.json"]
  NEXT{"还有下一代？"}
  EXP["导出留出集最优点<br/>validate.py export / export_arms.py<br/>→ configs/、minifly/*.yaml"]
  GZ["Gazebo 复测<br/>server/gz_batch.py 或 validate.py gazebo<br/>cage20 32 个种子，lowbox 50 个世界"]
  ST["配对统计 stats.py<br/>McNemar、bootstrap CI、Wilcoxon、Holm"]
  GATE{"显著好于参考？"}
  ACC["采用为新配置"]
  KEEP["保留为参数变体或对照"]
  X0 --> W --> ASK --> RUN --> FIT --> VAL
  VAL -->|"是"| HO --> NEXT
  VAL -->|"否"| NEXT
  NEXT -->|"是"| W
  NEXT -->|"否"| EXP --> GZ --> ST --> GATE
  GATE -->|"是"| ACC
  GATE -->|"否"| KEEP
```

*Flow of CMA-ES optimization, fast-simulator evaluation and Gazebo acceptance. Sources: `cmaes_run.py` (`main`), `worlds.py`, `params.py`, `batch.py`,
`episode.py`, `twin.py`, `validate.py`, `export_arms.py`, `server/gz_batch.py`, `stats.py`, and section 3 of this document.*

## 2. Reproducing

```bash
cd ecps295 && python my_minifly.py v3 --out minifly/minifly_v3.npz        # 网络权重（不入库）
export PYTHONPATH=../src:.
python -m rl.episode --config rl/configs/v3_2_es3.yaml --seconds 120      # 单回合（cage20）
python -m rl.cmaes_run --run es_x --gens 30 --k 12 --popsize 12 --seconds 90 --procs 12 --space wide
python -m rl.cmaes_run --run a1_shuffle1 --arm shuffle1 --gens 20 --k 12 --popsize 12 --seconds 90 --procs 12 --space wide
```

The fast simulator is bit-identical on the Jetson AGX Orin (numpy 1.26) and the cloud server (numpy 2.4). Total speed with 12 processes: about 19.5× real time on the Jetson, about 30× real time on the ROG.

**Multiple Gazebo instances (cloud server, no sudo)**: install Gazebo Harmonic 8.10 with conda, apply `sitl/ardupilot_sitl.patch` to ArduPilot Copter-4.7.0, and use ardupilot_gazebo at `082a0fe`.

```bash
bash server/gz_inst.sh <I> ecps295_cage20.sdf <tag> "<run_g4 args>"       # 一个隔离实例
python server/gz_batch.py --slots 12 --seeds 0-31 --prefix fix --arm es3=minifly/v3_2_es3.yaml --arm brainoff=minifly/a1_intact.yaml@brainoff
```

`run_g4.py` on the server has three small changes. All are controlled by environment variables and are off by default, so they are not committed here:

1. Added after `import time`: when `ECPS_SIMCLOCK` is set, run `simclock.install(path)`, which drives `time.*` from the sim time on the Gazebo camera frames. On this machine lockstep only reaches about 0.36× real time, because single-core performance is low and the plugin and SITL need a round trip every 1 ms. With the sim clock, runs with RTF < 1 are equally valid.
2. Load the network with `rl.arms.connectome_for(...)`, and after constructing the Pilot call `rl.arms.install(ARM, ...)`, where `ARM = $ECPS_ARM`.
3. In `gz_camera_drone.py`, the default shared-memory path is changed to `os.environ.get("ECPS_SHM", ...)`; when the new `run_g4.py` supports the `--shm` argument, `gz_inst.sh` passes it directly.

## 3. Results so far

### 3.1 The slew fix (commit 8b8eef9) changed the baseline

`SafetyGovernor` used to treat "a negative value returning to 0" as a sign change and rate-limit it. Gazebo cage20 results after the fix (GPS patrol 120 s, 32 seeds each):

| Version | Runs with contact | Mean contacts | Near misses | Coverage |
|---|---|---|---|---|
| v3_2, with the defect | 10/32 | 0.59 | 1.28 | 0.664 |
| es3, with the defect | 2/32 | 0.06 | 0.66 | 0.612 |
| **v3_2, fixed** | **8/32** | **0.25** | **0.84** | 0.651 |
| **es3, fixed** | **2/32** | **0.12** | **0.81** | 0.627 |

Significance of es3 vs. v3_2 after the fix: runs with contact p = 0.08, number of contacts p = 0.051, near misses p = 0.78, coverage p = 0.17. A considerable part of the significant advantage es3 had before the fix was in fact the part where v3_2 was hurt by the defect.

### 3.2 Why coverage drops (B1)

es3 vs. v3_2 on Gazebo data (before the fix, 32 runs each):

| Metric | v3_2 | es3 |
|---|---|---|
| Mean speed (m/s) | 0.197 | 0.209 |
| Slow fraction | 9.0% | 3.4% |
| False alarms (per minute) | 1.03 | 0.92 |
| Median saccade turn angle | **76°** | **173°** |
| Share of saccades turning >135° | 2% | 99% |
| Fraction of re-entries into already visited cells | 42% | 48% |

es3 did not become slower or more hesitant. Instead, every saccade turns around on the spot and goes back the way it came, so it keeps going back and forth in areas it has already flown, and coverage drops.

### 3.3 Comparison with v4 (the full system of S8) on cage20 with GPS (all with the slew fix)

| Version | Runs with contact | Mean contacts | Near misses | Coverage | Collisions per 100 m |
|---|---|---|---|---|---|
| v3_2 | 8/32 | 0.25 | 0.84 | 0.651 | about 0.98 |
| v4 | 21/32 | 0.91 | 1.94 | 0.653 | about 3.5 |
| es3 | 2/32 | 0.12 | 0.81 | 0.627 | about 0.45 |

**All** contacts of the three versions happen on `stack_low`, the lower box of the box stack at the edge of the netted cage (v3_2 8, v4 29, es3 4).

This result does not contradict S8: S8 measured the contribution of each component inside v4, in the lowbox scene with optical flow plus route B. S8 did not compare against v3_2; and in lowbox, ladder v3 itself was no worse than v4.

My hypothesis: v4 changed the near central field of view from 5 columns back to 3, so it cannot see box corners that it passes at an angle. `configs/v4_oc5.yaml` is used to test this hypothesis; the Gazebo re-test is in progress.

### 3.3b v4_oc5: v4 with the central field of view put back to 5 columns (cage20 GPS, 30 seeds, paired against v3_2)

| Version | Runs with contact | Collisions per 100 m (paired difference from v3_2 [95% CI]) | Contacts on stack_low |
|---|---|---|---|
| v4 | 21/32 | +2.62 [+1.43, +3.85], Holm p = 0.002 | 29 |
| v4_oc5 | 11/30 | +1.17 [−0.26, +2.99], p = 0.23 | 16 |
| es3 | 2/32 | −0.52 [−1.37, +0.52], p = 0.23 | 4 |

Putting the central field of view back to 5 columns almost halves v4's contacts (p = 0.022 vs. v4) with unchanged coverage, so `outer_cols: 3` is one of the main reasons v4 regresses on cage20. The remaining gap may come from the neurons added to the v4 network or from the decoder version. In addition, **under paired tests, the improvement of es3 over v3_2 is not significant** (McNemar rescued 8 / new 2, Holm p = 0.22).

### 3.3c Empty-arena saccade rate (B1, fast simulator, 32 seeds × 60 s, netted cage only)

v3_2 1.38 per minute, es3 1.22, a1_intact 1.19; about 2/3 to 9/10 of the runs make at least one false saccade. This problem is common to all versions, and optimization did not solve it. The efference copy of stage C (raising the looming threshold with speed and turn angle) targets exactly this.

### 3.4 A1 control arms (fast simulator, same protocol, best generation on each holdout set)

All arms start from v3_2 and are optimized in the wide parameter space for 20 generations × 12 candidates × 12 episodes.

| Arm | Best generation | Holdout score F | Fraction of episodes with contact | Coverage |
|---|---|---|---|---|
| intact | 19 | −0.161 | 0.25 | 0.48 |
| bypass | 4 | +0.169 | 0.00 | **0.27** |
| shuffle1 | 4 | −0.122 | 0.29 | 0.53 |
| shuffle2 | 9 | −0.202 | 0.29 | 0.54 |
| shuffle3 | 14 | −0.087 | 0.17 | 0.37 |
| shuffle4 | 19 | −0.040 | 0.25 | 0.53 |
| shuffle5 | 4 | −0.205 | 0.33 | 0.52 |
| randread1 | 9 | +0.249 | 0.00 | **0.10** |
| (v3_2, not optimized) | — | −0.510 | 0.33 | 0.50 |

Preliminarily, after shuffling the wiring and optimizing with the same budget, the results are comparable to the real wiring. The best solutions of bypass and randread are "barely move", which shows that the fitness function allows this degenerate solution; the next round needs a minimum-coverage constraint. The 32-seed re-test on Gazebo is in progress, and the conclusion will be based on that.

### 3.5 B2 coverage-weight sweep (warm start from es3, fast-simulator holdout set)

With w_cov = 2, 4, 8, coverage is 0.58, 0.57, 0.62 (v3_2 is 0.50), and the fraction of episodes with contact is 0.38, 0.21, 0.38 (v3_2 is 0.33). The Gazebo re-test is in progress.

### 3.6 Hardware alignment (from 2026-10-07: stage H, C1, and C0 / C2 under real-drone settings)

The real drone has no GPS. It navigates with the 3901-L0X optical flow + ToF and route B, and the arena has low boxes and a 1.1 m box stack (lowbox). In this setting, the RL decoder selected earlier on GPS cage20 is no better than the hand-tuned one, so both the fast simulator and acceptance were changed to match the real drone.

New code:
- `twin.py`: `nav="flow"` optical-flow estimator (EKF velocity overestimate, terrain lag, random walk; telemetry gives the estimated position), 10 Hz ToF, barometer, `hover_alt`; `flow_dr(seed)` per-episode randomization. Behavior in truth mode is unchanged; anchors are updated and bit-identical on four machines.
- `worlds.py`: `lowbox_world` (`lowproc:<seed>`). `episode.py`: box-crossing time, maximum position error, retreat distance, intervention fraction, correct-direction rate.
- `params.py`: `v4hw` (hard constraints: saccade 1.2–2.0 s, retreat ≤ 0.3 × 0.6 s, refractory period ≤ 3 s, plus ventral parameters) and `v4hw_eff` (adds efference copy a, b, τ, c). `cmaes_run.py`: fitness v3 (costs for retreat and position error, coverage floor 0.35) and v4 (additionally minus 0.1 × false alarms per minute), `--base --nav flow --flow dr --lowbox-frac`.
- `calib_flow.py`: calibration gate of the fast simulator against Gazebo optical-flow results. `hw_arms.py`: pre-screening of control arms under hardware-aligned settings.
- `../ecps_retina.py`: `vision.ecps_efference` (off by default). After a turn, raises the blank (LCb) threshold by c × turn amount; a and b act on the looming threshold.
- Configs: `minifly/v4_eff.yaml` (v4 + c = 0.4, τ = 0.8 s), `h2_s1..3` (the 3 seeds of H2), `h2_s3_eff`, `c4_s1/s3` (bypass), `v4_noback*` / `v4_noretreat` (ablation of the escape structure).

Main conclusions (Gazebo, optical flow + route B, paired on the same machine):
- Contacts on lowbox are almost insensitive to decoder parameters: all 8 models had contact in 9–15 of 50 worlds. 77% of contacts happen during an escape; the median distance at escape onset for those that hit is only 0.06 m, and the drone brushes the box stack from a direction the camera cannot see.
- Fast-simulator calibration: the split-half reliability of Gazebo's own contact ranking is about 0, so reliable metrics are used instead (box crossing, position error, coverage, minimum clearance). The randomized fast simulator passes on s0–29 (ρ 0.64) and fails on the held-out s30–49 (0.36).
- H2 / H3: of the 3 CMA seeds based on v4, h2_s3 passes and serves as the conservative version: minimum clearance on walls and cage20 +0.11–0.13 m (p < 0.001), coverage 0.05–0.12 lower. No candidate significantly reduces lowbox contacts.
- C1: 81% of false saccades in the empty arena come from blank. The blank term lowers empty-arena false alarms from 2.75 to 1.22 per minute (fast simulator), and gets no worse on either Gazebo machine (lowbox total 21 → 15/100, not significant). The default version is changed to v4_eff.
- C0 / C2 (574 runs on the server): for brainoff, runs with contact go cage20 6 → 32/32 and lowbox 10 → 33/50. Contacts per 100 m with the real wiring are better than 5/5 shuffles in both scenes, but the two-level bootstrap CI just includes 0.
- C4 (bypass, same protocol as H2, 8 CMA seeds each): bypass is better than intact. In the independent fast-simulator test, the median number of lowbox runs with contact is 15.5 vs. 32.5 (p = 0.010), and on Gazebo (ROG) 2.5 vs. 10.5 (p = 0.015); per-config ρ between fast simulator and Gazebo = 0.75. The price is more false turns in the empty arena. See [Report 6](../reports/06_connectome_controls_ood.en.md).

### 3.7 Out-of-distribution tests (stage D, from 2026-10-12)

- `twin.py`: `TwinDrone(ood=...)`, `OOD_MODES` = lowlight, notex, halfcam, wind (`OOD_DRIFT = 0.03`), tof, ghost; uses an independent random stream, and with `ood=None` results are bit-identical to before (anchors unchanged).
- `ood.py`: runs exported configs under the same worlds, seeds and randomization as `hw_arms --conds`; `--report --base` gives the seed-level comparison of bypass vs. intact and the change relative to in-distribution.
- `hw_arms.py --conds <name> ...`: tests the exported config `minifly/<name>.yaml` (the arm is read from the first line of the exported file); v4 is added automatically.
- `../gazebo/ood_world.py`: generates notex / ghost versions of the Gazebo worlds. `../run_g4.py` reads `ECPS_ARM` (default intact) and runs the `rl.arms` control arms in Gazebo.
- Conclusion: with textures removed, bypass loses its advantage and intact does not degrade (fast simulator p = 0.001, Gazebo 50 worlds p = 0.001). This is the first result that supports the connectome; in the other modes bypass still leads or the two are comparable.
- Result data: `results/twin/hw/` (CMA runs and `tests.csv.gz`), `results/gazebo/hw_runs.csv`; plotting `../reports/make_figures_hw.py`.

### 3.8 Structural changes and the range-sensor safety shield (stages S1–S5 and N, from 2026-10-13)

- `../ecps_struct.py`: `StructGuard` (configured under `ecps_pilot.struct`, all off by default). S1 no back-off during a saccade; S2 short-term spatial memory (threat points in EKF coordinates, 20 s); S3 side-rear ranging rule; S4 `RangeShield`: each range beam constrains the commanded velocity to v·u ≤ α(d − d_safe), backs away below d_safe, and escapes toward the open side when forward motion has been held down for 1 s.
- `../ecps_retina.py`: S5 `vision.ecps_tof`, feeds ranges within ±60° of the nose into the `near` (LCn) grid. `../ecps_pilot.py` reads `drone.ranges()` every tick and calls the safety shield.
- `twin.py`: `side_ranges()`, `ranges(beams, fov, rate, noise)` (independent random stream). `../mavlink_twin.py`: in Gazebo, ranges are computed from SITL truth + world layout; with `ECPS_TOF_CONE3D=1` they use the full 27° cone (rotating with attitude, including the ground). `../run_g4.py` records safety-shield counts, `tof_cone3d`, `tof_retina`.
- `shield_screen.py`: S4 / S5 screening (configs are defined by overrides, no YAML needed); `diag_contacts.py`: contact-by-contact classification. `cmaes_run.py`: `--shield <config> --fitness v5 --space v4hw_sh` (N3, safety shield in the loop, intervention fraction counted as a cost, search space adds cruise speed and d_safe, α). `batch.py`: with `ECPS_QUIET_PT=1`, no new episodes start between 00:55 and 07:00 Los Angeles time.
- Configs: `minifly/s1_noback`, `s2_mem`, `s2_memw`, `s3_rng`, `s23`, `s12` (fast simulator), `sh5u`, `shfu`, `s5` (Gazebo).
- Conclusion: with 5 single-zone ToF sensors (two at ±25° forward + right, rear, left) plus the safety shield, lowbox runs with contact drop 34/150 → 0/150 in the fast simulator and 11/50 → 0/50 in Gazebo (cone ranging) (p = 0.001), with unchanged coverage; when the readings also go into the brain (s5), Gazebo gives 1/50 and the safety shield intervenes 42% less. The first N3 seed raises its score by flying less and is not adopted. See [Report 7](../reports/07_range_sensing_shield.en.md).
- Result data: `results/twin/n/`, `results/twin/hw/n3s5_s1/`, `results/gazebo/hw_runs.csv` (`msh_*`, `msh3_*`, `ms5_*`, `mb_v4`, `st_*`); plotting `../reports/make_figures_n.py`.

### 3.9 Mushroom-body plasticity (stage E, 2026-10-13, negative)

- `../mb.py`: 300 KCs (k-WTA, 5% active), one MBON (m = mean weight of the active KCs, inhibition only), eligibility trace + phasic dopamine; slows down when m < 1, with optional saccade drive and range input. Bit-identical when g = 1. `mb_life.py`: one life = 30 procedural-world episodes of 90 s; after freezing g, compares against "shuffled g" and v4 on the k_0 test set; `e_screen.sh` runs batches. `episode.py` / `batch.py` pass `mb` through.
- Conclusion: in 6 settings (48 lives), none of the learned g is better than the shuffled g, and contacts do not decrease between the first and second half of training; the reduction in contacts comes from slowing down overall. See [Report 8](../reports/08_mushroom_body.en.md). Result data: `results/twin/mb/`.

## 4. Limitations and caveats

- The fast simulator is pessimistic about contacts: the looming signal is about 25% weaker, so obstacle avoidance triggers late. The fast simulator is only for screening; conclusions are based on Gazebo.
- All Gazebo numbers in this directory come from the cloud server (Gazebo 8.10, with the sim clock), while the ROG runs 8.15 and requires RTF ≥ 0.95. The v3_2 baseline on the server agrees with the ROG: 31% of runs with contact, vs. 40% for 5 seeds on the ROG.
- All results before 8b8eef9 (including S8) were produced with the slew defect.
- Data from the first trial es1 (17 parameters, default space) remain in `~/sim/rl_exp/` on the ROG and are not included here.

## 5. To do

- N1 enlarge the sample: 58 Gazebo runs of s5 on a second brain seed (in progress on the ROG), extend the s5 paired sample to 116 pairs.
- N3 CMA with the safety shield in the loop: sh5u seed (in progress on the Jetson); then make coverage a hard constraint, use ≥ 5 seeds, and run the "bypass + safety shield" control.
- N4 stress tests (worst-layout search, fast simulator with injected altitude fluctuation and optical-flow drift), N5 pre-registered Gazebo acceptance.
- N6 ToF bench (cage net, black boxes, box tops slightly below the sensor) and F safety shield, staged L0–L4 onto the real drone.
