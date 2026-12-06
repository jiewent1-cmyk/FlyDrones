> English translation of [REPORT_zh.md](REPORT_zh.md) (the Chinese version is the original). · [中文版](REPORT_zh.md)

# Re-check after the slew fix: whether the S8 ablation is affected, and hand-designed models versus the RL decoder

> 2026-10-07 · Code: `ecps295-sim` branch, after `8b8eef9` (slew fix) · Platform: ROG Strix G733QR, Gazebo Harmonic 8.15 + ArduPilot Copter-4.7.0 SITL, kernel 6.17.0-23
> Raw results: ROG `~/sim/runs/fx_*`, `~/sim/runs/slewfix/final/`; repository `ecps295/results/slewfix_2026-10-07/`

## Summary

The slew limiter in `SafetyGovernor` used to treat "a negative command returning to 0" as a sign change. A negative command took about 150 ms to reach zero, but a positive command reached zero immediately. Commit `8b8eef9` fixed this defect. All 1,260 flights of S8 ran before the fix.

We re-ran **1,040 closed-loop flights** with the fixed code. All of them meet a whole-run RTF ≥ 0.95. These runs use the same worlds, the same brain random seeds and the same statistical methods as S8.

1. **The slew defect did not change any conclusion of S8.**
   - In paired comparisons of the same condition before and after the fix, the 9 conditions of E1 and the 5 conditions of E2 show no significant change in contacts, success rate or wall hits.
   - After the fix, the direction and significance of each component effect agree with S8.
2. **The RL decoder (tuned with CMA-ES) brought no safety gain in the scenario with the final hardware.**
   - In lowbox (optical flow + Route B), no RL model differs significantly from v4 or v3_2 in contacts per 100 m or in success rate. The values are slightly worse.
3. **The RL gain is limited to its training scenario.**
   - In cage20 + GPS, es2, es3 and wcov2 have significantly fewer contacts per 100 m than v4 (0.5–0.9 versus 3.2).
   - But relative to their starting point v3_2, only near misses drop significantly (es2: 1.97 → 0.75, es3: → 0.94). The drop in contacts is not significant after Holm correction.
4. **In the wall scenario, the minimum clearance of the RL models is about 0.17 m larger (significant).**
   - The escape onset point is exactly the same (0.89 m).
   - The extra margin comes from a longer retreat and a larger saccade turn angle. It is a parameter trade-off, not earlier detection of the wall.
5. **The hypothesis "v4 regresses because its centering field of view is narrow (3 columns)" does not hold.**
   - v4_oc5 and v4 do not differ significantly in any of the three scenarios.
   - In cage20, v4 versus v3_2 is 3.18 versus 2.29 contacts per 100 m. This is not significant and does not reproduce the "about 3 times" reported on the server.

**Conclusion: RL is not the key factor.** The hand-designed components decide safety: without LCb, 50% of runs hit the wall; without Route B, the success rate is only 5%. The effect of RL tuning is an order of magnitude smaller than these. The mainline continues to use v4.

## 1. Experiment design

### 1.1 Phase A: re-check of the key S8 conditions (338 runs)

The condition definitions and command lines are exactly the same as in `gen_ablation.py`. Only the labels have an added `fx_` prefix.

| Experiment | Conditions | Episodes |
|---|---|---|
| E1 cruise (optical flow + Route B, 120 s) | full (v4), −LCb, −LCv, −retreat, −all new cells, −saccade, −efference copy, ladder v3; −Route B | lowbox_s0–19, n = 20 |
| E2 wall approach (20 s) | full, −LCb, −all new cells, −saccade, −efference copy | 4 wall types × 8 seeds, n = 32 |

E3 fault injection tests the watchdog and the flight controller (FC) link-loss failsafe. It is unrelated to slew, so we did not re-run it.

### 1.2 Phase B: hand-designed models and the RL decoder (702 runs)

| Model | Source |
|---|---|
| v4 | The complete S8 system (v3 + LCv → MDN, centering field of view of 3 columns) |
| v4_oc5 | v4, with the centering field of view changed back to 5 columns (`rl/configs/v4_oc5.yaml`) |
| v3_2 | v3, centering field of view of 5 columns; also the starting point of all RL models |
| es2, es3 | v3_2 + 17 decoder parameters tuned by CMA-ES (`rl/configs/v3_2_es2/es3.yaml`) |
| wcov2, wcov4, wcov8 | Warm-started from es3, with coverage weights of 2, 4 and 8 (`rl/configs/b2_wcov*.yaml`) |

The RL session searched the parameters of the RL models in the fast simulator, on the code before the fix. Here we only **re-evaluate** them on the fixed code. We did not search again.

| Scenario | Setup | n |
|---|---|---|
| lowbox | Final hardware configuration: optical flow + ToF + Route B + FC link-loss failsafe, 120 s cruise | 30 worlds (s0–29) |
| cage20 | The RL training and evaluation scenario: 20' cage, GPS, 120 s cruise | 32 brain seeds |
| Wall | Same as E2 | 32 |

### 1.3 Statistics and validity

The statistical methods are the same as in S8 (`ablation_stats.py`):
- pairing by episode;
- Wilcoxon test for continuous metrics, exact McNemar test for binary metrics;
- bootstrap confidence intervals (10,000 resamples);
- Holm correction over all comparisons within the same metric.

The validity criterion is still a whole-run RTF ≥ 0.95. We did not change the criterion.
- On the afternoon of 10-06, the ROG had an external load, and two parallel runs reached an RTF of only about 0.94. All 108 runs from that period are discarded. A later power outage also interrupted the runs.
- From 23:11 we resumed on the idle machine (`scripts/run_resume.sh`). Two parallel runs had an RTF of about 0.97.
- In the end, all 1,040 runs are valid. 6 of them met the criterion after a single-instance re-run.

## 2. Phase A results: effect of the slew defect

### 2.1 Paired comparison of the same condition before and after the fix

| Condition | E1 contacts per 100 m, before → after fix (p) | E1 success rate, before → after fix | E2 minimum clearance m, before → after fix (p) |
|---|---|---|---|
| full (v4) | 0.47 → 0.95 (0.63) | 90% → 85% | 0.68 → 0.63 (**0.009**) |
| −LCb | 4.1 → 10.0 (0.37) | 70% → 50% | 0.10 → 0.10 |
| −all new cells | 11.0 → 9.7 (0.85) | 55% → 55% | 0.11 → 0.13 |
| −saccade | 5.5 → 7.9 (0.38) | 70% → 70% | 0.19 → 0.18 |
| −efference copy | 6.2 → 5.8 (0.62) | 45% → 50% | 0.44 → 0.48 (**0.020**) |
| −LCv | 1.1 → 2.7 (0.30) | 85% → 70% | — |
| −retreat | 0.84 → 1.5 (0.50) | 90% → 90% | — |
| ladder v3 | 0.39 → 2.7 (0.38) | 95% → 85% | — |
| −Route B | 0 → 3.3 (0.25) | 5% → 5% | — |

The p values in the table are all from single comparisons (no correction across conditions).

- The E2 wall-hit rate is exactly the same in all conditions. No difference in escape onset clearance is significant.
- Two differences in minimum clearance are only 4–6 cm. In terms of multiple comparisons, they are marginally significant.

![Contacts, success rate and minimum clearance to the wall for the same conditions before and after the fix](figures/fig1_before_after.png)

*Figure 1. E1 contacts, E1 success rate and E2 minimum clearance (condition means) before and after the slew fix, with the same condition, worlds and seeds. Data: A2_e1_bug.csv, A2_e1_fixed.csv, A2_e2_bug.csv, A2_e2_fixed.csv; script: make_figures.py.*

### 2.2 Component effects after the fix (each condition versus the fixed full, Holm-corrected)

| Removed component | E1 contacts per 100 m (full 0.95) | E1 other | E2 wall hits (full 0%) | E2 minimum clearance (full 0.63 m) |
|---|---|---|---|---|
| LCb | **10.0** (p = 0.039) | success rate 50% | **50%** | **0.10** |
| All new cells | 9.7 (p = 0.068) | stopped above a box **16.5 s** (full 8.7 s) | **47%** | **0.13** |
| Saccadic escape | 7.9 | stopped above a box **17.3 s** | 0% | **0.18** |
| Efference copy | 5.8 | maximum height **0.78 m** (full 0.98 m) | 0% | **0.48** |
| LCv | 2.7 | stopped above a box **25.5 s** | — | — |
| Retreat | 1.5 | stopped above a box **22.4 s** | — | — |
| Route B | 3.3 | success rate **5%**, FC landing **95%**, maximum height **1.39 m** | — | — |
| Ladder v3 | 2.7 | stopped above a box **24.2 s** | — | — |

Bold means p < 0.05.

The directions of these effects all agree with S8. At n = 20, the significance of a few contact metrics is near the threshold. This is fluctuation due to sample size:
- −LCb: p changed from 0.27 to 0.039;
- −efference copy: p changed from 0.008 to 0.21.

The S8 conclusions at n = 50 are not affected.

## 3. Phase B results: hand-designed models and the RL decoder

### 3.1 lowbox (final hardware configuration, n = 30)

| Model | Contacts per 100 m | Success rate | Distance flown m | Coverage | Stopped above a box s |
|---|---|---|---|---|---|
| **v4** | 1.01 | 87% | 18.4 | 0.38 | 9.9 |
| v4_oc5 | 1.70 | 83% | 20.2 | 0.39 | 10.4 |
| v3_2 | 0.91 | 87% | 25.2 | 0.52 | 23.6 |
| es2 | 1.22 | 80% | 24.6 | 0.48 | 21.9 |
| es3 | 1.71 | 80% | 27.2 | 0.47 | 24.6 |
| wcov2 | 2.97 | 77% | 28.0 | 0.54 | 24.3 |
| wcov4 | 2.35 | 67% | 25.9 | 0.52 | 18.8 |
| wcov8 | 1.94 | 87% | 27.9 | 0.54 | 23.0 |

- Contacts and success rate: no model differs significantly from v4 or from v3_2 (p ≥ 0.76 after Holm correction).
- Distance flown and coverage: v3_2 and all RL models are significantly higher than v4.
- Time stopped above a box: for v3_2 and all RL models it is about 2.4 times that of v4, also significant. The reason is that none of them has LCv or retreat.

![Contacts, success rate and time stopped above a box for the eight models in lowbox](figures/fig2_lowbox_models.png)

*Figure 2. Contacts per 100 m, success rate (Wilson 95% interval) and time stopped above a box for the eight models in lowbox (n = 30). Data: B_low_vs_v4.csv; script: make_figures.py.*

### 3.2 cage20 (GPS, the RL training scenario, n = 32)

| Model | Contacts per 100 m | Runs with contact | Near misses per run | Coverage | Distance flown m |
|---|---|---|---|---|---|
| **v4** | 3.18 | 56% | 1.75 | 0.65 | 24.0 |
| v4_oc5 | 2.87 | 44% | 2.03 | 0.65 | 25.1 |
| v3_2 | 2.29 | 34% | 1.97 | 0.66 | 25.5 |
| es2 | **0.51** † | **6%** † | **0.75** † ‡ | 0.65 | 24.6 |
| es3 | **0.94** † | 22% | **0.94** † ‡ | **0.59** ‡ | 26.4 |
| wcov2 | **0.79** † | 22% | 1.13 | 0.64 | 27.6 |
| wcov4 | 1.90 | 38% | 2.06 | 0.63 | 26.4 |
| wcov8 | 1.92 | 47% | 1.47 | 0.64 | 27.6 |

† means significant compared with v4. ‡ means significant compared with v3_2 (p < 0.05 after Holm correction).

- Compared with v3_2, the contact reductions of es2, es3 and wcov2 (−1.3 to −1.8 contacts / 100 m) are not significant after correction, p = 0.09–0.29.
- The coverage of es3 drops significantly by 0.07. This agrees with the "turning around on the spot" that the RL session observed.

![Contacts, share of runs with contact and near misses for the eight models in cage20](figures/fig3_cage20_models.png)

*Figure 3. Contacts per 100 m, share of runs with contact (Wilson 95% interval) and near misses per run for the eight models in cage20 (n = 32). Data: B_cage_vs_v4.csv; script: make_figures.py.*

### 3.3 Wall approach (n = 32)

| Model | Wall hits | Minimum clearance m | Escape onset clearance m | Clearance at end m |
|---|---|---|---|---|
| v4 | 0% | 0.63 | 0.89 | 0.78 |
| v4_oc5 | 0% | 0.66 | 0.89 | 0.81 |
| v3_2 | 0% | 0.65 | 0.88 | 0.77 |
| es2 / es3 / wcov2 / wcov4 / wcov8 | 0% | **0.81–0.82** | 0.89 | **1.40–2.65** |

- The minimum clearance of the RL models is about 0.17–0.19 m larger than that of v4 and v3_2 (p < 10⁻⁴).
- The escape onset point is exactly the same as for v4 and v3_2. This shows that the RL models do not detect the wall earlier.
- The extra margin comes from the saccade parameters: the retreat of the RL models lasts 0.8–1.5 s (v3_2: 0.6 s), and the saccade lasts 2.5–4.0 s (v3_2: 1.5 s). The median turn angle of es3 is about 173°.

![Minimum clearance and escape onset clearance for the eight models in the wall approach](figures/fig4_wall_models.png)

*Figure 4. Minimum clearance and escape onset clearance for the eight models in the wall approach (n = 32) (mean, 95% bootstrap confidence interval, individual runs). Data: B_wall_vs_v4.csv; script: make_figures.py.*

![Coverage versus contacts per 100 m for each model in the two scenarios](figures/fig5_coverage_vs_contacts.png)

*Figure 5. Coverage versus contacts per 100 m for each model in lowbox and cage20 (each point is the mean of one model). Data: B_low_vs_v4.csv, B_cage_vs_v4.csv; script: make_figures.py.*

## 4. Discussion

**What RL did.** CMA-ES tunes 17 parameters of the decoder. It does not touch the connectome. It did find a set of parameters with fewer near misses in cage20 + GPS, mainly through two things:
- a lower saccade threshold: 6 Hz for es2, 2 Hz for es3 and wcov8, 15 Hz for v3_2;
- longer and more complete turns: the saccade lasts 2.5–4.0 s and the retreat 0.8–1.5 s; for v3_2 they are 1.5 s and 0.6 s.

In the wall scenario, this appears as a larger clearance margin.

**Why it does not transfer to lowbox.**
- The main threats in lowbox are low boxes and box stacks, and stopping above a box. Handling them needs the ventral pathway (LCv + retreat), but all RL models are based on v3_2, which has no ventral pathway.
- With optical-flow navigation the position drifts, so the motion statistics differ from those under GPS. The fast-simulator training used GPS.
- In lowbox, the contact values of the RL models are even higher than that of v3_2. This shows that the tuning targets the statistics of the training scenario, not general obstacle avoidance ability.

**Corrections to the RL session's conclusions.**
- "v4 has 3 times the contacts of v3_2 in cage20" did not reproduce: on the ROG it is 3.18 versus 2.29 contacts / 100 m, not significant. v4_oc5 brought no improvement either.
- The fixed v3_2 baseline on the server is 0.25 contacts per run; on the ROG it is 0.59. The two machines differ in Gazebo version (8.10 versus 8.15) and clocking method (simulation clock versus lockstep RTF ≥ 0.95), so cross-platform values cannot be compared directly.

**Recommendations.**
1. The mainline continues to use v4.
2. Keep the S8 report and add this re-check as an appendix.
3. If RL is done later:
   - train on the final hardware configuration (optical flow + Route B + lowbox, starting from v4);
   - add the time stopped above a box and a minimum coverage constraint to the fitness;
   - accept it with the three-scenario protocol of this report.
   - As planned, do this after the real-drone flights succeed.

## 5. Limitations

1. E1 of Phase A has only n = 20. For conditions with small effects, "no significant difference before and after the fix" does not mean "no effect at all". However, the confidence intervals for contacts all include 0, and the directions are not consistent.
2. The RL parameters were searched on the defective code. A new search after the fix could find a different optimum. This report evaluates the existing RL models, not the upper limit of the RL method itself.
3. cage20 has only one world. The differences among the 32 runs come only from the brain random seed.
4. The gap between simulation and reality is the same as in §4 of the S8 report.

## 6. Reproduction

```bash
# ROG，分支 ecps295-sim（8b8eef9 之后）
cd ~/sim/FlyDrones/ecps295
python gen_slewcheck.py ~/sim/runs/slewfix                 # 6 个批次，共 1,040 次
bash scripts/run_resume.sh ~/sim/runs/slewfix 2            # 可续跑：只补跑缺失和 RTF < 0.95 的运行
bash scripts/slew_analysis.sh                              # → ~/sim/runs/slewfix/final/{A1,A2,B}_*.md|csv|json
python slew_summary.py ~/sim/runs/slewfix/final/B_low_vs_v4 contacts_per_100m,success
```
