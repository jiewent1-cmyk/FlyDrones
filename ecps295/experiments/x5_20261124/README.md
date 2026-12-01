# x5: five-day Gazebo campaign (2026-11-24 .. 11-28)

Five days of the simulation PC, 24 h a day: 3188 Gazebo flights (ArduPilot SITL 4.7 + Gazebo Harmonic, 3 instances,
0 invalid runs left), plus 252 bypass stress flights (q9) run 11-29 .. 11-30, 1632 fast-twin episodes, two CMA-ES tunings of a classical baseline. Everything here is simulation;
there is no real-flight data. Full report (Chinese): [`report.zh.md`](report.zh.md).

## Results in one table

| Question | Result |
|---|---|
| N5 pre-registered acceptance (`PREREG_q2.md`): final hardware `s7_w2map` (front + rear 8x8 ToF, local 3D map, range shield) on 132 unseen worlds | **Passed**: lowbox 0/100, cage20 0/32 runs with contact; median coverage 0.462, path 21.6 m. Re-run with the geofence fix (q8n): also 0/132 |
| Does ranging + shield matter | Old `v4` (no shield) 10/132 contact runs vs 0/132 (exact McNemar p = 0.002) |
| C3: does the connectome matter, with the shield on | Split. Wiring: every rewired connectome (10 Gazebo seeds, 30 twin seeds) needs more shield interventions than the real one (Gazebo: paired median difference > 0 for 10/10 seeds; twin: rank 1 of 31 by the per-arm median, but only 12 of 31 by the mean, the tick counts are heavy-tailed). LIF dynamics: **no** — the `bypass` arm (no spiking network, a fixed linear map with the same anatomy) beats the intact brain in Gazebo at every speed on shield ticks (0 vs 35 at 0.5) and clearance, and on coverage up to 0.65 (equal at 0.8); the twin does not show this gap |
| Classical optic-flow baseline (control C) | Lowest coverage at every speed with the same shield (0.29 vs 0.49 at cruise 0.5); the CMA-tuned gains only close the gap with more shield work or higher speed |
| N4 stress tests | ToF noise / range / rate and cruise 0.35-0.8: 0 contacts. Two cliffs: uncommanded drift >= 0.04 m/s (0.06: 19/40) and heavy flow noise (4/40) |
| Cause of the cliffs | The **geofence**, not the shield: outside the 2.0 m fence the safety governor zeroed every forward command, including the shield's push away from the rear net |
| Fix (`fence_inward`, `nearest_last` under `struct.shield`, default off; config `minifly/x5_w2map_dc.yaml`) | Drift 0.04 / 0.05 / 0.06: 8 / 10 / 19 -> 0 / 0 / 0 of 40; heavy flow noise 4 -> 0; drift 0 unchanged; front-only airframe at 0.06: 22 -> 5 |
| Is the LIF brain more robust than bypass under stress (q9, added 11-30) | **No.** Paired with the intact runs, bypass is never worse: N5 worlds 0/132 contacts both, clearance +0.04 m, coverage +0.06; flow noise 0.25 / 0.5: contacts 0 / 0 and 4 -> 1 (p = 0.38); drift 0.04 without the fix: 8 -> 0 of 40 (p = 0.008), shield ticks -148. Caveat: bypass spends 2-3x more time above the low boxes (`over_box_s` median 16-20 s vs 7-8 s), so part of its clearance gain may come from flying over instead of around; not yet checked. Tables: `results/q9*_stats.md` |

## Figures

![Control arms with the shield on](figures/fig1_control_arms.png)
*Figure 1. Shield clamp ticks (left) and coverage (right) per control arm, 66 paired worlds, Gazebo 120 s: the intact brain (w2) needs the shield least of the spiking arms; bypass needs it never; rewired connectomes (shf1..10) all sit above w2. Data: runs.csv (q1, q5, qcl, qcl2); script: make_figures.py.*

![Fast-twin wiring-shuffle null distribution](figures/fig2_twin_shuffle_null.png)
*Figure 2. Fast twin, 30 rewired connectomes on 32 worlds: per-arm median clamp ticks and coverage, intact / brainoff / bypass marked. Intact has the fewest clamp ticks by the median (rank 1 of 31), but only rank 12 by the mean. Data: twin.csv (shuffle); script: make_figures.py.*

![Drift cliff and geofence fix](figures/fig3_drift.png)
*Figure 3. Runs with contact (of 40, Clopper-Pearson 95 %) and median minimum clearance against uncompensated drift: the cliff from 0.04 m/s disappears with the geofence fix; keeping position hold only halves it. Data: runs.csv (q3d*, q6*, q7*, q8d*, q8w); script: make_figures.py.*

![Coverage against cruise speed](figures/fig4_speed.png)
*Figure 4. Mean coverage against cruise speed (95 % bootstrap): in Gazebo bypass >= intact > classical at every speed; the fast twin does not reproduce the bypass advantage. Data: runs.csv (q3, q3c, q8s), twin.csv (speed); script: make_figures.py.*

![N4 stress tests](figures/fig5_stress.png)
*Figure 5. Minimum clearance per stress arm, 40 worlds each: ToF noise, range, rate and cruise speed change nothing; heavy optical-flow noise (fl10) gives 4/40 contacts. Data: runs.csv (q3 family); script: make_figures.py.*

![N5 acceptance on unseen worlds](figures/fig6_acceptance.png)
*Figure 6. Minimum clearance on the 132 unseen worlds: w2, w1 and the geofence-fixed w2 (dc) 0/132 contacts, the old v4 without shield 10/132. Data: runs.csv (q2, q8n); script: make_figures.py.*

![300 s flights](figures/fig7_long.png)
*Figure 7. 300 s flights, w2 against w1 on the same 30 worlds and seeds: the rear board cuts shield clamp ticks (median 112 vs 386) at equal coverage. Data: runs.csv (q4); script: make_figures.py.*

## Queues

Each `queues/<q>.txt` is a run matrix (one flight per line: tag, world, `<config>@<arm>`, brain seed, `run_g4.py` options);
`<q>.env` holds the extra environment of that queue. Run order: `queue.list`; timeline: `chain.log`.

| Queue | Runs | What |
|---|---|---|
| q1, q5, qcl, qcl2 | 792 + 330 + 132 + 66 | control arms with the shield on, 66 worlds (lowbox_s0..49 + cage20 x16), 120 s, paired |
| q2 | 396 | N5 acceptance on unseen worlds lowbox_s50..149 + cage20 x32 (w2, w1, v4) |
| q3, q3c, q3f5, q3f10, q3d3, q3d6 | 240 + 120 + 40 x4 | N4 stress: ToF degradation, cruise speed, flow noise (`fl5.parm`, `fl10.parm`), drift 0.03 / 0.06 |
| q4 | 60 | 300 s flights, w2 vs w1 |
| q6d4, q6d5, q6h3, q6h6 | 40 each | drift 0.04 / 0.05; drift with position hold kept (`ECPS_DRIFT_HOLD=1`) |
| q7d0, q7d6, q7f10, q8d4, q8d5 | 40 each | geofence fix at drift 0 / 0.04 / 0.05 / 0.06 and heavy flow noise |
| q8n | 132 | N5 worlds again with the fix |
| q8w | 80 | front-only airframe at drift 0.06, without / with the fix |
| q8s | 320 | speed sweep 0.35-0.8: bypass and classical (CMA seed 2) |
| q9n, q9f5, q9f10, q9d4 | 132 + 40 x3 | bypass stress test (run 2026-11-29 .. 11-30): the `bypass` arm on the q2 N5 worlds and the q3f5 / q3f10 / q6d4 conditions, paired with the intact runs there; original `s7_w2map`, no geofence fix |
| qc0, smk | - | smoke tests |

## Files

| File | What |
|---|---|
| `runs.csv` | one row per Gazebo flight: queue, tag, label, world, seed, options, queue environment, run.json scalars |
| `twin.csv` | one row per fast-twin episode (`twin_sweep.py` modes `shuffle` and `speed`), scalars only |
| `build_tables.py` | rebuilds the two CSVs from `~/sim/runs/<tag>/run.json` and `~/sim/x5` |
| `make_figures.py`, `figures/` | the figures of the report |
| `results/*.md` | paired statistics per queue family (`x5_stats.py`: exact McNemar, Clopper-Pearson, Wilcoxon, bootstrap, Holm) |
| `env.sh`, `chain.sh`, `runq.sh` | flight environment, queue chain (stop file `STOP`), queue runner (resume, validity check RTF < ~0.3 -> FAILED + retry, pruning) |
| `gen_q1.py`, `gen_q23.py` | generators of the q1 / q2 / q3 matrices |
| `x5_stats.py`, `x5_stats_test.py` | statistics script and its tests |
| `twin_sweep.py`, `twin_side.sh` | fast-twin sweeps run next to Gazebo (2 niced processes) |
| `PREREG_q2.md` | N5 acceptance criteria, written before the first q2 run |
| `cma/` | classical-baseline CMA-ES runs (`run_classic.sh`, logs, `x5c_s1`, `x5c_s2`: config, generations, validation, best genome) |

## Code this campaign used (branch `exp/x5` on the sim PC)

- `ecps295/mavlink_twin.py`: `ECPS_DRIFT_MPS` drift injection after the shield; `ECPS_DRIFT_HOLD=1` keeps position hold
  during drift (the hold target slides with the drift).
- `ecps295/scripts/trk/gz_g4_trk.sh`: PYTHONPATH of the worktree, `RUN_TIMEOUT` (300 s flights).
- `ecps295/minifly/x5_*.yaml`: ToF stress configs, classical-baseline configs, `x5_w1map_dc.yaml` (front-only + fix);
  `x5_w2map_dc.yaml` comes with the fix commit.
- Classical controller (arm `classic`): commit d0ae652. Geofence fix: dd597ae.

## Left out on purpose

- Per-run directories `~/sim/runs/x5*__*` (logs, run.csv traces, dataflash logs) and the `matrix_<q>.log` result lines:
  `runs.csv` carries their scalars.
- The 100 generated worlds `gazebo/worlds/ecps295_lowbox_s50..149*` (about 28 MB): rebuild them with
  `LOWBOX_N=150 python ecps295/gazebo/make_quad.py` (checked: lowbox_s50 comes out byte-identical).
- The per-run statistics CSVs of `x5_stats.py` (`results/*_stats.csv`, up to 450 kB): `x5_stats.py` rebuilds them.
- CMA-ES state `es.pkl` and episode logs.
- Runtime files of the queue runner (`*.todo`, `*.failed`, `*.retry`, `*.done`, `out_*.txt`).
