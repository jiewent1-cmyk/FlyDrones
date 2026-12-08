# MiniFly v5: denser compound eye + retinotopic looming (2026-12-07)

Branch `feat/brain-v5`. Twin only (no Gazebo, no Pi). Held out for the Gazebo acceptance test: lowbox_s50..149, cage20.

## What changed

| part | v4 (unchanged by default) | v5 |
|-|-|-|
| retina input | 192 x 144 -> area resize 96 x 72, box blur r 1 | 192 x 144 as it is, box blur r 2 |
| grid per eye | 6 x 8 (12 x 6 px cells at 96 x 72) | 12 x 16 (12 x 6 px cells at 192 x 144) |
| flow_gain / flow clip | 1.2 / 3 px per frame | 2.0 (design 2.4, see below) / 6 px per frame (new key `vision.flow_clip`) |
| looming | global `loom` / `loom_speed`, one value per eye | + `loom_local` / `loom_speed_local`, 3 x 4 patches per eye (`vision.local`) |
| R1-R6, T4a..d per eye | 96, 48 each | 384, 192 each (p of every R1-R6 / T4 projection x 48/192) |
| LPLC2 / LC4 | global input, uniform output weights | patch k // 2 (LPLC2), k (LC4); output synapse counts x m(row, col), mean 1 |
| brain file / config | minifly_v4.npz / s7_w2map.yaml | minifly_v5.npz / s7_w2map_v5.yaml |

Sizes: v4 982 neurons / 6115 connections; v5 2710 neurons / 6167 connections (input neurons: R1-R6 768, T4a..d
1536, LPLC2 48, LC4 24, haltere 32, LCb 48, LCn 48, LCv 32).

## Calibration (deviations from the design, measured on twin frames)

`results/retina_stats.txt` (`retina_stats.py 4 60`): s7_w2map flights on lowbox_s0..3, every pose re-rendered at
96 x 72 and 192 x 144 and run through both retinas.

* `flow_gain` 2.0, not 2.4. LK at 192 x 144 with blur 2 returns ~1.2-1.3x the v4 pixel flow, not 2x (also on 2x
  supersampled frames, so it is not twin aliasing; a controlled pure shift does give 1.9x up to 4 px). With 2.4 the
  ftb / btf / up / down means were 0.74-0.87 of v4; with 2.0: ftb 1.00, btf 0.84, up 0.92, down 0.88 (corr 0.91-0.94).
* `_expansion` needs no rescale: global loom on-fraction 0.026 (v5) vs 0.027 (v4 on the same frames), corr 0.88.
* `ecps_blank.energy_thr` 1.2e-4, not 2e-4 / 4: scaling alone gave 0.42x v4's textureless share (finer detail is
  resolved at 192); 1.2e-4 gives 1.01x (2x supersampled frames: ~0.72x).
* `vision.local.floor` 0.10, not 0.04: patch expansion is ~2.7x noisier than the whole-eye fit (p97 0.10 vs 0.038,
  floor rows the worst). At 0.04 a patch was on in 9 % of patch-ticks and some patch in 70 % of ticks; at 0.10: 3.1 %
  per patch (global loom 2.7 %), some patch in 43 % of ticks.
* `vision.flow_clip` 6 (new key, v4 default 3) and `vision.lk_reg` (new key, default 1e-4, v5 keeps 1e-4).

## Twin smoke (`results/twin_smoke.jsonl`, `twin_smoke.py --report`)

lowbox_s0..15, 90 s, brain seed k, flow_dr(k); shield = deployed S7 map shield + ToF -> LCn; vision = no shield, no ToF
into the brain. Twin renders 96 x 72 for v4 and 192 x 144 for v5 (TWIN_SS 1).

| arm | contacts (runs) | near misses | shield clamp ticks | coverage | saccades (DNp03-triggered) | false alarms/min |
|-|-|-|-|-|-|-|
| v4 shield | 0 (0) | 0 | 306 | 0.337 | 105 (31) | 3.46 |
| v5 shield | 0 (0) | 0 | 603 | 0.297 | 116 (43) | 3.75 |
| v4 vision | 2 (2) | 3 | - | 0.346 | 110 (31) | 3.21 |
| v5 vision | 5 (2) | 7 | - | 0.311 | 114 (45) | 3.46 |

Most saccades in all arms are MDN retreats (ventral ToF), unchanged by v5. v5 vision contacts: lowbox_s4 lb2 (also v4),
lowbox_s9 net_n (4 contact episodes in one run). Brain tick (single process, Mac, `results/tick_timing.jsonl`):
p50 v4 0.62 ms, v5 1.52 ms; retina p50 0.90 ms -> 3.09 ms. Twin episode wall time ~3x.

## Reproduce

    make brains                                    # minifly_v3/v4/v5.npz (gitignored)
    PYTHONPATH=src:ecps295 python3 -m pytest -q tests/test_brain_v5.py
    cd ecps295 && PYTHONPATH=../src:. python3 experiments/brain_v5_20261207/twin_smoke.py --procs 6
    cd ecps295 && PYTHONPATH=../src:. python3 experiments/brain_v5_20261207/twin_smoke.py --report

## Twin ablation (2026-12-07, Mac mini; `tune_ablate.py`, `results/ablate1.jsonl`, `results/ablate1_report.txt`)
One change at a time against v5 (c3383db), lowbox_s0..31, 90 s, shield on and vision only, 384 episodes. Seeds 0..15 of
v4 / v5 reproduce `twin_smoke.jsonl` exactly (64 of 64 records, Mac vs Mac mini). Shield on: 0 contacts in every arm;
shield clamp ticks v4 2199, v5 1630 (the 16-world "doubling" of twin_smoke was small-sample noise: clamps come from a
few hard worlds). Vision only, contact runs / contacts: v4 4 / 6, v5 6 / 10, v5 global looming 4 / 9, near gain 2.0
4 / 7, local floor 0.14 5 / 20 (worse: later looming), bottom-row weight 0.4 5 / 9. No arm clearly better than v5:
v5 goes to Gazebo unchanged, with the global-looming control v5g (`my_minifly.py v5g`).

## Gazebo validation (ROG): `PREREG.md`, `make_configs.py` (v5, v5g, s7_w2map_v5g, ToF-range variants), `gen_queues.py`
