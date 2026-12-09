# MiniFly v5 Gazebo validation: results (2026-12-08)

All 1112 runs of `PREREG.md` finished on ROG from 2026-12-07 22:20 to 2026-12-08 22:02 (host clock), with code c1ceef6
unchanged (`results/chain.log`). There were 0 invalid runs and 0 repeats. Analysis: `analyze.py`, written to the
PREREG rules. Full output is in `results/v5x_report.txt`. Per-run fields are in `results/v5x_runs.jsonl` (1112 lines).

Note: on lowbox_s75, the `v5` run and the `v5g` run (no range sensing) fell to the floor. They report `sim_s` 0 and
3 and 5 contact episodes. The runner accepted both runs, so they count as contact runs. Removing them does not
change any conclusion.

## Primary 1: no safety regression (shield on): PASS
| | w2 (v4) | w2v5 |
|-|-|-|
| contact runs lowbox / cage20 | 0/100, 0/32 | 0/100, 0/32 (limits 4, 1) |
| lowbox median coverage / path | 0.442 / 21.3 m | 0.442 / 20.95 m (limits 0.35 / 20 m) |
| shield clamp ticks (sum) | 8381 | 8282 |
| brain tick p50 / compute p50 | 0.85 / 7.48 ms | 1.83 / 10.81 ms |

McNemar: 0 discordant pairs, p = 1.

## Primary 2: better vision without range sensing: NOT SUPPORTED (effect in the opposite direction)
| | v4 | v5 | v5g (S0) |
|-|-|-|-|
| contact runs (132) | 15 | 31 | 18 |
| lowbox / cage20 | 10/100, 5/32 | 12/100, 19/32 | 8/100, 10/32 |
| contact episodes | 20 | 63 | 36 |
| median coverage | 0.481 | 0.481 | 0.481 |

v4 to v5: 9 worlds have contact only with v4 and 25 only with v5. The pre-registered one-sided test for "v5
fewer" gives p = 0.9985. In the opposite direction, the two-sided exact p is 0.009. That direction was not
pre-registered, so we report it as an observation. The extra contacts are almost all in cage20. In cage20, v5
also makes more escapes per run (about 8 to 9, against about 6 for v4), and most of its contacts are shallow
(min clearance -0.01 to -0.04 m).

S0 (Holm over 2 tests): v5 to v5g has 23 vs 10 discordant worlds, two-sided p = 0.035 (Holm 0.070). v4 to v5g
gives p = 0.69. With global looming, the v5 eye performs at the v4 level. The per-patch looming pathway is the
likely cause of the cage20 excess. This is a post-hoc hypothesis and is not tested.

## Secondary S1-S3 (shield on, w2 vs w2v5)
| set | contact runs w2 / w2v5 | clamp ticks | lowbox median coverage |
|-|-|-|-|
| S1 ToF 1.2 m (40) | 0 / 0 | 1959 / 2475 | 0.423 / 0.395 |
| S1 ToF 0.8 m (40) | 0 / 0 | 1405 / 2848 | 0.462 / 0.413 |
| S2 cruise 0.8 (40) | 0 / 0 | 2113 / 3056 | 0.472 / 0.490 |
| S2 flow noise fl10 (40) | 3 / 5 | 2544 / 2627 | 0.423 / 0.423 |
| S3 q1 control (66) | 0 / 0 | 3716 / 3795 | 0.462 / 0.423 |

McNemar over contact runs, Holm over the family: every adjusted p = 1. For S2 fl10, discordant worlds are 2 vs 4,
two-sided p = 0.69. S3 clamp ticks, paired Wilcoxon: 53 nonzero differences, median difference +1, p = 0.81.

## Conclusion
v5 is safe behind the shield, but it does not see better. Without range sensing, it contacts obstacles about
twice as often as v4. With short ToF range or higher cruise speed, the shield must clamp v5 more often. Do not
deploy v5 in place of v4. Next, look at the per-patch LPLC2 / LC4 weights in cage20. Any retuning must use
worlds outside N5, because N5 is now spent as a held-out set.
