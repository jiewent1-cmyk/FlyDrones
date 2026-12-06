# SITL bench studies · SITL 台架研究 (2026-11-19 .. 11-22)

UCI ECPS 295 course project: the fruit-fly connectome model MiniFly is the "brain" of a small 2S quadrotor, flying it through an ArduPilot flight controller without GPS. These bench studies were run before the real flights, to choose the configuration and parameters for optical flow, rangefinder, GPS and visual markers, and to validate the safety monitor. They run in ArduCopter 4.7 SITL on the lab machine (ROG); the `abl` follow-up also uses Gazebo. Paths in the scripts point to `/home/jacky/sim/...`.

UCI ECPS 295 课程项目：果蝇连接组模型 MiniFly 当“大脑”，经 ArduPilot 飞控控制一架 2S 小四旋翼，无 GPS。这些台架研究在真机试飞前做，用来选光流、测距、GPS、视觉标记的配置和参数，并验证安全监视器。仿真环境是 ArduCopter 4.7 SITL（ROG 实验机）；`abl` 的续篇还用了 Gazebo。脚本里的路径指向 `/home/jacky/sim/...`。

Later studies correct some earlier conclusions (see `opt_flow2` §4). Reports are in Chinese unless marked EN. · 后面的研究修正了前面的部分结论（见 `opt_flow2` 第四节）。除标 EN 外，报告为中文。

| Study · 研究 | Date · 日期 | Question · 问题 | Result · 结论 | Report · 报告 |
|---|---|---|---|---|
| `field1119` | 11-19 mission · 任务日期 | Does the no-GPS AUTO field sequence work before the real drone?<br>无 GPS 的 AUTO 现场流程上真机前能否走通？ | 4 runs (r3–r6): AUTO items 1–5 reached in all. With `FENCE_MARGIN` 2 m the LOITER take-off peaked at 0.46 m (r4); with 0.3 m, 0.89–0.90 m.<br>4 次 AUTO 都到达第 1–5 项。`FENCE_MARGIN` 2 m 时 LOITER 起飞最高 0.46 m（r4），0.3 m 时 0.89–0.90 m。 | [README.md](field1119/README.md) |
| `mtf01` | 11-19 | Can MTF-01 flow + range hold position and height, and which height source?<br>MTF-01 光流 + 测距能否定位定高，高度源选哪个？ | Use `EK3_SRC1_POSZ 2`; 2 m / 2 m mission 3/3, tracking RMS 0.065 m. Flow orientation wrong by 90°/180° flies away (6/6).<br>建议 `EK3_SRC1_POSZ 2`；2 m 高 2 m 边长任务 3/3，跟踪 RMS 0.065 m。光流方向装错 90°/180° 会飞走（6/6）。 | [report.md](mtf01/report.md) |
| `opt_flow` | 11-19 | Can EKF tuning cut drift and survive range faults?<br>调 EKF 能否减小漂移、扛住测距故障？ | No drift gain beyond repeat spread. Tighter gates cut EKF height error on up-jumps from 0.357–0.494 to 0.024–0.026 m, but the drone still dropped to the ground. Partly corrected by `opt_flow2`.<br>漂移改善小于重复离散度。收紧门限后上跳故障的 EKF 高度误差从 0.357–0.494 降到 0.024–0.026 m，但飞机仍掉到地面。部分结论被 `opt_flow2` 修正。 | [report.md](opt_flow/report.md) |
| `opt_flow2` | 11-19 | With FC-controlled height, what drives drift and which gates handle range jumps?<br>飞控自己定高时，漂移来自哪里，哪组门限能扛测距跳变？ | Flow noise dominates drift (0.822 vs 0.232 m). Recommends `EK3_RNG_M_NSE 0.1`, `EK3_HGT_I_GATE 200`, `SURFTRAK_MODE 0`. A 5 s fault can still reach 6.95 m (1/3).<br>漂移主要来自光流噪声（0.822 对 0.232 m）。推荐 `EK3_RNG_M_NSE 0.1`、`EK3_HGT_I_GATE 200`、`SURFTRAK_MODE 0`。5 s 故障仍可能冲到 6.95 m（1/3）。 | [report.md](opt_flow2/report.md) |
| `gps_flow` | 11-19 | How should an added GPS + compass be used?<br>加装 GPS + 罗盘后定位架构怎么配？ | RC switch between GPS and flow source sets; use set 2 (flow) in the 6 m cage. Tracking RMS: flow 0.079 m; GPS 0.38 m (good) / 1.06 m (poor).<br>遥控开关切 GPS / 光流源组；6 m 网笼内用源组 2（光流）。跟踪 RMS：光流 0.079 m；GPS 0.38 m（好）/ 1.06 m（差）。 | [report.md](gps_flow/report.md)<br>[checklist.md](gps_flow/checklist.md) |
| `abs_fix` | 11-19 | Can ArUco absolute position remove flow drift?<br>ArUco 绝对位置能否消除光流漂移？ | Recommends ExtNav (`EK3_SRC1_POSXY 6`, no firmware change). Hover max deviation 0.96 → 0.14 m (σ 0.05, always visible); square RMS 0.19 → 0.06 m (four markers).<br>推荐 ExtNav（`EK3_SRC1_POSXY 6`，不改固件）。悬停最大偏离 0.96 → 0.14 m（σ 0.05、始终可见）；四角标记时正方形 RMS 0.19 → 0.06 m。 | [report.md](abs_fix/report.md) |
| `val1` | 11-19 | Full regression of the FINAL parameter set, including failsafes.<br>FINAL 参数整套回归（含失控保护）。 | Square RMS 0.114 m clean, 0.351 m harsh (expected 0.15–0.25). Heartbeat loss alone did not trigger failsafe while RC override continued; cutting both gave LAND after 5.9–6.2 s.<br>正方形 RMS：无扰动 0.114 m，苛刻 0.351 m（预期 0.15–0.25）。RC 覆盖未停时，只丢心跳不触发保护；两者都停则 5.9–6.2 s 后 LAND。 | [report.md](val1/report.md) |
| `val2` | 11-19/20 | Range faults during climb, corner and descent?<br>测距异常发生在起飞、转弯、降落时如何？ | FINAL on 2 m level segments: all ±1.5 m, 1 s / 3 s cases completed. In climb, reading −1.5 m failed 0/3 (true height 3.6–3.7 m).<br>FINAL 在 2 m 平飞段：±1.5 m、1 s / 3 s 全部完成。爬升段读数变小 1.5 m 时 0/3（真值 3.6–3.7 m）。 | [report.md](val2/report.md) |
| `val3` | see report · 见报告 | Does the MAVLink flow / range input path behave as the source says?<br>MAVLink 光流 / 测距接入是否与源码一致？ | OF rate 10.02 / 20.03 / 50.03 / 100.00 Hz for 10–100 Hz sent; timeouts about 0.5 s; sysid 1 and 200 behave the same. Closed-loop part not written up (“待补”).<br>发送 10–100 Hz 时记录 10.02 / 20.03 / 50.03 / 100.00 Hz；超时约 0.5 s；sysid 1 与 200 无差异。闭环部分未写（“待补”）。 | [report.md](val3/report.md) |
| `val4` | 11-20 | Is there a gate setting that handles all range faults?<br>有没有一组测距门限能扛住所有异常？ | No group passed all 6 cases with deviation < 0.5 m. FINAL (200 / 0.1 / 0) failed only the climb −1.5 m, 1 s case (0/3).<br>没有一组 6 格全部完成且偏离 < 0.5 m。FINAL（200 / 0.1 / 0）只在爬升 −1.5 m、1 s 格失败（0/3）。 | [report.md](val4/report.md) |
| `val5` | 11-20 | How does marker position correction fail during a mission?<br>标记位置修正在任务中怎么失效？ | All 95 batch runs completed. Four markers RMS 0.063 vs 0.166 m uncorrected. Delay 100 → 500 ms broke the 0.7 m/s limit (3/5 four-marker, 2/5 single).<br>95 次批量运行全部完成。四角标记 RMS 0.063 m，无修正 0.166 m。延迟 100 → 500 ms 时超过 0.7 m/s（四角 3/5，单标记 2/5）。 | [report.md](val5/report.md) |
| `val6` | 11-20 | Does raising `RNGFND1_MIN` help?<br>提高 `RNGFND1_MIN` 有没有用？ | No: at ≥ 0.10 m the drone cannot arm (`Arm: Need Position Estimate`). 0.01 arms normally.<br>没用：≥ 0.10 m 时无法解锁（`Arm: Need Position Estimate`）。0.01 正常解锁。 | [report.md](val6/report.md) |
| `val7` | see report · 见报告 | Can a barometer-vs-range monitor catch range faults?<br>“气压计监视测距”能否抓住测距故障？ | No setting had zero false alarms (best 20/220, 2.03 per hour); it detected 55/55, median 0.27 s. Case `h`: max height 4.02 → 1.26 m (LAND). A stopped monitor never acts.<br>没有零误报参数组（最好 20/220，2.03 次/小时）；检出 55/55，延迟中位 0.27 s。`h` 格最高高度 4.02 → 1.26 m（LAND）。监视器停掉则无任何动作。 | [report.md](val7/report.md) |
| `val8` | see report · 见报告 | Does the real companion `HeightGuard` work in the loop?<br>真实的机载 `HeightGuard` 接进回路是否有效？ | 65 runs: tripped in 51/55 fault runs, 0/10 clean. 8 runs exceeded the 2.5 m fence.<br>65 次：故障 55 次中跳闸 51 次，`clean` 0/10。8 次超过 2.5 m 围栏。 | [README.md](val8/README.md) |
| `abl` | 11-21 | Which safety layer matters, and how to fix what remains?<br>哪一层保护起作用，剩下的问题怎么治？ | Main: the monitor is the only decisive layer (persistent range faults: unsafe 54–56 → 5–14 of 64); drift after trigger remains. Follow-up: synthetic rangefinder cuts median lateral drift 0.59 → 0.18 m; ported code 0 unsafe in 440 runs, 0/180 false trips.<br>主报告：监视器是唯一起决定作用的一层（持续测距故障 64 次中不安全 54–56 → 5–14）；触发后横移仍在。续篇：合成测距把横移中位从 0.59 降到 0.18 m；移植后的代码 440 次 0 不安全，误触发 0/180。 | [report.md](abl/report.md) · [EN](abl/report.en.md)<br>[report_followup.md](abl/report_followup.md) · [EN](abl/report_followup.en.md) |

Raw run directories (`runs/`) are not in these folders. · 原始运行目录（`runs/`）不在这些文件夹里。

## How the conclusions were used on the real drone · 这些结论怎么用到了真机上

Only what the reports state. These results come from simulation. Later real-flight results are in [flight_tests](../../flight_tests/).

- `field1119`: the rehearsal used `field_sitl.parm`, which holds the real drone's parameters from the 2026-11-18 bench day, to check the field sequence of `auto_mission.py`.
- `abl` follow-up §13: with the rear ToF board broken, the plan was to fly the front-only configuration first; the Gazebo comparison supports this.
- `abl` §8: a hard precondition set in the field stays: after mounting the MTF-01, do a handheld range check to 2.5 m in daylight before fitting props (historical; the MTF-01 was fitted 11-24).
- `abl` §8 and follow-up §17: monitor thresholds are not yet calibrated on real logs and `companion.yaml` keeps `enabled: false`. The changes were ported to the `feat/mtf01-height` worktree (uncommitted when written); synthetic range (`synth`) is off until `RNGFND2_*` is set on the flight controller.
- `gps_flow`, `abs_fix`, `mtf01`: they give parameter files and on-vehicle check steps; mtf01: EK3_SRC1_POSZ 2 adopted on 11-30; gps_flow: not adopted, GPS1_TYPE 0 since 12-02; abs_fix: still unverified on the drone.

只写报告里明确写了的内容。这里的结果都来自仿真；之后的真机飞行结果见 [真机飞行记录](../../flight_tests/)。

- `field1119`：预演用的 `field_sitl.parm` 含 2026-11-18 台架日的真机参数，用来检查 `auto_mission.py` 的现场流程。
- `abl` 续篇第 13 节：后向 ToF 板坏了，安排先用前向配置飞；Gazebo 对比支持这个安排。
- `abl` 第 8 节：现场定下的硬性前置条件不变：MTF-01 装机后先做日光下手持测距检查到 2.5 m，通过才允许装桨。
- `abl` 第 8 节和续篇第 17 节：监视器阈值还没用真机日志标定，`companion.yaml` 保持 `enabled: false`。改动已移植到 `feat/mtf01-height` 工作树（写报告时未提交）；合成测距（`synth`）默认关，要先在飞控上配好 `RNGFND2_*`。
- `gps_flow`、`abs_fix`、`mtf01`：给出了参数文件和上机检查步骤，仍需在真机上验证。
