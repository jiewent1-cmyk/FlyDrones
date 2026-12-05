# Real-drone tests · 真机测试

Bench, field and flight tests of the ECPS 295 drone (2S course quadrotor, Matek F405-WMO with ArduCopter 4.7,
Orange Pi Zero 3W companion, MTF-01 optical flow + rangefinder, front + rear VL53L7CX 8×8 ToF, USB camera), from the
first bench day to the first flights of the MiniFly brain on 2026-12-03. Every test day has a Chinese original
(`*.zh.md`) and an English translation (`*.en.md`), its figures, the analysis scripts and the small data files.

ECPS 295 无人机（2S 课程四旋翼、Matek F405-WMO + ArduCopter 4.7、Orange Pi Zero 3W 机载计算机、MTF-01 光流 + 测距、
前后两块 VL53L7CX 8×8 ToF、USB 摄像头）的台架、现场和飞行测试：从第一次台架测试到 2026-12-03 MiniFly 大脑第一次上真机。
每一天都有中文原文（`*.zh.md`）和英文译文（`*.en.md`），以及图、分析脚本和小体积数据。

> **Data in this folder · 本目录的数据.** Included: Pi-side CSV logs of the FC stream, sensor tests, companion
> `system.csv` / `run.json`, figures and scripts. Not included (size or privacy): FC dataflash `.bin` logs, console
> recordings (`fc.tlog`, `ecps.jsonl`, `cam.mp4`), companion `ticks.csv`, and absolute GPS positions (the GPS files
> carry metres from the mean position instead). Paths such as `09_台架测试/...` inside the reports refer to the
> course project folder, not to this repository; scripts that read `.bin` / `tlog` files need those raw logs.
> 收录：Pi 端记录的飞控数据流 CSV、传感器测试、机载程序 `system.csv` / `run.json`、图和脚本。未收录（体积或隐私原因）：
> 飞控 `.bin` 日志、控制台录制（`fc.tlog`、`ecps.jsonl`、`cam.mp4`）、机载程序 `ticks.csv`、GPS 绝对坐标（GPS 文件改为相对
> 平均位置的米数）。报告里 `09_台架测试/...` 这类路径指课程项目文件夹，不在本仓库；读 `.bin` / `tlog` 的脚本需要原始日志。

## Timeline · 时间线

| Date · 日期 | Test · 测试 | Outcome · 结果 | Documents · 文档 |
|---|---|---|---|
| 10-15 / 16 | Orange Pi bench: timing, thermals, SITL link, Gazebo processor-in-the-loop · Orange Pi 台架：实时性、温度、SITL 链路、Gazebo 处理器在环 | 20 Hz loop on the A76 cores, p50 22 ms per tick; SIL output equals the PC · A76 核上 20 Hz，每周期 p50 22 ms；SIL 与 PC 一致 | [EN](../deploy/orangepi/docs/ECPS295_OrangePi部署与性能测试报告_20261015.en.md) · [中文](../deploy/orangepi/docs/ECPS295_OrangePi部署与性能测试报告_20261015.zh.md) · [data](../deploy/orangepi/docs/results/README.md) |
| 10-17 .. 10-21 | Ground console + Pi rig: hand-over, E-stop, target tracking · 地面控制台 + Pi 台架：接管、急停、目标跟踪 | retest on the deployed rig 10-21: 13/13 automatic, 11/11 via the app, tracking 9/9, camera 20 fps · 10-21 部署后复测：自动 13/13、经应用 11/11、跟踪 9/9，相机 20 fps | [console](../deploy/console/README.md) · [tracking](../gazebo/trk_results/README.md) |
| 11-18 | First bench day on the assembled drone · 整机第一次台架测试 | FC parameters before / after, bench tools · 改动前后的飞控参数和台架工具 | [bench_20261118](../experiments/bench_20261118/) · [test plan](../docs/FLIGHT_TEST_PLAN.md) |
| 11-19 | No-GPS AUTO mission rehearsal (SITL); field day cancelled · 无 GPS AUTO 任务预演（SITL）；现场测试取消 | the 3901-L0X rangefinder reads only about 0.24 m in daylight → MTF-01 chosen; SITL sensor studies · 3901-L0X 日光下只测到约 0.24 m → 改用 MTF-01；SITL 传感器研究 | [field1119](../experiments/sitl_bench/field1119/README.md) · [SITL studies](../experiments/sitl_bench/README.md) |
| **11-25** | **Sensor acceptance outdoors, first two flights** · **室外传感器验收，首飞两次** | rangefinder tracks to 1.89 m in sun, compass and arming pass; both flights crash (altitude fence forced LAND, then LOITER pitch oscillation); root cause of ground EKF velocity runaway found · 日光测距到 1.89 m，罗盘、解锁通过；两次飞行都摔机（高度围栏强制 LAND；LOITER 俯仰振荡）；查明地面 EKF 速度跑偏根因 | [work log EN](2026-11-25_first_flights/worklog.en.md) · [中文](2026-11-25_first_flights/worklog.zh.md) · [checklist EN](2026-11-25_first_flights/preflight_checklist.en.md) · [中文](2026-11-25_first_flights/preflight_checklist.zh.md) · [data](2026-11-25_first_flights/data/) |
| 11-26 | Static GPS characterisation (10 min, M100 Pro) vs the GPS anchor's assumptions · 静态 GPS 特性 vs GPS 锚定器假设 | error 1.87 m rms / 3.11 m max, h_acc 2.6× optimistic, correlation time 44–116 s → keep the GPS anchor off outdoors · 误差 1.87 m rms / 最大 3.11 m，h_acc 乐观 2.6 倍，相关时间 44–116 s → 室外不开 GPS 锚定 | [EN](2026-11-26_gps_static/report.en.md) · [中文](2026-11-26_gps_static/report.zh.md) |
| 11-30 | Orange Pi burned on power-up; FC USB self-check; spare Pi; near-ground flow-zero firmware · Pi 上电烧毁、飞控 USB 自检、换备用 Pi、刷近地光流置零固件 | cause: loose Pi ground wire after the 11-25 crash; ground static with the new firmware 0.001 m/s · 原因：11-25 摔机后 Pi 地线松脱；新固件地面静置 0.001 m/s | [EN](2026-11-30_pi_burnout/worklog.en.md) · [中文](2026-11-30_pi_burnout/worklog.zh.md) · [data](2026-11-30_pi_burnout/data/) |
| **12-01 / 02** | **Cage tests S0–S3, companion shadow (B1) and props-off hand-over (B2)** · **网笼测试 S0–S3、机载 shadow（B1）、卸桨接管干跑（B2）** | STABILIZE ok; ground EKF runaway fixed (`GPS1_TYPE 0`); LOITER flip from inverted flow axes fixed (`FLOW_ORIENT_YAW 18000`), re-fly 54.6 s hover ≤ 0.21 m; B1 / B2 pass · STABILIZE 正常；地面 EKF 失控已修；光流反向导致的 LOITER 翻机已修，重飞悬停 54.6 s、偏离 ≤ 0.21 m；B1 / B2 通过 | [work log EN](2026-12-02_cage_loiter/worklog.en.md) · [中文](2026-12-02_cage_loiter/worklog.zh.md) · [improvements EN](2026-12-02_cage_loiter/improvements.en.md) · [中文](2026-12-02_cage_loiter/improvements.zh.md) · [flight data EN](2026-12-02_cage_loiter/flight_data_analysis.en.md) · [中文](2026-12-02_cage_loiter/flight_data_analysis.zh.md) · [plan EN](2026-12-02_cage_loiter/test_plan.en.md) · [中文](2026-12-02_cage_loiter/test_plan.zh.md) |
| **12-03** | **First MiniFly brain flights (B3), 9 flights in the netted cage** · **MiniFly 大脑首次真机飞行（B3），网笼内 9 次飞行** | 9/9 hand-overs, 7.1 min under brain control, 84 m patrol, no deadline miss, console RTL in 17.5 s; 4 upsets: one net strike, then motor M1 lost thrust 3 times (bad signal-wire contact, repaired) · 9 次接管全部成功，大脑控制 7.1 分钟，巡航 84 m，无超时，返航 17.5 s；4 次失控：撞网 1 次，之后 M1 三次失去推力（信号线接触不良，已修） | [run analysis EN](2026-12-03_first_ai_flights/run_analysis.en.md) · [中文](2026-12-03_first_ai_flights/run_analysis.zh.md) · [crash investigation EN](2026-12-03_first_ai_flights/crash_investigation.en.md) · [中文](2026-12-03_first_ai_flights/crash_investigation.zh.md) |

## 2026-12-03: first flights of the MiniFly brain · MiniFly 大脑首次真机飞行

| Item · 项目 | Result · 结果 |
|---|---|
| Hand-over · 接管 | 9 of 9, commands 0.34–0.42 s after the switch to GUIDED, no guard refusal · 9/9，切 GUIDED 后 0.34–0.42 s 开始发指令，无守护拒绝 |
| Time under brain control · 大脑控制时间 | 425 s in 9 segments of 6 flights; patrol about 84 m at a median 0.25 m/s · 6 次飞行 9 段共 425 s；巡航约 84 m，速度中位数 0.25 m/s |
| Real time · 实时性 | about 17,000 ticks of 50 ms, none late; compute p50 27.1 / p95 29.4 / max 33.7 ms · 约 1.7 万个 50 ms 周期无超时；计算 p50 27.1 / p95 29.4 / 最大 33.7 ms |
| Geofence · 围栏 | 29 turn-backs, farthest 1.98 m of the 2.0 m fence (normal segments) · 29 次掉头，正常段最远 1.98 m（围栏 2.0 m） |
| Console RTL · 控制台返航 | 17.5 s: home, land, auto-disarm, 0.12 m from the origin (EKF) · 17.5 s 回家、降落、自动上锁，离原点 0.12 m（EKF） |
| FC LOITER hold · 飞控定点 | position error rms 3–11 cm, altitude 2–3 cm · 位置误差 rms 3–11 cm，高度 2–3 cm |
| Power · 功耗 | hover about 79 W, 165 mAh/min, about 10 min per 2200 mAh pack at 80 % · 悬停约 79 W，165 mAh/min，2200 mAh 按 80 % 约 10 分钟 |
| Upsets · 失控 | 15:25 net strike (net 1.6 m away, fence turn-back starts at 1.65 m, ToF cannot see the thin net); 15:46 / 15:58 / 16:01 motor M1 lost thrust (ESC signal timeout pattern; bad contact of the M1 signal wire at the FC found and repaired that night, not yet flight-verified) · 15:25 撞网（网离起飞点 1.6 m，围栏 1.65 m 才掉头，ToF 看不到细网绳）；15:46 / 15:58 / 16:01 M1 失去推力（符合电调信号超时；当晚发现 M1 信号线与飞控接触不良并修复，尚未飞行验证） |

Brain findings on the real drone (open) · 大脑在真机上的问题（未解决）:

1. The retreat reflex fires with altitude, not obstacles: above 1.05 m the drone retreats about half of the time. The
   ventral cue only accepts ranges below 1.15 m and the baro reads 0.5–0.6 m high in flight. ·
   后退反射由高度而非障碍物触发：1.05 m 以上约一半时间在后退。腹侧线索只接受 1.15 m 以下的测距，且飞行中气压计偏高 0.5–0.6 m。
2. The brain's throttle output is a constant climb; the 1.0 m ceiling holds the height. ·
   大脑油门输出一直是爬升，高度靠 1.0 m 天花板压住。
3. The cage net was not sensed: the ToF ring stayed empty, vision reacted only in the last 0.1–0.2 m. ·
   没有感知到网：ToF 一直为空，视觉只在最后 0.1–0.2 m 有反应。

| | |
|---|---|
| ![Patrol paths](2026-12-03_first_ai_flights/figures/fig4_patrol_paths.png) **Patrol paths under brain control** · 大脑控制下的巡航轨迹 | ![Retreat vs altitude](2026-12-03_first_ai_flights/figures/fig5_retreat_altitude.png) **Retreat rate vs altitude** · 后退比例与高度 |
| ![M1 dropouts](2026-12-03_first_ai_flights/figures/fig1_m1_dropouts.png) **Motor M1 losing thrust (FC log)** · M1 失去推力（飞控日志） | ![Net strike](2026-12-03_first_ai_flights/figures/fig3_net_1525.png) **15:25 net strike (FC log)** · 15:25 撞网（飞控日志） |
| ![Onboard camera before the net strike](2026-12-03_first_ai_flights/figures/cam_1525_net_contact.png) **Onboard camera, 15:25 net contact** · 机载相机：15:25 碰网 | ![Take-off current](2026-12-03_first_ai_flights/figures/fig2_takeoff_current.png) **Current and motor-command sum at every take-off of the day** · 当天每次起飞的电流和电机指令之和 |

Figures: `scripts/make_figures.py` (crash figures) and `scripts/make_figures_run.py` (run figures) from the FC logs and
console recordings. · 图由 `scripts/make_figures.py`（坠机）和 `scripts/make_figures_run.py`（运行数据）从飞控日志和控制台记录生成。

## 2026-12-02: LOITER before and after the flow-orientation fix · 光流方向修正前后的 LOITER

![LOITER fix](2026-12-02_cage_loiter/figures/fig1_loiter_fix.png)

*Left: `FLOW_ORIENT_YAW 0` with the MTF-01 mounted in INAV orientation inverts both flow axes; LOITER runs away and
flips after 5 s. Right: `FLOW_ORIENT_YAW 18000` and `GPS1_TYPE 0`, 54.6 s LOITER hover. Data `data/s3_loiter_20261202.csv`,
`data/s3b_loiter_20261202.csv`; figure `make_figures.py`.*
*左：MTF-01 按 INAV 方向安装时 `FLOW_ORIENT_YAW 0` 使光流两轴反号，LOITER 5 s 后跑飞翻机。右：`FLOW_ORIENT_YAW 18000`、
`GPS1_TYPE 0` 后 LOITER 悬停 54.6 s。*

## 2026-11-26: static GPS · 静态 GPS

![GPS track](2026-11-26_gps_static/figures/fig1_track.png)

*10 min static GPS track, metres from the mean position (labels in Chinese). `analyze.py` rebuilds all figures and
`results.json` from `../2026-11-25_first_flights/data/e3_gps_static_20261125_145125.csv`.*
*10 分钟静态 GPS 轨迹（相对平均位置，米）。`analyze.py` 从 11-25 的数据重建全部图和 `results.json`。*

## Lessons and fixes · 经验与修正

| Problem · 问题 | Found · 发现 | Fix · 处理 |
|---|---|---|
| Fences and failsafes switch the FC out of **any** mode, STABILIZE too · 围栏和失控保护会把飞控从任何模式切走 | 11-25 flight 1 | fence set to altitude only, then switched off; the pilot takes control back by moving SB away and back, never to GUIDED · 围栏改为只限高，随后关闭；飞手把 SB 拨离再拨回抢回控制，不拨到 GUIDED |
| Disarming above 0.5 m drops the drone · 0.5 m 以上上锁会坠机 | 11-25 flight 2 | land in STABILIZE first, then disarm · 先 STABILIZE 降落再上锁 |
| Ground EKF velocity runs away: flow sensor below its focus distance · 地面 EKF 速度跑偏：光流离地低于对焦距离 | 11-25 | firmware zeroes flow near the ground (flashed 11-30) · 固件近地光流置零（11-30 刷入） |
| Loose Pi ground wire burned the Pi · Pi 地线松脱烧毁 Pi | 11-30 | second ground wire (Pi pin 14 → FC GND), latched 5 V + GND plug · 加第二根地线（Pi 14 脚 → 飞控 GND），5 V + GND 改用带卡扣插头 |
| GPS velocity runaway on the ground · 地面 GPS 速度失控 | 12-02 | `GPS1_TYPE 0`: FC on flow + compass only · 飞控只用光流 + 罗盘 |
| MTF-01 flow axes inverted → LOITER flip · MTF-01 光流反向导致翻机 | 12-02 | `FLOW_ORIENT_YAW 18000`, hand check before flight · 起飞前手持检查方向 |
| Weak campus Wi-Fi → console link drops · 校园 Wi-Fi 弱导致控制台断链 | 12-02 / 12-03 | Pi prefers the phone hotspot (`deploy/orangepi/system/`) · Pi 优先连手机热点 |
| Net 1.6 m from take-off, fence 2.0 m · 网距起飞点 1.6 m，围栏 2.0 m | 12-03 | fence radius below the net distance minus margin; the net is invisible to ToF · 围栏半径要小于网距减裕度；ToF 看不到网 |
| Motor M1 signal wire bad contact · M1 信号线接触不良 | 12-03 | repaired; props-off arm cycles and a low hover before the next GUIDED flight · 已修复；下次 GUIDED 前先卸桨多次解锁和低空悬停 |

## Folder layout · 目录结构

```
flight_tests/
  2026-11-25_first_flights/   worklog, preflight_checklist (.zh / .en), data/ (sensor tests, two flight logs)
  2026-11-26_gps_static/      report (.zh / .en), analyze.py, results.json, summary.txt, figures/
  2026-11-30_pi_burnout/      worklog (.zh / .en), data/ (ground static with the flow-gate firmware)
  2026-12-02_cage_loiter/     test_plan, worklog (12-01 .. 12-04), improvements, flight_data_analysis (.zh / .en),
                              make_figures.py, figures/, scripts/, data/ (S1–S3 logs, companion system logs)
  2026-12-03_first_ai_flights/ run_analysis, crash_investigation (.zh / .en), figures/, scripts/, data/companion_logs/
```

The 12-01 work log continues through 12-04 (B3 day, crash analysis, ToF range check, net detection work). ·
12-01 的工作日志一直记到 12-04（B3、坠机分析、ToF 量程、阻拦网识别）。
