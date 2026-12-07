<p align="center"><img src="assets/art/hero.jpg" alt="A fruit fly linked to a quadcopter by streams of light" width="100%"></p>

# ECPS 295: a fruit-fly connectome flies a real quadrotor · 果蝇连接组驾驶真实四旋翼

> **UCI ECPS 295 (Fall 2026), branch `ecps295-sim`.** The MiniFly connectome brain flies the 2S course quadrotor
> through ArduPilot without GPS: first in a Gazebo digital twin, since 2026-12-03 on the real drone. Project code and
> documents are in [`ecps295/`](ecps295/README.md); [`src/flydrones/`](src/flydrones/) is the part of
> [FlyDrones](https://github.com/SpikeCalls/FlyDrones) (MIT) the project builds on.
> UCI ECPS 295 课程项目（2026 秋）。MiniFly 连接组大脑经 ArduPilot 无 GPS 驾驶 2S 课程四旋翼：先在 Gazebo 数字孪生中，
> 2026-12-03 起上真机。项目代码和文档在 [`ecps295/`](ecps295/README.md)；[`src/flydrones/`](src/flydrones/) 是项目所依赖的
> 上游 [FlyDrones](https://github.com/SpikeCalls/FlyDrones)（MIT）核心部分。

A spiking model of the fruit-fly visual and descending pathways (MiniFly, from the MaleCNS connectome) runs on an
Orange Pi Zero 3W on the drone. It reads a USB camera and two 8×8 ToF sensors and sends velocity commands to an
ArduPilot flight controller that holds position on optical flow and a rangefinder. A local 3D map and a safety shield
constrain the brain's commands ("the brain decides, the shield constrains"). The work went from a Gazebo twin
(more than 4,400 closed-loop flights in the S8 ablation and the x5 campaign alone) through bench and processor-in-the-loop tests to cage flights.

MiniFly 是基于 MaleCNS 连接组的果蝇视觉和下行通路脉冲网络模型，运行在机上的 Orange Pi Zero 3W。它读 USB 摄像头和两块 8×8
ToF，向 ArduPilot 飞控发送速度指令；飞控用光流和测距仪定点。局部 3D 地图和安全层约束大脑的指令（"大脑负责意图，安全层负责
约束"）。工作从 Gazebo 孪生（仅 S8 消融和 x5 实验就有 4400 多次闭环飞行）经台架和处理器在环测试，走到网笼真机飞行。

| | Simulation · 仿真 | Real drone · 真机 (2026-12-03) |
|---|---|---|
| Collisions · 碰撞 | wall contact 100 % → 0 % (S8, 1,260 flights); final hardware 0/132 unseen worlds with contact (x5 N5) · 撞墙 100 % → 0 %；最终硬件 132 个新世界 0 次接触 | 1 net strike in 9 flights: the thin net is invisible to ToF · 9 次飞行撞网 1 次：ToF 看不到细网 |
| Autonomy · 自主 | 82 % GPS-free mission success, 0 % FC landings (S8 E1) · 无 GPS 任务成功 82 % | 9/9 hand-overs, 7.1 min under brain control, 84 m patrol, console RTL 17.5 s · 9/9 接管，大脑控制 7.1 分钟，巡航 84 m，返航 17.5 s |
| Real time · 实时性 | 20 Hz on the Pi, p50 22 ms per tick (bench) · Pi 上 20 Hz，每周期 p50 22 ms | 17,000 ticks, none late, compute p95 29.4 ms of 50 ms · 1.7 万周期无超时，计算 p95 29.4 ms |

## Status · 进度 (2026-12-04)

- Done · 已完成: Gazebo twin and MiniFly v0 → v4, GPS-free navigation, ablations, CMA-ES, range-sensing shield,
  final hardware decision, Orange Pi deployment, ground console, five-day x5 campaign, SITL bench studies for the real
  sensors, sensor acceptance, FC tuning in the cage, first MiniFly flights on the real drone. ·
  孪生与 MiniFly v0 → v4、无 GPS 导航、消融、CMA-ES、测距安全层、最终硬件定型、Orange Pi 部署、地面控制台、x5 五日仿真、
  真机传感器的 SITL 台架研究、传感器验收、网笼内飞控调试、MiniFly 首次真机飞行。
- Open · 未解决: the retreat reflex follows altitude on the real drone, the brain's throttle is a constant climb, the
  net is not sensed, the motor M1 wiring fix is not flight-verified yet
  ([details](ecps295/flight_tests/README.md#2026-12-03-first-flights-of-the-minifly-brain--minifly-大脑首次真机飞行)). ·
  真机上后退反射跟随高度、大脑油门恒为爬升、感知不到网、M1 接线修复尚未飞行验证。

## Index of all work · 全部工作索引

**Start here · 入门**

| Document · 文档 | Language · 语言 | Content · 内容 |
|---|---|---|
| [ecps295/README.md](ecps295/README.md) | EN + 中文 | project overview and the chronological lab notebook (setup, commands, raw tables) · 项目概览和按时间顺序的实验记录 |
| [docs/README.md](ecps295/docs/README.md) | EN | index of the reference documents · 参考文档索引 |
| Architecture · 系统架构 | [EN](ecps295/docs/ARCHITECTURE.md) · [中文](ecps295/docs/ARCHITECTURE.zh.md) | layers, MiniFly v0 → v4, safety layer, route B, Orange Pi and FC deployment, MAVLink traffic · 系统分层、大脑演进、安全层、路线 B、部署、MAVLink |
| Figures and diagrams · 图表总览 | [EN](ecps295/docs/FIGURES.md) · [中文图册](ecps295/docs/DIAGRAMS.zh.md) | every data figure and Mermaid diagram on one page · 全部数据图和示意图 |
| Glossary · 术语表 | [EN](ecps295/docs/GLOSSARY.md) · [中文](ecps295/docs/GLOSSARY.zh.md) | cell types, components, stage and configuration names · 细胞类型、组件、阶段和配置名 |

**Real-drone tests · 真机测试** ([index · 总索引](ecps295/flight_tests/README.md))

| Date · 日期 | Test · 测试 | Documents · 文档 |
|---|---|---|
| 10-15 / 16 | Orange Pi bench, SITL link, Gazebo processor-in-the-loop · Orange Pi 台架、SITL 链路、处理器在环 | [EN](ecps295/deploy/orangepi/docs/ECPS295_OrangePi部署与性能测试报告_20261015.en.md) · [中文](ecps295/deploy/orangepi/docs/ECPS295_OrangePi部署与性能测试报告_20261015.zh.md) |
| 11-25 | Sensor acceptance, first two flights (two crashes, causes found) · 传感器验收、首飞两次（两次摔机及原因） | [EN](ecps295/flight_tests/2026-11-25_first_flights/worklog.en.md) · [中文](ecps295/flight_tests/2026-11-25_first_flights/worklog.zh.md) |
| 11-26 | Static GPS vs the GPS anchor's assumptions · 静态 GPS 与 GPS 锚定器假设 | [EN](ecps295/flight_tests/2026-11-26_gps_static/report.en.md) · [中文](ecps295/flight_tests/2026-11-26_gps_static/report.zh.md) |
| 11-30 | Pi burn-out analysis, FC self-check, flow-gate firmware · Pi 烧毁分析、飞控自检、近地光流固件 | [EN](ecps295/flight_tests/2026-11-30_pi_burnout/worklog.en.md) · [中文](ecps295/flight_tests/2026-11-30_pi_burnout/worklog.zh.md) |
| 12-01 / 02 | Cage tests S0–S3, LOITER flip and fix, shadow and props-off hand-over · 网笼 S0–S3、LOITER 翻机与修正、shadow 与卸桨接管 | [work log EN](ecps295/flight_tests/2026-12-02_cage_loiter/worklog.en.md) · [中文](ecps295/flight_tests/2026-12-02_cage_loiter/worklog.zh.md) · [improvements EN](ecps295/flight_tests/2026-12-02_cage_loiter/improvements.en.md) · [中文](ecps295/flight_tests/2026-12-02_cage_loiter/improvements.zh.md) · [flight data EN](ecps295/flight_tests/2026-12-02_cage_loiter/flight_data_analysis.en.md) · [中文](ecps295/flight_tests/2026-12-02_cage_loiter/flight_data_analysis.zh.md) |
| **12-03** | **First MiniFly brain flights: run data and crash investigation** · **MiniFly 首次真机飞行：运行数据与坠机排查** | [run analysis EN](ecps295/flight_tests/2026-12-03_first_ai_flights/run_analysis.en.md) · [中文](ecps295/flight_tests/2026-12-03_first_ai_flights/run_analysis.zh.md) · [crash investigation EN](ecps295/flight_tests/2026-12-03_first_ai_flights/crash_investigation.en.md) · [中文](ecps295/flight_tests/2026-12-03_first_ai_flights/crash_investigation.zh.md) |
| plan · 计划 | Real-drone test plan and safety rules · 真机测试计划和安全规则 | [EN](ecps295/docs/FLIGHT_TEST_PLAN.md) · [中文](ecps295/docs/FLIGHT_TEST_PLAN.zh.md) |

**Simulation reports · 仿真实验报告** ([index · 总索引](ecps295/reports/README.md), status · 进度 [EN](ecps295/reports/00_status.en.md) · [中文](ecps295/reports/00_status.zh.md))

| # | Topic · 主题 | Report · 报告 | Key result · 关键结果 |
|---|---|---|---|
| 1 | Digital twin, MiniFly v0 → v4 · 数字孪生与 MiniFly 演进 | [EN](ecps295/reports/01_twin_and_minifly.en.md) · [中文](ecps295/reports/01_twin_and_minifly.zh.md) | wall suite 6/6 → 0/6 contacts · 撞墙 6/6 → 0/6 |
| 2 | GPS-free navigation, route B, companion faults · 无 GPS 导航、路线 B、机载故障 | [EN](ecps295/reports/02_gps_free_navigation.en.md) · [中文](ecps295/reports/02_gps_free_navigation.zh.md) | FC landings 4/5 → 0/5, height error ~1 m → 0.1 m · 飞控降落 4/5 → 0/5 |
| 3 | S8 ablation, 1,260 flights · S8 消融 | [EN](ecps295/reports/03_s8_ablation.en.md) · [中文](ecps295/reports/03_s8_ablation.zh.md) · [full · 完整版](ecps295/results/ablation_2026-10-06/REPORT_zh.md) | LCb, saccade, route B, efference copy are load-bearing · 关键组件得到确认 |
| 4 | CMA-ES decoder optimisation · CMA-ES 优化 | [EN](ecps295/reports/04_cmaes_optimisation.en.md) · [中文](ecps295/reports/04_cmaes_optimisation.zh.md) | 8/32 → 2/32 contact runs, n.s. after the slew fix · slew 修复后不显著 |
| 5 | Hardware alignment, efference copy · 硬件对齐、传出副本 | [EN](ecps295/reports/05_hardware_alignment.en.md) · [中文](ecps295/reports/05_hardware_alignment.zh.md) | v4_eff becomes the default · v4_eff 成为默认 |
| 6 | Connectome controls, out-of-distribution · 连接组对照、分布外测试 | [EN](ecps295/reports/06_connectome_controls_ood.en.md) · [中文](ecps295/reports/06_connectome_controls_ood.zh.md) | network needed; bypass beats intact (p = 0.015); intact more robust without texture (p = 0.001) |
| 7 | Range sensing and safety shield · 测距与安全层 | [EN](ecps295/reports/07_range_sensing_shield.en.md) · [中文](ecps295/reports/07_range_sensing_shield.zh.md) | lowbox 11/50 → 0/50; front + rear VL53L7CX + 3D map: 0/50, cage20 0/8 |
| 8 | Mushroom-body plasticity · 蘑菇体可塑性 | [EN](ecps295/reports/08_mushroom_body.en.md) · [中文](ecps295/reports/08_mushroom_body.zh.md) | negative: learned weights no better than shuffled · 阴性结果 |

**Simulation campaigns and studies · 仿真实验与研究**

| Study · 研究 | Date · 日期 | Documents · 文档 | Result · 结果 |
|---|---|---|---|
| Slew-fix re-check, RL decoders vs hand-built · slew 修复复核 | 10-07 | [EN](ecps295/results/slewfix_2026-10-07/REPORT_en.md) · [中文](ecps295/results/slewfix_2026-10-07/REPORT_zh.md) | 1,040 re-run flights: no S8 conclusion changes; RL decoders give no safety gain on the final-hardware scenes · 重跑 1,040 次：S8 结论不变；RL 解码器在最终硬件场景无安全收益 |
| CMA-ES / RL toolkit · CMA-ES 与强化学习工具 | 10-04 .. 10-15 | [EN](ecps295/rl/README.en.md) · [中文](ecps295/rl/README.md) | fast twin, control arms, Gazebo multi-instance evaluation · 快仿真、对照臂、Gazebo 多实例 |
| Gazebo target tracking · Gazebo 目标跟踪 | 10-18 / 19 | [EN](ecps295/gazebo/trk_results/README.md) | ArUco TargetTrack in Gazebo · ArUco 目标跟踪 |
| Gazebo console verification · Gazebo 控制台验证 | 10-22 | [EN](ecps295/experiments/gzc/README.md) | planner on / off · 路径规划开 / 关 |
| SITL bench studies for the real sensors (MTF-01, flow, GPS, ArUco fix, V1–V8) · 真机传感器 SITL 台架研究 | 11-19 .. 11-22 | [index · 索引](ecps295/experiments/sitl_bench/README.md) | parameters and monitors chosen for the field · 现场参数和监视器的依据 |
| Safety ablation of the new hardware layout · 新硬件安全性消融 | 11-21 | [EN](ecps295/experiments/sitl_bench/abl/report.en.md) · [中文](ecps295/experiments/sitl_bench/abl/report.md) · follow-up [EN](ecps295/experiments/sitl_bench/abl/report_followup.en.md) · [中文](ecps295/experiments/sitl_bench/abl/report_followup.md) | 10,236 SITL runs + Gazebo · 10,236 次 SITL + Gazebo |
| GPS + compass hover study · GPS 与罗盘悬停研究 | 11-23 | [EN](ecps295/experiments/gps_hover_20261123/report.en.md) · [中文](ecps295/experiments/gps_hover_20261123/report.md) | keep the FC on flow + compass; GPS anchor off by default · 飞控只用光流 + 罗盘 |
| x5 five-day Gazebo campaign · x5 五日 Gazebo 实验 | 11-24 .. 11-30 | [summary EN](ecps295/experiments/x5_20261124/README.md) · [report EN](ecps295/experiments/x5_20261124/report.en.md) · [中文](ecps295/experiments/x5_20261124/report.zh.md) | 3,188 flights: final hardware 0/132 contacts; under stress bypass is never worse than the LIF brain · 最终硬件 0/132；压力测试下 bypass 不比 LIF 差 |
| Person detection and following · 行人检测与跟随 | 12-06 | [EN](ecps295/experiments/person_follow_20261206/report.md) | lens measured (129°), detector must reach 3 Hz; Gazebo: 169 flights with the real network, six defects found and fixed; Pi 110 ms per frame; not flown · 实测镜头 129°，Pi 上每帧 110 ms；Gazebo 169 次飞行（真实网络在环），查出并修复 6 个缺陷；未飞行 |
| All experiment working trees · 全部实验目录 | | [EN](ecps295/experiments/README.md) | scripts, job lists, result tables · 脚本、任务表、结果表 |

**Hardware, firmware, onboard software and console · 硬件、固件、机载软件与控制台**

| Document · 文档 | Language · 语言 | Content · 内容 |
|---|---|---|
| Hardware · 硬件 | [EN](ecps295/docs/HARDWARE.md) · [中文](ecps295/docs/HARDWARE.zh.md) | parts, pin-out, power, mounts, weight · 物料、引脚、供电、安装、重量 |
| Flight controller · 飞控配置 | [EN](ecps295/docs/FLIGHT_CONTROLLER.md) · [中文](ecps295/docs/FLIGHT_CONTROLLER.zh.md) | custom ArduCopter 4.7 build, serial ports, EKF3 without GPS, fences, failsafes · 定制固件、串口、无 GPS 的 EKF3、围栏、失控保护 |
| [3D-printed mounts · 3D 打印件](ecps295/hardware/3d_print/) | 中文 + EN (`README.en.md` in each folder) | flow / ToF / camera / GPS / Pi mounts, landing legs (generators + README per part) · 各安装座和起落脚 |
| [Firmware build · 固件编译](ecps295/firmware/) | — | `fwbuild_ecps295.sh`, `extra_hwdef.dat`, feature lists for the optical-flow builds · 编译脚本、板级定义补丁、功能清单 |
| [Orange Pi deployment · Orange Pi 部署](ecps295/deploy/orangepi/README.md) | EN + 中文 | companion program, services, config, install and update scripts · 机载程序、服务、配置、安装脚本 |
| Ground console · 地面控制台: [EN](ecps295/deploy/console/README.en.md) · [中文](ecps295/deploy/console/README.md) | EN + 中文 | Mac console: hand-over, 3D map, waypoints, tracking, recording, two-level E-stop · 接管、地图、航点、跟踪、记录、两级急停 · [design and test report · 设计与测试报告](ecps295/deploy/console/docs/ECPS295_地面控制台设计与测试报告_20261017.md) (中文) |
| Desktop Gazebo machine · 台式机部署: [EN](ecps295/deploy/desktop/README.en.md) · [中文](ecps295/deploy/desktop/README.md) | EN + 中文 | Ubuntu 24.04 + NVIDIA Gazebo setup · 台式机仿真环境 |
| Simulation guide · 仿真指南 | [EN](ecps295/docs/SIMULATION_GUIDE.md) · [中文](ecps295/docs/SIMULATION_GUIDE.zh.md) | install the twin and Gazebo + SITL, run screens and matrices, reproduce figures · 安装、运行、复现 |

<p align="center">
  <img src="ecps295/reports/figures/fig19_gazebo_shield.png" alt="Gazebo shield acceptance" width="49%">
  <img src="ecps295/flight_tests/2026-12-03_first_ai_flights/figures/fig4_patrol_paths.png" alt="Patrol paths of the MiniFly brain on the real drone, 2026-12-03" width="49%">
  <br><sub>Left: Gazebo acceptance of the range shield (report 7). Right: patrol paths of the MiniFly brain on the real drone, 2026-12-03.
  · 左：Gazebo 安全层验收（报告七）。右：2026-12-03 MiniFly 大脑在真机上的巡航轨迹。</sub>
</p>

## Repository layout · 仓库结构

| Path · 路径 | Content · 内容 |
|---|---|
| [`ecps295/`](ecps295/README.md) | everything of this project: brain configs ([`minifly/`](ecps295/minifly/)), retina / decoder / pilot / map / shield (`ecps_*.py`), Gazebo + SITL twin ([`gazebo/`](ecps295/gazebo/), [`sitl/`](ecps295/sitl/), `run_g4.py`), fast twin and CMA-ES ([`rl/`](ecps295/rl/README.en.md)), onboard program and ground console ([`deploy/`](ecps295/deploy/)), firmware build, 3D-print parts, experiments, reports, real-drone tests, docs · 本项目的全部代码、实验、报告、真机测试和文档 |
| [`src/flydrones/`](src/flydrones/) | upstream FlyDrones core used by the project: spiking brain and connectome loader, config, retina and gesture illusions, motor decoder, safety governor, runtime, simulator and MAVLink backends, dashboard. `safety.py` carries three project fixes (slew sign bug, NaN guards, geofence inward push) · 项目依赖的上游核心：脉冲大脑、配置、视觉、解码器、安全层、运行时、仿真和 MAVLink 后端、仪表盘；`safety.py` 有三处项目修正 |
| [`tests/`](tests/) | unit tests of the core (`pytest -q`) · 核心单元测试 |
| [`assets/art/`](assets/art/) | README illustrations · README 插图 |

Setup and commands: [`ecps295/docs/SIMULATION_GUIDE.md`](ecps295/docs/SIMULATION_GUIDE.md) · [中文](ecps295/docs/SIMULATION_GUIDE.zh.md).
Upstream parts that the project does not use (browser demo, Tello / Crazyflie / ESP32 backends, webcam CLI, MaleCNS
downloader, upstream docs) were removed on 2026-12-04; they remain in the upstream repository.
环境与命令见仿真指南。项目用不到的上游部分（浏览器演示、Tello / Crazyflie / ESP32 后端、摄像头命令行、MaleCNS 下载器、上游文档）
已于 2026-12-04 删除，仍可在上游仓库查看。

## Credits and license · 致谢与许可

- [FlyDrones](https://github.com/SpikeCalls/FlyDrones) by SpikeCalls, MIT licence ([`LICENSE`](LICENSE)). · 上游项目，MIT 许可。
- MaleCNS v1.0 connectome (HHMI Janelia FlyEM, Cambridge, MRC LMB, Google Research), CC-BY 4.0; LIF parameters after
  Shiu et al., *Nature* 2024. Details: [`THIRD_PARTY.md`](THIRD_PARTY.md). · 连接组数据与模型参数来源见 `THIRD_PARTY.md`。
