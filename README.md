<p align="center">
  <img src="assets/banner.svg" alt="FlyDrones: a fruit fly connectome as a drone pilot" width="100%">
</p>

> [!NOTE]
> **Branch `ecps295-sim`: UCI ECPS 295 (Fall 2026) · UCI ECPS 295 课程项目分支.** This fork flies the MiniFly
> connectome brain on a 295 g course quadrotor through ArduPilot, without GPS: first in a Gazebo digital twin, since
> 2026-12-03 on the real drone. Upstream code is untouched; all project work is in [`ecps295/`](ecps295/README.md).
> 本分支用 MiniFly 连接组大脑经 ArduPilot 无 GPS 驾驶 295 g 课程四旋翼：先在 Gazebo 数字孪生中，2026-12-03 起上真机。
> 上游代码未改动，项目工作全部在 [`ecps295/`](ecps295/README.md)。**Index of all project work below · 全部工作索引见下文**;
> the upstream FlyDrones README follows after it · 之后是上游 FlyDrones 的 README。

## ECPS 295: a fruit-fly connectome flies a real quadrotor · 果蝇连接组驾驶真实四旋翼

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

### Status · 进度 (2026-12-04)

- Done · 已完成: Gazebo twin and MiniFly v0 → v4, GPS-free navigation, ablations, CMA-ES, range-sensing shield,
  final hardware decision, Orange Pi deployment, ground console, five-day x5 campaign, SITL bench studies for the real
  sensors, sensor acceptance, FC tuning in the cage, first MiniFly flights on the real drone. ·
  孪生与 MiniFly v0 → v4、无 GPS 导航、消融、CMA-ES、测距安全层、最终硬件定型、Orange Pi 部署、地面控制台、x5 五日仿真、
  真机传感器的 SITL 台架研究、传感器验收、网笼内飞控调试、MiniFly 首次真机飞行。
- Open · 未解决: the retreat reflex follows altitude on the real drone, the brain's throttle is a constant climb, the
  net is not sensed, the motor M1 wiring fix is not flight-verified yet
  ([details](ecps295/flight_tests/README.md#2026-12-03-first-flights-of-the-minifly-brain--minifly-大脑首次真机飞行)). ·
  真机上后退反射跟随高度、大脑油门恒为爬升、感知不到网、M1 接线修复尚未飞行验证。

### Index of all work · 全部工作索引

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
| All experiment working trees · 全部实验目录 | | [EN](ecps295/experiments/README.md) | scripts, job lists, result tables · 脚本、任务表、结果表 |

**Hardware, firmware, onboard software and console · 硬件、固件、机载软件与控制台**

| Document · 文档 | Language · 语言 | Content · 内容 |
|---|---|---|
| Hardware · 硬件 | [EN](ecps295/docs/HARDWARE.md) · [中文](ecps295/docs/HARDWARE.zh.md) | parts, pin-out, power, mounts, weight · 物料、引脚、供电、安装、重量 |
| Flight controller · 飞控配置 | [EN](ecps295/docs/FLIGHT_CONTROLLER.md) · [中文](ecps295/docs/FLIGHT_CONTROLLER.zh.md) | custom ArduCopter 4.7 build, serial ports, EKF3 without GPS, fences, failsafes · 定制固件、串口、无 GPS 的 EKF3、围栏、失控保护 |
| [3D-printed mounts · 3D 打印件](ecps295/hardware/3d_print/) | 中文 | flow / ToF / camera / GPS / Pi mounts, landing legs (generators + README per part) · 各安装座和起落脚 |
| [Firmware build · 固件编译](ecps295/firmware/) | — | `fwbuild_ecps295.sh`, `extra_hwdef.dat`, feature lists for the optical-flow builds · 编译脚本、板级定义补丁、功能清单 |
| [Orange Pi deployment · Orange Pi 部署](ecps295/deploy/orangepi/README.md) | EN + 中文 | companion program, services, config, install and update scripts · 机载程序、服务、配置、安装脚本 |
| [Ground console · 地面控制台](ecps295/deploy/console/README.md) | EN + 中文 | Mac console: hand-over, 3D map, waypoints, tracking, recording, two-level E-stop · 接管、地图、航点、跟踪、记录、两级急停 · [design and test report · 设计与测试报告](ecps295/deploy/console/docs/ECPS295_地面控制台设计与测试报告_20261017.md) (中文) |
| [Desktop Gazebo machine · 台式机部署](ecps295/deploy/desktop/README.md) | 中文 | Ubuntu 24.04 + NVIDIA Gazebo setup · 台式机仿真环境 |
| Simulation guide · 仿真指南 | [EN](ecps295/docs/SIMULATION_GUIDE.md) · [中文](ecps295/docs/SIMULATION_GUIDE.zh.md) | install the twin and Gazebo + SITL, run screens and matrices, reproduce figures · 安装、运行、复现 |

<p align="center">
  <img src="ecps295/reports/figures/fig19_gazebo_shield.png" alt="Gazebo shield acceptance" width="49%">
  <img src="ecps295/flight_tests/2026-12-03_first_ai_flights/figures/fig4_patrol_paths.png" alt="Patrol paths of the MiniFly brain on the real drone, 2026-12-03" width="49%">
  <br><sub>Left: Gazebo acceptance of the range shield (report 7). Right: patrol paths of the MiniFly brain on the real drone, 2026-12-03.
  · 左：Gazebo 安全层验收（报告七）。右：2026-12-03 MiniFly 大脑在真机上的巡航轨迹。</sub>
</p>

---

*The upstream FlyDrones README follows · 以下是上游 FlyDrones 的 README.*

<p align="center">
  <a href="https://spikecalls.github.io/FlyDrones/"><img alt="Fly it in your browser" src="https://img.shields.io/badge/%E2%96%B6%20FLY%20IT%20IN%20YOUR%20BROWSER-39ff88?style=for-the-badge&labelColor=0d1117"></a>
  &nbsp;
  <a href="#quick-start"><img alt="Quick start" src="https://img.shields.io/badge/QUICK%20START-4cc9f0?style=for-the-badge&labelColor=0d1117"></a>
  &nbsp;
  <a href="docs/GUIDE.md"><img alt="Guide" src="https://img.shields.io/badge/GUIDE-ff4d8d?style=for-the-badge&labelColor=0d1117"></a>
</p>

<p align="center">
  <img alt="python" src="https://img.shields.io/badge/python-3.10%2B-39ff88?style=flat-square&labelColor=0d1117">
  <a href="LICENSE"><img alt="license" src="https://img.shields.io/badge/license-MIT-4cc9f0?style=flat-square&labelColor=0d1117"></a>
  <a href="https://github.com/SpikeCalls/FlyDrones/actions/workflows/ci.yml"><img alt="ci" src="https://github.com/SpikeCalls/FlyDrones/actions/workflows/ci.yml/badge.svg"></a>
</p>

<h2 align="center">A fruit fly's wiring diagram is flying this drone.</h2>

<p align="center">
  <a href="https://spikecalls.github.io/FlyDrones/"><img src="assets/hero.gif" alt="FlyDrones Live: a 3D drone flown by a spiking fly brain model, with fly-eye optic flow, every neuron firing, and a giant fiber escape" width="100%"></a>
  <br><sub>Recorded from the <a href="https://spikecalls.github.io/FlyDrones/">live browser demo</a>: the swat game. Simulation running MiniFly, see <a href="#the-honest-part">the honest part</a>.</sub>
</p>

<table align="center">
  <tr>
    <td align="center"><h3>166k</h3><sub>neurons in the MaleCNS<br>connectome it loads</sub></td>
    <td align="center"><h3>~25M</h3><sub>neuron-to-neuron connections<br>after typical filtering</sub></td>
    <td align="center"><h3>6</h3><sub>descending neurons<br>read as stick commands</sub></td>
    <td align="center"><h3>4</h3><sub>drone platforms<br>+ simulator</sub></td>
    <td align="center"><h3>0</h3><sub>lines of flight code<br>inside the brain</sub></td>
  </tr>
</table>

<p align="center">
<b>Open palm</b>, it climbs. <b>Fist</b>, it holds. <b>Drop your hand</b>, it comes down. <b>Rush at the camera</b>, the giant fiber fires and it escapes.<br>
The brain never gets a "climb" command. It gets an <b>optic-flow illusion</b>, and its own reflexes do the rest.
</p>

---

In 2026 the complete central nervous system of a male fruit fly was published: **MaleCNS v1.0**, about **166,000 neurons** reconstructed by HHMI Janelia, Cambridge, MRC LMB and Google Research, free under CC-BY. People have plugged it into DOOM, Mario, trading bots and walking robots.

**FlyDrones gives it wings.** It turns a drone camera (or your hand in front of a webcam) into activity on the fly's own visual neurons, runs the connectome as a spiking network, and reads out the descending neurons a real fly uses to steer its wings as flight commands for a real drone.

## Try it in 10 seconds

**[spikecalls.github.io/FlyDrones](https://spikecalls.github.io/FlyDrones/)**. No install. A 3D bedroom, a blue quadcopter with a fly riding on top, and the whole loop running live in your browser: a ray-cast drone camera, per-cell optic flow, 850 spiking neurons, the descending-neuron read-out, the safety governor and the drone physics.

**Play**

| | what you do | what happens inside |
|---|---|---|
| `S` | **SWAT IT**: swing a fly swatter at the drone | the swatter expands on the camera → **LPLC2 + LC4 → giant fiber DNp01** fires → the drone jumps. Too fast and it gets swatted. Every dodge makes the next swing faster |
| click | **the Brain panel**: stimulate any neuron group | poke `DNg02 L` and watch it yaw, poke `LPLC2` and watch it escape |
| click | **the fly** | it buzzes (it is only the mascot, the pilot is the simulated brain) |
| `1`-`6` | hand gestures: palm, fist, left, right, rush, drop | optic-flow illusions, see below |
| | **USE MY HAND** | your webcam and MediaPipe hand tracking drive the same illusions |
| | **CHAIR RUN** | the drone cruises at a chair, looming makes it brake and dodge |
| `N` `C` `M` | day / night, orbit / chase / drone camera, sound | |

| key | gesture | what the fly sees | what the brain does |
|---|---|---|---|
| `1` | open palm | scene drifts **up**, as if sinking | T4c → VS → **DNg02** L+R up → climb |
| `2` | fist | still scene | DNg02 back to rest → hold |
| `3` `4` | hand left / right | scene rotates | HS → DNg02 L vs R → optomotor turn |
| `5` | rush at it | expansion on both eyes | **LPLC2 + LC4 → giant fiber DNp01** → escape |
| `6` | drop hand | scene drifts **down**, as if rising | T4d → LPi ⊣ DNg02 → descend |

When the drone really climbs, its camera sees real downward flow, which cancels the illusion, so the loop settles on its own.

<details>
<summary><b>The Python dashboard</b> (same loop, <code>flydrones demo --record</code>)</summary>
<p align="center">
  <img src="assets/demo.gif" alt="FlyDrones Python dashboard: simulated drone controlled by a fly brain model through hand-gesture illusions" width="100%">
</p>

| time | hand | what the brain does | drone |
|---|---|---|---|
| 2.5 s | open palm | VS → **DNg02** L+R up | climbs 1.0 → 1.7 m |
| 4.5 s | fist | DNg02 back to rest | holds ~1.8 m |
| 9.5 s | fist moved right | right DNg02 > left (optomotor) | yaws right |
| 13.5 s | hand rushes in | **LPLC2/LC4 → giant fiber DNp01** + DNp03 | escape burst |
| 15.5 s | hand dropped | DNg02 drops | descends |
</details>

## The honest part

- **This is a computational model, not a living or resurrected fly.** The wiring is biological (synapse counts from electron microscopy). The dynamics are a standard leaky integrate-and-fire model ([Shiu et al., *Nature* 2024](https://www.nature.com/articles/s41586-024-07763-9)) using their published parameters.
- **The bridge is engineered.** Which camera features feed which neurons, the tonic "I am flying" drive, and the linear read-out from descending neurons to stick commands were designed by us. Each choice is written down in [`defaults.yaml`](src/flydrones/defaults.yaml) and [docs/SCIENCE.md](docs/SCIENCE.md), with the paper it leans on.
- **The drone's own flight controller keeps it level.** FlyDrones sends high-level stick commands (vertical speed, yaw rate, forward), like a pilot with a remote. A **safety governor** outside the brain always has the last word.
- **The browser demo and the GIFs use MiniFly**, an 850-neuron, hand-wired stand-in with real fly cell-type names, so it runs anywhere in seconds. It is not the real connectome. The fly sitting on the 3D drone is a mascot; the pilot is the simulated brain. In the swat game the giant fiber triggers a short jump (a stand-in for a fly's takeoff jump) instead of the gentle climb used for real drones. The real 166k MaleCNS connectome loads with two commands ([below](#use-the-real-connectome)), and you calibrate its read-out with `flydrones calibrate`.
- **Hardware adapters are written against the official SDKs but have not been flight-tested by us yet.** Start in the simulator, then props-off, then a net or an empty room.

## Quick start

```bash
git clone https://github.com/SpikeCalls/FlyDrones.git
cd FlyDrones
python -m venv .venv && source .venv/bin/activate      # Windows: .venv\Scripts\activate
pip install -e ".[vision]"

flydrones demo --live                 # simulated room + scripted hand, live dashboard
flydrones demo --record my_demo.gif   # or save it
flydrones swarm --live                # one connectome, three pilots
flydrones inspect                     # poke every input group, watch the motor neurons
```

No camera, drone or GPU needed for any of the above.

## How it works

<p align="center"><img src="assets/art/pipeline.jpg" alt="Camera, fly eye, spiking brain, descending neurons, drone" width="100%"></p>

<p align="center"><img src="assets/architecture.svg" alt="Architecture diagram" width="100%"></p>

| stage | neurons (cell types) | role in the real fly | FlyDrones signal |
|---|---|---|---|
| eyes | **R1-R6** | photoreceptors | brightness per ommatidium cell |
| motion | **T4a/T5a · T4b/T5b · T4c/T5c · T4d/T5d** | direction-selective cells: front-to-back, back-to-front, up, down ([Maisak et al. 2013](https://www.nature.com/articles/nature12320)) | per-cell optic flow (numpy Lucas-Kanade) |
| looming | **LPLC2**, **LC4** | detect approaching objects, drive the giant fiber ([Ache et al. 2019](https://www.sciencedirect.com/science/article/pii/S0960982219301381)) | expansion of the flow field |
| balance | **haltere** afferents | gyroscope organs | drone IMU yaw rate |
| lift & steering | **DNg02** L/R | population that sets wing-stroke amplitude; left/right act independently ([Namiki et al. 2022](https://www.cell.com/current-biology/fulltext/S0960-9822(22)00019-7)) | throttle = L+R, yaw = R−L |
| evasive turns | **DNp03** L/R | looming-evoked flight saccades ([Curr. Biol. 2025](https://www.cell.com/current-biology/fulltext/S0960-9822(25)01542-8)) | yaw away from the threat, brakes cruise |
| escape | **DNp01** (giant fiber) | escape takeoff | short climb / drop / brake reflex |

The simulator is event-driven: each step only touches the synapses of neurons that actually spiked. Details in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

### Gestures

| gesture | illusion | expected response |
|---|---|---|
| open palm | scene drifts up | climb |
| fist | still scene | hold |
| hand dropped / gone | scene drifts down | descend to the safety floor and hold |
| hand left / right | scene rotates | turn toward it |
| hand rushes at the camera | expansion | giant-fiber escape |

Hand tracking uses MediaPipe if installed (`pip install -e ".[gestures]"`), otherwise an OpenCV skin-colour detector.

## Plug in a real drone

Everything below is a **dry run** (commands printed, nothing sent) until you add `--send`.

| drone | install | run | notes |
|---|---|---|---|
| **DJI / Ryze Tello** | `pip install -e ".[tello,gestures]"` | `flydrones fly --drone tello --input both --live` | easiest start; its camera becomes the fly's eyes |
| **Crazyflie 2.x + Flow deck** | `pip install -e ".[crazyflie,gestures]"` | `flydrones fly --drone crazyflie --input gesture` | 27 g; webcam hand as the eyes |
| **ArduPilot / PX4** (real or SITL) | `pip install -e ".[mavlink]"` | `flydrones fly --drone mavlink --mavlink udpin:0.0.0.0:14550` | GUIDED / OFFBOARD velocity setpoints |
| **Betaflight / INAV quad** | flash [`firmware/esp32_msp_bridge`](firmware/esp32_msp_bridge) | `flydrones fly --drone esp32 --input gesture` | ESP32 Wi-Fi → MSP RC override |

Setup and wiring for each drone: [docs/HARDWARE.md](docs/HARDWARE.md). Step-by-step guide: [docs/GUIDE.md](docs/GUIDE.md).

## Use the real connectome

```bash
pip install -e ".[data]"
flydrones download malecns                   # ~1.2 GB from Janelia's public bucket (CC-BY)
flydrones build-brain --out data/malecns_brain.npz
flydrones inspect   --brain data/malecns_brain.npz
flydrones calibrate --brain data/malecns_brain.npz --out readout_malecns.json
flydrones demo      --brain data/malecns_brain.npz --config configs/malecns.yaml
```

`build-brain` keeps connections with ≥ 3 synapses, signs them by predicted neurotransmitter and resolves every input/output group by cell type and side. Exact counts depend on the filters. For reference, [DOOMFLY](https://github.com/nftechie/doomfly) reports **166,700 neurons and 25,582,938 directed connections** after its own filtering.

For a faster model, keep only neurons within a few synapses of both the eyes and the descending neurons: `flydrones build-brain --core-hops 3`.

## One fly, three pilots

<p align="center"><img src="assets/swarm.gif" alt="Three simulated drones flown by three copies of the same connectome" width="100%"></p>

`flydrones swarm` copies one connectome into three independent brains: same wiring, separate spikes. We give each drone a different job, and the brain decides the rest. Output of the run above:

```
fly-1  hover job        -> holds ~1.0 m, 0 collisions
fly-2  cruise at chair  -> 2 giant-fiber escapes, gets past the chair, 0 collisions
fly-3  hand dropped     -> descends to the 0.3 m safety floor and holds
```

## Performance

| brain | neurons | connections | speed (2-vCPU cloud VM, numpy) |
|---|---|---|---|
| MiniFly (synthetic) | 850 | 4,928 | 6-11× real time with camera + dashboard |
| same size as MaleCNS (random graph benchmark) | 166,700 | 25.6 M | 0.62× real time, dt = 0.5 ms |

A desktop CPU is faster. The control loop adapts `dt` to wall time and warns if the brain falls behind. Use `--core-hops` or run on a faster machine for real-time full-brain flight. Measure yours with `flydrones bench --brain ...`.

## Repository map

```
src/flydrones/
  brain/       connectome.py (MaleCNS loader, groups, subgraphs) · lif.py (simulator) · synthetic.py (MiniFly)
  senses/      retina.py (optic flow, looming) · gestures.py (hand -> illusions) · encoder.py · webcam.py
  motor/       decoder.py (descending neurons -> commands) · command.py
  drones/      sim.py · tello.py · crazyflie.py · mavlink.py · udp_bridge.py (ESP32/MSP)
  safety.py    limits, ceiling, floor, geofence, watchdog, battery
  runtime.py   the closed loop
  calibrate.py fit the read-out on your connectome
  viz/         live dashboard and GIF recorder
  cli.py       `flydrones ...`
docs/index.html + docs/live/     the browser demo (three.js, JS port of the engine)
firmware/esp32_msp_bridge/   Arduino sketch: UDP -> MSP_SET_RAW_RC
configs/     tello, crazyflie, mavlink SITL, esp32, malecns
docs/        GUIDE · HARDWARE · SCIENCE · ARCHITECTURE · CONNECTOME_DATA · SAFETY · FAQ
examples/    small scripts to poke neurons, write your own decoder, replay a video
tests/       pytest suite (simulator, retina, decoder, safety, protocol, MaleCNS loader)
tools/       export the browser brain, check the JS engine against Python
```

## Safety

Drones cut fingers. The brain is a research model and can do unexpected things.

- Every hardware command is a dry run until `--send`.
- The safety governor clamps speed, fades out climbing near the ceiling, blocks descent below the floor, hovers if the brain stalls, lands on low battery or after `max_flight_s`.
- **Ctrl+C lands.** Keep the vendor app or a second remote ready as a kill switch.
- Props off for the first bench test. Fly indoors only with prop guards, over soft ground, away from people and pets.

Read [docs/SAFETY.md](docs/SAFETY.md) before the first real flight.

## Roadmap

- [x] Event-driven LIF simulator, MaleCNS v1.0 loader, MiniFly
- [x] Optic flow, looming, gesture illusions, haltere feedback
- [x] Tello, Crazyflie, MAVLink, ESP32/Betaflight adapters, safety governor
- [x] Live dashboard, GIF recorder, swarm mode, read-out calibration
- [x] Browser demo on GitHub Pages: 3D room, swat game, clickable neurons, webcam hand tracking
- [ ] First real Tello flight video with the full MaleCNS brain
- [ ] Retinotopy from MaleCNS optic-lobe hex coordinates
- [ ] PyTorch / CUDA backend for full-brain real time on a laptop GPU
- [ ] Dopamine (PPL1) reinforcement on crashes, like DOOMFLY
- [ ] ROS 2 node
- [ ] Onboard: brain core on a Raspberry Pi 5 carried by the drone

See [ROADMAP.md](ROADMAP.md). Ideas and PRs are welcome: [CONTRIBUTING.md](CONTRIBUTING.md).

## Science and credits

- **MaleCNS v1.0 connectome**: HHMI Janelia FlyEM, University of Cambridge, MRC LMB, Google Research. [male-cns.janelia.org](https://male-cns.janelia.org/) · data CC-BY 4.0 · paper in *Cell* (2026).
- **LIF whole-brain model**: Shiu P.K. et al., *A Drosophila computational brain model reveals sensorimotor processing*, *Nature* 2024. [code](https://github.com/philshiu/Drosophila_brain_model)
- **Flight circuitry**: Namiki et al. (DNg02), Ache et al. 2019 (LPLC2/LC4 → giant fiber), DNp03 flight-saccade papers in *Current Biology* 2024-2025, Maisak et al. 2013 (T4/T5 directions).
- Full reference list and what is literature vs. engineering: [docs/SCIENCE.md](docs/SCIENCE.md). Data licences: [THIRD_PARTY.md](THIRD_PARTY.md).

**Related projects that inspired this one:** [DOOMFLY](https://github.com/nftechie/doomfly) (MaleCNS plays DOOM) · [flybrain](https://github.com/dylankainth/flybrain) (FlyWire on a Tello) · [flybrain-robot-bridge](https://github.com/Frankweb33/flybrain-robot-bridge) · [Eon fly-brain](https://github.com/eonsystemspbc/fly-brain) · [NeuroMechFly / FlyGym](https://github.com/NeLy-EPFL/flygym) · [flybody](https://github.com/TuragaLab/flybody) · [awesome-fly](https://github.com/cobanov/awesome-fly).

## Contributors

<table>
  <tr>
    <td align="center"><a href="https://github.com/SpikeCalls"><b>SpikeCalls</b></a><br>idea, direction, flights</td>
    <td align="center"><b>Claude</b> (Anthropic)<br>code, docs, simulations</td>
  </tr>
</table>

## License

Code: [MIT](LICENSE). Connectome data keeps its own licence (MaleCNS: CC-BY 4.0), see [THIRD_PARTY.md](THIRD_PARTY.md). If you use FlyDrones in a paper or video, please credit the connectome authors and [cite this repo](CITATION.cff).

<p align="center"><sub>The fly is a model. The drone is real. Fly carefully.</sub></p>
