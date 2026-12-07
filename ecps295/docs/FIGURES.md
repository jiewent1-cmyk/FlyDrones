# Figures and diagrams

One page with every picture in the `ecps295/` documents: 183 data figures and photos, 46 diagrams, from 54 documents. Each entry links to the document that explains it.

Data figures are made by the `make_figures.py` script next to each `figures/` directory, from the result files in the same directory. Diagrams are Mermaid blocks inside the documents; GitHub draws them.

Where a report exists in English and Chinese, this page lists the English one. The diagrams with Chinese labels are in [DIAGRAMS.zh.md](DIAGRAMS.zh.md) · 中文图册. This page is generated: `ecps295/docs/gen_figures_index.py`.

## Contents

- [System and architecture diagrams](#system-and-architecture-diagrams)
- [Deployment and ground console](#deployment-and-ground-console)
- [Real-drone tests](#real-drone-tests)
- [Experiment reports (twin, Gazebo, optimisation)](#experiment-reports-twin-gazebo-optimisation)
- [Gazebo result sets](#gazebo-result-sets)
- [ArduPilot SITL bench studies](#ardupilot-sitl-bench-studies)

## System and architecture diagrams

### ecps295: the ECPS 295 drone, from digital twin to real flights · 从数字孪生到真机飞行

Document: [`README.md`](../README.md)

| Diagram | Type | Section |
|---|---|---|
| System overview: sensors, Orange Pi companion, flight controller, ground console and their simulation stand-ins | flowchart | [At a glance · 概览](../README.md#at-a-glance--概览) |
| — | flowchart | [At a glance · 概览](../README.md#at-a-glance--概览) |
| The four ways to run the stack and which parts are real or simulated in each | flowchart | [Layers](../README.md#layers) |

| Figure | What it shows |
|---|---|
| <a href="../reports/figures/fig1_version_ladder.png"><img src="../reports/figures/fig1_version_ladder.png" width="320" alt="Version ladder"></a> | Version ladder |
| <a href="../reports/figures/fig2_e1_ablation_forest.png"><img src="../reports/figures/fig2_e1_ablation_forest.png" width="320" alt="E1 ablation"></a> | E1 ablation |

### ecps295 system architecture

Document: [`docs/ARCHITECTURE.md`](../docs/ARCHITECTURE.md)

| Diagram | Type | Section |
|---|---|---|
| — | flowchart | [1. System overview: the layers](../docs/ARCHITECTURE.md#1-system-overview-the-layers) |
| One 20 Hz control tick in execution order, with sensor and output rates | flowchart | [2. One control tick](../docs/ARCHITECTURE.md#2-one-control-tick) |
| — | flowchart | [3.1 The cumulative circuit](../docs/ARCHITECTURE.md#31-the-cumulative-circuit) |
| Escape state machine of the decoder (giant-fibre and DNp03 triggers are low-pass filtered rates; a brake-triggered saccade is blocked for 1 s after the last one) | stateDiagram-v2 | [3.3 Decoder behaviour states](../docs/ARCHITECTURE.md#33-decoder-behaviour-states) |
| — | flowchart | [4. System generations: from the GPS cage to the final hardware](../docs/ARCHITECTURE.md#4-system-generations-from-the-gps-cage-to-the-final-hardware) |
| — | flowchart | [4.1 Final system (Gen E, w2map)](../docs/ARCHITECTURE.md#41-final-system-gen-e-w2map) |
| — | flowchart | [5.1 Defence in depth](../docs/ARCHITECTURE.md#51-defence-in-depth) |
| Sensor-fault decisions on the Orange Pi | flowchart | [5.1 Defence in depth](../docs/ARCHITECTURE.md#51-defence-in-depth) |
| Link and companion faults | flowchart | [5.1 Defence in depth](../docs/ARCHITECTURE.md#51-defence-in-depth) |
| — | flowchart | [6. Navigation and state estimation without GPS (route B)](../docs/ARCHITECTURE.md#6-navigation-and-state-estimation-without-gps-route-b) |
| — | flowchart | [7. Hardware architecture and wiring](../docs/ARCHITECTURE.md#7-hardware-architecture-and-wiring) |
| — | flowchart | [8. Onboard software deployment: Orange Pi vs flight controller](../docs/ARCHITECTURE.md#8-onboard-software-deployment-orange-pi-vs-flight-controller) |
| Flight modes and behaviour states seen from the companion. Any console command switches between the modes inside InControl directly (only the hub transitions are drawn); after the FC confirms an E-stop, the RC still wins, and the latch keeps the brain out of control until `estop_reset`, which is ref | stateDiagram-v2 | [8.4 Ground console (Mac)](../docs/ARCHITECTURE.md#84-ground-console-mac) |
| Guidance path of a GOTO command | sequenceDiagram | [8.4 Ground console (Mac)](../docs/ARCHITECTURE.md#84-ground-console-mac) |
| — | flowchart | [9. Development and verification architecture](../docs/ARCHITECTURE.md#9-development-and-verification-architecture) |
| — | flowchart | [10. Experimental branches that were not adopted](../docs/ARCHITECTURE.md#10-experimental-branches-that-were-not-adopted) |
| Import graph, solid = imports, dashed = subclasses an upstream class | flowchart | [11. Code map](../docs/ARCHITECTURE.md#11-code-map) |

### Flight-controller configuration (ArduCopter 4.7 on Matek F405-WMO)

Document: [`docs/FLIGHT_CONTROLLER.md`](../docs/FLIGHT_CONTROLLER.md)

| Diagram | Type | Section |
|---|---|---|
| — | flowchart | [Flight-controller configuration (ArduCopter 4.7 on Matek F405-WMO)](../docs/FLIGHT_CONTROLLER.md#flight-controller-configuration-arducopter-47-on-matek-f405-wmo) |
| Mode switch and hand-over gate. The SITL bench parameter files put GUIDED on switch position 1 (`FLTMODE1 4`) and LOITER on position 4 (`FLTMODE4 5`), the other positions are `FLTMODE2 3 5 6 = 0` = STABILIZE; `../sitl/course_base.parm` has `FLTMODE1 6` = RTL instead | flowchart | [2.1 RC mode switch](../docs/FLIGHT_CONTROLLER.md#21-rc-mode-switch) |
| Where the GPS-free estimate comes from on the real drone. `EK3_SRC1_POSXY 0` means there is no position source at all: the horizontal position is the integral of the flow-derived velocity, the height comes from the MTF-01 rangefinder, and the yaw is integrated from the gyro only (`EK3_SRC1_YAW 0`, n | flowchart | [3. Sensors and EKF3 without GPS](../docs/FLIGHT_CONTROLLER.md#3-sensors-and-ekf3-without-gps) |

### Real-drone test plan

Document: [`docs/FLIGHT_TEST_PLAN.md`](../docs/FLIGHT_TEST_PLAN.md)

| Diagram | Type | Section |
|---|---|---|
| — | flowchart | [Real-drone test plan](../docs/FLIGHT_TEST_PLAN.md#real-drone-test-plan) |
| Pre-cage ladder with the go / no-go gates; every gate is the exit criterion of the table in §2 | flowchart | [2. Before the cage](../docs/FLIGHT_TEST_PLAN.md#2-before-the-cage) |
| Cage ladder with the go / no-go gates; the gate texts are the metrics of §3 and the milestone criteria of §5 | flowchart | [3. Cage stages](../docs/FLIGHT_TEST_PLAN.md#3-cage-stages) |

### Hardware

Document: [`docs/HARDWARE.md`](../docs/HARDWARE.md)

| Diagram | Type | Section |
|---|---|---|
| Bus map of the flying configuration; power rails are in §3.3 | flowchart | [3. Wiring and pin-out](../docs/HARDWARE.md#3-wiring-and-pin-out) |
| — | flowchart | [3.3 Power](../docs/HARDWARE.md#33-power) |

### Simulation guide: set up, run, reproduce

Document: [`docs/SIMULATION_GUIDE.md`](../docs/SIMULATION_GUIDE.md)

| Diagram | Type | Section |
|---|---|---|
| Processes of one Gazebo run and the links between them. A parallel instance n has its own TCP 5760 + 10n, its own FDM port 9002 + 10n, its own shared-memory file and its own Gazebo partition | flowchart | [4. Gazebo + SITL](../docs/SIMULATION_GUIDE.md#4-gazebo--sitl) |
| One Gazebo run from the command line to the result files | sequenceDiagram | [4. Gazebo + SITL](../docs/SIMULATION_GUIDE.md#4-gazebo--sitl) |

### ecps295/rl：用 CMA-ES 优化 MiniFly 解码器，以及配套的快仿真、对照实验与 Gazebo 多实例评估

Document: [`rl/README.md`](../rl/README.md)

| Diagram | Type | Section |
|---|---|---|
| CMA-ES 优化、快仿真评估与 Gazebo 验收的流程。来源：`cmaes_run.py`（`main`）、`worlds.py`、`params.py`、`batch.py`、 `episode.py`、`twin.py`、`validate.py`、`export_arms.py`、`server/gz_batch.py`、`stats.py`，以及本文第 3 节。 | flowchart | [1. 内容](../rl/README.md#1-内容) |

## Deployment and ground console

### ECPS 控制台（Mac 地面站）/ ECPS Console

Document: [`deploy/console/README.md`](../deploy/console/README.md)

| Diagram | Type | Section |
|---|---|---|
| 控制台 ↔ 机载程序 ↔ 飞控 的报文流。The message flow between console, companion and flight controller | flowchart | [链路 / Message flow](../deploy/console/README.md#链路--message-flow) |
| 急停状态机：确认之前一直重发，确认之后不再重发（飞手重新切模式仍然优先），解除需要飞控状态新鲜且已上锁。The emergency-stop state machine: the command is repeated until the FC confirms, then the console stops sending and only the operator resets the stop | stateDiagram-v2 | [使用流程（真机）](../deploy/console/README.md#使用流程真机) |

### ECPS295 地面控制台（Mac）设计与测试报告

Document: [`deploy/console/docs/ECPS295_地面控制台设计与测试报告_20261017.md`](../deploy/console/docs/ECPS295_地面控制台设计与测试报告_20261017.md)

| Diagram | Type | Section |
|---|---|---|
| — | flowchart | [2. 架构](../deploy/console/docs/ECPS295_地面控制台设计与测试报告_20261017.md#2-架构) |

| Figure | What it shows |
|---|---|
| <a href="../deploy/console/docs/img/lan_e2e_patrol.jpg"><img src="../deploy/console/docs/img/lan_e2e_patrol.jpg" width="320" alt="巡逻中"></a> | 巡逻中 |
| <a href="../deploy/console/docs/img/lan_e2e_estop_land.jpg"><img src="../deploy/console/docs/img/lan_e2e_estop_land.jpg" width="320" alt="紧急降落已确认"></a> | 紧急降落已确认 |
| <a href="../deploy/console/docs/img/lan_e2e_kill.jpg"><img src="../deploy/console/docs/img/lan_e2e_kill.jpg" width="320" alt="停桨已确认"></a> | 停桨已确认 |
| <a href="../deploy/console/docs/img/ui_en_patrol.jpg"><img src="../deploy/console/docs/img/ui_en_patrol.jpg" width="320" alt="英文界面，A2 巡逻中"></a> | 英文界面，A2 巡逻中 |
| <a href="../deploy/console/docs/img/track_approach.jpg"><img src="../deploy/console/docs/img/track_approach.jpg" width="320" alt="跟踪：接近中"></a> | 跟踪：接近中 |
| <a href="../deploy/console/docs/img/track_arrived.jpg"><img src="../deploy/console/docs/img/track_arrived.jpg" width="320" alt="跟踪：已到达，面向标记"></a> | 跟踪：已到达，面向标记 |
| <a href="../deploy/console/docs/img/track_deployed_arrived.jpg"><img src="../deploy/console/docs/img/track_deployed_arrived.jpg" width="320" alt="部署后的跟踪：经由应用，已到达"></a> | 部署后的跟踪：经由应用，已到达 |

### 台式机部署（Ubuntu 24.04 + NVIDIA）

Document: [`deploy/desktop/README.md`](../deploy/desktop/README.md)

| Diagram | Type | Section |
|---|---|---|
| 安装阶段和验收。The setup stages and the acceptance run. A finished stage is marked in `~/sim/.deploy/`, so the script can be repeated (`FORCE=1` redoes a stage) | flowchart | [用法](../deploy/desktop/README.md#用法) |

### ECPS295 Orange Pi Zero 3W 部署包 / deployment package

Document: [`deploy/orangepi/README.md`](../deploy/orangepi/README.md)

| Diagram | Type | Section |
|---|---|---|
| 机载服务、传感器线程和控制台链路。The onboard services, the sensor threads and the console link | flowchart | [服务与进程 / Services and processes](../deploy/orangepi/README.md#服务与进程--services-and-processes) |
| 开机顺序：`ecps-security.service`、`mavlink-router.service` 和 `ecps-companion.service` 均开机自启（ecps-companion 自 11-25 起；默认 shadow，B3 用 drop-in 设 guided）。 地面测试通过后手动 `systemctl start`。Boot order: `ecps-security.service` and `mavlink-router.service` start at boot, `ecps-companion.service` starts at boot since  | flowchart | [开机流程 / Boot sequence](../deploy/orangepi/README.md#开机流程--boot-sequence) |

### ECPS295 Orange Pi Zero 3W: onboard deployment and performance test report

Document: [`deploy/orangepi/docs/ECPS295_OrangePi部署与性能测试报告_20261015.en.md`](../deploy/orangepi/docs/ECPS295_OrangePi部署与性能测试报告_20261015.en.md)

| Diagram | Type | Section |
|---|---|---|
| — | flowchart | [2. Deployment architecture](../deploy/orangepi/docs/ECPS295_OrangePi部署与性能测试报告_20261015.en.md#2-deployment-architecture) |
| — | flowchart | [10.3 Gazebo processor-in-the-loop (PIL, 10-16)](../deploy/orangepi/docs/ECPS295_OrangePi部署与性能测试报告_20261015.en.md#103-gazebo-processor-in-the-loop-pil-10-16) |

| Figure | What it shows |
|---|---|
| <a href="../deploy/orangepi/docs/figures/fig_stage_breakdown.png"><img src="../deploy/orangepi/docs/figures/fig_stage_breakdown.png" width="320" alt="Mean time per tick by stage"></a> | Mean time per tick by stage |
| <a href="../deploy/orangepi/docs/figures/fig_thermal.png"><img src="../deploy/orangepi/docs/figures/fig_thermal.png" width="320" alt="15 min thermal soak"></a> | 15 min thermal soak |

## Real-drone tests

### GPS Anchor Design Assumptions vs. Static GPS Data from the Real Vehicle

Document: [`flight_tests/2026-11-26_gps_static/report.en.md`](../flight_tests/2026-11-26_gps_static/report.en.md)

| Figure | What it shows |
|---|---|
| <a href="../flight_tests/2026-11-26_gps_static/figures/fig1_track.png"><img src="../flight_tests/2026-11-26_gps_static/figures/fig1_track.png" width="320" alt="Figure 1: Static GPS track from the real vehicle"></a> | Figure 1. Static GPS track from the real vehicle (2026-11-25, HGLRC M100 Pro, 5 Hz). The black cross marks the 10 min mean position; the red circle shows receiver-reported accuracy h_acc = 0.71 m (solid line at 3×). The track spans about 5 m, while the reported-accuracy circle is only 0.7 m — the reported value does not describe the actual error at all. Script: `analyze.py`. |
| <a href="../flight_tests/2026-11-26_gps_static/figures/fig2_error_time.png"><img src="../flight_tests/2026-11-26_gps_static/figures/fig2_error_time.png" width="320" alt="Figure 2: Actual error and reported accuracy"></a> | Figure 2. Actual horizontal error and receiver-reported accuracy over time. Blue is measured error, red is reported h_acc, and the light-red region is 3×h_acc (the recommended deadband range). Except for the last roughly 100 s, error stays above twice the reported value throughout. Script: `analyze.py`. |
| <a href="../flight_tests/2026-11-26_gps_static/figures/fig3_autocorr.png"><img src="../flight_tests/2026-11-26_gps_static/figures/fig3_autocorr.png" width="320" alt="Figure 3: Error autocorrelation"></a> | Figure 3. Normalized autocorrelation of GPS position error (not detrended). The east component's correlation time is 2.6 times the north component's. Error turns negative after the 1/e crossing, indicating a slow-drift realization in this finite record, not a stationary infinite process. Script: `analyze.py`. |
| <a href="../flight_tests/2026-11-26_gps_static/figures/fig4_drift_window.png"><img src="../flight_tests/2026-11-26_gps_static/figures/fig4_drift_window.png" width="320" alt="Figure 4: Drift-window relationship and Allan deviation"></a> | Figure 4. Left: RMS of window-mean position barely changes with window length (1.7–1.9 m from 1 s to 120 s), showing that averaging over the anchor's time scale does not suppress GPS sway. Right: overlapping Allan deviation (first-order detrending) stays at 0.008 m, leaving only high-frequency jitter. Script: `analyze.py`. |
| <a href="../flight_tests/2026-11-26_gps_static/figures/fig5_anchor_sim.png"><img src="../flight_tests/2026-11-26_gps_static/figures/fig5_anchor_sim.png" width="320" alt="Figure 5: Anchor simulation"></a> | Figure 5. Anchor simulation with real-vehicle GPS and the SITL model. (a) Real-vehicle GPS + 4 mm/s optical-flow drift: without correction, drift reaches 2.9 m in 10 min; both parameter sets reduce it to within 1–2 m. (b) No optical-flow drift: all displacement comes from GPS sway — factory parameters transfer 1.55 m of sway to the hold target; recommended parameters reduce it to 0.63 m, while the SITL model gives only 0.20 m. (c) Correction. Script: `analyze.py`. |

### ECPS295 12-03 Flight Log Analysis and Crash Investigation

Document: [`flight_tests/2026-12-03_first_ai_flights/crash_investigation.en.md`](../flight_tests/2026-12-03_first_ai_flights/crash_investigation.en.md)

| Figure | What it shows |
|---|---|
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/fig3_net_1525.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/fig3_net_1525.png" width="320" alt="Yaw rate, forward acceleration, attitude and motor commands during the 15:25 net strike"></a> | Yaw rate, forward acceleration, attitude and motor commands during the 15:25 net strike |
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/cam_1525_net_contact.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/cam_1525_net_contact.png" width="320" alt="Camera images around the 15:25 net contact, in time order from left to right and top to bottom"></a> | Camera images around the 15:25 net contact, in time order from left to right and top to bottom |
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/fig1_m1_dropouts.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/fig1_m1_dropouts.png" width="320" alt="Motor commands, total current and attitude during the two in-air M1 stops"></a> | Motor commands, total current and attitude during the two in-air M1 stops |
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/fig2_takeoff_current.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/fig2_takeoff_current.png" width="320" alt="Current and sum of motor commands for each take-off of the day"></a> | Current and sum of motor commands for each take-off of the day |

### ECPS295 12-03 Flight Data Analysis: Results and Improvements

Document: [`flight_tests/2026-12-03_first_ai_flights/run_analysis.en.md`](../flight_tests/2026-12-03_first_ai_flights/run_analysis.en.md)

| Figure | What it shows |
|---|---|
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/fig4_patrol_paths.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/fig4_patrol_paths.png" width="320" alt="Flight trajectory during the companion program's hand-over"></a> | Flight trajectory during the companion program's hand-over |
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/fig5_retreat_altitude.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/fig5_retreat_altitude.png" width="320" alt="MDN firing rate and the share of time retreating versus altitude"></a> | MDN firing rate and the share of time retreating versus altitude |

### Real-drone tests · 真机测试

Document: [`flight_tests/README.md`](../flight_tests/README.md)

| Figure | What it shows |
|---|---|
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/fig4_patrol_paths.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/fig4_patrol_paths.png" width="320" alt="Patrol paths"></a> | Patrol paths |
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/fig5_retreat_altitude.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/fig5_retreat_altitude.png" width="320" alt="Retreat vs altitude"></a> | Retreat vs altitude |
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/fig1_m1_dropouts.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/fig1_m1_dropouts.png" width="320" alt="M1 dropouts"></a> | M1 dropouts |
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/fig3_net_1525.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/fig3_net_1525.png" width="320" alt="Net strike"></a> | Net strike |
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/cam_1525_net_contact.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/cam_1525_net_contact.png" width="320" alt="Onboard camera before the net strike"></a> | Onboard camera before the net strike |
| <a href="../flight_tests/2026-12-03_first_ai_flights/figures/fig2_takeoff_current.png"><img src="../flight_tests/2026-12-03_first_ai_flights/figures/fig2_takeoff_current.png" width="320" alt="Take-off current"></a> | Take-off current |
| <a href="../flight_tests/2026-12-02_cage_loiter/figures/fig1_loiter_fix.png"><img src="../flight_tests/2026-12-02_cage_loiter/figures/fig1_loiter_fix.png" width="320" alt="LOITER fix"></a> | Left: `FLOW_ORIENT_YAW 0` with the MTF-01 mounted in INAV orientation inverts both flow axes; LOITER runs away and flips after 5 s. Right: `FLOW_ORIENT_YAW 18000` and `GPS1_TYPE 0`, 54.6 s LOITER hover. Data `data/s3_loiter_20261202.csv`, `data/s3b_loiter_20261202.csv`; figure `make_figures.py`. |
| <a href="../flight_tests/2026-11-26_gps_static/figures/fig1_track.png"><img src="../flight_tests/2026-11-26_gps_static/figures/fig1_track.png" width="320" alt="GPS track"></a> | 10 min static GPS track, metres from the mean position (labels in Chinese). `analyze.py` rebuilds all figures and `results.json` from `../2026-11-25_first_flights/data/e3_gps_static_20261125_145125.csv`. |

## Experiment reports (twin, Gazebo, optimisation)

### Report 1 — Digital twin of the ECPS 295 drone and the MiniFly v0 → v4 evolution

Document: [`reports/01_twin_and_minifly.en.md`](../reports/01_twin_and_minifly.en.md)

| Diagram | Type | Section |
|---|---|---|
| — | flowchart | [1. The twin](../reports/01_twin_and_minifly.en.md#1-the-twin) |

| Figure | What it shows |
|---|---|
| <a href="../reports/figures/fig1_version_ladder.png"><img src="../reports/figures/fig1_version_ladder.png" width="320" alt="Version ladder"></a> | Figure 1. Wall approaches (E2, n = 32 per step) and low-box patrols (E1, n = 20/50), no GPS. Contact drops to 0 % when LCb arrives in v2.1, and the minimum clearance to the wall rises from −0.10 m to ≈ 0.65 m. |

### Report 2 — Flying without GPS: optical flow, the low-box problem and route B

Document: [`reports/02_gps_free_navigation.en.md`](../reports/02_gps_free_navigation.en.md)

| Figure | What it shows |
|---|---|
| <a href="../reports/figures/fig5_s7e_route_b.png"><img src="../reports/figures/fig5_s7e_route_b.png" width="320" alt="Route B and v4"></a> | Figure 2. S7e, 5 random low-box cages per group, no GPS. Route B takes FC landings from 4/5 to 0/5 and the median height error from ~1 m to 0.1 m. v4 adds a second layer: fewer contacts and a third of the time over boxes. |
| <a href="../reports/figures/fig4_e3_fault_injection.png"><img src="../reports/figures/fig4_e3_fault_injection.png" width="320" alt="Fault injection"></a> | Figure 3. Fault at t = 30 s, 10 low-box cages each, paired exact McNemar. |

### Report 3 — S8 ablation: 1,260 closed-loop flights on the final-hardware twin

Document: [`reports/03_s8_ablation.en.md`](../reports/03_s8_ablation.en.md)

| Figure | What it shows |
|---|---|
| <a href="../reports/figures/fig2_e1_ablation_forest.png"><img src="../reports/figures/fig2_e1_ablation_forest.png" width="320" alt="E1 forest plot"></a> | Figure 1. Paired difference to the full system (full: 1.07 contacts/100 m [0.44, 1.87], 82 % success [70, 92]). Blue: Holm p < 0.05. |
| <a href="../reports/figures/fig3_e2_wall_clearance.png"><img src="../reports/figures/fig3_e2_wall_clearance.png" width="320" alt="E2 clearance"></a> | Figure 2. Minimum clearance per run (32 per condition). Only conditions without LCb, and the upstream brain, ever touch the wall. The finer components (caution, brake memory, LCn) are each worth 6–8 cm of margin. |

### Report 4 — Optimising the MiniFly decoder with CMA-ES, and what the controls say

Document: [`reports/04_cmaes_optimisation.en.md`](../reports/04_cmaes_optimisation.en.md)

| Figure | What it shows |
|---|---|
| <a href="../reports/figures/fig6_cmaes_convergence.png"><img src="../reports/figures/fig6_cmaes_convergence.png" width="320" alt="CMA-ES convergence"></a> | Figure 1. Fitness per generation for es2 (default bounds) and es3 (bounds widened where es2's optimum sat on a bound). Grey: hand-tuned v3_2 on the same worlds; orange dots: distribution mean on the hold-out set. |
| <a href="../reports/figures/fig7_cage20_gazebo.png"><img src="../reports/figures/fig7_cage20_gazebo.png" width="320" alt="cage20"></a> | Figure 2. Gazebo cage20, GPS, 120 s patrols, 32 seeds per version. Left: runs with contact. Middle: coverage. Right: why es3 covers less. |
| <a href="../reports/figures/fig8_a1_control_arms.png"><img src="../reports/figures/fig8_a1_control_arms.png" width="320" alt="Control arms"></a> | Figure 3. Fast-twin hold-out results at each arm's best generation. Shuffle = Maslov–Sneppen edge swaps that keep in/out degree and weight sign exactly. |

### Report 5 — Hardware alignment: re-doing the RL pipeline under the real sensor set

Document: [`reports/05_hardware_alignment.en.md`](../reports/05_hardware_alignment.en.md)

| Figure | What it shows |
|---|---|
| <a href="../reports/figures/fig9_h1_lowbox_reliability.png"><img src="../reports/figures/fig9_h1_lowbox_reliability.png" width="320" alt="Lowbox reliability"></a> | Figure 1. Left: runs with contact on lowbox_s0–49 (ROG). Right: split-half reliability of each metric across the 8 calibration models — draw two random halves of the 50 worlds and correlate the model means. |
| <a href="../reports/figures/fig10_h3_acceptance.png"><img src="../reports/figures/fig10_h3_acceptance.png" width="320" alt="H3 acceptance"></a> | Figure 2. H3 on the server: paired differences against v4 on lowbox_s0–49, 32 wall approaches and cage20 × 32. |
| <a href="../reports/figures/fig16_c1_efference.png"><img src="../reports/figures/fig16_c1_efference.png" width="320" alt="C1"></a> | Figure 3. Left: twin, empty field (32 × 120 s). Right: Gazebo, v4 vs v4_eff paired on the same worlds and seeds. |

### Report 6 — Does the connectome matter? Control arms and out-of-distribution tests under the real sensor set

Document: [`reports/06_connectome_controls_ood.en.md`](../reports/06_connectome_controls_ood.en.md)

| Figure | What it shows |
|---|---|
| <a href="../reports/figures/fig11_c0_c2_hw.png"><img src="../reports/figures/fig11_c0_c2_hw.png" width="320" alt="C0 C2"></a> | Figure 1. Server Gazebo, 574 runs paired with v4 (left, middle), and the fast-twin prescreen with the same arms (right, 2,782 episodes). |
| <a href="../reports/figures/fig12_bypass_vs_intact.png"><img src="../reports/figures/fig12_bypass_vs_intact.png" width="320" alt="Bypass vs intact"></a> | Figure 2. Each dot is one CMA seed. Left: best hold-out fitness (selected on the hold-out set, so biased upward). Middle: independent twin test on 150 lowbox episodes outside the selection set. Right: Gazebo, ROG, lowbox_s0–49 paired with v4. |
| <a href="../reports/figures/fig13_twin_gazebo_transfer.png"><img src="../reports/figures/fig13_twin_gazebo_transfer.png" width="320" alt="Transfer"></a> | Figure 3. Left: per configuration, twin vs Gazebo runs with contact (Spearman ρ = 0.75, p = 0.0009). Right: the cost of bypass — more false turns in an empty field (c4_s6: 6.4/min). |
| <a href="../reports/figures/fig15_c4_h2_curves.png"><img src="../reports/figures/fig15_c4_h2_curves.png" width="320" alt="Curves"></a> | Figure 4. Hold-out fitness during optimisation. Bypass starts better and stays better; most of its gains are already present by generation 4. Many bypass gains end at a bound (c0 = 60, k_flow = 3, th_gf = 0). |
| <a href="../reports/figures/fig14_ood.png"><img src="../reports/figures/fig14_ood.png" width="320" alt="OOD"></a> | Figure 5. Change in runs with contact relative to in-distribution, per seed. The test asked by FLYNN-style arguments: if the connectome helps, intact should degrade less. |

### Report 7 — Range sensing and a safety shield: closing the lowbox gap

Document: [`reports/07_range_sensing_shield.en.md`](../reports/07_range_sensing_shield.en.md)

| Figure | What it shows |
|---|---|
| <a href="../reports/figures/fig17_contact_diagnosis.png"><img src="../reports/figures/fig17_contact_diagnosis.png" width="320" alt="Contact diagnosis"></a> | Figure 1. What the contacts look like, twin lowbox, 150 episodes per model (`rl/diag_contacts.py`). S3 removes the backing, turning and hovering contacts. What remains is forward flight into an obstacle that was in view: it is seen too late, not missed. |
| <a href="../reports/figures/fig18_shield_screen.png"><img src="../reports/figures/fig18_shield_screen.png" width="320" alt="Shield screen"></a> | Figure 2. Safety, coverage cost and shield intervention for each configuration, fast twin. |
| <a href="../reports/figures/fig19_gazebo_shield.png"><img src="../reports/figures/fig19_gazebo_shield.png" width="320" alt="Gazebo shield"></a> | Figure 3. Gazebo lowbox, paired with v4 on the same 50 worlds and brain seeds. |
| <a href="../reports/figures/fig21_n3_cma.png"><img src="../reports/figures/fig21_n3_cma.png" width="320" alt="N3"></a> | Figure 4. Mac mini, seed 1 with the s5 shield, 20 generations × 14 candidates × 16 episodes. |

### Report 8 — Mushroom-body plasticity (stage E): a negative result

Document: [`reports/08_mushroom_body.en.md`](../reports/08_mushroom_body.en.md)

| Figure | What it shows |
|---|---|
| <a href="../reports/figures/fig20_mb_stage_e.png"><img src="../reports/figures/fig20_mb_stage_e.png" width="320" alt="Stage E"></a> | Figure 1. Left and middle: runs with contact per lifetime, learned g vs shuffled g (8 lifetimes per setting, frozen test). Right: training episodes with contact in the first vs the second half of each lifetime. |

### ECPS 295 experiment reports · 实验报告

Document: [`reports/README.md`](../reports/README.md)

| Figure | What it shows |
|---|---|
| <a href="../reports/figures/fig1_version_ladder.png"><img src="../reports/figures/fig1_version_ladder.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig2_e1_ablation_forest.png"><img src="../reports/figures/fig2_e1_ablation_forest.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig3_e2_wall_clearance.png"><img src="../reports/figures/fig3_e2_wall_clearance.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig4_e3_fault_injection.png"><img src="../reports/figures/fig4_e3_fault_injection.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig5_s7e_route_b.png"><img src="../reports/figures/fig5_s7e_route_b.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig6_cmaes_convergence.png"><img src="../reports/figures/fig6_cmaes_convergence.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig7_cage20_gazebo.png"><img src="../reports/figures/fig7_cage20_gazebo.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig8_a1_control_arms.png"><img src="../reports/figures/fig8_a1_control_arms.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig9_h1_lowbox_reliability.png"><img src="../reports/figures/fig9_h1_lowbox_reliability.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig10_h3_acceptance.png"><img src="../reports/figures/fig10_h3_acceptance.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig11_c0_c2_hw.png"><img src="../reports/figures/fig11_c0_c2_hw.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig12_bypass_vs_intact.png"><img src="../reports/figures/fig12_bypass_vs_intact.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig13_twin_gazebo_transfer.png"><img src="../reports/figures/fig13_twin_gazebo_transfer.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig14_ood.png"><img src="../reports/figures/fig14_ood.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig15_c4_h2_curves.png"><img src="../reports/figures/fig15_c4_h2_curves.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig16_c1_efference.png"><img src="../reports/figures/fig16_c1_efference.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig17_contact_diagnosis.png"><img src="../reports/figures/fig17_contact_diagnosis.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig18_shield_screen.png"><img src="../reports/figures/fig18_shield_screen.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig19_gazebo_shield.png"><img src="../reports/figures/fig19_gazebo_shield.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig20_mb_stage_e.png"><img src="../reports/figures/fig20_mb_stage_e.png" width="320" alt=""></a> |  |
| <a href="../reports/figures/fig21_n3_cma.png"><img src="../reports/figures/fig21_n3_cma.png" width="320" alt=""></a> |  |

## Gazebo result sets

### Gazebo target-tracking tests (2026-10-18/19)

Document: [`gazebo/trk_results/README.md`](../gazebo/trk_results/README.md)

| Figure | What it shows |
|---|---|
| <a href="../gazebo/trk_results/figures/fig1_pass_fail.png"><img src="../gazebo/trk_results/figures/fig1_pass_fail.png" width="320" alt="Pass / fail of every tracking run for trk1, trk2 and trk3, by world and start variant"></a> | Figure 1. Pass / fail of each of the 42 runs per version, by world and start variant k (k0, k1: track start at 6 s; k2: at 20 s); cage10 is included here (trk1 0/3, trk2 2/3, trk3 3/3). Source: matrix_trk1.log, matrix_trk2.log, matrix_trk3.log; script: make_figures.py. |
| <a href="../gazebo/trk_results/figures/fig2_end_distance.png"><img src="../gazebo/trk_results/figures/fig2_end_distance.png" width="320" alt="End distance to the marker for the three versions"></a> | Figure 2. Distance to the marker at the end of each run, with the 0.6-1.5 m pass window. Source: matrix_trk1.log, matrix_trk2.log, matrix_trk3.log; script: make_figures.py. |
| <a href="../gazebo/trk_results/figures/fig3_arrival_time.png"><img src="../gazebo/trk_results/figures/fig3_arrival_time.png" width="320" alt="Time from track start to arrival for the three versions"></a> | Figure 3. Time from track start to ARRIVED for the runs that arrived. Source: matrix_trk1.log, matrix_trk2.log, matrix_trk3.log; script: make_figures.py. |
| <a href="../gazebo/trk_results/figures/fig4_estimate_error.png"><img src="../gazebo/trk_results/figures/fig4_estimate_error.png" width="320" alt="Median range and bearing error per run"></a> | Figure 4. Median range and bearing error of the marker estimate per run, against simulator truth. Source: matrix_trk1.log, matrix_trk2.log, matrix_trk3.log; script: make_figures.py. |
| <a href="../gazebo/trk_results/figures/fig5_min_clearance.png"><img src="../gazebo/trk_results/figures/fig5_min_clearance.png" width="320" alt="Minimum clearance per run"></a> | Figure 5. Minimum clearance during each run (no contacts, no near misses in any of the 126 runs). Source: matrix_trk1.log, matrix_trk2.log, matrix_trk3.log; script: make_figures.py. |

### FlyDrones × ECPS295：MiniFly 与系统改进的消融实验报告（S8a）

Document: [`results/ablation_2026-10-06/REPORT_zh.md`](../results/ablation_2026-10-06/REPORT_zh.md)

| Figure | What it shows |
|---|---|
| <a href="../results/ablation_2026-10-06/figures/fig5_thermal_rtf.png"><img src="../results/ablation_2026-10-06/figures/fig5_thermal_rtf.png" width="320" alt="16 小时硬件温度记录与 E1 各次运行的 RTF 分布"></a> | 图 5。左：CPU 和 GPU 温度记录（1,917 次采样）；右：E1 各次运行的 RTF 分布，虚线为 0.95 的有效性阈值。数据：thermal.csv、e1.csv；脚本：make_figures.py。 |
| <a href="../results/ablation_2026-10-06/figures/fig1_e1_outcomes.png"><img src="../results/ablation_2026-10-06/figures/fig1_e1_outcomes.png" width="320" alt="E1 每个条件下三类运行结果的占比：成功、撞击、飞控强制降落"></a> | 图 1。E1 中每个条件的运行结果占比（成功 / 撞击 / 飞控强制降落），按成功率排序。数据：e1.csv；脚本：make_figures.py。 |
| <a href="../results/ablation_2026-10-06/figures/fig2_e1_path_overbox.png"><img src="../results/ablation_2026-10-06/figures/fig2_e1_path_overbox.png" width="320" alt="E1 九个 n = 50 条件的航程和停在箱子上方时间，含 95% bootstrap 置信区间和单次运行"></a> | 图 2。E1 九个 n = 50 条件的航程与停在箱子上方的时间（均值、95% bootstrap 置信区间、单次运行）。数据：e1.csv；脚本：make_figures.py。 |
| <a href="../results/ablation_2026-10-06/figures/fig3_e1_altitude.png"><img src="../results/ablation_2026-10-06/figures/fig3_e1_altitude.png" width="320" alt="E1 各条件的最高真实高度，含 1.3 m 硬围栏"></a> | 图 3。E1 中与高度控制相关的条件的最高真实高度（箱线图加单次运行），虚线为 1.3 m 硬围栏。数据：e1.csv；脚本：make_figures.py。 |
| <a href="../results/ablation_2026-10-06/figures/fig4_e2_onset_vs_min.png"><img src="../results/ablation_2026-10-06/figures/fig4_e2_onset_vs_min.png" width="320" alt="E2 各条件逃逸起点间距与最小间距的关系"></a> | 图 4。E2 各条件的逃逸起点间距与最小间距（每点为 32 次运行的均值）。数据：e2.csv；脚本：make_figures.py。 |

### slew 修复后的复核：S8 消融是否受影响，以及手工模型与 RL 解码器的对比

Document: [`results/slewfix_2026-10-07/REPORT_zh.md`](../results/slewfix_2026-10-07/REPORT_zh.md)

| Figure | What it shows |
|---|---|
| <a href="../results/slewfix_2026-10-07/figures/fig1_before_after.png"><img src="../results/slewfix_2026-10-07/figures/fig1_before_after.png" width="320" alt="同一条件修复前后的撞击、成功率和墙前最小间距"></a> | 图 1。同一条件、同一世界和种子下，slew 修复前后的 E1 撞击、E1 成功率和 E2 最小间距（条件均值）。数据：A2_e1_bug.csv、A2_e1_fixed.csv、A2_e2_bug.csv、A2_e2_fixed.csv；脚本：make_figures.py。 |
| <a href="../results/slewfix_2026-10-07/figures/fig2_lowbox_models.png"><img src="../results/slewfix_2026-10-07/figures/fig2_lowbox_models.png" width="320" alt="lowbox 中八个模型的撞击、成功率和停在箱子上方的时间"></a> | 图 2。lowbox（n = 30）中八个模型的每 100 m 撞击、成功率（Wilson 95% 区间）和停在箱子上方的时间。数据：B_low_vs_v4.csv；脚本：make_figures.py。 |
| <a href="../results/slewfix_2026-10-07/figures/fig3_cage20_models.png"><img src="../results/slewfix_2026-10-07/figures/fig3_cage20_models.png" width="320" alt="cage20 中八个模型的撞击、有接触的运行占比和险情"></a> | 图 3。cage20（n = 32）中八个模型的每 100 m 撞击、有接触的运行占比（Wilson 95% 区间）和每次运行险情数。数据：B_cage_vs_v4.csv；脚本：make_figures.py。 |
| <a href="../results/slewfix_2026-10-07/figures/fig4_wall_models.png"><img src="../results/slewfix_2026-10-07/figures/fig4_wall_models.png" width="320" alt="墙体接近中八个模型的最小间距和逃逸起点间距"></a> | 图 4。墙体接近（n = 32）中八个模型的最小间距和逃逸起点间距（均值、95% bootstrap 置信区间、单次运行）。数据：B_wall_vs_v4.csv；脚本：make_figures.py。 |
| <a href="../results/slewfix_2026-10-07/figures/fig5_coverage_vs_contacts.png"><img src="../results/slewfix_2026-10-07/figures/fig5_coverage_vs_contacts.png" width="320" alt="两个场景中各模型的覆盖率与每 100 m 撞击"></a> | 图 5。lowbox 与 cage20 中各模型的覆盖率与每 100 m 撞击（每点为一个模型的均值）。数据：B_low_vs_v4.csv、B_cage_vs_v4.csv；脚本：make_figures.py。 |

### Gazebo ground-console session (2026-10-21)

Document: [`scripts/gzc/README.md`](../scripts/gzc/README.md)

| Diagram | Type | Section |
|---|---|---|
| — | flowchart | [How the scripts chain](../scripts/gzc/README.md#how-the-scripts-chain) |

### Hover-precision tests (feat/hover)

Document: [`scripts/hover/README.md`](../scripts/hover/README.md)

| Diagram | Type | Section |
|---|---|---|
| — | flowchart | [How the scripts chain](../scripts/hover/README.md#how-the-scripts-chain) |

## ArduPilot SITL bench studies

### 用 GPS 和罗盘改善悬停漂移：仿真研究报告

Document: [`experiments/gps_hover_20261123/report.md`](../experiments/gps_hover_20261123/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/gps_hover_20261123/figures/fig1_round1_heatmap.png"><img src="../experiments/gps_hover_20261123/figures/fig1_round1_heatmap.png" width="320" alt="第 1 轮 5 分钟悬停的最大偏移热图"></a> | 图1. 第 1 轮 5 分钟悬停各格的最大偏移中位数热图（行=方案，列=GPS 质量，三块=光流噪声）：偏移主要由 GPS 质量决定（好 0.5–0.7 / 中 1.2–1.4 / 差 2.1–2.5 m），F 与纯光流侧的 FV 不随 GPS 变化。数据来源：results_all.csv；脚本：make_figures.py。 |
| <a href="../experiments/gps_hover_20261123/figures/fig2_h15_heatmap.png"><img src="../experiments/gps_hover_20261123/figures/fig2_h15_heatmap.png" width="320" alt="15 分钟悬停最大偏移热图"></a> | 图2. 15 分钟悬停 14 个方案 × 9 格的最大偏移中位数热图（即上表）：飞控融合 GPS 的方案（G/A20）偏移只随 GPS 质量变化，伴机慢修正各格都在 F 与 GPS 质量决定的包络之内。数据来源：results_h15_.csv；脚本：make_figures.py。 |
| <a href="../experiments/gps_hover_20261123/figures/fig3_drift_vs_noise.png"><img src="../experiments/gps_hover_20261123/figures/fig3_drift_vs_noise.png" width="320" alt="偏移随光流噪声的变化"></a> | 图3. 五个代表方案的最大偏移中位数随光流噪声的变化（三块=GPS 质量）：G 几乎水平（好 0.9 / 中 2.2 / 差 4.0 m，与光流无关），F 随噪声线性上升，慢修正方案介于两者之间。数据来源：results_h15_.csv；脚本：make_figures.py。 |
| <a href="../experiments/gps_hover_20261123/figures/fig4_h15_n15_dists.png"><img src="../experiments/gps_hover_20261123/figures/fig4_h15_n15_dists.png" width="320" alt="N15 各方案的逐次分布"></a> | 图4. 光流噪声 N15 时各方案每次运行的最大偏移分布（圆点 n=10，横线=中位数）：同一方案格内的散布约 ±0.5 m，比多数方案间的差别还大，与 3.3 节的重复性结论一致。数据来源：results_h15_.csv；脚本：make_figures.py。 |
| <a href="../experiments/gps_hover_20261123/figures/fig5_repeatability.png"><img src="../experiments/gps_hover_20261123/figures/fig5_repeatability.png" width="320" alt="D 与 J 配对差值的分布"></a> | 图5. 三个时间常数下 D 与 J 同条件配对差值绝对值的分布（每格 90 对，橙线=中位数 0.33/0.31/0.40 m）：算法完全相同、随机序列相同的两次运行仍差约 0.3 m，尾部可达 3–5 m。数据来源：results_h15_.csv（D10_* 与 J10_* 按重复编号配对）；脚本：make_figures.py。 |
| <a href="../experiments/gps_hover_20261123/figures/fig6_merged_vs_F.png"><img src="../experiments/gps_hover_20261123/figures/fig6_merged_vs_F.png" width="320" alt="合并慢修正与 F 的逐次配对比较"></a> | 图6. 四个候选方案按重复编号合并后与 F 的逐次配对（蓝=F，橙=合并慢修正，灰线连接同一次重复；F 不用 GPS，三个 GPS 列重复同一组 F 数据）：没有任何一格稳定地一侧占优，与上表 p 均 > 0.05 一致。数据来源：results_h15_.csv；脚本：make_figures.py。 |
| <a href="../experiments/gps_hover_20261123/figures/fig7_faults.png"><img src="../experiments/gps_hover_20261123/figures/fig7_faults.png" width="320" alt="故障测试的逐次分布"></a> | 图7. 六种故障下四个方案每次运行的最大偏移（n=8/格）：只有 G 在两种 GPS 丢失故障下整体抬高（16/16 未完成），伴机慢修正与 F 的分布重叠；罗盘干扰对四个方案影响都不大。数据来源：results_ft_.csv；脚本：make_figures.py。 |
| <a href="../experiments/gps_hover_20261123/figures/fig8_compass.png"><img src="../experiments/gps_hover_20261123/figures/fig8_compass.png" width="320" alt="罗盘方案航向变化与位置偏移"></a> | 图8. 四个罗盘方案的悬停航向变化（左，n=30/方案）与最大偏移（右，按光流噪声分三组）：无罗盘 F0 的航向变化中位约 103°（各次 30–180°），有罗盘的三个方案位置偏移分布与 F0 重叠。数据来源：results_h15_.csv（F0/F/FM2/FM6）；脚本：make_figures.py。 |

### Gazebo console verification: planner on / off (2026-10-22)

Document: [`experiments/gzc/README.md`](../experiments/gzc/README.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/gzc/figures/fig1_routes_completed.png"><img src="../experiments/gzc/figures/fig1_routes_completed.png" width="320" alt="Routes completed and not completed per route kind, planner off and on"></a> | Figure 1. Routes finished according to the console log, per route kind, planner off (hatched) and on; the label is finished / flown. Source: verify/pv_result.json; script: make_figures.py. |
| <a href="../experiments/gzc/figures/fig2_min_clearance.png"><img src="../experiments/gzc/figures/fig2_min_clearance.png" width="320" alt="Minimum Gazebo-truth clearance of every route, per route kind and condition"></a> | Figure 2. Minimum truth clearance to a box during each route, per route kind (left: planner off, right: planner on); routes with a contact episode are marked. Source: verify/pv_result.json; script: make_figures.py. |
| <a href="../experiments/gzc/figures/fig3_planning_time.png"><img src="../experiments/gzc/figures/fig3_planning_time.png" width="320" alt="Planner call time: median, 99th percentile and maximum of every planner-on session"></a> | Figure 3. Planner call time of each planner-on session (median, 99th percentile, maximum), log scale. Source: verify/pv_result.json; script: make_figures.py. |
| <a href="../experiments/gzc/figures/fig4_truth_waypoints.png"><img src="../experiments/gzc/figures/fig4_truth_waypoints.png" width="320" alt="Share of route waypoints reached by the truth-based rule, per route kind and condition"></a> | Figure 4. Share of route waypoints the EKF position came within 0.5 m of (or of the nearest safe point), per route kind and condition; the label is reached / waypoints. Source: verify/pv_truth.json; script: make_figures.py. |
| <a href="../experiments/gzc/figures/fig5_reach_vs_fence.png"><img src="../experiments/gzc/figures/fig5_reach_vs_fence.png" width="320" alt="Share of waypoints reached against the distance of the waypoint to the fence"></a> | Figure 5. Share of waypoints reached, grouped by the waypoint's distance to the fence. Source: verify/pv_truth.json; script: make_figures.py. |

### misc: a thermal logger and two low-box job lists

Document: [`experiments/misc/README.md`](../experiments/misc/README.md)

| Diagram | Type | Section |
|---|---|---|
| — | flowchart | [How the scripts chain](../experiments/misc/README.md#how-the-scripts-chain) |

| Figure | What it shows |
|---|---|
| <a href="../experiments/misc/figures/fig1_planned_groups.png"><img src="../experiments/misc/figures/fig1_planned_groups.png" width="320" alt="Planned runs per tag group for the two job lists"></a> | Figure 1. Planned runs per tag group in the two job lists (the plan, not results). Source: h1_lowbox30_49.txt, h3_rog_lowbox.txt; script: make_figures.py. |

### Cage-net detection from the forward camera (2026-12-04)

Document: [`experiments/net_detect_20261204/report.md`](../experiments/net_detect_20261204/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/net_detect_20261204/figures/fig1_approach.png"><img src="../experiments/net_detect_20261204/figures/fig1_approach.png" width="320" alt="Lattice cells per frame along the approach that ended in the net"></a> | Approach of 2026-12-03 15:25, one point per analysed frame (10 Hz). Below about 0.55 m from the contact point the mesh is resolved and the count passes 8; the net is reported at 0.51 m, 2.4 s before the contact. Close to the contact the cells become few and large. |
| <a href="../experiments/net_detect_20261204/figures/fig2_frames.png"><img src="../experiments/net_detect_20261204/figures/fig2_frames.png" width="320" alt="Four camera frames of the approach with the lattice cells marked"></a> | Camera frames of the same approach. Orange: pixels inside lattice cells. The cells are found where the net stands in front of the bright building, not in front of the dark lawn. |
| <a href="../experiments/net_detect_20261204/figures/fig3_all_frames.png"><img src="../experiments/net_detect_20261204/figures/fig3_all_frames.png" width="320" alt="Cell counts of all in-flight frames, away from the nets and while a net is reported"></a> | All 7442 frames. Blue: frames outside the five checked moments. Orange: frames while a net is reported (a report holds through gaps, so low counts appear there too). |
| <a href="../experiments/net_detect_20261204/figures/fig4_sim_headon.png"><img src="../experiments/net_detect_20261204/figures/fig4_sim_headon.png" width="320" alt="Least distance to the net per flight, by brain and net layer, for two strand thicknesses"></a> | Gazebo, one dot per flight. With the looming-blind brain and the layer off the drone flies into the net every time, as on 2026-12-03. With the layer on it stops 0.3 to 0.65 m from the net. |
| <a href="../experiments/net_detect_20261204/figures/fig5_sim_stop.png"><img src="../experiments/net_detect_20261204/figures/fig5_sim_stop.png" width="320" alt="Distance to the net at the first report against the least distance in the next 4 s"></a> | The drone travels 0.10 to 0.17 m after the first report at 0.25 m/s. A report 0.4 m from the net (body centre) still leaves the prop tips 0.1 m clear; below 0.3 m there is nothing left. |
| <a href="../experiments/net_detect_20261204/figures/fig6_sim_width.png"><img src="../experiments/net_detect_20261204/figures/fig6_sim_width.png" width="320" alt="Distance to the net at the first hit, by analysis width and strand thickness"></a> | Gazebo. At 320 px the mesh is resolved from almost twice as far as in the brain's 192 px frame, and nets too faint for 192 px are seen. The rendered frame is perfectly sharp; whether the real camera gains as much is not known. |

### Person detection and following from the forward camera (2026-12-06)

Document: [`experiments/person_follow_20261206/report.md`](../experiments/person_follow_20261206/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/person_follow_20261206/figures/fig1_lens.png"><img src="../experiments/person_follow_20261206/figures/fig1_lens.png" width="320" alt="Image shift per degree of yaw against the distance from the image centre, with the fitted lens"></a> | Image shift per degree of yaw in 11 vertical strips of the 192 px frame: one small dot per turn, large dots the medians. Black: the fitted lens. Orange: what the 70 deg of the marker config and the 120 deg Gazebo camera would give. |
| <a href="../experiments/person_follow_20261206/figures/fig2_detector_rate.png"><img src="../experiments/person_follow_20261206/figures/fig2_detector_rate.png" width="320" alt="Advances on a near person and time on the right person against the detector's rate, first and final version"></a> | Logic Monte Carlo, 200 flights of 90 s per bar, stand-in detector with 10 % misses. Left: flights in which the drone flew forward with a person within 1.5 m and 45 deg of the nose. Right: share of the time after the first lock with the estimate within 0.7 m of the person first locked on. |
| <a href="../experiments/person_follow_20261206/figures/fig4_gz_flights.png"><img src="../experiments/person_follow_20261206/figures/fig4_gz_flights.png" width="320" alt="Per scenario: time on the person first locked on, and the nearest the drone came to anybody"></a> | One point per flight. Filled: the first batch (the code as committed). Hollow: after the fixes (the final code of 12-06 and the code of 12-07; the forced-escape flights are not in the figure). `cross` at 5 Hz moves from 26 % to over 99 %; the hollow point at 42 % in `pair` is a lock on the other person after a search. The nearest distances of the approach scenarios (0.6 m) are set by the script: the person walks up to there. |
| <a href="../experiments/person_follow_20261206/figures/fig3_gz_static_range.png"><img src="../experiments/person_follow_20261206/figures/fig3_gz_static_range.png" width="320" alt="Distance read against the true distance for four body heights"></a> | Distance read by the layer (window around the hint) against the true distance from the camera, median of 9 frames per point. The layer assumes a body height of 1.7 m. |

### rl_h2: Gazebo job lists, chain scripts and patch scripts (hover / hold / PIL work)

Document: [`experiments/rl_h2/README.md`](../experiments/rl_h2/README.md)

| Diagram | Type | Section |
|---|---|---|
| — | flowchart | [How the scripts chain](../experiments/rl_h2/README.md#how-the-scripts-chain) |
| — | flowchart | [How the scripts chain](../experiments/rl_h2/README.md#how-the-scripts-chain) |

| Figure | What it shows |
|---|---|
| <a href="../experiments/rl_h2/figures/fig1_planned_runs.png"><img src="../experiments/rl_h2/figures/fig1_planned_runs.png" width="320" alt="Planned runs per job list and world family as a heat map"></a> | Figure 1. Planned runs per job list and world family (the plan, not results). Textured and texture-free lowbox worlds are the bulk; cage20 appears as 8 runs per batch. Source: *_matrix.txt, n3a/*, hv/*; script: make_figures.py. |

### rl_trk: TargetTrack matrix scripts that were not already under `gazebo/`

Document: [`experiments/rl_trk/README.md`](../experiments/rl_trk/README.md)

| Diagram | Type | Section |
|---|---|---|
| — | flowchart | [How the scripts chain](../experiments/rl_trk/README.md#how-the-scripts-chain) |

### ECPS295 新硬件架构安全性消融仿真报告

Document: [`experiments/sitl_bench/abl/report.md`](../experiments/sitl_bench/abl/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/abl/heat_unsafe.png"><img src="../experiments/sitl_bench/abl/heat_unsafe.png" width="320" alt="不安全比例"></a> | 不安全比例 |
| <a href="../experiments/sitl_bench/abl/box_lat_alt.png"><img src="../experiments/sitl_bench/abl/box_lat_alt.png" width="320" alt="横向偏移与高度"></a> | 横向偏移与高度 |

### ablation tables

Document: [`experiments/sitl_bench/abl/tables.md`](../experiments/sitl_bench/abl/tables.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/abl/figures/fig1_arm_outcomes.png"><img src="../experiments/sitl_bench/abl/figures/fig1_arm_outcomes.png" width="320" alt="各控制器配置的结果类别比例"></a> | 图 1. 各控制器配置在全部故障下的结果类别比例（正常 / 不安全 / 降级 / 中止 / 地面已解锁）。数据来源：all_runs.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/abl/figures/fig2_unsafe_rate.png"><img src="../experiments/sitl_bench/abl/figures/fig2_unsafe_rate.png" width="320" alt="各控制器配置的不安全结果率"></a> | 图 2. 各控制器配置被判为“不安全”的运行占比，柱上为运行次数。数据来源：all_runs.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/abl/figures/fig3_altitude_spread.png"><img src="../experiments/sitl_bench/abl/figures/fig3_altitude_spread.png" width="320" alt="主要配置的最大高度逐次分布"></a> | 图 3. FULL、NOGUARD、BARE 三个配置每次运行的最大高度，黑线为中位数。数据来源：all_runs.csv；脚本：make_figures.py。 |

### 任务 C：用 ArUco 绝对位置消除光流漂移（abs_fix，2026-11-19，ROG 本机）

Document: [`experiments/sitl_bench/abs_fix/report.md`](../experiments/sitl_bench/abs_fix/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/abs_fix/figures/fig2_hover_correction.png"><img src="../experiments/sitl_bench/abs_fix/figures/fig2_hover_correction.png" width="320" alt="不同修正方法下的悬停漂移"></a> | 图 1. 无修正和不同修正条件下，悬停 120 秒期间的最大偏离。数据来源：report.md §1.2 表“实测：两种方法把漂移从多少降到多少”；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/abs_fix/figures/fig1_uncorrected_altitude.png"><img src="../experiments/sitl_bench/abs_fix/figures/fig1_uncorrected_altitude.png" width="320" alt="不同高度下无修正的悬停与正方形误差"></a> | 图 2. 不同飞行高度下悬停最大偏离和正方形航线跟踪 RMS；标记为中位数，误差线两端为表中的最小值和最大值（每个高度 3 次，因中位数偏向一端，误差线上下不对称）。数据来源：report.md §1.6 表；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/abs_fix/figures/fig3_square_tracking.png"><img src="../experiments/sitl_bench/abs_fix/figures/fig3_square_tracking.png" width="320" alt="正方形路线各修正条件的跟踪 RMS"></a> | 图 3. 基线、四角 ExtNav 和四角 ExtPos 条件下正方形航线的逐次跟踪 RMS。数据来源：results.csv；脚本：make_figures.py。 |

### Rehearsal of the 2026-11-19 no-GPS AUTO mission (SITL, runs r3 - r6)

Document: [`experiments/sitl_bench/field1119/README.md`](../experiments/sitl_bench/field1119/README.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/field1119/figures/fig1_waypoints_xy.png"><img src="../experiments/sitl_bench/field1119/figures/fig1_waypoints_xy.png" width="320" alt="Position when waypoints 2 to 5 were reported reached, four runs, against the 1 m square"></a> | Figure 1. Position (x ahead, y right of the start point) when mission items 2-5 were reported REACHED, one marker per run and item, against the commanded 1 m square. All 16 points lie within 0.1 m of a corner; the four runs overlap. Source: run_r3.log ... run_r6.log; script: make_figures.py. |
| <a href="../experiments/sitl_bench/field1119/figures/fig2_altitude_per_item.png"><img src="../experiments/sitl_bench/field1119/figures/fig2_altitude_per_item.png" width="320" alt="Altitude at each mission item for the four runs"></a> | Figure 2. Altitude when each mission item was reported reached. The takeoff item reports 1.09-1.12 m although 0.6 m or 0.8 m was commanded; the four waypoints then sit 0.07-0.11 m above the commanded altitude. r4 and r5 (same settings of altitude and speed) overlap. Source: run_r3.log ... run_r6.log; script: make_figures.py. |
| <a href="../experiments/sitl_bench/field1119/figures/fig3_loiter_test.png"><img src="../experiments/sitl_bench/field1119/figures/fig3_loiter_test.png" width="320" alt="LOITER take-off test before the AUTO mission"></a> | Figure 3. Manual LOITER take-off test of each run: altitude after the climb phase, peak altitude with the stick centred, altitude at the end of the 15 s hover. r3 did not arm (no peak logged). Source: run_r3.log ... run_r6.log; script: make_figures.py. |

### 加装 GPS + 罗盘后的定位架构：SITL 研究报告（2026-11-19，ROG，实例 I20–I23）

Document: [`experiments/sitl_bench/gps_flow/report.md`](../experiments/sitl_bench/gps_flow/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/gps_flow/figures/fig1_compass.png"><img src="../experiments/sitl_bench/gps_flow/figures/fig1_compass.png" width="320" alt="罗盘误差与光流跟踪 RMS 的关系"></a> | 图1. 每次运行的飞行中航向误差变化（横轴，对数）与跟踪 RMS（纵轴）：恒偏 10°/20° 与无罗盘聚在左下（0.05–0.10 m），随油门变化的电机干扰（FMmot2/FMmot6）沿对角线上移，跟踪误差随航向误差变化增大而增大。数据来源：results.csv（F0/FM/FMdec10/FMdec20/FMmot2/FMmot6 各 3 次）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/gps_flow/figures/fig2_gps_quality.png"><img src="../experiments/sitl_bench/gps_flow/figures/fig2_gps_quality.png" width="320" alt="各 GPS 配置的任务跟踪 RMS 分布"></a> | 图2. 各配置每次运行的跟踪 RMS（绿=任务完成，橙=失败/中止，横线=中位数）：只要 GPS 位置被融合（IG 组、架构 ii 差 GPS）误差就跟着 GPS 走，光流组与丢星后回退光流速度的组都在 0.5 m 以下；Q5_in_noorg 与 GSF_good 0/3 解锁，无数据点。数据来源：results.csv（第 3 节表中各配置各 3 次）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/gps_flow/figures/fig3_switching.png"><img src="../experiments/sitl_bench/gps_flow/figures/fig3_switching.png" width="320" alt="源组切换时的 EKF 位置跳变与切换后真值位移"></a> | 图3. WP2 悬停中切换源组每次运行的 EKF 位置跳变（左）与切换后 10 s 真值位移（右）：GPS→光流几乎不跳（0.11 m），光流→GPS 的跳变随注入偏移线性增大（1.1/1.95/3.7 m），真值随后以受 WP_SPD 限制的速度平移 1.7–2.5 m。数据来源：results.csv（SW_G2F / SW_F2G / SW_F2G_d1 / SW_F2G_d3 各 3 次）；脚本：make_figures.py。 |

### MTF-01 光流定位 SITL 仿真报告（2026-11-19，ROG 本机）

Document: [`experiments/sitl_bench/mtf01/report.md`](../experiments/sitl_bench/mtf01/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/mtf01/figures/fig1_height_source.png"><img src="../experiments/sitl_bench/mtf01/figures/fig1_height_source.png" width="320" alt="四种高度源的任务高度误差与 EKF 高度误差"></a> | 图1. 四种高度源每次运行的任务高度误差 RMS（左）与 EKF 高度误差 RMS（右）：测距（b）最低，气压（c）约 4 倍于测距，气压+`RNG_USE_HGT` 混合（c+）最高。数据来源：results.csv（q2_B / q2_RNG / q2_BARO / q2_BRNG 各 3 次）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/mtf01/figures/fig2_flow_scale.png"><img src="../experiments/sitl_bench/mtf01/figures/fig2_flow_scale.png" width="320" alt="光流比例误差与跟踪 RMS"></a> | 图2. 光流比例误差从 −20% 到 +20% 每次运行的跟踪 RMS（黑线为中位数）：0% 附近 0.065–0.076 m，±10% 起恶化且 −10%（0.224 m）比 +10%（0.076 m）更差，−20% 达 0.436 m。数据来源：results.csv（q2_RNG 基线与 q4scale_* 各 3 次）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/mtf01/figures/fig3_rng_noise.png"><img src="../experiments/sitl_bench/mtf01/figures/fig3_rng_noise.png" width="320" alt="测距噪声与高度误差"></a> | 图3. 测距噪声幅值 0.02/0.05/0.10 m 下的任务高度误差 RMS（左）与悬停 EKF 高度误差 RMS（右）：两者都随噪声近似线性增大（0.005/0.014/0.028 与 0.014/0.025/0.052 m），任务全部完成。数据来源：results.csv（q4rnd_* 各 3 次）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/mtf01/figures/fig4_rng_faults.png"><img src="../experiments/sitl_bench/mtf01/figures/fig4_rng_faults.png" width="320" alt="测距故障下两种高度源的真值最高高度"></a> | 图4. 四种测距故障每次运行的真值最高高度（圆点按完成与否着色，横线为中位数：蓝 = 方案 a，橙 = 方案 b）：超量程 1 s 与下跳 1.5 m 1 s 时方案 a 无事而方案 b 冲高，5 s 故障两种方案都触发保护（q4oor5_B 有 1 次冲到 7.86 m）。数据来源：results.csv（q4oor1/oor5/jmp1/jmp5 × B/RNG 各 3 次）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/mtf01/figures/fig5_companion_cut.png"><img src="../experiments/sitl_bench/mtf01/figures/fig5_companion_cut.png" width="320" alt="伴机停发高度后的任务高度误差"></a> | 图5. AUTO 开始 15 s 后伴机停发高度（cut）及高度+心跳都停（cut+hb）时的任务高度误差 RMS（蓝 = 正常飞行基线）：停发只让任务高度误差增大到与所选高度源自身的品质相当（a/c 涨到 0.04–0.06 m，b/c+ 反而更小），任务都完成。数据来源：results.csv（q2cut_* / q2hb_B 各 3 次）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/mtf01/figures/fig6_orient_flyaway.png"><img src="../experiments/sitl_bench/mtf01/figures/fig6_orient_flyaway.png" width="320" alt="光流方向装错 90/180 度的 LOITER 飞走幅度"></a> | 图6. 光流方向装错后每次运行在 LOITER 悬停窗内的真值最大水平偏移（相对窗口起点）（results.csv 的 hover_drift 列）：90° 为 8.9–34.4 m，180° 为 57.0–66.4 m，全部触发围栏且 AUTO 未能解锁；正文表中 14–51 / 97–107 m 不是这一列，而是 analyze.py 的 loiter_true_radius_max（整个 LOITER 解锁段、相对解锁点，未收入 results.csv；diverge.py 只算越过 0.5/1/3 m 的时刻，不统计最大半径），两者口径不同。数据来源：results.csv（q4orient_9000 / q4orient_18000 各 3 次）；脚本：make_figures.py。 |

### MTF-01 光流+测距定位 参数优化报告（2026-11-19，ROG 本机）

Document: [`experiments/sitl_bench/opt_flow/report.md`](../experiments/sitl_bench/opt_flow/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/opt_flow/figures/fig1_ab_harsh_repeats.png"><img src="../experiments/sitl_bench/opt_flow/figures/fig1_ab_harsh_repeats.png" width="320" alt="苛刻场景下 base / recA / recB 各次重复的真值漂移"></a> | 图1. 苛刻场景三次重复的真值终点漂移与最大漂移：三组完全重叠，两臂差异小于重复间离散度。数据来源：results.csv（ab_base_* / ab_recA_* / ab_recB_*）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/opt_flow/figures/fig2_rng_fault.png"><img src="../experiments/sitl_bench/opt_flow/figures/fig2_rng_fault.png" width="320" alt="测距故障下原参数与收紧门限组的真值高度偏离和 EKF 高度估计误差"></a> | 图2. 六种测距故障（下跳 / 上跳 1.5 m、超量程，各 3 s / 5 s）的真值高度偏离与 EKF 高度估计误差：上跳故障的估计误差改善约 15–20 倍，但两臂的飞机仍都掉到地面。数据来源：results.csv（fd* / fu* / fo* 各行）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/opt_flow/figures/fig3_hover_drift_configs.png"><img src="../experiments/sitl_bench/opt_flow/figures/fig3_hover_drift_configs.png" width="320" alt="各悬停配置的真值最大漂移与 EKF-真值最大位置差"></a> | 图3. §2.1 各悬停配置（每次单次运行）的真值最大漂移（左）与 EKF−真值最大位置差（右）：光流传感器偏前 5 cm（fpos_raw）在位置差上最突出，光流噪声 0.2 rad/s（h1d）在真值漂移上最突出。数据来源：results.csv（§2.1 各行）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/opt_flow/figures/fig4_mission_tracking.png"><img src="../experiments/sitl_bench/opt_flow/figures/fig4_mission_tracking.png" width="320" alt="AUTO 正方形任务各场景的跟踪 RMS 与完成情况"></a> | 图4. §2.2 各任务场景的跟踪 RMS：绿色 = 完成 3 圈，橙色 = 围栏触发或任务中断。数据来源：results.csv（mis_* 各行）；脚本：make_figures.py。 |

### 光流 + 测距定位参数优化（第二轮，2026-11-19，ROG 本机）

Document: [`experiments/sitl_bench/opt_flow2/report.md`](../experiments/sitl_bench/opt_flow2/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/opt_flow2/figures/fig1_hover_disturbances.png"><img src="../experiments/sitl_bench/opt_flow2/figures/fig1_hover_disturbances.png" width="320" alt="2 m 悬停各扰动组的真值最大漂移"></a> | 图1. 2 m 悬停 120 s 各扰动组每次运行的真值最大漂移（横线为中位数）：光流噪声（FNSE）是唯一的明显来源，其余组与无扰动（C0）重叠。数据来源：results.csv（m_H2_* / x_H2_TURB10 各组）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/opt_flow2/figures/fig2_square_disturbances.png"><img src="../experiments/sitl_bench/opt_flow2/figures/fig2_square_disturbances.png" width="320" alt="2 m 正方形任务各扰动组的跟踪 RMS"></a> | 图2. 2 m 正方形任务各扰动组每次运行的跟踪 RMS（横线为中位数）：光流噪声（FNSE）抬高约 3 倍，±5% 比例误差与基线范围重叠，极端湍流（TURB 10）无法完成任务。数据来源：results.csv（m_SQ_* / x_SQ_TURB10 各组）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/opt_flow2/figures/fig3_ab_normal_flight.png"><img src="../experiments/sitl_bench/opt_flow2/figures/fig3_ab_normal_flight.png" width="320" alt="A/B 两臂在全部扰动下的悬停漂移与任务跟踪 RMS"></a> | 图3. 全部扰动（ALL）下原参数 / recH / recHF 的悬停真值最大漂移（H1、H2）与正方形任务跟踪 RMS：三臂范围互相重叠，正常飞行没有可分辨的收益。数据来源：results.csv（m_H*_ALL / ab_H*_ALL_* / ab_SQ_ALL_* 各组）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/opt_flow2/figures/fig4_rng_faults.png"><img src="../experiments/sitl_bench/opt_flow2/figures/fig4_rng_faults.png" width="320" alt="测距故障下 def 与 p1 的故障期间真值最高高度和触地速度"></a> | 图4. AUTO 悬停中注入测距故障（def = 原参数，p1 = 收紧门限，绿色小点为 p1b）每次运行的故障期真值最高高度（左）与触地垂直速度（右）：p1 消除了 DN 的爬高（6.95 m 的 5 s 特例除外）和 UP 的 1.28 m/s 触地。数据来源：results.csv（f_def_* / f_p1_* / f_p1b_* 各组）；脚本：make_figures.py。 |

### V1：FINAL 参数整套回归（2026-11-19，ROG 本机，16 核）

Document: [`experiments/sitl_bench/val1/report.md`](../experiments/sitl_bench/val1/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/val1/figures/fig1_tracking_spread.png"><img src="../experiments/sitl_bench/val1/figures/fig1_tracking_spread.png" width="320" alt="四组跟踪 RMS 的逐次结果与中位数"></a> | 图 1. A1/A3 无扰动组与 B1/B3 苛刻扰动组的逐次跟踪 RMS；点表示单次运行，黑线表示中位数。数据来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val1/figures/fig2_unlock_matrix.png"><img src="../experiments/sitl_bench/val1/figures/fig2_unlock_matrix.png" width="320" alt="解锁条件矩阵中的任务完成率"></a> | 图 2. C 组四种解锁条件下的任务完成比例（每种条件运行 3 次）。数据来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val1/figures/fig3_fence_headroom.png"><img src="../experiments/sitl_bench/val1/figures/fig3_fence_headroom.png" width="320" alt="三种围栏设置的水平余量"></a> | 图 3. 每次运行距有效水平围栏半径的余量；黑线表示中位数。数据来源：results.csv 和 report.md §5（有效半径）；脚本：make_figures.py。 |

### 任务 V2：测距异常发生在起飞、转弯、降落阶段的表现（2026-11-19/20）

Document: [`experiments/sitl_bench/val2/report.md`](../experiments/sitl_bench/val2/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/val2/figures/fig1_phase_deviation.png"><img src="../experiments/sitl_bench/val2/figures/fig1_phase_deviation.png" width="320" alt="各飞行阶段的逐次高度偏差"></a> | 图 1. 不同飞行阶段和参数组的逐次最大高度偏差。数据来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val2/figures/fig2_completion_by_phase.png"><img src="../experiments/sitl_bench/val2/figures/fig2_completion_by_phase.png" width="320" alt="不同飞行阶段的任务完成率"></a> | 图 2. D、F 两组在不同飞行阶段的任务完成率。数据来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val2/figures/fig3_touchdown_speed.png"><img src="../experiments/sitl_bench/val2/figures/fig3_touchdown_speed.png" width="320" alt="不同测距异常下的触地速度"></a> | 图 3. 按测距故障类型分组的逐次触地速度。数据来源：results.csv；脚本：make_figures.py。 |

### MTF-01 MAVLink 传感器接入仿真验证报告（任务 V3）

Document: [`experiments/sitl_bench/val3/report.md`](../experiments/sitl_bench/val3/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/val3/figures/fig1_flow_rate.png"><img src="../experiments/sitl_bench/val3/figures/fig1_flow_rate.png" width="320" alt="配置发送频率与飞控记录频率"></a> | 图 1. 光流配置发送频率与 dataflash 实测频率的对照。数据来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val3/figures/fig2_rx_counts.png"><img src="../experiments/sitl_bench/val3/figures/fig2_rx_counts.png" width="320" alt="选定运行中的传感器消息接收数"></a> | 图 2. 三个选定运行中收到的光流和测距消息数。数据来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val3/figures/fig3_flow_components.png"><img src="../experiments/sitl_bench/val3/figures/fig3_flow_components.png" width="320" alt="不同发送频率下的光流分量"></a> | 图 3. 不同配置发送频率下，dataflash 光流分量相对发送值的误差。数据来源：results.csv 和 report.md §1 表（发送值）；脚本：make_figures.py。 |

### 任务 V4：测距门限的折中（2026-11-20）

Document: [`experiments/sitl_bench/val4/report.md`](../experiments/sitl_bench/val4/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/val4/figures/fig1_fault_completion_heatmap.png"><img src="../experiments/sitl_bench/val4/figures/fig1_fault_completion_heatmap.png" width="320" alt="各门限组在六类故障中的完成率"></a> | 图 1. 各门限参数组在不同故障下的任务完成比例。数据来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val4/figures/fig2_hov_altitude_error.png"><img src="../experiments/sitl_bench/val4/figures/fig2_hov_altitude_error.png" width="320" alt="门限组悬停高度误差"></a> | 图 2. 各参数组 HOV 运行的逐次真值高度 RMS 误差。数据来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val4/figures/fig3_reproduction_altitude.png"><img src="../experiments/sitl_bench/val4/figures/fig3_reproduction_altitude.png" width="320" alt="复现爬升故障时的最高真值高度"></a> | 图 3. 原始组和 FINAL 组爬升故障复现运行的逐次真值最大高度。数据来源：results.csv；脚本：make_figures.py。 |

### 任务 V5：标记位置修正在任务飞行中的故障表现（val5，2026-11-20）

Document: [`experiments/sitl_bench/val5/report.md`](../experiments/sitl_bench/val5/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/val5/figures/fig1_fault_deviation.png"><img src="../experiments/sitl_bench/val5/figures/fig1_fault_deviation.png" width="320" alt="每个注入故障下四种标记布置的真值偏离航线：左图为全程最大偏离，右图为故障窗口内最大偏离，条为 5 次中位数、须为最小-最大范围"></a> | Figure 1. 每种注入故障下的真值偏离航线量（四角标记与单标记各 5 次，左：全程最大偏离，右：故障窗口内最大偏离；虚线为 0.3 m 判据）。来源：results.csv、fault_rows.json；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val5/figures/fig2_control_layout.png"><img src="../experiments/sitl_bench/val5/figures/fig2_control_layout.png" width="320" alt="三种标记布置（无修正、四角标记、单标记）的跟踪 RMS 与真值最大偏离航线对比"></a> | Figure 2. 三种布置在无故障对照下的跟踪 RMS（左）与真值最大偏离航线（右），条为 5 次中位数、须为 5 次最小-最大范围。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val5/figures/fig3_gate_rejections.png"><img src="../experiments/sitl_bench/val5/figures/fig3_gate_rejections.png" width="320" alt="各故障下机载一致性门限（v1）与新息门限（v2）拒掉的观测条数中位数"></a> | Figure 3. 每种故障下机载一致性门限（v1，实心）与新息门限（v2，浅色）拒掉的观测条数（每格 5 次的中位数），四角标记与单标记各一组。来源：fault_rows.json；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val5/figures/fig4_ekf_jump.png"><img src="../experiments/sitl_bench/val5/figures/fig4_ekf_jump.png" width="320" alt="各故障下故障时刻的 EKF 位置跳变与全程最大跳变对比"></a> | Figure 4. 每种故障下故障时刻的 EKF 位置跳变（实心）与该次飞行全程最大跳变（浅色），每格 5 次的中位数。来源：fault_rows.json；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val5/figures/fig5_fault_window_speed.png"><img src="../experiments/sitl_bench/val5/figures/fig5_fault_window_speed.png" width="320" alt="各故障窗口内的真值速度峰值分布与 0.7 m/s 判据"></a> | Figure 5. 每种故障窗口内的真值速度峰值（每个点为一次运行，横线为中位数），虚线为任务要求的 0.7 m/s 上限。来源：fault_rows.json；脚本：make_figures.py。 |

### 任务 V6：提高测距量程下限 `RNGFND1_MIN`（2026-11-20）

Document: [`experiments/sitl_bench/val6/report.md`](../experiments/sitl_bench/val6/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/val6/figures/fig1_completion_heatmap.png"><img src="../experiments/sitl_bench/val6/figures/fig1_completion_heatmap.png" width="320" alt="8 个配置 × 10 个任务格的完成次数热力图"></a> | Figure 1. 每个配置 × 每个任务格的完成次数（格内为“完成次数/总次数”，颜色为完成比例）：`RNGFND1_MIN ≥ 0.10` 的 6 个配置全部 0 次完成（未解锁）。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val6/figures/fig3_normal_flight.png"><img src="../experiments/sitl_bench/val6/figures/fig3_normal_flight.png" width="320" alt="min 0.01 正常飞行的真值最高高度、离地高度误差与触地速度"></a> | Figure 3. `RNGFND1_MIN 0.01` 两个配置在 D3 / SQ / HOV 正常飞行上的真值最高高度（左）、离地时 EKF 高度误差 max（中）、触地速度（右），条为 5 次中位数、须为 5 次最小-最大范围。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val6/figures/fig2_ground_readings.png"><img src="../experiments/sitl_bench/val6/figures/fig2_ground_readings.png" width="320" alt="各配置地面测距读数范围与 RNGFND1_MIN 下限的关系"></a> | Figure 2. 各配置真值离地 <0.15 m 时的测距读数范围（蓝竖条，`rfnd_dist_gnd_min/max` 在该配置全部运行上的最小-最大，含起降过渡段与地面上的注入）与该配置的 `RNGFND1_MIN`（橙横线）：`min ≥ 0.10` 的 6 个配置读数（0.00–0.07 m）始终低于自己的下限，`RFND.Stat` 只有 2（OutOfRangeLow）。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val6/figures/fig4_fault_deviation.png"><img src="../experiments/sitl_bench/val6/figures/fig4_fault_deviation.png" width="320" alt="各异常格的故障窗口真值最高高度与相对航线的基线偏离"></a> | Figure 4. `RNGFND1_MIN 0.01` 两个配置在各异常格上的故障窗口真值最高高度（左）与基线偏离 `dev_base`（右），条为 3 次中位数、须为 3 次最小-最大范围。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val6/figures/fig5_fault_ekf_and_readings.png"><img src="../experiments/sitl_bench/val6/figures/fig5_fault_ekf_and_readings.png" width="320" alt="各异常格的故障窗口 EKF 高度误差与注入期测距读数范围"></a> | Figure 5. 各异常格的故障窗口 EKF 高度误差 max（左，条为 3 次中位数）与注入期实测测距读数范围（右，每格 3 次运行的最小-最大）。来源：results.csv；脚本：make_figures.py。 |

### 任务 V7：“气压计监视测距”的完整仿真验证

Document: [`experiments/sitl_bench/val7/report.md`](../experiments/sitl_bench/val7/report.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/val7/figures/fig1_false_positive_grid.png"><img src="../experiments/sitl_bench/val7/figures/fig1_false_positive_grid.png" width="320" alt="T=1.0 s 时 24 组参数（R=0.6 m 与 R=0.4 m 各 12 组）的每小时误报数热力图"></a> | Figure 1. 参数网格中每小时误报数（左 `R=0.6 m`、右 `R=0.4 m`，均取 `T=1.0 s` 的 12 组，即 `fc`×`tau`×`E` 的全部组合；格内数字为次/小时）：只有 `fc=0.5 Hz` 且 `E=0.7 m` 的组合能压到 2.03 次/小时，`R=0.4 m` 时全部 ≥ 10 次/小时。来源：fp_grid.md；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val7/figures/fig2_false_positive_conditions.png"><img src="../experiments/sitl_bench/val7/figures/fig2_false_positive_conditions.png" width="320" alt="各气压条件下选中的参数组与两个变体的误报次数"></a> | Figure 2. 220 次第 1 步飞行按气压条件的误报次数（离线重放）：选中的参数组（蓝，2.03 次/小时）、加 `b_hold=0.5 s`（黄，0.20 次/小时）、把 `E` 降到 0.5 m（绿，6.70 次/小时，66 次误报中 40 次在 ±1.2 m/min 慢漂条件、26 次在气压阶跃条件）。来源：fp_sel.csv、fp_bh05.csv、fp_e05.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val7/figures/fig3_detection_delay.png"><img src="../experiments/sitl_bench/val7/figures/fig3_detection_delay.png" width="320" alt="第 2 步各异常格的检出延迟与判定时刻的真值偏离"></a> | Figure 3. 选中的参数组在 11 个异常格上的检出延迟（左，条为 5 次中位数、须为最小-最大范围）与判定时刻的真值高度偏离（右，条为报告上表的范围中点，绿色带为 ±0.5 m）：只有 `i`（慢变）检出慢（9.49 s）、`h`/`k` 因注入在爬升途中而偏离超过 0.5 m。来源：det_s2.csv（延迟）、report.md 第 6 节表（真值偏离）；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val7/figures/fig4_closed_loop_height.png"><img src="../experiments/sitl_bench/val7/figures/fig4_closed_loop_height.png" width="320" alt="闭环时各异常格在四种处置下的真值最高高度"></a> | Figure 4. 第 4 步闭环（任务 `SQ`）下每个异常格 × 处置（A1/A2/A3/无监视器对照）的真值最高高度：横粗线为 5 次中位数、点为每次运行，虚线为无异常基线 2.070 m。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val7/figures/fig5_action_latency.png"><img src="../experiments/sitl_bench/val7/figures/fig5_action_latency.png" width="320" alt="闭环时的注入到动作延迟与 A3 的任务完成率"></a> | Figure 5. 左：闭环时注入到监视器动作的延迟（横粗线为 5 次中位数、点为每次运行）；右：动作 A3（只切源组、不切模式）各异常格的任务完成数（满格 5/5）。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val7/figures/fig6_source_switch_jump.png"><img src="../experiments/sitl_bench/val7/figures/fig6_source_switch_jump.png" width="320" alt="源切换时 EKF 高度估计跳变与实际高度变化的对比"></a> | Figure 6. 切源组时 XKF1 记录的 EKF 高度跳变（纵轴）与同一时刻真实高度的变化（横轴），每个点是一次运行（A2 圆点、A3 方点），虚线为两者相等。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val7/figures/fig7_step5_self_failure.png"><img src="../experiments/sitl_bench/val7/figures/fig7_step5_self_failure.png" width="320" alt="监视器自身失效时各次运行的真值最高高度"></a> | Figure 7. 第 5 步三种自身失效下每次运行的真值最高高度（每组 3 次）：`p0` 取错仍被监视器抓住（≈2.04 m），气压断流与监视器进程停掉都没有告警，真值最高可达 4.0 m，与无监视器对照（`gN`）同量级。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val7/figures/fig8_bhold_tradeoff.png"><img src="../experiments/sitl_bench/val7/figures/fig8_bhold_tradeoff.png" width="320" alt="b_hold 取值与误报率、检出完整度、检出延迟的关系"></a> | Figure 8. 判据 B 增加“持续”要求（`b_hold`）的代价与收益：左为每小时误报数（220 次飞行），中为检出完整度（55 次飞行），右为检出延迟中位/最大。来源：fp_sel.csv、fp_bh05.csv、det_s2.csv、det_bh05.csv、det_bh1.csv、det_bh2.csv 与 report.md 第 11.2 节表；脚本：make_figures.py。 |

### V8 — 真实 HeightGuard 的 SITL 验证

Document: [`experiments/sitl_bench/val8/README.md`](../experiments/sitl_bench/val8/README.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/sitl_bench/val8/figures/fig1_fault_schedule.png"><img src="../experiments/sitl_bench/val8/figures/fig1_fault_schedule.png" width="320" alt="各条件的 SIM_SONAR_POS_Z 设定值时间线：横轴为进入 AUTO 后的仿真秒，纵轴为 --fault 写入的 SIM_SONAR_POS_Z"></a> | Figure 1. 各条件的 `SIM_SONAR_POS_Z` 设定值时间线（横轴：进入 AUTO 后的仿真时间 s；纵轴：`--fault` 写入的参数值 m；D3 条件与 SQ 条件使用相同阶梯故以虚线叠加）。这是任务清单里的计划，不是实测。来源：jobs_v8.txt；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val8/figures/fig2_guard_trips.png"><img src="../experiments/sitl_bench/val8/figures/fig2_guard_trips.png" width="320" alt="每个条件 guard 跳闸次数的横向条形图，clean 0/10，a 4/5，i 2/5，其余 5/5"></a> | Figure 2. 各条件 guard 是否跳闸的次数（条后标注“跳闸/运行数”）。绿色：故障运行中 guard 跳闸；斜线绿色：clean 运行中 guard 未跳闸（期望结果）；橙色：故障运行中 guard 未跳闸（`a` 1 次、`i` 3 次）。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val8/figures/fig3_true_max_height.png"><img src="../experiments/sitl_bench/val8/figures/fig3_true_max_height.png" width="320" alt="每次运行的真值最大高度，按条件分列，并画出任务高度 2 m 与围栏 2.5 m"></a> | Figure 3. 每次运行的真值最大高度 `truth_max_all`（点：单次运行；黑线：条件中位数；虚线：任务高度 2.0 m；点线：围栏 2.5 m）。绿色圆点：clean 完成任务 / 故障运行 guard 跳闸；橙色菱形：故障运行 guard 未跳闸。竖线左侧为 SQ 任务，右侧为 D3 任务。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val8/figures/fig4_guard_delay.png"><img src="../experiments/sitl_bench/val8/figures/fig4_guard_delay.png" width="320" alt="guard 从第一次改写测距参数到首次跳闸状态行的延迟，按条件分列"></a> | Figure 4. guard 跳闸延迟：首次出现 `tripped=1` 的状态行时刻 − 第一次 `SIM_SONAR_POS_Z` 改动时刻。两个时钟的对齐方法见 `make_figures.py` 文件头：用同一次解锁→上锁事件的 `guard_disarm_log_t − s1` 得到偏移（56 次运行，范围 −0.115…0.170 s，中位数 0.022 s），对所有运行扣除中位偏移。状态行约 1 Hz，所以这是**上界，粒度约 1 s**；延迟从阶梯的**第一步**算起，不是从读数偏差超过阈值那一刻算起。未跳闸的 4 次没有点。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val8/figures/fig5_touchdown_speed.png"><img src="../experiments/sitl_bench/val8/figures/fig5_touchdown_speed.png" width="320" alt="每次运行的着陆速度，按条件分列"></a> | Figure 5. 每次运行的着陆速度 `touchdown_mps`（点：单次运行；黑线：条件中位数）。颜色含义同 Figure 3。来源：results.csv；脚本：make_figures.py。 |
| <a href="../experiments/sitl_bench/val8/figures/fig6_guard_e_traces.png"><img src="../experiments/sitl_bench/val8/figures/fig6_guard_e_traces.png" width="320" alt="每个条件一个示例运行的 guard 水平差 e 随时间变化，12 个子图"></a> | Figure 6. guard 水平差 `e` 随时间变化（每个条件取第 1 次重复作示例；横轴：自第一次改写测距参数起的时间 s，`clean` 为自解锁起；点线：示例运行的首次跳闸状态行；虚线：±`e_m` = 0.7 m）。`a`、`i` 子图中橙色线为 guard 未跳闸的运行（`i` 的 3 次都未跳闸，示例 `i_r1` 本身即是）。状态行约 1 Hz，短脉冲的峰值可能被漏掉。来源：guard_status.csv、results.csv；脚本：make_figures.py。 |

### x5: five-day Gazebo campaign (2026-11-24 .. 11-28)

Document: [`experiments/x5_20261124/README.md`](../experiments/x5_20261124/README.md)

| Figure | What it shows |
|---|---|
| <a href="../experiments/x5_20261124/figures/fig1_control_arms.png"><img src="../experiments/x5_20261124/figures/fig1_control_arms.png" width="320" alt="Control arms with the shield on"></a> | Figure 1. Shield clamp ticks (left) and coverage (right) per control arm, 66 paired worlds, Gazebo 120 s: the intact brain (w2) needs the shield least of the spiking arms; bypass needs it never; rewired connectomes (shf1..10) all sit above w2. Data: runs.csv (q1, q5, qcl, qcl2); script: make_figures.py. |
| <a href="../experiments/x5_20261124/figures/fig2_twin_shuffle_null.png"><img src="../experiments/x5_20261124/figures/fig2_twin_shuffle_null.png" width="320" alt="Fast-twin wiring-shuffle null distribution"></a> | Figure 2. Fast twin, 30 rewired connectomes on 32 worlds: per-arm median clamp ticks and coverage, intact / brainoff / bypass marked. Intact has the fewest clamp ticks by the median (rank 1 of 31), but only rank 12 by the mean. Data: twin.csv (shuffle); script: make_figures.py. |
| <a href="../experiments/x5_20261124/figures/fig3_drift.png"><img src="../experiments/x5_20261124/figures/fig3_drift.png" width="320" alt="Drift cliff and geofence fix"></a> | Figure 3. Runs with contact (of 40, Clopper-Pearson 95 %) and median minimum clearance against uncompensated drift: the cliff from 0.04 m/s disappears with the geofence fix; keeping position hold only halves it. Data: runs.csv (q3d*, q6*, q7*, q8d*, q8w); script: make_figures.py. |
| <a href="../experiments/x5_20261124/figures/fig4_speed.png"><img src="../experiments/x5_20261124/figures/fig4_speed.png" width="320" alt="Coverage against cruise speed"></a> | Figure 4. Mean coverage against cruise speed (95 % bootstrap): in Gazebo bypass >= intact > classical at every speed; the fast twin does not reproduce the bypass advantage. Data: runs.csv (q3, q3c, q8s), twin.csv (speed); script: make_figures.py. |
| <a href="../experiments/x5_20261124/figures/fig5_stress.png"><img src="../experiments/x5_20261124/figures/fig5_stress.png" width="320" alt="N4 stress tests"></a> | Figure 5. Minimum clearance per stress arm, 40 worlds each: ToF noise, range, rate and cruise speed change nothing; heavy optical-flow noise (fl10) gives 4/40 contacts. Data: runs.csv (q3 family); script: make_figures.py. |
| <a href="../experiments/x5_20261124/figures/fig6_acceptance.png"><img src="../experiments/x5_20261124/figures/fig6_acceptance.png" width="320" alt="N5 acceptance on unseen worlds"></a> | Figure 6. Minimum clearance on the 132 unseen worlds: w2, w1 and the geofence-fixed w2 (dc) 0/132 contacts, the old v4 without shield 10/132. Data: runs.csv (q2, q8n); script: make_figures.py. |
| <a href="../experiments/x5_20261124/figures/fig7_long.png"><img src="../experiments/x5_20261124/figures/fig7_long.png" width="320" alt="300 s flights"></a> | Figure 7. 300 s flights, w2 against w1 on the same 30 worlds and seeds: the rear board cuts shield clamp ticks (median 112 vs 386) at equal coverage. Data: runs.csv (q4); script: make_figures.py. |

