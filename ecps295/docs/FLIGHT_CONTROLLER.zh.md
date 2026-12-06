> 中文译文，原文为 [FLIGHT_CONTROLLER.md](FLIGHT_CONTROLLER.md)（英文）。· [English](FLIGHT_CONTROLLER.md)

# 飞控配置（ArduCopter 4.7，运行于 Matek F405-WMO）

> 截至 2026-12-04；实机值见 [`fc_flight.parm`](../deploy/orangepi/config/fc_flight.parm) · 硬件：[HARDWARE.zh.md](HARDWARE.zh.md) · 飞控在系统中的作用：
> [ARCHITECTURE.zh.md](ARCHITECTURE.zh.md) 第 6、8 节

参数集分为三层构建，模拟器也使用完全相同的层：

```mermaid
flowchart LR
  A["course_base.parm<br/>course .param file<br/>(make_sitl_params.py)"] --> B["fhb_delta.parm<br/>flow + ToF, no GPS,<br/>cage envelope"]
  B --> C["variants/G_extnav_height.parm<br/>route B"]
  C --> D["variants/companion_fs.parm<br/>companion failsafe"]
  D --> E["real-FC substitutions<br/>(this page, §3)"]
```

所有文件都在[`../sitl/`](../sitl/)中。除非标记为**仅真实飞控**，下列每个值都用于报告 2–7 所依据的 Gazebo + SITL 运行。

## 1. 固件

- 实机：自编 4.7.0 固件，带 MAVLink 测距后端（MTF-01）；11-30 起加上 "flowgate" 改动（近地光流置零）。下面的 MSP 要求是 10-15 针对 3901-L0X 的计划。
- 稳定版`MatekF405-TE`构建中，MSP 光流、MSP 测距仪和 EKF3 光流融合均**已禁用**。
  在 custom.ardupilot.org 上为`MatekF405-TE`构建 ArduCopter **4.7.0**，至少启用：
  `HAL_MSP_OPTICALFLOW_ENABLED`、`HAL_MSP_RANGEFINDER_ENABLED`、`HAL_MSP_SENSORS_ENABLED`、
  `EK3_FEATURE_OPTFLOW_FUSION`（以及光流库本身）。
- F405 有 1 MB 闪存。如果构建产物放不下，去掉未使用的功能（FrSky、Spektrum、HoTT 遥测、RunCam、Tramp 等）。
- 备份参数，通过 Mission Planner 刷入`.apj`，再恢复参数。
- SITL 运行相同版本（Copter-4.7.0），并应用[`sitl/ardupilot_sitl.patch`](../sitl/ardupilot_sitl.patch)：JSON 后端的`rng_1..6`位测试（已在上游修复，编号 ArduPilot#33342；提议回移植为#34610），以及越障时的光流缩放。这两个补丁在真实飞控上都不需要。

## 2. 串口

| 端口 | 焊盘 | 设备 | `SERIALn_PROTOCOL` | `SERIALn_BAUD` |
|---|---|---|---|---|
| SERIAL0 | USB | 笔记本电脑 | 2 | 115 |
| SERIAL2 | UART3 | Orange Pi | 2（MAVLink2） | course 460；**推荐 115**（UART3 无 DMA；非 DMA UART 在 230400 时误码率约为 2.5 %） |
| SERIAL3 | UART5 | ESP32-C3 遥测（待确认：11-25 清单记录为 `SERIAL3_PROTOCOL 5`，GPS） | 2 | 57 |
| SERIAL4 | UART4 | MTF-01 | **1（MAVLink1）**；`SERIAL4_OPTIONS 0`、`MAV3_OPTIONS 2` | （待确认） |
| SERIAL6 | UART2 | ELRS EP2 | 23（RCIN） | — |
| SERIAL1、SERIAL5 | 无 | — | −1 | — |

通过 Mission Planner → Config → MAVFtp → `@SYS/uarts.txt`检查 UART 错误。课程参数将`MAV2_*`流速率设为 0；机载程序自行请求数据流（`SET_MESSAGE_INTERVAL`），`fhb_delta.parm`还将`MAV2_POSITION 20`、`MAV2_EXTRA1 20`、`MAV2_EXT_STAT 2`设为备用值。

### 2.1 RC 模式开关

飞手的模式开关位于 ELRS 接收机的通道 6（`FLTMODE_CH 6`）；飞手在 LOITER 模式操控，并在 GUIDED 模式下把控制权交给机载程序；切换离开 GUIDED 会立即取回控制权。

```mermaid
flowchart LR
  RC["ELRS EP2 receiver<br/>mode switch on channel 6"]
  RC --> G["GUIDED<br/>custom_mode 4"]
  RC --> L["LOITER<br/>custom_mode 5"]
  RC --> S["STABILIZE<br/>custom_mode 0"]
  G -->|"only when --mode guided, FC armed,<br/>FC heartbeat younger than 2 s,<br/>altitude at least 0.6 m"| C["companion sends<br/>velocity setpoints"]
  G -->|"switch away from GUIDED"| P["pilot has control back"]
  L --> P
  S --> P
```

*模式开关和接管门槛。SITL 台架参数文件将 GUIDED 设为开关位置 1（`FLTMODE1 4`），LOITER 设为位置 4（`FLTMODE4 5`）；其他位置`FLTMODE2 3 5 6 = 0`，即 STABILIZE；`../sitl/course_base.parm`则将`FLTMODE1 6`设为 RTL。来源：`../experiments/sitl_bench/val1/mtf01_sitl_rng.parm`、`../sitl/course_base.parm`、`../deploy/orangepi/companion/real_drone.py`、`../deploy/console/mac/Sources/MAVLink.swift`。*

## 3. 无 GPS 时的传感器和 EKF3

| 参数 | SITL 值 | 真实飞控 | 原因 |
|---|---|---|---|
| `FLOW_TYPE` | 10（SITL） | **5（MAVLink）** | MTF-01 光流 |
| `FLOW_ORIENT_YAW` | — | **18000** | MTF-01 按 INAV 方向安装（12-02 设置） |
| `FLOW_FXSCALER` / `FLOW_FYSCALER` | — | （待确认） | MTF-01 比例系数 |
| `FLOW_POS_X/Y/Z` | — | 根据重心（CG）测量（MTF-01 数值待确认） | — |
| `RNGFND1_TYPE` | 100（SITL） | **10（MAVLink）** | MTF-01 测距 |
| `RNGFND1_ORIENT` | 25 | 25 | 朝下 |
| `RNGFND1_MIN` / `MAX` / `GNDCLR` | 0.03 / 1.2 / 0.03 m | **0.01 / 8** m；`GNDCLR` 待确认 | — |
| `GPS1_TYPE` | 0 | 0 | GPS 装机但在飞控里关闭（12-02：有定位时 EKF 融合 GPS 速度并发散） |
| `COMPASS_AUTODEC` / `COMPASS_DEC` | 0 / 0.197 rad | 相同，按飞行场地设置 | 无 GPS 时不会计算磁偏角；Gazebo 中偏航角曾偏差 11° |
| `EK3_SRC1_POSXY` / `VELXY` / `VELZ` / `YAW` | 0 / 5 / 0 / 1 | 相同，但 `YAW` 为 **0**（11-18 起） | 速度来自光流；偏航角在 SITL 中来自罗盘，实机只靠陀螺 |
| `EK3_SRC1_POSZ` | `fhb_delta`中为 2（测距仪）；路线 B 时为**6（ExtNav）** | **2**（测距，11-30 起） | 见第 4 节 |
| `EK3_RNG_USE_HGT` | −1 | −1 | “气压计为主 + 低于 70 % 时切换到测距仪”的锁存方式在 S7c 中造成 0.3–0.45 m 高度偏差 |
| `ARMING_SKIPCHK` | 4104 | 4104 | 跳过 GPS 锁定（位 3）和 GPS 配置（位 12）检查 |

```mermaid
flowchart LR
  FLOW["MTF-01 optical flow<br/>FLOW_TYPE 5 MAVLink"] -->|"horizontal velocity"| EKF
  RNG["MTF-01 rangefinder<br/>RNGFND1_TYPE 10 MAVLink"] -->|"height, POSZ 2"| EKF
  CMP["HGLRC M100 Pro compass<br/>I²C"] -.->|"not used for yaw (arming check only)"| EKF
  BARO["FC barometer"] --> EKF
  IMU["FC IMU"] -->|"attitude, yaw (gyro)"| EKF
  GPS["HGLRC M100 Pro GPS<br/>GPS1_TYPE 0"] -.->|"not fused"| EKF
  EKF["EKF3 source set 1<br/>POSXY 0 · VELXY 5 · YAW 0 · POSZ 2"]
  EKF --> CTRL["position and velocity controller<br/>GUIDED and LOITER"]
```

*实机无 GPS 状态估计的来源。`EK3_SRC1_POSXY 0`表示完全没有位置源：水平位置是光流推导速度的积分；高度来自 MTF-01 测距；偏航角只由陀螺积分（`EK3_SRC1_YAW 0`，没有绝对参考）。来源：第 3 节的表格、`../deploy/orangepi/config/fc_flight.parm`、`../flight_tests/2026-12-03_first_ai_flights/run_analysis.zh.md`。*

注意：较早的采购说明建议以气压计作为主要高度源（`EK3_SRC1_POSZ 1`、`EK3_RNG_USE_HGT 70`）。S7c SITL 运行将其改为测距仪为主，S7e 又改为路线 B。路线 B 仅用于仿真；实机 11-30 起直接用测距定高（`EK3_SRC1_POSZ 2`）。

## 4. 路线 B：机载程序高度作为外部导航

> 路线 B 仅用于仿真；实机 11-30 起 `EK3_SRC1_POSZ 2`、`VISO_TYPE 0`。

参数来自[`sitl/variants/G_extnav_height.parm`](../sitl/variants/G_extnav_height.parm)：

| 参数 | 值 | 含义 |
|---|---|---|
| `EK3_SRC1_POSZ` | 6 | 高度来自外部导航（`VISION_POSITION_ESTIMATE` z） |
| `EK3_RNG_USE_HGT` | −1 | 不自动切换到测距仪高度 |
| `VISO_TYPE` | 1 | MAVLink 视觉里程计输入 |
| `VISO_POS_M_NSE` | 0.1 | 机载程序高度观测噪声（m） |
| `VISO_DELAY_MS` | 50（SITL）；`deploy/orangepi/config/fc_flight.parm`中为 40 | 机载程序管线延迟；**在 Orange Pi 上重新测量** |

Orange Pi 以 20 Hz 发送 z = −（离地高度）。如果消息停止 0.5 s，EKF 会自行回退到气压计；机载程序自身的看门狗会先悬停，并在 3 s 后降落。采用路线 B 的原因：报告 2。

## 5. 围栏和笼内边界

| 参数 | 值 | 说明 |
|---|---|---|
| `FENCE_ENABLE` | 仿真为 1；**实机飞控为 0**（11-25 起） | 实机上机载程序的 2.0 m 围栏和 1.0 m 高度上限只在它接管时生效 |
| `FENCE_TYPE` | 1（仅高度） | 无 GPS 时，圆形围栏会阻止解锁（“Fence requires position”） |
| `FENCE_ALT_MAX` | 1.3 m | 硬性上限，高于 1.2 m 测距仪范围并留有余量 |
| `FENCE_MARGIN` | 0.3 m | 课程值 2 会将爬升限制为 1.3 − 2 m，导致无人机无法起飞；0.3 会产生 1.0 m 的软上限 |
| `FENCE_ACTION` | 2 | 越界时降落 |
| `RTL_ALT_M` | 0.8 m | 必须在测距仪量程内 |
| `LOIT_SPEED_MS` / `WP_SPD` / `PILOT_SPD_UP` | 1.0 / 0.5 / 0.5 | 笼内速度 |

水平围栏由机载程序执行（`EcpsPilot`围栏转向和`SafetyGovernor`围栏），使用光流 EKF 位置。大脑自身的高度窗口为 0.4–1.0 m（`min_alt_m` / `max_alt_m`），实机：接管高度 0.6 m，高度上限 1.0 m，围栏半径 2.0 m。

## 6. 失效保护

| 参数 | 课程值 | 项目值 | 作用 |
|---|---|---|---|
| `FS_THR_ENABLE` / `FS_THR_VALUE` | 3 / 975 | 相同 | RC 失联 → 降落 |
| `FS_EKF_ACTION` | 1 | 相同 | EKF 故障 → 降落 |
| `FS_CRASH_CHECK`、`FS_VIBE_ENABLE` | 1、1 | 相同 | — |
| `GUID_TIMEOUT` | 3 s | **1 s**（`fhb_delta`） | 机载程序停止发送后，GUIDED 停止 |
| `BATT_CAPACITY` | — | 2200 | — |
| `BATT_FS_LOW_ACT` | 0 | **1（降落）**，SITL 和实机相同（低压 6.6 V / 临界 6.4 V） | — |
| `MAV_GCS_SYSID` / `MAV_GCS_SYSID_HI` | — | **254 / 254**（SITL：255） | 机载程序（sysid 254）会被视为 GCS |
| `FS_GCS_ENABLE` | 0 | **5（降落）** | 机载程序心跳丢失 → 降落 |
| `FS_GCS_TIMEOUT` | — | 2 s（SITL `companion_fs.parm`），`fc_flight.parm`中为 5 s | — |

机载程序失效保护（`companion_fs.parm`）已通过 SITL 故障注入验证（报告 2 第 4 节，S8 E3：10/10 次安全降落）。**在真实无人机上启用前，先做地面测试**：给 Orange Pi 通电，拆下桨叶，在 GUIDED 模式下解锁，然后对机载程序进程执行`kill -STOP`，并确认出现 GCS 失效保护消息且执行降落动作。

## 7. 日志

- `LOG_BACKEND_TYPE 1`（SD），课程值为`LOG_BITMASK 180222`；首批飞行记录所有内容，并保留`MOT_HOVER_LEARN 2`，以便重新校准数字孪生（悬停油门、时间常数、振动、`PM.Load`）。
- 有用的消息：`OF`（光流）、`RFND`（测距）、`XKF5`（HAGL、光流创新量）、`VISP` / `VISO`（路线 B 输入）、`XKF4`（EKF 健康状态）、`MODE`、`ERR`。

## 8. 更改参数后的检查清单

1. `@SYS/uarts.txt`：SERIAL2 和 SERIAL4 无错误。
2. Mission Planner 状态：在垫子上方移动时`opt_qua` > 0，`rangefinder1`读数合理。
3. `FLOW_ORIENT_YAW` 手持检查：`flow_x` 与横滚角速率同号，`flow_y` 与俯仰角速率同号。
4. 在位置控制模式下解锁，且没有 GPS 警告；`FENCE_ENABLE` 为 0。
5. 进行机载程序失效保护地面测试（第 6 节）。
