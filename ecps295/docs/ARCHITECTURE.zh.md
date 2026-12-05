> 中文译文，原文为 [ARCHITECTURE.md](ARCHITECTURE.md)（英文）。· [English](ARCHITECTURE.md)

# ecps295 系统架构

> **后续更新（2026-12-04）**：下文设计大部分写于 10-15。之后：MTF-01 取代 3901-L0X；实机用飞控自己的测距定高（`EK3_SRC1_POSZ 2`、`VISO_TYPE 0`，不用路线 B）；`GPS1_TYPE 0`；摄像头为 ELP OV7725；12-03 大脑首次实飞（见 [flight_tests](../flight_tests/README.md)）。

> 分支 `ecps295-sim` · 状态截至 2026-12-04 · 硬件于 2026-10-14 定型 ·
> 与实验记录 [`../README.md`](../README.md) 和 [`../reports/`](../reports/README.md) 中的报告配套阅读。
> 上游 FlyDrones 架构（通用的 `Brain` / `Retina` / `MotorDecoder` / `SafetyGovernor` 流水线）见
> [upstream `docs/ARCHITECTURE.md`](https://github.com/SpikeCalls/FlyDrones/blob/main/docs/ARCHITECTURE.md)；本文介绍 ECPS 295 项目在其之上构建的内容。
>
> 相关文档：[HARDWARE.md](HARDWARE.zh.md) · [FLIGHT_CONTROLLER.md](FLIGHT_CONTROLLER.zh.md) · [SIMULATION_GUIDE.md](SIMULATION_GUIDE.zh.md) ·
> [FLIGHT_TEST_PLAN.md](FLIGHT_TEST_PLAN.zh.md) · [GLOSSARY.md](GLOSSARY.zh.md)

**下文使用的状态标签**

| 标签 | 含义 |
|---|---|
| ✅ 仿真 | 已在本分支实现，并在快速孪生和 Gazebo + ArduPilot SITL 中验证 |
| 🟡 待推送 | 已在实验机器上实现并验证，尚未进入本分支（N3 第 2 轮） |
| ⬜ 计划中 | 计划中，或尚未在实机上验证 |

## 目录

1. [系统总览：分层](#1-system-overview-the-layers)
2. [一个控制周期](#2-one-control-tick)
3. [模型层：MiniFly 各代 v0 → v4](#3-model-layer-minifly-generations-v0--v4)
4. [系统各代：从 GPS 笼子到最终硬件](#4-system-generations-from-the-gps-cage-to-the-final-hardware)
5. [安全层](#5-safety-layer)
6. [无 GPS 的导航与状态估计（路线 B）](#6-navigation-and-state-estimation-without-gps-route-b)
7. [硬件架构与接线](#7-hardware-architecture-and-wiring)
8. [机载软件部署：Orange Pi 与飞控](#8-onboard-software-deployment-orange-pi-vs-flight-controller)
9. [开发与验证架构](#9-development-and-verification-architecture)
10. [未采纳的实验分支](#10-experimental-branches-that-were-not-adopted)
11. [代码地图](#11-code-map)
12. [未决事项](#12-open-items)

---

<a name="1-system-overview-the-layers"></a>

## 1. 系统总览：分层

报告 1–7 得出的设计原则是**“大脑做决定，安全层加约束，飞控保稳定”**。每一层只能让传给下一层的指令*更*保守；下面的层都不需要依赖上面的层来保证无人机安全。

```mermaid
flowchart TB
  subgraph SENSE["Sensing layer"]
    direction LR
    CAM["USB camera<br/>120° fisheye, 12° nose-down"]
    TOF8["2 × VL53L7CX 8×8 ToF<br/>front + rear, 60°×60°"]
    FLOW["MicoAir MTF-01<br/>flow + rangefinder"]
    IMU["FC IMU · baro · compass"]
  end

  subgraph PERC["Perception layer — EcpsRetina (Orange Pi)"]
    direction LR
    RET["per-eye 6×8 grids:<br/>flow FtB/BtF/up/down · looming · blank · near"]
    VEN["VentralCue<br/>surface height T = baro − ToF"]
    MAP["Local 3D occupancy map<br/>5 cm voxels, log-odds, τ = 10 s"]
  end

  subgraph MODEL["Model layer — MiniFly v4 connectome (Orange Pi)"]
    direction LR
    ENC["InputEncoder<br/>features → Poisson rates"]
    LIF["LIF network ≈ 1,000 neurons<br/>T4/T5 · HS/VS · LPLC2/LC4 · LCb · LCn · LCv"]
    DN["Descending neurons<br/>DNg02 · DNp03 · DNp01 · MDN"]
  end

  subgraph DEC["Decision layer — EcpsDecoder (Orange Pi)"]
    D1["readout + state machine<br/>cruise · saccade · caution · retreat · efference copy"]
  end

  subgraph SAFE["Safety layer (Orange Pi)"]
    direction LR
    GOV["SafetyGovernor<br/>clamps · slew · ceiling · geofence · battery · brain watchdog"]
    PIL["EcpsPilot watchdogs<br/>camera stale · height-source stale · fence turn-back"]
    SH["RangeShield (CBF)<br/>v·uᵢ ≤ α(dᵢ − d_safe)"]
  end

  subgraph FC["Flight-control layer — ArduCopter 4.7 on Matek F405-WMO"]
    direction LR
    EKF["EKF3<br/>flow + rangefinder + IMU<br/>(ExtNav z: simulation only)"]
    GUID["GUIDED velocity controller"]
    ATT["attitude / rate loops → motor mixer"]
    FS["failsafes<br/>RC · companion (GCS) · EKF · GUIDED timeout"]
  end

  CAM --> RET
  TOF8 -->|front zones| RET
  TOF8 --> MAP
  FLOW --> VEN
  IMU --> VEN
  VEN --> RET
  RET --> ENC --> LIF --> DN --> D1
  D1 --> PIL --> SH --> GOV
  MAP --> SH
  GOV -->|"MAVLink: body-frame velocity, 20 Hz"| GUID
  VEN -->|"MAVLink: route-B height above floor (simulation only)"| EKF
  FLOW --> EKF
  IMU --> EKF
  EKF --> GUID --> ATT
  FS -.-> ATT
```

| 层 | 运行位置 | 关键代码 | 职责 | 状态 |
|---|---|---|---|---|
| 感知输入 | 传感器 | — | 相机帧、2 × 64 个测距分区、下视光流 + 距离、IMU / 气压计 / 罗盘 | 仿真 ✅ · 12-03 已飞 |
| 感知处理 | Orange Pi | [`ecps_retina.py`](../ecps_retina.py)、[`ecps_ventral.py`](../ecps_ventral.py)、`ecps_map.py` | 把原始传感数据转成类果蝇的视觉特征、腹侧线索和局部地图 | ✅ 仿真 |
| 模型 | Orange Pi | [`my_minifly.py`](../my_minifly.py)、上游 `flydrones.brain` | 脉冲连接组；唯一根据所见内容做“决定”的地方 | ✅ 仿真 |
| 决策 | Orange Pi | [`ecps_decoder.py`](../ecps_decoder.py) | 把下行神经元发放率读成飞行指令；逃避状态机 | ✅ 仿真 |
| 安全 | Orange Pi | 上游 `flydrones.safety`、[`ecps_pilot.py`](../ecps_pilot.py)、[`ecps_struct.py`](../ecps_struct.py) | 无论大脑想做什么，都保证指令在物理上安全 | ✅ 仿真 |
| 飞行控制 | F405-WMO | ArduCopter 4.7 + [`sitl/`](../sitl/) 参数 | 状态估计、增稳、最后一道失控保护 | ✅ SITL · 12-03 已飞 |

---

<a name="2-one-control-tick"></a>

## 2. 一个控制周期

`EcpsPilot.tick()` 以 **20 Hz** 运行（`minifly/*.yaml` 中的 `control.hz`）。下面的顺序与 [`ecps_pilot.py`](../ecps_pilot.py) 中的顺序完全一致；每一级只能替换或削弱上一级的指令。

转向层和安全层在 SafetyGovernor 之前起作用，相机 / 高度源看门狗则覆盖 governor 的输出，因此 governor 之后的任何环节都无法撤销限幅或停止。

```mermaid
flowchart TD
  CAM["camera frame, 192×144 gray<br/>30 fps UVC, 60 Hz Gazebo"]
  TEL["FC telemetry, 20 Hz<br/>pose, attitude, baro, RANGEFINDER"]
  TOF["2 × 8×8 ToF frames, 15 Hz"]
  RET["EcpsRetina.encode<br/>per-eye 6×8 grids: flow, looming, blank, near, ventral<br/>+ previous yaw rate and forward command"]
  ENC["InputEncoder<br/>features to Poisson rates, haltere = yaw rate"]
  BR["MiniFly brain.tick<br/>LIF, simulates one tick of time"]
  DEC["EcpsDecoder.update<br/>DN rates to FlightCommand<br/>saccade, caution, retreat, efference copy"]
  OP["console Operator.apply, optional<br/>HOLD, GOTO, MANUAL replace the raw command"]
  LAY["EcpsPilot steering layers<br/>height guard, RTL, target, waypoints, fence turn"]
  SH["StructGuard + RangeShield<br/>LocalMap sectors, unstick turn"]
  GOV["SafetyGovernor.filter<br/>clamps, slew, ceiling, floor, geofence, brain age"]
  WD["EcpsPilot watchdog override<br/>camera or height source stale: hover<br/>land_requested: LAND"]
  GATE["drone.send<br/>RealDrone: hand-over gate + sensor guard"]
  HGT["route-B height, VentralCue<br/>VISION_POSITION_ESTIMATE z, 20 Hz"]
  FC["ArduPilot GUIDED"]
  CAM --> RET
  TEL --> RET
  TOF -->|"front zones, S5"| RET
  RET --> ENC --> BR -->|"mean Hz per DN group"| DEC
  DEC --> OP --> LAY --> SH --> GOV --> WD --> GATE
  TOF --> SH
  TEL --> HGT
  GATE -->|"SET_POSITION_TARGET_LOCAL_NED<br/>body velocity + yaw rate, 20 Hz"| FC
  HGT -->|"sent from telemetry, every tick<br/>(ignored by the real FC: VISO_TYPE 0)"| FC
```

*一个 20 Hz 控制周期的执行顺序，附传感器和输出频率。来源：`ecps_pilot.py`（`EcpsPilot.tick`）、
`ecps_struct.py`、`ecps_decoder.py`、`deploy/orangepi/companion/console_link.py`（`Operator.apply`）、`real_drone.py`、
`mavlink_twin.py`、`deploy/orangepi/config/companion.yaml`、上游 `src/flydrones/safety.py`。*

在 ROG 笔记本上实测的耗时：大脑周期 p95 ≈ 9 ms，整个控制周期 p95 50.1 ms（报告 1 §1.1）。在 Orange Pi（Allwinner A733）上，使用 performance 调频策略、跑在 A76 核心上时，整个 s7_w2map 周期耗时 p50 22 ms / p99 26 ms，15 min 内 0 次超时；A55 核心无法维持 20 Hz
（[部署报告](../deploy/orangepi/docs/ECPS295_OrangePi部署与性能测试报告_20261015.zh.md) §4）。

---

<a name="3-model-layer-minifly-generations-v0--v4"></a>

## 3. 模型层：MiniFly 各代 v0 → v4

所有变体都由 [`my_minifly.py`](../my_minifly.py) 在上游合成版 MiniFly 之上构建。它们**只添加**神经元和突触；上游部分保持逐比特一致（构建时检查），每个新增细胞类型都有固定的生物学符号。v1 及其子版本只改了解码器和 pilot，没有改网络。

### 3.1 累积后的电路

颜色标出引入每条通路的代次（只画了一侧；每个神经元群都有 L 和 R）。

```mermaid
flowchart LR
  subgraph IN["Retina features"]
    direction TB
    fFlow["flow FtB / BtF / up / down"]
    fLoom["looming"]
    fBlank["blank<br/>(loss of central texture)"]
    fNear["near<br/>(lateral flow asymmetry;<br/>S5: + front ToF proximity)"]
    fVen["ventral<br/>(surface rising under drone)"]
    fHal["haltere = gyro yaw rate"]
  end

  T4["T4a–d / R1-R6"]:::v0
  LPi["LPi_h / LPi_v"]:::v0
  HS["HS"]:::v0
  VS["VS"]:::v0
  LAL["LAL_inh"]:::v0
  LPLC2["LPLC2 / LC4"]:::v0
  PVLP["PVLP"]:::v0
  PINH["PVLP_inh<br/>(L/R competition)"]:::v0
  HAL["haltere"]:::v0
  LCb["LCb ×24"]:::v2
  LCn["LCn ×24<br/>(→ contralateral HS)"]:::v3
  LCv["LCv ×16"]:::v4

  DNg02(["DNg02<br/>throttle / yaw"]):::dn
  DNp03(["DNp03<br/>saccade + brake"]):::dn
  DNp01(["DNp01 giant fibre<br/>escape"]):::dn
  MDN(["MDN ×2<br/>retreat"]):::v4

  fFlow --> T4 --> HS & VS
  T4 --> LPi --> HS & VS
  HS --> DNg02
  HS --> LAL --> DNg02
  VS --> DNg02
  fHal --> HAL --> DNg02
  fLoom --> LPLC2 --> PVLP --> DNp03
  LPLC2 --> DNp01
  DNp03 --> PINH --> PVLP
  fBlank --> LCb --> PVLP
  LCb --> DNp01
  LCb --> PINH
  fNear --> LCn --> HS
  LCn --> PINH
  fVen --> LCv --> MDN

  classDef v0 fill:#e8eef7,stroke:#4a6fa5,color:#1b2b44
  classDef v2 fill:#fde7d9,stroke:#d9763b,color:#4a2410
  classDef v3 fill:#e3f4e1,stroke:#4c9a45,color:#173a14
  classDef v4 fill:#efe3f6,stroke:#8a54a8,color:#341a44
  classDef dn fill:#fff6cc,stroke:#b39500,color:#3d3300
```

图例：蓝 = 上游 v0 · 橙 = v2（LCb） · 绿 = v3（LCn） · 紫 = v4（LCv → MDN） · 黄 = 解码器读取的下行神经元。LCn 和 LCb 通过 PVLP_inh 抑制对侧的 DNp03，因此扫视会转离近侧 / 空白侧。

### 3.2 代际阶梯

| 代 | 网络改动 | 解码器 / pilot 改动 | 促成改动的失败现象 | 结果 |
|---|---|---|---|---|
| **v0** | 上游 MiniFly（≈ 1,000 个神经元） | 上游线性读出 | — | 撞墙 **6/6**：墙占满视野后，逼近信号就消失了 |
| **v1** | — | 扫视逃避（转向 + 后退）、谨慎期、传出副本、偏航解耦 | v0 先刹车，然后漂向墙壁 | 3/6 |
| v1.1–1.3 | — | 扫视阈值 15 Hz、刹车触发扫视、1 s 不应期、相机 / 大脑数据时效看门狗 | 纯色墙和相机画面冻结未被察觉 | 贴胶带的墙 + 偏置墙通过 |
| **v2** | **+ LCb** 空白细胞 → PVLP、DNp01、对侧 PVLP_inh | — | 无纹理的墙不产生光流 | **0/6** |
| v2.1 | — | LCb 的左右侧由整眼无纹理占比决定 | 转向侧错误 | 转向侧 5/6 |
| **v3** | **+ LCn** 近侧细胞 → 对侧 HS、对侧 PVLP_inh | — | 斜向通过时擦碰 | 转向侧 3/3，间距 +0.1 m |
| v3.1 / v3.2 | — | 围栏覆盖扫视；基于外侧 5 列的居中 | cage20 中墙角擦碰 | v3_2 = RL 基线（报告 4） |
| **v4** | **+ LCv → MDN** “moonwalker” 后撤 | `retreat` 沿原路径退出（≤ 2 s），然后扫视 | 无人机下方的矮箱干扰飞控高度（无 GPS） | 配合路线 B：矮箱接触 0/5 |
| **v4_eff** | — | C1 空白线索传出项（c = 0.4，τ = 0.8 s） | 空笼子中误转向 2.75 次 / min | 误报减半；**10-13 起设为默认** |
| **s5** | —（扩展了 LCn 的输入） | S5：前向 ToF 分区驱动视网膜的 `near` 网格 | 大脑看不到安全层看到的东西 | 安全层干预减少 30–42 % |

架构相同的参数变体（不算新的代次）：`es2`/`es3`（GPS 笼子中的 CMA，报告 4）、`h2_s1..8`（v4 上带硬件上限的 CMA；`h2_s3` 作为保守变体被接受，报告 5）、`c4_s1..8`（旁路组，报告 6）、N3 第 2 轮（安全层在环的 CMA，进行中，§4）。

### 3.3 解码器行为状态

v1 和 v4 加入的逃避行为位于 `EcpsDecoder.update`；下图数值取自 `minifly/s7_w2map.yaml`，即最终硬件配置。

```mermaid
stateDiagram-v2
  state "Settling<br/>hover, measure resting DN rates" as Settle
  state "Cruise<br/>forward = cruise, cut by brake memory" as Cruise
  state "Saccade<br/>turn away 1.5 s, back off 0.3 for the first 0.6 s" as Sacc
  state "Caution<br/>no cruise for 2 s, then ramp back over 2 s" as Caut
  state "Retreat<br/>back up at 0.5, no yaw" as Ret
  [*] --> Settle
  Settle --> Cruise : settle_s elapsed
  Cruise --> Sacc : DNp03 over 15 Hz, DNp01 over 20 Hz, or brake at least 0.6
  Caut --> Sacc : new trigger
  Sacc --> Caut : saccade over
  Caut --> Cruise : ramp done
  Cruise --> Ret : MDN over 20 Hz
  Caut --> Ret : MDN over 20 Hz
  Sacc --> Ret : MDN over 20 Hz, overrides the saccade
  Ret --> Sacc : MDN quiet 1 s after at least 1.5 s, or 2 s cap
```

*解码器的逃避状态机（巨纤维和 DNp03 触发使用低通滤波后的发放率；刹车触发的扫视在上一次之后 1 s 内被屏蔽）。来源：`ecps_decoder.py`、`minifly/s7_w2map.yaml`、上游
`src/flydrones/defaults.yaml`（DNp01 阈值）。*

---

<a name="4-system-generations-from-the-gps-cage-to-the-final-hardware"></a>

## 4. 系统各代：从 GPS 笼子到最终硬件

大脑只是其中一部分；每一代系统也改变了传感、估计和安全层。

```mermaid
flowchart LR
  A["<b>Gen A — GPS cage</b><br/>v0 → v3_2<br/>camera only<br/>GPS position<br/>SafetyGovernor"]
  B["<b>Gen B — flow navigation</b><br/>v4 + route B<br/>camera + down-ToF<br/>EKF3 on flow, ExtNav z<br/>+ height / companion watchdogs"]
  C["<b>Gen C — hardware-aligned</b><br/>v4_eff<br/>same sensors<br/>calibrated twin, CMA h2_*<br/>+ C1 efference copy"]
  D["<b>Gen D — range shield</b><br/>s5: 5 × single-zone ToF<br/>ToF → brain (LCn)<br/>+ RangeShield"]
  E["<b>Gen E — final</b><br/>w2map: front + rear VL53L7CX 8×8<br/>local 3D map → shield<br/>front zones → brain"]
  A -->|"real drone has no GPS;<br/>boxes pull FC height down"| B
  B -->|"GPS-cage RL decoders fail<br/>under the real sensor set"| C
  C -->|"lowbox contacts insensitive<br/>to the decoder: blind spots"| D
  D -->|"cheaper, easier-to-mount layout;<br/>memory of seen obstacles"| E
```

| 代 | 大脑 | 传感器 | 状态估计 | 安全层 | 关键数字 | 报告 |
|---|---|---|---|---|---|---|
| A | v0 → v3_2 | 相机 | GPS | SafetyGovernor + 相机/大脑看门狗 | 撞墙率 100 % → 0 %（v2.1 起） | 1, 3, 4 |
| B | v4 | + 3901-L0X | EKF3 光流 + 路线 B ExtNav 高度 | + 高度源看门狗、`retreat.max_s`、机载程序失控保护 | 使用路线 B 后任务成功率 10 % → 82 % | 2, 3 |
| C | v4_eff | 同上 | 同上 + 孪生中标定过的光流误差模型 | 同上 | 矮箱场景中无论哪种解码器，约 5 次里仍有 1 次撞到东西 | 5, 6 |
| D | s5 | + 5 × 类 VL53L1X 测距锥 | 同上 | + RangeShield（S4） | Gazebo 矮箱 11/50 → 1/50；合并 19/100 → 2/100 | 7 |
| **E** | **s5 式前向分区 → LCn** | **+ 2 × VL53L7CX 8×8（前、后）** | 同上 | **+ 局部 3D 地图输入安全层** | **矮箱 0/50，cage20 0/8，覆盖率 +0.023** | 7 §8 |

### 4.1 最终系统（Gen E，w2map）

```mermaid
flowchart LR
  subgraph S["Sensors"]
    CAM["USB camera"]
    F8["VL53L7CX front<br/>64 zones"]
    R8["VL53L7CX rear<br/>64 zones"]
    DT["MTF-01 range<br/>(via FC telemetry)"]
    BARO["baro (via FC)"]
  end
  subgraph OPI["Orange Pi Zero 3W"]
    RET["EcpsRetina"]
    VC["VentralCue"]
    MAP["LocalMap<br/>128 zones/frame → 5 cm voxels"]
    SL["slice at body height ± 10 cm<br/>→ nearest obstacle in 36 × 10° sectors ≤ 1 m"]
    BR["MiniFly v4 + C1"]
    DE["EcpsDecoder"]
    SG["SafetyGovernor + watchdogs"]
    SH["RangeShield<br/>36 virtual beams, d_safe 0.25 m, α 1/s"]
  end
  FCN["ArduPilot GUIDED"]
  CAM --> RET
  F8 -->|"front zones → near (LCn)"| RET
  F8 --> MAP
  R8 --> MAP
  DT --> VC
  BARO --> VC
  VC --> RET
  RET --> BR --> DE --> SH --> SG
  MAP --> SL --> SH
  SG -->|velocity| FCN
  VC -->|"route-B height (simulation only)"| FCN
```

地图建立在光流 EKF 坐标系中，因此 EKF 漂移会让地图移动，与实机上的情况完全一样；漂移是主要的残余风险（lowbox_s32 中最近距离 0.5 cm，当时 EKF 已漂移 0.82 m）。

---

<a name="5-safety-layer"></a>

## 5. 安全层

### 5.1 纵深防御

```mermaid
flowchart TB
  L1["<b>L1 behaviour</b> — the brain itself<br/>saccade, brake, retreat, centering, efference copy"]
  L2["<b>L2 command limits</b> — SafetyGovernor<br/>clamps, slew limit, ceiling fade, geofence, battery, brain-age watchdog"]
  L3["<b>L3 supervisory watchdogs</b> — EcpsPilot<br/>camera stale, route-B height stale, height guard, fence turn-back"]
  L4["<b>L4 geometric shield</b> — RangeShield + local map<br/>velocity projection onto safe half-planes, unstick"]
  L5["<b>L5 flight-controller failsafes</b> — ArduPilot<br/>companion heartbeat lost → land, 2 s in SITL and 5 s on the real FC, GUIDED timeout, RC loss → land, EKF failsafe, crash check"]
  L1 --> L2 --> L3 --> L4 --> L5
```

| 层 | 触发条件 | 动作 | 位置 | 验证依据 |
|---|---|---|---|---|
| L1 | 逼近 / 空白 / 近侧 / 腹侧线索 | 扫视、刹车、后撤 | 大脑 + 解码器 | 报告 1–3（撞墙率 100 % → 0 %） |
| L2 | 指令越界、大脑周期结果的时效超过 `brain_timeout` | 限幅 / 淡出 / 悬停 / 降落 | `SafetyGovernor.filter` | 上游测试；限斜率符号修复 `8b8eef9` |
| L3 | `stale_s` 内无相机帧、0.5 s 内无路线 B 高度 | 悬停；`land_after_s` / 3 s 后降落 | `EcpsPilot.tick` | S8 E3 故障注入，10/10 安全降落 |
| L4 | 任一测距分区比 v·uᵢ ≤ α(dᵢ − d_safe) 允许的更近 | 投影水平速度；dᵢ < d_safe 时推离；停滞 1 s 后转向 | `ecps_struct.RangeShield` | 报告 7：矮箱 0/50（Gazebo，锥形 ToF） |
| L5 | 机载程序心跳丢失 2 s（SITL `companion_fs.parm`）或 5 s（实机飞控，`fc_flight.parm`）；GUIDED 指令静默超过 `GUID_TIMEOUT`；RC 丢失 | 降落 / 停止 | ArduCopter | SITL `companion_fs.parm`；实机地面测试：待确认 |

下图是传感器故障时机载程序一侧的处理。只有在机载程序掌握控制权时，它的 LAND 才会发出；否则由飞手操控。

```mermaid
flowchart LR
  CAM["camera: no new frame"] --> CW["EcpsPilot camera watchdog<br/>older than 0.3 s: hover<br/>older than 3 s: LAND"]
  TOF["VL53L7CX frame older than 0.3 s<br/>(valid-zone count check off since 12-02)"] --> TG["RealDrone sensor guard<br/>hover, LAND after 2 s"]
  POSE["LOCAL_POSITION_NED or ATTITUDE<br/>older than 0.5 s or invalid"] --> TG
  RNG["RANGEFINDER older than 0.5 s"] --> FB["route-B height from<br/>baro minus floor baseline"]
  FB -->|"baro also stale"| NOH["no route-B height sent"]
  NOH --> HW["EcpsPilot height-source watchdog<br/>older than 0.5 s: hover<br/>older than 3 s: LAND"]
  NOH --> EKF["FC: ExtNav times out,<br/>EKF height falls back to baro"]
  HG["height guard, off by default<br/>baro disagrees with rangefinder"] --> HGA["EKF source set 3, baro height<br/>LAND 0.5 s later, in or out of control"]
  GATE["hand-over gate<br/>camera, ToF or pose not fresh"] --> REF["control not taken"]
  CW --> LAND["companion sends LAND"]
  TG --> LAND
  HW --> LAND
```

*Orange Pi 上的传感器故障决策。来源：`ecps_pilot.py`（相机和高度源看门狗）、
`deploy/orangepi/companion/real_drone.py`（`_guard`、`in_control`、`STALE_S`）、`mavlink_twin.py`（`floor_height`、
`send_ext_height`）、`companion/height_guard.py`、`deploy/orangepi/config/companion.yaml`、`minifly/s7_w2map.yaml`。*

当链路或机载程序本身失效时，先由控制台层、再由飞控自身的失控保护接手。

```mermaid
flowchart TD
  CON["console link lost<br/>no HELLO for 1.5 s"] --> C1["GOTO, MANUAL, TRACK switch to HOLD<br/>PATROL continues"]
  C1 -->|"rtl layer on, holding 5 s"| RTL["RTL: fly home, settle 2 s, LAND"]
  C1 -->|"rtl layer off, holding 20 s"| CL["LAND where it is"]
  FCL["FC heartbeat older than 2 s"] --> REL["companion releases control<br/>no velocity commands"]
  MODE["pilot leaves GUIDED on the RC"] --> REL
  BRN["brain tick older than 0.5 s"] --> BH["SafetyGovernor: hover"]
  LOOP["control loop stops sending"] --> GT["FC: GUID_TIMEOUT, stop and hover"]
  DEAD["companion process ends or Pi hangs"] -->|"no HEARTBEAT from sysid 254"| FSG["FC: FS_GCS_ENABLE 5, LAND<br/>FS_GCS_TIMEOUT 2 s SITL, 5 s fc_flight.parm"]
  RCL["RC signal lost"] --> FST["FC: FS_THR_ENABLE 3, LAND"]
```

*链路与机载程序故障。来源：`deploy/orangepi/companion/console_link.py`（`on_tick`、`DEFAULTS`）、
`real_drone.py`（`in_control`、`FC_HB_TIMEOUT_S`）、`ecps_pilot.py`（大脑数据时效）、上游 `src/flydrones/safety.py`、
`sitl/variants/companion_fs.parm`、`sitl/fhb_delta.parm`、`deploy/orangepi/config/fc_flight.parm`。*

### 5.2 RangeShield（控制屏障函数滤波器）

对每个机体方位角为 *bᵢ*、单位向量为 **uᵢ**、距离为 *dᵢ* 的波束 *i*（使用地图时则为每个 10° 扇区）：

```
v · uᵢ ≤ α (dᵢ − d_safe)        d_safe = 0.25 m, α = 1 s⁻¹
```

指令水平速度（前向、横向）被循环投影（3 遍）到这些半平面的交集上。若 *dᵢ < d_safe*，右端为负，无人机会被推离。偏航和油门从不修改。如果前向运动持续被限制在请求值的 20 % 以下达 `unstick_s` = 1 s，安全层会下令朝更开阔的一侧转向。安全层统计限幅 / 后撤 / 脱困的周期数，fitness v6（N3 第 2 轮）把限幅周期占比作为硬约束，使大脑不能依赖这个滤波器。

### 5.3 局部 3D 地图（S7，✅ 仿真）

- 每个 ToF 帧（2 × 64 个分区）在光流 EKF 坐标系中做射线投射，写入 5 cm 体素（对数几率，按 τ = 10 s 遗忘）。
- 每个周期：取机身高度 ± 10 cm 的切片，在 1 m 内的 36 个 10° 扇区中找最近的占据体素，作为虚拟波束传给 RangeShield。
- 与相同传感器但不带地图（w2）相比的效果：接触 3 → 0 / 50，覆盖率 +0.042（p = 0.044），cage20 间距 +0.079 m（p = 0.008）。低于切片的箱顶不再让无人机减速；转向前看到的障碍物在转向后仍然约束运动。

---

<a name="6-navigation-and-state-estimation-without-gps-route-b"></a>

## 6. 无 GPS 的导航与状态估计（路线 B）

> 实机 11-30 起不用路线 B（`EK3_SRC1_POSZ 2`、`VISO_TYPE 0`、MTF-01）；本节为仿真配置。

```mermaid
flowchart LR
  subgraph FCside["Flight controller"]
    FL["PMW3901 flow"] --> EKF["EKF3"]
    DTOF["VL53L0X down-ToF<br/>RNGFND1, 10 Hz"] --> EKF
    IMUc["IMU · baro · compass<br/>(COMPASS_DEC fixed)"] --> EKF
    EKF --> POS["LOCAL_POSITION_NED<br/>(xy from flow, z from ExtNav)"]
  end
  subgraph OPIside["Orange Pi"]
    VC["VentralCue<br/>T = baro − ToF"]
    H["height above floor:<br/>tilt-corrected ToF when nothing is under the drone,<br/>baro − frozen floor baseline when something is"]
    VC --> H
  end
  DTOF -->|RANGEFINDER| VC
  IMUc -->|SCALED_PRESSURE| VC
  H -->|"VISION_POSITION_ESTIMATE z = −h, 20 Hz<br/>EK3_SRC1_POSZ 6 · VISO_TYPE 1"| EKF
```

原因：从无人机下方经过的箱子会让 ToF 读数从 0.83 m 降到 0.40 m，并把 EKF 高度拉低 0.4–1.0 m；飞控因此爬升穿过 1.3 m 围栏并自行降落（报告 2）。采用路线 B 后，由机载程序告诉飞控相对*地面*的高度；飞控降落从 4/5 降到 0/5，高度误差中位数降到 0.1 m。如果路线 B 消息停止，EKF 会在 0.5 s 内退回到气压计，pilot 看门狗先悬停，3 s 后降落。
参数：[`sitl/variants/G_extnav_height.parm`](../sitl/variants/G_extnav_height.parm)、
[`sitl/variants/companion_fs.parm`](../sitl/variants/companion_fs.parm)，基础 EKF 参数集
[`sitl/fhb_delta.parm`](../sitl/fhb_delta.parm)。

---

<a name="7-hardware-architecture-and-wiring"></a>

## 7. 硬件架构与接线

课程机架：2S 四旋翼，Matek F405-WMO 飞控，加装部件后全重估计 300–350 g。**飞控上只加装 MTF-01**（取代 3901-L0X）；其他新部件都挂在 Orange Pi 上。

```mermaid
flowchart LR
  BAT["2S LiPo<br/>Zeee 2200 mAh"]

  subgraph FCB["Matek F405-WMO · ArduCopter 4.7.0 (custom build, MatekF405-TE target)"]
    direction TB
    U2["UART2 / SERIAL6<br/>CRSF RCIN"]
    U3["UART3 / SERIAL2<br/>MAVLink2"]
    U4["UART4 / SERIAL4<br/>MAVLink (SERIAL4_PROTOCOL 1)"]
    U5["UART5 / SERIAL3<br/>MAVLink2, 57600"]
    I2CF["I²C"]
    PWM["S5–S8 motor outputs"]
    VX["Vx 5 V (4.5 A)"]
    V45["4V5 rail"]
  end

  subgraph OPI["Orange Pi Zero 3W (A733, 2 × A76, 6 GB)"]
    direction TB
    GP["GPIO UART2, /dev/ttyS2<br/>pin 11 TX, pin 13 RX, pin 6 GND (+ pin 14 GND)"]
    TWI0["I²C TWI0<br/>pins 3 / 5"]
    TWI1["I²C TWI1<br/>pins 38 / 40"]
    USBC["USB-C ① (host / OTG)"]
    P5["5 V in (GPIO)"]
    P33["3.3 V out"]
  end

  FLOWS["MicoAir MTF-01<br/>flow + rangefinder"]
  GPS["HGLRC M100 Pro<br/>GPS (disabled in FC) + compass"]
  RX["Happymodel EP2<br/>ELRS receiver"]
  ESP["XIAO ESP32-C3<br/>DroneBridge telemetry"]
  ESC["4 × SoloGood 20A<br/>BLHeli_S ESC → motors"]
  TF["VL53L7CX front<br/>Pololu #3418, 0x29"]
  TR["VL53L7CX rear<br/>Pololu #3418, 0x29"]
  UCAM["USB camera<br/>ELP OV7725"]
  GCS["Laptop GCS<br/>Mission Planner (Wi-Fi UDP)"]

  BAT --> FCB
  U4 <-->|"MAVLink: flow + range"| FLOWS
  V45 -->|"power (pad to be confirmed)"| FLOWS
  I2CF <-->|compass| GPS
  U2 <-->|CRSF| RX
  U5 <-->|MAVLink2| ESP
  ESP <-.->|Wi-Fi| GCS
  PWM --> ESC
  U3 <-->|"MAVLink2, 3-wire<br/>115200 recommended (course: 460800)"| GP
  VX -->|power| P5
  TWI0 <-->|"I²C, 3.3 V"| TF
  TWI1 <-->|"I²C, 3.3 V"| TR
  P33 -->|"≈ 200 mA total for both<br/>(LDO from Vx if insufficient)"| TF
  P33 --> TR
  USBC <-->|"USB 2.0 UVC"| UCAM
```

### 7.1 接口表

| 链路 | 物理连接 | 协议 / 速率 | 传输内容 | 状态 |
|---|---|---|---|---|
| Orange Pi ↔ 飞控 | Pi UART2（`/dev/ttyS2`：pin 11 TX → 飞控 RX3，pin 13 RX ← 飞控 TX3，pin 6 GND，第二根地线 pin 14；不要用 pins 8/10 = U-Boot 控制台）↔ 飞控 UART3（SERIAL2） | MAVLink2；课程设定 460800 波特，**建议 115200**（UART3 没有 DMA） | 见 §8.2 | 12-03 已飞 |
| MTF-01 → 飞控 | UART4（SERIAL4） | MAVLink（`SERIAL4_PROTOCOL 1`、`FLOW_TYPE 5`、`RNGFND1_TYPE 10`） | 光流、下视距离 | 12-03 已飞 |
| VL53L7CX 前 → Orange Pi | I²C TWI0，独立总线，地址 0x29 | ST ULD 驱动，启动时上传 ≈ 84 KB 固件；8×8 分区，15 Hz 级别 | 每帧 64 个距离 | 12-03 已飞 |
| VL53L7CX 后 → Orange Pi | I²C TWI1，独立总线，地址 0x29 | 同上 | 每帧 64 个距离 | 12-03 已飞 |
| USB 相机 → Orange Pi | USB-C ① | UVC，640×480，30 fps（ELP OV7725） | 图像帧，降采样为 192×144 灰度图供视网膜使用 | 12-03 已飞 |
| ELRS → 飞控 | UART2（SERIAL6） | CRSF | 飞手 RC、模式开关、急停 | 课程配置 |
| 数传 → GCS | UART5（SERIAL3）→ ESP32-C3 | MAVLink2 57600，Wi-Fi UDP | 监控、参数 | 课程配置 |
| 罗盘 → 飞控 | I²C | — | 航向（`COMPASS_DEC 0.197` 固定值，无 GPS）；实机飞控不用于 EKF 偏航（`EK3_SRC1_YAW 0`） | 课程配置 |
| 供电 | Vx 5 V → Orange Pi；Orange Pi USB → 相机；Orange Pi 3.3 V → ToF | — | — | 12-03 已飞 |

安装件（3D 打印；生成脚本见 [`../hardware/3d_print/`](../hardware/3d_print/)）：底板下方的 MTF-01 底座（实装版本待确认）、顶板上的 Orange Pi 罩 + 电池平台、GPS 支柱，以及避开桨盘的前、后 VL53L7CX 支架。

---

<a name="8-onboard-software-deployment-orange-pi-vs-flight-controller"></a>

## 8. 机载软件部署：Orange Pi 与飞控

✅ **已部署并实飞**（2026-10-15/16 部署，[`deploy/orangepi/`](../deploy/orangepi/)；2026-12-03 首次 MiniFly 实飞，见 [flight_tests](../flight_tests/README.md)）。仿真时，同一套 Python 代码运行在笔记本/服务器上，通过 UDP 与 ArduPilot SITL 通信；在实机上，它原样运行在 Orange Pi 上，只有无人机后端不同（`companion/real_drone.py`：相机、ToF 和 MAVLink 数据源）。已在 Pi 上测试：SIL 等价性 16/16、SITL 接管 / 失控保护，以及 Gazebo 处理器在环（ROG 上跑 Gazebo + SITL，Pi 上跑机载程序，`pil_rog.py` / `companion/pil_link.py`）。哪些部分在 Pi 上运行及其原因：见部署报告 §10。

```mermaid
flowchart TB
  subgraph OPI["Orange Pi Zero 3W — Linux, Python"]
    direction TB
    subgraph MAIN["ecps companion process (run_g4-style runner, real backend)"]
      direction TB
      CAMT["camera thread<br/>V4L2 / UVC capture → latest frame"]
      TOFT["ToF threads ×2<br/>/dev/i2c-0, /dev/i2c-1 → latest 8×8 frames"]
      MAVT["MAVLink I/O<br/>pymavlink: telemetry cache, heartbeat 1 Hz"]
      LOOP["20 Hz control loop<br/>Retina → MiniFly → Decoder → Steering layers → Map → Shield → Governor → Watchdogs"]
      HGT["route-B height sender, 20 Hz<br/>(VentralCue)"]
      LOG["run log<br/>per-tick CSV + run.json"]
      CAMT --> LOOP
      TOFT --> LOOP
      MAVT --> LOOP
      LOOP --> MAVT
      HGT --> MAVT
      LOOP --> LOG
    end
    MR["mavlink-router<br/>(course setup)"]
    MON["optional: monitor.py tick stream<br/>(off in flight)"]
    MAVT <-->|"UDP localhost"| MR
    LOOP -.-> MON
  end

  subgraph FC["Matek F405-WMO — ArduCopter 4.7.0 (ChibiOS)"]
    direction TB
    MAVFC["MAVLink endpoints<br/>SERIAL2 (companion), SERIAL3 (telemetry)"]
    MSP["MAVLink flow + rangefinder<br/>(MTF-01, SERIAL4)"]
    EKF3["EKF3<br/>flow + rangefinder height + IMU + baro<br/>(yaw: gyro only)"]
    GD["GUIDED mode<br/>velocity targets"]
    PC["position / velocity controller"]
    AC["attitude + rate controllers → mixer → ESC outputs"]
    FSF["failsafes: FS_GCS (companion sysid 254) → land,<br/>GUID_TIMEOUT, FS_THR (RC) → land, FS_EKF"]
    LOGF["DataFlash log on SD"]
    MSP --> EKF3
    MAVFC --> GD --> PC --> AC
    MAVFC -->|"VISION_POSITION_ESTIMATE<br/>(ignored by the real FC)"| EKF3
    EKF3 --> PC
    FSF -.-> AC
    AC -.-> LOGF
  end

  MR <-->|"UART3 · MAVLink2"| MAVFC
```

### 8.1 职责划分

| 功能 | Orange Pi | 飞控 |
|---|---|---|
| 视觉、连接组、解码器 | ✅ | — |
| 障碍物测距、局部地图、RangeShield | ✅ | — |
| 路线 B 高度（离地高度） | 计算并发送 | 仿真：作为 ExtNav z 融合；实机飞控：忽略 |
| 水平速度 / 位置估计 | 使用（围栏转向、地图坐标系） | ✅ 基于光流的 EKF3 |
| 速度 → 姿态 → 电机 | — | ✅ |
| 起飞、降落 | 发出请求（模式、解锁、降落指令） | ✅ 执行 |
| 最后一道安全保障 | 悬停 / 降落看门狗 | ✅ 不依赖 Orange Pi 的失控保护 |
| 飞手超控 | — | ✅ RC 模式开关 / 急停始终优先 |

### 8.2 UART3 上的 MAVLink 流量

机载程序的 system id 为 **254**，`MAV_TYPE_ONBOARD_CONTROLLER`（取自 [`mavlink_twin.py`](../mavlink_twin.py)）。

| 方向 | 消息 | 频率 | 用途 |
|---|---|---|---|
| Pi → 飞控 | `HEARTBEAT` | 1 Hz | 存活信号；飞控把 sysid 254 当作 GCS（`MAV_GCS_SYSID 254`、`FS_GCS_ENABLE 5`，超时在 SITL 中为 2 s、在 `fc_flight.parm` 中为 5 s → 降落） |
| Pi → 飞控 | `SET_POSITION_TARGET_LOCAL_NED`，`MAV_FRAME_BODY_OFFSET_NED`，速度 + 偏航角速度掩码 | 20 Hz | 来自安全层的安全指令 |
| Pi → 飞控 | `VISION_POSITION_ESTIMATE`（z = −离地高度） | 20 Hz | 路线 B（`VISO_DELAY_MS` 在 SITL 中为 50、在 `fc_flight.parm` 中为 40；`VISO_POS_M_NSE 0.1`）；Pi 照常发送，实机飞控忽略（`VISO_TYPE 0`） |
| Pi → 飞控 | `COMMAND_LONG` | 按需 | 切换模式、解锁、降落、`SET_MESSAGE_INTERVAL` 数据流请求 |
| Pi → 飞控 | `SET_GPS_GLOBAL_ORIGIN` | 一次 | 无 GPS 时设定 EKF 原点 |
| 飞控 → Pi | `LOCAL_POSITION_NED`、`ATTITUDE`、`SCALED_PRESSURE` | 20 Hz（按请求） | 用于围栏转向、地图坐标系、VentralCue 的位姿 |
| 飞控 → Pi | `RANGEFINDER` | 20 Hz（孪生：10 Hz） | 供 VentralCue 使用的下视 ToF |
| 飞控 → Pi | `SYS_STATUS`、`EKF_STATUS_REPORT`、`RC_CHANNELS` | 2 Hz | 电池、EKF 健康状态、飞手开关 |
| （仅仿真） | `SIM_STATE` | 20 Hz | 用于评分和模拟 ToF 射线投射的真值 |
| Mac 控制台 → 飞控（Wi-Fi，mavlink-router 14550） | `HEARTBEAT`（sysid 250）；`COMMAND_LONG` `DO_SET_MODE` LAND / 强制上锁 | 1 Hz；紧急停止时 | 控制台直连的紧急停止通道（§8.4）；sysid 250 不在 FS_GCS 范围内，因此永远不会掩盖机载程序丢失 |

带宽：上行约 2.3 kB/s、下行约 2.5 kB/s，大约是 115200 波特（每个方向 ≈ 11.5 kB/s）的五分之一。

### 8.3 仿真 ↔ 实机对应关系

| 功能 | 仿真 | 实机 |
|---|---|---|
| 相机 | Gazebo 鱼眼 → `gazebo/cam_bridge.py` → `/dev/shm` | 经 V4L2 的 UVC 相机（`companion/camera.py`） ✅ |
| 前 / 后 8×8 ToF | `MavlinkTwin.zones()` 根据 `SIM_STATE` + 世界布局做射线投射 ✅ | TWI0 / TWI1 上的 VL53L7CX ULD 驱动（`companion/tof_vl53l7cx.py`） ✅ |
| 下视 ToF + 光流 | Gazebo 测距传感器 → 打过补丁的 SITL JSON 后端；SITL 光流 | 经 MAVLink 的 MTF-01 |
| ArduPilot | SITL Copter-4.7.0 + `sitl/ardupilot_sitl.patch`，与 Gazebo 锁步 | F405-WMO，同一版本系列，实机参数见 [`fc_flight.parm`](../deploy/orangepi/config/fc_flight.parm) |
| MAVLink 链路 | 到 SITL 的 UDP | 经 mavlink-router 的 UART3 |
| 计算 | ROG / 台式机 / 服务器 / Mac mini / Jetson | Orange Pi A733，A76 核心：每个 50 ms 周期 p50 22 ms ✅ |

### 8.4 地面控制台（Mac）

✅ **已用于实飞**（见 [flight_tests](../flight_tests/README.md)；2026-10-17/18 曾通过局域网在 Pi 上做 SITL 测试，[`deploy/console/`](../deploy/console/)，报告在
[`deploy/console/docs/`](../deploy/console/docs/)，中文）。`ECPS Console.app`（Swift 外壳 + Web UI，中文 / 英文）显示大脑（脑叶、脉冲栅格图、下行神经元）、带实时 ToF 射线和安全层限幅的局部 3D 地图、相机画面以及飞行状态。它通过 ECL1（UDP 14700，`companion/console_link.py`；未设置 `console.port` 时关闭）与机载程序通信，并经 mavlink-router 与飞控通信（sysid 250，§8.2）。

- **控制权**：飞手用 RC 起飞；接管之后由控制台引导大脑：保持、巡逻、前往地图上的点（经 `ecps_pilot.py` 的航点层）、返回原点、键盘手动、降落。引导指令在安全 governor *之前*替换大脑的原始指令，因此 governor、看门狗、围栏转向和 RangeShield 仍然生效。控制台从不解锁或起飞。
- **紧急停止**，分两级：*降落*（大按钮 / Esc）在两条通道上发送 LAND（直达飞控，以及发给机载程序）；*切断*（长按 1.5 s）强制上锁。每条通道只重发到飞控确认一次为止（心跳或 COMMAND_ACK），因此之后 RC 模式开关仍然优先；机载程序的锁存让大脑在复位前一直无法取得控制权。
- **链路丢失**：1.5 s 没有控制台心跳 → 前往目标点 / 手动 / 跟踪 → 保持；保持 5 s 后仍未恢复 → 返回原点并降落（没有 RTL 层时：20 s 后降落）。

下图是叠加在大脑之上的控制台模式、飞手接管和两级紧急停止。机载程序从不解锁或起飞；它只在飞手拨到 GUIDED 与下一次模式切换之间飞行。

```mermaid
stateDiagram-v2
  state "On ground, disarmed" as Ground
  state "Pilot flies on RC<br/>LOITER or ALT_HOLD" as Pilot
  state "LAND requested<br/>FC lands" as Land
  state "E-stop level 1 latched<br/>LAND to the FC until confirmed" as Es1
  state "E-stop level 2 latched<br/>force disarm until confirmed" as Es2
  state InControl {
    state "HOLD<br/>hover, shield still active" as Hold
    state "PATROL<br/>brain cruises" as Patrol
    state "GOTO or route<br/>planned path, waypoint layer" as Goto
    state "TRACK<br/>search, approach, face marker" as Track
    state "MANUAL<br/>console sticks" as Sticks
    state "RTL<br/>RETURN then SETTLE 2 s" as Rtl
    [*] --> Hold : hand-over mode hold, the default
    [*] --> Patrol : hand-over mode patrol, or no console
    Hold --> Patrol : patrol
    Hold --> Goto : goto or route
    Hold --> Track : track
    Hold --> Sticks : manual on
    Hold --> Rtl : rtl, or console lost 5 s
    Patrol --> Rtl : battery below rtl.battery_pct
    Goto --> Hold : arrived, route done, timeout, link lost
    Track --> Hold : link lost
    Sticks --> Hold : manual off, link lost
  }
  Ground --> Pilot : pilot arms and takes off
  Pilot --> InControl : GUIDED, armed, 0.6 m up, sensors fresh
  InControl --> Pilot : mode switch, or FC heartbeat older than 2 s
  InControl --> Land : console land, watchdog, end of RTL
  Land --> Ground : FC disarms
  Pilot --> Es1 : console E-stop land
  InControl --> Es1 : console E-stop land
  Pilot --> Es2 : console E-stop kill
  InControl --> Es2 : console E-stop kill
  Es1 --> Es2 : kill
  Es1 --> Ground : landed, estop_reset
  Es2 --> Ground : disarmed, estop_reset
```

*从机载程序视角看到的飞行模式和行为状态。任何控制台命令都可在 InControl 内的模式之间直接切换（图中只画了经中心状态的转换）；飞控确认紧急停止后，RC 仍然优先，锁存使大脑在 `estop_reset` 之前无法取得控制权，而飞控处于解锁状态时 `estop_reset` 会被拒绝，除非强制执行。来源：
`deploy/orangepi/companion/console_link.py`（`Operator`、`_command`、`_estop_action`）、`real_drone.py`
（`in_control`）、`ecps_pilot.py`（`rtl_start`、`_rtl`）、`deploy/orangepi/config/companion.yaml`。*

下图是一条从控制台到飞控的前往目标点命令。该命令只改变目标；大脑继续飞行，其后的每一级安全环节仍然生效。

```mermaid
sequenceDiagram
  participant C as Mac console
  participant L as ConsoleLink rx thread
  participant O as Operator
  participant P as RoutePlanner thread
  participant T as Control loop, 20 Hz
  participant D as RealDrone
  participant F as Flight controller
  C->>L: CMD goto x, y over ECL1, UDP 14700, HMAC-signed
  L->>O: set_goal, checked inside geofence minus 0.4 m
  O-->>L: accepted, mode GOTO, plan_start queued
  L-->>C: ACK id, ok
  loop every tick
    T->>O: on_control, runs the queued calls
    O->>P: request path on the LocalMap, every 1 s
    P-->>O: A* path around mapped obstacles
    O->>T: pilot.set_waypoints with the path
    Note over T: brain, decoder, Operator passes the brain command,<br/>waypoint yaw bias, fence turn, shield, governor
    T->>D: send command
    D->>F: SET_POSITION_TARGET_LOCAL_NED via mavlink-router, only while in control
    T-->>C: TICK telemetry
  end
  O->>O: last waypoint reached, mode HOLD
```

*GOTO 命令的引导路径。来源：`deploy/orangepi/companion/console_link.py`（`_handle`、`_command`、
`Operator.set_route`、`on_control`、`_plan_progress`）、`route_planner.py`、`ecps_companion.py`、`real_drone.py`
（`send`）、`ecps_pilot.py`（`_waypoint`）。*

---

<a name="9-development-and-verification-architecture"></a>

## 9. 开发与验证架构

```mermaid
flowchart LR
  subgraph CODE["Shared code (bit-identical everywhere)"]
    RT["ecps_retina · my_minifly · ecps_decoder<br/>ecps_pilot · ecps_struct · mb"]
  end

  subgraph TWIN["Fast twin (rl/twin.py)"]
    T1["NED kinematics + SITL-identified lags<br/>ray-cast fisheye, ToF, baro<br/>randomised flow-error model"]
    T2["procedural worlds: cages, lowbox, empty"]
  end

  subgraph OPT["Optimisation (rl/cmaes_run.py)"]
    O1["CMA-ES, 12–14 candidates × 12–16 episodes<br/>fitness v3 → v6, hard safety constraints"]
    O2["train / hold-out / test split<br/>(cage20, lowbox_s0–49 never trained on)"]
  end

  subgraph GZ["Gazebo Harmonic + ArduPilot SITL (run_g4.py)"]
    G1["ecps295_quad airframe, fisheye, cages, lowbox<br/>lock-step RTF ≥ 0.95 or sim-clock mode"]
    G2["paired acceptance vs reference<br/>McNemar / bootstrap"]
  end

  subgraph HW["Real drone"]
    H1["bench: ToF, camera, Pi timing"]
    H2["R0–R6 cage stages<br/>hover → shield → route B → faults → walls → patrol"]
  end

  RT --> T1
  RT --> G1
  T1 --> O1 --> O2 -->|"best hold-out generation<br/>→ minifly/*.yaml"| G1
  G1 --> G2 -->|"accepted configs"| H1 --> H2
  G2 -.->|"fidelity checks, error models"| T1
```

| 机器 | 角色 |
|---|---|
| ROG 笔记本（Ryzen 9 5900HX，RTX 3070 Laptop） | Gazebo 8.15，3 个锁步实例；01:00–07:00 PT 为静默时段 |
| 台式机（R5 7500X3D，RTX 5060） | Gazebo 节点，2–4 个实例，可用时使用 |
| 实验室服务器（Xeon 6330，8 × RTX 4090，共享） | 使用仿真时钟运行大量 Gazebo 实例；仅在需要时使用 |
| Mac mini M4 | 快速孪生和 CMA-ES（单核最快） |
| Jetson AGX Orin | 快速孪生和 CMA-ES 的溢出任务 |

`python -m rl.gates all` 在每台机器上检查感觉门控、闭环冒烟测试和逐比特一致的锚点（12/12）。所有新选项默认关闭，因此旧配置可逐比特复现。

---

<a name="10-experimental-branches-that-were-not-adopted"></a>

## 10. 未采纳的实验分支

这些分支都已构建并测量过；保留它们是因为论文把它们作为对照或负面结果报告。

```mermaid
flowchart LR
  subgraph BYP["C4 bypass arm (rl/arms.py)"]
    BF["retina features"] -->|"8 tunable fixed-sign gains"| BDN["pseudo DN rates"] --> BDEC["same decoder + shield"]
  end
  subgraph MBX["Stage E mushroom body (mb.py)"]
    KC["300 Kenyon cells<br/>4–7 inputs each, 5 % k-WTA"] --> MBON["MBON approach output m"]
    DA["PPL1 (contacts, near misses)<br/>PAM (new coverage)"] -.->|"dopamine-gated depression"| MBON
    MBON -->|"scale forward, add saccade drive"| DEC2["decoder"]
  end
```

| 分支 | 内容 | 结局 |
|---|---|---|
| 对照组 C0 / C2 | 关闭大脑、去掉逼近、保度打乱、随机读出 | 网络是必需的（没有它接触次数约为 10–40×）；真实连线胜过 5/5 个打乱版本，但优势微弱 |
| C4 旁路 | 无 LIF 网络，用 8 个增益从特征映射到伪 DN 发放率，同一优化器 | 在常规场景中更好（Gazebo p = 0.015），但在无纹理时失去优势（OOD，p = 0.001） |
| 阶段 E 蘑菇体 | 在 v4 之上加 KC → MBON，带多巴胺门控可塑性 | 负面结果：学到的权重不比打乱的好（48 个生命周期） |
| S1 不后退 / S2 空间记忆 | 不加新传感器的规则 | 无效果 / 不显著；放弃 |
| S3 侧向 + 后向单点测距仪 | 不带安全层的 ToF 规则 | 发生接触的运行减少 38 %；被安全层取代 |
| `height_guard` | 高于 1.0 m 时下降 | 失败：ArduPilot 在它自己已被干扰的高度坐标系中执行；被路线 B 取代 |
| N3 第 1 轮 | 带安全层的 CMA，加权惩罚 | 安全性或覆盖率被牺牲掉；由带硬约束的第 2 轮取代 |

---

<a name="11-code-map"></a>

## 11. 代码地图

| 领域 | 文件 |
|---|---|
| 模型 | [`my_minifly.py`](../my_minifly.py)（v2–v4 构建器）、[`minifly/*.yaml`](../minifly/)（v0 … v4_eff、h2_*、c4_*、s*、sh5u、shfu、s5）、上游 `src/flydrones/brain/` |
| 感知处理 | [`ecps_retina.py`](../ecps_retina.py)、[`ecps_ventral.py`](../ecps_ventral.py)、[`ecps_map.py`](../ecps_map.py) |
| 决策 | [`ecps_decoder.py`](../ecps_decoder.py) |
| 安全 | [`ecps_pilot.py`](../ecps_pilot.py)、[`ecps_struct.py`](../ecps_struct.py)、上游 `src/flydrones/safety.py` |
| 无人机后端 | [`mavlink_twin.py`](../mavlink_twin.py)（路线 B、心跳、数据流请求、ToF 射线投射）、上游 `src/flydrones/drones/mavlink.py` |
| ArduPilot | [`sitl/`](../sitl/)（补丁、frame JSON、课程参数、`variants/`）、[`make_sitl_params.py`](../make_sitl_params.py) |
| Gazebo | [`gazebo/`](../gazebo/)（机架、世界、`cam_bridge.py`、`ood_world.py`）、[`run_g4.py`](../run_g4.py)、[`scripts/`](../scripts/) |
| 快速孪生 / RL | [`rl/twin.py`](../rl/twin.py)、[`rl/cmaes_run.py`](../rl/cmaes_run.py)、[`rl/params.py`](../rl/params.py)、[`rl/arms.py`](../rl/arms.py)、[`rl/shield_screen.py`](../rl/shield_screen.py)、[`rl/gates.py`](../rl/gates.py) |
| 可塑性（负面结果） | [`mb.py`](../mb.py)、[`rl/mb_life.py`](../rl/mb_life.py) |
| 部署 | [`deploy/desktop/`](../deploy/desktop/)（Gazebo 节点）；[`deploy/orangepi/`](../deploy/orangepi/)（机载程序运行时、PIL 链路、控制台链路）；[`pil_rog.py`](../pil_rog.py)（PIL 的 Gazebo 侧）；[`deploy/console/`](../deploy/console/)（Mac 地面控制台、其 SITL 测试台和端到端测试） |

下图是 `ecps_*.py` 模块之间的导入关系。三个运行器构建同一个 pilot：`run_g4.py`（Gazebo）、
`ecps_companion.py`（Orange Pi）和快速孪生的 `rl/episode.py`。

```mermaid
flowchart LR
  RG4["run_g4.py<br/>Gazebo runner"]
  COMP["ecps_companion.py + real_drone.py<br/>Orange Pi runtime"]
  EPI["rl/episode.py + rl/twin.py<br/>fast twin"]
  PIL["ecps_pilot.py"]
  RET["ecps_retina.py"]
  DEC["ecps_decoder.py"]
  STR["ecps_struct.py"]
  MAP["ecps_map.py"]
  VEN["ecps_ventral.py"]
  TGT["ecps_target.py"]
  LMK["ecps_landmark.py"]
  GPS["ecps_gps_anchor.py"]
  MT["mavlink_twin.py"]
  MB["mb.py"]
  UP["upstream flydrones<br/>Pilot, Retina, MotorDecoder, MavlinkDrone"]
  RG4 --> PIL & RET & DEC & LMK
  RG4 -->|"via gz_camera_drone.py"| MT
  COMP --> PIL & RET & DEC & LMK & GPS & TGT
  COMP -->|"RealDrone"| MT
  EPI --> PIL & RET & DEC & MB
  EPI --> MAP
  PIL --> STR & TGT & LMK & GPS
  STR --> MAP
  RET --> VEN
  MT --> VEN & MAP
  PIL -.->|"subclass"| UP
  RET -.->|"subclass"| UP
  DEC -.->|"subclass"| UP
  MT -.->|"subclass"| UP
```

*导入关系图，实线 = 导入，虚线 = 继承上游类。来源：所列文件中的 `import` 语句；`mb.py` 不导入任何 `ecps_*` 模块，由 `rl/episode.py` 接入。*

---

<a name="12-open-items"></a>

## 12. 未决事项

实飞中发现的问题（见 [flight_tests](../flight_tests/README.md)）：

- **后退反射**跟随高度，而不是障碍物。
- 大脑的**油门**输出恒为爬升。
- **扫视**几乎总是向右。
- **网**：感知不到笼网。
- **ToF 量程**在室外很短。
- **电机 M1**：信号线接触修复尚未飞行验证。

其他：

- **定时降落**：飞行定时器到时后原地降落；要先检查下方有什么（一次 PIL 运行降落在了箱子边缘上）。
- **实机失控保护地面测试**（以机载程序作为 GCS 的 `FS_GCS_ENABLE 5`）：状态待确认。
- **快速孪生 v3**（在按仿真节拍运行的 Gazebo 上重新拟合运动模型）正在评估中；相关选项默认关闭。
