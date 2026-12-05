> 中文译文，原文为 [FLIGHT_TEST_PLAN.md](FLIGHT_TEST_PLAN.md)（英文）。· [English](FLIGHT_TEST_PLAN.md)

# 实机飞行测试计划

> **后续更新（2026-12-04）**：本页已被取代，是 10-15 的计划。实际飞行见 [flight_tests](../flight_tests/README.md)（11-25 首飞、12-02 网笼 LOITER、12-03 MiniFly 首次实飞）；课程航点任务 12-02 取消，改为 MiniFly AI 飞行 B1–B4；硬件改为 MTF-01（取代 3901-L0X），实机不用路线 B。G1–G4 日期是 10-15 的计划，G3 / G4 的新里程碑待确认。

> 状态截至 2026-10-15 · 硬件：[HARDWARE.md](HARDWARE.zh.md) · 飞控设置：
> [FLIGHT_CONTROLLER.md](FLIGHT_CONTROLLER.zh.md) · 论文目标 ICUAS 2027（全文截稿 2027-02-05）

计划从台架推进到处理器在环，再到笼中飞行。**每个阶段必须完整通过之后，才能开始下一个阶段。**

```mermaid
flowchart LR
  B["Bench<br/>3901-L0X · VL53L7CX · camera A/B"] --> F["First flight 10-28<br/>RC only, full logging"]
  F --> T["Twin update<br/>from flight logs + bench"]
  T --> P["PIL on the Orange Pi<br/>p99 < 25 ms"]
  P --> R0["R0 manual Loiter<br/>flow + ToF"]
  R0 --> R1["R1 companion<br/>GUIDED hover"]
  R1 --> R1b["R1b shield<br/>on the real drone"]
  R1b --> R2["R2 route B"]
  R2 --> R3["R3 companion faults"]
  R3 --> R4["R4 wall approaches"]
  R4 --> R5["R5 120 s patrol"]
  R5 -.-> R6["R6 brain-off arm<br/>(optional)"]
```

## 1. 安全规则（每次飞行）

- 两人操作：一人手持 RC，随时准备切到 Stabilize 模式接管；另一人负责记录。
- 装桨叶保护罩；电池电压高于 7.4 V 才能起飞。
- 机载高度上限 1.0 m、围栏半径 2.0 m（只在机载程序接管时生效）；飞控围栏关闭（[FLIGHT_CONTROLLER.md](FLIGHT_CONTROLLER.zh.md) §5）。
- 只有在机载程序看门狗和 `FS_GCS_ENABLE 5` 通过地面测试之后，才允许自主飞行。
- 每次起飞前都要执行课程 ARC 检查表。
- 按课程检查表的要求做 RC 失控保护测试（拆桨、已解锁、关闭遥控器 → 出现 "RADIO FAILSAFE"）。

## 2. 进笼之前

| 步骤 | 内容 | 退出条件 |
|---|---|---|
| 台架 | 3901-L0X 量程、光流速率与质量、箱子边缘的过渡、上电状态；VL53L7CX 探测（网、黑色箱子、墙）、矮箱顶、桨叶遮挡、时序；相机 A 与 B 对比 | 数值写回孪生模型和 Gazebo 传感器模型；相机选定（[HARDWARE.md](HARDWARE.zh.md) §6） |
| 首飞（10-28） | RC 飞行，完整 DataFlash 记录，`MOT_HOVER_LEARN 2` | 日志用于孪生更新 |
| 孪生更新 | 悬停油门、悬停电流、GUIDED 速度阶跃得到的时间常数、振动、`PM.Load` → SITL JSON + Gazebo 模型；台架测得的 `SIM_FLOW_RND`、`SIM_SONAR_RND`、`RNGFND1_MAX`；笼内照度与垫子纹理；实测障碍物布局 → `ecps295_cage20_real.sdf` | 回归测试（悬停、单墙、巡逻各 × 5）给出孪生误差表 |
| PIL | 在 Orange Pi 上运行，进程绑定到 A76 核心（`taskset`），`pil_replay.py` 回放录制帧，经过 Retina → MiniFly → 解码器 → MAVLink；20 Hz 连续 10 分钟，同时记录温度和降频情况（`/sys/class/thermal`）；路线 B 消息延迟与抖动；相机到动作的延迟（LED + 高速摄像） | 每个周期 **p99 < 25 ms**，无热降频 |

进笼前的四个步骤，每一步都以上表的退出条件作为放行门槛：

```mermaid
flowchart LR
  B["Bench<br/>3901-L0X · VL53L7CX · camera A/B"] -->|"gate: numbers written back into the twin<br/>and the Gazebo models, camera chosen"| F["First flight 10-28<br/>RC only, full logging"]
  F -->|"gate: logs for the twin update"| T["Twin update<br/>hover throttle, time constants,<br/>obstacle layout"]
  T -->|"gate: regression hover, single wall,<br/>patrol × 5 each gives a twin-error table"| P["PIL on the Orange Pi<br/>taskset, pil_replay.py"]
  P -->|"gate: p99 under 25 ms per tick,<br/>no thermal throttling"| C["Cage flights"]
```

*进笼前的阶梯与放行 / 禁止放行门槛；每个门槛都对应 §2 表中的退出条件。来源：本页、§2 和 §5。*

## 3. 笼中阶段

| 阶段 | 内容 | 重复次数 | 主要指标 |
|---|---|---|---|
| R0 | 光流 + ToF 上的手动 Loiter（课程 A+ LIDAR 选项） | 3 × 60 s | 漂移、高度标准差 |
| R1 | 机载程序 GUIDED 悬停，大脑在环，无前向运动 | 5 × 60 s | 位置与高度标准差、周期耗时、误触发动作 |
| R1b | 在实机上启用安全层：以恒定速度指令冲向箱子 / 网墙 | 前向、后退、斜向各 × 3 | 停止距离相对 d_safe、滑动、失速或振荡 |
| R2 | 路线 B：带与不带路线 B 时，让无人机搬过 / 飞过 0.4–0.6 m 的箱子 | 各 5 次 | 飞控高度误差、朝围栏爬升 |
| R3 | 机载程序故障：对机载程序进程执行 `kill -STOP`；拔掉相机或让相机画面卡住 | 各 3 次 | 进入悬停 / 降落的时间、降落质量 |
| R4 | 撞墙测试：贴胶带的墙正面撞、贴胶带的墙偏 0.45 m 撞、裸墙正面撞；MiniFly v4 与经典基线对比，两者都带安全层，另加 v4 不带安全层 | 3 种墙 × 2 种控制器 × ≥ 5 | 接触、最小间距、刹车与脱离的触发点 |
| R5 | 在真实笼子布局中巡逻 120 s；v4 + 路线 B 与基线对比 | 2 种控制器 × ≥ 5 | 接触次数、近失次数、路径长度、覆盖率 |
| R6 | （可选）在 R4 中关掉大脑 | × 3 | — |

笼中各阶段，只有在上一阶段的门槛达成之后才能进入：

```mermaid
flowchart LR
  R0["R0 manual Loiter<br/>flow + ToF, 3 × 60 s"] -->|"gate: companion watchdogs and FS_GCS_ENABLE 5<br/>ground test passed, holds position on flow + ToF"| R1["R1 companion GUIDED hover<br/>5 × 60 s"]
  R1 -->|"gate: GUIDED hover at least 60 s,<br/>position and height SD recorded (G2)"| R1B["R1b shield on the real drone<br/>forward, backward, diagonal × 3"]
  R1B -->|"gate: stopping distance vs d_safe<br/>recorded, no stall or oscillation"| R2["R2 route B<br/>5 flights with and without"]
  R2 -->|"gate: route B verified on the real drone (G3)"| R3["R3 companion faults<br/>kill -STOP, camera unplug, 3 each"]
  R3 -->|"gate: time to hover and land,<br/>landing quality recorded"| R4["R4 wall approaches<br/>3 walls × 2 controllers × at least 5"]
  R4 -->|"gate: at least 5 wall approaches<br/>per condition (G3)"| R5["R5 120 s patrol<br/>2 controllers × at least 5"]
  R5 -.-> R6["R6 brain-off arm<br/>optional, × 3"]
```

*笼中阶梯与放行 / 禁止放行门槛；门槛文字取自 §3 的指标和 §5 的里程碑标准。来源：本页、§1、§3 和 §5。*

总共约 75 次飞行；按每块电池 4–5 次算，相当于 15–20 个笼子日、每天 1–2 小时。考试周和寒假临近时要尽早预订笼子。

## 4. 地面真值与记录

- 天花板上架一台手机或 GoPro 朝下拍摄，无人机顶部贴 ArUco 标记；轨迹离线跟踪，用 24 英寸垫子网格标定比例。
- 同步记录：DataFlash 日志、机载程序日志（与 `run_g4.py` 相同的逐周期 CSV 字段）、外部视频；起飞时给一个同步事件（LED 闪一下或拍手）。
- `real_report.py`（待编写）复用 `patrol_report.py` 和 `matrix_stats.py`，使实机飞行与仿真产出相同的表格。

## 5. 里程碑

| 门槛 | 日期 | 标准 |
|---|---|---|
| G1 | 11-01 | 仿真对照做完（关大脑、打乱接线、基线）；论文大纲定稿 |
| G2 | 11-22 | 实机在光流 + ToF 上保持位置；机载程序 GUIDED 悬停 ≥ 60 s；PIL p99 < 25 ms |
| G3 | 12-20 | 路线 B 在实机上验证通过；每种条件 ≥ 5 次撞墙测试 |
| G4 | 01-10 | 数据冻结 |

备用方案：如果 Orange Pi 没能赶上 G2，大脑改在笔记本上通过数传链路运行（论文中要如实写明）；如果笼子时间紧张，R5 降级为演示，主表用 R2 和 R4。

## 6. 已知风险

| 风险 | 缓解措施 |
|---|---|
| 首飞坠机或硬件延误 | 备件桨叶、电机、一个 ESC；大脑改在笔记本上运行的备用方案 |
| 3901-L0X 在真实垫子上不稳定（光照、纹理） | 额外照明；在垫子上贴随机胶带（模型中已体现）；3901-L0X 已换成 MTF-01（11-24） |
| VL53L7CX 漏检网或黑箱子，或边缘分区看到桨叶 | 先做台架测试；屏蔽被遮挡的分区；地图保留此前的命中，围栏作为兜底；必要时用纸板障碍物或反光条 |
| 光流 EKF 漂移带动地图一起移动 | 漂移是 Gazebo 中的主要残余风险（漂移 0.82 m 时最近距离 0.5 cm）；基于距离变化率的安全层不依赖 EKF |
