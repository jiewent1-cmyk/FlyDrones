> 中文译文，原文为 [GLOSSARY.md](GLOSSARY.md)（英文）。· [English](GLOSSARY.md)

# 术语表

报告、实验记录和代码中使用的术语、阶段名和配置名。

## 果蝇神经科学（MiniFly 细胞类型）

| 术语 | 在本项目中的含义 |
|---|---|
| MiniFly | 上游 FlyDrones 提供的约 1,000 神经元手工接线替身连接组；细胞类型名和通路遵循已发表的果蝇飞行环路（不是真实果蝇数据） |
| LIF | 漏电积分放电脉冲神经元模型，事件驱动（`flydrones.brain.lif`） |
| R1-R6, T4a–d | 光感受器和方向选择性运动细胞，由视网膜的光流网格驱动 |
| HS / VS | 水平 / 垂直小叶板切向细胞（视动反应的偏航和俯仰） |
| LPi | 小叶板内固有抑制细胞（对向运动） |
| LPLC2 / LC4 | 逼近检测细胞 |
| PVLP | 驱动 DNp03 的逼近整合细胞；PVLP_inh 实现左右竞争 |
| LAL_inh | 对 DNg02 的转向抑制 |
| 平衡棒（haltere） | 机体旋转（陀螺仪偏航角速度）输入 |
| **LCb** | v2 新增：“空白”细胞，视野中央纹理突然消失（纯色墙面） |
| **LCn** | v3 新增：“近侧”细胞，横向光流不对称 → 转向远离；从 S5 起还加入前方 ToF 接近信息 |
| **LCv** | v4 新增：腹侧细胞，检测无人机下方抬升的表面 |
| DNg02 | 控制拍翅幅度的下行神经元 → 油门和偏航 |
| DNp03 | 控制逃避性扫视的下行神经元 → 扫视 + 刹车 |
| DNp01 | 巨纤维 → 逃逸 |
| **MDN** | v4 新增：“moonwalker”下行神经元 → 后撤（倒飞退出） |
| KC / MBON / PPL1 / PAM | Kenyon 细胞、蘑菇体输出神经元、惩罚 / 奖励多巴胺神经元（阶段 E） |
| 传出副本（efference copy） | 自身运动指令的副本，用来抑制自己产生的感知线索（C1：转弯后出现空白线索） |

## 软件组件

| 术语 | 含义 |
|---|---|
| EcpsRetina | 相机 → 每只眼 6×8 网格：光流、逼近、空白、近侧、腹侧 |
| VentralCue | 无人机下方的表面高度，T = 气压计 − ToF |
| EcpsDecoder | DN 发放率 → 飞行指令；扫视、谨慎、后撤、传出副本状态机 |
| EcpsPilot | 20 Hz 主循环、看门狗、围栏回转、结构规则 / 安全层钩子 |
| SafetyGovernor | 上游指令限制：限幅、限斜率、高度上限、围栏、电池、大脑看门狗 |
| StructGuard | S1–S3 结构规则（`ecps_struct.py`） |
| RangeShield | 作用在 ToF 测距值上的速度层控制障碍函数滤波器（S4） |
| LocalMap | 由两块 8×8 ToF 板构建的 S7 局部 3D 占据地图（`ecps_map.py`） |
| MavlinkTwin / `mavlink_twin.py` | ECPS MAVLink 后端：路线 B、机载程序心跳、数据流请求、模拟 ToF |
| 快速孪生（fast twin） | `rl/twin.py`，用于筛选和 CMA-ES 的运动学仿真器 |
| 门控 / 锚点（gates / anchors） | `rl.gates`：感觉门控、冒烟测试，以及跨机器逐位一致的结果哈希 |

## 飞控与导航

| 术语 | 含义 |
|---|---|
| 路线 B | 机载程序把相对*地面*的高度作为 ExtNav z 发送（`VISION_POSITION_ESTIMATE`）；修复矮箱造成的高度污染（仿真配置；实机 11-30 起用测距定高 `EK3_SRC1_POSZ 2`） |
| ExtNav | ArduPilot 外部导航源（`EK3_SRC1_POSZ 6`、`VISO_TYPE 1`） |
| EKF3 | ArduPilot 的状态估计器；实机上融合光流 + 测距 + IMU，偏航只靠陀螺（仿真中用 ExtNav z 和罗盘偏航） |
| GUIDED | ArduPilot 中接受来自机载程序的速度目标的模式 |
| MSP | MultiWii 串行协议；早先 3901-L0X 与飞控通信所用的协议；现装的 MTF-01 走 MAVLink |
| CRSF | ELRS 接收机协议 |
| 机载程序失控保护（companion failsafe） | 飞控把机载程序（sysid 254）当作地面站；心跳丢失 2 s → 降落 |
| SITL | ArduPilot 软件在环 |
| 同步推进 / RTF（lock-step / RTF） | Gazebo 与 SITL 同步推进；实时因子；运行要求 RTF ≥ 0.95 |
| 仿真时钟（sim clock） | `ECPS_SIMCLOCK`：Python 时间由 Gazebo 帧时间戳驱动，因此任意 RTF 下运行结果都有效 |
| PIL | 处理器在环：在 Orange Pi 上运行控制栈，输入为录制回放 |
| CBF | 控制障碍函数；这里指半平面约束 v·uᵢ ≤ α(dᵢ − d_safe) |

## 世界与指标

| 术语 | 含义 |
|---|---|
| cage20 / cage10 | 20 英尺 / 10 英尺课程笼子的 Gazebo 模型（网绳、垫子、箱子、灯） |
| lowbox_s0–49 | 50 个带矮箱（0.2–0.75 m）和 1.1 m 箱堆的测试世界，距起飞点 1.0–2.3 m |
| 空场景（empty） | 没有障碍物的笼子；每次扫视都是误报 |
| 接触（contact）/ 有接触的运行次数 | 任何碰撞 / 至少发生一次碰撞的运行数 |
| 近失（near miss） | 没有接触，但接近距离小于近失半径 |
| 间距（clearance） | 与障碍物的最小距离（部分表格中取所有运行的 5 % 分位数） |
| 覆盖率（coverage） | 巡逻中访问到的笼子格子占比 |
| 安全层周期数（shield ticks） | 安全层改变了指令的周期数（限幅 / 后撤 / 脱困） |
| 分布外模式（OOD modes） | 分布外测试：`notex`、`lowlight`、`halfcam`、`wind`、`tof` 故障、`ghost`（不可见障碍物） |

## 阶段（按时间顺序）

| 阶段 | 内容 | 报告 |
|---|---|---|
| S4–S5, G1–G4 | 孪生仿真各层、Gazebo 机体、相机、笼子、由相机驱动的 MiniFly 飞行 | 1 |
| S2 | 定制的 MiniFly v1 → v4 | 1 |
| S7d / S7e / S7b | 光流导航、路线 B、机载程序故障 | 2 |
| S8（E1–E3） | 消融实验、1,260 次飞行 | 3 |
| A0–A4, B1–B3 | GPS 笼子中的 CMA-ES、对照各组 | 4 |
| H0–H3 | 硬件对齐：Gazebo 门控、孪生标定、重新优化、验收 | 5 |
| C0 / C1 / C2 / C4 | 关闭大脑且无逼近 / 传出副本 / 打乱接线 / 旁路与完整对照 | 5, 6 |
| D | 分布外测试 | 6 |
| E | 蘑菇体可塑性（阴性结果） | 8 |
| S1–S3 | 没有前向传感器的结构规则 | 7 |
| S4 / S5 | 测距安全层 / 把 ToF 送入大脑 | 7 |
| S6 / S7 | 更低成本的传感器布局 / 8×8 ToF + 局部 3D 地图 | 7 §8 |
| N1–N6 | 路线评审：更大样本量、带安全层的 N3 CMA、N4 压力测试、N5 预注册验收、N6 台架 + 实机 | 7 |
| R0–R6, G1–G4 | 实机测试阶段与里程碑 | [FLIGHT_TEST_PLAN.zh.md](FLIGHT_TEST_PLAN.zh.md) |

## 配置名称（`minifly/*.yaml`，安全层条件）

| 名称 | 含义 |
|---|---|
| v0 … v4, v1_1 … v3_2 | MiniFly 各代（[ARCHITECTURE.zh.md](ARCHITECTURE.zh.md) §3） |
| v4_eff | v4 + C1 空白线索传出副本；自 10-13 起为默认 |
| es2, es3 | 来自 GPS 笼子的 CMA-ES 解码器（报告 4） |
| h2_s1 … s8 | 在 v4 上带硬件上限的 CMA（完整组）；h2_s3 被接受为保守变体 |
| c4_s1 … s8 | 旁路组（无 LIF 网络） |
| s1_noback, s2_mem, s2_memw, s3_rng, s23, s12 | 结构规则变体 |
| sh5u | 带 5 个单区 ToF 的安全层（前方一对 ±25° + 右 / 后 / 左）和脱困 |
| shfu | 带 8×8 前向阵列 + 右 / 后 / 左的安全层 |
| s5 | sh5u + 把 ToF 送入大脑（LCn） |
| f3b, m2, w2, w1map | S6/S7 布局：3 × VL53L1X；前 + 后 VL53L5CX；前 + 后 VL53L7CX 无地图；仅前向 + 地图 |
| **w2map** | **最终方案：前 + 后 VL53L7CX + 局部 3D 地图 + 安全层** |
