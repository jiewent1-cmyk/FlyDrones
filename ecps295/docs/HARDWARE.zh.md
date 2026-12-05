> 中文译文，原文为 [HARDWARE.md](HARDWARE.md)（英文）。· [English](HARDWARE.md)

# 硬件

> 状态截至 2026-12-04（实际装机：11-24 起 MTF-01、ELP 摄像头、12-02 起 GPS 关闭）· 最终配置于2026-10-14确定（前置+后置VL53L7CX+本地3D地图，“w2map”）·
> 部件如何融入软件：[ARCHITECTURE.zh.md](ARCHITECTURE.zh.md)第7–8节 · 飞控设置：
> [FLIGHT_CONTROLLER.zh.md](FLIGHT_CONTROLLER.zh.md)

标签：**[course]** 属于ECPS 295套件 · **[added]** 本项目新增 · **[unverified]** 尚未在工作台确认或未从一手来源确认。

## 1. 机架与课程套件

| 部件 | 型号 | 说明 |
|---|---|---|
| 机架 | 4英寸X型四轴（课程机架） | 2S，交付时约260–290 g **[course]** |
| 飞控 | **Matek F405-WMO** | ArduCopter 4.7.0，刷入`MatekF405-TE`目标（MCU和引脚映射相同；不是`-bdshot`构建）；11-30 起为定制固件 flowgate（近地光流置零）**[course]** |
| 电调 | 4 × SoloGood 20A BLHeli_S | S5–S8使用DShot600 **[course]** |
| 螺旋桨 | Gemfan Hurricane 4024，双叶 | 电机3和4使用“R”桨 |
| 接收机 | Happymodel EP2（ELRS，CRSF） | UART2 **[course]** |
| 遥测 | 运行DroneBridge的Seeed XIAO ESP32-C3 | UART5，通过Wi-Fi连接Mission Planner **[course]** |
| GPS+罗盘 | HGLRC M100 Pro | 11-24 装机；飞控里 GPS 关闭（`GPS1_TYPE 0`，12-02 起）；罗盘启用但不参与 EKF 偏航（`EK3_SRC1_YAW 0`，只用于解锁检查）**[course]** |
| 视频 | AKK A11T VTX | OSD / FPV，不用于自主飞行栈 **[course]** |
| 机载计算机 | **Orange Pi Zero 3W**（Allwinner A733，2 × Cortex-A76，6 GB） | 由飞控的Vx焊盘供电 **[course]** |
| 电池 | Zeee 2S 2200 mAh | 放在Orange Pi上方的打印电池托板上 |

课程提供的Pi AI Camera（IMX500，CSI）不使用：它依赖Raspberry Pi软件栈。

## 2. 本项目新增的部件

| 部件 | 接口 | 用途 | 重量 | 成本 |
|---|---|---|---|---|
| **MicoAir MTF-01**（光流+测距，朝下） | 飞控SERIAL4，MAVLink | 无GPS速度和高度；11-24 取代 3901-L0X（日光下测距仅约 0.24 m） | （待确认） | （待确认） |
| **2 × Pololu #3418 VL53L7CX**（8×8多区ToF，60° × 60°，2 cm–3.5 m，8×8时≤ 15 Hz） | Orange Pi I²C TWI0（前），TWI1（后） | 障碍物测距→本地3D地图→安全层（RangeShield）；前方区域也输入大脑的LCn | 每个0.5 g | 每个$19.95（购入3个，1个备用） |
| **USB 摄像头：ELP OV7725**（水平120° / 对角150°，640×480，30 fps，卷帘快门） | Orange Pi USB-C | 大脑的眼睛；与仿真摄像头相同 | 裸板约5–8 g **[unverified]** | $27.99 |
| 3D打印部件（PETG，无支撑） | — | 光流传感器底座、Orange Pi盖板+电池托板、GPS桅杆、前/后ToF支架 | 合计约40 g | 耗材 |
| TPU起落脚 | — | 上电时镜头必须高于地面> 2 cm（3901-L0X 的要求；MTF-01 需重新核对，其光流最小工作距离 8 cm） | 6–10 g | 耗材 |

11-24 起已用 MTF-01（MAVLink）取代 3901-L0X。

## 3. 接线与引脚分配

飞行配置中的每个传感器和每个执行器都连接到飞控或机载计算机；每条连线边上都标明了总线类型。

```mermaid
flowchart LR
  FC["Matek F405-WMO<br/>ArduCopter 4.7.0"]
  ESC["4 × SoloGood 20A BLHeli_S"]
  MOT["4 × Gemfan Hurricane 4024"]
  FLOW["MicoAir MTF-01<br/>flow + rangefinder"]
  CMP["HGLRC M100 Pro<br/>GPS (disabled) + compass"]
  RX["Happymodel EP2 ELRS"]
  ESP["XIAO ESP32-C3 DroneBridge"]
  OPI["Orange Pi Zero 3W"]
  TOFF["VL53L7CX front<br/>Pololu 3418"]
  TOFR["VL53L7CX rear<br/>Pololu 3418"]
  CAM["USB camera<br/>ELP OV7725"]
  FC -->|"DShot600, S5–S8"| ESC
  ESC --> MOT
  FC <-->|"MAVLink, UART4 SERIAL4"| FLOW
  FC <-->|"I²C compass"| CMP
  FC <-->|"CRSF, UART2 SERIAL6"| RX
  FC <-->|"MAVLink2 57600, UART5 SERIAL3"| ESP
  FC <-->|"MAVLink2, UART3 SERIAL2"| OPI
  OPI <-->|"I²C TWI0, 0x29"| TOFF
  OPI <-->|"I²C TWI1, 0x29"| TOFR
  OPI <-->|"UVC over USB-C"| CAM
```

*飞行配置的总线图；电源轨见第3.3节。来源：本节引脚表、[ARCHITECTURE.zh.md](ARCHITECTURE.zh.md)第7.1节和`../deploy/orangepi/config/companion.yaml`。*

### 3.1 飞控

| 焊盘 | ArduPilot端口 | 设备 | 协议 / 波特率 |
|---|---|---|---|
| USB-C（扩展板） | SERIAL0 | 笔记本电脑 | MAVLink2 / 115200 |
| TX2 / RX2 | SERIAL6 | ELRS EP2 | RCIN（CRSF） |
| **TX3 / RX3** | **SERIAL2** | **Orange Pi** | MAVLink2；课程值460800，**建议115200**（UART3没有DMA） |
| **TX4 / RX4** | **SERIAL4** | **MTF-01** | MAVLink（`SERIAL4_PROTOCOL 1`） |
| TX5 / RX5 | SERIAL3 | ESP32-C3遥测 | MAVLink2 / 57600 |
| —（无焊盘） | SERIAL1、SERIAL5 | — | 必须禁用（−1），否则会占用MAVLink通道 |
| I²C | — | GPS模块罗盘 | — |
| S5–S8 | SERVO5–8 | 电调 | DShot600 |
| Vx | — | Orange Pi 5 V（4.5 A电源轨） | — |
| 4V5 | — | 接收机、ESP32、GPS（MTF-01 供电焊盘待确认） | — |

MTF-01 接线：供电焊盘与线序按实物确认（待确认）。

### 3.2 Orange Pi Zero 3W

| Orange Pi | 连接到 | 说明 |
|---|---|---|
| GPIO UART2，`/dev/ttyS2`（3针杜邦线）：引脚11（PB0，TX）→飞控RX3，引脚13（PB1，RX）←飞控TX3，引脚6 GND，另有第二根地线（Pi 14 脚 → 飞控 GND，11-30 之后加）。**不要使用引脚8/10**（UART0是U-Boot控制台：飞控数据流会导致Pi无法启动） | 飞控UART3 | TX/RX交叉连接；Pi上的mavlink-router必须使用与`SERIAL2_BAUD`相同的波特率 |
| GPIO 5 V | 飞控Vx | Pi的USB-C电源输入保持空闲 |
| **TWI0：SDA引脚3，SCL引脚5** | 前置VL53L7CX | 独立总线，默认地址0x29，通过设备树覆盖层启用 |
| **TWI1：SDA引脚38，SCL引脚40** | 后置VL53L7CX | 独立总线，地址0x29 · 12-03 在机上工作正常 |
| 3.3 V | 两个VL53L7CX VIN | 每个约100 mA；如果3.3 V引脚无法提供200 mA，则从Vx接入一个小型3.3 V LDO（共地） |
| USB-C ①（USB 3.1、OTG、DP替代模式） | 摄像头 | 短USB-C线或OTG转接头 |

VL53L7CX说明：

- **VIN必须是3.3 V，不能接5 V。**Pololu载板没有电平转换器；SDA/SCL电压随VIN。
- LPn和I2C_RST保持不连接（载板上LPn上拉，I2C_RST下拉）。每条总线只有一块板，因此不需要连接XSHUT。
- TWI2/TWI3可能是1.8 V **[unverified]**；不使用。
- ST ULD驱动程序每次上电都会通过I²C上传约84 KB固件。

### 3.3 电源

```mermaid
flowchart LR
  BAT["2S LiPo"] --> FC["F405-WMO<br/>battery pads"]
  FC -->|"Vx 5 V, 4.5 A"| OPI["Orange Pi Zero 3W"]
  FC -->|"4V5"| LOW["MTF-01 (supply to be confirmed) · EP2 · ESP32-C3 · GPS"]
  FC -->|"DShot600"| ESC["4 × ESC → motors"]
  BAT --> ESC
  OPI -->|"USB 5 V"| CAM["USB camera"]
  OPI -->|"3.3 V, ≈ 200 mA"| TOF["2 × VL53L7CX"]
```

## 4. 安装

| 部件 | 位置 | 关键尺寸 |
|---|---|---|
| 3901-L0X底座（2.9 g）（3901-L0X 数值，已被取代） | 机腹，底板4个孔（40 × 43 mm） | 镜头朝下，小箭头指向机头；开窗为32°半锥角，确保42°光流和27° ToF锥角无遮挡；裙边低于镜头约4 mm；使用1–1.5 mm泡棉胶带 |
| 起落脚 | 机臂 | **至少低于底板约27 mm**，确保上电时镜头高于地面> 2 cm（3901-L0X 的要求；MTF-01 需重新核对，其光流最小工作距离 8 cm） |
| Orange Pi盖板+电池托板（10.6 g + 8.2 g） | 顶板，4个孔（前部27 mm，后部33 mm，间距55 mm） | Pi倒挂在盖板下方；USB-C / mini-HDMI开孔朝+x，杜邦线出口朝−x |
| GPS桅杆（6.7 g） | 顶板尾部，2个孔，间距约17 mm | GPS高出顶板60 mm，高出电池顶部约13.5 mm；罗盘远离电池电流 |
| 前置VL53L7CX支架 | 底板前部孔下方，叠装在光流底座下 | 正对前方，接近螺旋桨盘高度 |
| 后置VL53L7CX支架 | GPS桅杆底座下方 | 正对后方 |
| 摄像头 | 机头 | 朝前，机头向下约12°（与孪生仿真一致） |

相对于实测重心的位置偏移：3901-L0X镜头约在底座中心前方11 mm、底板下方6.5 mm（`FLOW_POS_X/Y/Z`；3901-L0X 数值，已被取代，MTF-01 偏移待确认）；GPS天线约高出顶板64 mm，位于尾部孔后方6 mm（`GPS1_POS_X/Y/Z`）。全部安装完成后校准罗盘。

螺旋桨盘位于机头两侧约8°–82°范围内，因此60° ToF视场的外侧区域可能看到桨尖。可将板安装在桨尖前方/后方，或在软件中屏蔽这些区域（已在工作台检查，见第6节）。

生成脚本与说明见 [`../hardware/3d_print/`](../hardware/3d_print/)。

## 5. 重量预算［估算］

| 新增部件 | 重量 |
|---|---|
| MTF-01+底座 | 待称重 |
| 2 × VL53L7CX+线束+支架 | 约4–6 g |
| 摄像头（裸板、短线） | 约5–10 g |
| Orange Pi盖板+托板 | 18.8 g（100 %填充；30–40 %填充时更轻） |
| GPS桅杆 | 6.7 g |
| TPU起落脚 | 6–10 g |
| 接线 | 约2 g |
| **新增总重** | **约50–65 g** |

起飞总重约**300–350 g**。课程日志中学得的`MOT_THST_HOVER = 0.287`意味着推重比约3.5，增加负载后降至约2.9–3.0；主要代价是飞行时间减少约15–20 %。称量完成的无人机；如果质量变化超过10 g，则更新孪生仿真（机架JSON中的`mass`、`hoverThrOut`）。

## 6. 飞行前工作台测试

本节是 10-15 的计划；传感器验收已完成，见 [flight_tests](../flight_tests/README.md)。12-03 室外飞行中，VL53L7CX 在大多数帧里没有任何有效区。

| 测试 | 方法 | 用于更新 |
|---|---|---|
| 3901-L0X测距（已作废） | 对照卷尺，每隔0.1 m读取一次`rangefinder1`，范围0.1至2.0 m | `RNGFND1_MAX`、高度边界 |
| 光流速率和质量 | 查看DataFlash日志中的`OF`消息速率；手持传感器在垫子上方移动时观察`opt_qua`、`opt_m_x/y` | `SIM_FLOW_RATE`、垫子纹理 |
| 箱边缘过渡 | 将传感器扫过箱子边缘；再缓慢拿着无人机越过箱子，同时记录`XKF5` HAGL和距离 | 孪生仿真的光流/地形模型 |
| 上电条件 | 镜头分别距地面< 2 cm和> 2 cm时给飞控上电 | 起落脚高度 |
| VL53L7CX检测 | 测试笼网、黑箱、0.2 / 0.5 / 1.0 m处的白墙；记录区域读数和目标状态 | 孪生仿真和Gazebo中的ToF模型 |
| VL53L7CX低箱顶 | 箱顶低于传感器1–15 cm；查看各区域报告的距离 | 锥形模型（安全层假定“区域内最近回波”） |
| 螺旋桨遮挡 | 安装传感器，不装桨检查；再装桨并以低油门运行；查看边缘区域是否有固定的近距离读数 | 区域屏蔽掩码 |
| Orange Pi时序 | 以15 Hz读取两块板，并逐帧更新地图；使用`pil_replay.py`重放完整控制周期 | 计算预算（目标p99 < 25 ms） |
| 摄像头A与B对比（已作废：用 ELP OV7725） | 视场、曝光锁定（`v4l2-ctl -L`）、格式（`v4l2-ctl --list-formats-ext`）、延迟（LED+高速视频） | 摄像头选择、孪生仿真摄像头模型 |
