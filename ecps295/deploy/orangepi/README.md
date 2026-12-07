# ECPS295 Orange Pi Zero 3W 部署包 / deployment package

部署于 2026-10-15（Orange Pi `root@<pi-ip>`，Armbian 26.8.3 / Ubuntu 26.04，内核 6.6.98，Python 3.14.4）。
完整测试报告见 [`docs/ECPS295_OrangePi部署与性能测试报告_20261015.zh.md`](docs/ECPS295_OrangePi部署与性能测试报告_20261015.zh.md) / [英文版](docs/ECPS295_OrangePi部署与性能测试报告_20261015.en.md)。
Full test report: [English](docs/ECPS295_OrangePi部署与性能测试报告_20261015.en.md) (+ [中文](docs/ECPS295_OrangePi部署与性能测试报告_20261015.zh.md)).

## Pi 上的布局 / Layout on the Pi (`/opt/ecps295`)

| 路径 / path | 内容 / content |
|---|---|
| `venv/` | Python 3.14 venv: numpy 2.4.6, scipy 1.17.1, cma 4.5.0, PyYAML 6.0.3, pymavlink 2.4.50, opencv-python-headless 5.0.0.93, pyserial, smbus2, psutil |
| `src/flydrones/` | upstream FlyDrones（与 ROG / Mac mini 相同 / identical） |
| `ecps295/` | 机载运行代码 = ROG `~/sim/rl_h2/ecps295`（Gazebo 验收用的同一份；含 S7 地图 `ecps_map.py`、`minifly/s7_w2map.yaml`；不含 gazebo/） |
| `twin/` | 快仿真代码 = Mac mini `~/rl_exp/s1b`（SIL 等价性测试、`rl.gates`） |
| `companion/` | 本包：`ecps_companion.py`（主程序）、`real_drone.py`（真机/台架后端）、`camera.py`、`tof_vl53l7cx.py`、`pil_link.py`（Gazebo 处理器在环，10-16） |
| `drivers/vl53l7cx/` | ST ULD（stm32duino/VL53L7CX，BSD-3，未改动）+ Linux i2c-dev 平台层 → `linux/libvl53l7cx.so` |
| `config/companion.yaml` | 硬件配置：模型、MAVLink、相机、两块 ToF（总线、方向翻转） |
| `config/mavlink-router.conf` | → `/etc/mavlink-router/main.conf` |
| `config/fc_flight.parm` | Guided 启动校验清单：GCS 失联、测距定高（POSZ 2）、GPS 关闭、光流方向、围栏关闭、RC/EKF/电池 failsafe；需由飞手在地面读写飞控后核对 |
| `systemd/ecps-companion.service` | → `/etc/systemd/system/`（11-25 起开机自启；默认 shadow，B3 飞行时用 drop-in 设为 guided） |
| `scripts/` | `install_pi.sh`、`profile_matrix.sh`、`sil_equiv.py`、`sitl_hil_test.py`、`tof_probe.py`、`cam_probe.py`、`pil_link_test.py`（PIL 报文乱序的离线测试，10-21） |
| `build/` | mavlink-router 源码与编译、ArduPilot Copter-4.7.0 SITL（测试用） |
| `logs/` | 每次运行一个目录：`ticks.csv`、`system.csv`、`run.json` |

系统改动 / system changes: `/boot/armbianEnv.txt` 加 `overlays=i2c0 i2c1 uart2`（备份 `/root/ecps_backup/armbianEnv.txt.pre_ecps`；uart2 于 2026-10-31 加入，备份 `/root/ecps295_backups/20261031_uart2/`）
→ `/dev/i2c-0`（TWI0，PB2/PB3，排针 3/5）、`/dev/i2c-1`（TWI1，PB7/PB8，排针 38/40）；apt: i2c-tools meson ninja-build
libsystemd-dev pkg-config build-essential；`mavlink-routerd` 装到 `/usr/bin`，`mavlink-router.service` 开机启动。
飞控串口 = UART2 `/dev/ttyS2`（PB0 TX 排针 11 → 飞控 RX3，PB1 RX 排针 13 ← 飞控 TX3，GND 排针 6，另加第二根地线（排针 14 → 飞控 GND，11-30 之后）。**不要接排针 8/10（UART0）**：那是 U-Boot 控制台，飞控上电后持续发送的数据会打断自动启动，Pi 开不了机（2026-10-31）。
原有的 `uart0-pb9-pb10` overlay（`/dev/ttyS0`）和 `/root/opiRasPiUartTest` 未改动。

## 服务与进程 / Services and processes

Pi 上的常驻进程和它们之间的链路。The resident processes on the Pi and the links between them.

```mermaid
flowchart LR
  FC["Matek F405-WMO<br/>ArduCopter 4.7.0"]
  SEC["ecps-security.service<br/>nftables allowlist"]
  MR["mavlink-router.service<br/>mavlink-routerd"]
  CP["ecps-companion.service<br/>ecps_companion.py<br/>ECPS_MODE=shadow"]
  CAM["camera thread<br/>V4L2 /dev/video0"]
  TOF["ToF threads ×2<br/>/dev/i2c-0 and /dev/i2c-1"]
  MKT["marker detector thread<br/>ArUco, A55 cores"]
  CON["ECPS Console.app<br/>Mac ground console"]
  FC <-->|"UART2 /dev/ttyS2<br/>MAVLink2 115200"| MR
  MR <-->|"UDP 14560 localhost"| CP
  MR -->|"UDP 14550"| CON
  CAM -->|"192×144 gray frames"| CP
  TOF -->|"8×8 zones at 15 Hz"| CP
  CP --> MKT
  CP <-->|"UDP 14700 ECL1"| CON
  SEC -.->|"filters incoming UDP 14550"| MR
  SEC -.->|"filters incoming UDP 14700"| CP
```

*机载服务、传感器线程和控制台链路。The onboard services, the sensor threads and the console link. Sources:
`systemd/ecps-companion.service`, `systemd/ecps-security.service`, `config/mavlink-router.conf`, `config/companion.yaml`,
`companion/ecps_companion.py`, `companion/console_link.py`.*

## 开机流程 / Boot sequence

装好之后的开机顺序。The boot order after installation.

```mermaid
flowchart TD
  BOOT["Power on<br/>armbianEnv overlays i2c0 i2c1 uart2"] --> DEV["/dev/i2c-0 and /dev/i2c-1<br/>/dev/ttyS2"]
  DEV --> SEC["ecps-security.service<br/>enabled at boot<br/>nftables allowlist"]
  SEC --> MR["mavlink-router.service<br/>enabled at boot<br/>FC UART to UDP 14560 and 14550"]
  MR --> MAN["systemctl start ecps-companion<br/>installed, not enabled at boot<br/>ECPS_MODE=shadow"]
  MAN --> CON["ECPS Console.app connects<br/>HELLO heartbeat at 5 Hz<br/>guidance needs ECPS_MODE=guided"]
```

*开机顺序：`ecps-security.service`、`mavlink-router.service` 和 `ecps-companion.service` 均开机自启（ecps-companion 自 11-25 起；默认 shadow，B3 用 drop-in 设 guided）。
地面测试通过后手动 `systemctl start`。Boot order: `ecps-security.service` and `mavlink-router.service` start at boot,
`ecps-companion.service` starts at boot since 11-25; it defaults to shadow, with a guided drop-in for B3. Sources:
`scripts/install_pi.sh`, `systemd/*.service`, `config/ecps-security.nft`.*

## 常用命令 / Commands

重新部署前给控制台 Mac 连接手机热点，并以该地址放行 MAVLink / ECL1：
`ECPS_GCS_IP=<Mac 当前热点地址> deploy/orangepi/scripts/deploy_to_pi.sh ...`。安装会关闭 TCP 5760，启用 nftables，
只允许该地址访问 UDP 14550 / 14700；Pi 将生成 `/opt/ecps295/config/console.key`（32 字节，权限 600）。
通过受信任的 SSH 连接将 key 安全复制到 Mac；在应用连接设置中粘贴 `base64 -i console.key` 输出，应用保存在钥匙串。
ECL1 报文使用 HMAC-SHA256、30 秒时间窗和递增序号；更换控制 Mac 或重装前应安全备份 key。现场 Mac 与 Pi 都连手机热点，NetBird 用于远程管理。

首次 Guided 启动会读回并比对 `fc_flight.parm` 中每个参数；不符或未响应时拒绝 Guided。与电池有关的参数（低压阈值、解锁电压、电机电压补偿、
角速度环 PID、悬停油门）从 2026-12-02 起不在这个文件里，见下面的「电池参数档」。2026-11-30 起高度改为飞控直接用下视测距（`EK3_SRC1_POSZ 2`、`VISO_TYPE 0`），围栏按 11-25 决定关闭（`FENCE_ENABLE 0`）。参数文件不会由安装脚本自动写入飞控。FS_GCS_TIMEOUT 为 5 秒；应先无桨验证所有 failsafe 和围栏动作。

### 电池参数档（2S / 3S，2026-12-02）

同一架机可以用 2S 或 3S 电池。与电压有关的飞控参数按电池分成两套：`config/fc_profiles/2s.parm`、`3s.parm`。
飞控用 `BATT_SERIAL_NUM` 记录自己当前加载的是哪一套（2 / 3；-1 = 从未被纳管）。机载程序每次启动（shadow 和 guided，
飞控上锁时）按 `companion/battery_profile.py` 处理：

| 电池电压 | 飞控状态 | 机载程序的动作 |
|-|-|-|
| < 5 V（只插 USB） | — | 跳过 |
| 6.0–8.75 V = 2S，9.0–13.1 V = 3S | 标记与电池一致，参数与参数档一致 | 正常 |
| 同上 | 标记与电池一致，但参数被改过（例如在 MP 里调了 PID） | 禁止解锁 |
| 同上 | 标记是另一套 | 目标参数档已调好（`@status tuned`）且 `auto_switch` 开 → 自动切换；否则禁止解锁 |
| 同上 | 未纳管（-1），参数正好符合当前电池的参数档 | 正常（不写参数） |
| 同上 | 未纳管，参数不符 | 禁止解锁 |
| 8.75–9.0 V 或 > 13.1 V，或 15 s 内电压不稳定 | — | 禁止解锁 |

"禁止解锁"的做法是把 `BATT_ARM_VOLT` 写成 20 V，飞控报 `Battery 1 below minimum arming voltage`，控制台电池栏显示
"参数不符，禁止解锁"，同时发 STATUSTEXT。用 `fc_profile.py apply` 或 `capture` 修好后即恢复。切换时先写 20 V 阻止解锁，最后写标记，
中途失败时飞控保持在禁止解锁状态。飞控已解锁时机载程序不写任何参数。运行中换成另一种电池（电压稳定落到另一档）会立刻禁止解锁，
需要重启机载程序。Guided 启动时，如果电池参数档检查没通过，机载程序拒绝启动。

人工工具（Pi 上，飞控上锁，连 mavlink-router 的 bench 端口，默认 `udpin:127.0.0.1:14570`，`--url` 可改）：

```sh
$PY $R/scripts/fc_profile.py status                     # 电池几 S、飞控标记、飞控与两套参数的差异、机载程序会怎么做
$PY $R/scripts/fc_profile.py capture 2s                 # 第一次纳管 / 在 MP 里调参之后：把飞控当前值存进 2s.parm 并标记飞控
$PY $R/scripts/fc_profile.py apply 3s --allow-untuned   # 3S 首次台架 / 调参：写入未调参的 3S 起始值
```

`capture` 改的是 Pi 上的 `/opt/ecps295/config/fc_profiles/`，要拷回仓库，否则下次部署会被覆盖。3s.parm 目前是估算的起始值
（`@status untuned`，PID 为 2S × 0.45，`BATT_CAPACITY` 是占位值），机载程序不会自动切换到它。转成 `tuned` 之前要做：
填实际电池容量，卸桨核对电压读数和失效保护，第一次 3S 悬停日志（学到的 `MOT_THST_HOVER`、RATE / PIDR 无振荡），FFT 后设谐波陷波，
AutoTune，然后 `capture 3s`，把文件里的 `@status` 改成 `tuned`。3S 的 SITL 机体模型：`ecps295/sitl/ecps295_3s.json`（估算值）。
测试：`scripts/batt_profile_test.py`（离线）、`scripts/sitl_batt_profile_rog.py`（ROG 上 ArduPilot SITL 端到端）。

```sh
R=/opt/ecps295; PY=$R/venv/bin/python
# 台架（不接飞控）：真实相机 + 真实 ToF / bench, no FC
$PY $R/companion/ecps_companion.py --mode bench --affinity 6,7 --seconds 60
# 无传感器的冒烟测试 / smoke test without sensors
$PY $R/companion/ecps_companion.py --mode bench --camera sim --tof sim --affinity 6,7 --seconds 30
# 传感器台架 / sensor bench
$PY $R/scripts/tof_probe.py --sensor front            # 再加 --orient 做方向标定
$PY $R/scripts/cam_probe.py --device /dev/video0
# 接飞控、只旁路（发心跳 + 路线 B 高度，不发速度）/ FC connected, shadow
systemctl start ecps-companion        # 默认 ECPS_MODE=shadow
journalctl -u ecps-companion -f
# 地面测试通过后才改 guided / guided only after the ground tests
systemctl edit ecps-companion          # [Service] Environment=ECPS_MODE=guided
```

**安全约定 / safety contract:** 伴飞程序从不解锁、不起飞、不切模式（只有在它掌控时、看门狗要求时发 LAND）。
只有 `--mode guided` 且飞控自己的心跳报告 GUIDED + 已解锁（心跳 < 2 s）时才发送速度指令；飞手把模式开关拨离
GUIDED 立即收回控制权。The companion never arms, takes off or changes mode (except LAND from a watchdog while in control).

## Gazebo 处理器在环 / Gazebo PIL (2026-10-16)

Gazebo + SITL 在 ROG（`~/sim/rl_h2`，单实例），大脑和安全层用 Pi 上的真实机载程序；相机帧和按真值计算的前后 8×8 ToF 经 UDP 从 ROG 发来，
MAVLink 由 SITL 直接发给 Pi。所有连接由 ROG 发起，走局域网。详见报告第 10 节。
Gazebo + SITL on ROG, the real companion on the Pi; camera frames and the emulated ToF arrive over UDP, SITL talks MAVLink straight
to the Pi. All flows start from ROG, over the LAN. See §10 of the report.

```sh
# Pi（先启动；等不到飞控心跳会以退出码 1 结束，重试即可 / start first, retry on exit code 1）
$PY $R/companion/ecps_companion.py --mode guided --pil 14600 --url udpin:0.0.0.0:14561 --seed <k> \
    --set safety.max_flight_s=420 --affinity 6,7 --tag pil_<name> --log-dir $R/logs/pil
# ROG（不加 --ext-height：路线 B 高度由 Pi 发送 / no --ext-height, the Pi sends route B）
INST=0 ECPS_SIMCLOCK=1 ECPS_TOF_CONE3D=1 ECPS_PIL=<pi-ip>:14600 \
  SITL_EXTRA=--serial2=udpclient:<pi-ip>:14561 NAV=flow EXTRA_PARM=<parms> \
  bash run_matrix_mine.sh <matrix> <log>      # 每行 / line: <tag> <world> s7_w2map@intact <k> --mode patrol --seconds 120 ...
```

ecps-wifi-prefer.service 让手机热点优先（见 system/）。

Pi 只在 ROG 置位 go（巡逻阶段）时接管，go 归零后自行退出 / the Pi takes control only while ROG sets go and exits when it drops.

## 重新部署 / redeploy (from the Mac)

```sh
deploy/orangepi/scripts/deploy_to_pi.sh <rog_tree_with_src_and_ecps295> <twin_tree_with_src_and_ecps295> root@<pi-ip>
```

## 地面控制台 / ground console (2026-10-17)

`companion/console_link.py`：把大脑、相机、局部 3D 地图、飞行状态推给 Mac 控制台（`deploy/console`，`ECPS Console.app`），
接收指引（悬停 / 巡逻 / 前往目标 / 手动 / 降落）和急停。`config/companion.yaml` 的 `console.port: 14700` 打开它，
`--console 0` 关闭；没有控制台连接时控制路径不变。协议、指引层和急停语义见模块文件头和
[`deploy/console/docs/ECPS295_地面控制台设计与测试报告_20261017.md`](../console/docs/ECPS295_地面控制台设计与测试报告_20261017.md)。
`companion/sitl_world.py` 只用于 SITL 测试（`--tof sitl:<layout.json>`：两块 ToF 由 SIM_STATE 真值 + 场地布局模拟）。
`camera.py` 现在保留最后一帧彩色图（`last_bgr`，控制台的彩色画面用）。

The console link is off unless configured; see the module docstring for the protocol (ECL1 over UDP 14700), the
operator layer (applied before the safety governor) and the emergency-stop semantics. **Deployed to `/opt/ecps295` on
2026-10-17 03:16** (backup of the replaced files: `/root/ecps295_backups/20261017_pre_console/` on the Pi); tested
there over the LAN against SITL with the production ports (`deploy/console/tools/sitl_rig.py --deployed`), used on
the real drone (flight_tests/). `ecps-companion.service` starts at boot since 11-25, default shadow; B3 used a guided drop-in: in shadow mode the console shows everything
and its emergency stop works, but guidance needs `ECPS_MODE=guided`.

## 目标识别与追踪 / ArUco target tracking (2026-10-18)

`ecps295/ecps_target.py`：OpenCV ArUco/AprilTag 检测（`MarkerDetector`，solvePnP 得到距离 / 方位 / 朝向）、
检测线程（`MarkerThread`，在 A55 小核上跑，640×480 每帧约 26 ms）和追踪状态机（`TargetTrack`：
SEARCH → APPROACH → ARRIVED，丢失时 LOST → 回到 SEARCH，超时 FAILED 悬停）。`EcpsPilot` 在航点层之前调用它：
标记位置由历史位姿换算到 LOCAL_POSITION_NED，目标点 = 标记前方 `standoff_m`（默认 1 m），围栏内裁剪，
由航点层飞过去，到达后悬停并对准标记。`pilot.track_start()` / `track_stop()` 启停（控制台 TRACK 模式或测试参数
`--track`）；事件 `target: <state> (...)` 推给飞手。配置在 `config/companion.yaml` 的 `marker:`
（默认 4x4_50、ID 7、边长 15 cm；视场角 70° 和下倾 12° 是假设值，真机前要标定）。

**TRACK 操作规程（安全审核 P2-7）**：追踪只按水平几何跟随标记，标记移动时目标点跟着移动，没有速度判据。因此：
标记必须固定放置，不能手持或挂在人身上；`standoff_m` 不小于 1.2 m；现场要有观察员；飞手全程手握遥控器，
模式开关随时收回控制权。

The detector thread runs whenever `marker.enabled` is true; nothing flies on it until tracking is started.
`companion/sitl_marker.py` (`--camera sitl_marker:<n>,<e>,<up>,<yaw>[,<id>]`) renders the marker from SIM_STATE truth
for SITL. Tests: `ecps295/scripts/target_detect_test.py` (range ≤ 2 % within 3.5 m, bearing < 0.1°) and
`target_track_test.py` (6 offline closed-loop cases), run from the repo root; `scripts/sitl_track_test.py` on the Pi
(own SITL instance -I2, ports 5780 / 14562 / 14552). **Deployed to `/opt/ecps295` on 2026-10-18** (backups `*.pre_trk`);
SITL closed loop there: arrived 15 s after hand-over, 1.07 m from the marker (target 1.0 m), facing error 0°,
`docs/results/track/sitl_track_opt_20261018.json`. Not yet flown on the real drone or tested in Gazebo.

## 阻拦网识别 / cage-net detection (2026-12-04)

`ecps295/ecps_net.py`：前视相机识别网笼的阻拦网。ToF 看不到网绳（2026-12-03 以 0.25 m/s 撞网，接近全程前 ToF 没有
任何有效区），而相机从约 0.8 m 起能分辨网格。检测器（`NetDetector`，只用 numpy）找「细而暗、横竖等间距」的网格：
沿线积分得到网绳，按每个像素左右、上下最近的网绳量出网格单元，只有近似正方形、并且旁边有同样大小单元的才算；
单元大小换算成距离（`scale_m`，按 12-03 那次接近标定）。`NetThread` 在 A55 小核上以 10 Hz 运行，0.5 s 内 2 帧命中才上报，
最后一次命中 1.0 s 后撤销。`EcpsPilot` 的 `NetGuard` 层排在围栏掉头之后：上报期间禁止前进，并转回起飞点方向
（大脑在扫视时不抢偏航；控制台手动模式只禁止前进）。配置在 `config/companion.yaml` 的 `net_guard:`；
`act: false` 时只记录（`ticks.csv` 的 `net*` 列、控制台事件「前方阻拦网」），不改指令。

Measured on the 2026-12-03 console recordings (192 x 144, 12.4 min in the air): the approach that ended in the net is
reported 0.51 m (2.4 s) before the contact, all 5 moments near a net are reported, no report elsewhere, also with the
frames made darker, noisier or more compressed; 4 ms per frame on the Mac, not timed on the Pi. Tests: `ecps295/net_guard_test.py` (drawn images, frames of that day, the pilot layer, the
whole tick; run from the repo root with `PYTHONPATH=src:ecps295`). In Gazebo with ArduPilot SITL (113 flights, net
1.55 m from the take-off point, the brain's looming reactions off as on the real drone that day): hit the net in 15 of
16 flights without the layer, in 0 of 24 with it; the drone travels 0.10 to 0.17 m after the report. Study and figures:
`ecps295/experiments/net_detect_20261204/report.md`. **Not deployed, not flown.** Known blind spots: a net in front of
a dark background, a diamond mesh, a blurred image (0.8 px or more); the top net and nets beside or behind the drone
are not covered.

## 行人检测与跟随 / Person detection and following (2026-12-06)

**未上机、未飞行。Not on the Pi, not flown.** `ecps295/ecps_person.py`：相机用小型检测网络（NanoDet-Plus-m，
`cv2.dnn` 运行，子进程跑在 A55 小核上）找人，`PersonFollow` 放在驾驶栈的目标层位置：搜索 → 锁定 → 面向并保持
`standoff_m`（2.0 m，最小 1.5 m）；前方有人近于 1.8 m 不前进，近于 1.2 m 后退；检测慢于 2.5 Hz 时只转向不靠近。
配置在 `config/companion.yaml` 的 `person:`（默认关）。`follow: false` 时只在控制台画出人框，TRACK 仍跟踪标记。

The model file is not in the repository (Apache-2.0, 4.8 MB). Put it where `person.model` points:

```
mkdir -p /opt/ecps295/models
# on a computer with internet access, then copy it to the Pi:
curl -L -o nanodet-plus-m_320.onnx https://github.com/RangiLyu/nanodet/releases/download/v1.0.0-alpha-1/nanodet-plus-m_320.onnx
sha256sum nanodet-plus-m_320.onnx   # 4f12723cce3d48e47ca92cb925ba74d97a965c069208edca660bbb9f7ce2c610
```

Without the file the companion prints `person.enabled but the detector did not start` and TRACK stays on the marker.
First steps on the Pi, in this order: (1) `person.enabled: true`, `follow: false`, bench mode: read `person.frame_ms`
in the run summary. Following needs 3 frames per second or more (`slow_s`); (2) `frame_log.enabled: true` for one
flight, to get 640x480 colour frames (they show people: do not put them in the repository); (3) only then `follow: true`.
Tests: `ecps295/scripts/person_follow_test.py` (no model file), `person_detect_test.py` (model file). Study:
`ecps295/experiments/person_follow_20261206/report.md`.
