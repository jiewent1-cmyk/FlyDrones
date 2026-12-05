> 中文原文 · [English version](README.en.md)

# ECPS 控制台（Mac 地面站）/ ECPS Console

2026-10-17。MiniFly v4 无人机的 Mac 地面控制台：实时看大脑（FlyDrones Live 风格的脑区面板、脉冲栅格、下行神经元与指令）、
机载 3D 建图（局部占据栅格 + 两块 8×8 ToF 实时射线 + 安全盾约束）、机载相机（大脑视角 / 彩色）、飞行参数（姿态、高度、
速度、电池、EKF、光流、振动、链路健康），指引飞行（悬停 / 大脑巡逻 / 地图点选目标 / 返回起点 / 跟踪 ArUco 标记 /
键盘手动 / 降落），以及两级急停（**紧急降落**：大红按钮或 Esc；**停桨**：按住 1.5 s）。

设计与测试报告：[`docs/ECPS295_地面控制台设计与测试报告_20261017.md`](docs/ECPS295_地面控制台设计与测试报告_20261017.md)（
`docs/`，原始结果在 `docs/results/`）。

## 组成

| 位置 | 内容 |
|---|---|
| `mac/Sources/*.swift` | 原生外壳：窗口与菜单、Esc 急停（原生按键监听，页面卡死也有效）、MAVLink 编解码与飞控链路、机载遥测链路（ECL1）、急停逻辑、飞行记录、本机网页服务 |
| `mac/web/` | 界面（three.js r170 来自 FlyDrones `docs/vendor`，MIT；Leaflet 1.9.4 见 `mac/web/vendor/leaflet/`，BSD-2）：`brain.js` 大脑面板、`eyes.js` 相机、`map3d.js` 3D 建图、`flight.js` + `charts.js` 飞行参数、`gps.js` GPS 地图页、`sysmon.js` 机载系统页、`app.js` 指引与急停交互、`i18n.js` 界面语言 |
| `mac/Info.plist`、`mac/AppIcon.icns` | 应用包信息、图标 |
| `build.sh` | 只用 Command Line Tools（无需 Xcode）构建 `ECPS Console.app`；`--install` 装到 `/Applications` |
| `tools/ecl_client.py` | ECL1 参考客户端（命令行看遥测、发指令、急停；`--lvl` 指定带宽档位，输出相机实收帧率、帧间隔和流量），也用于测试 |
| `tools/sitl_rig.py`、`rig_start.sh`、`rig_stop.sh` | Pi 上的 SITL 测试台（无 GPS 光流导航 SITL + 第二个 mavlink-router + 机载程序 + 由 SITL 真值模拟的 ToF；`--marker` 时相机画面由 SITL 真值渲染并带一个 ArUco 标记） |
| `tools/console_e2e.py` | 端到端测试（扮演飞手 + 控制台：自动 13 项；经由应用 `app_full`；跟踪 `track` 9 项、`app_track`） |
| `tools/estop_confirm_test.py` | 机载端急停确认的离线回放测试（假飞控按时间线给出模式和 COMMAND_ACK，不需要 Pi） |
| `tools/estop_second_console_test.py` | 第二台控制台的急停测试（真 UDP 和 `ecl_client`，不需要 Pi）：别的地址带正确密钥发来的急停立刻生效，链路仍归原控制台，其他消息照旧丢弃 |
| `tools/track_mode_test.py` | 跟踪模式的离线测试（假飞控程序记录每次调用和所在线程：启停顺序、与选点前往的交接、急停、断链，不需要 Pi） |
| `tools/cam_rate_test.py` | 相机帧率的离线测试（模拟带抖动、晚醒和漏拍的 20 Hz 控制周期，检查各档位、各帧率设定下实际发出的帧率，不需要 Pi） |
| `tools/gen_mavmeta.py` | 由 pymavlink 生成 `MavMeta.swift`（报文布局与 CRC_EXTRA） |
| `tools/gps_replay.py` | 假飞控：把实测 GPS 记录（CSV）当作 MAVLink 飞控回放，用来在没有无人机时检查 GPS 地图页 |
| 机载端（在 `deploy/orangepi/`） | `companion/console_link.py`（链路 + 指引层，含 TRACK）、`companion/sitl_world.py`（仅 SITL 测试）、`ecps_companion.py --console`、`camera.py`（保留彩色帧）、`config/companion.yaml` 的 `console:` 段 |

## 链路 / Message flow

控制台到机载程序走 ECL1（UDP 14700），到飞控走 mavlink-router（UDP 14550）。The console reaches the companion over ECL1
and the flight controller through the Pi's mavlink-router.

```mermaid
flowchart LR
  CON["ECPS Console.app<br/>on the Mac"]
  ECL["ECL1 over UDP 14700<br/>companion/console_link.py on the Pi"]
  MR["mavlink-router on the Pi"]
  CP["companion process<br/>ecps_companion.py"]
  FC["Matek F405-WMO<br/>ArduCopter 4.7.0"]
  CON -->|"HELLO heartbeat 5 Hz · CMD · ESTOP · PING"| ECL
  ECL -->|"TICK 20 Hz · BRAIN · CAM · MAP 2 Hz · TOF · STATUS 2 Hz"| CON
  CON -->|"MAVLink2 over UDP 14550"| MR
  MR <-->|"MAVLink2 over UART /dev/ttyS2 115200"| FC
  MR <-->|"UDP 14560 localhost"| CP
  CP -.->|"through the router: velocity setpoints<br/>and route-B height, only while in control"| FC
```

*控制台 ↔ 机载程序 ↔ 飞控 的报文流。The message flow between console, companion and flight controller. Sources:
`mac/Sources/ECLLink.swift`, `mac/Sources/FCLink.swift`, `companion/console_link.py`,
`../orangepi/config/mavlink-router.conf`.*

## 构建与安装

```sh
cd deploy/console
./build.sh --install        # -> /Applications/ECPS Console.app（ad-hoc 签名，约 1.8 MB）
```

构建产物放在 `~/Library/Caches/ECPSConsole/`：项目目录在 iCloud 同步的「文稿」里，同步服务给文件加的属性会让 codesign
失败，而且刚编辑过的文件偶尔会被读成旧的或不完整的内容，所以 `build.sh` 先把源码拷到缓存目录再编译，失败自动重试（最多 3 次）。

第一次连接时 macOS 会询问「允许查找本地网络上的设备」，必须允许（访问 Pi 的局域网地址需要这个权限）。

## 界面语言（中文 / English）

顶栏的「中 / EN」或菜单「显示 → 语言」（英文界面下是 View → Language）切换，选择保存在应用设置（`lang`）里；没选过时跟随
macOS 的首选语言。网页界面、菜单、对话框、窗口标题、急停提示和之后记录的事件都跟着切换；已经在事件栏里的条目保持原来的语言。
机载程序发来的文字本身是英文，中文界面下照旧翻译成中文。系统自动加的菜单项（如「进入全屏幕」）和第一次连接时的本地网络
权限提示由 macOS 的系统语言决定。

实现：原生侧 `Lang` / `L("中文", "English")`（`Util.swift`），网页 `js/i18n.js`：`index.html` 里的固定文字用 `data-en`
（提示文字用 `data-en-title`）写英文，脚本里的文字用 `L(...)`。网页从地址里的 `?lang=` 开始，之后跟随状态里的 `settings.lang`；
切换命令是 `{"c": "lang", "lang": "en"}`。

## 机载系统页（2026-12-01）

页签「机载系统」（或菜单「显示 → 机载系统」，或点顶栏的「机载电脑」芯片）：Orange Pi 的温度与负载。数据来自机载程序的
STATUS `sys`（`orangepi/companion/sysmon.py`，2 Hz，约 0.4 kB/条；内核温控点每 10 s 带一次），记录文件里的 STATUS 也就带着它。

- 检查项（图标 + 文字）：温度、降频、CPU 总占用、大核（大脑所在的 cpu6–7）占用、负载 / 核数、内存；STATUS 超过 3 s 没来显示「数据过期」。
- **温度按 Pi 自己的温控点判断**，不是固定阈值：离临界点（内核关机）5 °C 内 = 严重，达到最高的降频点 = 较重，再往下 10 °C = 注意。
  A733 上 CPU 区 55 / 90 °C 降频、110 °C 关机；**外壳 `skin_zone` 50 °C 就是临界点**，所以页面单独给出「离临界温度最近」的余量。
- 降频：`scaling_max_freq` 低于硬件最高频率即为内核在限频（显示被限到多少 MHz）。
- 每个核的占用（按 cpufreq 簇分大核 / 小核，标出机载程序绑定的核）、各温区的条（刻线 = 降频点，右端 = 临界点）、
  机载程序自己的 CPU（单核 %）、内存、线程数。
- 右侧 10 分钟曲线：温度（大核 / 小核 / 外壳，附 90 °C 降频线和外壳关机线）、CPU 占用（总 / 大核 / 小核）、负载、机载程序 CPU。
  切到别的页时历史照样累积。
- 顶栏芯片「机载电脑 温度 · CPU · 负载」随时可见；主界面健康行的「机载温度」也改用同样的按温控点判断，降频时多一项「机载降频」。

Pi 上没有 `sysmon.py`（老版本）时 `console_link.py` 退回原来的温度 + `load1`，页面只显示有的部分。

## GPS 地图页（2026-11-25）

顶栏下的页签：「主界面 / GPS 地图」（菜单「显示 → GPS 地图」也切到这一页）。

**两个位置，分开标**（重要）：飞控没有把 GPS 融进 EKF（`EK3_SRC1_POSXY 0`），伴机把 EKF 原点设成固定点（33.6430, -117.8420），
所以「GPS 定位」和「飞控自己的位置」是两回事，页面分开画、分开写数值：

| 标记 | 来源 | 含义 |
|---|---|---|
| 绿色圆点 + 精度圈 | `GPS_RAW_INT` | u-blox M10 的原始定位；fix < 3 时是灰色，没有 GPS 数据时隐藏。精度圈半径 = `h_acc` |
| 粉色箭头 | `GPS_GLOBAL_ORIGIN` + `LOCAL_POSITION_NED` | 飞控自己的位置（光流推算：伴机设的 EKF 原点 + 光流位移），箭头方向 = `ATTITUDE` 的 yaw |
| 黄色 H | `HOME_POSITION` | 起点 / 起飞点 |
| 蓝色编号点 + 连线 | MAVLink 任务协议（只读） | 飞控当前任务，`MISSION_CURRENT` 指的那一项高亮 |

侧栏数值：定位类型、卫星数、HDOP、`h_acc`、GPS 数据年龄、GPS→起点与飞控位置→起点的距离和方位、GPS 与飞控位置之差、
高度（下视测距 / EKF 相对高度 / GPS 高度）、模式、解锁。按钮：跟随飞机、回到起点、清除轨迹、重读任务。
另外两条轨迹（GPS 与飞控位置，最近 10 分钟）可以画、可以清。

底图三选一：OpenStreetMap 街道图 / Esri 卫星图 / 无底图（公制网格）。**野外没有网络时**：瓦片加载不出来，页面自动切到
「无底图」，画带米数标注的公制网格和比例尺，标记照常显示（也可以手动选）。Leaflet 1.9.4 已经放进
`mac/web/vendor/leaflet/`（含许可文件），运行时不需要外网的库。

只读：这一页只向飞控**要**数据（`MISSION_REQUEST_LIST` → `MISSION_REQUEST_INT` 逐条 → `MISSION_ACK` 收尾），
**不上传任务、不改模式、不动飞控的任何设置**。任务在连上飞控后自动读一次，也可以随时点「重读任务」。
读任务期间飞控处于「任务下载」状态，这时别让别的上位机同时上传任务。

流速：控制台向飞控要 `GPS_RAW_INT` 5 Hz、`GLOBAL_POSITION_INT` 5 Hz（跟原有的光流 / 振动 / HUD / 电池一起，每 10 s 重发一次）；
`HOME_POSITION` 和 `GPS_GLOBAL_ORIGIN` 飞控不自己发，用 `MAV_CMD_REQUEST_MESSAGE` 每 5 s 要一次。

没有无人机时怎么检查这一页（`tools/gps_replay.py`，需要 pymavlink）：

```sh
# 1) 假飞控：把实测记录回放成 MAVLink（默认 CSV 是 2026-11-25 的室外实测记录）
python3 tools/gps_replay.py --host 127.0.0.1 --port 14552 --push-port 14550 --sim-motion
# 2) 控制台指向它：设置里填地址 127.0.0.1、MAVLink 端口 14550，或者用命令行参数（不写用户的设置）
"ECPS Console.app/Contents/MacOS/ECPSConsole" -host 127.0.0.1 -mavPort 14550
```

`--push-port` 让假飞控把帧推到控制台的 MAVLink 监听端口（和 Pi 上 mavlink-router 推给 Mac 的方式一样）；`--sim-motion`
给 GPS 加一点缓慢漂移，地图上能看到轨迹；还可以 `--csv`（换记录）、`--speed`、`--armed`、`--mode`、`--origin`、
`--current`、`--duration`。控制台日志里能看到解码结果：`GPS: fix 3, 18 sats, hdop 1.29, h_acc 0.74 m, ...`、
`mission: the FC has 5 items`、`mission: 5/5 items received`。截图见 `docs/img/gps_page.png`（中文）和
`docs/img/gps_page_en.png`（英文）。

## 机载端部署（2026-10-17 03:16 已部署到 Pi 的 /opt/ecps295）

2026-10-18 02:26 部署了急停确认的修复（`console_link.py` 71b39a80 → 80c2aaa3，旧文件在 Pi 的
`/root/ecps295_backups/20261018_pre_estopfix/`），部署后的复测见报告第 6.6 节。2026-10-19 18:18 部署了带跟踪模式（TRACK）的版本
（`console_link.py` 80c2aaa3 → 0af521e4，旧文件在 Pi 的 `/root/ecps295_backups/20261019_pre_track/`），部署后的复测见报告第 9.5 节；
跟踪本身（`ecps_target.py`、`ecps_pilot.py`、`ecps_companion.py` 的标记检测）已由另一会话在 10-18 约 02:24 部署。

已装入 `companion/console_link.py`、`companion/sitl_world.py`（只用于 SITL）、`companion/ecps_companion.py`、`companion/camera.py`、
`config/companion.yaml`（`console: port 14700`）。md5 和回滚方法见报告第 6.1 节，被替换的文件备份在 Pi 的
`/root/ecps295_backups/20261017_pre_console/`。以后更新可以用 `deploy/orangepi/scripts/deploy_to_pi.sh`，或者手动拷贝这几个文件。

`console.port: 14700` 打开后，没有控制台连接时，机载程序的控制路径完全不变，只多一个空闲的接收线程。

`ecps-companion.service` 自 11-25 起开机自启，默认 `ECPS_MODE=shadow`；B3 飞行时用 drop-in 设为 `guided`。影子模式下控制台能看全部数据，也能急停，但机载程序从不接管，
所以指引按钮不可用。地面测试通过后，用 `systemctl edit ecps-companion` 设 `Environment=ECPS_MODE=guided`，指引才生效。

## 使用流程（真机）

1. 现场 Mac 和 Pi 都连手机热点（Pi 上 `ecps-wifi-prefer` 服务让热点优先）；远程管理走 NetBird。按 Mac 当时的地址设置 `ECPS_GCS_IP`。安全复制 `/opt/ecps295/config/console.key` 到 Mac，在设置里粘贴其 `base64 -i console.key` 输出（仅首次需要，保存在钥匙串）。之后连接 Pi 的 LAN IP，端口 14700 / 14550；控制流不走 NetBird。
2. 起飞前：顶栏「机载遥测」「飞控」「机载心跳」为绿；「交接后」选「悬停」（默认）。
3. 飞手用遥控器起飞，拨到 GUIDED：机载程序接管，进入所选模式（悬停）。
4. 指引：`P` 大脑巡逻 · `G` 在地图上点选目标（大脑带着避障/扫视飞过去，经航点层）· `B` 返回起点 · `T` 跟踪 ArUco 标记
   （原地转动搜索，找到后飞到它前方约 1 m，悬停并面向它；再按一次重新搜索）· `M` 键盘手动
   （W/S 前后，A/D 偏航，Q/E 平移，R/F 升降，松开即悬停）· `H` 悬停 · `L` 降落。所有指令仍经过安全调速、看门狗、围栏掉头和安全盾。
   「交接后」也可以选「跟踪」：飞手拨到 GUIDED 后直接开始搜索。跟踪按钮只在机载程序有标记检测（hw 配置 `marker.enabled`）时出现。
5. 急停：**Esc** 或大红按钮 = 紧急降落（飞控直连 + 机载程序两条路，重发直到飞控确认）；**停桨**按住 1.5 s = 强制上锁。
   急停后机载程序锁定、不再接管，直到飞控状态新鲜且操作员解除急停。若停止重发，界面会持续标明飞控尚未确认。

**遥控器是第一道急停**。控制台急停走 Wi-Fi：手机热点下实测（热点下的延迟另见 `../../flight_tests/`）按下到飞控确认 0.04–0.8 s。控制台按往返延迟自动调节
遥测带宽（顶栏「带宽自动·高/中/低/极低」）。之前 Pi Zero 3W 的 Wi-Fi（AIC8800）在应用升到最高档后会卡顿数秒，10-18 查明是驱动的
802.11ax 模式和家里的路由器配合不好，已在 Pi 上改回 11ac（`/etc/modprobe.d/aic8800-ecps.conf`：`he_on=0 ps_on=0`，重刷系统后要重新放），
详见报告第 5.4 节。修复后的控制台测试里，应用升到最高档后没有再自动降档（报告第 9.5 节）。
最高档的相机帧率 2026-10-20 起最多 20 fps（设置 → 相机帧率；默认仍是 5 fps），实测 20 fps 时总流量大脑视角约 113 kB/s、
480 px 彩色约 307 kB/s（报告第 10 节）；机载端要用 c634ab97 及以后的 `console_link.py`，旧版最高 10 fps。

两级急停的状态机。一级是紧急降落（LAND），二级是停桨（强制上锁）。The two-level emergency stop.

```mermaid
stateDiagram-v2
  state "Idle" as Idle
  state "Level 1, LAND sent every 200 ms" as Land
  state "Level 1 confirmed" as LandOK
  state "Level 2, force disarm every 150 ms" as Kill
  state "Level 2 confirmed" as KillOK
  state "Resending stopped, FC did not confirm" as Held
  Idle --> Land : Esc or the red button
  Idle --> Kill : hold 1.5 s
  Land --> LandOK : FC reports LAND or disarmed, or COMMAND_ACK
  Land --> Held : sending stopped, FC did not confirm
  Kill --> KillOK : FC reports disarmed, or COMMAND_ACK
  Kill --> Held : sending stopped, FC did not confirm
  LandOK --> Idle : estop_reset, FC fresh and disarmed
  KillOK --> Idle : estop_reset, FC fresh and disarmed
  Held --> Idle : estop_reset, FC fresh and disarmed
```

*急停状态机：确认之前一直重发，确认之后不再重发（飞手重新切模式仍然优先），解除需要飞控状态新鲜且已上锁。The
emergency-stop state machine: the command is repeated until the FC confirms, then the console stops sending and only
the operator resets the stop. Sources: `mac/Sources/Safety.swift`, `companion/console_link.py`.*

## 测试

```sh
# Pi 上起 SITL 测试台（独立目录，用 /opt/ecps295 的 venv 和 SITL，只读）
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_start.sh 1500'
python tools/console_e2e.py --pi <pi-ip> --out e2e.json        # 13 项自动检查
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_stop.sh'       # 停止（不要用 pkill -f）

# 测试已部署的运行时（/opt/ecps295 的程序和配置，按系统服务方式启动，正式端口 14550 / 14560 / 14700）：
# 测试台运行期间会停掉 mavlink-router.service，rig_stop.sh 会把它重新启动。不要同时开着控制台应用跑自动测试（P7 需要所有控制台都断开）
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_start.sh 2700 --deployed'
python tools/console_e2e.py --pi <pi-ip> --ecl 14700 --out lan_auto.json
# 经由 Mac 应用（脚本按应用的界面按钮发同样的消息）：先启动应用，日志重定向到文件，打开截图钩子
mkdir -p snaps && ECPS_SNAPSHOT=$PWD/snaps/ui.png "/Applications/ECPS Console.app/Contents/MacOS/ECPSConsole" > app.out 2>&1 &
python tools/console_e2e.py --pi <pi-ip> --ecl 14700 --scenario app_full --app-log app.out --app-pid $! \
    --snap-dir snaps --out lan_app.json
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_stop.sh'
```

`app_full` 的手动一项（A5）注入的摇杆会和应用网页按真实键盘状态发出的摇杆消息（没按键就是 0）交替到达，测出的速度偏低，
详见报告第 6.4 节。

改了 `console_link.py` 后，先跑两个离线测试（本机即可，没装 flydrones 时自动替身）：

```sh
python tools/estop_confirm_test.py      # 7 种时序：飞控进 LAND 后飞手马上切模式、心跳滞后但 ACK 已到、ACK 被拒、停桨……
python tools/track_mode_test.py         # 14 项：跟踪的启停只在控制线程、与选点前往交接、交接时重新搜索、急停、断链、拒绝……
```

跟踪模式的 SITL 测试（测试台的相机画面带一个 ArUco 标记，位置要和测试脚本的 `--marker` 一致；脚本里写成 `--marker=`，
因为值以负号开头）：

```sh
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_start.sh 2400 --marker -1.6,0.8,0.7,-27,7'
python tools/console_e2e.py --pi <pi-ip> --scenario track --marker=-1.6,0.8,0.7,-27,7 --out track.json
ssh root@<pi-ip> 'sh /root/ecps_console_test/rig_stop.sh'
```

测已部署的运行时：测试台加 `--deployed`（正式端口，运行期间停掉 mavlink-router），测试脚本加 `--ecl 14700`。每跑一轮跟踪都要重启测试台，否则飞机从上次降落的地方起飞，离标记太近，T3 不算数。

调试：`ECPS_WEB_ROOT=<mac/web 目录>` 让应用直接读网页源文件（改完 ⌘R 重载）；`ECPS_SNAPSHOT=<png>` 后
`kill -USR1 <pid>` 保存界面截图；菜单「显示 → 在浏览器中打开界面」。飞行记录在 `~/Library/Logs/ECPS Console/<时间>/`
（`fc.tlog` 可用 Mission Planner / pymavlink 打开，`ecps.jsonl` 为机载遥测，`events.jsonl` 为控制台事件）。

### 飞行记录里的相机视频、大脑视图和 ToF 网格（2026-12-01）

设置里「同时记录相机视频、大脑视图和 ToF 网格」打开时（默认打开，下一次记录起生效），记录目录里多三个文件：

| 文件 | 内容 |
|-|-|
| `cam.mp4` | 相机画面的视频（H.264），直接双击播放。每帧按到达 Mac 的时刻显示，所以视频是实时的，链路卡顿时画面停住。小画面（192×144 的大脑视图）整数倍放大到至少 480 宽。应用没正常退出时，文件仍能播放到最后一个 2 秒分段 |
| `cam.json` | 视频的起始时刻 `t0_unix`：视频里某一刻的 Unix 时间 = `t0_unix` + 视频时间。另有帧数、被跳过的帧数 |
| `ecl.bin` | 机载程序发来的原始消息：相机 JPEG 帧（CAM）、大脑视图（BRAIN：每个神经元的脉冲数 + 双眼特征网格）、ToF 网格（TOF）。每条带到达时刻（微秒），格式见 `mac/Sources/Recorder.swift` 开头 |

注意：

- 机载程序一次只发一种相机画面，就是界面上选的那一种（大脑视图或彩色），录下的也是它。要录大脑看到的画面，相机选「大脑视图」。
- 录到的是链路送达的数据：Wi-Fi 丢掉的帧这里也没有（CAM 的帧号会跳），带宽档位降低时帧率跟着降。
- 体积：`ecl.bin` 大脑视图 20 fps 约 7 MB/分钟（相机帧 4.6 + 大脑视图消息约 2），彩色 480 px 20 fps 约 20 MB/分钟（按 10-20 测的每帧大小估算）；`cam.mp4` 按目标码率至多约 6 MB/分钟（576×432）或 4 MB/分钟（480×360）。磁盘剩余不足 200 MB 时这三个文件停止写入，`fc.tlog` 和遥测继续。
- 3D 地图不记录。

读取和导出（`tools/rec_read.py`；只看概要不需要 numpy）：

```sh
python tools/rec_read.py ~/Library/Logs/ECPS\ Console/<时间>                 # 概要：各类消息的条数、频率、最大间隔、丢帧数
python tools/rec_read.py <记录目录> --frames frames/                         # JPEG 帧 + frames.csv（可直接给机载端 camera.source: replay:<目录>）
python tools/rec_read.py <记录目录> --tof tof.npz --brain brain.npz          # ToF 网格、大脑视图导出为 numpy 数组
python tools/rec_read.py <记录目录> --mp4 cam_rebuilt.mp4                    # cam.mp4 损坏时从 ecl.bin 重建视频（需要 opencv）
```

自测（不需要无人机；用合成消息驱动应用的记录代码，检查三个文件、视频的帧时刻、应用被强杀后文件仍可读）：

```sh
python tools/rec_selftest.py
```

飞控链路（路由器主动推到 Mac 的那条路径）的自测：扮演路由器，检查端口关闭 4 秒、静默 6 秒之后链路自己恢复（2026-12-01 实机出现过「飞控数据一直到达 14550 端口，界面却显示飞控心跳缺失」，此后 3 秒没有数据的连接会被丢弃重建）：

```sh
python tools/fclink_selftest.py
```
