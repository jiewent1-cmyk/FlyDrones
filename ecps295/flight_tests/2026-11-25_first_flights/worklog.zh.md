> 中文原文 · [English version](worklog.en.md)

# ECPS295 工作日志 2026-11-25（现场传感器验收、首飞两次摔机、问题排查与修复）

> 写于 2026-11-25 晚。今天的测试结果明细在 [起飞前测试清单](preflight_checklist.zh.md) §2，原始数据在 `../2026-11-25_first_flights/data/`。
> 本日志记录：遇到的问题及证据、已经做的处理、飞机上留下的状态、待完成的工作。

---

## 1. 今天的经过

| 时间（PT） | 事情 |
|-|-|
| 14:36 | 到场。2S 电池 8.19 V；GPS 冷启动约 6 分钟才定位 |
| 14:39 | **E1 日光举高**：直射阳光下测距跟随到 1.89 m，与气压高度差 0.04–0.08 m，通过 |
| 14:45–14:50 | **D5 光流方向**：第一次飞机贴地，作废；第二次离地 0.5 m，前后左右符号正确，通过 |
| 14:51–15:01 | **E3 GPS 静止 10 分钟**：17–19 颗星，HDOP 1.1–1.4，漂移 rms 1.87 m、最大 3.11 m |
| 15:03–15:08 | **E4 罗盘机载校准**：成功，拟合 29.8，安装方向自动 6 → 2；北 / 东 / 南方向核对通过 |
| 15:14 | **E5 电机对罗盘干扰**（卸桨）：航向变化 < 1°，通过 |
| 15:31 | 换电池后**解锁失败**：Pi 随电池重启，机载程序不开机自启，飞控没有高度。改为开机自启 |
| 15:40 | **A1 遥控解锁 10 次**（SC，`RC7_OPTION 153`）：10/10 通过 |
| 15:45–15:58 | **光流比例**：两次手持测量作废；第三次改用原始光流积分：前向偏小 18 %、右向准确 → 写 `FLOW_FYSCALER 220` |
| 16:00 | 补测举高到约 2.2–2.4 m，测距连续跟随 |
| 16:29–16:31 | 起飞前**两次因"圆形围栏越界"解锁失败**，重设家点一次 |
| **16:30:32** | **第一次飞行，摔机**（STABILIZE，见 §2.1） |
| 16:34 | 围栏改为只限高度，随后应用户要求**关闭围栏** |
| 16:47–16:51 | 第二块电池；**第二次飞行，摔机**（LOITER 振荡后空中上锁，见 §2.2） |
| 16:55 起 | 停飞。晚上排查近地速度估计、写固件修复、机载程序修复，派出三项开发任务 |

## 2. 遇到的问题

### 2.1 第一次摔机：高度围栏强制降落，降落末段翻机

数据：`实测_20261125/flight_20261125_163000.csv`（Pi 只读监视，10 Hz）。

- STABILIZE 起飞，爬到 1.27 m（飞控高度 1.22 m）时，**飞控从 STABILIZE 强制切到 LAND**。原因：`FENCE_ALT_MAX 1.3`、`FENCE_ACTION 2`（降落）。LAND 下油门杆无效，即飞手感到的"动力变弱、推油门没反应"。
- LAND 以约 0.6 m/s 下降，姿态正常；离地 0.34 m 时 0.2 s 内横滚 −5° → +59°、俯仰 −38°，油门 16 %，翻倒。
- 慌乱中 SB 被拨到下位，进了 GUIDED。
- **翻机的直接原因没有定论**：可能碰到物体、电机或电调故障，或近地速度估计错误使 LAND 的位置控制猛打姿态（见 §2.3）。需要飞控 `.bin` 的电机输出（RCOU）才能分清，**日志还没取**。

教训：失控保护和围栏会从**任何**模式强制切走，STABILIZE 也一样；要抢回控制，把 SB 拨离当前档再拨回，**不要拨下位（GUIDED）**。

### 2.2 第二次摔机：LOITER 前后振荡，空中上锁坠落

数据：`实测_20261125/flight_20261125_164657.csv`。

- STABILIZE 飞行两段正常（飞手确认操控方向正常）。
- 切 LOITER（0.3–0.7 m，天已黄昏，光流质量 70–100）后**只有俯仰轴振荡**，−12° ↔ +12°，周期约 1.7 s，越摆越大；横滚稳定。
- 在 0.4–0.6 m 用 SC 上锁，飞机自由落体翻倒。**这是按我当时"低空直接 SC 上锁"的建议做的，那条建议不对**：0.5 m 以上上锁会坠机，应拨回 STABILIZE 手动降落后再上锁。
- 振荡的最可能原因：今天写入的 `FLOW_FYSCALER 220`（前后轴光流比例）偏大，只有这个轴振荡与之吻合。两轴差 18 % 本身就不正常，手持测量可能有误。**未验证**。

### 2.3 飞机在地上时，飞控速度估计跑偏

- 现象：飞机静止在地上（测距 0.02–0.04 m），飞控估计速度 2–4.6 m/s，位置一路漂到离家点 9 m、63 m；日志反复出现 `EKF3 IMU0 stopped aiding / started relative aiding`。
- 后果：圆形围栏误报"越界"无法解锁；LOITER 从地面起飞危险；MiniFly 的虚拟围栏和航点中心错位。
- 根因（读 ArduPilot 4.7.0 EKF3 源码）：EKF3 起飞前、低于 0.5 m 时本会把光流当 0 融合，但前提是收到光流数据。MTF-01 镜头离地 2–3 cm，低于对焦距离，输出几 rad/s 的噪声，超过 4.2 rad/s 被丢弃、超过 2.5 rad/s 不融合 → EKF 只靠加速度计积分，几秒漂到数 m/s，5 秒后放弃，再循环。
- 顺带解释：手持在 0.5 m 以下用飞控位置估计测光流比例本来就不可靠（EKF 故意把光流当 0）。

### 2.4 其他问题

| 问题 | 原因 | 处理 |
|-|-|-|
| 换电池后解锁失败 | 机载程序未设开机自启，Pi 重启后飞控没有高度 | `systemctl enable ecps-companion` |
| 图传 / 大脑状态中断 | Mac 切到手机热点，NetBird 隧道重建；Pi 防火墙只放行 NetBird 和一个固定 IP | 等隧道恢复；Mac 在热点时用 `ssh -o HostKeyAlias=<pi-netbird-ip> root@<pi-hotspot-ip>` |
| 一块地面磁场 1360–1545 mG（正常约 460） | 地下可能有金属 | 起飞点避开；罗盘在正常处校准 |
| 光流比例手持测量两次作废 | 飞控位置估计在手持低空时不可用（§2.3）；我写的积分脚本时间步长有 bug | 改为直接积分原始光流 × 测距高度（`flow_scale.py`），bug 已修 |
| 后台记录程序随 ssh 卡住 | `nohup … &` 经 ssh 仍占着会话 | 改用 `systemd-run --unit=… --collect` |
| 飞行监视没记摇杆和电机输出 | 脚本缺项 | 已补 RC1–4、SERVO5–8 和原始光流 |
| 我的一个监视程序没启动成功，未察觉 | 重启 systemd 单元时同名单元还在停止中 | 以后启动后检查文件是否在增长 |

## 3. 已做的处理

### 3.1 飞控参数（今天写入）

| 参数 | 改动 | 依据 / 状态 |
|-|-|-|
| `FENCE_MARGIN` | 2 → 0.3 | 仿真复现过 2 m 余量压飞机落地 |
| `RTL_ALT_M` | 15 → 1.0 | 防止 RTL 爬到 15 m。**老师要求 2 m**，航点任务前要定 |
| `FLOW_FYSCALER` | 0 → 220 | 手持测量；**怀疑导致 LOITER 振荡，建议改回 0** |
| `FENCE_TYPE` | 3 → 1 | 圆形围栏在地上误报 |
| `FENCE_ENABLE` | 1 → 0 | 用户决定关闭围栏（第一次摔机后） |
| 罗盘校准 | `COMPASS_OFS/DIA/SCALE`，`COMPASS_ORIENT` 6 → 2 | 机载校准自动写入 |

当日参数推算文件（未从飞控读取，按备份加今天的写入推算）：`09_台架测试/04_飞控参数备份/fc_params_20261125_推算_当日结束.parm`。

### 3.2 Pi

- `ecps-companion` 开机自启。
- `/root/bench/` 新增：`flight_watch.py`、`flow_scale.py`、`arm_count.py`、`magcal.py`、`mag_motor.py`、`tof_once.py`、`tof_cycle.py`、`view_start.sh`（本地副本在 `09_台架测试/`）。

### 3.3 固件：近地光流置零（**已编译，未刷，未在真机验证**）

- 向下测距低于 0.10 m 时，光流按"没有平移"上报（光流 = 机体转动率），EKF 在地上始终收到"静止"数据。
- ROG `~/sim/ap-fw470` 分支 `ecps295-flowgate`（`5a80510`）；固件 `01_硬件与飞控配置/固件/固件_定制_20261125_flowgate/`（sha256 `88ae3d95…`），闪存剩 85.9 KB。
- SITL 回归 3 + 3 次 LOITER 起飞悬停：与原版无差别（漂移 0.03–0.06 m）。SITL 复现不了原问题（仿真地面光流干净）。
- 限制：飞行中测距误读到 0.10 m 以下时，光流也会被置零。根治仍是加高起落架（镜头离地 8–10 cm）。

### 3.4 机载程序（worktree `~/code/FlyDrones-handover`，分支 `feat/handover-frame`，**未推送、未上 Pi**）

| 提交 | 内容 |
|-|-|
| `0675307` | ToF 驱动修复（11-24 的 `80da2c7`）：两块 ToF 同时启动的竞争 |
| `6309e67` | MiniFly 的 x / y 改为**相对解锁点**（`mavlink.home_frame`，默认开）；接管高度 `handover_alt_m` 0.3 → 0.6 m；离线测试 `home_frame_test.py` 13 项通过 |
| `e366e52` | 只读比较脚本 `pi_diff.sh`（本地与 Pi 的代码、配置逐项对比） |

现有离线测试在 ROG 上：home_frame、route_resume、gps_anchor、landmark、height_guard 通过；`rtl_test`、`target_track_test` 失败，**改动前同样失败**（测试没跟上 11-09 的 `wp_min_alt`）。

注意：`deploy_to_pi.sh` 会覆盖 Pi 上的 `companion.yaml` 并重写 mavlink-router 配置，丢掉 11-18 以来的现场设置。先用 `pi_diff.sh` 对比，再定同步方式。

### 3.5 今晚派出的开发任务（三项均已完成并审核）

| 任务 | 执行 | 内容 |
|-|-|-|
| SITL 接管测试 | ROG worker（Claude Opus 5.5）。**完成，T1–T10 三次全部通过**（报告 `09_台架测试/03_SITL仿真研究/sitl_hil_rog_20261125/`，脚本已并入 `feat/handover-frame` 的 `2d6f466`） | 接管高度 0.60–0.64 m；拨 LOITER 后 10–30 ms 交还；机载程序被杀 2.1 s 后 LAND；前进 / 偏航指令方向 0 处不一致；解锁点坐标系：飞机在 +4.6 m 处解锁，接管时 MiniFly 位置 (0.01, −0.01) m、无误转向（关掉该功能时接管前 48 s 就已判定越界）；ToF 失效 0.3 s 悬停、2.3 s 降落；缺 ToF 或相机拒绝接管 |
| 航点任务工具 | ROG worker（实际由 MiniMax M3 执行，非 Claude）。**完成，审核后修改并复跑通过**：`feat/course-mission` 的 `0a5695f`，结果 `09_台架测试/_archive/course_mission_sitl_20261125/` | `course_mission.py`：plan / params / upload / preflight / start / monitor。SITL：1.5 m、2.0 m 方形 2 m 高，RTL 或 LAND 结尾各 5/5 完成；机载程序失效 → 地面站失联保护 LAND；遥控失联 → LAND；`FLOW_FYSCALER 220` 比 0 跟踪误差大约 50 %（是稳定的滞后，不是振荡）。审核修改：电池阈值保持 6.6 / 6.4 V（初稿要写 6.1 / 5.8 V）；航点以 EKF 原点为锚点，飞机离原点超过 0.5 m 时 preflight 报错、start 拒绝；写明起飞顺序 |
| 控制台 GPS 地图页 | Mac worker（Claude Opus 5.5）。**完成并已安装**到 `/Applications`（`feat/console-gps` 的 `8b209d9`，审核时修了任务确认消息发错对象的 bug；旧版备份在 `~/Library/Caches/ECPSConsole/backup_20261125/`）。真飞控上未验证 | Leaflet 地图（OSM / 卫星，断网时显示米制网格）；GPS 位置与精度圈、飞控光流位置、家点、轨迹、飞控里的任务（只读）；回放工具 `gps_replay.py` |

## 4. 飞机现在的状态

- 两次摔机，**损伤未检查**。
- 飞控：11-19 MTF-01 版固件；围栏关闭；`FLOW_FYSCALER 220`；罗盘已校准但 `EK3_SRC1_YAW 0`（不用罗盘）；高度仍走机载程序回送（`EK3_SRC1_POSZ 6`）。
- MTF-01 协议 `Mav_APM`；`SERIAL4_OPTIONS 0` + `MAV3_OPTIONS 2`。
- Pi：双 ToF 配置，机载程序开机自启（`shadow` 模式），代码仍是 11-18 版 + 补丁 + ToF 修复。

## 5. 待完成的工作（按优先级）

### A. 再飞之前必须做

1. ~~检查两次摔机的损伤~~：11-26 用户判断损伤不严重，跳过。
2. ~~取飞控 `.bin` 日志查第一次翻机~~：11-26 用户决定跳过。第一次翻机原因因此仍未确认。
3. `FLOW_FYSCALER` 改回 0，或改用飞行中光流标定（遥控辅助功能 158，4.7.0 源码确认存在）。
4. 刷近地光流置零固件，地上静置 2 分钟验证速度估计保持在 0 附近（需要用户同意刷写）。
5. ~~加高起落架~~：11-26 用户不采纳。

### B. 飞行规则（今天的教训）

- STABILIZE 起飞；离地 0.8–1 m 稳住后再切 LOITER；降落前先回 STABILIZE。
- 抢控制只在 SB 上位和中位之间拨，**不拨下位**。
- 0.5 m 以上**不要用 SC 上锁**。
- LOITER 和光流相关测试只在白天做。
- 先把飞机放到起飞点再接电池，上电后不挪动。

### C. 航点任务（老师作业，截止 2026-12-11 17:00）

1. 任务工具已完成（`course_mission.py`，11-26 起在集成分支 `int/field-20261126`）。现场顺序：飞机放到起飞点再上电、不挪动 → `params`（核对，确认后 `--apply --yes`）→ `plan` → `upload` → `preflight`（含日志参数检查）→ 飞手 LOITER 用 SC 解锁 → **10 秒内** `start` 切 AUTO → 推油门过中位开始起飞 → `monitor` → 落地上锁后 `logs list` / `logs get --last`（USB 更快）→ `logs check` 确认有 AUTO 段 → 提交 `.bin`。`.waypoints` 已改为标准 QGC WPL 110（pymavlink、MAVProxy 能读；Mission Planner 未实测）。
2. 定 `RTL_ALT_M`（老师要求 2 m）。
3. 围栏已关；若要恢复，`FENCE_ALT_MAX` 至少 2.5 m。
4. 地面站：11-26 用户决定不走老师的现场流程（别的电脑切 AUTO、看任务），只提交航点任务的飞控 `.bin` 日志。用这台 Mac + `course_mission.py` 即可，不改转发和 Pi 防火墙。
5. 卸桨干跑 AUTO → 分级放飞 → 冷启动后取 `.bin` 提交。
6. ~~和老师参数单不一致、需要说明的：`ARMING_SKIPCHK` 4104~~：11-26 用户确认没问题，不需要说明。

### D. MiniFly 接管

1. LOITER 稳定悬停 30 秒（前提）。
2. ~~核对 SITL 接管测试结果~~（11-25 已核对）；机载程序新版本（集成分支 `int/field-20261126`）经 `pi_diff.sh` 对比后同步到 Pi（需用户同意）。
3. S8 卸桨接管干跑（指令方向、地面不接管、拨开关收回、ToF / 相机失效）——从未做过，不属于重复测试。
4. 首次 MiniFly 飞行：只悬停（`handover: hold`），飞手手在 SB 上。

### E. 不急

- ~~SITL 接管测试的遗留：`--camera off` 时不拒绝接管~~：11-26 已修（`sensors_ready` 返回 "no camera"），SITL T10 三次均拒绝接管、不降落。真飞控的 `AVOID_ENABLE 3` 配 `FENCE_MARGIN 2` 会把爬升卡在约 0.6 m（现已改 0.3 并关围栏，恢复围栏时注意）。

- ~~GPS 锚上线前核对假设~~：11-26 完成（`../2026-11-26_gps_static/`）。结论：这只接收机的摆动（rms 1.87 m、相关时间 41–116 s）和光流漂移同量级，锚定器分不开，**保持 `enabled: false`**；若要开，`tau_s 120`、`dead_k 2.0`；SITL 的 GPS 模型要改成实测参数。
- ~~`rtl_test`、`target_track_test` 跟上 `wp_min_alt`~~：11-26 已修，两项 ALL OK。
- SITL 接管 T7 在 11-26 的一次运行里有 1/197 个偏航样本符号不对（11-25 三次全过），未查。
- ~~电流计标定（读数一直是 0 A）~~：11-26 用户确认是接线问题，不处理；电流、容量读数不可用，电池只看电压。
- 分支推送：11-26 集成分支 `int/field-20261126` 已推送；固件分支 `ecps295-flowgate` 未推送；已合并进 `ecps295-sim`（`31deaed`）。

## 6. 11-26 不需要飞机的工作（结果）

| 项 | 结果 |
|-|-|
| 集成分支 | `~/code/FlyDrones-int`，分支 `int/field-20261126`：`feat/course-mission`（含 `feat/handover-frame`、ToF 修复）+ `feat/console-gps` + 当天修复，ROG 同步为 `mac/int-field`。未推送、未上 Pi |
| 航点任务端到端 SITL | ROG SITL 实时速度 + 控制台 GPS 页（经 UDP 中继，模拟 Pi 的 router）：任务、家点、GPS、光流位置都显示正常；两轮 6/6 航点完成，落点 0.035 / 0.028 m |
| 由此发现并修复 | ① **`course_mission.py start` 在真飞控上会误判“未解锁”而拒绝**（1 Hz 心跳时读不到解锁状态；4 倍速 SITL 掩盖了它）；② GPS 页把没有坐标的 RTL 项画到 (0, 0)，航线横跨地球；③ 地图最大只能放大到比例尺 30 m，1.5 m 方形看不见（现在可放大到 zoom 23）；④ 控制台读任务的兜底请求让飞控日志里出现 `use MISSION_REQUEST_INT` 警告 |
| 日志功能 | `course_mission.py logs list / get / check`；preflight 检查 `LOG_BACKEND_TYPE`、`LOG_DISARMED`、`LOG_BITMASK` 等（真飞控参数全部通过）。SITL 下载与原文件逐字节一致（14.6 MB / 4.5 s），丢包 30 % 也一致。USB、Wi-Fi 实际速度未测；`flydrones` 环境缺 pyserial（USB 下载前 `pip install pyserial`） |
| 离原点拒绝 | SITL：离原点 1.65 m 时 preflight FAIL、start 拒绝；`--force-origin` 可越过；0.02 m 时通过 |
| `.waypoints` 格式 | 原文件有注释行、家点行 frame 3 / 高度 0，已改为标准格式；`upload` 把 frame 0 行误发成 frame 10（地形）也已修 |
| 接管 | `--camera off` 拒绝接管（T10 ×3），T1 通过 |
| GPS 锚 | 见 §5.E |
| 期末汇报总稿 | 已加入 11-24/25 真机结果、两次摔机、教训、新数字 #21–26（逐条核对过源文件） |
| 新版控制台 | 11-26 已安装到 `/Applications`（旧版备份 `~/Library/Caches/ECPSConsole/backup_20261126/`）。首次启动会弹钥匙串授权框（签名每次构建都变），需要输登录密码并点“始终允许” |
| 推送 | 11-26 `int/field-20261126` 已推到 GitHub（`5d1b995`），并合并进默认分支 `ecps295-sim`（`31deaed`，已推送）；固件分支 `ecps295-flowgate` 未推 |

## 7. 文件索引

| 文件 | 内容 |
|-|-|
| [preflight_checklist.zh.md](preflight_checklist.zh.md) | 清单与 11-24、11-25 全部结果 |
| `../2026-11-25_first_flights/data/` | 今天的原始数据（举高、GPS、罗盘、光流比例、两次飞行） |
| `09_台架测试/04_飞控参数备份/fc_params_20261125_推算_当日结束.parm` | 当日结束时的参数（推算） |
| `09_台架测试/05_现场工具/flight_watch.py`、`flow_scale.py`、`sensor_log.py` 等 | 现场脚本 |
| `01_硬件与飞控配置/固件/固件_定制_20261125_flowgate/` | 近地光流置零固件与补丁 |
| `09_台架测试/_archive/course_mission_logs_20261126/` | 日志功能与离原点拒绝的 SITL 报告、标准格式任务文件 |
| `../2026-11-26_gps_static/` | GPS 锚假设核对 |
