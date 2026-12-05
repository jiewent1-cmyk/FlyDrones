> 中文原文 · [English version](test_plan.en.md)

# ECPS295 20 英尺网笼航点任务：试飞计划（2026-12-01）

> 目标：完成课程 “20' cage waypoint mission”（Canvas 1943670，**截止 2026-12-11 17:00**），提交飞控 `.bin`。室外 ARC 任务老师已允许不做。
> 本任务**不用 AI**：飞控自己飞 AUTO；机载程序保持 `shadow`，只发心跳、不控制飞机。
> 前情：[11-30 工作日志](../2026-11-30_pi_burnout/worklog.zh.md)（Pi 更换、近地光流置零固件、高度改为飞控直接用测距）。

## 0. 出发前（前一晚 / 出发前）

- [ ] 充满 **2S** 电池（至少 2 块）、遥控器、图传监视器、Mac。**不要带 3S 去飞**（飞控按 2S 调；`preflight` 会判 FAIL）。
- [ ] 目视检查：桨无裂纹、桨螺丝紧；机臂、电机座、起落架；MTF-01 和两块 ToF 固定；Pi 的双针电源插头和第二根地线插牢。
- [ ] 手转四个电机，无卡顿、无异响。
- [ ] 决定 SB 下档是否改为 AUTO（`FLTMODE1` 4→3）。改了：用遥控器就能切 AUTO，但**下档不再是 GUIDED**，飞手要记住；不改：用 Mac 上 `course_mission.py start` 切 AUTO。

## 1. 到场布置

- 场地：20 英尺网笼（Engineering & Computer Trailer），白天。
- 飞机放在**网笼中央的起飞点**，再接电池；**上电后不要挪动**（航点以上电时的 EKF 原点为锚点，偏离 0.5 m 以上 `start` 会拒绝）。
- Mac 和 Pi 连同一个手机热点；Mac 上 `ssh root@<pi-netbird-ip>`（或热点地址 `<pi-hotspot-ip>`）。
- 以下命令都在 Pi 上运行：`CM="/opt/ecps295/venv/bin/python /opt/ecps295/ecps295/scripts/course_mission.py"`，`--url` 用默认的 `udpin:127.0.0.1:14570`。

## 2. 步骤与通过标准

| # | 步骤 | 做法 | 通过标准 | 不通过怎么办 |
|-|-|-|-|-|
| S0 | 自检 | `$CM preflight` | 只剩 4 项任务参数 FAIL（S4 写入后消失）；电池为 2S | 按 FAIL 项处理，不起飞 |
| S1 | **室外地面静置 2 分钟** | 不碰飞机，Mac 记录 EKF 速度（11-30 室内已过，今天补室外阳光下） | 水平速度 < 0.1 m/s，位置漂移 < 0.3 m，无 `stopped aiding` | 停止，查光流 / 固件 |
| S2 | STABILIZE 起降 | 起到约 1 m，停 20–30 s，降落 | 姿态稳，无异常振动 / 声音 | 停止，查日志 |
| S3 | **LOITER 悬停 30 s** | STABILIZE 起飞 → 0.8–1 m 稳住 → 切 LOITER（SB 中档）→ 松杆 30 s → 切回 STABILIZE 降落 | 漂移 < 0.5 m，**无前后振荡**（11-25 的问题，`FLOW_FYSCALER` 已改 0） | 立刻切 STABILIZE 降落；停止，分析日志（光流比例标定） |
| S4 | 写任务参数 | `$CM params` 先看表；确认后 `$CM params --apply --yes`（逐项读回）；如决定改 SB，另写 `FLTMODE1 3` | 读回一致；`RTL_ALT_M 2`、`RTL_SPEED_MS 0.4`、`WP_SPD 0.4`、`WP_RADIUS_M 0.2` | — |
| S5 | 生成、上传任务 | `$CM plan --alt 2.0 --side 1.5 --out /root/m15`；`$CM upload --file /root/m15.waypoints`；`$CM preflight --file /root/m15.waypoints` | 上传读回一致；preflight 0 FAIL | — |
| S6 | **卸桨干跑 AUTO** | 卸桨 → LOITER 下用 SC 解锁 → **10 秒内**切 AUTO（SB 下档或 `$CM start`）→ 油门推过中位 → 看电机转起、任务从第 1 项开始 → SC 上锁 | 模式 LOITER→AUTO，任务序号推进，无错误消息 | 查 `monitor` 输出 |
| S7 | 分级放飞（低） | 装桨；`plan --alt 1.0 --side 1.0` 小方形；上传；同 S6 顺序起飞；`$CM monitor --csv /root/fly_low.csv` | 全部航点到达，RTL 回到起飞点附近降落 | 飞手切 STABILIZE 接管 |
| S8 | **正式任务** | 重新上传 2.0 m / 1.5 m 任务（S5），同 S6 顺序起飞，`monitor` 记录 | 起飞 → 4 个航点 → RTL 降落，全程无人干预 | 飞手切 STABILIZE 接管；换电池后重飞 |
| S9 | 取日志、提交 | 上锁后飞控接 Mac USB：`course_mission.py logs list --url /dev/cu.usbmodem1101`、`logs get --last --out <目录> --url /dev/cu.usbmodem1101`、`logs check <文件>`（Mac 上需 pymavlink + pyserial；不接 USB 也可在 Pi 上经 Wi-Fi 下载，较慢） | `check` 显示有 AUTO 段和任务项 | 换 `--id` 取前几个日志 |

- 提交 Canvas 由用户确认后再做（可一次上传多个 `.bin`）。
- 每次换电池后都要：放回起飞点再上电、不挪动，重新跑 `preflight`。

## 3. 安全规则（11-25 的教训）

- **接管只拨到 SB 上档（STABILIZE）**；不要拨下档（GUIDED，或改后的 AUTO）。
- **0.5 m 以上不要用 SC 上锁**；先切 STABILIZE 降到地面再上锁。
- 降落前先切回 STABILIZE。
- LOITER 只在白天、光线足的时候飞。
- 围栏是关着的（`FENCE_ENABLE 0`），靠飞手和网笼兜底；失控保护：遥控丢失 → LAND，机载程序心跳丢失 5 s → LAND。

## 4. 记录

- 每一步的时间、电池电压、结果写进当天工作日志；`monitor` 的 CSV、飞控 `.bin`、Pi 的 `/opt/ecps295/logs/` 拷到 `../2026-12-02_cage_loiter/data/`。
- 机载程序 `shadow` 日志顺带记录了 ToF 地图和接管判断，留给 MiniFly 里程碑 B1 分析。

## 5. 时间余量

- 截止 12-11。12-01 没飞完（例如 S3 不过），后续按 S3 → S8 顺延；至少留出 2 天给返工。
