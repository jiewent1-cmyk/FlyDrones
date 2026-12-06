> 中文原文 · [English version](improvements.en.md)

# ECPS295 12-02 现场测试：改进清单

> 来源：[12-01/02 工作日志](worklog.zh.md) 与三份 worker 报告（B 见 [flight_data_analysis.zh.md](flight_data_analysis.zh.md)；A、C 未收入本仓库）：
> A 代码改进（Claude Opus 5.5）、B 飞行数据（Codex gpt-6.2-sol）、C 流程与自检（MiniMax M3）。
> 主会话已抽查关键结论；更正见文末。

## 0. 一句话

12-02 的两次险情（地面 EKF 速度失控、LOITER 翻机）都已找到原因并修复，B2 接管干跑全部通过。B3（MiniFly 接管悬停）前，必须先补上四件事：
1. 接管门槛提示；
2. 仓库与 Pi 配置统一；
3. 可靠的控制台链路（断联 5 s 会触发返航）；
4. ToF 起飞前手动自检。

## 1. B3 前必须做（P0）

| # | 事项 | 原因 / 证据 | 做法 | 来源 |
|-|-|-|-|-|
| 1 | **控制台链路必须可靠** | 接管中控制台断联 ≥ 1.5 s → GOTO/手动转悬停；≥ 5 s（`lost_rtl_s` 默认 5.0，yaml 未覆盖）→ **返航并降落**；无返航层则 20 s LAND。12-02 Mac 和 Pi 都在弱信号 UCI-WiFi，断链多次，最长约 2.5 min | Mac、Pi 连同一个手机热点（iPhone「最大兼容性」、停在热点页）；起飞前确认 Pi `iw dev wlan0 link` 的 SSID 是热点、信号好于 -65 dBm；飞手知道断联行为 | A §6.7、C P7，`console_link.py:68-70,158` |
| 2 | **接管门槛提示** | 低于 `handover_alt_m 0.6` 时机载程序静默等待；2c 中 GUIDED+解锁未接管约 36 s，最高 0.5996 m，紧贴门槛 | 机载程序加 `handover_wait` 状态 + 按原因节流的 STATUSTEXT + 控制台显示 + 0.3 s 防抖。来不及就口头简报：低于 0.6 m 拨 GUIDED 不接管，拨回 LOITER 升到约 1.0 m 再拨 | A §2 |
| 3 | **guard 事件去重** | 拒绝原因带变化的区数 `(0 zones)/(1 zones)`，11.5 s 刷了 26 条 | 按原因类别去重，数字不进 key | A §6.1 |
| 4 | **仓库与 Pi 配置统一** | Pi `tof_min_valid_zones 0`，仓库 8；按仓库重部署会在空旷处接管后 2 s LAND | 仓库改 0 并注释原因（驱动修好前）；推送前核对 `/opt/ecps295/config/` 与仓库一致 | A §6.3 |
| 5 | **ToF 起飞前手动自检** | 有效区检查已关，只剩帧新鲜度 | 前、后各放手 / 箱子，控制台 3D 图上确认（B2 第 1 步的做法） | A §7 |
| 6 | **B3 只做悬停** | 第一次 GOTO 时控制线程被抢占 426 ms（推测首次导入 scipy） | 不点「选点前往」；首次接管 5–10 s，再延长到 20–30 s | A §3、B §4 |

## 2. 建议 B3 前一起做（P1）

| # | 事项 | 原因 | 做法 | 来源 |
|-|-|-|-|-|
| 7 | 高度源看门狗条件化 | 机载程序在 > 1.15 m 空中重启时算不出 `ext_h`，0.5 s 悬停、3 s LAND，但飞控根本不用这个高度（`VISO_TYPE 0`） | `VISO_TYPE 0` 时不因 `ext_h` 停发而悬停 / 降落 | A §5 |
| 8 | preflight 加检查 | 12-02 的 7 个问题里 5 个本可由自检拦下 | 至少加：`FLOW_ORIENT_YAW` 与安装方向、`GPS1_TYPE`、地面 EKF 速度 = 0、磁场 185–875 mG、油门最低、RC 通道与 SB 档位、Pi Wi-Fi SSID / 信号、机载程序模式；任务参数 FAIL 降为 INFO | C §1 |
| 9 | 光流方向半自动检查 | 方向错 = 正反馈翻机 | 手持摆动 10 s，比较 `OPTICAL_FLOW.flow_rate` 与 `ATTITUDE` 角速度符号（12-02 已手工做过，脚本化） | C P2 |

## 3. 以后做（GOTO / 避障飞行前）

| # | 事项 | 做法 | 来源 |
|-|-|-|-|
| 10 | ToF 健康判据 | ULD 已把"无目标"标为状态码 255（`vl53l7cx_api.cpp:791-804`）。驱动导出 有效 / 超量程 / 无目标 / 错误 / 贴近被挡 五类计数，守护据此区分空旷和故障，加"地面自检必须测到过"；现场标定阈值后恢复有效区检查 | A §1 |
| 11 | 规划器预热 | 把 `scipy.ndimage` 导入移到文件顶部（`route_planner.py:119`），启动时先跑一次空规划；根治：规划放独立进程到 A55 核 | A §3 |
| 12 | 参数检查改为只按名读取 | 现在等满 20 s 才补读；改成 21 项按名读、8 s 上界、按来源过滤；加"需重启参数"的生效检查（如 `GPS1_TYPE`）和运行期监视 | A §4 |
| 13 | 光流比例标定 | 日志 14 样本不足（X 0 点、Y 5 点），`FLOW_FXSCALER/FYSCALER` 保持 0；在纹理地面上做多次正反向纯旋转摆动后再定 | B §2a |
| 14 | 控制台余项 | `app.js:452` `m[1].toFixed` 未判空（TRACK 时）；Pi 静默丢弃的控制台报文加计数；Pi 无 RTC，重启后、NTP 同步前时钟偏差 > 30 s 时报文会被丢（推测，待 `timedatectl` 验证） | A §6.4–6.5 |
| 15 | 室外 GPS 方案 | 先 `LOG_DISARMED 1`，卸桨复现地面失控，确认 EKF 分支后再定参数（`EK3_SRC_OPTIONS 0`、`EK3_GSF_USE_MASK 0` 等候选） | B §3 |
| 16 | 11-18 台架计划更新 | 17 处过时：接管高度 0.3 → 0.6 m（5 处）、`EK3_SRC1_POSZ 6 → 2`、`FENCE_ENABLE 1 → 0`、`ARMING_CHECK → ARMING_SKIPCHK 4104`、`RNGFND1_MAX 1.2` 已不成立、失联行为缺 `lost_rtl_s` 返航一档 | C §3 |

## 4. 不需要改的（数据支持保持现状）

- `FLOW_ORIENT_YAW 18000`、`GPS1_TYPE 0`：日志 14 LOITER 549 个光流新息样本最大 NI 23，0 个超门限（主会话复核）。
- `PSC_D_POS_P 1.0`、`EK3_RNG_M_NSE 0.5`、`SURFTRAK_TC 1.0`：LOITER 高度摆动（1.83–2.24 m）主要是测距跳变（50 ms 内跳 34 cm），飞控高度跟踪误差中位 0.013 m。
- `MOT_THST_HOVER ≈ 0.40`（已学习）、2S 电池设置：振动最大 5.7 m/s²、无削顶，电机输出最高 1693，有余量。

## 5. 更正

- **GPS 失控机制**：12-02 当时判断“`EK3_SRC_OPTIONS 1` 融合了 GPS 速度”不成立。三套源组 `VELXY = 5/0/0`，GPS 速度不在任何源组里（日志 12 PARM，主会话复核）。GPS 参与的是 GSF 航向对齐与上电初始化。`GPS1_TYPE 0` 的处理不变。（B §3）
- **规划阻塞**：路径规划本来在后台线程（`route_planner.py:55`），426 ms 是控制线程整体被抢占（各阶段同时慢 10–20 倍），不是规划在控制循环里同步执行。（A §3）
- **C 报告**：建议用 `nmcli` 查 Wi-Fi，但 Pi 上没有 `nmcli`（用 netplan + wpa_supplicant），应改用 `iw dev wlan0 link`。C 报告仍沿用了“规划阻塞控制循环”的旧说法，以 A 为准。
