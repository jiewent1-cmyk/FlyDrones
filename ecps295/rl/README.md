> 中文原文 · [English version](README.en.md)

# ecps295/rl：用 CMA-ES 优化 MiniFly 解码器，以及配套的快仿真、对照实验与 Gazebo 多实例评估

> 状态：本页记录到 2026-10-13 的 RL 工作；之后的仿真见 [x5](../experiments/x5_20261124/)，实飞见 [flight_tests](../flight_tests/)。
> 路线与依据见 `docs/`：`RL_plan_20261004_zh.md`（初版计划）、`community_RL_survey_and_roadmap_20261006_zh.md`（社区项目调研与定制路线 A–F）。

本目录只新增文件，不修改 `ecps295/` 里已有的模块。在 GPS 模式下，快仿真用本仓库当前的 `ecps_pilot / ecps_decoder / ecps_retina` 跑出的结果，与开发时使用的 10-04 快照逐位一致（已验证）。

## 1. 内容

| 路径 | 作用 |
|---|---|
| `twin.py` | 快仿真：NED 坐标、与 Gazebo 对齐的鱼眼相机（hfov 120°、下俯 12°、伽马、胶带、地垫胶带条、网线纹理、云层、吊灯），按轴分别处理的滑动碰撞 |
| `episode.py` | 单个巡航回合，计分口径与 `run_g4.py` 一致；附带触发器指标（`trigger_metrics.py`） |
| `worlds.py` | 程序化随机笼子（cage20 不参与训练），45% 带贴围栏边的箱垛；固定的 24 回合留出集 |
| `params.py` | 17 个解码器参数（`default` / `wide` 两套边界），以及 bypass 臂的 8 个额外增益 |
| `cmaes_run.py` | CMA-ES 主循环：公共随机数、每代对照 v3_2、每 5 代评估留出集、按留出集选最优；参数包括 `--arm`、`--w-cov`、`--x0-yaml` |
| `arms.py` | 对照臂：`brainoff`、`shuffle<k>`（Maslov–Sneppen 换边，精确保持出入度和权重符号）、`randread<k>`、`bypass`（绕过 LIF）、`black`、`frozen`、`noloom` |
| `batch.py`、`validate.py`、`compare.py`、`export_arms.py` | 并行批量运行、cage20 留出评估与统计、快仿真与 Gazebo 对照、导出最优配置 |
| `trigger_metrics.py` | 触发器指标（2026-10-06 预注册）：威胁回合、扫视召回率与潜伏期、每分钟虚警、链式触发率、慢速比例 |
| `stats.py` | A2 配对统计：精确 McNemar（救回/新增）、配对差值 bootstrap 95% CI + Wilcoxon、按指标 Holm 校正、打乱实例分层 bootstrap 与位次 |
| `gates.py` + `anchors.json` | A3：开环感觉门控、闭环语义冒烟测试、快仿真结果 SHA-256 锚点（本机 / Jetson 逐位一致）。`python -m rl.gates all` 失败时退出码为 1 |
| `b1_empty.py` | B1 空场扫视率（只有网笼的世界，每次扫视都是虚警） |
| `server/` | 云服务器上 Gazebo 多实例并行用的脚本：`gz_inst.sh`（端口 +10·I、GZ_PARTITION、每个实例单独复制模型、共享内存路径）、`gz_batch.py`、`simclock.py`、`gz_table.py`，以及 NUMA 绑核 A/B 和各个排队脚本 |
| `configs/` | es2、es3、A1 各臂、B2 各点的最优配置，以及 `v4_oc5`（v4 的居中视野改回 5 列）。网络权重指向 `../../minifly/*.npz`，用 `python my_minifly.py v3/v4` 生成 |
| `results/twin/` | 每次 CMA-ES 运行的记录：`gens.jsonl`、`val.jsonl`、`best_val.json`、`config.json`、`episodes.jsonl.gz`、`cmaes.log`；`cage20_holdout/` 是 slew 修复前后的快仿真 64 种子对照 |
| `results/gazebo/gazebo_runs.csv` | 服务器上每一次 Gazebo 运行一行：结果、触发器指标、扫视转角中位数、整段 RTF |

下图是一次优化从起点到 Gazebo 验收的流程。快仿真只负责筛选，是否采用以 Gazebo 上的配对统计为准。

```mermaid
flowchart TD
  X0["起点 x0<br/>v3_2，或 --base / --x0-yaml"]
  W["每代抽 K 个程序化世界<br/>worlds.py episode_set，cage20 不参与训练"]
  ASK["es.ask：popsize 个候选<br/>params.py 解码器参数，z 空间 0..1"]
  RUN["batch.py 并行跑 episode.py + twin.py<br/>候选和参考飞同一批回合，公共随机数"]
  FIT["适应度 F，v1–v6<br/>es.tell，写 gens.jsonl 和 es.pkl"]
  VAL{"每 5 代或最后一代？<br/>--val-every 5"}
  HO["分布均值在 24 回合留出集上评估<br/>更好则写 best_val.json"]
  NEXT{"还有下一代？"}
  EXP["导出留出集最优点<br/>validate.py export / export_arms.py<br/>→ configs/、minifly/*.yaml"]
  GZ["Gazebo 复测<br/>server/gz_batch.py 或 validate.py gazebo<br/>cage20 32 个种子，lowbox 50 个世界"]
  ST["配对统计 stats.py<br/>McNemar、bootstrap CI、Wilcoxon、Holm"]
  GATE{"显著好于参考？"}
  ACC["采用为新配置"]
  KEEP["保留为参数变体或对照"]
  X0 --> W --> ASK --> RUN --> FIT --> VAL
  VAL -->|"是"| HO --> NEXT
  VAL -->|"否"| NEXT
  NEXT -->|"是"| W
  NEXT -->|"否"| EXP --> GZ --> ST --> GATE
  GATE -->|"是"| ACC
  GATE -->|"否"| KEEP
```

*CMA-ES 优化、快仿真评估与 Gazebo 验收的流程。来源：`cmaes_run.py`（`main`）、`worlds.py`、`params.py`、`batch.py`、
`episode.py`、`twin.py`、`validate.py`、`export_arms.py`、`server/gz_batch.py`、`stats.py`，以及本文第 3 节。*

## 2. 复现

```bash
cd ecps295 && python my_minifly.py v3 --out minifly/minifly_v3.npz        # 网络权重（不入库）
export PYTHONPATH=../src:.
python -m rl.episode --config rl/configs/v3_2_es3.yaml --seconds 120      # 单回合（cage20）
python -m rl.cmaes_run --run es_x --gens 30 --k 12 --popsize 12 --seconds 90 --procs 12 --space wide
python -m rl.cmaes_run --run a1_shuffle1 --arm shuffle1 --gens 20 --k 12 --popsize 12 --seconds 90 --procs 12 --space wide
```

快仿真在 Jetson AGX Orin（numpy 1.26）和云服务器（numpy 2.4）上逐位一致。12 进程合计速度：Jetson 约 19.5 倍实时，ROG 约 30 倍实时。

**Gazebo 多实例（云服务器，无 sudo）**：用 conda 安装 Gazebo Harmonic 8.10，ArduPilot Copter-4.7.0 打上 `sitl/ardupilot_sitl.patch`，ardupilot_gazebo 用 `082a0fe`。

```bash
bash server/gz_inst.sh <I> ecps295_cage20.sdf <tag> "<run_g4 args>"       # 一个隔离实例
python server/gz_batch.py --slots 12 --seeds 0-31 --prefix fix --arm es3=minifly/v3_2_es3.yaml --arm brainoff=minifly/a1_intact.yaml@brainoff
```

服务器上的 `run_g4.py` 有三处小改动，都由环境变量控制，默认不生效，所以没有提交到这里：

1. 在 `import time` 之后加入：设置了 `ECPS_SIMCLOCK` 时执行 `simclock.install(path)`，用 Gazebo 相机帧上的仿真时间驱动 `time.*`。在这台机器上锁步只能跑到约 0.36 倍实时，因为单核较慢，插件和 SITL 之间每 1 ms 都要往返一次；用了仿真时钟后，RTF < 1 的运行同样有效。
2. 用 `rl.arms.connectome_for(...)` 加载网络，构造完 Pilot 后调用 `rl.arms.install(ARM, ...)`，其中 `ARM = $ECPS_ARM`。
3. 在 `gz_camera_drone.py` 中，共享内存路径的默认值改为 `os.environ.get("ECPS_SHM", ...)`；新版 `run_g4.py` 支持 `--shm` 参数时，由 `gz_inst.sh` 直接传入。

## 3. 目前的结果

### 3.1 slew 修复（提交 8b8eef9）改变了基线

`SafetyGovernor` 原来把"负值回到 0"当成变号来限速。修复后，Gazebo cage20（GPS 巡航 120 s，各 32 个种子）的结果：

| 版本 | 有接触的运行 | 平均接触 | 险情 | 覆盖率 |
|---|---|---|---|---|
| v3_2，有缺陷 | 10/32 | 0.59 | 1.28 | 0.664 |
| es3，有缺陷 | 2/32 | 0.06 | 0.66 | 0.612 |
| **v3_2，已修复** | **8/32** | **0.25** | **0.84** | 0.651 |
| **es3，已修复** | **2/32** | **0.12** | **0.81** | 0.627 |

修复后 es3 对比 v3_2 的显著性：有接触的运行 p = 0.08，接触次数 p = 0.051，险情 p = 0.78，覆盖率 p = 0.17。修复前 es3 显著的优势，有相当一部分其实是 v3_2 受缺陷影响的那部分。

### 3.2 覆盖率为什么下降（B1）

用 Gazebo 的数据（修复前，各 32 次）对比 es3 和 v3_2：

| 指标 | v3_2 | es3 |
|---|---|---|
| 平均速度（m/s） | 0.197 | 0.209 |
| 慢速比例 | 9.0% | 3.4% |
| 虚警（次/分钟） | 1.03 | 0.92 |
| 扫视转角中位数 | **76°** | **173°** |
| 转角 >135° 的扫视占比 | 2% | 99% |
| 重新进入已飞过格子的比例 | 42% | 48% |

es3 并没有变慢或变犹豫，而是每次扫视都原地掉头、沿来路返回，所以总在已飞过的区域里来回，覆盖率因此下降。

### 3.3 与 v4（S8 的完整系统）在 cage20 GPS 下的对比（均已修复 slew）

| 版本 | 有接触的运行 | 平均接触 | 险情 | 覆盖率 | 每 100 m 撞击 |
|---|---|---|---|---|---|
| v3_2 | 8/32 | 0.25 | 0.84 | 0.651 | 约 0.98 |
| v4 | 21/32 | 0.91 | 1.94 | 0.653 | 约 3.5 |
| es3 | 2/32 | 0.12 | 0.81 | 0.627 | 约 0.45 |

三个版本的接触**全部**发生在网笼边上箱垛的下层箱子 `stack_low`（v3_2 8 次，v4 29 次，es3 4 次）。

这个结果和 S8 并不矛盾：S8 测的是 v4 内部各组件的贡献，场景是 lowbox、光流加路线 B。S8 没有和 v3_2 比较过；而且在 lowbox 里，阶梯 v3 本身也不比 v4 差。

我的假设是：v4 把 near 居中视野从 5 列改回了 3 列，看不到斜着经过的箱角。`configs/v4_oc5.yaml` 用来验证这个假设，Gazebo 复测进行中。

### 3.3b v4_oc5：v4 把居中视野改回 5 列（cage20 GPS，30 个种子，配对对照 v3_2）

| 版本 | 有接触的运行 | 每 100 m 撞击（与 v3_2 的配对差 [95% CI]） | stack_low 上的接触 |
|---|---|---|---|
| v4 | 21/32 | +2.62 [+1.43, +3.85]，Holm p = 0.002 | 29 |
| v4_oc5 | 11/30 | +1.17 [−0.26, +2.99]，p = 0.23 | 16 |
| es3 | 2/32 | −0.52 [−1.37, +0.52]，p = 0.23 | 4 |

把居中视野改回 5 列，v4 的接触几乎减半（对 v4 p = 0.022），覆盖率不变，所以 `outer_cols: 3` 是 v4 在 cage20 退步的主要原因之一。剩余差距可能来自 v4 网络里新增的神经元或解码器版本。另外，**在配对检验下，es3 对 v3_2 的改进不显著**（McNemar 救回 8 / 新增 2，Holm p = 0.22）。

### 3.3c 空场扫视率（B1，快仿真，32 个种子 × 60 s，只有网笼）

v3_2 每分钟 1.38 次，es3 1.22 次，a1_intact 1.19 次；约 2/3 到 9/10 的运行至少误扫视一次。这是各版本共同的问题，优化没有解决它。C 阶段的 efference copy（随速度和转角抬高逼近门限）就是针对这一点。

### 3.4 A1 对照臂（快仿真，同一协议，各自留出集上的最优代）

所有臂都从 v3_2 出发，在 wide 参数空间中优化 20 代 × 12 个候选 × 12 个回合。

| 臂 | 最优代 | 留出集得分 F | 有接触的回合比例 | 覆盖率 |
|---|---|---|---|---|
| intact | 19 | −0.161 | 0.25 | 0.48 |
| bypass | 4 | +0.169 | 0.00 | **0.27** |
| shuffle1 | 4 | −0.122 | 0.29 | 0.53 |
| shuffle2 | 9 | −0.202 | 0.29 | 0.54 |
| shuffle3 | 14 | −0.087 | 0.17 | 0.37 |
| shuffle4 | 19 | −0.040 | 0.25 | 0.53 |
| shuffle5 | 4 | −0.205 | 0.33 | 0.52 |
| randread1 | 9 | +0.249 | 0.00 | **0.10** |
| （v3_2，未优化） | — | −0.510 | 0.33 | 0.50 |

初步来看，打乱连线后再用同样预算优化，结果和真实连线相当。bypass 和 randread 的最优解是"几乎不动"，说明适应度函数允许这种退化解，下一轮需要加上最低覆盖率约束。Gazebo 上的 32 种子复测进行中，结论以那次为准。

### 3.5 B2 覆盖率权重扫描（从 es3 热启动，快仿真留出集）

w_cov = 2、4、8 时，覆盖率分别为 0.58、0.57、0.62（v3_2 是 0.50），有接触的回合比例分别为 0.38、0.21、0.38（v3_2 是 0.33）。Gazebo 复测进行中。

### 3.6 硬件对齐（2026-10-07 起：H 阶段、C1、真机设置下的 C0 / C2）

（当时的设计；实机现为 MTF-01、测距定高）真机没有 GPS，靠 3901-L0X 光流 + ToF 和路线 B 导航，场地里有矮箱子和 1.1 m 箱垛（lowbox）。在这个设置下，前面在 GPS cage20 上选出的 RL 解码器并不比手调版好，所以快仿真和验收都改成与真机对齐。

新增代码：
- `twin.py`：`nav="flow"` 光流估计器（EKF 速度高估、地形滞后、随机游走，遥测给估计位置）、10 Hz ToF、气压计、`hover_alt`；`flow_dr(seed)` 逐回合随机化。真值模式行为不变，锚点已更新，四台机器逐位一致。
- `worlds.py`：`lowbox_world`（`lowproc:<seed>`）。`episode.py`：越箱时间、最大定位误差、后退距离、介入比例、方向正确率。
- `params.py`：`v4hw`（硬约束：扫视 1.2–2.0 s、后退 ≤ 0.3 × 0.6 s、不应期 ≤ 3 s，加腹侧参数）和 `v4hw_eff`（再加传出副本 a、b、τ、c）。`cmaes_run.py`：适应度 v3（后退、定位误差代价，覆盖率下限 0.35）和 v4（再减 0.1 × 每分钟虚警），`--base --nav flow --flow dr --lowbox-frac`。
- `calib_flow.py`：快仿真对 Gazebo 光流结果的校准门。`hw_arms.py`：硬件对齐设置下的对照臂预筛。
- `../ecps_retina.py`：`vision.ecps_efference`（默认关闭）。转向后按 c × 转向量抬高 blank（LCb）门限，a、b 作用于 looming 门限。
- 配置：`minifly/v4_eff.yaml`（v4 + c = 0.4、τ = 0.8 s）、`h2_s1..3`（H2 的 3 个种子）、`h2_s3_eff`、`c4_s1/s3`（bypass）、`v4_noback*` / `v4_noretreat`（逃逸结构消融）。

主要结论（Gazebo，光流 + 路线 B，同机配对）：
- lowbox 上的接触对解码器参数几乎不敏感：8 个模型都在 50 个世界中 9–15 次有接触。77% 的接触发生在逃逸中，撞上时逃逸开始的距离中位数只有 0.06 m，飞机是从相机看不到的方向蹭上箱垛的。
- 快仿真校准：Gazebo 自身对接触排序的分半信度约为 0，改用可靠指标（越箱、定位误差、覆盖率、最小间隙）。随机化快仿真在 s0–29 上通过（ρ 0.64），在留出的 s30–49 上不通过（0.36）。
- H2 / H3：3 个 v4 基座的 CMA 种子中，h2_s3 通过，作为保守版：墙体和 cage20 上最小间隙 +0.11–0.13 m（p < 0.001），覆盖率低 0.05–0.12。没有候选能显著降低 lowbox 接触。
- C1：空场误扫视 81% 来自 blank。blank 项把空场虚警从 2.75 次/分钟降到 1.22 次/分钟（快仿真），Gazebo 两台机器上都不变差（lowbox 合计 21 → 15/100，不显著）。默认版本改为 v4_eff。
- C0 / C2（服务器 574 次）：brainoff 有接触的运行 cage20 6 → 32/32、lowbox 10 → 33/50。真实接线的每 100 m 接触在两个场景都好于 5/5 个 shuffle，但两级 bootstrap CI 刚好包含 0。
- C4（bypass，与 H2 同协议，各 8 个 CMA 种子）：bypass 优于 intact。独立快仿真测试 lowbox 有接触的运行中位数 15.5 对 32.5（p = 0.010），Gazebo（ROG）2.5 对 10.5（p = 0.015）；快仿真与 Gazebo 逐配置 ρ = 0.75。代价是空场误转向更多。详见[报告六](../reports/06_connectome_controls_ood.zh.md)。

### 3.7 分布外测试（D 阶段，2026-10-12 起）

- `twin.py`：`TwinDrone(ood=...)`，`OOD_MODES` = lowlight、notex、halfcam、wind（`OOD_DRIFT = 0.03`）、tof、ghost；使用独立随机数流，`ood=None` 时与原结果逐位一致（锚点不变）。
- `ood.py`：在与 `hw_arms --conds` 相同的世界、种子和随机化下运行导出配置；`--report --base` 给出种子层面 bypass 对 intact 的比较和相对分布内的变化量。
- `hw_arms.py --conds <name> ...`：测试 `minifly/<name>.yaml` 导出配置（臂从导出文件首行读取），v4 自动加入。
- `../gazebo/ood_world.py`：生成 Gazebo 世界的 notex / ghost 版本。`../run_g4.py` 读取 `ECPS_ARM`（默认 intact），在 Gazebo 中运行 `rl.arms` 的对照臂。
- 结论：去纹理时 bypass 失去优势、intact 不退化（快仿真 p = 0.001，Gazebo 50 个世界 p = 0.001），是第一个支持连接组的结果；其余模式下 bypass 仍领先或两者相当。
- 结果数据：`results/twin/hw/`（CMA 运行与 `tests.csv.gz`）、`results/gazebo/hw_runs.csv`；作图 `../reports/make_figures_hw.py`。

### 3.8 结构改动与测距安全层（S1–S5、N 阶段，2026-10-13 起）

- `../ecps_struct.py`：`StructGuard`（配置在 `ecps_pilot.struct` 下，默认全关）。S1 扫视不后退；S2 短时空间记忆（EKF 坐标里的威胁点，20 s）；S3 侧后测距规则；S4 `RangeShield`：每束测距约束指令速度 v·u ≤ α(d − d_safe)，低于 d_safe 时后撤，前进被压住 1 s 时向开阔侧脱困。
- `../ecps_retina.py`：S5 `vision.ecps_tof`，机头 ±60° 以内的测距接进 `near`（LCn）网格。`../ecps_pilot.py` 每 tick 从 `drone.ranges()` 取读数，并调用安全层。
- `twin.py`：`side_ranges()`、`ranges(beams, fov, rate, noise)`（独立随机数流）。`../mavlink_twin.py`：Gazebo 里用 SITL 真值 + 世界布局计算测距，`ECPS_TOF_CONE3D=1` 时按完整 27° 圆锥（随姿态旋转、含地面）。`../run_g4.py` 记录安全层计数、`tof_cone3d`、`tof_retina`。
- `shield_screen.py`：S4 / S5 筛选（配置用覆盖项定义，不需要 YAML）；`diag_contacts.py`：逐次接触分类。`cmaes_run.py`：`--shield <配置> --fitness v5 --space v4hw_sh`（N3，安全层在环，介入比例计入代价，搜索空间加巡航速度和 d_safe、α）。`batch.py`：`ECPS_QUIET_PT=1` 时洛杉矶时间 00:55–07:00 不启动新回合。
- 配置：`minifly/s1_noback`、`s2_mem`、`s2_memw`、`s3_rng`、`s23`、`s12`（快仿真），`sh5u`、`shfu`、`s5`（Gazebo）。
- 结论：5 颗单区 ToF（前向 ±25° 两颗 + 右、后、左）加安全层，lowbox 有接触的运行快仿真 34/150 → 0/150、Gazebo（圆锥测距）11/50 → 0/50（p = 0.001），覆盖率不变；读数同时进大脑（s5）时 Gazebo 1/50，安全层介入少 42%。N3 第一个种子靠少飞提高分数，不采用。详见[报告七](../reports/07_range_sensing_shield.zh.md)。
- 结果数据：`results/twin/n/`、`results/twin/hw/n3s5_s1/`、`results/gazebo/hw_runs.csv`（`msh_*`、`msh3_*`、`ms5_*`、`mb_v4`、`st_*`）；作图 `../reports/make_figures_n.py`。

### 3.9 蘑菇体可塑性（E 阶段，2026-10-13，阴性）

- `../mb.py`：300 个 KC（k-WTA，5% 活跃）、一个 MBON（m = 活跃 KC 权重均值，只抑制）、资格迹 + 相位性多巴胺；m < 1 时减速，可选扫视驱动和测距输入。g = 1 时逐位一致。`mb_life.py`：一次生命 = 30 个 90 s 程序世界回合，冻结 g 后在 k_0 测试集上与"打乱的 g"和 v4 比较；`e_screen.sh` 批量跑。`episode.py` / `batch.py` 透传 `mb`。
- 结论：6 种设置（48 次生命）学到的 g 都不比打乱的 g 好，训练前后半段接触没有下降；减少的接触来自整体减速。详见[报告八](../reports/08_mushroom_body.zh.md)。结果数据：`results/twin/mb/`。

## 4. 局限与注意事项

- 快仿真对接触偏悲观：逼近信号约弱 25%，所以避障触发偏晚。快仿真只用来筛选，结论以 Gazebo 为准。
- 本目录所有 Gazebo 数字都来自云服务器（Gazebo 8.10，加仿真时钟），而 ROG 是 8.15、要求 RTF ≥ 0.95。服务器上的 v3_2 基线与 ROG 一致：有接触的运行 31%，ROG 上 5 个种子是 40%。
- 8b8eef9 之前的所有结果（包括 S8）都是在 slew 缺陷下跑出来的。
- 第一轮试验 es1（17 个参数，default 空间）的数据留在 ROG 的 `~/sim/rl_exp/`，没有收录在这里。

## 5. 待办

- N1 扩大样本：s5 在第二个大脑种子上的 58 次 Gazebo（ROG 进行中），s5 配对样本扩到 116 对。
- N3 安全层在环的 CMA：sh5u 种子（Jetson 进行中）；之后把覆盖率改为硬约束，≥ 5 个种子，并做"bypass + 安全层"对照。
- N4、N5 已完成（见 [x5](../experiments/x5_20261124/)）；真机分级以 [flight_tests](../flight_tests/) 为准。

