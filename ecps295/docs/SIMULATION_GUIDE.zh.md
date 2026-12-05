> 中文译文，原文为 [SIMULATION_GUIDE.md](SIMULATION_GUIDE.md)（英文）。· [English](SIMULATION_GUIDE.md)

# 仿真指南：设置、运行与复现

> 状态截至2026-10-15 · 仿真器及其协作方式：[ARCHITECTURE.zh.md](ARCHITECTURE.zh.md)第9节 ·
> 包含所有命令及其顺序的完整实验记录：[../README.md](../README.md) · 强化学习详情（中文）：
> [../rl/README.md](../rl/README.md)

这里有两个仿真器。它们运行**相同的**视网膜、大脑、解码器、飞行控制程序和安全层代码。

| | 快速孪生（`rl/twin.py`） | Gazebo + ArduPilot SITL（`run_g4.py`） |
|---|---|---|
| 物理模型 | 使用SITL识别出的延迟进行NED运动学计算（xy 0.60 s，z 0.35 s，yaw 0.12 s） | ArduPilot Copter-4.7.0 SITL，Gazebo Harmonic机架`ecps295_quad` |
| 摄像头 | 与Gazebo对齐的120°鱼眼光线投射 | Gazebo广角摄像头 → `cam_bridge.py` → 共享内存 |
| 导航 | 真值或随机化的光流误差模型（`--nav flow --flow dr`） | 基于模拟光流和ToF运行真实EKF3，路线 B |
| 速度 | 在12核上约为真实时间的20–30倍 | 实时（锁步，RTF ≥ 0.95），或使用仿真时钟运行得更慢 |
| 用途 | CMA-ES、数千回合筛查、控制组 | 验收测试、故障注入、配对比较 |
| 确定性 | 跨机器逐位相同（`rl.gates`） | 随机性（SITL噪声、调度） |

## 1. 环境

Python 3.11。快速孪生需要**numpy 2.4.6和scipy 1.17.1**，才能逐位复现锚点（固定在
[`../deploy/desktop/requirements_flydrones.txt`](../deploy/desktop/requirements_flydrones.txt)中）。

```bash
git clone -b ecps295-sim https://github.com/jiewent1-cmyk/FlyDrones.git
cd FlyDrones
conda create -n flydrones python=3.11 && conda activate flydrones
pip install -e ".[vision,gestures,mavlink,dev,data]"
cd ecps295
for v in v2 v3 v4; do python my_minifly.py $v --out minifly/minifly_$v.npz; done   # network weights (not in git)
export PYTHONPATH=../src:.
python -m rl.gates all          # sensory gate, smoke tests, bit-identical anchors; must print 12/12
```

运行Gazebo还需要ArduPilot SITL和Gazebo Harmonic：

```bash
git clone --branch Copter-4.7.0 --recurse-submodules --shallow-submodules --depth 1 https://github.com/ArduPilot/ardupilot.git
conda create -n ardupilot python=3.11 && conda activate ardupilot
pip install "empy==3.3.4" future pexpect pymavlink MAVProxy dronecan lxml numpy pyserial setuptools
cd ardupilot && git apply ../FlyDrones/ecps295/sitl/ardupilot_sitl.patch
./waf configure --board sitl && ./waf copter
python ../FlyDrones/ecps295/make_sitl_params.py path/to/Params08Aug2026_CRSF.param   # course_base.parm
```

Gazebo Harmonic来自OSRF apt仓库；`ArduPilot/ardupilot_gazebo`则在conda环境外通过提交`082a0fe`构建。在全新的Ubuntu 24.04 + NVIDIA机器上，[`../deploy/desktop/setup_desktop.sh`](../deploy/desktop/README.md)
会分阶段完成所有操作，支持中断后续跑；`verify_desktop.sh`会检查这些内容（门控、锚点、RTF和若干次Gazebo飞行）。
启动脚本[`../scripts/`](../scripts/)默认使用`~/sim/ardupilot`、`~/sim/FlyDrones`和`~/sim/runs`。

## 2. 快速孪生

```bash
cd ecps295 && export PYTHONPATH=../src:.
python -m rl.episode --config rl/configs/v3_2_es3.yaml --seconds 120          # one episode
python -m rl.hw_arms --conds s1_noback s2_mem s3_rng s23 --out rl/out/struct.jsonl   # S1–S3 screen
python -m rl.shield_screen --seed-from rl/out/struct.jsonl --out rl/out/shield.jsonl # S4/S5 shield screen
python -m rl.diag_contacts --conds v4 s3_rng --out rl/out/diag_contacts.jsonl       # contact diagnosis
```

测试集：`lowbox_s0–49`（低矮箱体 + 1.1 m堆叠物）、`cage20`（20 ft赛道笼）、空旷场地（误报）。训练只使用程序生成的世界；从不在`cage20`和`lowbox_s0–49`上训练。

## 3. CMA-ES

```bash
python -m rl.cmaes_run --run n3s5_s1 --space v4hw_sh --fitness v5 --shield s5 --arm intact \
    --base minifly/v4.yaml --nav flow --flow dr --lowbox-frac 0.5 --gens 20 --k 16 --popsize 14
```

| 选项 | 含义 |
|---|---|
| `--space` | 参数空间：`default`/`wide`（17个解码器参数）、`v4hw`（22个，硬件上限）、`v4hw_eff`、`v4hw_sh`（增加巡航速度、d_safe、α） |
| `--fitness` | 此分支上的v1 … v5（带硬安全约束的v6在N3第2轮，等待推送） |
| `--arm` | `intact`、`bypass`、`shuffle<k>`等（参见`rl/arms.py`） |
| `--shield` | 使用`rl/shield_screen.py`中的某个安全层条件运行每个候选项 |
| `--nav flow --flow dr` | 使用每回合随机误差的光流导航 |

每次运行都会写入`rl/out/<run>/`（`gens.jsonl`、`val.jsonl`、`best_val.json`、`config.json`、`cmaes.log`）；最佳留出代会导出为`minifly/*.yaml`，供Gazebo使用。已归档的运行位于
[`../rl/results/twin/`](../rl/results/twin/)。

## 4. Gazebo + SITL

一次Gazebo运行会在机器上启动四个进程：仿真器、摄像头桥接程序、ArduPilot SITL和控制脚本`run_g4.py`。

```mermaid
flowchart LR
  GZ["Gazebo Harmonic<br/>gz sim -s -r --headless-rendering<br/>world ecps295_*.sdf"]
  CB["cam_bridge.py<br/>system Python"]
  SHM["shared memory<br/>/dev/shm/ecps295_cam<br/>192×144 gray"]
  SITL["ArduPilot SITL<br/>arducopter --model JSON<br/>Copter-4.7.0"]
  RUN["run_g4.py<br/>retina, brain, decoder, pilot, shield<br/>20 Hz control loop"]
  MON["monitor.py<br/>optional live dashboard"]
  GZ -->|"camera topic /ecps295/camera"| CB
  CB --> SHM
  SHM --> RUN
  GZ <-->|"FDM, UDP 9002"| SITL
  SITL -->|"MAVLink2, TCP 5760"| RUN
  RUN -->|"tick stream, UDP 5799"| MON
```

*一次Gazebo运行中的进程及其连接。并行实例n有自己的TCP 5760 + 10n、FDM端口9002 + 10n、共享内存文件和Gazebo分区。来源：`../scripts/gz_g4.sh`、
`../gazebo/cam_bridge.py`、`../gazebo/models/ecps295_quad/model.sdf`、`../run_g4.py`。*

```bash
# wall suite (T1–T5) for one variant
VARIANT=v2 DECODER=ecps PILOT=ecps RETINA=ecps bash scripts/g4_suite.sh
# 120 s patrol in the 20 ft cage
bash ~/sim/gz_g4.sh ecps295_cage20.sdf patrol "--config minifly/v3.yaml --decoder ecps --pilot ecps \
     --retina ecps --mode patrol --seconds 120 --fence-turn --out patrol"
# hardware-aligned matrix (flow nav + route B + companion failsafe), 3 parallel instances
V=~/sim/hw/ecps295/sitl/variants
NAV=flow EXTRA_PARM=$V/G_extnav_height.parm,$V/companion_fs.parm \
  nohup setsid bash run_matrix_par.sh <matrix> ~/sim/runs/matrix_<name>.log 3
```

一次运行的步骤，按`gz_g4.sh`执行顺序排列：

```mermaid
sequenceDiagram
  participant OP as Operator
  participant S as gz_g4.sh
  participant GZ as Gazebo
  participant CB as cam_bridge.py
  participant FC as ArduPilot SITL
  participant R as run_g4.py
  OP->>S: bash gz_g4.sh world tag args
  S->>GZ: start gz sim -s -r --headless-rendering
  S->>CB: start cam_bridge.py
  GZ-->>CB: camera frames on /ecps295/camera
  CB-->>R: latest frame in /dev/shm/ecps295_cam
  S->>FC: start arducopter --model JSON --defaults params
  FC->>GZ: FDM states over UDP 9002
  S->>R: python run_g4.py --url tcp:127.0.0.1:5760
  R->>FC: MAVLink2 connect, wait for the FC heartbeat
  R->>FC: set GUIDED, arm, take off
  loop every 20 Hz tick
    R->>R: read frame, retina, brain, decoder, shield
    R->>FC: velocity setpoint
    R->>FC: VISION_POSITION_ESTIMATE z with --ext-height
    FC-->>R: LOCAL_POSITION_NED, RANGEFINDER, SIM_STATE
  end
  R->>FC: LAND and wait for the disarmed state
  R-->>S: run.json and the per-tick CSV
  S->>S: whole-run RTF from the two stats messages
  S->>FC: kill
  S->>CB: kill
  S->>GZ: kill
```

*从命令行启动到生成结果文件的一次Gazebo运行。来源：`../scripts/gz_g4.sh`、`../run_g4.py`、
`../mavlink_twin.py`。*

`run_g4.py`的常用选项：`--mode probe|hover|approach|patrol`、`--nav gps|flow`、`--config`、
`--decoder/--pilot/--retina ecps`、`--fence-turn`、故障注入`--freeze-cam-at`、`--ext-drop-at`、
`--ext-drop-for`、`--mute-at`、`--record-frames`（作为`pil_replay.py`的输入）、`--live`（监视器窗口）。
环境开关（默认全部关闭）：`ECPS_ARM`（控制组）、`ECPS_TOF_CONE3D=1`（27°圆锥ToF）、`ECPS_SIMCLOCK`（慢速机器上的仿真时钟模式）。

报告中的每个Gazebo结果都遵循以下规则：

- 只有整次运行的**RTF ≥ 0.95**（锁步），或在仿真时钟下运行，结果才计入。
- 评分使用仿真器真值（`SIM_STATE`）；EKF估计值会与其一同记录。
- 比较按世界和大脑种子**配对**（接触类运行使用精确McNemar检验；连续指标使用配对bootstrap / Wilcoxon检验；跨指标采用Holm校正）。
- 每次运行都会写入`run.json`（摘要、计数器、标志）和逐tick CSV；将它们汇总到`rl/results/gazebo/hw_runs.csv`。

## 5. 机器

| 机器 | 用途 | 备注 |
|---|---|---|
| ROG笔记本 | Gazebo，3个实例 | 太平洋时间01:00–07:00保持安静（运行程序会自行暂停）；每次重启后检查`nvidia-smi` |
| 台式机 | Gazebo，2–4个实例 | 仅在所有者不使用时运行 |
| 实验室服务器（共享） | 使用仿真时钟运行多个Gazebo实例 | 仅在需要时使用；总负载保持在≲ 90核 |
| Mac mini M4 | 快速孪生、CMA-ES | 单核速度最快 |
| Jetson AGX Orin | 快速孪生、CMA-ES溢出任务 | — |

不要通过ssh运行`pkill -f <pattern>`：该模式会匹配ssh命令本身。

## 6. 复现报告

```bash
cd ecps295
python reports/make_figures_hw.py   # figures 9–16 and reports/hw_stats.txt (reports 5–6)
python reports/make_figures_n.py    # figures 17–21 and reports/n_stats.txt (reports 7–8)
```

| 数据 | 文件 |
|---|---|
| Gazebo运行（硬件对齐） | `rl/results/gazebo/hw_runs.csv` |
| Gazebo运行（GPS笼式场地，服务器） | `rl/results/gazebo/gazebo_runs.csv` |
| 孪生测试：控制组、种子、OOD | `rl/results/twin/hw/tests.csv.gz` |
| 孪生测试：S1–S5、诊断 | `rl/results/twin/n/tests.csv.gz` |
| 孪生测试：阶段E | `rl/results/twin/mb/tests.csv.gz` |
| S8消融 | `results/ablation_2026-10-06/` |

将更改推送到共享代码前，运行`python -m rl.gates all`；新行为必须由默认关闭的选项控制，以便旧配置继续保持原有锚点。
