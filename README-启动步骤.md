# MOS-SIM-512 启动步骤

本项目运行时分为两端：

- **仿真端（Sim）**：运行 `simulation/motrixsim`，负责物理仿真、ZMQ 服务和 WebView 画面。
- **决策端（MOS Adapter 或旧 Decider）**：运行 `mos_adapter.runtime.sim_runner` 或 `decider/decider.py`，以客户端方式连接仿真端并控制指定机器人。

推荐新的 MOS 接入使用 `mos_adapter.runtime.sim_runner`。它会加载根目录的 `dbehavior/` 和 `ext/`，安装 ROS-free shim，并把启动参数注入为 MOS 需要的环境变量和 ROS 参数。旧 `decider/` 仍保留为 legacy 决策入口。

## 目录

- [一、环境准备](#一环境准备)
- [二、启动 Sim Manager（推荐）](#二启动-sim-manager推荐)
- [三、启动 MOS Adapter 决策端](#三启动-mos-adapter-决策端)
- [四、纯命令行启动仿真](#四纯命令行启动仿真)
- [五、多机器人启动建议](#五多机器人启动建议)
- [六、常见问题](#六常见问题)
- [七、启动流程总览](#七启动流程总览)

## 一、环境准备

建议分别准备仿真端和决策端环境：

| 环境名 | Python 版本 | 用途 |
|---|---|---|
| `motrixsim0508` | 3.12 | 运行 `simulation/motrixsim` 和 Sim Manager |
| `k2` | 3.8 | 运行 MOS Adapter 或旧 Decider 决策端 |

### 1.1 安装 Conda

如机器上已经有 Conda，可以跳过本节。

```bash
mkdir -p ~/miniconda3
wget https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh -O ~/miniconda3/miniconda.sh
bash ~/miniconda3/miniconda.sh -b -u -p ~/miniconda3
rm -rf ~/miniconda3/miniconda.sh
~/miniconda3/bin/conda init bash
source ~/.bashrc
```

### 1.2 创建仿真环境

在项目根目录 `MOS-SIM-512` 下执行：

```bash
conda create -n motrixsim0508 python=3.12 -y
conda activate motrixsim0508

# 如果当前分支提供了仿真依赖文件，按项目实际文件安装
test -f simulation/motrixsim/requirements.txt && pip install -r simulation/motrixsim/requirements.txt
```

如果当前分支没有单独的 `simulation/motrixsim/requirements.txt`，请按已有环境或仿真模块说明安装 `torch`、`pyzmq`、`fastapi`、`uvicorn` 等仿真依赖。

### 1.3 创建决策环境

```bash
conda create -n k2 python=3.8 -y
conda activate k2
pip install -r decider/requirements.txt
```

可先做语法检查：

```bash
python3 -m py_compile decider/user_entry.py decider/decider.py
python3 -m py_compile $(find mos_adapter -name '*.py' -print)
```

## 二、启动 Sim Manager（推荐）

Sim Manager 可以在浏览器中启动、停止和管理仿真实例，并查看 ZMQ 端口和 WebView 链接。

### 2.1 启动服务

在项目根目录执行：

```bash
conda activate motrixsim0508
python simulation/motrixsim/sim_manager.py --host 0.0.0.0 --port 8000
```

### 2.2 打开页面

| 入口 | 地址 |
|---|---|
| Manager 页面 | `http://127.0.0.1:8000/` |
| Swagger 文档 | `http://127.0.0.1:8000/docs` |
| API 说明页 | `http://127.0.0.1:8000/manager/docs` |

### 2.3 页面操作

1. 在 `Start Simulation` 区域填写 `team_size`，例如 `3`。
2. `zmq_port`、`webview_port` 可留空，让 Manager 自动分配。
3. 点击 **Start** 启动仿真实例。
4. 在 `Scanned Sim Processes` 查看 `PID`、`ZMQ Port`、`Team Size`、`WebView`。
5. 将 `ZMQ Port` 用到决策端启动命令的 `--port` 参数中。

## 三、启动 MOS Adapter 决策端

打开新的终端，在项目根目录执行：

```bash
conda activate k2

# 红队仿真 player 0，MOS robot 1；--port 替换为 Sim Manager 显示的 ZMQ 端口
python -m mos_adapter.runtime.sim_runner \
  --ip 127.0.0.1 --port 5555 \
  --color red \
  --player-id 0 \
  --robot-id 1 \
  --quiet-mos-logs
```

常用示例：

```bash
# 红队
python -m mos_adapter.runtime.sim_runner --ip 127.0.0.1 --port 5555 --color red --player-id 0 --robot-id 1
python -m mos_adapter.runtime.sim_runner --ip 127.0.0.1 --port 5555 --color red --player-id 1 --robot-id 2
python -m mos_adapter.runtime.sim_runner --ip 127.0.0.1 --port 5555 --color red --player-id 2 --robot-id 3

# 蓝队
python -m mos_adapter.runtime.sim_runner --ip 127.0.0.1 --port 5555 --color blue --player-id 0 --robot-id 1
python -m mos_adapter.runtime.sim_runner --ip 127.0.0.1 --port 5555 --color blue --player-id 1 --robot-id 2
python -m mos_adapter.runtime.sim_runner --ip 127.0.0.1 --port 5555 --color blue --player-id 2 --robot-id 3
```

主要参数：

| 参数 | 说明 |
|---|---|
| `--ip` | 仿真端所在主机 IP，同机一般是 `127.0.0.1` |
| `--port` | 仿真端 ZMQ 端口，通常从 Sim Manager 页面复制 |
| `--color` | 队伍颜色，`red` 或 `blue` |
| `--player-id` | 仿真队内编号，0-based，用于选择 `robot_rp0/rp1` 或 `robot_bp0/bp1` |
| `--robot-id` | MOS 机器人编号，1-based，用于 `ZJUDANCER_ROBOTID` 和 `~RobotId`；不传时默认 `player_id + 1` |
| `--motion-hub` | 运动转换实现，默认 `sim`；如需回到旧 MOS dplanner Python port，可用 `--motion-hub legacy` |
| `--quiet-mos-logs` | 屏蔽 MOS dbehavior 内部大量 `print/ros_shim` 日志，只保留 runner 启动信息和最终 summary |
| `--debug-coordinates` | 打印 sim→MOS 位姿、球坐标、行为目标、planner phase 和 `cmd_vel`，用于排查坐标/方向问题 |
| `--gc-state` | 覆盖 MOS 侧看到的裁判盒状态；调试时可用 `--gc-state playing` 跳过仿真裁判盒的 READY/SET 等待 |
| `--ball-visible` | 球感知模式：`always`、`never`、`fov` |
| `--ball-dropout-prob` | 每帧屏蔽球的概率 |
| `--robot-pose-noise-std-cm` | 机器人位姿 x/y 高斯噪声，单位 cm |
| `--ball-global-noise-std-cm` | 全局球位置高斯噪声，单位 cm |
| `--ball-field-noise-std-cm` | 相对球位置高斯噪声，单位 cm |

`player_id` 和 `robot_id` 是两个概念：前者是仿真实体编号，后者是 MOS 策略编号。单机器人可以手动指定两者；批量启动时建议默认保持 `robot_id = player_id + 1`。

默认坐标语义与 MOS 保持一致：红队按 `AttackRight=True`，蓝队按 `AttackRight=False` 注入 MOS 参数；adapter 不再把蓝队仿真坐标强制镜像成红队视角。MOS dbehavior 内部会按 `AttackRight` 对目标点做 `mirror()` 处理。只有调试旧版“蓝队当红队跑”的兼容路径时才使用 `--mirror-blue`。

调试时可以先有限步运行，确认是否产生非零 `cmd_vel`：

```bash
conda run --no-capture-output -n k2 python -m mos_adapter.runtime.sim_runner \
  --ip 127.0.0.1 --port 5555 \
  --color red \
  --player-id 0 \
  --robot-id 1 \
  --steps 180 \
  --rate-hz 20 \
  --timeout-ms 3000 \
  --gc-state playing \
  --quiet-mos-logs
```

启动初期 `dbehavior` 会执行下位机重连初始化、扫头和粒子初始化，前几十帧 `gait=0/cmd_vel=0` 是正常现象。正常进入比赛分支后，runner 结束时会打印类似：

```text
MOS adapter summary: steps=180 nonzero_cmd_steps=117 first_nonzero_cmd_step=62 kick_steps=0 gait_counts={0: 63, 1: 20, 3: 97} last_cmd=(1.434,0.000,0.000)
```

当前默认 `motion_hub=sim` 是面向仿真的稳定推球控制器。它主要根据 `ball_field` 做局部闭环控制：远球时靠近，近球时把球稳定留在脚前，再持续前推；同时对侧向/转向命令加入限幅、slew rate 和“先过零再反向”的防振荡保护。不要直接把该 sim-first 逻辑部署到真机；真机或 sim2real 对比请显式使用 `--motion-hub legacy` 或真实 MOS 运动栈。

如果在 Codex/sandbox 中访问 `127.0.0.1:5555` 超时，但普通终端能连通，请在普通终端或授权的非 sandbox 命令中运行决策端；这是本地 TCP namespace/权限差异，不一定是仿真端异常。

## 四、纯命令行启动仿真

如果不使用 Sim Manager，也可以直接启动一个仿真实例：

```bash
conda activate motrixsim0508
cd simulation/motrixsim
python sim2sim_runner.py --team-size 3
```

默认端口：

- WebView：`http://127.0.0.1:5811`
- ZMQ REP：`tcp://*:5555`

常用参数：

| 参数 | 说明 |
|---|---|
| `--robot-type` | 机器人类型，支持 `k1` 或 `pi_plus`，默认 `k1` |
| `--team-size` | 每队机器人数量，范围通常为 `0..7` |
| `--use-referee` | 启用内置裁判盒 |

启动后回到项目根目录，再按第三节启动 MOS Adapter。

## 五、多机器人启动建议

每个机器人需要一个 MOS Adapter 进程。多机器人测试时，建议先打开多个终端分别启动，便于观察单个机器人的日志：

```bash
# 终端 A
python -m mos_adapter.runtime.sim_runner --ip 127.0.0.1 --port 5555 --color red --player-id 0 --robot-id 1

# 终端 B
python -m mos_adapter.runtime.sim_runner --ip 127.0.0.1 --port 5555 --color red --player-id 1 --robot-id 2

# 终端 C
python -m mos_adapter.runtime.sim_runner --ip 127.0.0.1 --port 5555 --color red --player-id 2 --robot-id 3
```

当前动态角色分配规则：

| 同队数量 | 角色 |
|---|---|
| 1 台 | `striker` |
| 2 台 | `striker` + `defender` |
| 3 台 | `striker` + `defender` + `goalkeeper` |
| 4 台及以上 | `striker` + `shadow_striker` + `defender` + `goalkeeper` |

前锋会按离球距离、面向球代价、面向球门代价综合评分动态选择。其余机器人按场上位置分配支援、防守和守门角色。

仿真实体 ID 映射：

- `0..6 -> robot_rp0..robot_rp6`（红队）
- `7..13 -> robot_bp0..robot_bp6`（蓝队）

MOS 策略 ID 映射：

- 默认 `robot_id = player_id + 1`。
- 如果需要测试固定角色或特殊编号，可以手动指定 `--robot-id`。

## 六、常见问题

### 6.1 MOS Adapter 连不上仿真

先确认：

- 仿真端已经启动。
- `--ip` 是仿真端所在机器的 IP。
- `--port` 与 Sim Manager 显示的 ZMQ 端口一致。
- 防火墙没有拦截该端口。

### 6.2 清理残留决策进程

```bash
ps -ef | grep mos_adapter.runtime.sim_runner | grep -v grep
pkill -f mos_adapter.runtime.sim_runner
ps -ef | grep decider.py | grep -v grep
pkill -f decider.py
```

### 6.3 清理残留仿真进程

- 在 Sim Manager 页面点击 `Stop PID` 或 `Stop External`。
- 或者根据 PID 手动 `kill`。

### 6.4 Windows 用户

建议通过 WSL2 或 Linux 服务器运行。单独启动 MOS Adapter 时，可在 PowerShell 中把 `python3` 改成 `python`：

```powershell
conda activate k2
python -m mos_adapter.runtime.sim_runner --ip 127.0.0.1 --port 5555 --color red --player-id 0 --robot-id 1
```

## 七、启动流程总览

```text
┌──────────────────────────────────────────────────────────────┐
│ 终端 1：启动仿真端                                             │
│   conda activate motrixsim0508                                │
│   python simulation/motrixsim/sim_manager.py \                │
│     --host 0.0.0.0 --port 8000                                │
└──────────────────────────────────────────────────────────────┘
                          │
                          ▼
   浏览器打开 http://127.0.0.1:8000/
   点击 Start 启动仿真，记录 ZMQ Port，例如 5555
                          │
                          ▼
┌──────────────────────────────────────────────────────────────┐
│ 终端 2：启动 MOS Adapter                                       │
│   conda activate k2                                           │
│   python -m mos_adapter.runtime.sim_runner \                   │
│     --ip 127.0.0.1 --port 5555 \                              │
│     --color red --player-id 0 --robot-id 1                    │
└──────────────────────────────────────────────────────────────┘
                          │
                          ▼
   MOS Adapter 通过 ZMQ 连接仿真，调用 dbehavior 生成 ActionCommand，
   再经 Python 版 motion_hub 输出 cmd_vel/kick/head_cmd。
```

启动成功后，在 WebView 页面可以观察机器人找球、追球、盘带、射门、回防和守门等行为。下一步主要通过实跑调参验证多机器人角色分配、`AttackRight` 坐标镜像、踢球阈值和守门员危险区阈值。
