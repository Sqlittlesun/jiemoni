# MOS-SIM-512 启动步骤

本项目运行时分为两端：

- **仿真端（Sim）**：运行 `simulation/motrixsim`，负责物理仿真、ZMQ 服务和 WebView 画面。
- **决策端（Decider）**：运行 `decider/decider.py`，以客户端方式连接仿真端并控制指定机器人。

当前版本已经将 `decider/user_entry.py` 替换为 WSH/dbehavior 风格的仿真适配决策。启动方式不需要改成 ROS，也不需要启动 `MOS-dev0602-wsh-gc` 的 ROS 节点；继续按本项目原有 ZMQ 仿真流程启动即可。

## 目录

- [一、环境准备](#一环境准备)
- [二、启动 Sim Manager（推荐）](#二启动-sim-manager推荐)
- [三、启动 Decider 决策端](#三启动-decider-决策端)
- [四、纯命令行启动仿真](#四纯命令行启动仿真)
- [五、多机器人启动建议](#五多机器人启动建议)
- [六、常见问题](#六常见问题)
- [七、启动流程总览](#七启动流程总览)

## 一、环境准备

建议分别准备仿真端和决策端环境：

| 环境名 | Python 版本 | 用途 |
|---|---|---|
| `motrixsim0508` | 3.12 | 运行 `simulation/motrixsim` 和 Sim Manager |
| `k2` | 3.8 | 运行 Decider 决策端 |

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
5. 将 `ZMQ Port` 用到 Decider 启动命令的 `--port` 参数中。

## 三、启动 Decider 决策端

打开新的终端，在项目根目录执行：

```bash
conda activate k2

# 红队 0 号，--port 替换为 Sim Manager 显示的 ZMQ 端口
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color red --id 0
```

常用示例：

```bash
# 红队
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color red --id 0
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color red --id 1
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color red --id 2

# 蓝队
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color blue --id 0
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color blue --id 1
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color blue --id 2
```

主要参数：

| 参数 | 说明 |
|---|---|
| `--simulation` | 使用仿真模式 |
| `--ip` | 仿真端所在主机 IP，同机一般是 `127.0.0.1` |
| `--port` | 仿真端 ZMQ 端口，通常从 Sim Manager 页面复制 |
| `--color` | 队伍颜色，`red` 或 `blue` |
| `--id` | 队内机器人编号，通常为 `0..6` |

蓝队会在决策层做镜像坐标处理，因此红蓝两队共用同一套 `decider/user_entry.py` 策略。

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

启动后回到项目根目录，再按第三节启动 Decider。

## 五、多机器人启动建议

每个机器人需要一个 Decider 进程。多机器人测试时，建议先打开多个终端分别启动，便于观察单个机器人的日志：

```bash
# 终端 A
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color red --id 0

# 终端 B
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color red --id 1

# 终端 C
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color red --id 2
```

当前动态角色分配规则：

| 同队数量 | 角色 |
|---|---|
| 1 台 | `striker` |
| 2 台 | `striker` + `defender` |
| 3 台 | `striker` + `defender` + `goalkeeper` |
| 4 台及以上 | `striker` + `shadow_striker` + `defender` + `goalkeeper` |

前锋会按离球距离、面向球代价、面向球门代价综合评分动态选择。其余机器人按场上位置分配支援、防守和守门角色。

固定 Robot ID 映射：

- `0..6 -> robot_rp0..robot_rp6`（红队）
- `7..13 -> robot_bp0..robot_bp6`（蓝队）

## 六、常见问题

### 6.1 Decider 连不上仿真

先确认：

- 仿真端已经启动。
- `--ip` 是仿真端所在机器的 IP。
- `--port` 与 Sim Manager 显示的 ZMQ 端口一致。
- 防火墙没有拦截该端口。

### 6.2 清理残留 Decider 进程

```bash
ps -ef | grep decider.py | grep -v grep
pkill -f decider.py
```

### 6.3 清理残留仿真进程

- 在 Sim Manager 页面点击 `Stop PID` 或 `Stop External`。
- 或者根据 PID 手动 `kill`。

### 6.4 Windows 用户

建议通过 WSL2 或 Linux 服务器运行。单独启动 Decider 时，可在 PowerShell 中把 `python3` 改成 `python`：

```powershell
conda activate k2
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color red --id 0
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
│ 终端 2：启动 Decider                                           │
│   conda activate k2                                           │
│   python decider/decider.py \                                 │
│     --simulation --ip 127.0.0.1 --port 5555 \                 │
│     --color red --id 0                                        │
└──────────────────────────────────────────────────────────────┘
                          │
                          ▼
   Decider 通过 ZMQ 连接仿真，并按 decider/user_entry.py 中
   WSH/dbehavior 风格策略驱动机器人行动。
```

启动成功后，在 WebView 页面可以观察机器人找球、追球、盘带、射门、回防和守门等行为。下一步主要通过实跑调参验证多机器人角色分配、蓝队镜像坐标、踢球阈值和守门员危险区阈值。
