# MOS-SIM-512 机器人足球仿真项目

`MOS-SIM-512` 是一个基于 ZMQ 通信的机器人足球仿真与决策项目。当前交付版本已经完成决策端替换：`decider/user_entry.py` 不再是旧的单机器人测试逻辑，而是改为参考 `MOS-dev0602-wsh-gc` / `dbehavior` 思路实现的 ROS-free 仿真适配决策。

启动方式仍沿用本项目原有流程：先启动仿真端，再用 `decider/decider.py --simulation` 启动一个或多个机器人决策端。详细步骤见 [`README-启动步骤.md`](./README-启动步骤.md)。

## 目录

- [一、项目概述](#一项目概述)
- [二、模块组成](#二模块组成)
- [三、当前决策状态](#三当前决策状态)
- [四、技术架构](#四技术架构)
- [五、策略开发入口](#五策略开发入口)
- [六、Decider API](#六decider-api)
- [七、配置与验证](#七配置与验证)

## 一、项目概述

项目分为两端：

- **仿真端（Simulation）**：基于 `simulation/motrixsim` 运行物理仿真，并通过 Sim Manager / WebView 管理和查看仿真画面。
- **决策端（Decider）**：以客户端方式连接仿真 ZMQ 服务，读取球、机器人、比赛状态并输出速度、踢球等控制指令。

当前决策端保留 `MOS-SIM-512` 的 ZMQ 仿真运行时，没有把 `MOS-dev0602-wsh-gc` 的 ROS 工程直接搬入本项目。新策略只移植其核心战术思想，因此不需要 `rospy`、`dmsgs`、ROS topic 或 ROS 参数服务器即可运行仿真。

## 二、模块组成

```text
MOS-SIM-512/
├── decider/
│   ├── decider.py                 # 决策端入口，负责仿真连接和主循环
│   ├── user_entry.py              # 当前 WSH/dbehavior 风格策略入口
│   ├── config.yaml                # 决策端配置
│   ├── interfaces/                # 感知、动作、比赛控制接口
│   ├── logic/                     # 原有基础动作 / 战术 / 策略状态机
│   └── scripts/                   # 辅助脚本
├── simulation/
│   ├── motrixsim/                 # 当前主要仿真环境和 Sim Manager
│   ├── labbridge/                 # WebView / Bridge / 管理相关模块
│   └── isaac_sim/                 # 旧版 Isaac Sim 相关实现
├── README-启动步骤.md
└── DECISION_MIGRATION_STATUS.md   # 本次决策替换说明
```

## 三、当前决策状态

### 3.1 已替换决策入口

当前主要策略在 `decider/user_entry.py` 中实现，包含：

- 动态角色分配
- 前锋 `striker`
- 影子前锋 `shadow_striker`
- 后卫 `defender`
- 守门员 `goalkeeper`
- 找球、追球、盘带、射门、回位等基础动作生成

`decider/decider.py` 已保存最新仿真状态到 `agent._sim_state`，供 `user_entry.py` 读取同队机器人列表并进行动态角色分配。

### 3.2 动态角色分配

按同队机器人数量分配角色：

| 同队数量 | 角色分配 |
|---|---|
| 1 台 | `striker` |
| 2 台 | `striker` + `defender` |
| 3 台 | `striker` + `defender` + `goalkeeper` |
| 4 台及以上 | `striker` + `shadow_striker` + `defender` + `goalkeeper` |

前锋选择参考 `ball-time` 思路，综合考虑机器人到球距离、面向球代价和面向球门代价，评分最低者成为 `striker`。

### 3.3 各角色行为

- `striker`：看不到球时找球，看到球后追球、盘带，并在距离和朝向满足条件时触发 `kick`。
- `shadow_striker`：根据球位置移动到辅助接应点，并尽量与前锋保持横向距离。
- `defender`：默认回防到己方半场，球进入己方半场或自己更近时参与处理球。
- `goalkeeper`：默认站在己方球门前，根据球横向位置移动，危险区域主动出击并近距离解围。

## 四、技术架构

### 4.1 ZMQ 通信

仿真环境是服务端，决策端是客户端。每个 Decider 进程以 `--color` 和 `--id` 标识要控制的机器人。

单机器人启动示例：

```bash
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color red --id 0
```

蓝队示例：

```bash
python decider/decider.py --simulation --ip 127.0.0.1 --port 5555 --color blue --id 0
```

### 4.2 坐标与队伍适配

项目使用统一策略代码控制红蓝两队。蓝队在仿真状态进入决策层时会做镜像处理，使角色分配、进攻方向和防守逻辑可以复用。

固定 Robot ID 映射：

- `0..6 -> robot_rp0..robot_rp6`（红队）
- `7..13 -> robot_bp0..robot_bp6`（蓝队）

未启用的机器人会被忽略。

## 五、策略开发入口

开发或调参时主要关注 `decider/user_entry.py`：

```python
def init(agent):
    agent.wsh_decision = WSHDecision(agent)


def loop(agent):
    agent.wsh_decision.step()
```

如果要继续沿用原有状态机能力，可参考：

- 基础动作：`decider/logic/sub_statemachines/`
- 战术组合：`decider/logic/strategy_statemachines/`
- 策略角色：`decider/logic/policy_statemachines/`

## 六、Decider API

常用感知接口：

| 方法 | 说明 |
|---|---|
| `agent.get_ball_pos()` | 获取球在机器人坐标系中的位置，未看到球时返回 `[None, None]` |
| `agent.get_ball_distance()` | 获取机器人到球距离 |
| `agent.get_ball_angle()` | 获取球相对机器人正前方的角度 |
| `agent.get_if_ball()` | 判断当前是否看到球 |
| `agent.get_self_pos()` | 获取机器人在地图坐标系中的位置 |
| `agent.get_self_yaw()` | 获取机器人在地图坐标系中的朝向 |

常用动作接口：

| 方法 | 说明 |
|---|---|
| `agent.cmd_vel(vx, vy, vtheta)` | 发送机器人坐标系速度控制 |
| `agent.stop()` | 停止运动 |
| `agent.kick()` | 执行踢球 |
| `agent.move_head(pitch, yaw)` | 控制头部 / 云台角度 |

## 七、配置与验证

常用配置文件：

- `decider/config.yaml`：默认队伍颜色、机器人 ID、速度、场地尺寸、踢球和基础状态机参数。
- `simulation/motrixsim/assets/config/match_config.json`：仿真场地、队伍、机器人等配置。

本次决策替换已完成基础检查：

```bash
python3 -m py_compile decider/user_entry.py decider/decider.py
```

当前结论：决策入口已替换，仿真启动方式保持不变，下一步需要通过实跑仿真继续调参，重点观察多机器人角色分配、蓝队镜像坐标、踢球阈值和守门员危险区阈值。
