# dbehavior + dplanner 迁移模块

将 MOS 原版的决策栈（dbehavior 行为树 + dplanner 运动规划）迁移到 MOS-SIM 仿真环境。

## 架构

```
仿真进程 (motrixsim0508 env)              决策进程 (k2 env)
┌──────────────────────────┐    ZMQ     ┌──────────────────────────────┐
│ multi_robot_sim.py       │◄──────────►│ behavior_agent.py            │
│                          │  state     │                              │
│ set_command(vx,vy,w)     │  ────────→ │ bridge.py: sim状态→感知消息   │
│ state_for_zmq()          │  ←───────  │ dbehavior: 行为树→BodyCommand │
│                          │  cmd_vel   │ dplanner: BodyCommand→速度    │
└──────────────────────────┘            └──────────────────────────────┘
```

- **仿真进程**（`motrixsim0508` conda 环境）：物理仿真 + 策略推理，通过 ZMQ 收发状态和指令
- **决策进程**（`k2` conda 环境）：独立运行，每个机器人一个进程，通过 ZMQ 与仿真通信

## 数据流与单位

```
仿真 (m, rad) ──→ bridge (×100, rad→deg) ──→ VisionInfo (cm, deg)
                                                   │
                                          dbehavior (cm, deg)
                                                   │
                                          BodyCommand (cm, deg)
                                                   │
                                          dplanner (÷100→m, deg→rad 内部)
                                                   │
                                          vel_cmd (m/s, rad/s) → set_command → 仿真
```

- dbehavior 内部全部用 **cm** 和 **度**（同 MOS 原版）
- dplanner 内部全部用 **m** 和 **弧度**（同 motion_hub_communicator.cpp）
- 输出速度单位 **m/s**，直接给仿真

## 文件结构

```
dbehavior/
├── messages.py           # ROS dmsgs 的 dataclass 替代（Vector3等）
├── params.py             # YAML 配置加载（替代 rospy.get_param）
├── dplanner.py           # motion_hub_communicator.cpp → Python
├── bridge.py             # ZMQ sim state → VisionInfo/MotionInfo/GCInfo
├── behavior_agent.py     # 主循环 + 入口（参考 decider SimAgent）
├── behavior_runner.py    # 单机器人 dbehavior 生命周期
├── _ros_compat.py        # rospy/dmsgs 兼容层（仿真无需ROS）
├── config/               # dbehavior YAML 配置
│   ├── constant.yml      #   场地几何、机器人参数
│   ├── debug.yml         #   调试开关
│   ├── move.yml          #   运动参数
│   └── role.yml          #   角色分配、站位
├── config_dplanner/      # dplanner YAML 配置
│   └── motion_comm_params.yaml
├── btree/                # 行为树框架（从 MOS 复制）
├── core/                 # DBlackboard, Role, Skill（已去 ROS）
├── role/                 # 角色实现（striker, defender, goalkeeper 等）
├── skill/                # 技能实现（walk, kick, dribble 等）
├── util/                 # 工具函数
└── test/                 # 测试脚本
```

## 使用方法

### 1. 启动仿真（motrixsim0508 环境）

```bash
conda activate motrixsim0508
cd MOS-SIM
python simulation/motrixsim/app/multi_robot_sim.py --zmq 5555
```

可选参数：
- `--no-webview`：无头模式（不渲染画面）
- `--webview`：启动 Web 可视化
- `--real-time`：实时步进

### 2. 启动决策进程（k2 环境）

每个机器人启动一个进程：

```bash
conda activate k2
cd MOS-SIM

# 红队机器人 0（striker）
python -m dbehavior.behavior_agent --id 0 --color red --port 5555

# 蓝队机器人 0
python -m dbehavior.behavior_agent --id 0 --color blue --port 5555
```

参数：
- `--id`：机器人 ID（同队在 sim 中的编号，从 0 开始）
- `--color`：队伍颜色（`red` 或 `blue`）
- `--port`：ZMQ 端口（默认 5555）
- `--sim-hz`：决策频率 Hz（默认 50，即每 20ms 一帧）

### 3. 配置角色

编辑 `dbehavior/config/role.yml`：

```yaml
dbehavior:
  dynamic_role:
    striker_strategy: fixed-id     # fixed-id / ball-distance / ball-time
    fixed_id_map:
      "0": striker                 # robot 0 → 前锋
      "1": defender                # robot 1 → 后卫
      "2": goalkeeper              # robot 2 → 守门员
```

### 4. 速度范围兼容性

| 轴 | dplanner 输出 | 策略训练范围 | 兼容 |
|----|-------------|------------|------|
| vx | [0.4, 1.5] m/s | [0, 2.0] m/s | ✓ |
| vy | [-1.0, 1.0] m/s | [-0.5, 0.5] m/s | ⚠ 超出部分被 clip |
| wz | [-1.0, 1.0] rad/s | [-1.0, 1.0] rad/s | ✓ |

vy 方向的上限差异不影响稳定性，只是侧向移动略慢于真机。

## 运行测试

```bash
conda activate k2
cd MOS-SIM

# Phase 0: 消息类型和配置
python dbehavior/test/test_0_messages.py

# Phase 1: dplanner 单元测试
python dbehavior/test/test_1_dplanner.py

# Phase 2: 数据桥接（需要仿真运行）
python dbehavior/test/test_2_bridge.py

# Phase 3: dbehavior 行为树
python dbehavior/test/test_3_dbehavior.py

# Phase 4: 串联测试
python dbehavior/test/test_4_integration.py
```

Phase 0/1/3/4 不需要仿真运行，仅测试数据管道和逻辑正确性。
Phase 2 需要仿真提供 ZMQ state。

## 与 decider 的关系

- `decider/` 保留不动，继续可用
- `dbehavior/` 作为替代选项，提供完整的 MOS 行为树 + dplanner
- 两者共用同一套 ZMQ 协议，可以互换
