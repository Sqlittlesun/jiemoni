# mos_adapter 架构与使用文档

## 1. 概览：mos_adapter 是什么？

`mos_adapter` 是 MOS 真实机器人代码与 MOS-SIM-PRACTICE 仿真之间的 **无 ROS 桥接层**。它负责：

1. 将 MotrixSim ZMQ 仿真状态转换为 MOS 格式的消息（`VisionInfo` 等）
2. 施加感知控制：可见性、噪声、丢包、障碍物
3. 加载并驱动 MOS dbehavior 决策树（不需要启动 ROS）
4. 将 MOS 决策输出转换为仿真器速度命令

**一句话**：mos_adapter 让你在不依赖 ROS 的仿真环境里跑真实机器人的策略代码。

### 目录结构

```
mos_adapter/
  compat/          ROS-free 兼容层（替代 rospy、dmsgs 等）
    messages.py    MOS 消息类型定义（VisionInfo, ActionCommand, BodyCommand 等）
    ros_shim.py    ROS API 的桩实现
  sim/             仿真 ↔ MOS 转换层
    state_adapter.py     仿真 ZMQ 状态 → MOS 消息（坐标系变换、感知建模）
    perception_model.py  视觉感知模拟（噪声、FOV、丢包）
    command_response.py  速度命令成形（死区、增益）
    motion_feedback.py   颈部运动反馈
  planner/         运动规划器（dplanner 的 Python 移植）
    motion_hub.py         反振荡运球控制器（当前主力）
    motion_hub_legacy.py  旧版运球控制器（保留对照）
  runtime/         单帧运行时
    sim_runner.py         仿真运行主入口
    dbehavior_runtime.py  MOS dbehavior 策略步进器
    params.py             MOS 参数加载
  tests/           不依赖仿真器的 checkpoint 测试
  docs/            文档
```

完整项目还包含：
- `dbehavior/` — MOS 策略源码镜像（GCDynamic 等行为类）
- `decider/` — 旧版决策栈
- `simulation/` — 仿真配置（场景、队伍）
- `ext/` — 外部依赖（striker-drx 等）

---

## 2. 数据流架构

```
MotrixSim (ZMQ)
   │  {"robots":[...], "ball":{...}, "gamecontroller":{...}}
   ▼
StateAdapter.build_frame()
   │  坐标系变换 (red/blue, attack_left/right)
   │  计算 ball_field (机器人局部坐标)
   │  提取障碍物 (其他机器人)
   │  PerceptionModel: 噪声、FOV、丢包
   ▼
AdapterFrame { vision, motion, gc, team, planner }
   │
   ▼
DBehaviorRuntime.step(frame)
   │  加载 MOS dbehavior (GCDynamic 等)
   │  更新 blackboard
   │  驱动行为树 → 产生 ActionCommand
   ▼
ActionCommand { bodyCmd: {x, y, t, gait_type, power}, headCmd }
   │
   ▼
MotionHubPlanner.step(vision, action)
   │  根据 gait_type 选择控制模式
   │  gait_type=0: CROUCH (不动)
   │  gait_type=1: WALK_POS (走到目标点)
   │  gait_type=2: KICK_BALL (踢球)
   │  gait_type=3: DRIBBLE (运球) ← 核心
   │  gait_type=4: TURN (原地转身)
   ▼
PlannerOutput { cmd_vel:(vx,vy,wz), joy, kick, ... }
   │
   ▼
CommandResponseModel.apply(cmd_vel)
   │  速度死区、增益、限幅
   ▼
仿真器执行速度命令 → 物理更新 → 下一帧
```

### 关键单位约定

| 量 | 消息接口 (MOS) | 内部计算 (motion_hub) |
|----|---------------|----------------------|
| 位置 | cm | m |
| 角度 | deg | rad |
| 速度 | m/s, rad/s | m/s, rad/s |

`StateAdapter` 将仿真器数据 (m) 转换为 MOS 消息 (cm, deg)，`motion_hub` 再转回 m, rad 做内部计算。

---

## 3. 使用方法

### 3.1 环境准备

k2环境参考项目根目录下的`README-启动步骤.md`文件

```bash
conda activate k2
# 确保仿真器 (MotrixSim) 已在 127.0.0.1:5555 运行
```

### 3.2 启动 sim_runner

```bash
conda run --no-capture-output -n k2 python -m mos_adapter.runtime.sim_runner \
    --ip 127.0.0.1 --port 5555 \
    --color blue --player-id 0 --robot-id 1 \
    --rate-hz 10 --timeout-ms 3000 \
    --diag-interval-sec 0.5 --quiet-mos-logs \
    --sim-yaw-deadband 0.0
```

### 3.3 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `--color` | red | 队伍颜色 (red/blue) |
| `--player-id` | 0 | 球员编号 (0-based) |
| `--robot-id` | player_id+1 | MOS 机器人编号 (1-based) |
| `--rate-hz` | 50 | 控制频率 (Hz)，建议 10 |
| `--motion-hub` | sim | 运动控制器: `sim` 或 `legacy` |
| `--sim-yaw-deadband` | 0.0 | yaw 死区 (rad/s)，建议 0.0 |
| `--diag-interval-sec` | 0.0 | 诊断输出间隔 (秒) |
| `--quiet-mos-logs` | off | 抑制 MOS 日志 |
| `--behavior-class` | GCDynamic | MOS 行为类 |
| `--role-param` | striker | 角色参数 |

### 3.4 Debug 模式

> 注意：若要开启Debug模式，则需将motion_hub_new.py的内容替换到motion_hub.py上；若不开启Debug模式，则下文指令里面需去掉末端` | grep '\[MH\]'`

设置环境变量 `MH_DEBUG=1` 来启�� motion_hub 的详细调试输出：

```bash
MH_DEBUG=1 conda run --no-capture-output -n k2 python -m mos_adapter.runtime.sim_runner \
    ... 2>&1 | grep '\[MH\]'
```

`grep '\[MH\]'` 过滤掉 sim_runner 自身的 diagnostic 输出，只留下 motion_hub 的调试信息。

**输出格式**：

```
[MH] ━━━ step=45 gait=3 ━━━
[MH]   ball_field=(0.573,-0.631) dist=0.852 robot_yaw=-0.089rad(-5.1°) target_yaw=-0.005rad power=1.00 pushing=False
[MH]   push_window(hyst=enter): bx_err=0.333≤0.1? by_err=0.631≤0.07? → False
[MH]   → SETTLE: ball_dist=0.852 yaw_err=0.478rad(27.4°)
[MH]     SETTLE detail: yaw_priority=False ...
[MH]   phase=SETTLE(2) desired_vel=(0.019,-0.160,0.134) final_vel=(0.019,-0.160,0.134)
```

| 行 | 含义 |
|----|------|
| `ball_field=` | 球在机器人局部坐标 (bx, by)，朝向、目标朝向、power |
| `push_window(hyst=enter/exit)` | 迟滞检查，bx_err/by_err vs 进入/退出阈值 |
| `→ SETTLE / APPROACH / PUSH / RECOVER` | 选中相位和选中原因 |
| `SETTLE detail:` / `PUSH detail:` | 阶段内部分解（增益、缩放、分量等） |
| `desired_vel vs final_vel` | 期望速度 vs slew rate 平滑后的最终速度 |

---

## 4. motion_hub 运球控制器设计

> **注意**：为了降低yaw方向的振荡，`mos_adapter/sim/command_response.py`下，`CommandResponseModel`的`_shape_yaw()`方法中，使用了yaw方向的死区+缩放来进行处理。在后续调整motion_hub踢球动作代码时，可以考虑结合这部分调试

> 此设计为motion_hub_new.py的设计，在实际测试中发现仍存在问题。故需批判性看待此节内容

### 4.1 背景：为什么 legacy 会振荡？

`motion_hub_legacy.py` 的 Phase 3 (face_goal) 中 vy 和 wz 互为函数：

```
vy = ±vy_mag          (根据 face_goal_error 符号)
wz = -vy / constant   (wz 依赖 vy)
```

vy 的切换立即影响 wz，wz 改变 face_goal_error，又切换 vy 符号……形成**正反馈振荡回路**。加上 large_vy/small_vy 的 hysteresis 增益切换，导致不连续的动力系统，极易在相位边界产生**极限环 (limit cycle)**。

### 4.2 反振荡五原则

1. **序贯目标** — 一次只完成一个目标。RECOVER → APPROACH → SETTLE → PUSH，严格按序流转。避免「同时追两只兔子」导致的耦合振荡。

2. **过阻尼控制** — 所有增益故意取低值，保证每轴响应无超调。不使用 hysteresis 切换增益（legacy 的 large_vy / small_vy），所有阶段增益是固定常数。

3. **前馈主导的推球** — PUSH 阶段前向速度 vx 完全由 power 参数前馈决定：`vx = vx_min + (vx_max - vx_min) × power`。不做反馈修正。vy/wz 只用小增益做微调。这样 PUSH 阶段的动力学是开环主导的，不会自激振荡。

4. **相变迟滞 (hysteresis)** — 进入 PUSH 用紧窗口（`|bx-0.24|<0.10, |by|<0.07`），退出 PUSH 用松窗口（`|bx-0.24|<0.16, |by|<0.14`）。进出条件不同，防止球在阈值附近时 robot 一推一停的边界振荡。

5. **解耦 vy/wz** — PUSH 阶段 vy 和 wz 各自独立计算：
   ```
   vy      = kp_lateral × by              (纯侧向误差 P 控制)
   wz_ball = kp_ball × atan2(by, bx)      (球偏移导致的旋转修正)
   wz_goal = kp_goal × yaw_error          (目标方向导致的旋转修正)
   wz      = clamp(wz_ball + wz_goal)
   ```
   vy 不依赖 wz，wz 不依赖 vy。消除 legacy code 中 vy↔wz 的正反馈回路。

额外保护：所有输出经过 slew rate 限制（`_smooth_cmd`），vy 和 wz 在符号变化时强制先过零（`cross_zero=True`），避免 flip-flop 振荡。

### 4.3 相位状态机

```
RECOVER (0)   ← 球在身后 (bx < -0.02)
  │  bx >= -0.02
  ▼
[大偏航差? abs(yaw_error) > 1.0 rad (~57°) → SETTLE 优先旋转]
  │  abs(yaw_error) ≤ 1.0 rad
  ▼
APPROACH (1)  ← 球距 >0.58m (进入) / >0.52m (退出, 迟滞)
  │  ball_dist ≤ 0.52 (松条件)
  ▼
SETTLE (2)    ← 球近但未进入推球窗口
  │  球进入 PUSH 窗口（紧条件）
  ▼
PUSH (3)      ← 前馈推球
  │  球离开 PUSH 窗口（松条件, 迟滞）
  ▼
SETTLE 或 APPROACH
```

每个相位的功能：

| 相位 | 条件 | 动作 |
|------|------|------|
| RECOVER | bx < -0.02（球在身后） | 后退 + 转向球，把球找回前方 |
| SETTLE (yaw_priority) | abs(yaw_error) > 1.0 rad | vx=0 原地旋转到大致朝向，不前进 |
| APPROACH | ball_dist 大 | 向球前进 + 粗调侧向/朝向 (较大增益) |
| SETTLE | ball_dist 小但不在推球窗口 | 微调 (小增益)，允许后退拉距离 |
| PUSH | 球在推球窗口内 | 前馈 vx + 微量 vy/wz 修正 |

### 4.4 SETTLE 偏航优先模式

SETTLE 根据偏航误差大小分两档：

- **大偏航差** (`|yaw_error| > 0.25 rad ≈ 14°`)：
  - `vx = 0`（完全停止前移，专注旋转）
  - `vy_scale = 0.25`（压低侧移）
  - `wz_max = 0.55`（允许快速旋转）

- **小偏航差** (`|yaw_error| ≤ 0.25 rad`)：
  - 低增益精细微调
  - **允许负 vx**（当 bx > target_bx 时后退拉距离）

### 4.5 PUSH 前馈细节

```
forward = 0.52 + (0.78 - 0.52) × power    # power: 0→0.52 m/s, 1→0.78 m/s
vy      = clamp(0.35 × by, -0.08, 0.08)    # 微弱侧向修正
wz_ball = clamp(0.30 × atan2(by, bx), ±0.10)  # 保持球在前方
wz_goal = clamp(0.25 × (target_yaw - robot_yaw), ±0.22)  # 朝向推球方向
wz      = clamp(wz_ball + wz_goal, ±0.22)  # 合成旋转
```

### 4.6 调试中遇到的问题和修复记录

| # | 问题 | 症状 | 修复 |
|---|------|------|------|
| 1 | RECOVER `\|by\|>0.5` 误触发 | 球在前方远处偏侧时后退，步进 0.04 m/s 够不到球 | 去掉 `\|by\|` 条件，仅 bx<-0.02 触发 |
| 2 | APPROACH vx 用 bx_error 而非总距 | bx 已达 target 但球侧向远 → vx=0 纯侧移太慢 | vx 改用 `ball_dist - target_bx` |
| 3 | SETTLE l 大偏航差 wz 太小 | yaw 差 59° 却只给 wz=0.18，转不动 | `yaw_priority` 阈值 0.5→0.25 rad，wz→0.55 |
| 4 | SETTLE bx 过远仍前进 | vx>0 越推越远，卡死 | 非 priority 模式允许负 vx（后退） |
| 5 | APPROACH↔SETTLE 边界振荡 | ball_dist~0.55 反复跳变 | 迟滞：进 0.58m / 出 0.52m |
| 6 | 初始偏航差 80°+ 直接 APPROACH | 高速冲球同时慢转，靠近后仍需大量转 | `abs(yaw_error)>1.0 rad` 强制 SETTLE yaw_priority，vx=0 原地转 |

---

## 5. 运行测试

> 一般不需要人工运行这些测试文件，直接运行决策主程序即可

```bash
# 核心测试：motion_hub 各模式的输出契约
python -m mos_adapter.tests.checkpoint_motion_hub_modes

# 其他 checkpoint 测试
python -m mos_adapter.tests.checkpoint_command_response
python -m mos_adapter.tests.checkpoint_0_2
python -m mos_adapter.tests.checkpoint_sim_runner
```

---

## 6. 坐标系说明

仿真器 (MotrixSim) 和 MOS 使用不同的坐标系：

- **MotrixSim**: 红队从上方边线出发，蓝队从下方边线出发
- **MOS 框架**: 红队右侧攻击 / 蓝队左侧攻击（或反向），经 `StateAdapter` 做坐标变换
- **motion_hub**: 接收 MOS 坐标系的 `ball_field`（机器人局部坐标），bx=前方距离，by=侧向偏移（正=左，负=右），单位 m
- **action_global[2]**: 期望推球方向，全局 yaw (rad)，0 指向对方球门方向
