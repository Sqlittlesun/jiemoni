# Striker 角色与角色切换重构说明

> 本次工作：调试/重写 striker 上层逻辑，基于队友已调好的位置跟踪 skill（`agent.walk_to_pose`）实现 PositionRole 系列角色，并加入简单稳定的角色切换。位置跟踪 skill 本身视为可用，不在本次修改范围内。

## 一、背景：运行机制

- 仿真每帧返回全场状态 `{"robots":[{id,name,x,y,theta,team}...], "ball":{...}}`（见 `simulation/motrixsim/app/multi_robot_sim.py`）。因此**每个机器人进程本地即可拿到全场所有机器人与球的位姿**，角色切换无需中心服务器。
- ZMQ 协议只传 `cmd:[vx, vy, w]`；`interfaces/action.py::do_kick` 在仿真里是**空操作（no-op）**。因此仿真中的"踢球"实质是**对准后向前推球**（仍调用 `agent.kick()` 以兼容实体机）。
- 地图坐标系（与 `vision.py` / `goalkeeper_line.py` 一致）：`X+` 指向对方球门（前），`Y+` 向左，`yaw=0` 朝向对方球门。对方球门中心 `(+L/2, 0)`，本方球门中心 `(-L/2, 0)`。

## 二、原来的问题

### 1. 没有可用的 striker 实现
- 旧的进攻逻辑分散在 `decider/strategy/team_manager.py`（一个**未接线**的中心服务器原型，`StrategyServer` 里收发都是 TODO/mock）和 `logic/strategy_statemachines/attack_state_machine.py`（依赖 `get_players_distance_to_ball`、`publish_command` 等**多机调度接口**，当前 sim 的 `SimAgent` 并未提供，跑不起来）。
- `user_entry.py::game()` 在 `STATE_PLAYING` 时**所有机器人都只跑 goalkeeper 逻辑**，根本没有真正的前锋行为。

### 2. striker 行为本身的三类缺陷
- **撞球**：旧逻辑直接把球的位置当目标点冲过去，机器人会顶着球跑，把球乱拱。
- **站位不准**：没有"球→球门"几何约束，机器人不会先到球后方的攻击位，也不保证面向球门。
- **踢球条件不合理**：缺少"到位 + 朝向误差小 + 球足够近且在正前方"的综合判据，导致乱踢/空踢/在错误朝向上踢。

### 3. 感知层信息不足，无法做角色切换
- `interfaces/vision.py::update_from_sim_state` **只解析本机位姿**，把其它机器人信息丢弃了。单个进程无法知道队友位置，也就无法按"距球最近"分配角色。

## 三、现在修复了什么

### 1. 感知层补全（`decider/interfaces/vision.py`）
- `update_from_sim_state` 新增保存：全场机器人原始列表、本机名（`robot_rp{n}` / `robot_bp{n}`）、**未镜像的原始球坐标**。
- 新增读取方法：`get_robots_raw()`、`get_self_name()`、`get_ball_pos_in_map_raw()`。

### 2. Agent 访问器（`decider/decider.py` 的 `SimAgent`）
- 新增 `get_all_robots()`、`get_self_name()`、`get_ball_pos_in_map_raw()`、`get_team_color()`，供上层角色与切换器使用。

### 3. PositionRole 系列角色（**新建** `decider/logic/policy_statemachines/position_roles.py`）
所有角色只计算目标位姿 `(target_x, target_y, target_theta)`，移动统一委托给 `agent.walk_to_pose(...)`，**不重训步态**。

- `PositionRole`（基类）：场地几何、双方球门中心、球感知、`drive_to`(=walk_to_pose) 封装。
- `StrikerRole`（核心）：
  - **先到球后方攻击位**：攻击位 = 球位置沿"球→对方球门"方向**反向**退 `standoff_m`，从根本上避免把球的位置当目标 → 解决**撞球**。
  - **面向球门**：`target_theta = atan2(goal-ball)`，到位即面向球门，推球方向正确 → 解决**站位不准**。
  - **绕行避撞**：当机器人处在球与球门之间（球门侧）或贴球侧方时，先走一个更宽的绕行 waypoint（`approach_standoff_m`），绕到球后再进攻，避免逼近过程中撞球。
  - **合理的踢球判据**：仅当 `到位(pos_err<pos_tol_m)` + `朝向误差<yaw_tol_deg` + `球距<kick_ball_dist_m` + `球在正前方(b_x>0)` 同时满足才触发；触发后带**迟滞**，连续向前推 `kick_drive_ticks` 帧把球送向球门 → 解决**踢球条件不合理**。
- `ShadowStrikerRole`：在"球→球门"线上比 striker 更靠后 `shadow_standoff_m`，面向球门，随时接替。
- `DefenderRole`：在本方半场固定 x 线上随球横向跟随，面向上半场。

### 4. 角色切换（**新建** `decider/logic/policy_statemachines/role_assigner.py`）
- `RoleAssigner.assign()` 返回**本机**角色：`goalkeeper | striker | shadow_striker | defender`。
- 规则（距球最近原则，简单稳定可测）：
  1. 固定球员号（默认 `0`，即 K1）恒为 **goalkeeper**；
  2. 其余队友中**距球最近**者为 **striker**；
  3. 次近者为 **shadow_striker**，再之后为 **defender**。
- 距离在**原始仿真坐标系**计算（镜像不变），红蓝两队对分配结果一致；拿不到球或识别不到自身时回退到上一次结果，避免抖动。

### 5. 接线与分派（`decider/user_entry.py`）
- `init()`：实例化 `StrikerRole / ShadowStrikerRole / DefenderRole / RoleAssigner`，并注册到 `state_machine_runners`。
- `game()` 的 `STATE_PLAYING`：先 `role_assigner.assign()` 再分派到对应角色；`READY/SET/FINISHED` 行为保持不变。

### 6. 可调参数（`decider/config.yaml`，新增三块）
```yaml
roles:
  goalkeeper_player_num: 0      # K1 固定为守门员（队内球员号）
striker:
  standoff_m: 0.35              # 攻击位离球距离
  approach_standoff_m: 0.6      # 绕行半径
  pos_tol_m: 0.15               # 到位容差
  yaw_tol_deg: 12.0             # 踢球朝向容差
  kick_ball_dist_m: 0.45        # 允许踢球的球距阈值
  kick_drive_vel: 0.8           # 推球前冲速度（归一化）
  kick_drive_ticks: 12          # 推球持续帧数
  behind_margin_m: 0.05         # 判定"在球后方"的余量
  goal_bias_y: 0.0              # 球门瞄准横向偏置
support:
  shadow_standoff_m: 1.5        # 影锋落后球的距离
  defender_line_x_frac: -0.3    # 后卫站位 x（占半场比例，负=本方半场）
  defender_y_track_gain: 0.5    # 后卫横向跟球增益
```

## 四、验证

- 全部改动文件无 lint 错误，`py_compile` 通过。
- 角色切换单测：`rp0 → goalkeeper`、距球最近 `rp1 → striker`、`rp2 → shadow_striker`。
- striker 几何单测：球后方 → 攻击位 `(-0.35, 0)` 朝向球门 `0°`；机器人在球门侧 → 自动 `detour` 绕行。

## 五、改动文件清单

| 文件 | 改动 |
|---|---|
| `decider/interfaces/vision.py` | 保存全场机器人/本机名/原始球坐标 + 三个读取方法 |
| `decider/decider.py` | `SimAgent` 新增 4 个世界状态访问器 |
| `decider/logic/policy_statemachines/position_roles.py` | **新建**：PositionRole / Striker / ShadowStriker / Defender |
| `decider/logic/policy_statemachines/role_assigner.py` | **新建**：距球最近的角色切换 |
| `decider/config.yaml` | 新增 `roles` / `striker` / `support` 参数块 |
| `decider/user_entry.py` | 初始化角色与切换器，重写 `game()` 的 PLAYING 分支 |

## 五点五、仿真联调中发现并修复的问题

完整 3v3 仿真实跑（motrixsim 服务端 + 3 个 decider）中暴露并修复了以下问题：

1. **守门员角色分派错误（崩溃）**：`game()` 里 `role=="goalkeeper"` 时若按 `state_machine_runners["goalkeeper"]` 取 runner，会拿到旧的 FSM `GoalkeeperStateMachine`，它调用了 `SimAgent` 不存在的 `get_angle_to_our_goal` / `get_distance_to_our_goal`，导致每帧抛 `AttributeError`。已改为在 `game()` 中直接调用可用的 `goalkeeper_line_role.run()`（striker / shadow_striker / defender 同样直接调用对应角色对象）。

2. **striker 到位后不踢球**：位置跟踪 skill 的偏航死区是 20°（`config.yaml::velocity_planner.deadband_yaw=0.3491`，"小角速度步态转不动，跳过微调"），而 `walk_to_pose` 的到达判定要求 yaw<11.5°，再叠加原来的踢球门槛依赖 `walk_to_pose` 返回的 `arrived`——三者无法同时满足，机器人停在距球 ~0.08m、朝向偏 ~18° 处死等。已改为：到达攻击位后用 `agent.turn_to_yaw_deg()` 原地把朝向对准（直接发 `cmd_vel`，绕过 planner 死区），并改用自测的 `pos_err / yaw_err` 作为踢球门槛，不再依赖 `walk_to_pose` 的返回值。实跑可稳定将朝向收敛到 ~4°、球距 ~0.2m 时触发推球。

3. **场地尺寸不一致**：`simulation/motrixsim/assets/config/match_config.json` 的场地是 9×6（S 级），而 decider `config.yaml` 原为 `league: "M"`（14×9），导致 striker 把对方球门算在 +7 而非 +4.5。已将 `league` 改为 `"S"`（守门员用固定圆心 -4.0，不受影响）。

4. **缺失隐性依赖 matplotlib**：`logic/sub_statemachines/dribble.py` 顶部 `import matplotlib.pyplot`，但未写进 `decider/requirements.txt`，导致 decider 启动即 `ModuleNotFoundError`。已加入 `decider/requirements.txt`。

### 实跑验证（headless, --team-size 3 --use-referee --policy-device cpu）
- 角色切换正确：`rp0(K1)→goalkeeper`、距球最近 `rp2→striker`、`rp1→shadow_striker`，全程无报错。
- striker 阶段流转：`approach`（球后方攻击位，不撞球）→ `detour`（挡在球门侧时绕行）→ `align`（原地对准，~28°→4.1°）→ `KICK trigger`（球距 0.22m）→ `KICK drive`（连续推球）。
- 球被稳定推向对方球门：x 由 ~0 → 1.44 → 1.78 → 2.29。
- 守门员在守门圈上随球 hold。

## 六、已知事项 / 后续

- `STATE_READY` 仍沿用原逻辑（所有机器人去守门员站位圈），多机时可能聚集；如需可改为按角色分散站位。
- 仿真 `kick()` 为 no-op，进球依赖"前冲推球"，因此 `kick_drive_vel / kick_drive_ticks` 是影响射门效果的主要参数。
- 队友的位置跟踪 skill（`walk_to_pose` / `VelocityPlanner`）本次未改动，参数见 `config.yaml::velocity_planner`。
