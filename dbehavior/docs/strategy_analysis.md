# 防守方策略分析与改进记录

> 本文档记录对己方 Defender（后卫）和 GoalKeeper（守门员）行动策略的分析，
> 以及 2026-05-22 所做的代码修改。

---

## 通用背景

- **定位误差**：真实场景下每台机器人的坐标定位存在几十厘米的误差。
- **场地尺寸**：900cm × 600cm（来自 `config/constant.yml`）。
- **球门尺寸**：宽 260cm，深 60cm，球门区宽 300cm、纵深 20cm。

---

## 一、守门员（GoalKeeper / goal_keeper.py）

### 1.1 扑救节点（SaveBall）—— 已恢复

**问题**：`SaveBall` 节点在行为树中被注释掉，守门员不会扑救，任何射向边角的球都会直接得分。
`SaveBall` 本身阈值写死为 2000cm（远超场地宽度），导致实际上永远不会触发左/右侧扑。

**修改**：
- 解除 `SaveBall` 节点的注释，将其置于守门员行为树最高优先级（`BallSeen()` 内第一分支）。
- 将扑救阈值从 2000cm 修正为 **80cm**。当预测球的拦截点距守门员中心超过 80cm 时，
  执行侧扑（`goalie_left()` / `goalie_right()`），否则做中央扑救（`goalie_mid()`）。

**剩余风险**：
- `SaveBall` 的拦截点预测使用线性模型（恒定速度），未考虑草坪减速。
  实际拦截点可能有偏差，需要实测调参。
- `BallInDanger` 的减速参数 `adv_acc = 70cm/s²` 和反应时间 `reac_time = 2.0s`
  也需要实测验证。

### 1.2 横向跟球 —— 新增

**问题**：守门员固定在球门中央（y=0），不会根据球的横向位置做横向移动，
导致对手射向边角时守门员与球之间角度过大，扑救难度大幅增加。

**修改**：在 `GoalKeeperGoHome` 中新增横向跟球逻辑：

```
守门员横向位移 = ball_global.y × 0.4（限幅 ±50cm）
  ↓
强平滑滤波（低通滤波，系数 0.93）
  ↓
home_pos.y 每帧更新
```

**保守设计**（针对几十厘米的定位噪声）：
- **死区**：`|ball.y| < 30cm` 时横向目标归零，防止球在中路时守门员无谓晃动。
- **强平滑**：滤波系数 0.93，有效时间常数约 13 帧（~0.4s @ 30fps），
  对噪声有强抑制作用，但守门员的横向大范围移动会偏慢。
- **限幅 ±50cm**：守门员不会移动到球门柱外侧（球门宽 260cm → 单侧 ±130cm，
  留 80cm 安全余量）。
- **y_tol** 从 15 放宽至 30，避免因目标微动导致守门员无法进入"已到位"状态。

### 1.3 解围方向 —— 修改

**问题**：`GoalKeeperBrain` 将出球目标设为 `(0, ±400)`，即横向出球。
这会把球踢向边线而非向前清理，容易把球留在危险区域。

**修改**：

| 球位置 | 原目标（横向） | 新目标（向前解围） |
|---------|----------------|-------------------|
| y > 75  | (0, 400) | (300, 250) |
| y < -75 | (0, -400) | (300, -250) |

新目标为向前上方 45° 方向出球，将球清理出球门危险区域。

### 1.4 出击区域 —— 暂不修改，已标注 TODO

**现状**：`BallInGoalieAttackZone` 的出击区域为 `attack_margin(50,130) + extra(150,75) = (200,205)`，
即距球门线约 2m、距中线约 2m 范围内的球都会触发守门员出击。

**理由**：用户反馈此数值可能在实战中兼容性较好，决定先观察，不上限修改。
已在 `BallInGoalieAttackZone.condition()` 添加 TODO。

### 1.5 头部扫描速度 —— 优化

**问题**：`GoalKeeperScan` 扫描步长 5°，共 62 个注视点，
完整扫场周期偏长（约 5-10s），期间守门员对场上动态基本"失明"。

**修改**：扫描步长从 5° 改为 **10°**，注视点从 62 个减为 32 个，
扫场时间缩短约一半。

| 参数 | 修改前 | 修改后 |
|------|--------|--------|
| 步长 | 5° | 10° |
| 注视点数 | 62 | 32 |
| 水平范围 | -75° ~ 75° | 不变 |
| 俯仰层数 | 2（15°, 45°） | 不变 |

---

## 二、后卫（Defender / defender.py）

### 2.1 默认前压位置 —— 暂不修改，已标注 TODO

**问题**：`DefenderBrain` 中，当球在对方半场或不可见时，
后卫的目标设为 `(±550, 0)`，即对方半场中央。

以"攻右"（`attack_right = True`）为例：
- 我方球门在 x ≈ -450，对方球门在 x ≈ +450。
- 后卫默认目标 x=550，这已经超过了对方球门线（x=450），
  相当于后卫直接压到了对方球门后面。
- 一旦对方断球反击，从 x=550 回防到 x=-450 需要穿越 10m 的场地，
  后卫完全来不及补位，中场和后场之间出现大片真空地带。

**建议的值**：改为 `(±350~400, 0)`，使后卫保持在本方半场靠近中线位置，
既能支援进攻，又能快速回防。

**当前状态**：已在 `DefenderBrain.execute()` 添加 TODO，
待后续观察实战效果后再决定是否修改。

### 2.2 对方球员盯防 —— 暂不实现，已标注 TODO

**问题**：当前后卫仅根据球的位置做反应（球在哪里，后卫移动到球与我方球门之间的连线上）。
不会主动盯防对方前锋，无法预判和拦截传球线路。

**理想策略**：
- 利用队友视觉信息（`team_ball_seen`）或通信机制获取对方机器人位置。
- 当球在对方半场时，让后卫站位在对方最靠前球员与我方球门之间的连线上。
- 这与 `DefenderBrain` 当前"球与球门连线"的算法可以结合：
  当对方前锋比球更靠近我方球门时，优先盯防对方前锋。

**当前状态**：已在 `defender.py` 末尾添加 TODO。

---

## 总结：修改列表

| # | 文件 | 修改内容 | 类型 |
|---|------|---------|------|
| 1 | `goal_keeper.py` | SaveBall 扑救阈值 2000→80cm，恢复节点 | Bugfix |
| 2 | `goal_keeper.py` | 新增守门员横向跟球（限幅±50cm，强平滑） | 新功能 |
| 3 | `goal_keeper.py` | GoalKeeperBrain 解围方向改为向前 (300, ±250) | 改进 |
| 4 | `goal_keeper.py` | GoalKeeperScan 步长 5°→10°（62→32 点） | 优化 |
| 5 | `goal_keeper.py` | `BallInGoalieAttackZone` 添加 TODO | 文档 |
| 6 | `defender.py` | 默认前压目标添加 TODO | 文档 |
| 7 | `defender.py` | 添加对方球员盯防 TODO | 文档 |

---

## 三、影子前锋（ShadowStriker）

### 3.1 设计目标

影子前锋取代原有的 Supporter 角色，与前锋构成"一前一后/一左一右"的攻击双线：
- 占据球侧前方或侧方位置，比前锋更靠近对方球门
- 前锋丢球/射偏后立即补位（调度器自动互换角色）
- 自身不执行 Attack（不踢球），只负责走到支援位置 + 盯球

### 3.2 站位计算

由 `ShadowStrikerBrain` 每帧计算，写入 `bb.attack_target`：

```
X = ball_global.x + support_x_offset     # 配置偏移，可前可后
Y = ball_global.y * support_y_coeff       # 偏向中轴线
  → 强制最小横向间距 support_y_min_sep   # 防碰撞
```

**防碰撞机制**：当比例计算出的 Y 与球 Y 的间距 < `support_y_min_sep` 时，
将影子前锋从球 Y 方向推开，确保横向分离足够。

### 3.3 行为树结构

```
ShadowStrike (Parallel)
├── ShadowStrikerBrain   → 计算支援位置 → attack_target
└── DynamicGuardSelector
    ├── [球可见] → Parallel(GoToSupport, TrackBall)  # 走到支援位+盯球
    └── [失球]   → SeekBall                          # 找球
```

影子前锋**不走 Attack**（不踢球）。当调度器判定影子前锋更适合当前锋时，
`DynamicRoleRouter` 自动将角色切换为 Striker 并运行 `Strike` 行为树。

### 3.4 配置文件

在 `role.yml` 新增 `shadow_striker` 段：

```yaml
shadow_striker:
  # === 旧版通用字段（兼容 get_role_vecpos / get_role_param） ===
  start_pos: [-75, -300, 90]
  init_pos: [-150, 120, 0]
  kickoff_pos: [-75, 150, 0]
  team_radius: 150
  # === 新版影子前锋专用字段（ShadowStrikerBrain 读取） ===
  support_x_offset: 0       # 相对球的前后偏移 (cm)
  support_y_coeff: 0.3      # 偏中轴线比例系数
  support_y_min_sep: 50     # 与球的最小横向间距 (cm)
```

旧版通用字段与 striker/defender 等角色共用 `get_role_vecpos` 读取，
新版专用字段通过 `get_role_param('shadow_striker', 'support_x_offset')` 读取。

---

## 四、前锋角色锁（Striker Role Lock）

### 4.1 目的

防止盘带过程中因定位噪声或短暂丢球导致调度器错误地互换前锋角色。
当机器人已进入"盘带提交阶段"（姿态锁定，正向球门方向推球），
该机器人的前锋身份被锁定，不能被调度器分配给他人。

### 4.2 实现架构

```
dplanner (C++)                          dbehavior (Python)
  motion_hub_communicator                 DBlackboard
  ┌─────────────────┐                   ┌──────────────────┐
  │ DRIBBLE 状态机   │                   │ role_allocator    │
  │ Phase 1: 远接近  │                   │  每帧 allocate()  │
  │ Phase 2: 面对球  │                   │         ↓         │
  │ Phase 3: 面对目标 │──PlannerInfo──→  │ striker_role_     │
  │ Phase 4: 推球前进 │  (striker_role_  │ locked? 覆盖分配   │
  │                  │   locked=true)    │         ↓         │
  │ 相位回退检测      │                   │ set_dynamic_role()│
  └─────────────────┘                   └──────────────────┘
```

### 4.3 dplanner 侧：相位检测 + 回退解锁

在 `motion_hub_communicator.cpp` 主循环中，每帧对 DRIBBLE 状态机编号：

| 相位 | 条件 | 锁定 |
|------|------|------|
| 1 | `ball_field_distance > close_to_ball` | ✗ |
| 2 | `abs(face_ball_error) > tolerance` | ✗ |
| 3 | `abs(face_goal_error) > tolerance` | ✓ |
| 4 | else（推球前进） | ✓ |

**直接锁定**：相位 >= 3 → `striker_role_locked = true`
**回退解锁**：相位从 >= 3 跳变到更低 → `striker_role_locked = false`

### 4.4 dbehavior 侧：锁覆盖

`update_dynamic_role()` 在正常调用 `allocate()` 后增加覆盖：

```
if striker_role_locked AND 已知当前前锋的 robot_id:
    分配器选中的前锋 ≠ 锁定的机器人？
    → 互换两人的角色（锁定机器人继续当前锋，分配器选中者拿锁定的旧角色）
```

其他角色（影子前锋、后卫、守门员）的分配不受锁影响。

### 4.5 数据流

- **`PlannerInfo.msg`**：`bool striker_role_locked`
- dplanner 发布到 `/dplanner_{id}/PlannerInfo`
- dbehavior 订阅，更新 `self.striker_role_locked`
- `update_dynamic_role` 中消费

---

## 五、SUPPORTER → SHADOW_STRIKER 重命名记录

| 文件 | 变更 |
|------|------|
| `BehaviorInfo.msg` | `ROLE_SUPPORTER = 3` → `ROLE_SHADOW_STRIKER = 3` |
| `dblackboard.py` | 替换所有 `ROLE_SUPPORTER` / `'supporter'` 引用 |
| `dynamic_role.py` | 替换 `ROLE_SUPPORTER` 引用 |
| `parameter.py` | 替换所有 `'supporter'` 字符串（5 处） |
| `gc_states.py` | `GCKickOffSupporterDelay` → `GCKickOffShadowStrikerDelay` |
| `game.py` | `GCSupporter` → `GCShadowStriker` |
| `dynamic.py` | `IsRole('supporter')` → `IsRole('shadow_striker')` |
| `role/__init__.py` | 更新 import 和 `__all__` |
| `btree/leaf/__init__.py` | 更新 `GCKickOffSupporterDelay` import |
| `role.yml` | 新增 `shadow_striker:` 段（保留 `supporter:` 段不动） |

---

## 六、未完成 / 待办

- **对方球员盯防**：`defender.py` 已加 TODO，需要通信机制获取对方位置
- **前锋-影子前锋互换规则**：`shadow_striker.py` 末尾已加 TODO，
  如果规则禁止单机器人连续进球，可在此思路实现
- **守门员出击区域调优**：`goal_keeper.py` 已加 TODO，需要实测数据验证
