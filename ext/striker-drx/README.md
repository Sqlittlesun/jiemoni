# StrikerActionAdvisor — 机器人足球前锋决策模块

基于混合人工势场（离散平顶 + 距离倒数连续场）的持球前锋动作推荐模块。
输出踢球角度区间、动作类型（射门/传球/后撤/强行进攻/带球前进）和力度等级。

## 快速开始

```python
from kick_strategy import KickStrategyInput, PlayerInfo, Vec2
from striker_action_advisor import StrikerActionAdvisor

advisor = StrikerActionAdvisor()          # 使用内置默认参数
# 或加载 YAML 配置:
# advisor = StrikerActionAdvisor("config/advisor_config.yaml")

inp = KickStrategyInput(
    robot_heading=0.0,
    ball_pos=Vec2(200, 0),
    robot_pos=Vec2(190, 0),
    opponents=[PlayerInfo(pos=Vec2(300, 0), sigma=80.0)],
    teammates=[PlayerInfo(pos=Vec2(250, 50), sigma=60.0, id=1)],
    goal_posts=(Vec2(450, 65), Vec2(450, -65)),
    own_goal_posts=(Vec2(-450, 65), Vec2(-450, -65)),
    attack_right=True,
    mode="NORMAL",
)

out = advisor.evaluate(inp)
print(f"action={out.action_type}  angle=[{out.angle_start:.1f}°, {out.angle_end:.1f}°]  power={out.power}")
# → action=SHOOT  angle=[-14.6°, 10.4°]  power=HARD
```

## 依赖

- **生产环境**：`dbehavior`（提供 `VecPos`），`PyYAML`
- **测试环境**：无需 `dbehavior`——`Vec2` 自动退化为内置 dataclass

## 输入数据结构

### KickStrategyInput

| 字段 | 类型 | 说明 |
|------|------|------|
| `robot_heading` | `float` | 机器人偏航角（°），全局坐标系 |
| `ball_pos` | `Vec2` | 球全局坐标 |
| `robot_pos` | `Vec2` | 机器人全局坐标 |
| `opponents` | `List[PlayerInfo]` | 对手列表（位置 + 势场半径 σ） |
| `teammates` | `List[PlayerInfo]` | 队友列表 |
| `goal_posts` | `Tuple[Vec2, Vec2]` | 对方球门两柱坐标 |
| `own_goal_posts` | `Tuple[Vec2, Vec2]` | 己方球门两柱坐标（默认 (-450,±65)） |
| `attack_right` | `bool` | 是否攻击 +x 方向（默认 True） |
| `mode` | `str` | `"NORMAL"` / `"AGGRESSIVE"` / `"DRIBBLE"`（默认 "NORMAL"） |

### PlayerInfo

| 字段 | 类型 | 说明 |
|------|------|------|
| `pos` | `Vec2` | 球员位置 |
| `sigma` | `float` | 势场影响半径（cm），0 表示使用默认值 |
| `id` | `int` | 可选的球员 ID（-1 = 未分配） |

向后兼容：可直接传入裸 `Vec2`，自动包装为 `PlayerInfo`，σ 使用默认值（对手 80cm，队友 60cm）。

### KickStrategyOutput

| 字段 | 类型 | 说明 |
|------|------|------|
| `angle_start` | `float` | 推荐踢球角度区间起点（°） |
| `angle_end` | `float` | 推荐踢球角度区间终点（°） |
| `power` | `str` | `"SOFT"` / `"MEDIUM"` / `"HARD"` |
| `action_type` | `str` | `"SHOOT"` / `"PASS"` / `"RETREAT"` / `"FORCED_ATTACK"` / `"DRIBBLE"` |

## 决策流程

```
SHOOT (4.1)
  ├── 计算球到两门柱的角度区间 (goal_interval)
  ├── 在区间内采样，按 S_total(θ) < tau_shoot 判定可行弧段
  ├── 合并相邻弧段 → 取最大者
  └── 宽度 ≥ min_window (区域自适应) → 命中，否则 MISS

PASS (4.2)
  ├── 对每个队友：advantage(T) > advantage(ball) + margin → 通过筛选
  ├── 在队友方向 ±delta_theta 内搜索最优角度
  └── min S_total < tau_pass → 命中，否则 MISS

FALLBACK (按区域 + mode 分发)
  区域判定: 球位置 → CENTER / SIDELINE / GOAL_LINE / CORNER

  CENTER:
    ├── NORMAL      → RETREAT (全向 - 球门锥 30°)
    ├── AGGRESSIVE  → FORCED_ATTACK (goal_interval 内)
    └── DRIBBLE     → DRIBBLE (goal_interval ± 70°)

  SIDELINE:
    角度搜索加 Y-钳位 (剔除指向边线的方向)
    ├── NORMAL      → RETREAT (全向 - 球门锥 60°)
    ├── AGGRESSIVE  → FORCED_ATTACK
    └── DRIBBLE     → DRIBBLE (±70°, 向内钳位)

  GOAL_LINE:
    ├── NORMAL      → RETREAT
    ├── AGGRESSIVE  → FORCED_ATTACK
    └── DRIBBLE     → DRIBBLE (goal_interval + 朝内侧 30°, pad_outward=0°)

  CORNER:
    所有 mode     → 方向搜索 (goal_interval + 朝内侧 50°, Y-钳位, 无阈值)
```
```

## 模式选择指南

| 模式 | 级联 | Fallback 语义 | 适用场景 |
|------|------|--------------|----------|
| `NORMAL` | 射门→传球→后撤 | 退到安全空档，等待下一次机会 | 常规比赛 |
| `AGGRESSIVE` | 射门→传球→强行进攻 | 不计代价向进攻方向推进 | 落后追分、终场前 |
| `DRIBBLE` | 射门→传球→带球前进 | 控球寻找空档向前推进 | 需要控球、等待队友跑位 |

## 可调参数（advisor_config.yaml）

```yaml
# 完整参数文件见 config/advisor_config.yaml

potential:
  k_att: 5000           # 对方球门吸引系数
  k_rep: 5000           # 己方球门排斥系数
  k_sideline: 2000      # 侧边线 (y方向) 排斥系数
  eps_sideline: 20      # 侧边线软化距离 (cm)
  U_opp_max: 700        # 单个对手排斥势峰值（平方衰减模型，需高值）
  U_team_max: 700       # 单个队友吸引势深度（与对手对称）

direction_scoring:
  sample_distances: [30, 60, 100, 150, 200, 280, 380, 500]
  k_turn: 30            # 转向代价系数

shoot:
  tau_shoot: 15         # 射门可行阈值（越低越保守，15 较严格）

pass:
  tau_pass: 30          # 传球可行阈值
  delta_theta: 15       # 队友方向搜索半宽 (°)

advantage:
  margin_advantage: 25  # 队友必须优于持球者多少才传球

dribble:
  search_half_plane: 70 # 搜索范围：goal_dir ± N°  (小= 更向前，大= 更灵活)
```

加载方式：

```python
advisor = StrikerActionAdvisor("config/advisor_config.yaml")
# 未被 YAML 覆盖的键保持内置默认值
```

## 力度规则（power_rules.yaml）

```yaml
# config/power_rules.yaml — 按序匹配，命中即返回
rules:
  - name: "近距离大力射门"
    conditions:
      dist_to_goal__lt: 200          # 距离 < 200cm
      shoot_window_width__gt: 20     # 窗口 > 20°
    power: HARD
  - name: "窄角度射门"
    conditions:
      shoot_window_width__lt: 15
    power: SOFT
  # ... (更多规则见文件)
```

条件后缀：`__lt`（小于）、`__gt`（大于）、`__lte`、`__gte`。

## 运行测试

```bash
# 基础测试（无需 matplotlib）
python3 test_advisor.py

# 带可视化（生成势场热力图 + 方向评分极坐标图）
python3 test_advisor.py --visualize

# 指定输出目录
python3 test_advisor.py --visualize --output-dir my_results/

# 使用自定义用例文件
python3 test_advisor.py --cases my_cases.yaml

# 加载 YAML 配置
python3 test_advisor.py --config config/advisor_config.yaml --visualize
```

测试用例格式见 `test_cases.yaml`。每个用例生成一张双面板 PNG：
- 左图：势场热力图 + 球员/球/推荐方向
- 右图：S_total(θ) 极坐标曲线 + 选中区间高亮

## 关键设计决策

| 决策 | 原因 |
|------|------|
| 对手/队友使用平方衰减势场 | 调试直观，避免 σ 边界势能"悬崖"导致方向评分跳变。中心最强、边缘平滑归零——"这个对手封住了半径 80cm 的区域，但越远威胁越小" |
| 球门使用距离倒数连续势场 | 点到球门线段的距离——越近越强，自动处理方向性 |
| DRIBBLE 搜索进攻半平面（非机器人前方） | 避免机器人面朝错误方向时带球后退 |
| 优势函数充当单向阀 | advantage(T) > advantage(me) + margin → 球只能向对方球门方向推进，杜绝乒乓回传 |
| 级联 fallback | 最后一个动作始终可用，模块永远有输出 |
| 四区域感知策略 | 不同区域（CENTER/SIDELINE/GOAL_LINE/CORNER）对边线出界、底线出界的约束不同。用独立的搜索范围、Y-钳位和阈值替代全局统一参数。搜索范围以球门柱夹角（goal_interval）为基准扩展，上下半场自动切换 center/outward 分配 |

## 参数调优指南

**射门太激进（经常射门被封堵）**：
- 降低 `tau_shoot`（如 15 → 10）
- 增加 `U_opp_max`（如 700 → 1000）

**射门太保守（有机会不射）**：
- 提高 `tau_shoot`（如 15 → 25）

**机器人倾向直线进攻（不绕开对手）**：
- 若球门方向无对手直接封堵，球门吸引势自然使 goal_dir 成为最优方向——这是预期行为
- 若正前方有对手但仍直行，说明对手排斥未能翻转方向排序：
  - 增大 `U_opp_max`（700 → 1000~1500）扩大有效阻挡半径
  - 确保调用方传入的对手 `sigma` 足够大（对手站位松散时 sigma 应更大）
  - 降低 `tau_shoot`（15 → 10）让更多"擦过对手"的方向被判定为不可行，迫使走 fallback
  - 增大 `k_turn`（30 → 50）让侧向绕行比直行更有竞争力
- 注意：平方衰减（相比平顶）在对手附近提供了**更好的方向区分度**——越偏离对手中心 S_total 越低，算法能选出最优绕行角度。这是特性而非缺陷

**传球方向不安全**：
- 降低 `tau_pass`（如 30 → 20）

**DRIBBLE 纯横向不前进**：
- 减小 `dribble.search_half_plane`（如 70 → 50）

**DRIBBLE 太僵化**：
- 增大 `dribble.search_half_plane`（如 70 → 80）

**转向代价过高/过低**：
- 调整 `k_turn`（默认 30）——过高会让机器人不愿转向射门，过低会让方向频繁跳动

**边线经常出界**：
- 增大 `k_sideline`（当前 5000）加大边线排斥
- SIDELINE 区域已有 Y-钳位和 60° 排除锥，检查是否生效
- 调用方应确保对手 σ 传入值合理

**禁区前不敢射门**：
- GOAL_LINE 区的 pad_outward=0°，pad_center=30°，margin_advantage=10——如果仍不够激进，增大 `k_att` 或降低 GOAL_LINE 的 min_window

**角旗区不会传中**：
- CORNER 的方向搜索 pad_center=50°，覆盖从球门柱向禁区内的方向。如果需要更宽的传中范围，增大 pad_center
- shoot_min_window=5° 已很激进，确认 tau_shoot 足够低（15）允许窄角度射门

## 文件结构

```
sr5/
  kick_strategy.py             # 接口定义 (KickStrategyInput/Output, PlayerInfo, Vec2)
  striker_action_advisor.py    # 算法本体 (~450 行)
  test_advisor.py              # 测试框架 + 可视化
  test_cases.yaml              # 测试用例 (24 个场景)
  config/
    advisor_config.yaml        # 算法参数
    power_rules.yaml           # 射门力度规则
  test_output/                 # 测试输出图片
  prd.md                       # 需求文档
  design.md                    # 实现设计文档
```
