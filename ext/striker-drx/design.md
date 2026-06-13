# StrikerActionAdvisor 实现设计文档

---

## 1. 文件结构

```
sr5/
  kick_strategy.py          # (已有) 接口定义 — 需扩展少量字段
  striker_action_advisor.py # (新建) 算法本体
  test_advisor.py           # (新建) 测试代码
  config/
    field.yaml              # (新建) 场地规格
    advisor_config.yaml     # (新建) 算法参数
    power_rules.yaml        # (新建) 射门力度规则
  test_cases.yaml           # (新建) 测试用例
```

---

## 2. 接口改造（kick_strategy.py 改动）

### 2.0 解除 dbehavior 依赖

生产环境依赖 `dbehavior.util.VecPos`，但测试时需要独立运行。采用 **try/except fallback** 模式，使 `kick_strategy.py` 成为唯一的依赖边界：

```python
# kick_strategy.py 顶部
try:
    from dbehavior.util import VecPos as Vec2
except ImportError:
    from dataclasses import dataclass

    @dataclass
    class Vec2:
        """Fallback Vec2 when dbehavior is not available (testing)."""
        x: float = 0.0
        y: float = 0.0
```

- 生产环境：`Vec2` 就是 `VecPos`（零开销别名）
- 测试环境：`Vec2` 使用纯 Python dataclass（无外部依赖）
- 所有后续代码使用 `Vec2`，不再直接引用 `VecPos`

### 2.1 KickStrategyInput 新增字段

```python
@dataclass
class KickStrategyInput:
    # ... 现有字段，VecPos 替换为 Vec2 ...

    # 新增 — 均带默认值，向后兼容
    own_goal_posts: Tuple[Vec2, Vec2] = (
        Vec2(-450, 65), Vec2(-450, -65)
    )                                        # 己方球门两柱
    mode: str = "NORMAL"                     # NORMAL | AGGRESSIVE | DRIBBLE
```

- `goal_posts` 和 `own_goal_posts` 均为运行时动态传入——当机器人视觉更新球门柱位置时，外部模块修改这两个字段后传入，决策模块立即使用修正后的球门坐标
- `attack_right` 默认值改为 `True`
- `mode` 由黑板模块在调用前设置

### 2.2 类型别名替换

文件中所有 `VecPos` → `Vec2`：
- `KickStrategyInput` 各字段类型
- `KickStrategyOutput` 不涉及位置，无需改动
- `PlayerInfo.pos` 类型
- `SimpleKickStrategy` 内部 `_target` 类型
- `safe_mid_angle` 参数不涉及，无需改动

---

## 3. 算法本体：StrikerActionAdvisor

### 3.1 类结构

```
KickStrategy (ABC)
  └── StrikerActionAdvisor
        ├── __init__(config_path=None)
        │     └── 加载 AdvisorConfig（支持 YAML 文件覆盖默认值）
        │
        ├── evaluate(inp) → KickStrategyOutput   ← 主入口
        │     ├── 1. _try_shoot(inp)    → Optional[KickStrategyOutput]
        │     ├── 2. _try_pass(inp)     → Optional[KickStrategyOutput]
        │     └── 3. _fallback(inp)     → KickStrategyOutput   (必定返回)
        │
        ├── _try_shoot(inp)
        │     ├── _goal_angle_interval(ball, goal_L, goal_R) → (start, end)
        │     ├── [for θ in interval] _score_direction(θ, inp, shoot_dists)
        │     ├── _extract_feasible_arcs(scores, tau) → List[(start, end)]
        │     ├── _merge_arcs(arcs, gap) → List[(start, end)]
        │     ├── _pick_largest_arc → (start, end) or None
        │     └── _determine_power(dist, window_width, min_opp_dist) → str
        │
        ├── _try_pass(inp)
        │     ├── [for each teammate] _advantage(teammate.pos, inp)
        │     ├── 过滤: advantage(T) > advantage(ball) + margin
        │     ├── [for 通过队友] search θ_j ± Δ → min S_total
        │     └── 全局 min S < tau_pass → 输出; else None
        │
        ├── _fallback(inp) → 按 mode 分发:
        │     ├── NORMAL      → _retreat(inp)
        │     ├── AGGRESSIVE  → _forced_attack(inp)
        │     └── DRIBBLE     → _dribble(inp)
        │
        ├── _retreat(inp)          # 全方向 - 球门锥, 取 min S_total
        ├── _forced_attack(inp)    # 进攻半平面, 取 min S_total, 无阈值
        ├── _dribble(inp)          # 机器人前方半球, 短采样距, min S_total
        │
        ├── _compute_U(p, inp) → float    # 总势场
        │     ├── _U_goal_opp(p, inp)
        │     ├── _U_goal_own(p, inp)
        │     ├── sum _U_opp(p, opp)
        │     └── sum _U_team(p, team)
        │
        ├── _score_direction(θ, inp, distances, weight_mode)
        │     → float  # 射线采样 + 转向代价
        │
        ├── _advantage(p, inp) → float   # 进攻优势函数
        │
        └── _in_field(x, y) → bool       # 场地范围判定
```

### 3.2 数据类：AdvisorConfig

```python
@dataclass
class AdvisorConfig:
    # --- 势场 ---
    k_att: float = 5000.0
    k_rep: float = 5000.0
    epsilon: float = 50.0
    U_opp_max: float = 100.0      # 平方衰减需大幅提升峰值 → 实际配置使用 700
    U_team_max: float = 60.0      # 同上 → 实际配置使用 700
    k_sideline: float = 2000.0
    eps_sideline: float = 20.0

    # --- 方向评分 ---
    sample_distances: tuple = (30, 60, 100, 150, 200, 280, 380, 500)
    weight_mode: str = "inverse_distance"
    weight_exp_D: float = 200.0
    k_turn: float = 30.0

    # --- 射门 ---
    shoot_sample_step: float = 5.0
    shoot_wide_angle_threshold: float = 120.0
    shoot_wide_sample_step: float = 10.0
    tau_shoot: float = 15.0     # 比初始设计 (20) 更保守，避免穿过对手射门
    min_window: float = 10.0
    merge_gap: float = 15.0

    # --- 射门力度 (YAML 规则文件路径) ---
    power_rules_path: str = "config/power_rules.yaml"

    # --- 传球 ---
    pass_sample_step: float = 5.0       # 独立参数，不与 shoot 耦合
    pass_delta_theta: float = 15.0
    tau_pass: float = 30.0

    # --- 进攻优势 ---
    R_adv: float = 100.0
    k_opp_density: float = 30.0
    margin_advantage: float = 25.0

    # --- 后撤 ---
    retreat_sample_step: float = 10.0
    retreat_exclude_cone: float = 30.0
    retreat_interval_half_width: float = 15.0

    # --- 强行进攻 ---
    forced_attack_sample_step: float = 5.0
    forced_attack_search_half_plane: float = 90.0
    forced_attack_interval_half_width: float = 10.0

    # --- 带球 ---
    dribble_sample_step: float = 5.0
    dribble_search_half_plane: float = 70.0   # 比强行进攻窄，保证带球前进性
    dribble_sample_distances: tuple = (20, 40, 60, 90, 130, 180)
    dribble_interval_half_width: float = 20.0

    # --- 场地 ---
    field_x_min: float = -450.0
    field_x_max: float = 450.0
    field_y_min: float = -300.0
    field_y_max: float = 300.0

    # --- 性能 ---
    max_time_ms: float = 100.0
    # grid_cache: False  — 暂不实现，球员坐标动态变化，缓存收益有限
```

- 球门坐标从 `KickStrategyInput` 读取（`goal_posts` / `own_goal_posts`），不在 config 中——球门坐标运行时动态修正，属于感知数据而非静态配置
- `power_rules_path` 指向 YAML 规则文件，`__init__` 时加载
- `pass_sample_step` 与 `shoot_sample_step` 独立，避免调参耦合

### 3.3 Vec2：解除 dbehavior 依赖

生产环境 `dbehavior.util.VecPos` 可能有额外方法（如 `__add__`、`__sub__` 等），但本模块只使用 `.x` / `.y` 属性。因此通过 `kick_strategy.py` 中的 try/except fallback（§2.0），算法层统一使用 `Vec2`，不感知底层实现：

```python
# striker_action_advisor.py
from kick_strategy import Vec2, KickStrategy, KickStrategyInput, KickStrategyOutput
```

测试时无需安装 `dbehavior`，`Vec2` 自动退化为纯 dataclass。

---

## 4. 关键算法伪代码

### 4.1 总势场计算

```
def compute_U(p, inp):
    u = 0

    // 对方球门吸引 (点-线段距离的倒数)
    d_opp = dist_to_segment(p, inp.goal_posts[0], inp.goal_posts[1])
    u -= cfg.k_att / (d_opp + cfg.epsilon)

    // 己方球门排斥
    d_own = dist_to_segment(p, inp.own_goal_posts[0], inp.own_goal_posts[1])
    u += cfg.k_rep / (d_own + cfg.epsilon)

    // 对手排斥 (平方衰减: 中心最强 → 边缘衰减至 0)
    for opp in inp.opponents:
        d = dist(p, opp.pos)
        if d < opp.sigma:
            t = 1.0 - d / opp.sigma
            u += cfg.U_opp_max * t * t

    // 队友吸引 (平方衰减: 中心最强 → 边缘衰减至 0)
    for team in inp.teammates:
        d = dist(p, team.pos)
        if d < team.sigma:
            t = 1.0 - d / team.sigma
            u -= cfg.U_team_max * t * t

    return u
```

时间复杂度：$O(N_{\text{opp}} + N_{\text{team}})$。配合网格缓存可摊还到 $O(1)$ 每次查询（先不实现，性能不够再加）。

### 4.2 方向评分

```
def score_direction(theta, inp, sample_distances, weight_mode):
    cos_t = cos(radians(theta))
    sin_t = sin(radians(theta))
    total = 0
    n_valid = 0

    for d in sample_distances:
        x = inp.ball_pos.x + d * cos_t
        y = inp.ball_pos.y + d * sin_t
        if not in_field(x, y):
            continue                          // 场外点跳过
        u = compute_U(VecPos(x,y), inp)
        w = 1/d if weight_mode == "inverse_distance" else exp(-d/D)
        total += w * u
        n_valid += 1

    if n_valid == 0:
        return +inf                           // 全在场外 → 不可行

    // 转向代价
    delta = abs(theta - inp.robot_heading)
    delta = min(delta, 360 - delta)           // 最短弧长
    total += cfg.k_turn * (delta / 180)

    return total
```

### 4.3 射门评估

```
def try_shoot(inp):
    B = inp.ball_pos
    L, R = inp.goal_posts                     // 对方球门左右柱

    // 1. 求球门角度区间
    start, end = goal_angle_interval(B, L, R) // start < end, 宽度 ≤ 180°

    // 2. 动态步长
    width = end - start
    step = cfg.shoot_wide_sample_step if width > cfg.shoot_wide_angle_threshold
           else cfg.shoot_sample_step
    if width < 2:                             // 极窄，不调整步长
        step = cfg.shoot_sample_step

    // 3. 采样 + 评分
    scores = []
    theta = start
    while theta <= end:
        t_norm = norm_angle(theta)            // → [-180, 180)
        s = score_direction(t_norm, inp, cfg.sample_distances, cfg.weight_mode)
        scores.append((theta, s < cfg.tau_shoot))
        theta += step

    // 4. 提取可行弧段
    arcs = extract_arcs(scores)                // 连续 True 的起止角

    // 5. 合并邻近弧段
    arcs = merge_arcs(arcs, cfg.merge_gap)     // 间距 ≤ merge_gap → 合并

    // 6. 取最大弧段
    if not arcs: return None                   // SHOOT MISS
    best = argmax(arcs, key=lambda ab: ab[1] - ab[0])
    if best.width < cfg.min_window: return None

    // 7. 力度决策
    power = determine_power(
        dist_to_goal = dist(B, goal_center),
        window_width = best.width,
        min_opp_dist = nearest_opponent_on_ray(B, best),
    )

    return KickStrategyOutput(
        angle_start = norm_angle(best[0]),
        angle_end   = norm_angle(best[1]),
        power       = power,
        action_type = "SHOOT",
    )
```

**goal_angle_interval 算法**：

```
def goal_angle_interval(ball, post1, post2):
    th1 = degrees(atan2(post1.y - ball.y, post1.x - ball.x)) % 360
    th2 = degrees(atan2(post2.y - ball.y, post2.x - ball.x)) % 360

    d12 = (th2 - th1) % 360                    // CCW 角距
    if d12 <= 180:
        return (th1, th1 + d12)                // th1 → th2 (短弧)
    else:
        return (th2, th2 + 360 - d12)          // th2 → th1 (短弧, 更短)
```

**extract_arcs 算法**：

```
def extract_arcs(scores):                      // scores: List[(angle, feasible)]
    arcs = []
    start = None
    for theta, feasible in scores:
        if feasible and start is None:
            start = theta
        elif not feasible and start is not None:
            arcs.append((start, prev_theta))
            start = None
    if start is not None:
        arcs.append((start, scores[-1][0]))
    return arcs
```

**determine_power 算法**（从 YAML 规则文件加载）：

`power_rules.yaml` 格式见 PRD §4.1.4。加载后得到规则列表 `List[PowerRule]`，每条规则包含 `conditions: dict` 和 `power: str`。

```
def determine_power(dist_to_goal, window_width, min_opp_dist):
    context = {"dist_to_goal": dist, "shoot_window_width": width, "min_opp_dist": min_opp}
    for rule in self.power_rules:
        if all(match(condition, context) for condition in rule.conditions):
            return rule.power
    return "MEDIUM"                              // 兜底（理论上最后一条规则无条件匹配）
```

`power_rules.yaml` 在 `__init__` 时加载一次，缓存为内存中的规则列表。

### 4.4 传球评估

```
def try_pass(inp):
    B = inp.ball_pos
    my_adv = advantage(B, inp)

    candidates = []
    for team in inp.teammates:
        adv = advantage(team.pos, inp)
        if adv <= my_adv + cfg.margin_advantage:
            continue                               // 不比我显著好 → 剔除

        // 在队友方向 ±Δ 内搜索最优角度 (步长独立于射门)
        theta_team = degrees(atan2(team.pos.y - B.y, team.pos.x - B.x))
        best_s = +inf
        for theta in range(theta_team - cfg.pass_delta_theta,
                            theta_team + cfg.pass_delta_theta,
                            cfg.pass_sample_step):
            s = score_direction(theta, inp, cfg.sample_distances, cfg.weight_mode)
            best_s = min(best_s, s)
        candidates.append((theta_team, best_s, team.id))

    if not candidates: return None                 // PASS MISS

    best = argmin(candidates, key=lambda c: c[1])
    if best[1] >= cfg.tau_pass: return None        // 最优也不行

    return KickStrategyOutput(
        angle_start = best[0] - cfg.pass_delta_theta,
        angle_end   = best[0] + cfg.pass_delta_theta,
        power       = "SOFT",
        action_type = "PASS",
    )
```

### 4.5 区域判定与搜索范围

```python
def detect_zone(ball):
    """Classify ball position into one of four field zones."""
    if ball.x > 350:
        return CORNER if abs(ball.y) > 200 else GOAL_LINE
    if abs(ball.y) > 200:
        return SIDELINE
    return CENTER

def search_interval(interval, pad_center, pad_outward, ball_y, clamp_y):
    """Extend goal-interval — center side gets pad_center, outward gets pad_outward."""
    if ball_y > 0:
        lo = interval[0] - pad_center    # start = center side
        hi = interval[1] + pad_outward   # end = outward side (left post)
    elif ball_y < 0:
        lo = interval[0] - pad_outward   # start = outward side (right post)
        hi = interval[1] + pad_center    # end = center side
    else:
        expand = (pad_center + pad_outward) * 0.5
        lo = interval[0] - expand
        hi = interval[1] + expand

    if clamp_y:
        if ball_y > 0: hi = min(hi, 0)   # 上半区：只搜 ≤ 0°
        if ball_y < 0: lo = max(lo, 0)   # 下半区：只搜 ≥ 0°
    return lo, hi
```

### 4.6 三个 Fallback (zone-aware)

```
def retreat(inp, zone):
    goal_dir = degrees(atan2(goal_center.y - B.y, goal_center.x - B.x))
    exclude = zone_exclude[zone]                    // CENTER/GOAL_LINE:30° SIDELINE:60° CORNER:45°
    best_s, best_theta = +inf, 0
    for theta in range(-180, 180, cfg.retreat_sample_step):
        if abs(angle_diff(theta, goal_dir)) < exclude:
            continue                               // 排除球门锥
        s = score_direction(theta, inp, cfg.sample_distances, cfg.weight_mode)
        if s < best_s: best_s, best_theta = s, theta
    return output(best_theta, cfg.retreat_interval_half_width, "SOFT", "RETREAT")

def forced_attack(inp):
    // 搜索范围 = 球门柱夹角区间（goal_interval），不设阈值
    start, end = goal_angle_interval(B, goal_L, goal_R)
    best_s, best_theta = +inf, (start+end)/2
    for theta in range(start, end, cfg.forced_attack_sample_step):
        s = score_direction(theta, inp, cfg.sample_distances, cfg.weight_mode)
        if s < best_s: best_s, best_theta = s, theta
    return output(best_theta, cfg.forced_attack_interval_half_width, "HARD", "FORCED_ATTACK")

def dribble(inp, zone):
    // 搜索范围 = goal_interval ± zone-specific pads + 钳位
    start, end = goal_angle_interval(B, goal_L, goal_R)
    lo, hi = zone_search_interval(start, end, zone, B.y)
    best_s, best_theta = +inf, (start+end)/2
    for theta in range(lo, hi, cfg.dribble_sample_step):
        s = score_direction(theta, inp, cfg.dribble_sample_distances, "inverse_distance")
        if s < best_s: best_s, best_theta = s, theta
    return output(best_theta, cfg.dribble_interval_half_width, "SOFT", "DRIBBLE")

def corner_search(inp):
    // CORNER: 所有 mode 走方向搜索 — 扩展 goal_interval + 钳位，无阈值
    start, end = goal_angle_interval(B, goal_L, goal_R)
    lo, hi = zone_search_interval(start, end, CORNER, B.y)
    best_s, best_theta = +inf, (start+end)/2
    for theta in range(lo, hi, cfg.dribble_sample_step):
        s = score_direction(theta, inp, cfg.sample_distances, cfg.weight_mode)
        if s < best_s: best_s, best_theta = s, theta
    return output(best_theta, cfg.dribble_interval_half_width, "SOFT", "FORCED_ATTACK")
```

### 4.6 进攻优势函数

```
def advantage(p, inp):
    goal_center = midpoint(inp.goal_posts[0], inp.goal_posts[1])
    d = dist(p, goal_center)

    // 统计 p 附近 R_adv 内的对手数量
    n_opp = count(opp for opp in inp.opponents
                  if dist(p, opp.pos) < cfg.R_adv)

    return -d - cfg.k_opp_density * n_opp
```

---

## 5. 数据流

```
外部模块 (黑板)
  │
  │  KickStrategyInput {
  │    robot_heading, ball_pos, robot_pos,
  │    opponents[PlayerInfo], teammates[PlayerInfo],
  │    goal_posts, own_goal_posts,
  │    attack_right, mode
  │  }
  ▼
StrikerActionAdvisor.evaluate(inp)
  │
  ├── _try_shoot(inp)
  │     ├── 采样 [θ_L ... θ_R] 步长 5° (~10-100 次)
  │     ├── 每次采样: 8 点射线 × 势场评估
  │     └── 命中 → return SHOOT output
  │
  ├── _try_pass(inp)
  │     ├── 遍历队友 (0-5 人)
  │     ├── 每人搜 ±15° (~7 次射线)
  │     └── 命中 → return PASS output
  │
  └── _fallback(inp)
        └── mode 分发 → return RETREAT/FORCED_ATTACK/DRIBBLE output
```

**性能估算**（最坏情况）：
- 射门：120° 窗口 / 5° 步长 = 24 次射线 × 8 采样点 × (2 球门 + N 球员) ≈ 24×8×12 ≈ 2300 次距离计算
- 传球：5 队友 × 7 方向 × 8 采样点 × 12 球员 ≈ 3360 次
- Fallback：36 方向 × 8 采样点 × 12 球员 ≈ 3456 次
- 总计 < 10,000 次简单浮点运算 → **远低于 100ms 时限**

---

## 6. 测试设计

### 6.1 test_advisor.py 结构

```
test_advisor.py
  ├── load_test_cases(yaml_path) → List[TestCase]
  ├── run_single(inp, expected) → TestResult
  ├── run_all(cases) → List[TestResult]
  ├── visualize(test_case, output, save_path)
  │     ├── 子图 1: 势场热力图 + 球员/球位置 + 推荐方向箭头
  │     └── 子图 2: 极坐标图 — S_total(θ) 曲线 + 可行弧段高亮
  └── main() — argparse 控制: --cases, --visualize, --output-dir
```

### 6.2 测试用例 YAML 格式

```yaml
test_cases:
  - name: "空旷场地_正面射门"
    world:
      ball_pos: [200, 0]
      robot_pos: [190, 0]
      robot_heading: 0
      mode: NORMAL
      attack_right: true
      opponents: []
      teammates: []
      # goal_posts 使用测试默认值
    expected:
      action: SHOOT

  - name: "对手封堵_被迫传球"
    world:
      ball_pos: [200, 0]
      robot_pos: [190, 0]
      robot_heading: 0
      mode: NORMAL
      attack_right: true
      opponents:
        - pos: [300, 0]
          sigma: 80
      teammates:
        - pos: [250, 50]
          sigma: 60
          id: 1
    expected:
      action: PASS
```

### 6.3 可视化输出

每个测试用例生成一张 PNG，包含：
- **左图**：场地俯视图，势场热力图背景，标注球、机器人、对手（红）、队友（绿）、球门、推荐方向（箭头）
- **右图**：极坐标图，横轴为角度 θ，纵轴为 $S_{\text{total}}(\theta)$，高亮选中的动作区间

### 6.4 测试覆盖要求

测试用例应当覆盖以下维度：

| 维度 | 要求 | 说明 |
|------|------|------|
| **机器人朝向 (heading)** | 每个场景至少验证 heading ∈ {0°, 45°, 90°, -90°, 180°} | 转向代价 (turn cost) 会显著影响方向评分与 fallback 分支选择，特别是背对球门时（见 #35 场景修复）。缺少朝向覆盖可能导致实际比赛中出现意料之外的决策回退。 |
| 球位置 | 前场 / 中场 / 后场 / 边线 / 角旗区 | 不同区域影响 ZONE 划分与参数 (pad, min_window) |
| 对手密度与站位 | 0 / 1 / 2+ 对手；正对球门 / 侧向 / 包夹 | 检验对手势场是否能正确阻挡/允许射门 |
| 队友位置 | 无队友 / 可传球 / 优势不足 | 检验 PASS 分支的触发条件 |
| mode | NORMAL / AGGRESSIVE / DRIBBLE | 不同 mode 走不同的 fallback 分支 |

---

## 7. 实现顺序

1. **kick_strategy.py** — 补充 `own_goal_posts`、`mode` 字段（1 处编辑）
2. **striker_action_advisor.py** — 完整算法实现（新文件，约 400 行）
   - Helper: `dist_to_segment`, `norm_angle`, `angle_diff`, `in_field`
   - Config: `AdvisorConfig` dataclass
   - Core: `compute_U`, `score_direction`, `advantage`
   - Pipeline: `try_shoot`, `try_pass`, `retreat`, `forced_attack`, `dribble`
   - Main: `evaluate` (级联)
3. **test_advisor.py** — 测试框架 + 首批用例 + 可视化（新文件，约 300 行）
4. **test_cases.yaml** — 覆盖 PRD §9.3 列出的 9 类场景

---

## 8. 决策记录

| # | 问题 | 决策 | 理由 |
|---|------|------|------|
| 1 | `dbehavior` 依赖 | **try/except fallback** — `kick_strategy.py` 中 `VecPos as Vec2`，失败则用 dataclass | 测试时无需安装生产环境依赖 |
| 2 | 球门柱坐标来源 | **KickStrategyInput 运行时传入** — `goal_posts` / `own_goal_posts` | 机器人可通过视觉动态修正球门位置，提高射门精度 |
| 3 | 力度规则 | **YAML 文件** — `power_rules.yaml`，`__init__` 时加载 | PRD §4.1.4 已定义规则格式；独立文件便于调参 |
| 4 | 势场网格缓存 | **先不实现** — 代码中预留注释标记 `# TODO: grid_cache` | 对手/队友坐标动态变化，缓存在一个决策周期内收益有限 |
| 5 | 传球搜索步长 | **独立参数** `pass_sample_step`，默认 5° | 不与 `shoot_sample_step` 耦合，后续调参互不影响 |
| 6 | 接口 `VecPos` → `Vec2` | 全局替换，`SimpleKickStrategy` 同步修改 | 保持整个文件类型一致 |
| 7 | 对手/队友势场形状 | **平顶 → 平方衰减** — $U \propto (1-d/\sigma)^2$，峰值 $U_{\max}$ 从 100→700 补偿 | (1) 平顶在 σ 边界势能不连续，方向评分在边界跳变。(2) **关键**：球靠近对手时，平顶使 σ 内所有方向 U=100 等值——穿过中心和擦过边缘无法区分，算法选不出最优避让方向。平方衰减制造平滑梯度：中心 700、边缘 28，越偏离对手中心 S_total 越低，算法能精确选出最优绕行角度。峰值提高至 700 补偿衰减后的等效阻挡力 |
| 8 | 球场区域感知策略 | **四区参数化** — CENTER/SIDELINE/GOAL_LINE/CORNER 各有独立的搜索范围、钳位和阈值参数 | 势场参数全局统一时，禁区前（球门视角 > 100°）、边线（出界风险）、角旗区（球门视角 < 10°）的行为差异无法同时优化。分区域后每个区的搜索角度范围自洽：GOAL_LINE 的 pad_outward=0°（门柱外方向无意义），SIDELINE 的 Y-钳位防止朝边线出界，CORNER 的 min_window=5°（窄角度也接受射）。搜索范围以 goal_interval 为基准，`_search_interval()` 根据球在上下半场决定左右门柱的 center/outward 分配 |
