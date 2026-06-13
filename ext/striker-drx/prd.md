# 机器人足球前锋决策模块 设计需求文档

---

## 1. 概述

### 1.1 目的

设计一个用于持球前锋的**动作与踢球方向推荐模块** `StrikerActionAdvisor`。模块基于共享黑板感知信息，利用混合离散-连续人工势场（对手/队友为离散平顶势场，球门为距离倒数连续势场）计算方向适宜度，输出推荐的连续踢球角度区间、动作类型（射门/传球/后撤/强行进攻/带球前进）及离散力度等级。

### 1.2 核心原则

- **能射则射**：优先评估射门可行性，无法射门时才考虑传球或后撤/强行进攻。
- **简洁明了，便于调试**：能用简洁模型 / 公式统一表示的，就避免使用复杂模型

- **级联 fallback**：动作按优先级级联评估，最后一个动作始终可用（无需评估，直接采纳），模块永远有输出。

### 1.3 其他说明

- **接口定义**：参考 `kick_strategy.py` 里面的 `KickStrategyInput`、`KickStrategyOutput`、`KickStrategy` 的接口定义。**需要扩展**：对手和队友列表中的每个元素需从 `VecPos` 扩展为带 $\sigma$（势场半径）和可选 ID 的结构（见 §8.6），建议使用 `PlayerInfo(pos, sigma, id)` 数据类
- **单位**：距离用 cm，角度用 **度（°）**（三角函数内部临时转弧度）。
- **场地范围**：矩形场地，场地中心为原点。范围通过配置文件设置（默认 x ∈ [-450, 450]，y ∈ [-300, 300]）。
- **球门表示**：不使用"中心+宽度"的隐含假设，直接用左右门柱的 (x, y) 坐标表示。
- **测试**：应带两个文件：算法本体、测试文件。测试用例输入走 yaml 批量读取，plt 可视化保存图片。测试时默认对方球门两柱为 (450, 65) 和 (450, -65)，己方球门两柱为 (-450, 65) 和 (-450, -65)（门宽 130cm）。
- **超时**：每次决策应在 100ms 内完成，避免死循环/长迭代风险，测试需重点观察。

---

## 2. 势场定义

所有势场均定义在二维球场平面上。位置 $p = (x,y)$。

### 2.1 设计选择：混合离散-连续模型

| 要素 | 模型 | 理由 |
|------|------|------|
| 对手 / 队友 | **离散平方衰减势场** | 影响半径内中心最强、向边缘平方衰减至 0。调试直观（"这个对手封住了半径 80cm 的区域，越近威胁越大"），避免 σ 边界势能跳变，计算量极小 |
| 球门（双方） | **连续距离倒数势场** | 球门是全局吸引子/排斥子，离散平顶不适用——距离 10cm 和 500cm 感受到的势能必须不同 |

### 2.2 点到球门线段的距离

对方球门是两门柱之间的**线段** $G_L G_R$（而非无限直线）。场上任意点 $p$ 到球门线段的距离：

$$d_{\text{goal}}(p, G_L, G_R) = \min_{t \in [0,1]} \big\| p - \big(G_L + t \cdot (G_R - G_L)\big) \big\|$$

即：将 $p$ 垂直投影到球门线所在直线上，投影参数 $t$ 钳位到 $[0,1]$，取 $p$ 到投影点的欧氏距离。若投影点落在两柱之外，则取 $p$ 到较近门柱的距离。

**关键性质**：从边线位置（如 (200, 300)）到球门线段的最近点是较近的门柱 (450, 65)，距离约 343 cm；从正前方 (200, 0) 到球门的最近点是 (450, 0)，距离 250 cm。**距离差自动体现了"正对球门比侧对球门更近"的方向性。**

### 2.3 对方球门吸引势 $U_{\text{goal\_opp}}$

$$U_{\text{goal\_opp}}(p) = -k_{\text{att}} \cdot \frac{1}{d_{\text{goal}}(p, G_L^{\text{opp}}, G_R^{\text{opp}}) + \epsilon}$$

其中：
- $G_L^{\text{opp}}, G_R^{\text{opp}}$ 为对方球门左右门柱坐标
- $\epsilon = 50$ cm，防止除零
- $k_{\text{att}}$ 为吸引强度系数（建议默认值 **5000**，与 $\epsilon$ 配合使门前 10cm 处 $U \approx -83$，门前 250cm 处 $U \approx -17$）

**攻击方向适配**：若 `attack_right = false`，将 $G_L^{\text{opp}}, G_R^{\text{opp}}$ 设为己方攻击的对方球门（即对侧球门），公式不变。

### 2.4 己方球门排斥势 $U_{\text{goal\_own}}$

$$U_{\text{goal\_own}}(p) = +k_{\text{rep}} \cdot \frac{1}{d_{\text{goal}}(p, G_L^{\text{own}}, G_R^{\text{own}}) + \epsilon}$$

其中：
- $G_L^{\text{own}}, G_R^{\text{own}}$ 为己方球门左右门柱坐标
- $\epsilon = 50$ cm（与对方球门一致）
- $k_{\text{rep}}$ 建议与 $k_{\text{att}}$ 等值（**5000**），使双方球门势场对称

### 2.5 对手排斥势 $U_{\text{opp}}$

每个对手 $i$ 在位置 $p_{\text{opp},i}$，具有排斥半径 $\sigma_{\text{opp},i}$（由外部模块传入，见 §8.6）。

$$U_{\text{opp},i}(p) = \begin{cases} U_{\text{opp}}^{\max} \cdot \left(1 - \dfrac{d_i}{\sigma_{\text{opp},i}}\right)^2, & \text{if } d_i = \|p - p_{\text{opp},i}\| < \sigma_{\text{opp},i} \\[8pt] 0, & \text{otherwise} \end{cases}$$

- $U_{\text{opp}}^{\max}$ 为单个对手排斥势峰值（建议默认值 **700**）
- **平方衰减**：中心最强，向边缘平滑衰减至 0。相比平顶，中心惩罚极高（被贴身 = 极其危险），但边缘过渡平滑（避免势场"悬崖"导致方向评分跳变）
- 多个对手的势场**直接叠加**（重叠区域势能相加），表示多人包夹区域危险性更高

> **设计选择——平方衰减 vs 平顶**：平顶模型有两个缺陷：(1) σ 边界存在不连续跳跃（势能从 100 突变为 0），方向评分在 σ 边界出现"悬崖"，采样点恰好落在边界内外时跳变剧烈；(2) **关键问题**——当球靠近对手时，σ 内所有方向都是同等的 U=100，算法无法区分"穿过对手中心"和"擦过对手边缘"的方向，所有前进方向看起来一样糟，缺乏区分度。平方衰减解决了这两个问题：中心惩罚极高（U=700），向边缘平滑递减，使算法能选出偏离对手中心的最优角度。等效 $U = 100$ 的半径约 62% σ（见 §2.5.1）。

#### 2.5.1 平方衰减的等效阻挡半径

| 距对手距离 | 平顶 (U=100) | 平方衰减 (U_max=700) | 方向区分效果 |
|-----------|-------------|---------------------|-------------|
| 0% σ (中心) | 100 | **700** | 正中对手 → 极差，必须绕开 |
| 20% σ | 100 | 448 | 紧贴通过 → 仍然很差 |
| 40% σ | 100 | 252 | 近距离绕行 → 很差 |
| 60% σ | 100 | **112** ≈ 平顶峰值的 1.1× | 中距绕行 → 可接受 |
| 80% σ | 100 | **28** | 远距绕行 → 几乎不受影响 |
| 100% σ (边缘) | 0 | 0 | 无影响 |

**直觉**：平方衰减在对手周围制造了平滑的梯度——偏离对手中心越多，势能越低。算法能精确选出"最优绕行角度"（穿透对手最少的方向），而平顶给不出这个梯度。这是平方衰减的核心优势。

### 2.6 队友吸引势 $U_{\text{team}}$

每个队友 $j$ 在位置 $p_{\text{team},j}$，具有吸引半径 $\sigma_{\text{team},j}$。

$$U_{\text{team},j}(p) = \begin{cases} -U_{\text{team}}^{\max} \cdot \left(1 - \dfrac{d_j}{\sigma_{\text{team},j}}\right)^2, & \text{if } d_j = \|p - p_{\text{team},j}\| < \sigma_{\text{team},j} \\[8pt] 0, & \text{otherwise} \end{cases}$$

- $U_{\text{team}}^{\max}$ 为单个队友吸引势深度（建议默认值 **700**，与对手排斥对称）
- 同样采用**平方衰减**——越靠近队友位置引力越强，鼓励传球到队友脚下而非"附近"
- 负号表示吸引——势能越低越好。多个队友势阱可叠加，队友群方向吸引更强
- 若队友身边有对手，对手排斥势会抬高该位置的势能，**自动削弱**被盯防队友的吸引力——无需额外逻辑

### 2.7 边线排斥势 $U_{\text{sideline}}$

仅作用于 $y$ 方向的两条侧边线。$x$ 方向的底线由球门势场（对方球门吸引 + 己方球门排斥）自然覆盖，无需额外边线项。

$$U_{\text{sideline}}(p) = k_{\text{sideline}} \cdot \frac{1}{\min(p.y - y_{\min},\; y_{\max} - p.y) + \epsilon_{\text{sideline}}}$$

- $k_{\text{sideline}}$ 为侧边线排斥系数（建议默认值 **2000**）
- $\epsilon_{\text{sideline}} = 20$ cm
- 贴边（距边线 20cm）时 $U \approx 50$，等效约半个对手
- 中场（距边线 300cm）时 $U \approx 6$，可忽略

> **设计要点**：只排斥 $y$ 方向——球门本身在 $x$ 方向底线上，若对 $x$ 方向也加边线排斥会抵消球门吸引。

### 2.8 总势场叠加

$$U(p) = U_{\text{goal\_opp}}(p) + U_{\text{goal\_own}}(p) + U_{\text{sideline}}(p) + \sum_i U_{\text{opp},i}(p) + \sum_j U_{\text{team},j}(p)$$

- $U(p)$ 越低 → 位置 $p$ 越"好"（吸引超过排斥）
- 势场可预先在网格上计算并缓存（见 §8.2），避免逐点重复计算

### 2.9 典型位置的势能参考值

以攻击右方、球在 (200, 0)、无对手/队友为例：

| 位置 $p$ | $U_{\text{goal\_opp}}$ | $U_{\text{goal\_own}}$ | 合计 |
|-----------|---------------------------|---------------------------|------|
| (400, 0) 禁区前沿 | -50.0 | +5.9 | **-44.1** |
| (200, 0) 中场 | -16.7 | +7.7 | **-9.0** |
| (0, 0) 中圈 | -10.0 | +10.0 | **0.0** |
| (-200, 0) 后场 | -7.1 | +16.7 | **+9.6** |
| (-400, 0) 禁区前沿 | -5.9 | +50.0 | **+44.1** |
| (200, 300) 边线 | -13.0 | +7.7 | **-5.3** |

> 负值 = 净吸引（倾向进攻方向），正值 = 净排斥（危险区域）。对手 / 队友势场叠加后可突破 ±100。

---

## 3. 方向评分函数

### 3.1 极坐标系

以球的当前位置 $B = (x_B, y_B)$ 为极点，使用**全局坐标系**建立极坐标：

- $\theta = 0°$ 指向全局 $+x$ 方向（场地右侧）
- $\theta = 90°$ 指向全局 $+y$ 方向，逆时针增加
- $\theta$ 范围 $[-180°, +180°)$
- 机器人当前朝向 $\theta_{\text{curr}}$ 直接使用全局 yaw 角，**无需转换**

> 所有角度统一使用全局坐标系，与 `KickStrategyInput` 中的 `robot_heading`、球门坐标、球员位置一致，消除坐标转换歧义。

### 3.2 射线采样评分

对候选方向 $\theta$，从球的位置 $B$ 出发，沿 $\theta$ 方向取 $N$ 个采样点（建议 $N = 8 \sim 12$）：

$$p_k(\theta) = B + d_k \cdot (\cos\theta,\; \sin\theta), \quad k = 1, \dots, N$$

采样距离 $d_k$ 从近到远排列，建议 $[30, 60, 100, 150, 200, 280, 380, 500]$ cm。

方向 $\theta$ 的**总评分**为各采样点势能的加权和：

$$S(\theta) = \sum_{k=1}^{N} w_k \cdot U\big(p_k(\theta)\big)$$

其中权重 $w_k$ 随距离衰减（近处障碍比远处更紧迫），建议 $w_k = 1 / d_k$。

**场外点排除**：采样点 $p_k(\theta)$ 落在场地范围外（$x \notin [x_{\min}, x_{\max}]$ 或 $y \notin [y_{\min}, y_{\max}]$）时，**不参与评分**（跳过该点）。若某方向所有采样点均在场外（极端情况，如球在角旗区附近朝场外方向），则该方向直接标记为不可行。

- $S(\theta)$ **越低越好**（势能低 = 安全 + 有利）
- 该评分同时编码了：对手阻挡（$U_{\text{opp}}$ 抬高）、队友接应（$U_{\text{team}}$ 拉低）、进攻方向（$U_{\text{goal\_opp}}$ 拉低）、回撤危险（$U_{\text{goal\_own}}$ 抬高）

### 3.3 转向代价

机器人有当前朝向 $\theta_{\text{curr}}$，转向需要时间。转向代价 $C_{\text{turn}}(\theta)$ 对偏离当前朝向的方向施加惩罚：

$$C_{\text{turn}}(\theta) = k_{\text{turn}} \cdot \frac{|\theta - \theta_{\text{curr}}|}{180°}$$

其中：
- 角度差取 $[0°, 180°]$ 内的最短弧长（处理 $359° \leftrightarrow 1°$ 跨越 $0°$ 的情况）
- $k_{\text{turn}}$ 为转向惩罚系数（建议默认值 **30**）

> **设计意图**：$k_{\text{turn}}$ 不应过大——转向代价是"打破平局"的次要因素，不应压倒安全/进攻考量。180° 转向代价 = 30，约等于一个对手在身边 30cm 处的影响。

### 3.4 综合评分

$$S_{\text{total}}(\theta) = S(\theta) + C_{\text{turn}}(\theta)$$

评分越低，方向越优。此评分在射门（§4.1）和传球（§4.2）中均使用，但各自动作会限制 $\theta$ 的搜索范围。

---

## 4. 动作评估与级联选择

决策帧率为 10Hz，即每 100ms 执行一次完整流程。实际是否调用的决定由外部模块判定并调用本模块。

### 4.0 级联架构

动作按优先级**级联评估**，命中即返回。最后一个动作为 **fallback**（无需评估，直接采纳），保证模块永远有输出。

**NORMAL 模式**：
```
SHOOT → (miss) → PASS → (miss) → RETREAT (fallback, 直接采纳)
```

**AGGRESSIVE 模式**：

```
SHOOT → (miss) → PASS → (miss) → FORCED_ATTACK (fallback, 直接采纳)
```

**DRIBBLE模式**：

```
SHOOT → (miss) → PASS → (miss) → DRIBBLE (fallback, 直接采纳)
```

### 4.0.1 区域感知策略

势场参数和搜索角度范围不是全局统一的——球在不同区域面临不同的物理约束（边线出界、底线出界），需要不同的策略参数。

**四区域定义**（以球位置分类，attack_right=true 的情况）：

```
CENTER:    |x| ≤ 350 且 |y| ≤ 200     — 中央开阔地
SIDELINE:  |y| > 200 且 x ≤ 350        — 两侧边线走廊
GOAL_LINE: x > 350 且 |y| ≤ 200        — 对方禁区前
CORNER:    x > 350 且 |y| > 200        — 对方角旗区
```

**搜索范围基公式**（适用于 DRIBBLE、方向搜索等 fallback 动作）：

$$\text{搜索范围} = [\theta_{\text{interval\_start}} - \text{pad}_{\text{center}},\; \theta_{\text{interval\_end}} + \text{pad}_{\text{outward}}]$$

球门柱夹角 $\theta_{\text{interval}}$（即 goal_interval）给出了"入网方向"的几何约束。向外扩展 **pad_center**（朝向场地中央侧）和 **pad_outward**（朝向界外侧）得到实际搜索区间。**pad_center** 与 **pad_outward** 的分配方式取决于球在上下半场：

- **上半区**（$y > 0$）：左门柱（$y=65$）在角度区间中为 end 侧 → **end 侧接 pad_outward**，start 侧接 pad_center
- **下半区**（$y < 0$）：右门柱（$y=-65$）在角度区间中为 start 侧 → **start 侧接 pad_outward**，end 侧接 pad_center

Y-钳位：球在上半区时剔除所有 $\theta > 0°$ 的方向（朝边线出界）；下半区剔除所有 $\theta < 0°$ 的方向。

**四区参数表**：

| 参数 | CENTER | SIDELINE | GOAL_LINE | CORNER |
|------|--------|----------|-----------|--------|
| pad_center（朝向中央） | 70° | 70° | 30° | 50° |
| pad_outward（朝向界外） | 70° | 70° | 0° | 0° |
| Y-钳位 | 否 | 是 | 否 | 是 |
| shoot_min_window | 10° | 10° | 10° | 5° |
| pass_margin_advantage | 25 | 25 | 10 | 25 |
| retreat_exclude_cone | 30° | 60° | 30° | 45° |

**四区 fallback 行为**：

```
CENTER:
  mode NORMAL → RETREAT (全向 - 球门锥 30°)
  mode AGGRESSIVE → FORCED_ATTACK (goal_interval 内搜)
  mode DRIBBLE → DRIBBLE (goal_interval 扩展 ±70°)

SIDELINE:
  mode NORMAL → RETREAT (全向 - 球门锥 60°, 加宽锥避免退向边线)
  mode AGGRESSIVE → FORCED_ATTACK (goal_interval)
  mode DRIBBLE → DRIBBLE (goal_interval 扩展 ±70°, Y-钳位)

GOAL_LINE:
  mode NORMAL → RETREAT
  mode AGGRESSIVE → FORCED_ATTACK (goal_interval)
  mode DRIBBLE → DRIBBLE (goal_interval 扩展仅朝内侧 30°, pad_outward=0°)

CORNER:
  所有 mode → 方向搜索 (goal_interval 扩展朝内侧 50°, pad_outward=0°, Y-钳位)
              无可行性阈值，取区间内 S_total 最低方向，语义="从角旗区把球做到门前"
```

### 4.1 射门评估

#### 4.1.1 角度范围限制

仅考虑对方球门两柱对应的角度区间 $[\theta_L, \theta_R]$（球到左右门柱的连线角度）。若球门视角过窄（如 < 2°），维持原区间不变。

当球进入对方禁区附近时，球门视角可能极大（甚至 > 180°），此时采样步长可动态加宽（如 10°），保证性能。

#### 4.1.2 离散采样

在 $[\theta_L, \theta_R]$ 内，以步长 $\Delta\theta_{\text{sample}}$（建议 5°）采样，对每个采样角度 $\theta$ 计算综合评分 $S_{\text{total}}(\theta)$（§3.4）。

若球门视角过宽（如禁区前沿 > 120°），步长可动态加宽至 10°，保证性能。

#### 4.1.3 可行区间提取与合并

对于每个采样角度 $\theta$，判定其是否为**可行方向**：

$$\text{可行} \iff S_{\text{total}}(\theta) < \tau_{\text{shoot}}$$

其中 $\tau_{\text{shoot}}$ 为射门可行阈值（建议默认值 **15**，即总势能 < 15 才视为安全射门路线。值越低越保守，实际调参中 15 比初始设计的 20 更严格，可减少"穿过对手射门"的情况）。

**操作步骤**：

1. 遍历所有采样角度，标记可行 / 不可行，得到一组连续的**可行弧段**
2. 将间距 $\leq \delta_{\text{merge}}$（建议 15°，即 3 个步长）的相邻弧段**合并**
3. 取**总跨度最大**的弧段作为射门推荐方向
4. 若最大弧段跨度 $< \theta_{\min}$（最小射门窗口，建议 10°），则**射门放弃（SHOOT MISS）**，进入下一级联

**输出**：弧段的起止角度 $[\theta_{\text{start}}, \theta_{\text{end}}]$。

#### 4.1.4 力度决策

力度决策规则以 YAML 配置文件形式管理（`power_rules.yaml`），便于调参。

**决策因子**：

| 因子 | 含义 | 取值 |
|------|------|------|
| `dist_to_goal` | 球到对方球门中心的距离 | cm |
| `shoot_window_width` | 可行弧段跨度（§4.1.3） | 度 |
| `min_opp_dist` | 沿射门方向最近的对手距离 | cm |

**规则结构**（`power_rules.yaml`）：

```yaml
# power_rules.yaml — 射门力度决策规则
# 规则按顺序匹配，命中即返回

rules:
  - name: "近距离大力射门"
    conditions:
      dist_to_goal__lt: 200        # 距离 < 200cm
      shoot_window_width__gt: 20   # 窗口 > 20°
    power: HARD

  - name: "窄角度射门"
    conditions:
      shoot_window_width__lt: 15   # 窗口 < 15°
    power: SOFT                     # 精度优先

  - name: "对手逼近"
    conditions:
      min_opp_dist__lt: 80         # 最近对手 < 80cm
    power: HARD                     # 抢在封堵前发力

  - name: "中距离常规射门"
    conditions:
      dist_to_goal__lt: 400
    power: MEDIUM

  - name: "远距离射门"
    conditions: {}                  # 无条件匹配（兜底）
    power: HARD                     # 远射需发力
```

**语义**：
- `SOFT`：精度优先，球速低，适合窄角度推射或近距离巧射
- `MEDIUM`：均衡，适合中距离常规射门
- `HARD`：力量优先，球速高，适合远射或抢射

### 4.2 传球评估

#### 4.2.1 设计理念

队友吸引势场已隐式编码了所有信息：
- **路径安全性**：对手排斥势沿路径抬高能量 → 自动远离有对手的方向
- **队友可达性**：队友处的吸引势阱拉低能量 → 自动偏好指向队友的方向
- **队友开放性**：若队友身边对手密集，势能在队友位置高，削弱吸引效果 → 自动避开被盯防的队友
- **队友群处理**：多个队友在同一方向时，势阱叠加产生更强的吸引力 → 自动偏好"队友群"方向

**因此不叠加显式的 "openness bonus" 或 "forward bonus"——这些都是势场已编码的信息。**

#### 4.2.2 评估流程

**步骤 1：筛选候选队友**

对每个队友 $T_j$：
1. 计算从球 $B$ 到队友位置的全局角度 $\theta_j = \operatorname{atan2}(T_j.y - B.y,\; T_j.x - B.x)$
2. 计算进攻优势函数（§6）在队友位置的值：$A_j = \text{advantage}(T_j.\text{pos})$
3. 若 $A_j > \text{advantage}(B) + \text{margin\_advantage}$，队友**通过**进攻条件筛选；否则剔除

**步骤 2：为每个通过筛选的队友评估传球方向**

对队友 $j$，在 $\theta_j$ 附近搜索最优传球方向：

- 搜索范围：$[\theta_j - \Delta\theta_{\text{pass}}, \theta_j + \Delta\theta_{\text{pass}}]$（建议 $\Delta\theta_{\text{pass}} = 15°$）
- 步长：与射门一致（5°）
- 对每个搜索角度 $\theta$，计算综合评分 $S_{\text{total}}(\theta)$（§3.4）
- 取队友 $j$ 方向的最优评分：$S_j^* = \min_{\theta \in [\theta_j - \Delta, \theta_j + \Delta]} S_{\text{total}}(\theta)$

**步骤 3：选择最优传球目标**

- 取 $S^* = \min_j S_j^*$，对应最优队友 $j^*$
- 若 $S^* < \tau_{\text{pass}}$（传球可行阈值，建议默认值 **30**），则**传球成立**
- 输出：$[\theta_{j^*} - \Delta\theta_{\text{pass}}, \theta_{j^*} + \Delta\theta_{\text{pass}}]$ 作为推荐角度区间，力度 `SOFT`（传球优先精度）

**步骤 4：无人可选**

- 若所有队友均未通过进攻条件（步骤 1），或最优评分 $S^* \ge \tau_{\text{pass}}$ → **PASS MISS**，进入 fallback

#### 4.2.3 传球前置条件：队友进攻条件必须优于持球者

**问题**：若传给进攻条件不如自己的队友，而队友的决策模块也遵循相同逻辑（"能射则射、不能则传"），就会形成"你传给我，我传给你"的乒乓循环。

**方案**：为每个位置定义一个轻量级的**进攻优势函数** `advantage(p)`，队友必须**显著优于**持球者，传球才成立。

**判定规则**：
```
若 advantage(T_target.pos) > advantage(ball_pos) + margin_advantage:
    → 队友进攻条件显著优于我，传球合法
否则：
    → 剔除该队友，尝试次优方向 / 次优队友
    → 全部队友均不合法 → PASS MISS → fallback
```

其中 `margin_advantage`（建议 20~30，等效 20~30cm 的距离优势）防止在几乎相等条件下传球引发乒乓。

**设计直觉**：

| 场景 | 判定 | 理由 |
|------|------|------|
| 队友在我身后，防守压力不比我低 | ❌ 剔除 | 回传无意义，给对方时间重组防线 |
| 队友在我前方，哪怕防守压力相当 | ✅ 通过 | 向前推进，更靠近球门 |
| 队友与我平行，但他身边空旷得多 | ✅ 通过 | 转移进攻点，打破防守结构 |
| 我在前场被多人包夹，队友都在身后密集区 | ❌ 全部剔除 | → 强行进攻/后撤，而非无效回传 |
| 队友在我前方但被 3 人盯防 | ❌ 剔除（U_rep 高） | 传过去他立刻丢球 |

### 4.3 后撤（NORMAL 模式 fallback）

后撤是 NORMAL 模式的最后一个级联动作，**无需评估阈值**，直接计算最优方向并返回。语义为"退到安全区域，等待下一次进攻机会"。

**关键设计选择**：不硬性限制"只能往后方走"。侧方空档同样是有效的撤退路线。

**算法**：

1. **搜索范围**：全方向 $360°$，仅排除**指向对方球门的窄锥**（若该方向可行，射门/传球阶段已命中，不会走到后撤）：
   - 设对方球门中心方向为 $\theta_{\text{goal}} = \operatorname{atan2}(C_{\text{opp}}.y - B.y,\; C_{\text{opp}}.x - B.x)$
   - 排除 $[\theta_{\text{goal}} - \theta_{\text{exclude}}, \theta_{\text{goal}} + \theta_{\text{exclude}}]$
   - $\theta_{\text{exclude}}$ 取决于区域（§4.0.1）：CENTER/GOAL_LINE 为 30°，SIDELINE 为 60°，CORNER 为 45°
   - 其余角度全部纳入搜索——**侧方和斜后方由势场自动评估优劣**

2. **采样**：步长 10°（对精度要求低，可加粗），计算每个方向的 $S_{\text{total}}(\theta)$

3. **选最优**：取 $S_{\text{total}}(\theta)$ 最低的方向 $\theta^*$

4. **输出**：角度区间 $[\theta^* - 15°, \theta^* + 15°]$，力度 `SOFT`（控球优先）

> **设计直觉**：己方球门排斥势 $U_{\text{goal\_own}}$ 阻止过于靠近己方球门；对手排斥势 $U_{\text{opp}}$ 自动避开有对手的方向；对方球门吸引势 $U_{\text{goal\_opp}}$ 对斜前方保留一定引力。**势场本身就会选出最安全的空档**——无论该空档在后方、侧方还是斜前方。例如侧翼大片空档时，$U_{\text{opp}}$ 为零，势场自然会选中它。

### 4.4 强行进攻（AGGRESSIVE 模式 fallback）

强行进攻是 AGGRESSIVE 模式的最后一个级联动作，**无需评估阈值**。语义为"不计代价向球门强行射门"。

**算法**：

1. **搜索范围**：限定在**球门柱夹角区间**（goal_interval）内——与射门评估使用相同的几何约束，但不设可行性阈值。因为"强行进攻"就是强行射门，所有方向都应该指向球门。

2. **采样**：步长 5°，计算每个方向的 $S_{\text{total}}(\theta)$

3. **选最优**：取 $S_{\text{total}}(\theta)$ 最低的方向 $\theta^*$——**即使 $S_{\text{total}} \gg 0$ 也接受**（"不计代价"意味着不设势能阈值）

4. **输出**：角度区间 $[\theta^* - 10°, \theta^* + 10°]$，力度 `HARD`

> **与后撤的区别**：后撤避开对方球门方向，强行进攻只搜球门柱夹角（即射门范围），且不设评分阈值。

### 4.5 带球前进（DRIBBLE 模式 fallback）

带球前进是 DRIBBLE 模式的最后一个级联动作，**无需评估阈值**。语义为"根据球所在区域搜索最安全的带球方向"。

**算法**：

1. **搜索范围**：基于**球门柱夹角区间**（goal_interval），按区域（§4.0.1）扩展：
   - CENTER：$\text{interval} \pm 70°$（开阔地，前后兼顾）
   - SIDELINE：$\text{interval} \pm 70°$ + Y-钳位（剔除指向边线的方向）
   - GOAL_LINE：$\text{interval} \pm 30°$ 仅朝内侧（$\text{pad}_{\text{outward}} = 0°$，门柱外的方向无意义）
   - CORNER：$\text{interval} \pm 50°$ 仅朝内侧 + Y-钳位（角旗向禁区切）

2. **采样距离更短**：带球是近距离行为，采样距离调整为 $[20, 40, 60, 90, 130, 180]$ cm（比射门/传球短），权重使用反距离 $w_k = 1 / d_k$（与射门一致）

3. **采样**：步长 5°，计算每个方向的 $S_{\text{total}}(\theta)$

4. **选最优**：取 $S_{\text{total}}(\theta)$ 最低的方向 $\theta^*$

5. **输出**：角度区间 $[\theta^* - 20°, \theta^* + 20°]$（较宽的区间，给带球控制器更多自由度），力度 `SOFT`

---

## 5. 模式切换

黑板提供 `mode` 参数：

- `NORMAL`：射门 → 传球 → 后撤（fallback）
- `AGGRESSIVE`：射门 → 传球 → 强行进攻（fallback）
- `DRIBBLE`：射门 → 传球 → 带球前进（fallback）

级联评估见 4.0 节。

---

## 6. 进攻优势函数

### 6.1 目的

§4.2.3 中引用 `advantage(p)` 函数，用于判断队友的进攻条件是否**显著优于**持球者，避免无效的乒乓回传。

### 6.2 定义

$$\text{advantage}(p) = -\;\text{dist}(p, C_{\text{opp}}) - k_{\text{opp\_density}} \cdot n_{\text{opp}}(p, R_{\text{adv}})$$

其中：
- $\text{dist}(p, C_{\text{opp}})$：位置 $p$ 到**对方球门中心**的欧氏距离（cm）
- $n_{\text{opp}}(p, R_{\text{adv}})$：以 $p$ 为圆心、$R_{\text{adv}}$ 为半径内的对手数量（建议 $R_{\text{adv}} = 100$ cm）
- $k_{\text{opp\_density}}$：每个附近对手等效的"距离劣势"（建议 **30** cm/人）

### 6.3 直觉

| 分量 | 贡献 | 含义 |
|------|------|------|
| $-\text{dist}$ | 负值，越近球门越大 | 离对方球门越近 → 进攻条件越好 |
| $-k_{\text{opp\_density}} \cdot n_{\text{opp}}$ | 惩罚项 | 身边对手越多 → 进攻条件越差 |

- 对方禁区前沿空旷处：$\text{advantage} \approx -100$（距离近 + 无人盯防）
- 中圈附近有 2 人包夹：$\text{advantage} \approx -450 - 60 = -510$（距离远 + 被包夹）
- 队友比持球者 advantage 高出 25+ → 传球合法（`margin_advantage = 25`，等效 25cm 距离优势）

### 6.4 与势场的关系

`advantage(p)` 与总势场 $U(p)$ 概念相关但**不同**：
- $U(p)$ 用于**方向评分**，编码了所有势场要素（球门吸引/排斥、对手、队友），是精细的局部评分
- $\text{advantage}(p)$ 用于**传球前置条件**，只关心"这个位置的进攻条件如何"，不关心队友在哪里（传球方向评分另行处理）

保持两者独立可避免循环依赖：传球方向评分考察的是"把球踢向 $\theta$ 方向是否安全"，而 advantage 考察的是"这个队友拿到球之后，他的处境是否比我更好"。

### 6.5 与决策本体的一致性

**优势函数充当单向阀**，与级联决策形成闭环一致性：

假设 A 持球，传给 B：

1. A 传球前验证：`advantage(B) > advantage(A) + margin` ✅
2. B 接球后运行决策本体，若 B 考虑回传 A：
   - 验证：`advantage(A) > advantage(B) + margin` ❌
   - 原因：由步骤 1 知 `advantage(B) - advantage(A) > margin > 0`
   - 因此 `advantage(A) < advantage(B) - margin < advantage(B) + margin`
   - **A 被优势函数自动剔除，不会形成乒乓**
3. B 只能传给 advantage 更高的队友 C（继续向前推进），或自行射门

**关键性质**：球只能沿 advantage **递增**的方向流动（即向对方球门推进）。优势函数是全队共享的全局排序——它和每个队员独立运行的决策本体在数学上自洽，不需要跨机器人协调。

> **注意区分两层筛选**：优势函数是传球**前置条件的门禁**（粗筛，防止回传/无效传），方向评分 $S_{\text{total}}(\theta)$ 是**通过门禁后的精细选择**（细选，找出最安全的具体方向）。两者的角色不重叠。

---

## 7. 配置规范

所有可调参数集中在 YAML 配置文件中管理，便于调参和不同场地规格适配。

### 7.1 场地参数 `field.yaml`

```yaml
# field.yaml — 场地规格
field:
  x_min: -450
  x_max: 450
  y_min: -300
  y_max: 300
  length_cm: 900       # x_max - x_min
  width_cm: 600        # y_max - y_min

# 对方球门（攻击目标），两柱坐标
opponent_goal:
  left_post:  [450, 65]
  right_post: [450, -65]
  # 球门宽度 130cm，中心 (450, 0)

# 己方球门
own_goal:
  left_post:  [-450, 65]
  right_post: [-450, -65]
```

> **设计要点**：球门坐标、场地范围均从配置文件读取，不硬编码。后续更换场地规格（如 6m×4m 小型场）只需替换 YAML 文件。

### 7.2 算法参数 `advisor_config.yaml`

```yaml
# advisor_config.yaml — 算法可调参数

# --- 势场强度 ---
potential:
  k_att: 5000            # 对方球门吸引系数
  k_rep: 5000            # 己方球门排斥系数
  epsilon: 50            # 距离倒数防除零常数 (cm)
  U_opp_max: 700         # 单个对手排斥势峰值（平方衰减，需提高峰值补偿）
  U_team_max: 700        # 单个队友吸引势深度（平方衰减，与对手对称）
  k_sideline: 2000       # 侧边线 (y方向) 排斥系数
  eps_sideline: 20       # 侧边线软化距离 (cm)

# --- 方向评分 ---
direction_scoring:
  sample_distances: [30, 60, 100, 150, 200, 280, 380, 500]  # cm
  weight_mode: "inverse_distance"  # "inverse_distance" | "exponential"
  weight_exp_D: 200      # 仅 exponential 模式使用 (cm)
  k_turn: 30             # 转向代价系数

# --- 射门 ---
shoot:
  sample_step: 5         # 采样步长 (°)
  wide_angle_threshold: 120  # 球门视角超过此值加宽步长 (°)
  wide_sample_step: 10   # 宽视角时的步长 (°)
  tau_shoot: 15          # 射门可行阈值 (S_total < tau 才视为安全)
  min_window: 10         # 最小射门窗口 (°)
  merge_gap: 15          # 相邻可行弧段合并间距 (°)

# --- 射门力度 ---
power_rules:
  config_file: "power_rules.yaml"  # 力度规则文件路径（格式见 §4.1.4）

# --- 传球 ---
pass:
  delta_theta: 15        # 传球方向搜索半宽 (°)
  tau_pass: 30           # 传球可行阈值
  power: "SOFT"

# --- 进攻优势 ---
advantage:
  R_adv: 100             # 对手密度统计半径 (cm)
  k_opp_density: 30      # 每个对手等效距离劣势 (cm)
  margin_advantage: 25   # 队友至少优于持球者多少才传球

# --- 后撤 ---
retreat:
  sample_step: 10        # 采样步长 (°)
  exclude_cone: 30       # 排除对方球门方向 ±30° 锥形
  interval_half_width: 15  # 输出角度区间半宽 (°)
  power: "SOFT"

# --- 强行进攻 ---
forced_attack:
  sample_step: 5
  search_half_plane: 90  # 搜索对方球门方向 ±90°
  interval_half_width: 10
  power: "HARD"

# --- 带球 ---
dribble:
  sample_step: 5
  search_half_plane: 70  # 搜索进攻方向 ±70°（比强行进攻的 90° 窄，保证前进性）
  sample_distances: [20, 40, 60, 90, 130, 180]  # 比射门短
  interval_half_width: 20
  power: "SOFT"

# --- 性能 ---
performance:
  max_time_ms: 100       # 硬时限
  # grid_cache: 暂不实现——球员坐标动态变化，单次决策内缓存收益有限
```

### 7.3 参数文件组织

```
config/
  field.yaml              # 场地规格
  advisor_config.yaml     # 算法参数（上述全部）
  power_rules.yaml        # 射门力度规则（§4.1.4）
```

算法初始化时读取 `advisor_config.yaml`，其中引用 `power_rules.yaml` 路径。场地参数独立文件，方便切换不同规格场地进行测试。

---

## 8. 实现注意事项

### 8.1 点到球门线段的距离计算

```python
def dist_to_segment(p: Vec2, A: Vec2, B: Vec2) -> float:
    """Minimum Euclidean distance from point p to segment AB."""
    ab = B - A
    ap = p - A
    t = max(0.0, min(1.0, dot(ap, ab) / dot(ab, ab)))
    nearest = A + t * ab
    return norm(p - nearest)
```

此函数用于计算 $d_{\text{goal}}(p, G_L, G_R)$（§2.2），是双方球门势场的基础。

### 8.2 势场网格缓存

每次决策需在多个采样点评估 $U(p)$（8 方向 × 10 采样点 = 80 次评估）。若对手/队友数量多（如 6v6 共 10 个其他球员），每个点需遍历所有球员计算距离 → 开销可能超 100ms。

**方案**：以球 $B$ 为中心，在 $R_{\text{cache}}$ 半径（如 500cm）内建立间距为 `grid_resolution`（10cm）的网格，预计算每个网格点的 $U(p)$ 并缓存。采样时查最近网格点即可。

- 网格规模：$100 \times 100 = 10,000$ 个点，每个点遍历所有球员 → 在 Python 中约 1~5ms
- 采样时查表 O(1)，80 次采样 → < 1ms
- 总开销远低于 100ms 时限

> **备选**：若性能实测无问题，也可直接逐点计算（代码更简洁）。先用直接计算实现，性能测试不通过再加缓存。

### 8.3 角度归一化

所有角度统一归一化到 $[-180°, +180°)$，接口与 `KickStrategyOutput` 一致：

```python
def norm_angle(a: float) -> float:
    while a >= 180.0: a -= 360.0
    while a < -180.0: a += 360.0
    return a
```

特别注意：
- 区间 $[\theta_{\text{start}}, \theta_{\text{end}}]$ 可能跨越 $\pm 180°$ 边界（如 $[170°, -170°]$），取中点需用 `safe_mid_angle()`（参考 `kick_strategy.py`）
- 角度差计算使用最短弧长

### 8.4 调试与可视化接口

算法本体应提供可选的调试输出，便于定位问题：

```python
@dataclass
class AdvisorDebugInfo:
    shoot: Optional[ShootDebug]    # 射门评估详情（含各弧段、评分）
    pass_: Optional[PassDebug]     # 传球评估详情（含各队友评分）
    fallback: FallbackDebug        # fallback 评估详情
    potential_at_ball: float       # 球位置的总势能
    timing_ms: float               # 本次决策耗时
    chosen_action: str             # 最终选择的动作
```

测试脚本可据此绘制：
- 势场热力图 + 球/球员位置叠加
- 各方向 $S_{\text{total}}(\theta)$ 的极坐标曲线
- 射门可行弧段的高亮标记

### 8.5 边界与极端情况

| 场景 | 处理方式 |
|------|----------|
| 球在对方球门线后方（$x_B > x_{\text{opp\_goal}}$） | 球已出底线，$U_{\text{goal\_opp}}$ 钳位为 $-k_{\text{att}}$（已到达球门），其余势场正常计算 |
| 球在己方球门线后方 | 同上，$U_{\text{goal\_own}}$ 钳位为 $+k_{\text{rep}}$ |
| 球在场外（边线外） | 势场正常计算（坐标允许超出场地），方向评分照常；实际踢球由执行模块判断合法性 |
| 场上无对手 | 对手排斥势贡献为 0，方向评分完全由球门吸引 + 转向代价主导 |
| 场上无队友 | 传球阶段直接 MISS，进入 fallback |
| 对手/队友位置与球重叠（距离为 0） | 距离钳位到 $\epsilon$（50cm），避免除零和势能无穷大 |
| 对方球门视角 < 2°（极远或极偏） | 维持原球门角度区间不变，采样步长不调整 |
| N 个对手完全包围球（所有方向均被阻挡） | 射门、传球连续 MISS，进入 fallback（后撤/强行进攻/带球） |

### 8.6 势场半径个性化

* 每个对手和队友的势场半径 $\sigma$ 由外部模块传入：
  - 正在快速移动的对手 → $\sigma$ 更大（威胁范围扩大）
  - 站桩中锋 → $\sigma$ 更大（身体覆盖范围大）
  - 边路队友 → $\sigma$ 可更大（传球容差大）
* 本模块**不负责计算** $\sigma$，仅使用传入值。

---

## 9. 测试方案

### 9.1 测试架构

* **算法本体**：`striker_action_advisor.py`
* **测试文件**：`test_advisor.py`
* **测试用例**：YAML 格式，支持批量读取、批量测试
* **可视化**：matplotlib 绘制，保存为 PNG

### 9.2 测试用例格式

```yaml
# test_cases.yaml
test_cases:
  - name: "空旷场地_正面射门"
    world:
      ball_pos: [200, 0]
      robot_heading: 0
      mode: NORMAL
      teammates: []
      opponents: []
    expected:
      action: SHOOT
      # 可选：期望区间大致范围

  - name: "对手封堵_被迫传球"
    world:
      ball_pos: [200, 0]
      robot_heading: 0
      mode: NORMAL
      teammates:
        - { pos: [250, 50], sigma: 60, id: 1 }
      opponents:
        - { pos: [300, 0], sigma: 80 }    # 对手封住射门路线
    expected:
      action: PASS

  # ... 更多场景
```

### 9.3 需重点测试的场景

1. 正面射门（空旷）
2. 对手封堵射门路线 → 被迫传球
3. 传球路线也有对手 → fallback（后撤/强行进攻）
4. 边界附近（球在边线/底线）
5. 极窄射门角度（球在球场侧边）
6. 多个对手密集防守
7. 队友群（多个队友在同一方向）
8. 时序一致性（连续帧输入，检查输出是否平滑）
9. 性能测试（100ms 硬时限，极端场景下对手/队友数量多的情况）
