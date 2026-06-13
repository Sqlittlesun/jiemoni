"""
StrikerActionAdvisor — potential-field-based kick direction recommendation.

Implements the cascade decision pipeline described in prd.md:
    SHOOT → PASS → fallback (RETREAT / FORCED_ATTACK / DRIBBLE)

Uses a hybrid discrete-continuous artificial potential field:
  - opponents / teammates: discrete flat-top (constant within sigma)
  - goals: continuous inverse-distance (to goal-line *segment*)

All angles are in degrees, global coordinate system (θ=0° = +x).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import yaml

from kick_strategy import (
    KickStrategy,
    KickStrategyInput,
    KickStrategyOutput,
    PlayerInfo,
    Vec2,
    safe_mid_angle,
)


# ====================================================================
# Helpers
# ====================================================================

def norm_angle(a: float) -> float:
    """Normalize angle to [-180, 180)."""
    while a >= 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def angle_diff(a: float, b: float) -> float:
    """Shortest arc distance between two angles (degrees), result in [0, 180]."""
    d = abs(a - b) % 360.0
    return d if d <= 180.0 else 360.0 - d


def dist(p: Vec2, q: Vec2) -> float:
    """Euclidean distance between two points (cm)."""
    return math.hypot(p.x - q.x, p.y - q.y)


def dist_to_segment(p: Vec2, A: Vec2, B: Vec2) -> float:
    """Minimum Euclidean distance from point p to segment AB."""
    abx, aby = B.x - A.x, B.y - A.y
    apx, apy = p.x - A.x, p.y - A.y
    dot_ab_ab = abx * abx + aby * aby
    if dot_ab_ab < 1e-12:
        return dist(p, A)
    t = (apx * abx + apy * aby) / dot_ab_ab
    t = max(0.0, min(1.0, t))
    near_x = A.x + t * abx
    near_y = A.y + t * aby
    return math.hypot(p.x - near_x, p.y - near_y)


def midpoint(A: Vec2, B: Vec2) -> Vec2:
    """Return the midpoint of segment AB."""
    return Vec2((A.x + B.x) / 2.0, (A.y + B.y) / 2.0)


# ====================================================================
# Zone config — per-region behaviour parameters
# ====================================================================

ZONE_CENTER = "CENTER"      # |x| ≤ 350, |y| ≤ 200  — 中央开阔地
ZONE_SIDELINE = "SIDELINE"  # |y| > 200, x ≤ 350    — 侧边线走廊
ZONE_GOAL_LINE = "GOAL_LINE" # x > 350, |y| ≤ 200   — 禁区前
ZONE_CORNER = "CORNER"      # x > 350, |y| > 200    — 角旗区

# (pad_center, pad_outward, clamp_y, min_window, margin_adv, retreat_exclude)
# pad_center: 朝向场地中央侧的扩展角度
# pad_outward: 朝向界外侧的扩展角度
# clamp_y: 是否剔除向边线的方向
ZoneParam = Tuple[float, float, bool, float, float, float]

ZONE_PARAMS: dict[str, ZoneParam] = {
    ZONE_CENTER:    (70.0, 70.0, False, 10.0, 25.0, 30.0),
    ZONE_SIDELINE:  (70.0, 70.0, True,  10.0, 25.0, 60.0),
    ZONE_GOAL_LINE: (30.0,  0.0, False, 10.0, 10.0, 30.0),
    ZONE_CORNER:    (50.0,  0.0, True,   5.0, 25.0, 45.0),
}


def _detect_zone(ball: Vec2) -> str:
    """Classify ball position into one of four field zones."""
    x, y = ball.x, ball.y
    if x > 350.0:
        return ZONE_CORNER if abs(y) > 200.0 else ZONE_GOAL_LINE
    if abs(y) > 200.0:
        return ZONE_SIDELINE
    return ZONE_CENTER


def _search_interval(
    interval: Tuple[float, float],
    pad_center: float, pad_outward: float, ball_y: float,
    clamp_y: bool,
) -> Tuple[float, float]:
    """Extend *interval* — center side gets *pad_center*, outward gets *pad_outward*.

    ``clamp_y`` cuts off angles that point toward the near sideline.
    """
    if ball_y > 0.0:
        lo = interval[0] - pad_center
        hi = interval[1] + pad_outward
    elif ball_y < 0.0:
        lo = interval[0] - pad_outward
        hi = interval[1] + pad_center
    else:
        expand = (pad_center + pad_outward) * 0.5
        lo = interval[0] - expand
        hi = interval[1] + expand

    if clamp_y:
        if ball_y > 0.0:
            hi = min(hi, 0.0)      # 上半区：只搜 ≤ 0°
        elif ball_y < 0.0:
            lo = max(lo, 0.0)      # 下半区：只搜 ≥ 0°

    return lo, hi


# ====================================================================
# Config
# ====================================================================

@dataclass
class AdvisorConfig:
    """Tunable parameters for StrikerActionAdvisor, with sensible defaults."""

    # --- potential field -------------------------------------------------
    k_att: float = 5000.0
    k_rep: float = 5000.0
    epsilon: float = 50.0
    U_opp_max: float = 100.0
    U_team_max: float = 60.0
    k_sideline: float = 2000.0       # sideline repulsion coefficient
    eps_sideline: float = 20.0       # sideline softening distance (cm)

    # --- direction scoring -----------------------------------------------
    sample_distances: Tuple[float, ...] = (
        30, 60, 100, 150, 200, 280, 380, 500,
    )
    weight_mode: str = "inverse_distance"  # or "exponential"
    weight_exp_D: float = 200.0
    k_turn: float = 30.0

    # --- shoot -----------------------------------------------------------
    shoot_sample_step: float = 5.0
    shoot_wide_angle_threshold: float = 120.0
    shoot_wide_sample_step: float = 10.0
    tau_shoot: float = 15.0
    min_window: float = 10.0
    merge_gap: float = 15.0

    # --- shoot power -----------------------------------------------------
    power_rules_path: str = "config/power_rules.yaml"

    # --- pass ------------------------------------------------------------
    pass_sample_step: float = 5.0
    pass_delta_theta: float = 15.0
    tau_pass: float = 30.0

    # --- advantage -------------------------------------------------------
    R_adv: float = 100.0
    k_opp_density: float = 30.0
    margin_advantage: float = 25.0

    # --- retreat ---------------------------------------------------------
    retreat_sample_step: float = 10.0
    retreat_exclude_cone: float = 30.0
    retreat_interval_half_width: float = 15.0

    # --- forced attack ---------------------------------------------------
    forced_attack_sample_step: float = 5.0
    forced_attack_search_half_plane: float = 90.0
    forced_attack_interval_half_width: float = 10.0

    # --- dribble ---------------------------------------------------------
    dribble_sample_step: float = 5.0
    dribble_search_half_plane: float = 70.0  # narrower than attack to keep forward progress
    dribble_sample_distances: Tuple[float, ...] = (
        20, 40, 60, 90, 130, 180,
    )
    dribble_interval_half_width: float = 20.0

    # --- field -----------------------------------------------------------
    field_x_min: float = -450.0
    field_x_max: float = 450.0
    field_y_min: float = -300.0
    field_y_max: float = 300.0

    # --- performance -----------------------------------------------------
    max_time_ms: float = 100.0
    # TODO(grid_cache): pre-compute U(p) on a coarse grid around the ball
    #   to amortise per-sample cost when N_players is large.


# ====================================================================
# Power rules
# ====================================================================

@dataclass
class PowerRule:
    """Single power-decision rule loaded from YAML."""
    name: str
    conditions: Dict[str, float]  # key: "dist_to_goal__lt" etc.
    power: str                     # "SOFT" | "MEDIUM" | "HARD"


def _load_power_rules(path: str) -> List[PowerRule]:
    """Load power-decision rules from a YAML file."""
    with open(path, "r") as fh:
        raw = yaml.safe_load(fh)
    rules: List[PowerRule] = []
    for entry in raw["rules"]:
        rules.append(PowerRule(
            name=entry["name"],
            conditions=entry.get("conditions", {}),
            power=entry["power"],
        ))
    return rules


def _match_power_rule(rules: List[PowerRule], context: Dict[str, float]) -> str:
    """Return the first matching rule's power."""
    for rule in rules:
        ok = True
        for key, threshold in rule.conditions.items():
            val = context.get(key)
            if val is None:
                ok = False
                break
            if key.endswith("__lt") and not (val < threshold):
                ok = False
            elif key.endswith("__gt") and not (val > threshold):
                ok = False
            elif key.endswith("__lte") and not (val <= threshold):
                ok = False
            elif key.endswith("__gte") and not (val >= threshold):
                ok = False
            # bare key (no suffix) is not used currently
        if ok:
            return rule.power
    return "MEDIUM"  # unreachable if rules file has a catch-all


# ====================================================================
# Advisor
# ====================================================================

class StrikerActionAdvisor(KickStrategy):
    """Potential-field cascade advisor for striker kick decisions.

    Usage::

        advisor = StrikerActionAdvisor()          # use built-in defaults
        advisor = StrikerActionAdvisor("config/advisor_config.yaml")

        inp = KickStrategyInput(...)
        out = advisor.evaluate(inp)
        # out.action_type ∈ {"SHOOT","PASS","RETREAT","FORCED_ATTACK","DRIBBLE"}
    """

    def __init__(self, config_path: Optional[str] = None):
        super().__init__()
        self.cfg = AdvisorConfig()

        if config_path is not None:
            self._load_config_yaml(config_path)

        # Load power rules (may be a relative path — resolved at call site)
        self._power_rules: List[PowerRule] = []
        self._power_rules_loaded = False

    # ------------------------------------------------------------------
    # Config loading
    # ------------------------------------------------------------------

    def _load_config_yaml(self, path: str) -> None:
        with open(path, "r") as fh:
            raw = yaml.safe_load(fh) or {}

        def _assign(section: str, key: str, attr: str = None):
            if section in raw and key in raw[section]:
                setattr(self.cfg, attr or key, raw[section][key])

        pg = "potential"
        _assign(pg, "k_att");          _assign(pg, "k_rep")
        _assign(pg, "epsilon");        _assign(pg, "U_opp_max")
        _assign(pg, "U_team_max");     _assign(pg, "k_sideline")
        _assign(pg, "eps_sideline")

        ds = "direction_scoring"
        _assign(ds, "sample_distances");  _assign(ds, "weight_mode")
        _assign(ds, "weight_exp_D");      _assign(ds, "k_turn")

        sh = "shoot"
        _assign(sh, "sample_step", "shoot_sample_step")
        _assign(sh, "wide_angle_threshold", "shoot_wide_angle_threshold")
        _assign(sh, "wide_sample_step", "shoot_wide_sample_step")
        _assign(sh, "tau_shoot");   _assign(sh, "min_window")
        _assign(sh, "merge_gap")

        pr = "power_rules"
        _assign(pr, "config_file", "power_rules_path")

        pa = "pass"
        _assign(pa, "sample_step", "pass_sample_step")
        _assign(pa, "delta_theta", "pass_delta_theta")
        _assign(pa, "tau_pass")

        ad = "advantage"
        _assign(ad, "R_adv");  _assign(ad, "k_opp_density")
        _assign(ad, "margin_advantage")

        re = "retreat"
        _assign(re, "sample_step", "retreat_sample_step")
        _assign(re, "exclude_cone", "retreat_exclude_cone")
        _assign(re, "interval_half_width", "retreat_interval_half_width")

        fa = "forced_attack"
        _assign(fa, "sample_step", "forced_attack_sample_step")
        _assign(fa, "search_half_plane", "forced_attack_search_half_plane")
        _assign(fa, "interval_half_width", "forced_attack_interval_half_width")

        dr = "dribble"
        _assign(dr, "sample_step", "dribble_sample_step")
        _assign(dr, "search_half_plane", "dribble_search_half_plane")
        _assign(dr, "sample_distances", "dribble_sample_distances")
        _assign(dr, "interval_half_width", "dribble_interval_half_width")

        pe = "performance"
        _assign(pe, "max_time_ms")

    def _ensure_power_rules(self) -> None:
        """Lazy-load power rules on first use."""
        if self._power_rules_loaded:
            return
        try:
            self._power_rules = _load_power_rules(self.cfg.power_rules_path)
        except FileNotFoundError:
            # Fall back to built-in defaults (hard-coded copy of power_rules.yaml)
            self._power_rules = [
                PowerRule("近距离大力射门",
                          {"dist_to_goal__lt": 200, "shoot_window_width__gt": 20},
                          "HARD"),
                PowerRule("窄角度射门",
                          {"shoot_window_width__lt": 15},
                          "SOFT"),
                PowerRule("对手逼近",
                          {"min_opp_dist__lt": 80},
                          "HARD"),
                PowerRule("中距离常规射门",
                          {"dist_to_goal__lt": 400},
                          "MEDIUM"),
                PowerRule("远距离射门", {}, "HARD"),
            ]
        self._power_rules_loaded = True

    # ==================================================================
    # Main entry point
    # ==================================================================

    def evaluate(self, inp: KickStrategyInput) -> KickStrategyOutput:
        """Run the cascade pipeline and return a recommendation."""
        t0 = time.perf_counter()
        zone = _detect_zone(inp.ball_pos)

        # 1. SHOOT
        out = self._try_shoot(inp, zone)
        if out is not None:
            return out

        # 2. PASS
        out = self._try_pass(inp, zone)
        if out is not None:
            return out

        # 3. FALLBACK (always succeeds)
        out = self._fallback(inp, zone)

        elapsed = (time.perf_counter() - t0) * 1000.0
        if elapsed > self.cfg.max_time_ms:
            pass

        return out

    # ==================================================================
    # Potential field
    # ==================================================================

    def _in_field(self, x: float, y: float) -> bool:
        return (self.cfg.field_x_min <= x <= self.cfg.field_x_max and
                self.cfg.field_y_min <= y <= self.cfg.field_y_max)

    def _compute_U(self, p: Vec2, inp: KickStrategyInput) -> float:
        """Evaluate total potential U(p) at point p."""
        u = 0.0

        # --- opponent goal attraction (inverse-distance to segment) ---
        L, R = inp.goal_posts
        d_opp = dist_to_segment(p, L, R)
        u -= self.cfg.k_att / (d_opp + self.cfg.epsilon)

        # --- own goal repulsion ---
        oL, oR = inp.own_goal_posts
        d_own = dist_to_segment(p, oL, oR)
        u += self.cfg.k_rep / (d_own + self.cfg.epsilon)

        # --- sideline repulsion (y-direction only; goals handle x-baselines) ---
        d_sideline = min(
            p.y - self.cfg.field_y_min,
            self.cfg.field_y_max - p.y,
        )
        if d_sideline < 0:
            d_sideline = self.cfg.eps_sideline
        u += self.cfg.k_sideline / (d_sideline + self.cfg.eps_sideline)

        # --- opponent repulsion (quadratic decay: max at center, 0 at sigma) ---
        for opp in inp.opponents:
            d = dist(p, opp.pos)
            if d < opp.sigma:
                t = 1.0 - d / opp.sigma
                u += self.cfg.U_opp_max * t * t

        # --- teammate attraction (quadratic decay: max at center, 0 at sigma) ---
        for team in inp.teammates:
            d = dist(p, team.pos)
            if d < team.sigma:
                t = 1.0 - d / team.sigma
                u -= self.cfg.U_team_max * t * t

        return u

    # ------------------------------------------------------------------
    # Direction scoring
    # ------------------------------------------------------------------

    def _score_direction(
        self,
        theta: float,
        inp: KickStrategyInput,
        sample_distances: Tuple[float, ...],
        weight_mode: str,
        include_turn_cost: bool = True,
    ) -> float:
        """S_total(θ) — weighted ray sum + optional turn cost.

        Parameters
        ----------
        include_turn_cost:
            When True (default), returns S_total = U_sum + C_turn.
            When False, returns only the weighted U_sum, suitable for
            shoot-feasibility checks where turn cost should not gate the
            decision (the robot can turn and then shoot).
        """
        cos_t = math.cos(math.radians(theta))
        sin_t = math.sin(math.radians(theta))
        total = 0.0
        n_valid = 0

        for d in sample_distances:
            x = inp.ball_pos.x + d * cos_t
            y = inp.ball_pos.y + d * sin_t
            if not self._in_field(x, y):
                # x-out-of-field = beyond goal line → skip ("in goal")
                # y-out-of-field = sideline → heavy penalty to avoid OOB
                if self.cfg.field_y_min <= y <= self.cfg.field_y_max:
                    continue
                u = 2.0 * self.cfg.U_opp_max  # 1400 — worse than opponent
            else:
                u = self._compute_U(Vec2(x, y), inp)
            if weight_mode == "inverse_distance":
                w = 1.0 / d
            else:  # exponential
                w = math.exp(-d / self.cfg.weight_exp_D)
            total += w * u
            n_valid += 1

        # --- turn cost (only for ranking / fallback, not shoot feasibility) ---
        if include_turn_cost:
            delta = angle_diff(theta, inp.robot_heading)
            total += self.cfg.k_turn * (delta / 180.0)

        return total

    # ------------------------------------------------------------------
    # Advantage
    # ------------------------------------------------------------------

    def _advantage(self, p: Vec2, inp: KickStrategyInput) -> float:
        """Offensive advantage at position p (§6.2 of prd.md)."""
        goal_center = midpoint(inp.goal_posts[0], inp.goal_posts[1])
        d = dist(p, goal_center)
        n_opp = sum(1 for opp in inp.opponents
                    if dist(p, opp.pos) < self.cfg.R_adv)
        return -d - self.cfg.k_opp_density * n_opp

    # ==================================================================
    # 4.1  SHOOT
    # ==================================================================

    @staticmethod
    def _goal_angle_interval(
        ball: Vec2, post1: Vec2, post2: Vec2,
    ) -> Tuple[float, float]:
        """Return (start, end) degrees, start < end, width ≤ 180°.

        The interval runs CCW from start to end and represents the
        shorter of the two arcs between the goal posts as seen from
        the ball.
        """
        th1 = math.degrees(math.atan2(post1.y - ball.y, post1.x - ball.x)) % 360.0
        th2 = math.degrees(math.atan2(post2.y - ball.y, post2.x - ball.x)) % 360.0
        d12 = (th2 - th1) % 360.0
        if d12 <= 180.0:
            return (th1, th1 + d12)
        else:
            return (th2, th2 + 360.0 - d12)

    def _try_shoot(self, inp: KickStrategyInput,
                   zone: str = ZONE_CENTER) -> Optional[KickStrategyOutput]:
        """Evaluate shoot action.  Returns None (= SHOOT MISS) if
        no feasible arc meets the minimum-window threshold."""
        B = inp.ball_pos
        L, R = inp.goal_posts
        _, _, _, min_window, _, _ = ZONE_PARAMS[zone]

        # 1. goal-post angular interval
        start, end = self._goal_angle_interval(B, L, R)
        width = end - start

        # 2. dynamic sample step
        if width > self.cfg.shoot_wide_angle_threshold:
            step = self.cfg.shoot_wide_sample_step
        else:
            step = self.cfg.shoot_sample_step

        # 3. sample & score
        scores: List[Tuple[float, bool]] = []  # (theta, feasible)
        theta = start
        while theta <= end + 1e-9:
            t_norm = norm_angle(theta)
            s = self._score_direction(
                t_norm, inp, self.cfg.sample_distances, self.cfg.weight_mode,
                include_turn_cost=False,  # feasibility by potential only
            )
            scores.append((t_norm, s < self.cfg.tau_shoot))
            theta += step

        if not scores:
            return None

        # 4. extract contiguous feasible arcs
        arcs: List[Tuple[float, float]] = []
        arc_start = None
        prev_theta = scores[0][0]
        for th, feasible in scores:
            if feasible and arc_start is None:
                arc_start = th
            elif not feasible and arc_start is not None:
                arcs.append((arc_start, prev_theta))
                arc_start = None
            prev_theta = th
        if arc_start is not None:
            arcs.append((arc_start, scores[-1][0]))

        # 5. merge nearby arcs
        arcs = self._merge_arcs(arcs)

        if not arcs:
            return None  # all directions blocked

        # 6. pick largest arc
        best = max(arcs, key=lambda ab: abs(
            (ab[1] - ab[0] + 180.0) % 360.0 - 180.0
        ))  # angular width via modular arithmetic
        best_width = angle_diff(best[0], best[1])
        if best_width < min_window:
            return None

        # 7. power
        goal_center = midpoint(L, R)
        min_opp = self._nearest_opp_on_arc(B, best, inp)
        self._ensure_power_rules()
        ctx = {
            "dist_to_goal": dist(B, goal_center),
            "shoot_window_width": best_width,
            "min_opp_dist": min_opp,
        }
        power = _match_power_rule(self._power_rules, ctx)

        return KickStrategyOutput(
            angle_start=best[0],
            angle_end=best[1],
            power=power,
            action_type="SHOOT",
        )

    def _nearest_opp_on_arc(
        self, B: Vec2, arc: Tuple[float, float], inp: KickStrategyInput,
    ) -> float:
        """Distance to the nearest opponent whose angle from B falls
        within *arc*.  Returns infinity if no opponent in the arc."""
        best = float("inf")
        a0, a1 = arc
        for opp in inp.opponents:
            th = math.degrees(math.atan2(
                opp.pos.y - B.y, opp.pos.x - B.x,
            ))
            # Check whether th lies in [a0, a1] (mod 360)
            # Normalise everything to [0, 360) for comparison
            th360 = th % 360.0
            a0_360 = a0 % 360.0
            a1_360 = a1 % 360.0
            if a1_360 >= a0_360:
                in_arc = a0_360 <= th360 <= a1_360
            else:
                in_arc = th360 >= a0_360 or th360 <= a1_360
            if in_arc:
                d = dist(B, opp.pos)
                if d < best:
                    best = d
        return best

    # ------------------------------------------------------------------
    # 4.1.3  extract / merge arcs
    # ------------------------------------------------------------------

    def _merge_arcs(
        self, arcs: List[Tuple[float, float]],
    ) -> List[Tuple[float, float]]:
        """Merge arcs whose gap is ≤ cfg.merge_gap degrees."""
        if len(arcs) <= 1:
            return arcs
        # Sort by start angle (normalised to [-180, 180))
        sorted_arcs = sorted(arcs, key=lambda ab: ab[0])
        merged: List[Tuple[float, float]] = [sorted_arcs[0]]
        for a_start, a_end in sorted_arcs[1:]:
            prev_start, prev_end = merged[-1]
            gap = angle_diff(prev_end, a_start)
            if gap <= self.cfg.merge_gap:
                # Merge — keep the wider span
                merged[-1] = (prev_start, a_end)
            else:
                merged.append((a_start, a_end))
        return merged

    # ==================================================================
    # 4.2  PASS
    # ==================================================================

    def _try_pass(self, inp: KickStrategyInput,
                  zone: str = ZONE_CENTER) -> Optional[KickStrategyOutput]:
        """Evaluate pass action."""
        B = inp.ball_pos
        _, _, _, _, margin_adv, _ = ZONE_PARAMS[zone]
        my_adv = self._advantage(B, inp)
        candidates: List[Tuple[float, float, int]] = []  # (angle, score, id)

        for team in inp.teammates:
            adv = self._advantage(team.pos, inp)
            if adv <= my_adv + margin_adv:
                continue

            theta_team = math.degrees(math.atan2(
                team.pos.y - B.y, team.pos.x - B.x,
            ))

            best_s = float("inf")
            lo = theta_team - self.cfg.pass_delta_theta
            hi = theta_team + self.cfg.pass_delta_theta
            theta = lo
            while theta <= hi + 1e-9:
                s = self._score_direction(
                    norm_angle(theta), inp,
                    self.cfg.sample_distances, self.cfg.weight_mode,
                )
                if s < best_s:
                    best_s = s
                theta += self.cfg.pass_sample_step

            if best_s < float("inf"):
                candidates.append((theta_team, best_s, team.id))

        if not candidates:
            return None

        best = min(candidates, key=lambda c: c[1])
        if best[1] >= self.cfg.tau_pass:
            return None

        return KickStrategyOutput(
            angle_start=norm_angle(best[0] - self.cfg.pass_delta_theta),
            angle_end=norm_angle(best[0] + self.cfg.pass_delta_theta),
            power="SOFT",
            action_type="PASS",
        )

    # ==================================================================
    # 4.3  RETREAT
    # ==================================================================

    def _retreat(self, inp: KickStrategyInput,
                 zone: str = ZONE_CENTER) -> KickStrategyOutput:
        """Fallback: retreat to the safest open space."""
        B = inp.ball_pos
        _, _, _, _, _, exclude_cone = ZONE_PARAMS[zone]
        goal_dir = math.degrees(math.atan2(
            midpoint(inp.goal_posts[0], inp.goal_posts[1]).y - B.y,
            midpoint(inp.goal_posts[0], inp.goal_posts[1]).x - B.x,
        ))
        best_s = float("inf")
        best_theta = inp.robot_heading  # fallback default

        theta = -180.0
        while theta < 180.0:
            if angle_diff(theta, goal_dir) >= exclude_cone:
                s = self._score_direction(
                    theta, inp,
                    self.cfg.sample_distances, self.cfg.weight_mode,
                )
                if s < best_s:
                    best_s = s
                    best_theta = theta
            theta += self.cfg.retreat_sample_step

        hw = self.cfg.retreat_interval_half_width
        return KickStrategyOutput(
            angle_start=norm_angle(best_theta - hw),
            angle_end=norm_angle(best_theta + hw),
            power="SOFT",
            action_type="RETREAT",
        )

    # ==================================================================
    # 4.4  FORCED ATTACK
    # ==================================================================

    def _forced_attack(self, inp: KickStrategyInput,
                       zone: str = ZONE_CENTER) -> KickStrategyOutput:
        """Fallback: forced shoot toward goal — search within the goal-post
        angle interval, no feasibility threshold (shoot regardless of risk)."""
        B = inp.ball_pos
        L, R = inp.goal_posts

        # 1. goal-post angular interval (same as _try_shoot)
        start, end = self._goal_angle_interval(B, L, R)

        # 2. sample step (independent of shoot, defaults to 5°)
        step = self.cfg.forced_attack_sample_step

        # 3. search within goal-post interval — no threshold
        best_s = float("inf")
        best_theta = (start + end) / 2.0  # fallback: goal centre
        theta = start
        while theta <= end + 1e-9:
            s = self._score_direction(
                norm_angle(theta), inp,
                self.cfg.sample_distances, self.cfg.weight_mode,
            )
            if s < best_s:
                best_s = s
                best_theta = theta
            theta += step

        hw = self.cfg.forced_attack_interval_half_width
        return KickStrategyOutput(
            angle_start=norm_angle(best_theta - hw),
            angle_end=norm_angle(best_theta + hw),
            power="HARD",
            action_type="FORCED_ATTACK",
        )

    # ==================================================================
    # 4.5  DRIBBLE
    # ==================================================================

    def _dribble(self, inp: KickStrategyInput,
                 zone: str = ZONE_CENTER) -> KickStrategyOutput:
        """Fallback: dribble.  Search range depends on zone."""
        B = inp.ball_pos
        L, R = inp.goal_posts
        interval = self._goal_angle_interval(B, L, R)
        pad_c, pad_o, clamp_y, _, _, _ = ZONE_PARAMS[zone]
        lo, hi = _search_interval(interval, pad_c, pad_o, B.y, clamp_y)

        best_s = float("inf")
        best_theta = (interval[0] + interval[1]) * 0.5  # fallback

        theta = lo
        while theta <= hi + 1e-9:
            s = self._score_direction(
                norm_angle(theta), inp,
                self.cfg.sample_distances, self.cfg.weight_mode,
            )
            if s < best_s:
                best_s = s
                best_theta = theta
            theta += self.cfg.dribble_sample_step

        hw = self.cfg.dribble_interval_half_width
        return KickStrategyOutput(
            angle_start=norm_angle(best_theta - hw),
            angle_end=norm_angle(best_theta + hw),
            power="SOFT",
            action_type="DRIBBLE",
        )

    # ==================================================================
    # Fallback dispatcher
    # ==================================================================

    def _fallback(self, inp: KickStrategyInput,
                  zone: str = ZONE_CENTER) -> KickStrategyOutput:
        mode = inp.mode.upper()

        # CORNER: 方向搜索 — 从门柱区间向场地中心扩展，无可行性阈值
        if zone == ZONE_CORNER:
            return self._direction_search(inp, zone)

        if mode == "AGGRESSIVE":
            return self._forced_attack(inp, zone)
        elif mode == "DRIBBLE":
            return self._dribble(inp, zone)
        else:  # NORMAL or unknown
            return self._retreat(inp, zone)

    def _direction_search(self, inp: KickStrategyInput,
                          zone: str) -> KickStrategyOutput:
        """CORNER zone fallback: search expanded goal-interval for the
        safest direction, no feasibility threshold.
        """
        B = inp.ball_pos
        L, R = inp.goal_posts
        interval = self._goal_angle_interval(B, L, R)
        pad_c, pad_o, clamp_y, _, _, _ = ZONE_PARAMS[zone]
        lo, hi = _search_interval(interval, pad_c, pad_o, B.y, clamp_y)

        best_s = float("inf")
        best_theta = (interval[0] + interval[1]) * 0.5
        theta = lo
        while theta <= hi + 1e-9:
            s = self._score_direction(
                norm_angle(theta), inp,
                self.cfg.sample_distances, self.cfg.weight_mode,
            )
            if s < best_s:
                best_s = s
                best_theta = theta
            theta += self.cfg.dribble_sample_step

        hw = self.cfg.dribble_interval_half_width
        return KickStrategyOutput(
            angle_start=norm_angle(best_theta - hw),
            angle_end=norm_angle(best_theta + hw),
            power="SOFT",
            action_type="FORCED_ATTACK",
        )
