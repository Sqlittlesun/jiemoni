"""L1 团队角色仲裁层。

这里根据共享世界模型为每台机器人分配稳定的高层角色，
包含 TTRB 抢球评分、确定性平局处理，以及角色切换迟滞。
"""

from __future__ import annotations

import math
import time
from typing import Optional, Tuple

from team_strategy.types import Agent as AgentState
from team_strategy.types import TeamWorldModel


ROLE_GOALKEEPER = "GOALKEEPER"
ROLE_STRIKER = "STRIKER"
ROLE_SUPPORTER = "SUPPORTER"
ROLE_DEFENDER = "DEFENDER"
ROLE_SEARCHER = "SEARCHER"
ROLE_POSITION = "POSITION"


# 作用：为当前机器人仲裁本 tick 的高层角色，是 L1 团队角色分配的主入口。
# 输入：agent 为本机代理；wm 为共享团队世界模型；last_role 为上一 tick 的本机角色。
# 输出：str，本机本 tick 应执行的角色名称。
def arbitrate_role(agent, wm: TeamWorldModel, last_role: Optional[str]) -> str:
    if wm.self_agent.is_goalkeeper:
        agent._last_best_striker_id = _best_striker_id(agent, wm, last_role)
        return _commit_role(agent, ROLE_GOALKEEPER, force=True)

    if wm.game_state != "STATE_PLAYING":
        return _commit_role(agent, ROLE_POSITION, force=True)

    if _blocked_by_set_play(agent, wm):
        return _commit_role(agent, ROLE_POSITION, force=True)

    if not wm.team_ball_valid or wm.team_ball_xy is None:
        if _is_nearest_searcher(agent, wm):
            return _apply_role_hold(agent, ROLE_SEARCHER, last_role)
        return _apply_role_hold(agent, ROLE_POSITION, last_role)

    best_id = _best_striker_id(agent, wm, last_role)
    agent._last_best_striker_id = best_id

    if best_id == wm.self_agent.number:
        agent._last_striker_id = best_id
        return _apply_role_hold(agent, ROLE_STRIKER, last_role)

    agent._last_striker_id = best_id
    return _apply_role_hold(agent, _non_striker_role(agent, wm), last_role)


# 作用：根据 TTRB 评分从全队中选出最适合抢球/进攻的前锋机器人编号。
# 输入：agent 为本机代理；wm 为共享团队世界模型；last_role 为上一 tick 的本机角色。
# 输出：Optional[int]，最佳前锋机器人编号；球无效或无候选机器人时返回 None。
def _best_striker_id(agent, wm: TeamWorldModel, last_role: Optional[str]) -> Optional[int]:
    if not wm.team_ball_valid or wm.team_ball_xy is None:
        return None

    cfg = agent.get_config().get("team", {}).get("ttrb", {})
    last_striker_id = getattr(agent, "_last_striker_id", None)
    if last_striker_id is None and last_role == ROLE_STRIKER:
        last_striker_id = wm.self_agent.number

    candidates = [
        item
        for item in wm.all_agents
        if item.is_upright and not item.disagree_on_ball
    ]
    if not candidates:
        return None

    scored = []
    for item in candidates:
        ttrb = _calc_ttrb(item, wm.team_ball_xy, cfg, last_striker_id)
        item.ttrb = ttrb
        scored.append((ttrb, item.number))

    scored.sort(key=lambda pair: (pair[0], pair[1]))
    return scored[0][1]


# 作用：判断当前定位球/任意球等 set play 是否限制本机参与主动行动。
# 输入：agent 为本机代理；wm 为共享团队世界模型，包含 set_play 状态。
# 输出：bool，True 表示当前被定位球规则限制，应回到站位角色。
def _blocked_by_set_play(agent, wm: TeamWorldModel) -> bool:
    if wm.set_play in (None, "SET_PLAY_NONE", 0):
        return False
    gc = getattr(agent, "gamecontroller", None)
    return not bool(getattr(gc, "can_kick", False))


# 作用：对角色切换应用最小保持时间，避免角色在连续 tick 中频繁抖动。
# 输入：agent 为本机代理；proposed_role 为本 tick 新提议角色；last_role 为上一 tick 角色。
# 输出：str，考虑迟滞后的最终角色。
def _apply_role_hold(agent, proposed_role: str, last_role: Optional[str]) -> str:
    if not last_role or last_role == proposed_role:
        return _commit_role(agent, proposed_role)

    min_hold = float(agent.get_config().get("team", {}).get("min_role_hold_time", 0.0))
    last_change = float(getattr(agent, "_last_role_change_time", 0.0))
    now = time.time()
    if min_hold > 0.0 and now - last_change < min_hold:
        return last_role
    return _commit_role(agent, proposed_role)


# 作用：提交角色变更，并在角色变化或强制提交时记录角色变更时间。
# 输入：agent 为本机代理；role 为要提交的角色；force 表示是否强制刷新变更时间。
# 输出：str，提交后的角色名称。
def _commit_role(agent, role: str, force: bool = False) -> str:
    last_role = getattr(agent, "_last_role", None)
    if force or last_role != role:
        agent._last_role_change_time = time.time()
    return role


# 作用：计算单个机器人到球并完成朝向调整的 TTRB 抢球评分，分数越小越适合当 STRIKER。
# 输入：item 为候选机器人状态；ball_xy 为团队球坐标；cfg 为 TTRB 参数配置；last_striker_id 为上一轮前锋编号。
# 输出：float，候选机器人的 TTRB 评分。
def _calc_ttrb(
    item: AgentState,
    ball_xy: Tuple[float, float],
    cfg: dict,
    last_striker_id: Optional[int],
) -> float:
    walk_speed = max(float(cfg.get("walk_speed", 0.5)), 1e-3)
    turn_speed = max(float(cfg.get("turn_speed", 1.0)), 1e-3)
    distance = math.dist(item.pose_xy, ball_xy)
    face_ball = math.atan2(ball_xy[1] - item.pose_xy[1], ball_xy[0] - item.pose_xy[0])
    turn_angle = abs(_norm_angle(face_ball - item.yaw))

    score = distance / walk_speed + turn_angle / turn_speed
    if not item.is_upright:
        score += float(cfg.get("getup_penalty", 5.0))
    if item.is_goalkeeper:
        score += float(cfg.get("goalkeeper_penalty", 20.0))
    if last_striker_id is not None and item.number == last_striker_id:
        score -= float(cfg.get("striker_bonus", 1.0))
    return score


# 作用：当本机不是最佳前锋时，为本机分配 DEFENDER 或 SUPPORTER 辅助角色。
# 输入：agent 为本机代理；wm 为共享团队世界模型。
# 输出：str，非前锋角色名称，可能是 DEFENDER 或 SUPPORTER。
def _non_striker_role(agent, wm: TeamWorldModel) -> str:
    if _nearest_own_goal_non_goalkeeper(wm) == wm.self_agent.number:
        return ROLE_DEFENDER
    return ROLE_SUPPORTER


# 作用：在非守门员中找出最靠近己方球门的机器人，用于指定防守者。
# 输入：wm 为共享团队世界模型，包含全队机器人位置。
# 输出：Optional[int]，最靠近己方球门的非守门员编号；无候选时返回 None。
def _nearest_own_goal_non_goalkeeper(wm: TeamWorldModel) -> Optional[int]:
    non_goalkeepers = [item for item in wm.all_agents if not item.is_goalkeeper]
    if not non_goalkeepers:
        return None
    own_goal = (-_field_length_from_world(wm) / 2.0, 0.0)
    return min(
        non_goalkeepers,
        key=lambda item: (
            math.dist(item.pose_xy, own_goal),
            item.number,
        ),
    ).number


# 作用：在团队丢失球位置时，判断本机是否是最适合去找球的机器人。
# 输入：agent 为本机代理；wm 为共享团队世界模型。
# 输出：bool，True 表示本机应担任 SEARCHER。
def _is_nearest_searcher(agent, wm: TeamWorldModel) -> bool:
    candidates = [item for item in wm.all_agents if not item.is_goalkeeper and item.is_upright]
    if not candidates:
        return False
    anchor = _search_anchor(agent)
    searcher = min(candidates, key=lambda item: (math.dist(item.pose_xy, anchor), item.number))
    return searcher.number == wm.self_agent.number


# 作用：给找球角色提供一个固定搜索参考点，通常位于己方半场靠中区域。
# 输入：agent 为本机代理，用于读取场地配置。
# 输出：Tuple[float, float]，搜索参考点坐标。
def _search_anchor(agent) -> Tuple[float, float]:
    field_length, _ = _field_size(agent.get_config())
    return (-field_length * 0.15, 0.0)


# 作用：从世界模型中估算场地长度，用于在缺少完整场地配置时推断己方球门位置。
# 输入：wm 为共享团队世界模型。
# 输出：float，估算得到的场地长度，最小为 7.0。
def _field_length_from_world(wm: TeamWorldModel) -> float:
    xs = [abs(item.pose_xy[0]) for item in wm.all_agents]
    if wm.team_ball_xy is not None:
        xs.append(abs(wm.team_ball_xy[0]))
    return max(max(xs, default=3.5) * 2.0, 7.0)


# 作用：从配置中读取当前联赛对应的场地尺寸。
# 输入：config 为机器人配置字典。
# 输出：Tuple[float, float]，格式为 (field_length, field_width)。
def _field_size(config: dict) -> Tuple[float, float]:
    league = str(config.get("league", "M")).upper()
    size = config.get("field_size", {}).get(league, [14.0, 9.0])
    return (float(size[0]), float(size[1]))


# 作用：把任意弧度角规整到 [-pi, pi] 区间。
# 输入：angle 为待规整的弧度角。
# 输出：float，规整后的弧度角。
def _norm_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle
