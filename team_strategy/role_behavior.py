"""L2 角色行为决策层。

这里把高层角色和 TeamWorldModel 转换成 SkillRequest，
让战术意图和具体技能执行保持分离。
"""

from __future__ import annotations

import math
from typing import Tuple

from team_strategy.role_arbitration import (
    ROLE_DEFENDER,
    ROLE_GOALKEEPER,
    ROLE_POSITION,
    ROLE_SEARCHER,
    ROLE_STRIKER,
    ROLE_SUPPORTER,
)
from team_strategy.types import SkillRequest, TeamWorldModel


def decide_behavior(agent, wm: TeamWorldModel, my_role: str) -> SkillRequest:
    if my_role == ROLE_GOALKEEPER:
        return SkillRequest("goalkeeper")
    if my_role == ROLE_STRIKER:
        return _striker_behavior(agent, wm)
    if my_role == ROLE_SUPPORTER:
        target = _support_pose(agent, wm)
        return SkillRequest("move_to_pose", target_xy=target[:2], target_yaw=target[2])
    if my_role == ROLE_DEFENDER:
        target = _defend_pose(agent, wm)
        return SkillRequest("move_to_pose", target_xy=target[:2], target_yaw=target[2])
    if my_role == ROLE_SEARCHER:
        return SkillRequest("find_ball")
    if my_role == ROLE_POSITION:
        target = _home_pose(agent, my_role)
        return SkillRequest("move_to_pose", target_xy=target[:2], target_yaw=target[2])
    return SkillRequest("stand")


def _striker_behavior(agent, wm: TeamWorldModel) -> SkillRequest:
    decision = getattr(agent, "wsh_decision", None)
    if not wm.self_agent.sees_ball:
        return SkillRequest("find_ball")

    ball_dist = float(agent.get_ball_distance())
    ball_angle = agent.get_ball_angle() or 0.0
    target = decision._attack_target() if decision is not None else _attack_target(agent, wm)
    close_to_ball = getattr(decision, "close_to_ball", 0.55)

    if decision is not None and decision._should_kick(target, ball_dist, ball_angle):
        return SkillRequest("kick")

    if ball_dist > close_to_ball or abs(ball_angle) > math.radians(28.0):
        return SkillRequest("chase")
    return SkillRequest("dribble", target_xy=target)


def _support_pose(agent, wm: TeamWorldModel) -> Tuple[float, float, float]:
    field_length, field_width = _field_size(agent.get_config())
    if wm.team_ball_xy is None:
        return _home_pose(agent, ROLE_SUPPORTER)

    bx, by = wm.team_ball_xy
    side = 1.0 if wm.self_agent.number % 2 == 0 else -1.0
    x = _clip(bx - 0.8, -field_length / 2.0 + 0.8, field_length / 2.0 - 1.0)
    y = _clip(by + side * 1.2, -field_width / 2.0 + 0.5, field_width / 2.0 - 0.5)
    return (x, y, _yaw_to_ball((x, y), wm.team_ball_xy))


def _defend_pose(agent, wm: TeamWorldModel) -> Tuple[float, float, float]:
    field_length, field_width = _field_size(agent.get_config())
    own_goal = (-field_length / 2.0, 0.0)
    if wm.team_ball_xy is None:
        return _home_pose(agent, ROLE_DEFENDER)

    bx, by = wm.team_ball_xy
    x = _clip((own_goal[0] * 0.55) + (bx * 0.45), own_goal[0] + 0.8, -0.5)
    y = _clip(by * 0.45, -field_width / 2.0 + 0.6, field_width / 2.0 - 0.6)
    return (x, y, _yaw_to_ball((x, y), wm.team_ball_xy))


def _home_pose(agent, role: str) -> Tuple[float, float, float]:
    cfg = agent.get_config()
    league = str(cfg.get("league", "M")).upper()
    formation = cfg.get("formation", {}).get(league, {})
    raw = formation.get(role) or formation.get(ROLE_POSITION) or [-2.0, 0.0, 0.0]
    return (float(raw[0]), float(raw[1]), float(raw[2]))


def _attack_target(agent, wm: TeamWorldModel) -> Tuple[float, float]:
    field_length, _ = _field_size(agent.get_config())
    if wm.team_ball_xy is None:
        return (field_length / 2.0, 0.0)
    return (field_length / 2.0, 0.0)


def _yaw_to_ball(pose_xy: Tuple[float, float], ball_xy: Tuple[float, float]) -> float:
    return math.degrees(math.atan2(ball_xy[1] - pose_xy[1], ball_xy[0] - pose_xy[0]))


def _field_size(config: dict) -> Tuple[float, float]:
    league = str(config.get("league", "M")).upper()
    size = config.get("field_size", {}).get(league, [14.0, 9.0])
    return (float(size[0]), float(size[1]))


def _clip(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))
