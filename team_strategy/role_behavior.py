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
from team_strategy.plays import CTX_DANGER_DEFENSE, CTX_LOST_BALL, context_params
from team_strategy.plays import select_team_context
from team_strategy.types import SkillRequest, TeamWorldModel


def decide_behavior(agent, wm: TeamWorldModel, my_role: str) -> SkillRequest:
    if my_role == ROLE_GOALKEEPER:
        return SkillRequest("goalkeeper")
    if my_role == ROLE_STRIKER:
        return _striker_behavior(agent, wm)
    if my_role == ROLE_SUPPORTER:
        target = _support_pose(agent, wm)
        context = _team_context(agent, wm)
        return SkillRequest(
            "move_to_pose",
            target_xy=target[:2],
            target_yaw=target[2],
            params=context_params(context),
        )
    if my_role == ROLE_DEFENDER:
        target = _defend_pose(agent, wm)
        context = _team_context(agent, wm)
        return SkillRequest(
            "move_to_pose",
            target_xy=target[:2],
            target_yaw=target[2],
            params=context_params(context),
        )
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
    context = select_team_context(wm, field_length, field_width)
    if wm.team_ball_xy is None or context == CTX_LOST_BALL:
        return _home_pose(agent, ROLE_SUPPORTER)

    bx, by = wm.team_ball_xy
    if context == CTX_DANGER_DEFENSE:
        x = _clip(bx - 1.0, -field_length / 2.0 + 1.2, -0.8)
        y = _clip(by * 0.55, -field_width / 2.0 + 0.8, field_width / 2.0 - 0.8)
        return (x, y, _yaw_to_ball((x, y), wm.team_ball_xy))

    side = _support_side(wm, by)
    wide_ball = abs(by) > field_width * 0.22
    if wide_ball:
        x = bx - 1.0
        y = -math.copysign(field_width * 0.18, by)
    else:
        x = bx - 0.9
        y = by + side * field_width * 0.18

    x = _clip(x, -field_length / 2.0 + 1.0, field_length / 2.0 - 1.2)
    y = _clip(y, -field_width / 2.0 + 0.7, field_width / 2.0 - 0.7)
    return (x, y, _yaw_to_ball((x, y), wm.team_ball_xy))


def _defend_pose(agent, wm: TeamWorldModel) -> Tuple[float, float, float]:
    field_length, field_width = _field_size(agent.get_config())
    own_goal = (-field_length / 2.0, 0.0)
    context = select_team_context(wm, field_length, field_width)
    if wm.team_ball_xy is None or context == CTX_LOST_BALL:
        return _home_pose(agent, ROLE_DEFENDER)

    bx, by = wm.team_ball_xy
    if context == CTX_DANGER_DEFENSE:
        x = _clip((own_goal[0] * 0.72) + (bx * 0.28), own_goal[0] + 0.8, -1.0)
        y = _clip(by * 0.55, -field_width / 2.0 + 0.7, field_width / 2.0 - 0.7)
        return (x, y, _yaw_to_ball((x, y), wm.team_ball_xy))

    if bx > 0.0:
        x = -field_length * 0.25
        y = _clip(by * 0.25, -field_width / 2.0 + 0.8, field_width / 2.0 - 0.8)
    else:
        x = (own_goal[0] * 0.50) + (bx * 0.50)
        y = by * 0.45

    x = _clip(x, own_goal[0] + 0.9, -0.6)
    y = _clip(y, -field_width / 2.0 + 0.7, field_width / 2.0 - 0.7)
    return (x, y, _yaw_to_ball((x, y), wm.team_ball_xy))


def _team_context(agent, wm: TeamWorldModel) -> str:
    field_length, field_width = _field_size(agent.get_config())
    return select_team_context(wm, field_length, field_width)


def _support_side(wm: TeamWorldModel, ball_y: float) -> float:
    if abs(ball_y) > 1e-6:
        return -math.copysign(1.0, ball_y)
    return 1.0 if wm.self_agent.number % 2 == 0 else -1.0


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
