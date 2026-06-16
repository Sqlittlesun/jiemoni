"""轻量团队情境识别。

这里先不实现完整 STP playbook，只给角色行为层提供足够稳定的
ATTACK / DANGER_DEFENSE / LOST_BALL 三种团队状态。
"""

from __future__ import annotations

from typing import Tuple

from team_strategy.types import TeamWorldModel


CTX_ATTACK = "ATTACK"
CTX_DANGER_DEFENSE = "DANGER_DEFENSE"
CTX_LOST_BALL = "LOST_BALL"


def select_team_context(wm: TeamWorldModel, field_length: float, field_width: float) -> str:
    """根据球位置选择最小团队情境。"""
    if not wm.team_ball_valid or wm.team_ball_xy is None:
        return CTX_LOST_BALL

    bx, by = wm.team_ball_xy
    own_danger_x = -field_length * 0.28
    central_lane_y = field_width * 0.42
    if bx <= own_danger_x and abs(by) <= central_lane_y:
        return CTX_DANGER_DEFENSE
    return CTX_ATTACK


def context_params(context: str) -> dict:
    """给调试日志和后续 adapter 预留可读参数。"""
    return {"team_context": context}
