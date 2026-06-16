"""共享多机决策模块。

这个包只放和团队决策本身有关的代码：
- L0: 团队世界模型构建
- L1: position role / 高层角色仲裁
- L2: action role / 高层行为意图

具体怎么执行速度、踢球、dplanner 或行为树，由 decider / dbehavior 各自适配。
"""

from team_strategy.role_arbitration import (
    ROLE_DEFENDER,
    ROLE_GOALKEEPER,
    ROLE_POSITION,
    ROLE_SEARCHER,
    ROLE_STRIKER,
    ROLE_SUPPORTER,
    arbitrate_role,
)
from team_strategy.role_allocation import TeamRobot, allocate_role_names, role_order_for_count
from team_strategy.role_behavior import decide_behavior
from team_strategy.plays import CTX_ATTACK, CTX_DANGER_DEFENSE, CTX_LOST_BALL
from team_strategy.plays import select_team_context
from team_strategy.types import Agent, SkillRequest, TeamWorldModel
from team_strategy.world_model import build_world_model

__all__ = [
    "Agent",
    "SkillRequest",
    "TeamWorldModel",
    "TeamRobot",
    "ROLE_DEFENDER",
    "ROLE_GOALKEEPER",
    "ROLE_POSITION",
    "ROLE_SEARCHER",
    "ROLE_STRIKER",
    "ROLE_SUPPORTER",
    "CTX_ATTACK",
    "CTX_DANGER_DEFENSE",
    "CTX_LOST_BALL",
    "allocate_role_names",
    "arbitrate_role",
    "build_world_model",
    "decide_behavior",
    "role_order_for_count",
    "select_team_context",
]
