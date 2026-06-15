"""多机分层决策共用的数据结构。

这里定义 L0/L1/L2 之间传递的统一数据格式：
单机器人状态、团队世界模型，以及高层技能请求。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple


@dataclass
class Agent:
    number: int
    is_goalkeeper: bool
    pose_xy: Tuple[float, float]
    yaw: float
    sees_ball: bool
    ball_xy: Optional[Tuple[float, float]]
    time_ball_last_seen: float
    is_upright: bool
    timestamp: float
    role: Optional[str] = None
    target_xy: Optional[Tuple[float, float]] = None
    disagree_on_ball: bool = False
    ttrb: float = float("inf")


@dataclass
class TeamWorldModel:
    self_agent: Agent
    teammates: List[Agent]
    all_agents: List[Agent]
    team_ball_xy: Optional[Tuple[float, float]]
    team_ball_valid: bool
    team_ball_last_update: float
    game_state: str
    set_play: Optional[str]


@dataclass
class SkillRequest:
    skill: str
    target_xy: Optional[Tuple[float, float]] = None
    target_yaw: Optional[float] = None
    params: Dict[str, Any] = field(default_factory=dict)
