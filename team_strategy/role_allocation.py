"""框架无关的多机 position role 分配。

这里不依赖 decider、dbehavior、ROS 或 dplanner，只处理：
- 候选机器人状态
- striker 评分策略
- 在线人数对应的角色顺序
- 输出 robot_id -> role_name
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Tuple


ROLE_STRIKER = "striker"
ROLE_SHADOW_STRIKER = "shadow_striker"
ROLE_DEFENDER = "defender"
ROLE_GOALKEEPER = "goalkeeper"
ROLE_SUPPORTER = "supporter"
ROLE_OTHER = "others"


@dataclass
class TeamRobot:
    robot_id: int
    pos_x: float
    pos_y: float
    yaw: float = 0.0
    sees_ball: bool = False
    ball_xy: Optional[Tuple[float, float]] = None
    attack_right: bool = True
    source: str = "unknown"
    score: float = float("inf")

    def forward_x(self) -> float:
        """归一化 x：正 x 表示更靠近对方球门。"""
        return self.pos_x if self.attack_right else -self.pos_x

    def snapshot(self) -> tuple:
        return (
            self.robot_id,
            self.pos_x,
            self.pos_y,
            self.source,
            self.attack_right,
            self.score,
        )


def role_order_for_count(robot_count: int) -> List[str]:
    if robot_count <= 1:
        return [ROLE_STRIKER]
    if robot_count == 2:
        return [ROLE_STRIKER, ROLE_DEFENDER]
    if robot_count == 3:
        return [ROLE_STRIKER, ROLE_SHADOW_STRIKER, ROLE_DEFENDER]
    return [ROLE_STRIKER, ROLE_SHADOW_STRIKER, ROLE_DEFENDER, ROLE_GOALKEEPER]


def allocate_role_names(
    candidates: Iterable[TeamRobot],
    striker_strategy: str = "ball-time",
    fixed_id_map: Optional[Dict[int, str]] = None,
    exclude_robot_id: Optional[int] = None,
    walk_speed: float = 0.8,
    turn_speed: float = 2.0,
    close_dist: float = 0.0,
    attack_target_xy: Optional[Tuple[float, float]] = None,
    previous_striker_id: Optional[int] = None,
    striker_switch_margin: float = 0.0,
    striker_switch_ratio: float = 0.0,
) -> Dict[int, str]:
    """给候选机器人分配角色名。

    分数越小越适合成为 striker。exclude_robot_id 用于“前锋已锁定”
    场景：被锁定者保持 striker，其余机器人只重新分配非 striker 角色。
    """
    robots = list(candidates)
    if not robots:
        return {}

    strategy = (striker_strategy or "ball-time").strip().lower()
    if strategy == "fixed-id":
        return _allocate_fixed_id(robots, fixed_id_map or {})

    full_count = len(robots)
    if exclude_robot_id is not None:
        robots = [robot for robot in robots if robot.robot_id != exclude_robot_id]
    if not robots:
        return {}

    if exclude_robot_id is not None:
        for robot in robots:
            robot.score = float("inf")
        ordered = _x_sorted(robots)
    elif strategy == "x-order":
        ordered = _x_sorted(robots)
        for index, robot in enumerate(ordered):
            robot.score = float(index)
    else:
        for robot in robots:
            robot.score = _score_robot(
                robot,
                strategy=strategy,
                walk_speed=walk_speed,
                turn_speed=turn_speed,
                close_dist=close_dist,
                attack_target_xy=attack_target_xy,
            )

        x_sorted = _x_sorted(robots)
        finite = [robot for robot in robots if robot.score < float("inf")]
        if finite:
            striker = _select_stable_striker(
                finite,
                previous_striker_id=previous_striker_id,
                striker_switch_margin=striker_switch_margin,
                striker_switch_ratio=striker_switch_ratio,
            )
        else:
            striker = x_sorted[0]
        ordered = [striker] + [robot for robot in x_sorted if robot.robot_id != striker.robot_id]

    role_order = role_order_for_count(full_count)
    if exclude_robot_id is not None:
        role_order = [role for role in role_order if role != ROLE_STRIKER]

    allocation: Dict[int, str] = {}
    for index, robot in enumerate(ordered):
        role_index = min(index, len(role_order) - 1)
        allocation[robot.robot_id] = role_order[role_index]
    return allocation


def _allocate_fixed_id(robots: List[TeamRobot], fixed_id_map: Dict[int, str]) -> Dict[int, str]:
    allocation: Dict[int, str] = {}
    for robot in robots:
        robot.score = float(robot.robot_id)
        allocation[robot.robot_id] = fixed_id_map.get(robot.robot_id, ROLE_OTHER)
    return allocation


def _x_sorted(robots: List[TeamRobot]) -> List[TeamRobot]:
    return sorted(robots, key=lambda robot: (-robot.forward_x(), robot.pos_y, robot.robot_id))


def _select_stable_striker(
    robots: List[TeamRobot],
    previous_striker_id: Optional[int],
    striker_switch_margin: float,
    striker_switch_ratio: float,
) -> TeamRobot:
    best = min(robots, key=_striker_sort_key)
    if previous_striker_id is None or best.robot_id == previous_striker_id:
        return best

    previous = next(
        (robot for robot in robots if robot.robot_id == previous_striker_id),
        None,
    )
    if previous is None or previous.score == float("inf"):
        return best

    margin = max(float(striker_switch_margin), 0.0)
    ratio = max(float(striker_switch_ratio), 0.0)
    required_gain = max(margin, abs(previous.score) * ratio)
    if previous.score - best.score < required_gain:
        return previous
    return best


def _striker_sort_key(robot: TeamRobot) -> tuple:
    return (
        robot.score,
        -robot.forward_x(),
        robot.pos_y,
        robot.robot_id,
    )


def _score_robot(
    robot: TeamRobot,
    strategy: str,
    walk_speed: float,
    turn_speed: float,
    close_dist: float,
    attack_target_xy: Optional[Tuple[float, float]],
) -> float:
    if strategy == "ball-distance":
        if not robot.sees_ball or robot.ball_xy is None:
            return float("inf")
        return math.dist((robot.pos_x, robot.pos_y), robot.ball_xy)

    if strategy != "ball-time":
        return float(robot.robot_id)

    if not robot.sees_ball or robot.ball_xy is None:
        return float("inf")

    walk_speed = max(float(walk_speed), 1e-6)
    turn_speed = max(float(turn_speed), 1e-6)
    close_dist = max(float(close_dist), 0.0)
    ball_x, ball_y = robot.ball_xy
    distance = math.hypot(ball_x - robot.pos_x, ball_y - robot.pos_y)
    face_ball = math.atan2(ball_y - robot.pos_y, ball_x - robot.pos_x)
    turn_to_ball = abs(_norm_angle(face_ball - robot.yaw)) / turn_speed
    walk_to_ball = max(distance - close_dist, 0.0) / walk_speed

    turn_to_target = 0.0
    if attack_target_xy is not None:
        target_x, target_y = attack_target_xy
        face_target = math.atan2(target_y - ball_y, target_x - ball_x)
        turn_to_target = abs(_norm_angle(face_target - face_ball)) / turn_speed

    return turn_to_ball + walk_to_ball + turn_to_target


def _norm_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle
