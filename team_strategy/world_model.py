"""L0 共享世界模型构建层。

这里把仿真返回的全场机器人和球信息转换成 TeamWorldModel，
让上层角色仲裁和行为决策不直接依赖原始 ZMQ 状态字段。
"""

from __future__ import annotations

import math
import re
import time
from typing import Iterable, List, Optional, Tuple

from team_strategy.types import Agent as AgentState
from team_strategy.types import TeamWorldModel


# 作用：构建当前 tick 的团队共享世界模型，把仿真/机器人原始状态统一成 TeamWorldModel。
# 输入：agent，当前机器人代理对象，需提供配置、仿真状态、定位、球感知和 gamecontroller 等接口/属性。
# 输出：TeamWorldModel，包含本机、队友、全队、团队球位置、球有效性和比赛状态。
def build_world_model(agent) -> TeamWorldModel:
    """Build one tick of team-level world state from the simulator snapshot."""
    cfg = agent.get_config()
    now = time.time()
    team_color = _team_color(agent)
    local_id = _local_player_id(agent)
    goalkeeper_id = int(cfg.get("team", {}).get("goalkeeper_id", 0))

    sim_state = getattr(agent, "_sim_state", {}) or {}
    robots = sim_state.get("robots", []) if isinstance(sim_state, dict) else []
    team_ball_xy = _sim_ball_xy(agent, sim_state)

    if team_ball_xy is not None:
        agent._team_ball_last_xy = team_ball_xy
        agent._team_ball_last_update = now
        team_ball_last_update = now
        team_ball_valid = True
    else:
        team_ball_last_update = float(getattr(agent, "_team_ball_last_update", 0.0))
        keep_time = float(cfg.get("team", {}).get("ball", {}).get("valid_keep_time", 5.0))
        team_ball_xy = getattr(agent, "_team_ball_last_xy", None)
        team_ball_valid = team_ball_xy is not None and now - team_ball_last_update <= keep_time

    all_agents = _build_agents(
        agent=agent,
        robots=robots,
        team_color=team_color,
        local_id=local_id,
        goalkeeper_id=goalkeeper_id,
        team_ball_xy=team_ball_xy if team_ball_valid else None,
        now=now,
    )

    if not all_agents:
        self_pos = _self_pose(agent)
        all_agents.append(
            AgentState(
                number=local_id,
                is_goalkeeper=local_id == goalkeeper_id,
                pose_xy=(self_pos[0], self_pos[1]),
                yaw=self_pos[2],
                sees_ball=bool(agent.get_if_ball()),
                ball_xy=_self_ball_xy(agent),
                time_ball_last_seen=now if agent.get_if_ball() else 0.0,
                is_upright=True,
                timestamp=now,
            )
        )

    all_agents = sorted(all_agents, key=lambda item: item.number)
    self_agent = _select_self_agent(all_agents, local_id)
    teammates = [item for item in all_agents if item.number != self_agent.number]

    gc = getattr(agent, "gamecontroller", None)
    game_state = getattr(gc, "game_state", "STATE_PLAYING")
    if isinstance(sim_state, dict) and "gamecontroller" not in sim_state:
        game_state = "STATE_PLAYING"

    return TeamWorldModel(
        self_agent=self_agent,
        teammates=teammates,
        all_agents=all_agents,
        team_ball_xy=team_ball_xy if team_ball_valid else None,
        team_ball_valid=team_ball_valid,
        team_ball_last_update=team_ball_last_update,
        game_state=game_state,
        set_play=getattr(gc, "set_play_name", None),
    )


# 作用：从仿真器 robots 列表中筛选本队机器人，并转换为统一的 AgentState 列表。
# 输入：agent 为本机代理；robots 为仿真机器人字典序列；team_color 为本队颜色；local_id 为本机编号；goalkeeper_id 为守门员编号；team_ball_xy 为团队球坐标；now 为当前时间戳。
# 输出：List[AgentState]，按仿真数据生成的本队机器人状态列表。
def _build_agents(
    agent,
    robots: Iterable[dict],
    team_color: str,
    local_id: int,
    goalkeeper_id: int,
    team_ball_xy: Optional[Tuple[float, float]],
    now: float,
) -> List[AgentState]:
    states: List[AgentState] = []
    self_ball_xy = _self_ball_xy(agent)
    self_sees_ball = bool(agent.get_if_ball())

    for robot in robots:
        if robot.get("team") != team_color:
            continue

        player_id = _parse_player_id(robot, team_color)
        if player_id is None:
            continue

        x = float(robot.get("x", 0.0))
        y = float(robot.get("y", 0.0))
        yaw = float(robot.get("theta", 0.0))
        if team_color == "blue":
            x, y = -x, -y
            yaw = _norm_angle(yaw + math.pi)

        is_self = player_id == local_id
        sees_ball = self_sees_ball if is_self else team_ball_xy is not None
        ball_xy = self_ball_xy if is_self else team_ball_xy
        states.append(
            AgentState(
                number=player_id,
                is_goalkeeper=player_id == goalkeeper_id,
                pose_xy=(x, y),
                yaw=yaw,
                sees_ball=sees_ball,
                ball_xy=ball_xy,
                time_ball_last_seen=now if sees_ball else 0.0,
                is_upright=True,
                timestamp=now,
                disagree_on_ball=False,
            )
        )

    return states


# 作用：在全队状态中找到本机状态；如果找不到本机编号，则退回使用列表中的第一个机器人。
# 输入：all_agents 为全队 AgentState 列表；local_id 为本机编号。
# 输出：AgentState，代表本机的机器人状态。
def _select_self_agent(all_agents: List[AgentState], local_id: int) -> AgentState:
    for item in all_agents:
        if item.number == local_id:
            return item
    return all_agents[0]


# 作用：读取仿真器中的全局球坐标，并按本队进攻方向转换到统一坐标系；缺失时退回本机观测球位置。
# 输入：agent 为本机代理；sim_state 为仿真器当前状态字典。
# 输出：Optional[Tuple[float, float]]，有效时返回球的二维坐标，否则返回 None。
def _sim_ball_xy(agent, sim_state: dict) -> Optional[Tuple[float, float]]:
    if not isinstance(sim_state, dict):
        return _self_ball_xy(agent)

    ball = sim_state.get("ball") or {}
    bx = ball.get("x")
    by = ball.get("y")
    if bx is None or by is None:
        return _self_ball_xy(agent)

    bx = float(bx)
    by = float(by)
    if _team_color(agent) == "blue":
        bx, by = -bx, -by
    return (bx, by)


# 作用：读取本机通过自身感知/定位得到的球在地图坐标系中的位置。
# 输入：agent，需提供 get_if_ball() 和 get_ball_pos_in_map() 接口。
# 输出：Optional[Tuple[float, float]]，本机看到球时返回球坐标，否则返回 None。
def _self_ball_xy(agent) -> Optional[Tuple[float, float]]:
    try:
        if not agent.get_if_ball():
            return None
        ball = agent.get_ball_pos_in_map()
        if ball is None:
            return None
        return (float(ball[0]), float(ball[1]))
    except Exception:
        return None


# 作用：读取本机位姿，并把偏航角从角度转换为弧度。
# 输入：agent，需提供 get_self_pos() 和 get_self_yaw() 接口。
# 输出：Tuple[float, float, float]，格式为 (x, y, yaw_rad)，缺失定位时返回零位姿。
def _self_pose(agent) -> Tuple[float, float, float]:
    pos = agent.get_self_pos()
    if pos is None:
        return (0.0, 0.0, 0.0)
    return (float(pos[0]), float(pos[1]), math.radians(float(agent.get_self_yaw())))


# 作用：从配置中读取当前机器人的球员编号。
# 输入：agent，需提供 get_config() 接口。
# 输出：int，本机编号；读取失败时返回 0。
def _local_player_id(agent) -> int:
    try:
        return int(agent.get_config().get("id", 0))
    except Exception:
        return 0


# 作用：读取并标准化本队颜色。
# 输入：agent，优先读取 agent.color，缺失时读取配置中的 color。
# 输出：str，小写形式的队伍颜色，例如 "red" 或 "blue"。
def _team_color(agent) -> str:
    return str(getattr(agent, "color", agent.get_config().get("color", "red"))).lower()


# 作用：从仿真机器人字典中解析球员编号，优先根据名称后缀解析，失败后使用 id 字段。
# 输入：robot 为单个仿真机器人状态字典；team_color 为本队颜色，用于选择名称前缀 rp/bp。
# 输出：Optional[int]，解析成功返回球员编号，缺失编号时返回 None。
def _parse_player_id(robot: dict, team_color: str) -> Optional[int]:
    name = str(robot.get("name", ""))
    prefix = "rp" if team_color == "red" else "bp"
    match = re.search(rf"{prefix}(\d+)$", name)
    if match:
        return int(match.group(1))

    raw_id = robot.get("id")
    if raw_id is None:
        return None
    return int(raw_id)


# 作用：把任意弧度角规整到 [-pi, pi] 区间。
# 输入：angle 为待规整的弧度角。
# 输出：float，规整后的弧度角。
def _norm_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle
