from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Tuple

from mos_adapter.compat.messages import (
    GCInfo,
    MotionInfo,
    PlannerInfo,
    SimTime,
    TeamInfo,
    Vector3,
    VisionInfo,
)
from mos_adapter.sim.perception_model import PerceptionModel


def _norm_angle_rad(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _rad_to_deg(angle: float) -> float:
    return math.degrees(_norm_angle_rad(angle))


def _robot_name_for(color: str, player_id: int) -> str:
    prefix = "rp" if color == "red" else "bp"
    return f"robot_{prefix}{player_id}"


def _parse_player_id(robot: dict, color: str, team_stride: int = 7) -> Optional[int]:
    name = str(robot.get("name", ""))
    prefix = "rp" if color == "red" else "bp"
    match = re.search(rf"{prefix}(\d+)$", name)
    if match:
        return int(match.group(1))
    raw_id = robot.get("id")
    if raw_id is None:
        return None
    rid = int(raw_id)
    if color == "blue":
        return rid - team_stride if rid >= team_stride else rid
    return rid


@dataclass
class AdapterConfig:
    color: str = "red"
    player_id: int = 0
    robot_id: Optional[int] = None
    team_number: int = 12
    attack_right: bool = True
    num_player: int = 6
    red_count: int = 7
    sim_team_stride: int = 7
    mirror_blue: bool = False
    team_roles: Dict[int, int] = field(default_factory=dict)
    gc_connected_override: Optional[bool] = None
    gc_state_override: Optional[int] = None
    gc_secondary_state_override: Optional[int] = None

    @property
    def mos_robot_id(self) -> int:
        # MOS dbehavior uses 1-based robot ids.
        if self.robot_id is not None:
            return int(self.robot_id)
        return int(self.player_id) + 1

    def mos_robot_id_for_player(self, player_id: int) -> int:
        if int(player_id) == int(self.player_id):
            return self.mos_robot_id
        return int(player_id) + 1


@dataclass
class AdapterFrame:
    vision: VisionInfo
    motion: MotionInfo
    gc: GCInfo
    team: List[TeamInfo]
    planner: PlannerInfo


class StateAdapter:
    """Converts MotrixSim ZMQ state dictionaries to MOS message objects.

    The output frame is the robot-side MOS strategy frame, not a single public
    field frame. First normalize simulator sideline placement into the shared
    red-right / blue-left frame: red starts from the upper sideline in MotrixSim,
    so its y/yaw are flipped; blue starts from the lower sideline and is already
    in that base frame. Red-left / blue-right then use the center-symmetric
    frame. This matches MOS team communication, where messages from a different
    attack frame are mirrored. ``mirror_blue`` is kept only for legacy
    experiments.
    """

    def __init__(
        self,
        config: Optional[AdapterConfig] = None,
        perception: Optional[PerceptionModel] = None,
    ) -> None:
        self.config = config or AdapterConfig()
        self.perception = perception or PerceptionModel()
        self._last_ball_cm: Optional[Tuple[float, float]] = None
        self._last_time: Optional[float] = None

    def build_frame(self, sim_state: dict, planner: Optional[PlannerInfo] = None) -> AdapterFrame:
        now = SimTime.now()
        vision = self.build_vision(sim_state, now)
        motion = MotionInfo(stable=True, lower_board_connected=True, timestamp=now)
        gc = self.build_gc(sim_state.get("gamecontroller", {}) if isinstance(sim_state, dict) else {})
        team = self.build_team_info(sim_state, vision, gc, now)
        return AdapterFrame(
            vision=vision,
            motion=motion,
            gc=gc,
            team=team,
            planner=planner or PlannerInfo(),
        )

    def build_vision(self, sim_state: dict, now: Optional[SimTime] = None) -> VisionInfo:
        robot = self._find_self_robot(sim_state)
        ball = sim_state.get("ball", {}) if isinstance(sim_state, dict) else {}
        robot_x, robot_y, robot_yaw = self._pose_in_mos_frame(robot)
        ball_x, ball_y = self._point_in_mos_frame(float(ball.get("x", 0.0)), float(ball.get("y", 0.0)))

        dx = ball_x - robot_x
        dy = ball_y - robot_y
        cos_yaw = math.cos(robot_yaw)
        sin_yaw = math.sin(robot_yaw)
        ball_field_x = dx * cos_yaw + dy * sin_yaw
        ball_field_y = -dx * sin_yaw + dy * cos_yaw

        ball_vel_x = 0.0
        ball_vel_y = 0.0
        t = (now or SimTime.now()).to_sec()
        ball_cm = (ball_x * 100.0, ball_y * 100.0)
        if self._last_ball_cm is not None and self._last_time is not None:
            dt = max(t - self._last_time, 1e-6)
            ball_vel_x = (ball_cm[0] - self._last_ball_cm[0]) / dt
            ball_vel_y = (ball_cm[1] - self._last_ball_cm[1]) / dt
        self._last_ball_cm = ball_cm
        self._last_time = t

        vision = VisionInfo(
            see_field=True,
            see_ball=True,
            loc_ok=True,
            robot_pos=Vector3(robot_x * 100.0, robot_y * 100.0, _rad_to_deg(robot_yaw)),
            ball_field=Vector3(ball_field_x * 100.0, ball_field_y * 100.0, 0.0),
            ball_global=Vector3(ball_x * 100.0, ball_y * 100.0, 0.0),
            ball_velocity=Vector3(ball_vel_x, ball_vel_y, 0.0),
            ball_quality=1.0,
            field_quality=1.0,
            field_consistency=1.0,
        )
        self._add_obstacles(sim_state, vision, robot_x, robot_y, robot_yaw)
        return self.perception.apply(vision)

    def build_gc(self, game_data: dict) -> GCInfo:
        if not game_data:
            gc = GCInfo(connected=False, state=GCInfo.STATE_PLAYING, secondaryState=GCInfo.STATE2_NORMAL)
            self._apply_gc_overrides(gc)
            return gc

        gc = GCInfo()
        gc.connected = True
        gc.state = int(game_data.get("state", GCInfo.STATE_PLAYING))
        gc.secondaryState = int(game_data.get("secondary_state", GCInfo.STATE2_NORMAL))
        gc.secsRemaining = int(game_data.get("secs_remaining", 0) or 0)
        gc.secondaryTime = int(game_data.get("secondary_time", 0) or 0)
        gc.kickoff = self._is_our_kickoff(game_data)
        self._fill_scores_and_penalty(gc, game_data)
        self._fill_secondary_flags(gc)
        self._apply_gc_overrides(gc)
        return gc

    def build_team_info(
        self,
        sim_state: dict,
        self_vision: VisionInfo,
        gc: GCInfo,
        now: Optional[SimTime] = None,
    ) -> List[TeamInfo]:
        now = now or SimTime.now()
        robots = sim_state.get("robots", []) if isinstance(sim_state, dict) else []
        team_infos: List[TeamInfo] = []
        for robot in robots:
            if robot.get("team") != self.config.color:
                continue
            player_id = _parse_player_id(robot, self.config.color, self.config.sim_team_stride)
            if player_id is None:
                continue
            robot_id = self.config.mos_robot_id_for_player(player_id)
            rx, ry, ryaw = self._pose_in_mos_frame(robot)
            ball_global = self_vision.ball_global
            dx = ball_global.x / 100.0 - rx
            dy = ball_global.y / 100.0 - ry
            cos_yaw = math.cos(ryaw)
            sin_yaw = math.sin(ryaw)
            ball_field = Vector3(
                (dx * cos_yaw + dy * sin_yaw) * 100.0,
                (-dx * sin_yaw + dy * cos_yaw) * 100.0,
                0.0,
            )
            info = TeamInfo(
                txp_timestamp=now,
                recv_timestamp=now,
                player_number=robot_id,
                team_number=self.config.team_number,
                role=self.config.team_roles.get(robot_id, 0),
                attack_right=self.config.attack_right,
                state=TeamInfo.PLAYING,
                see_ball=self_vision.see_ball,
                robot_pos=Vector3(rx * 100.0, ry * 100.0, _rad_to_deg(ryaw)),
                ball_field=ball_field,
                ball_global=Vector3(ball_global.x, ball_global.y, ball_global.z),
                ball_quality=self_vision.ball_quality,
                field_quality=self_vision.field_quality,
                field_consistency=self_vision.field_consistency,
                gc_connected=gc.connected,
                gc_state=gc.state,
                gc_state2=gc.secondaryState,
            )
            team_infos.append(info)
        return sorted(team_infos, key=lambda item: item.player_number)

    def _find_self_robot(self, sim_state: dict) -> dict:
        robots = sim_state.get("robots", []) if isinstance(sim_state, dict) else []
        expected_name = _robot_name_for(self.config.color, self.config.player_id)
        for robot in robots:
            if robot.get("name") == expected_name:
                return robot
        team_robots = [robot for robot in robots if robot.get("team") == self.config.color]
        if self.config.player_id < len(team_robots):
            return team_robots[self.config.player_id]
        if robots:
            return robots[0]
        return {"x": 0.0, "y": 0.0, "theta": 0.0, "team": self.config.color}

    def _pose_in_mos_frame(self, robot: dict) -> Tuple[float, float, float]:
        x = float(robot.get("x", 0.0))
        y = float(robot.get("y", 0.0))
        yaw = float(robot.get("theta", 0.0))
        if self.config.color == "red":
            x = -x
            y = -y
            yaw = yaw + math.pi
        if self._use_center_symmetric_frame():
            x, y = -x, -y
            yaw = yaw + math.pi
        if self.config.color == "blue" and self.config.mirror_blue:
            x, y = -x, -y
            yaw = yaw + math.pi
        return x, y, _norm_angle_rad(yaw)

    def _point_in_mos_frame(self, x: float, y: float) -> Tuple[float, float]:
        if self.config.color == "red":
            x = -x
            y = -y
        if self._use_center_symmetric_frame():
            x, y = -x, -y
        if self.config.color == "blue" and self.config.mirror_blue:
            return -x, -y
        return x, y

    def _use_center_symmetric_frame(self) -> bool:
        return (self.config.color == "red") != bool(self.config.attack_right)

    def _add_obstacles(
        self,
        sim_state: dict,
        vision: VisionInfo,
        robot_x: float,
        robot_y: float,
        robot_yaw: float,
    ) -> None:
        robots = sim_state.get("robots", []) if isinstance(sim_state, dict) else []
        obstacles_field: List[Vector3] = []
        obstacles_global: List[Vector3] = []
        self_name = _robot_name_for(self.config.color, self.config.player_id)
        for robot in robots:
            if robot.get("name") == self_name:
                continue
            ox, oy, _ = self._pose_in_mos_frame(robot)
            dx = ox - robot_x
            dy = oy - robot_y
            dist = math.hypot(dx, dy)
            if dist > 4.0:
                continue
            cos_yaw = math.cos(robot_yaw)
            sin_yaw = math.sin(robot_yaw)
            obstacles_field.append(Vector3((dx * cos_yaw + dy * sin_yaw) * 100.0, (-dx * sin_yaw + dy * cos_yaw) * 100.0, 0.0))
            obstacles_global.append(Vector3(ox * 100.0, oy * 100.0, 0.0))
        vision.obstacles_field = obstacles_field
        vision.obstacles_global = obstacles_global
        vision.see_obstacle = bool(obstacles_field)

    def _is_our_kickoff(self, game_data: dict) -> bool:
        kicking_team = game_data.get("kicking_team")
        if kicking_team is None:
            return False
        return int(kicking_team) == int(self.config.team_number)

    def _fill_scores_and_penalty(self, gc: GCInfo, game_data: dict) -> None:
        teams = game_data.get("teams", [])
        if not isinstance(teams, list):
            return
        our = None
        opp = None
        for team in teams:
            if int(team.get("team_number", -1)) == int(self.config.team_number):
                our = team
            else:
                opp = team
        if our:
            gc.ourScore = int(our.get("score", 0) or 0)
            players = our.get("players", [])
            if isinstance(players, list) and self.config.player_id < len(players):
                player = players[self.config.player_id]
                penalty = int(player.get("penalty", 0) or 0)
                gc.penalised = penalty != 0
                gc.secsTillUnpenalised = int(player.get("secs_till_unpenalized", 0) or 0)
        if opp:
            gc.enemyScore = int(opp.get("score", 0) or 0)

    @staticmethod
    def _fill_secondary_flags(gc: GCInfo) -> None:
        gc.ourDirectFreeKick = False
        gc.ourIndirectFreeKick = False
        gc.ourPenaltyKick = False
        gc.ourCornerKick = False
        gc.ourGoalKick = False
        gc.ourThrowIn = False
        gc.enemyDirectFreeKick = False
        gc.enemyIndirectFreeKick = False
        gc.enemyPenaltyKick = False
        gc.enemyCornerKick = False
        gc.enemyGoalKick = False
        gc.enemyThrowIn = False
        secondary = gc.secondaryState
        gc.ourDirectFreeKick = secondary == GCInfo.STATE2_DIRECT_FREEKICK and gc.kickoff
        gc.ourIndirectFreeKick = secondary == GCInfo.STATE2_INDIRECT_FREEKICK and gc.kickoff
        gc.ourPenaltyKick = secondary == GCInfo.STATE2_PENALTYKICK and gc.kickoff
        gc.ourCornerKick = secondary == GCInfo.STATE2_CORNER_KICK and gc.kickoff
        gc.ourGoalKick = secondary == GCInfo.STATE2_GOAL_KICK and gc.kickoff
        gc.ourThrowIn = secondary == GCInfo.STATE2_THROW_IN and gc.kickoff
        gc.enemyDirectFreeKick = secondary == GCInfo.STATE2_DIRECT_FREEKICK and not gc.kickoff
        gc.enemyIndirectFreeKick = secondary == GCInfo.STATE2_INDIRECT_FREEKICK and not gc.kickoff
        gc.enemyPenaltyKick = secondary == GCInfo.STATE2_PENALTYKICK and not gc.kickoff
        gc.enemyCornerKick = secondary == GCInfo.STATE2_CORNER_KICK and not gc.kickoff
        gc.enemyGoalKick = secondary == GCInfo.STATE2_GOAL_KICK and not gc.kickoff
        gc.enemyThrowIn = secondary == GCInfo.STATE2_THROW_IN and not gc.kickoff

    def _apply_gc_overrides(self, gc: GCInfo) -> None:
        if self.config.gc_connected_override is not None:
            gc.connected = bool(self.config.gc_connected_override)
        if self.config.gc_state_override is not None:
            gc.state = int(self.config.gc_state_override)
        if self.config.gc_secondary_state_override is not None:
            gc.secondaryState = int(self.config.gc_secondary_state_override)
        self._fill_secondary_flags(gc)
