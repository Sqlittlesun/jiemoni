"""WSH/dbehavior-style decision entry for MOS-SIM simulation.

This keeps the MOS-SIM ZMQ runtime intact and replaces the old single-robot
test decision with a ROS-free adapter of the dynamic-role ideas from
MOS-dev0602-wsh-gc/core/src/dbehavior:

* pick striker with a ball-time score,
* assign remaining roles by forward x order,
* dispatch striker / shadow striker / defender / goalkeeper behaviors.
"""

from __future__ import annotations

import json
import math
import os
import re
import time
import traceback
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np


ROLE_STRIKER = "striker"
ROLE_SHADOW = "shadow_striker"
ROLE_DEFENDER = "defender"
ROLE_GOALKEEPER = "goalkeeper"


@dataclass
class RobotState:
    player_id: int
    x: float
    y: float
    yaw: float


class WSHDecision:
    def __init__(self, agent) -> None:
        self.agent = agent
        self.logger = agent.get_logger().get_child("wsh_decision")
        config = agent.get_config()
        field_size = self._load_field_size(config)
        self.field_length = float(field_size[0])
        self.field_width = float(field_size[1])
        self.goal_x = self.field_length / 2.0
        self.own_goal_x = -self.goal_x
        self.last_role_log_time = 0.0
        self.last_kick_time = 0.0
        self.search_dir = 1.0

        # Commands are normalized; SimAgent scales them by config max velocities.
        self.close_to_ball = 0.55
        self.kick_distance = 0.38
        self.go_to_pos_tolerance = 0.25
        self.go_to_yaw_tolerance = math.radians(12.0)

    def step(self) -> None:
        state = self._gc_state()
        if state in ("STATE_SET", "STATE_FINISHED", "STATE_STANDBY"):
            self.agent.cmd_vel(0.0, 0.0, 0.0)
            return

        robots = self._team_robots()
        roles = self._allocate_roles(robots)
        my_id = self._local_player_id()
        my_role = roles.get(my_id, ROLE_STRIKER)
        self._log_role(my_role, roles)

        if state in ("STATE_INITIAL", "STATE_READY"):
            self._initial_entry(my_role)
            return

        if my_role == ROLE_GOALKEEPER:
            self._goalkeeper()
        elif my_role == ROLE_DEFENDER:
            self._defender()
        elif my_role == ROLE_SHADOW:
            self._shadow_striker()
        else:
            self._striker()

    def _gc_state(self) -> str:
        gc = getattr(self.agent, "gamecontroller", None)
        if gc is None:
            return "STATE_PLAYING"
        sim_state = getattr(self.agent, "_sim_state", None)
        if isinstance(sim_state, dict) and "gamecontroller" not in sim_state:
            return "STATE_PLAYING"
        return getattr(gc, "game_state", "STATE_PLAYING")

    def _load_field_size(self, config: dict) -> Tuple[float, float]:
        match_config = self._load_match_config()
        if match_config:
            field = match_config.get("field", {})
            length = field.get("length")
            width = field.get("width")
            if length is not None and width is not None:
                return (float(length), float(width))

            preset = str(field.get("preset", "")).upper()
            configured_sizes = config.get("field_size", {})
            if preset in configured_sizes:
                size = configured_sizes[preset]
                return (float(size[0]), float(size[1]))

        league = config.get("league", "M")
        field_size = config.get("field_size", {}).get(league, [14.0, 9.0])
        return (float(field_size[0]), float(field_size[1]))

    def _load_match_config(self) -> Optional[dict]:
        base_dir = os.path.dirname(__file__)
        candidates = [
            os.path.abspath(os.path.join(base_dir, "../simulation/motrixsim/assets/config/match_config.json")),
            os.path.abspath(os.path.join(base_dir, "../simulation/mujoco/assets/config/match_config.json")),
            os.path.abspath(os.path.join(base_dir, "../simulation/isaac_sim/config/match_config.json")),
        ]
        for path in candidates:
            if not os.path.exists(path):
                continue
            try:
                with open(path, "r", encoding="utf-8") as f:
                    return json.load(f)
            except Exception as exc:
                self.logger.warning(f"[WSHDecision] Failed to load match config {path}: {exc}")
        return None

    def _local_player_id(self) -> int:
        try:
            return int(self.agent.get_config().get("id", 0))
        except Exception:
            return 0

    def _team_color(self) -> str:
        return str(getattr(self.agent, "color", self.agent.get_config().get("color", "red"))).lower()

    def _team_robots(self) -> List[RobotState]:
        sim_state = getattr(self.agent, "_sim_state", {}) or {}
        robots = sim_state.get("robots", []) if isinstance(sim_state, dict) else []
        team_color = self._team_color()
        team: List[RobotState] = []

        for robot in robots:
            if robot.get("team") != team_color:
                continue
            player_id = self._parse_player_id(robot, team_color)
            if player_id is None:
                continue
            x = float(robot.get("x", 0.0))
            y = float(robot.get("y", 0.0))
            yaw = float(robot.get("theta", 0.0))
            if team_color == "blue":
                x, y = -x, -y
                yaw = self._norm_angle(yaw + math.pi)
            team.append(RobotState(player_id=player_id, x=x, y=y, yaw=yaw))

        if not team:
            self_pos = self.agent.get_self_pos()
            if self_pos is not None:
                team.append(
                    RobotState(
                        player_id=self._local_player_id(),
                        x=float(self_pos[0]),
                        y=float(self_pos[1]),
                        yaw=math.radians(float(self.agent.get_self_yaw())),
                    )
                )

        return sorted(team, key=lambda r: r.player_id)

    @staticmethod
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

    def _allocate_roles(self, robots: List[RobotState]) -> Dict[int, str]:
        if not robots:
            return {self._local_player_id(): ROLE_STRIKER}

        role_order = self._role_order(len(robots))
        ordered = list(robots)
        ball = self._ball_global()

        if ball is not None:
            striker = min(robots, key=lambda robot: self._ball_time_score(robot, ball))
            rest = [
                robot
                for robot in sorted(robots, key=lambda r: (-r.x, r.y, r.player_id))
                if robot.player_id != striker.player_id
            ]
            ordered = [striker] + rest
        else:
            ordered = sorted(robots, key=lambda r: (-r.x, r.y, r.player_id))

        roles: Dict[int, str] = {}
        for idx, robot in enumerate(ordered):
            role_idx = min(idx, len(role_order) - 1)
            roles[robot.player_id] = role_order[role_idx]
        return roles

    @staticmethod
    def _role_order(count: int) -> List[str]:
        if count <= 1:
            return [ROLE_STRIKER]
        if count == 2:
            return [ROLE_STRIKER, ROLE_DEFENDER]
        if count == 3:
            return [ROLE_STRIKER, ROLE_DEFENDER, ROLE_GOALKEEPER]
        return [ROLE_STRIKER, ROLE_SHADOW, ROLE_DEFENDER, ROLE_GOALKEEPER]

    def _ball_time_score(self, robot: RobotState, ball: np.ndarray) -> float:
        distance = math.hypot(float(ball[0]) - robot.x, float(ball[1]) - robot.y)
        face_ball = abs(
            self._norm_angle(math.atan2(float(ball[1]) - robot.y, float(ball[0]) - robot.x) - robot.yaw)
        )
        face_goal = abs(self._norm_angle(math.atan2(-float(ball[1]), self.goal_x - float(ball[0])) - robot.yaw))
        return distance / 0.8 + face_ball / 2.0 + face_goal / 5.0

    def _log_role(self, role: str, roles: Dict[int, str]) -> None:
        now = time.time()
        if now - self.last_role_log_time < 2.0:
            return
        self.last_role_log_time = now
        self.logger.info(f"[WSHDecision] role={role}, allocation={roles}")

    def _initial_entry(self, role: str) -> None:
        targets = {
            ROLE_STRIKER: (-1.8, -0.8, 0.0),
            ROLE_SHADOW: (-1.9, 1.2, 0.0),
            ROLE_DEFENDER: (-2.6, -1.0, 0.0),
            ROLE_GOALKEEPER: (self.own_goal_x + 1.2, 0.0, 0.0),
        }
        self._go_to_global(targets.get(role, targets[ROLE_STRIKER]))

    def _striker(self) -> None:
        if not self.agent.get_if_ball():
            self._search_ball()
            return

        target = self._attack_target()
        ball_dist = self.agent.get_ball_distance()
        ball_angle = self.agent.get_ball_angle() or 0.0

        if self._should_kick(target, ball_dist, ball_angle):
            self.agent.kick()
            self.last_kick_time = time.time()
            self.agent.cmd_vel(0.2, 0.0, 0.0)
            return

        if ball_dist > self.close_to_ball or abs(ball_angle) > math.radians(28.0):
            self._approach_ball()
        else:
            self._dribble_to_target(target)

    def _shadow_striker(self) -> None:
        ball = self._ball_global()
        if ball is None:
            self._search_ball()
            return
        side = 1.0 if float(ball[1]) <= 0 else -1.0
        y = 0.3 * float(ball[1]) + side * 1.2
        target = (
            float(ball[0]) + 0.4,
            self._clip(y, -self.field_width / 2.0 + 0.5, self.field_width / 2.0 - 0.5),
            0.0,
        )
        self._go_to_global(target)

    def _defender(self) -> None:
        ball = self._ball_global()
        if ball is not None:
            close = self.agent.get_if_ball() and self.agent.get_ball_distance() < 1.8
            in_our_half = float(ball[0]) < -0.4
            if close or in_our_half:
                self._striker()
                return

        side = -1.0 if self._local_player_id() % 2 == 0 else 1.0
        self._go_to_global((-2.6, side * 1.3, 0.0))

    def _goalkeeper(self) -> None:
        ball = self._ball_global()
        if ball is None:
            self._go_to_global((self.own_goal_x + 1.2, 0.0, 0.0))
            return

        dangerous_x = self.own_goal_x + 3.2
        if float(ball[0]) < dangerous_x and abs(float(ball[1])) < self.field_width * 0.45:
            if self.agent.get_if_ball() and self.agent.get_ball_distance() < 0.75:
                self._striker()
            else:
                self._go_to_global((float(ball[0]), float(ball[1]), 0.0))
            return

        home_y = self._clip(float(ball[1]) * 0.6, -1.0, 1.0)
        self._go_to_global((self.own_goal_x + 1.2, home_y, 0.0))

    def _attack_target(self) -> Tuple[float, float]:
        ball = self._ball_global()
        if ball is None:
            return (self.goal_x, 0.0)

        ball_x = float(ball[0])
        ball_y = float(ball[1])
        if abs(ball_x) < self.field_length * 0.18 or abs(ball_y) < self.field_width * 0.12:
            target_x = self.goal_x
        elif abs(ball_x) > self.field_length * 0.18 and abs(ball_y) > self.field_width * 0.12:
            target_x = self.goal_x - 2.0
        else:
            target_x = self.goal_x - 1.0

        if abs(ball_x) > self.field_length * 0.2 and abs(ball_y) > self.field_width * 0.12:
            target_y = -math.copysign(0.8, ball_y)
        elif ball_y > 0.7:
            target_y = -0.1
        elif ball_y < -0.7:
            target_y = 0.1
        else:
            target_y = 0.0
        return (target_x, target_y)

    def _should_kick(self, target: Tuple[float, float], ball_dist: float, ball_angle: float) -> bool:
        if time.time() - self.last_kick_time < 1.5:
            return False
        if ball_dist > self.kick_distance or abs(ball_angle) > math.radians(18.0):
            return False
        ball = self._ball_global()
        if ball is None:
            return False
        to_target = math.atan2(target[1] - float(ball[1]), target[0] - float(ball[0]))
        yaw = math.radians(float(self.agent.get_self_yaw()))
        aligned = abs(self._norm_angle(to_target - yaw)) < math.radians(25.0)
        near_goal = float(ball[0]) > self.field_length * 0.25
        return aligned or near_goal

    def _approach_ball(self) -> None:
        ball_pos = self.agent.get_ball_pos()
        if ball_pos is None or ball_pos[0] is None:
            self._search_ball()
            return
        bx = float(ball_pos[0])
        by = float(ball_pos[1])
        angle = math.atan2(by, bx)
        distance = math.hypot(bx, by)
        vx = self._clip((distance - 0.35) * 1.2, -0.2, 0.8)
        vy = self._clip(by * 1.2, -0.5, 0.5)
        wz = self._clip(angle * 1.6, -0.9, 0.9)
        if abs(angle) > math.radians(50.0):
            vx *= 0.25
        self.agent.cmd_vel(vx, vy, wz)
        self.agent.move_head(math.inf, math.inf)

    def _dribble_to_target(self, target: Tuple[float, float]) -> None:
        ball_pos = self.agent.get_ball_pos()
        if ball_pos is None or ball_pos[0] is None:
            self._search_ball()
            return

        bx = float(ball_pos[0])
        by = float(ball_pos[1])
        my_pos = self.agent.get_self_pos()
        if my_pos is None:
            self._approach_ball()
            return

        yaw = math.radians(float(self.agent.get_self_yaw()))
        target_vec = np.array([target[0] - float(my_pos[0]), target[1] - float(my_pos[1])])
        if np.linalg.norm(target_vec) < 1e-6:
            target_vec = np.array([1.0, 0.0])
        target_angle = math.atan2(float(target_vec[1]), float(target_vec[0])) - yaw
        target_angle = self._norm_angle(target_angle)

        c = math.cos(-target_angle)
        s = math.sin(-target_angle)
        bx_v = bx * c - by * s
        by_v = bx * s + by * c

        aligned = abs(target_angle) < math.radians(22.0) and abs(by_v) < 0.15 and bx_v > 0.05
        wanted_ball_x = 0.22 if aligned else 0.42
        vx_v = self._clip((bx_v - wanted_ball_x) * (1.0 if aligned else 0.45), -0.25, 0.75)
        vy_v = self._clip(by_v * 2.2, -0.65, 0.65)
        if aligned:
            vx_v = max(vx_v, 0.45)

        c2 = math.cos(target_angle)
        s2 = math.sin(target_angle)
        vx = vx_v * c2 - vy_v * s2
        vy = vx_v * s2 + vy_v * c2
        wz = self._clip(target_angle * 1.8, -0.8, 0.8)
        self.agent.cmd_vel(vx, vy, wz)
        self.agent.move_head(math.inf, math.inf)

    def _go_to_global(self, target: Tuple[float, float, float]) -> None:
        my_pos = self.agent.get_self_pos()
        if my_pos is None:
            self.agent.stop()
            return
        dx = target[0] - float(my_pos[0])
        dy = target[1] - float(my_pos[1])
        yaw = math.radians(float(self.agent.get_self_yaw()))
        local_x = dx * math.cos(yaw) + dy * math.sin(yaw)
        local_y = -dx * math.sin(yaw) + dy * math.cos(yaw)
        dist = math.hypot(dx, dy)

        target_yaw = math.radians(float(target[2]))
        yaw_err = self._norm_angle(target_yaw - yaw)

        if dist < self.go_to_pos_tolerance and abs(yaw_err) < self.go_to_yaw_tolerance:
            self.agent.cmd_vel(0.0, 0.0, 0.0)
            return

        vx = self._clip(local_x * 0.7, -0.5, 0.6)
        vy = self._clip(local_y * 0.7, -0.5, 0.5)
        wz = self._clip(yaw_err * 1.4, -0.7, 0.7)
        if abs(yaw_err) > math.radians(60.0):
            vx *= 0.25
            vy *= 0.25
        self.agent.cmd_vel(vx, vy, wz)

    def _search_ball(self) -> None:
        history = self.agent.get_ball_history()
        if history:
            last = history[-1]
            if time.time() - last.get("timestamp", 0.0) < 4.0:
                pos = last.get("pos")
                if pos is not None and len(pos) >= 2:
                    self.search_dir = 1.0 if float(pos[1]) >= 0 else -1.0
        self.agent.cmd_vel(0.0, 0.0, 0.55 * self.search_dir)
        self.agent.move_head(math.inf, math.inf)

    def _ball_global(self) -> Optional[np.ndarray]:
        if not self.agent.get_if_ball():
            history = self.agent.get_ball_history()
            if history and time.time() - history[-1].get("timestamp", 0.0) < 2.0:
                return history[-1].get("pos_in_map")
            return None
        return self.agent.get_ball_pos_in_map()

    @staticmethod
    def _norm_angle(angle: float) -> float:
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    @staticmethod
    def _clip(value: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, value))


def init(agent) -> None:
    agent.get_logger().info("[UserEntry] Initializing WSH/dbehavior-style decision")
    agent.wsh_decision = WSHDecision(agent)
    agent.relocate()


def loop(agent) -> None:
    try:
        agent.wsh_decision.step()
    except Exception as exc:
        agent.get_logger().error(f"Error in WSH decision loop: {exc}")
        traceback.print_exc()
        agent.stop()
