"""
Goalkeeper: stand on a fixed circle, at the ray from circle center toward the ball.

Circle center G = ``(circle_center_x, circle_center_y)`` (default ``(-4.0, 0.0)``).
Circle radius R = 0.5 m (fixed).

Target T = G + R * normalize(ball - G)
Locomotion: ``agent.walk_to_pose()`` → VelocityPlanner.generate_velocity (MOS dplanner).
"""

from __future__ import annotations

import math
from typing import Optional, Tuple


class GoalkeeperLineRole:
    def __init__(self, agent):
        self.agent = agent
        self.logger = agent.get_logger().get_child("goalkeeper")
        self.read_params()

    def read_params(self) -> None:
        cfg = self.agent.get_config().get("goalkeeper_line", {})
        self.circle_center_x = float(cfg.get("circle_center_x", -4.0))
        self.circle_center_y = float(cfg.get("circle_center_y", 0.0))
        self.circle_radius_m = float(cfg.get("circle_radius_m", 0.5))
        self.use_find_ball_when_lost = bool(cfg.get("use_find_ball_when_lost", True))

    def get_field_length(self) -> float:
        league = self.agent.get_config().get("league", "M")
        return float(
            self.agent.get_config().get("field_size", {}).get(league, [14.0, 9.0])[0]
        )

    def get_goal_center(self) -> Tuple[float, float]:
        """Our goal-line center in map frame."""
        return (-self.get_field_length() / 2.0, 0.0)

    def get_circle_center(self) -> Tuple[float, float]:
        return (self.circle_center_x, self.circle_center_y)

    def get_activity_center(self) -> Tuple[float, float]:
        return self.get_circle_center()

    def get_our_goal_center(self) -> Tuple[float, float]:
        return self.get_circle_center()

    def compute_stand_point(
        self, ball_x: Optional[float] = None, ball_y: Optional[float] = None
    ) -> Tuple[float, float, float]:
        """Returns (tx, ty, face_yaw_deg) on the guard circle."""
        cx, cy = self.get_circle_center()
        r = self.circle_radius_m

        if ball_x is None or ball_y is None:
            return cx + r, cy, 0.0

        dx = ball_x - cx
        dy = ball_y - cy
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            return cx + r, cy, 0.0

        ux, uy = dx / dist, dy / dist
        tx = cx + r * ux
        ty = cy + r * uy
        face_yaw = math.degrees(math.atan2(ball_y - cy, ball_x - cx))
        return tx, ty, face_yaw

    def compute_target_pose(
        self, ball_x: float, ball_y: float
    ) -> Tuple[float, float, float]:
        return self.compute_stand_point(ball_x, ball_y)

    def default_target_pose(self) -> Tuple[float, float, float]:
        return self.compute_stand_point(None, None)

    def _sense_ball(self) -> Optional[Tuple[float, float]]:
        if not self.agent.get_if_ball():
            return None
        ball = self.agent.get_ball_pos_in_map()
        if ball is None:
            return None
        bx, by = float(ball[0]), float(ball[1])
        if math.isnan(bx) or math.isnan(by):
            return None
        return bx, by

    def _find_ball(self) -> bool:
        if not self.use_find_ball_when_lost:
            return False
        runner = self.agent.state_machine_runners.get("find_ball")
        if runner is None:
            return False
        runner()
        return True

    def _drive_to_target(
        self, tx: float, ty: float, face_yaw_deg: float
    ) -> Tuple[str, float, list]:
        """
        One control tick via VelocityPlanner.generate_velocity (through walk_to_pose).
        """
        pos = self.agent.get_self_pos()
        if pos is None:
            self.agent.cmd_vel(0.0, 0.0, 0.0)
            return "hold", 999.0, [0.0, 0.0, 0.0]

        px, py = float(pos[0]), float(pos[1])
        pos_err = math.hypot(tx - px, ty - py)

        arrived = self.agent.walk_to_pose(tx, ty, face_yaw_deg)
        phase = "hold" if arrived else "walk"
        cmd = list(getattr(self.agent, "current_cmd", [0.0, 0.0, 0.0]))
        return phase, pos_err, cmd

    def _tick(self, ball: Optional[Tuple[float, float]]) -> None:
        cx, cy = self.get_circle_center()
        if ball is None:
            tx, ty, face_yaw = self.compute_stand_point(None, None)
            ball_str = "None"
        else:
            tx, ty, face_yaw = self.compute_stand_point(ball[0], ball[1])
            ball_str = f"({ball[0]:.2f},{ball[1]:.2f})"

        phase, pos_err, cmd = self._drive_to_target(tx, ty, face_yaw)

        pos = self.agent.get_self_pos()
        px = float(pos[0]) if pos is not None else 0.0
        py = float(pos[1]) if pos is not None else 0.0
        self_yaw = float(self.agent.get_self_yaw())

        self.logger.info(
            f"[GK] phase={phase} ball={ball_str} "
            f"center=({cx:.2f},{cy:.2f}) R={self.circle_radius_m:.2f} "
            f"target=({tx:.2f},{ty:.2f}) self=({px:.2f},{py:.2f}) "
            f"pos_err={pos_err:.3f} face={face_yaw:.1f} self_yaw={self_yaw:.1f} cmd={cmd}"
        )

    def run_ready(self) -> None:
        self._tick(None)

    def run(self) -> None:
        ball = self._sense_ball()
        if ball is None and self._find_ball():
            return
        self._tick(ball)
