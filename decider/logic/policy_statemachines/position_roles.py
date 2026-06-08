"""
Position-tracking based roles (PositionRole family).

All these roles only compute a desired map-frame target pose
``(target_x, target_y, target_theta_deg)`` and delegate locomotion to the
already-tuned position tracking skill ``agent.walk_to_pose()``.

Map frame (matches vision.py / goalkeeper_line.py):
- X+  : toward the opponent goal (forward)
- Y+  : left
- yaw : degrees in [-180, 180), 0 == facing +X (opponent goal)

Opponent goal center = (+L/2, 0); our goal center = (-L/2, 0).

In simulation the ZMQ protocol only carries ``[vx, vy, w]`` and ``agent.kick()``
is a no-op, so the striker's "kick" is implemented as a short forward drive that
pushes the ball toward the goal. ``agent.kick()`` is still called so the same
code works on the real robot.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple


def _norm_deg(angle: float) -> float:
    """Wrap an angle in degrees to [-180, 180)."""
    angle = (angle + 180.0) % 360.0 - 180.0
    return angle


class PositionRole:
    """Base class: field geometry + ball sensing + walk_to_pose helpers."""

    def __init__(self, agent):
        self.agent = agent
        self.logger = agent.get_logger().get_child(self.__class__.__name__)
        self._cfg = agent.get_config()

    # --- field geometry ---
    def _field_size(self) -> Tuple[float, float]:
        league = self._cfg.get("league", "M")
        size = self._cfg.get("field_size", {}).get(league, [14.0, 9.0])
        return float(size[0]), float(size[1])

    def field_length(self) -> float:
        return self._field_size()[0]

    def field_width(self) -> float:
        return self._field_size()[1]

    def opp_goal(self) -> Tuple[float, float]:
        return (self.field_length() / 2.0, 0.0)

    def own_goal(self) -> Tuple[float, float]:
        return (-self.field_length() / 2.0, 0.0)

    # --- sensing ---
    def sense_ball_map(self) -> Optional[Tuple[float, float]]:
        """Ball position in our map frame, or None if not currently seen."""
        if not self.agent.get_if_ball():
            return None
        b = self.agent.get_ball_pos_in_map()
        if b is None:
            return None
        bx, by = float(b[0]), float(b[1])
        if math.isnan(bx) or math.isnan(by):
            return None
        return bx, by

    def find_ball(self) -> bool:
        runner = self.agent.state_machine_runners.get("find_ball")
        if runner is None:
            return False
        runner()
        return True

    def self_yaw_deg(self) -> float:
        return float(self.agent.get_self_yaw())

    def yaw_err_to(self, target_deg: float) -> float:
        return _norm_deg(target_deg - self.self_yaw_deg())

    def drive_to(self, tx: float, ty: float, yaw_deg: float) -> bool:
        """One control tick toward a pose using the position tracking skill."""
        return bool(self.agent.walk_to_pose(tx, ty, yaw_deg))


class StrikerRole(PositionRole):
    """
    Striker: line up behind the ball on the ball->goal line, face the goal,
    then drive through the ball to push/kick it toward the opponent goal.

    Solves the previous issues:
    - 撞球: never targets the ball directly; targets an attack spot *behind* it,
      and detours laterally when the robot is on the goal side of the ball.
    - 站位不准: target pose is computed from the ball->goal geometry every tick.
    - 踢球条件不合理: kick only triggers when arrived at the spot, heading aligned,
      and the ball is close and in front (with hysteresis once kicking starts).
    """

    def __init__(self, agent):
        super().__init__(agent)
        self.read_params()
        self._kick_ticks_left = 0

    def read_params(self) -> None:
        cfg = self._cfg.get("striker", {})
        self.standoff_m = float(cfg.get("standoff_m", 0.35))
        self.approach_standoff_m = float(cfg.get("approach_standoff_m", 0.6))
        self.pos_tol_m = float(cfg.get("pos_tol_m", 0.15))
        self.yaw_tol_deg = float(cfg.get("yaw_tol_deg", 12.0))
        self.kick_ball_dist_m = float(cfg.get("kick_ball_dist_m", 0.45))
        self.kick_drive_vel = float(cfg.get("kick_drive_vel", 0.8))
        self.kick_drive_ticks = int(cfg.get("kick_drive_ticks", 12))
        self.behind_margin_m = float(cfg.get("behind_margin_m", 0.05))
        self.goal_bias_y = float(cfg.get("goal_bias_y", 0.0))
        self.use_find_ball_when_lost = bool(cfg.get("use_find_ball_when_lost", True))

    def compute_drive_pose(
        self, ball_x: float, ball_y: float, self_x: float, self_y: float
    ) -> Tuple[float, float, float, str]:
        """
        Returns (tx, ty, face_yaw_deg, phase).

        phase == "approach": going to the attack spot directly behind the ball.
        phase == "detour":   robot is on the goal side / beside the ball, so route
                             to a wider waypoint to swing around without hitting it.
        """
        goal_x, goal_y = self.opp_goal()
        goal_y += self.goal_bias_y

        gx, gy = goal_x - ball_x, goal_y - ball_y
        gnorm = math.hypot(gx, gy) or 1.0
        ux, uy = gx / gnorm, gy / gnorm          # unit ball->goal
        px, py = -uy, ux                         # left-perpendicular

        face = math.degrees(math.atan2(gy, gx))  # face toward goal through the ball

        # Robot position relative to the ball, expressed in (along, side) frame.
        rx, ry = self_x - ball_x, self_y - ball_y
        along = rx * ux + ry * uy   # >0 => robot between ball and goal (must go around)
        side = rx * px + ry * py    # signed lateral offset

        if along > -self.behind_margin_m:
            # Not safely behind the ball: detour to a wider spot on the side we're on.
            sgn = 1.0 if side >= 0 else -1.0
            d = self.approach_standoff_m
            wp_x = ball_x - ux * d + px * sgn * d
            wp_y = ball_y - uy * d + py * sgn * d
            return wp_x, wp_y, face, "detour"

        spot_x = ball_x - ux * self.standoff_m
        spot_y = ball_y - uy * self.standoff_m
        return spot_x, spot_y, face, "approach"

    def _do_kick_drive(self, ball_x: float, ball_y: float) -> None:
        """Drive forward through the ball toward the goal (push shot)."""
        goal_x, goal_y = self.opp_goal()
        goal_y += self.goal_bias_y
        desired = math.degrees(math.atan2(goal_y - ball_y, goal_x - ball_x))
        yaw_err = self.yaw_err_to(desired)
        w = max(-0.5, min(0.5, math.radians(yaw_err)))
        self.agent.cmd_vel(self.kick_drive_vel, 0.0, w)
        try:
            self.agent.kick()
        except Exception:
            pass

    def run(self) -> None:
        ball = self.sense_ball_map()
        if ball is None:
            self._kick_ticks_left = 0
            if self.use_find_ball_when_lost and self.find_ball():
                return
            self.agent.cmd_vel(0.0, 0.0, 0.0)
            return

        pos = self.agent.get_self_pos()
        if pos is None:
            self.agent.cmd_vel(0.0, 0.0, 0.0)
            return
        sx, sy = float(pos[0]), float(pos[1])
        bx, by = ball

        # Hysteresis: once kicking, keep driving through for a few ticks.
        if self._kick_ticks_left > 0:
            self._do_kick_drive(bx, by)
            self._kick_ticks_left -= 1
            self.logger.info(f"[Striker] KICK drive ({self._kick_ticks_left} left)")
            return

        tx, ty, face, phase = self.compute_drive_pose(bx, by, sx, sy)

        pos_err = math.hypot(tx - sx, ty - sy)
        yaw_err = self.yaw_err_to(face)
        ball_dist = self.agent.get_ball_distance()
        ball_body = self.agent.get_ball_pos()
        ball_front = (
            ball_body is not None
            and ball_body[0] is not None
            and float(ball_body[0]) > 0.05
        )

        arrived_pos = pos_err < self.pos_tol_m

        # While still en route (or detouring around the ball), delegate to the
        # position tracking skill.
        if phase == "detour" or not arrived_pos:
            self.drive_to(tx, ty, face)
            self.logger.info(
                f"[Striker] {phase} ball=({bx:.2f},{by:.2f}) target=({tx:.2f},{ty:.2f}) "
                f"self=({sx:.2f},{sy:.2f}) pos_err={pos_err:.2f} yaw_err={yaw_err:.1f} "
                f"ball_dist={ball_dist:.2f}"
            )
            return

        # At the attack spot. The walk skill has a ~20deg yaw deadband, so finish
        # heading alignment in place (direct cmd bypasses that deadband).
        if abs(yaw_err) > self.yaw_tol_deg:
            self.agent.turn_to_yaw_deg(face, angle_tol_deg=self.yaw_tol_deg, max_turn_cmd=0.8)
            self.logger.info(
                f"[Striker] align yaw_err={yaw_err:.1f} (tol={self.yaw_tol_deg:.0f}) "
                f"pos_err={pos_err:.2f} ball_dist={ball_dist:.2f}"
            )
            return

        if ball_dist < self.kick_ball_dist_m and ball_front:
            self.logger.info(
                f"[Striker] KICK trigger pos_err={pos_err:.2f} yaw_err={yaw_err:.1f} "
                f"ball_dist={ball_dist:.2f}"
            )
            self._kick_ticks_left = self.kick_drive_ticks
            self._do_kick_drive(bx, by)
            self._kick_ticks_left -= 1
            return

        # Aligned at spot but ball drifted out of kick range: re-approach.
        self.drive_to(tx, ty, face)
        self.logger.info(
            f"[Striker] hold ball=({bx:.2f},{by:.2f}) pos_err={pos_err:.2f} "
            f"yaw_err={yaw_err:.1f} ball_dist={ball_dist:.2f}"
        )


class ShadowStrikerRole(PositionRole):
    """
    Shadow striker: trail the striker on the ball->goal line, farther behind the
    ball, ready to take over. Faces the opponent goal.
    """

    def __init__(self, agent):
        super().__init__(agent)
        cfg = self._cfg.get("support", {})
        self.shadow_standoff_m = float(cfg.get("shadow_standoff_m", 1.5))
        self.max_abs_y = float(cfg.get("shadow_max_abs_y", 2.5))
        self.use_find_ball_when_lost = bool(cfg.get("use_find_ball_when_lost", False))

    def run(self) -> None:
        ball = self.sense_ball_map()
        if ball is None:
            if self.use_find_ball_when_lost and self.find_ball():
                return
            self.agent.cmd_vel(0.0, 0.0, 0.0)
            return

        bx, by = ball
        goal_x, goal_y = self.opp_goal()
        gx, gy = goal_x - bx, goal_y - by
        gnorm = math.hypot(gx, gy) or 1.0
        ux, uy = gx / gnorm, gy / gnorm

        tx = bx - ux * self.shadow_standoff_m
        ty = by - uy * self.shadow_standoff_m
        ty = max(-self.max_abs_y, min(self.max_abs_y, ty))
        face = math.degrees(math.atan2(gy, gx))

        self.drive_to(tx, ty, face)
        self.logger.info(f"[ShadowStriker] ball=({bx:.2f},{by:.2f}) target=({tx:.2f},{ty:.2f})")


class DefenderRole(PositionRole):
    """
    Defender: hold a line on our own half between the ball and our goal, tracking
    the ball laterally. Faces the opponent goal (up-field).
    """

    def __init__(self, agent):
        super().__init__(agent)
        cfg = self._cfg.get("support", {})
        self.line_x_frac = float(cfg.get("defender_line_x_frac", -0.3))
        self.max_abs_y_frac = float(cfg.get("defender_max_abs_y_frac", 0.33))
        self.y_track_gain = float(cfg.get("defender_y_track_gain", 0.5))

    def run(self) -> None:
        L = self.field_length()
        W = self.field_width()
        def_x = self.line_x_frac * (L / 2.0)

        ball = self.sense_ball_map()
        if ball is None:
            def_y = 0.0
        else:
            def_y = self.y_track_gain * ball[1]
        y_limit = self.max_abs_y_frac * (W / 2.0)
        def_y = max(-y_limit, min(y_limit, def_y))

        self.drive_to(def_x, def_y, 0.0)
        self.logger.info(f"[Defender] target=({def_x:.2f},{def_y:.2f})")
