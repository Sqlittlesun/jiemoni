from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from mos_adapter.compat.messages import ActionCommand, BodyCommand, Joy, PlannerInfo, Vector3, VisionInfo


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def _adjust_rad(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _deg_to_rad(deg: float) -> float:
    return deg * math.pi / 180.0


@dataclass
class MotionCommConfig:
    # Legacy-compatible WALK_POS tuning names.
    vel_gen_deadband: float = 0.08
    vel_gen_deadband_yaw: float = 0.08
    vel_gen_kp: float = 0.9
    vel_gen_kp_yaw: float = 1.4
    vel_gen_vx_min: float = 0.0
    vel_gen_vx_max: float = 1.4
    vel_gen_vy_min: float = 0.0
    vel_gen_vy_max: float = 1.0
    vel_gen_wz_min: float = 0.0
    vel_gen_wz_max: float = 1.2
    gait1_distance_stop: float = 0.14
    gait1_yaw_deadband: float = 0.2
    close_to_ball: float = 0.62
    dribble_face_ball_tolerance_deg: float = 24.0
    dribble_face_goal_tolerance_deg: float = 12.0
    dribble_kp_angle: float = 1.8
    max_angular_speed: float = 1.2
    min_angular_speed: float = 0.0
    min_linear_speed: float = 0.0
    rotate_vy: float = 0.35
    x_add: float = 0.0
    yaw_add: float = 0.0
    turn_angle_tolerance: float = 0.08
    rotate_ball_x_target: float = 0.42
    rotate_x_kp: float = 1.2
    push_y_kp: float = 1.6
    dribble_push_vx_min: float = 0.28
    dribble_push_vx_max: float = 0.95
    dribble_face_goal_enter_tol_y: float = 0.15
    dribble_face_goal_exit_tol_y: float = 0.08
    dribble_face_goal_large_vy: float = 0.40
    dribble_face_goal_small_vy: float = 0.25
    dribble_face_goal_wz_factor_large: float = 1.0
    dribble_face_goal_wz_factor_small: float = 1.0
    obs_default_radius: float = 0.5

    # Sim-first DRIBBLE controller tuning.
    sim_dribble_behind_distance: float = 0.42
    sim_dribble_approach_vx_limit: float = 0.75
    sim_dribble_approach_vy_limit: float = 0.42
    sim_dribble_approach_wz_limit: float = 0.55
    sim_dribble_slot_x: float = 0.24
    sim_dribble_slot_x_tolerance: float = 0.18
    sim_dribble_lateral_tolerance: float = 0.16
    sim_dribble_lateral_push_tolerance: float = 0.08
    sim_dribble_recover_lateral: float = 0.42
    sim_dribble_recover_forward_min: float = 0.05
    sim_dribble_recover_vx_limit: float = 0.20
    sim_dribble_recover_vy_limit: float = 0.16
    sim_dribble_recover_wz_limit: float = 0.20
    sim_dribble_recover_yaw_kp: float = 0.45
    sim_dribble_align_vx_limit: float = 0.18
    sim_dribble_align_vy_limit: float = 0.18
    sim_dribble_align_wz_limit: float = 0.45
    sim_dribble_heading_kp: float = 0.9
    sim_dribble_forward_kp: float = 0.65
    sim_dribble_lateral_kp: float = 0.65
    sim_dribble_push_lateral_kp: float = 0.9
    sim_dribble_push_heading_kp: float = 0.75
    sim_dribble_push_vx_scale: float = 0.72
    sim_dribble_lock_reset_deg: float = 45.0
    sim_kick_contact_distance: float = 0.46
    sim_kick_lateral_tolerance: float = 0.16


@dataclass
class PlannerOutput:
    cmd_vel: Tuple[float, float, float]
    joy: Joy
    planner_info: PlannerInfo
    kick: bool = False
    head_cmd: object = None
    gait_type: int = 0
    dribble_phase: int = 0


class MotionHubPlanner:
    """Simulation-first replacement for the MOS dplanner motion hub.

    This class intentionally keeps the old public interface:
    ``step(VisionInfo, ActionCommand) -> PlannerOutput``.  It should therefore
    remain swappable with ``mos_adapter.planner.motion_hub_legacy``.
    """

    PHASE_IDLE = 0
    PHASE_APPROACH = 1
    PHASE_ALIGN_BALL = 2
    PHASE_ALIGN_GOAL = 3
    PHASE_PUSH = 4

    def __init__(self, config: MotionCommConfig | None = None) -> None:
        self.config = config or MotionCommConfig()
        self.locked_goal_yaw: float | None = None

    def step(self, vision: VisionInfo, action: ActionCommand) -> PlannerOutput:
        joy = Joy()
        body = action.bodyCmd if action.bodyCmd is not None else BodyCommand()
        robot = self._robot_global(vision.robot_pos)
        ball_global = [vision.ball_global.x / 100.0, vision.ball_global.y / 100.0]
        ball_field = [vision.ball_field.x / 100.0, vision.ball_field.y / 100.0]
        action_global = [body.x / 100.0, body.y / 100.0, _deg_to_rad(body.t), float(getattr(body, "power", 0.0))]
        gait_type = int(getattr(body, "gait_type", BodyCommand.CROUCH))
        obstacles = self._obstacles(vision)
        vel = [0.0, 0.0, 0.0]
        phase = self.PHASE_IDLE
        kick = False

        if gait_type == BodyCommand.CROUCH:
            vel = [0.0, 0.0, 0.0]
        elif gait_type == BodyCommand.WALK_POS:
            target = action_global[:3]
            if obstacles:
                target = self.avoid_obstacles_apf(robot, target, obstacles)
            vel = self.generate_velocity(robot, target)
        elif gait_type == BodyCommand.DRIBBLE:
            vel, phase = self._dribble(robot, ball_global, ball_field, action_global, obstacles)
        elif gait_type == BodyCommand.TURN:
            vel = self._turn_velocity(robot[2], action_global[2])
        elif gait_type == BodyCommand.KICK_BALL:
            vel, kick = self._kick_ball(robot, ball_global, ball_field, action_global, obstacles)
            joy.x = 1.0 if kick else 0.0

        planner_info = PlannerInfo(striker_role_locked=phase >= self.PHASE_ALIGN_GOAL, dribble_phase=phase)
        return PlannerOutput(
            cmd_vel=(float(vel[0]), float(vel[1]), float(vel[2])),
            joy=joy,
            planner_info=planner_info,
            kick=bool(kick or joy.x > 0.5),
            head_cmd=action.headCmd,
            gait_type=gait_type,
            dribble_phase=phase,
        )

    def generate_velocity(self, current_pose: Sequence[float], target_pose: Sequence[float]) -> List[float]:
        if len(current_pose) < 3 or len(target_pose) < 3:
            return [0.0, 0.0, 0.0]
        cfg = self.config
        current_x, current_y, current_yaw = current_pose[:3]
        target_x, target_y, target_yaw = target_pose[:3]
        e_x_global = target_x - current_x
        e_y_global = target_y - current_y
        angle_error = _adjust_rad(target_yaw - current_yaw)
        cos_yaw = math.cos(current_yaw)
        sin_yaw = math.sin(current_yaw)
        e_x_local = e_x_global * cos_yaw + e_y_global * sin_yaw
        e_y_local = -e_x_global * sin_yaw + e_y_global * cos_yaw
        return [
            self._axis_velocity(e_x_local, cfg.vel_gen_deadband, cfg.vel_gen_kp, cfg.vel_gen_vx_min, cfg.vel_gen_vx_max),
            self._axis_velocity(e_y_local, cfg.vel_gen_deadband, cfg.vel_gen_kp, cfg.vel_gen_vy_min, cfg.vel_gen_vy_max),
            self._axis_velocity(angle_error, cfg.vel_gen_deadband_yaw, cfg.vel_gen_kp_yaw, cfg.vel_gen_wz_min, cfg.vel_gen_wz_max),
        ]

    @staticmethod
    def _axis_velocity(error: float, deadband: float, kp: float, v_min: float, v_max: float) -> float:
        if abs(error) < deadband:
            return 0.0
        raw = kp * error
        if raw > 0:
            return _clamp(raw, v_min, v_max)
        return _clamp(raw, -v_max, -v_min)

    def avoid_obstacles_apf(
        self,
        current_pose: Sequence[float],
        target_pose: Sequence[float],
        obstacles: Sequence[Sequence[float]],
        influence_radius: float = 1.5,
        rep_gain: float = 0.35,
    ) -> List[float]:
        if len(current_pose) < 3 or len(target_pose) < 3 or not obstacles:
            return list(target_pose)
        current_x, current_y, current_yaw = current_pose[:3]
        target_x, target_y = target_pose[:2]
        dx = target_x - current_x
        dy = target_y - current_y
        target_dist = math.hypot(dx, dy)
        if target_dist < 0.25:
            return list(target_pose)

        tx_g = dx / target_dist
        ty_g = dy / target_dist
        lx_g = -ty_g
        ly_g = tx_g
        cos_yaw = math.cos(current_yaw)
        sin_yaw = math.sin(current_yaw)
        e_x_local = dx * cos_yaw + dy * sin_yaw
        e_y_local = -dx * sin_yaw + dy * cos_yaw
        tx_l = e_x_local / target_dist
        ty_l = e_y_local / target_dist

        lateral_shift = 0.0
        for obs in obstacles:
            if len(obs) < 3:
                continue
            ox, oy, radius = obs[:3]
            d_long = ox * tx_l + oy * ty_l
            if d_long < 0:
                continue
            rho = math.hypot(ox, oy) - radius
            if rho >= influence_radius or rho < 0.01:
                continue
            d_perp = ox * ty_l - oy * tx_l
            force = rep_gain * (1.0 / rho - 1.0 / influence_radius) / (rho * rho)
            lateral_shift += -math.copysign(force, d_perp if abs(d_perp) > 0.05 else 1.0)

        out = list(target_pose)
        lateral_shift = _clamp(lateral_shift, -0.8, 0.8) * min(1.0, target_dist)
        out[0] = target_x + lateral_shift * lx_g
        out[1] = target_y + lateral_shift * ly_g
        return out

    def _dribble(
        self,
        robot: Sequence[float],
        ball_global: Sequence[float],
        ball_field: Sequence[float],
        action_global: Sequence[float],
        obstacles: Sequence[Sequence[float]],
    ) -> Tuple[List[float], int]:
        cfg = self.config
        target_yaw = action_global[2]
        power = _clamp(action_global[3] if len(action_global) > 3 else 0.5, 0.0, 1.0)
        ball_distance = math.hypot(ball_field[0], ball_field[1])
        slot_x_error = ball_field[0] - cfg.sim_dribble_slot_x
        slot_y_error = ball_field[1]
        face_goal_tol = _deg_to_rad(cfg.dribble_face_goal_tolerance_deg)

        # SIM-ONLY RISK: this approach target deliberately moves behind the ball
        # along the desired push direction.  On a real robot this can make the
        # head/camera lose ball tracking while walking around the ball.  Do not
        # deploy this controller directly to hardware; keep using the real MOS
        # dplanner/motion stack for sim2real work.
        if ball_field[0] < cfg.sim_dribble_recover_forward_min or abs(ball_field[1]) > cfg.sim_dribble_recover_lateral:
            self.locked_goal_yaw = None
            return self._recover_ball_velocity(ball_field), self.PHASE_APPROACH

        if ball_distance > cfg.close_to_ball:
            self.locked_goal_yaw = None
            target = self._ball_behind_pose(ball_global, target_yaw)
            target[2] = math.atan2(target[1] - robot[1], target[0] - robot[0])
            if obstacles:
                target = self.avoid_obstacles_apf(robot, target, obstacles)
            return self._limit_approach_velocity(self.generate_velocity(robot, target)), self.PHASE_APPROACH

        if abs(slot_x_error) > cfg.sim_dribble_slot_x_tolerance or abs(slot_y_error) > cfg.sim_dribble_lateral_tolerance:
            self.locked_goal_yaw = None
            return [
                _clamp(cfg.sim_dribble_forward_kp * slot_x_error, -cfg.sim_dribble_align_vx_limit, cfg.sim_dribble_align_vx_limit),
                _clamp(cfg.sim_dribble_lateral_kp * slot_y_error, -cfg.sim_dribble_align_vy_limit, cfg.sim_dribble_align_vy_limit),
                0.0,
            ], self.PHASE_ALIGN_BALL

        if self.locked_goal_yaw is None:
            self.locked_goal_yaw = target_yaw
        elif abs(_adjust_rad(target_yaw - self.locked_goal_yaw)) > _deg_to_rad(cfg.sim_dribble_lock_reset_deg):
            self.locked_goal_yaw = target_yaw
        face_goal_error = _adjust_rad(self.locked_goal_yaw - robot[2])
        if abs(face_goal_error) > face_goal_tol:
            return [
                _clamp(cfg.sim_dribble_forward_kp * slot_x_error, -0.12, 0.12),
                _clamp(cfg.sim_dribble_lateral_kp * slot_y_error, -cfg.sim_dribble_align_vy_limit, cfg.sim_dribble_align_vy_limit),
                _clamp(cfg.sim_dribble_heading_kp * face_goal_error, -cfg.sim_dribble_align_wz_limit, cfg.sim_dribble_align_wz_limit),
            ], self.PHASE_ALIGN_GOAL

        if abs(slot_y_error) > cfg.sim_dribble_lateral_push_tolerance:
            return [
                _clamp(cfg.sim_dribble_forward_kp * slot_x_error, -0.12, 0.12),
                _clamp(cfg.sim_dribble_lateral_kp * slot_y_error, -cfg.sim_dribble_align_vy_limit, cfg.sim_dribble_align_vy_limit),
                0.0,
            ], self.PHASE_ALIGN_BALL

        vx = (cfg.dribble_push_vx_min + (cfg.dribble_push_vx_max - cfg.dribble_push_vx_min) * power) * cfg.sim_dribble_push_vx_scale
        vy = _clamp(cfg.sim_dribble_push_lateral_kp * slot_y_error, -0.30, 0.30)
        wz = _clamp(cfg.sim_dribble_push_heading_kp * face_goal_error + cfg.yaw_add, -0.55, 0.55)
        return [vx, vy, wz], self.PHASE_PUSH

    def _recover_ball_velocity(self, ball_field: Sequence[float]) -> List[float]:
        cfg = self.config
        slot_x_error = ball_field[0] - cfg.sim_dribble_slot_x
        slot_y_error = ball_field[1]
        vx = _clamp(
            cfg.sim_dribble_forward_kp * slot_x_error,
            -cfg.sim_dribble_recover_vx_limit,
            cfg.sim_dribble_recover_vx_limit,
        )
        if ball_field[0] < cfg.sim_dribble_recover_forward_min:
            vx = min(vx, -0.04)
        vy = _clamp(
            cfg.sim_dribble_lateral_kp * slot_y_error,
            -cfg.sim_dribble_recover_vy_limit,
            cfg.sim_dribble_recover_vy_limit,
        )
        # SIM-ONLY RISK: near-ball recovery backs/side-steps in body frame and
        # only applies weak yaw.  This avoids simulator orbiting, but a real
        # robot may lose visual tracking while backing around the ball.
        yaw_reference_x = max(abs(ball_field[0]), cfg.sim_dribble_slot_x)
        lateral_yaw_error = math.atan2(slot_y_error, yaw_reference_x)
        wz = _clamp(
            cfg.sim_dribble_recover_yaw_kp * lateral_yaw_error,
            -cfg.sim_dribble_recover_wz_limit,
            cfg.sim_dribble_recover_wz_limit,
        )
        if abs(slot_y_error) <= cfg.sim_dribble_lateral_push_tolerance:
            wz = 0.0
        return [vx, vy, wz]

    def _kick_ball(
        self,
        robot: Sequence[float],
        ball_global: Sequence[float],
        ball_field: Sequence[float],
        action_global: Sequence[float],
        obstacles: Sequence[Sequence[float]],
    ) -> Tuple[List[float], bool]:
        cfg = self.config
        target_yaw = action_global[2]
        face_goal_error = _adjust_rad(target_yaw - robot[2])
        ball_distance = math.hypot(ball_field[0], ball_field[1])
        face_goal_tol = _deg_to_rad(cfg.dribble_face_goal_tolerance_deg)

        if ball_distance > cfg.sim_kick_contact_distance or abs(ball_field[1]) > cfg.sim_kick_lateral_tolerance:
            target = self._ball_behind_pose(ball_global, target_yaw)
            if obstacles:
                target = self.avoid_obstacles_apf(robot, target, obstacles)
            return self.generate_velocity(robot, target), False
        if abs(face_goal_error) > face_goal_tol:
            return [
                _clamp(cfg.rotate_x_kp * (ball_field[0] - cfg.sim_dribble_slot_x), -0.20, 0.20),
                _clamp(cfg.sim_dribble_lateral_kp * ball_field[1], -0.25, 0.25),
                _clamp(cfg.sim_dribble_heading_kp * face_goal_error, -cfg.sim_dribble_align_wz_limit, cfg.sim_dribble_align_wz_limit),
            ], False
        return [0.0, 0.0, 0.0], True

    def _ball_behind_pose(self, ball_global: Sequence[float], target_yaw: float) -> List[float]:
        cfg = self.config
        return [
            ball_global[0] - math.cos(target_yaw) * cfg.sim_dribble_behind_distance,
            ball_global[1] - math.sin(target_yaw) * cfg.sim_dribble_behind_distance,
            target_yaw,
        ]

    def _limit_approach_velocity(self, vel: Sequence[float]) -> List[float]:
        cfg = self.config
        return [
            _clamp(float(vel[0]), -cfg.sim_dribble_approach_vx_limit, cfg.sim_dribble_approach_vx_limit),
            _clamp(float(vel[1]), -cfg.sim_dribble_approach_vy_limit, cfg.sim_dribble_approach_vy_limit),
            _clamp(float(vel[2]), -cfg.sim_dribble_approach_wz_limit, cfg.sim_dribble_approach_wz_limit),
        ]

    def _turn_velocity(self, current_yaw: float, target_yaw: float) -> List[float]:
        cfg = self.config
        err = _adjust_rad(target_yaw - current_yaw)
        if abs(err) <= cfg.turn_angle_tolerance:
            return [0.0, 0.0, 0.0]
        return [0.0, 0.0, _clamp(cfg.dribble_kp_angle * err, -cfg.max_angular_speed, cfg.max_angular_speed)]

    @staticmethod
    def _robot_global(robot_pos: Vector3) -> List[float]:
        return [robot_pos.x / 100.0, robot_pos.y / 100.0, _deg_to_rad(robot_pos.z)]

    def _obstacles(self, vision: VisionInfo) -> List[List[float]]:
        if not vision.see_obstacle:
            return []
        return [[obs.x / 100.0, obs.y / 100.0, self.config.obs_default_radius] for obs in vision.obstacles_field]
